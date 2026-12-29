import glob
import hashlib
import os
import pty
import signal
import socket
import tempfile
import threading
import time
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.dashkit import dashkitd
from openpilot.system.loggerd import xattr_cache

TOKEN = b'right-token'
IMAGE = b'\xe9' + bytes(63)


def request(token=TOKEN, size=None):
  return b'OTA %d %s %s\n' % (len(IMAGE) if size is None else size, hashlib.sha256(IMAGE).hexdigest().encode(), token)


class TestDashKitInstalls(OpenpilotTestCase):
  def setup_method(self):
    Params().put_bool("IsOffroad", True)
    dashkitd.refused_t = -dashkitd.LOCKOUT
    token_file = self.enterContext(tempfile.NamedTemporaryFile())
    token_file.write(TOKEN + b'\n')
    token_file.flush()
    self.enterContext(mock.patch.object(dashkitd, 'TOKEN', token_file.name))

  def install(self, sent=b'', feed=lambda client: None):
    """One install request: returns the reader's first answer line and how long it was held."""
    client, conn = socket.socketpair()
    self.addCleanup(client.close)
    client.sendall(sent)
    feeder = threading.Thread(target=feed, args=(client,))
    feeder.start()
    t = time.monotonic()
    dashkitd.ota(conn, '', -1)
    held = time.monotonic() - t
    feeder.join()
    with client.makefile('rb') as answers:
      return answers.readline().decode().strip(), held

  def test_refused_while_the_car_is_on(self):
    Params().put_bool("IsOffroad", False)
    answer, held = self.install()  # nothing sent: the reader must not wait for it
    assert answer == 'R no installs while the car is on' and held < dashkitd.REQUEST_WAIT

  def test_wrong_token_locks_installs_out(self):
    assert self.install(request(b'wrong-token'))[0] == 'R wrong install token'
    answer, held = self.install()
    assert answer.startswith('R wait') and held < dashkitd.REQUEST_WAIT
    # the right token gets through again once the lockout is over
    dashkitd.refused_t -= dashkitd.LOCKOUT
    assert self.install(request(size=dashkitd.SLOT + 1))[0].startswith('R the image must be')

  def test_right_token_reaches_the_image(self):
    assert self.install(request(size=dashkitd.SLOT + 1))[0].startswith('R the image must be')
    assert self.install(request() + IMAGE[:-1], feed=lambda client: client.shutdown(socket.SHUT_WR))[0] == 'S'

  def test_slow_client_is_cut_off(self, mocker):
    mocker.patch.object(dashkitd, 'REQUEST_WAIT', 0.2)

    def dribble(client):  # the whole line would take over 4 s
      for b in request():
        try:
          client.sendall(bytes([b]))
        except OSError:
          return
        time.sleep(0.05)
    answer, held = self.install(feed=dribble)
    assert answer == 'R not an install request' and held < 2.0
    # not a token guess, so no lockout
    assert self.install(request(size=dashkitd.SLOT + 1))[0].startswith('R the image must be')

  def test_car_switched_on_before_the_upload(self):
    def start_car(client):
      while client.recv(1) != b'\n':  # the reader asked for the image
        pass
      Params().put_bool("IsOffroad", False)
      client.sendall(IMAGE)
    assert self.install(request(), feed=start_car)[0] == 'R the car was switched on'

  def test_no_token_on_the_comma(self, mocker):
    mocker.patch.object(dashkitd, 'TOKEN', 'missing')
    assert self.install(request())[0].startswith('R no install token')


class TestDashKitPort(OpenpilotTestCase):
  def setup_method(self):
    self.tmp = Path(self.enterContext(tempfile.TemporaryDirectory()))
    self.enterContext(mock.patch.object(dashkitd, 'PORTS', str(self.tmp / 'dashkit_*')))

  def test_no_dashkit(self):
    with self.assertRaises(OSError):
      dashkitd.open_port(dashkitd.find_port(), os.O_RDONLY)

  def test_any_dashkit(self):
    master, slave = pty.openpty()
    (self.tmp / 'dashkit_1').symlink_to(os.ttyname(slave))
    port = dashkitd.open_port(dashkitd.find_port(), os.O_WRONLY | os.O_NONBLOCK)
    os.write(port, b'L,1\n')
    assert os.read(master, 100) == b'L,1\n'
    for fd in (master, slave, port):
      os.close(fd)

  def test_a_port_that_cannot_be_set_up(self):
    (self.tmp / 'dashkit_1').touch()  # termios.error, as when the DashKit drops off right after the open
    before = glob.glob('/proc/self/fd/*')
    with self.assertRaises(OSError):
      dashkitd.open_port(dashkitd.find_port(), os.O_RDONLY)
    assert len(glob.glob('/proc/self/fd/*')) == len(before)


class TestDashKitJobs(OpenpilotTestCase):
  def test_a_job_that_dies_is_started_again(self):
    runs = tempfile.TemporaryFile(buffering=0)
    self.addCleanup(runs.close)

    def job():
      os.write(runs.fileno(), b'x')
      raise ValueError('a bug')

    def main():
      with mock.patch.multiple(dashkitd, reader=job, sender=signal.pause, cleaner=signal.pause, RESTART_WAIT=0.01):
        dashkitd.main()
    pid = dashkitd.spawn(main)
    try:
      until = time.monotonic() + 10
      while os.fstat(runs.fileno()).st_size < 3 and time.monotonic() < until:
        time.sleep(0.01)
      assert os.fstat(runs.fileno()).st_size >= 3
    finally:
      os.kill(pid, signal.SIGKILL)
      os.waitpid(pid, 0)


class TestDashKitStatus(OpenpilotTestCase):
  def status(self, alive):
    data = {
      'selfdriveState': SimpleNamespace(active=True),
      'selfdriveStateSP': SimpleNamespace(mads=SimpleNamespace(active=True)),
      'drivingModelData': SimpleNamespace(meta=SimpleNamespace(laneChangeState=log.LaneChangeState.laneChangeStarting)),
      'carState': SimpleNamespace(vCruiseCluster=100.0),
    }
    sm = mock.MagicMock(alive=dict.fromkeys(data, alive))
    sm.__getitem__.side_effect = data.__getitem__
    return dashkitd.status_line(sm)

  def test_state(self):
    assert self.status(alive=True) == b'C,1,7f0,0d64000000000000\n'

  def test_dead_processes_read_as_off(self):
    assert self.status(alive=False) == b'C,1,7f0,0000000000000000\n'


class TestDashKitCleanup(OpenpilotTestCase):
  def setup_method(self):
    self.root = Path(self.enterContext(tempfile.TemporaryDirectory()))
    self.enterContext(mock.patch.object(dashkitd.Paths, 'log_root', lambda: str(self.root)))
    self.enterContext(mock.patch.object(dashkitd, 'VIDEO', str(self.root / '*' / '[def]camera.hevc')))
    self.enterContext(mock.patch.object(dashkitd, 'LOW_FREE', 0.0))  # never short of space
    self.marked: set[str] = set()
    self.enterContext(mock.patch.object(xattr_cache, '_getxattr', lambda path, name: b'1' if os.path.basename(path) in self.marked else None))
    self.now = time.time()  # noqa: TID251

  def segment(self, n, mtime):
    d = self.root / f'0000000{n}--abcdef0123--0'
    d.mkdir()
    f = d / 'fcamera.hevc'
    f.touch()
    os.utime(f, (mtime, mtime))
    return f

  def clean(self, onroad=False):
    with mock.patch.object(dashkitd, 'system_time_valid', lambda: True):
      os.waitpid(dashkitd.spawn(lambda: dashkitd.clean_video(onroad)), 0)

  def test_only_day_old_video_goes_and_only_parked(self):
    old = self.segment(1, self.now - 2 * 86400)
    unset_clock = self.segment(2, 86400)
    recent = [self.segment(n, self.now - 60) for n in range(3, 8)]
    self.clean(onroad=True)
    assert old.exists()
    self.clean()
    assert not old.exists() and unset_clock.exists() and all(f.exists() for f in recent)

  def test_a_bookmark_made_after_a_pass_counts(self):
    video = [self.segment(n, self.now - 3600) for n in range(1, 6)]
    self.clean()
    self.marked.add(video[0].parent.name)
    for f in video:
      os.utime(f, (self.now - 2 * 86400, self.now - 2 * 86400))
    self.clean()
    assert video[0].exists() and not video[1].exists()
