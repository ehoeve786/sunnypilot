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
    self.enterContext(mock.patch.object(dashkitd, 'PORTS', str(self.tmp / 'class' / 'ttyACM*')))

  def plug(self, n, usb_id=dashkitd.USB_ID):
    """A USB serial port in sysfs, laid out as the kernel does."""
    usb = self.tmp / 'devices' / f'1-{n}'
    tty = usb / f'1-{n}:1.0' / 'tty' / f'ttyACM{n}'
    tty.mkdir(parents=True)
    (tty / 'device').symlink_to('../..')
    for name, value in zip(('idVendor', 'idProduct'), usb_id, strict=True):
      (usb / name).write_text(value + '\n')
    link = self.tmp / 'class' / f'ttyACM{n}'
    link.parent.mkdir(exist_ok=True)
    link.symlink_to(tty)
    return link

  def open_pty(self):
    master, slave = pty.openpty()
    self.addCleanup(os.close, master)
    self.addCleanup(os.close, slave)
    return master, os.ttyname(slave)

  def test_no_dashkit(self):
    self.plug(0, ('2341', '0043'))
    self.plug(1, ('303a', '4001'))
    assert dashkitd.find_port() == ''
    with self.assertRaises(OSError):
      dashkitd.open_port('', os.O_RDONLY)

  def test_replug_changes_the_number(self):
    self.plug(0, ('2341', '0043'))
    dashkit = self.plug(1)
    assert dashkitd.find_port() == '/dev/ttyACM1'
    dashkit.unlink()
    assert dashkitd.find_port() == ''
    self.plug(2)
    assert dashkitd.find_port() == '/dev/ttyACM2'

  def test_open(self):
    master, name = self.open_pty()
    port = dashkitd.open_port(name, os.O_WRONLY | os.O_NONBLOCK)
    self.addCleanup(os.close, port)
    os.write(port, b'L,1\n')
    assert os.read(master, 100) == b'L,1\n'

  def test_a_root_only_port(self, mocker):
    _, name = self.open_pty()
    real_open, owned = os.open, []

    def root_only(path, flags):
      if not owned:
        raise PermissionError
      return real_open(path, flags)
    mocker.patch.object(dashkitd.os, 'open', root_only)
    run = mocker.patch.object(dashkitd.subprocess, 'run')
    with self.assertRaises(OSError):  # no sudo here: the callers try again
      dashkitd.open_port(name, os.O_RDONLY)
    run.side_effect = lambda *_, **__: owned.append(True)
    os.close(dashkitd.open_port(name, os.O_RDONLY))
    assert run.call_args.args[0] == ['sudo', '-n', 'chown', str(os.getuid()), name]

  def test_boot_line_after_a_restart_on_a_new_number(self, mocker):
    master, name = self.open_pty()
    mocker.patch.object(dashkitd, 'find_port', side_effect=['', name])
    os.write(master, b'G,1,boot: reset=3\n')
    assert dashkitd.boot_line(time.monotonic() + 5) == '1,boot: reset=3'

  def test_a_port_that_cannot_be_set_up(self):
    port = self.tmp / 'port'
    port.touch()  # termios.error, as when the DashKit drops off right after the open
    before = glob.glob('/proc/self/fd/*')
    with self.assertRaises(OSError):
      dashkitd.open_port(str(port), os.O_RDONLY)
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
    f.write_bytes(b'x')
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

  def test_video_on_its_way_to_github_stays_until_space_runs_short(self):
    video = [self.segment(n, self.now - 2 * 86400) for n in range(1, 6)]
    sent = {(str(video[1]), 'user.github.upload'): str(video[1].stat().st_mtime_ns).encode()}
    self.enterContext(mock.patch.object(xattr_cache, '_getxattr', lambda path, name: sent.get((path, name))))
    self.enterContext(mock.patch.object(dashkitd.github_uploader.github_login, 'load', lambda: {'token': 'x'}))
    params = Params()
    params.put_bool("GithubUploads", True, block=True)
    params.put("GithubUploadVideo", 2, block=True)
    self.clean()
    assert video[0].exists() and not video[1].exists()
    with mock.patch.object(dashkitd, 'LOW_FREE', 1.0):
      self.clean()
    assert not video[0].exists()

  def test_short_of_space_what_github_has_goes_first(self):
    video = [self.segment(n, self.now - 3600) for n in range(1, 6)]
    self.enterContext(mock.patch.object(dashkitd.github_uploader, 'waiting', lambda params: [str(video[0])]))
    with mock.patch.object(dashkitd, 'LOW_FREE', 1.0), mock.patch.object(dashkitd.os, 'remove') as remove:
      dashkitd.clean_video(True)
    assert [c.args[0] for c in remove.call_args_list] == [str(video[1]), str(video[0])]

  def test_a_bookmark_made_after_a_pass_counts(self):
    video = [self.segment(n, self.now - 3600) for n in range(1, 6)]
    self.clean()
    self.marked.add(video[0].parent.name)
    for f in video:
      os.utime(f, (self.now - 2 * 86400, self.now - 2 * 86400))
    self.clean()
    assert video[0].exists() and not video[1].exists()
