import hashlib
import socket
import tempfile
import threading
import time
from unittest import mock

from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.dashkit import dashkitd

TOKEN = b'right-token'
IMAGE = b'\xe9' + bytes(63)


def request(token=TOKEN, size=len(IMAGE)):
  return b'OTA %d %s %s\n' % (size, hashlib.sha256(IMAGE).hexdigest().encode(), token)


class TestDashKitInstalls(OpenpilotTestCase):
  def setup_method(self):
    Params().put_bool("IsOffroad", True)
    dashkitd.refused_t = -dashkitd.LOCKOUT
    self.token_file = tempfile.NamedTemporaryFile()
    self.addCleanup(self.token_file.close)
    self.token_file.write(TOKEN + b'\n')
    self.token_file.flush()
    token_path = mock.patch.object(dashkitd, 'TOKEN', self.token_file.name)
    token_path.start()
    self.addCleanup(token_path.stop)

  def install(self, sent=b'', feed=None):
    """One install request: returns the reader's first answer line and how long it was held."""
    client, conn = socket.socketpair()
    self.addCleanup(client.close)
    client.sendall(sent)
    feeder = threading.Thread(target=feed, args=(client,)) if feed else None
    if feeder:
      feeder.start()
    t = time.monotonic()
    dashkitd.ota(conn, -1)
    held = time.monotonic() - t
    if feeder:
      feeder.join()
    with client.makefile('rb') as answers:
      return answers.readline().decode().strip(), held

  def test_refused_while_the_car_is_on(self):
    Params().put_bool("IsOffroad", False)
    answer, held = self.install()  # nothing sent: the reader must not wait for it
    assert answer == 'R no installs while the car is on' and held < 0.5

  def test_wrong_token_locks_installs_out(self):
    assert self.install(request(b'wrong-token'))[0] == 'R wrong install token'
    answer, held = self.install()
    assert answer.startswith('R wait') and held < 0.5
    # the right token gets through again once the lockout is over
    dashkitd.refused_t -= dashkitd.LOCKOUT
    assert self.install(request(size=dashkitd.SLOT + 1))[0].startswith('R the image must be')

  def test_right_token_reaches_the_image(self):
    assert self.install(request(size=dashkitd.SLOT + 1))[0].startswith('R the image must be')
    assert self.install(request() + IMAGE[:-1], feed=lambda c: c.shutdown(socket.SHUT_WR))[0] == 'S'

  def test_slow_client_is_cut_off(self):
    def dribble(client):
      for b in request():
        try:
          client.sendall(bytes([b]))
        except OSError:
          return
        time.sleep(0.5)
    answer, held = self.install(feed=dribble)
    assert answer == 'R not an install request' and held < dashkitd.REQUEST_WAIT + 0.5
    answer, held = self.install(b'garbage\n')
    assert answer.startswith('R wait') and held < 0.5

  def test_no_token_on_the_comma(self, mocker):
    mocker.patch.object(dashkitd, 'TOKEN', self.token_file.name + '.missing')
    assert self.install(request())[0].startswith('R no install token')
