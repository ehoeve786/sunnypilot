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
    dashkitd.ota(conn, -1)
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
