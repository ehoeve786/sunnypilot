import contextlib
from collections import deque
from types import SimpleNamespace
from unittest import mock

from jeepney.low_level import HeaderFields, MessageType

from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.system import wifi_watchdog
from openpilot.system.ui.lib.networkmanager import NMDeviceState, NMDeviceStateReason

DOWN, JOINING, UP = NMDeviceState.DISCONNECTED, NMDeviceState.CONFIG, NMDeviceState.ACTIVATED
LOGIN_FAILED = (NMDeviceState.FAILED, NMDeviceState.NEED_AUTH, NMDeviceStateReason.NO_SECRETS)
OUT_OF_RANGE = (NMDeviceState.FAILED, NMDeviceState.ACTIVATED, NMDeviceStateReason.SSID_NOT_FOUND)


class Done(BaseException):
  pass


class FakeNetworkManager:
  """Each step is the device's state when it's asked for, or that and a state change signaled just before."""
  def __init__(self, steps, errors):
    self.steps = deque(steps)
    self.errors = list(errors)
    self.now = 0.0
    self.calls = []
    self.changes = deque()

  def filter(self, rule, bufsize):
    return contextlib.nullcontext(self.changes)

  def sleep(self, seconds):
    self.now += seconds

  def send_and_get_reply(self, msg, timeout):
    method = msg.header.fields[HeaderFields.member]
    if method in self.errors:
      self.errors.remove(method)
      return SimpleNamespace(header=SimpleNamespace(message_type=MessageType.error, fields={}), body=(f'{method} failed',))
    body = ()
    if method == 'GetDeviceByIpIface':
      body = ('/device',)
    elif method == 'Get':
      if not self.steps:
        raise Done
      step = self.steps.popleft()
      state, change = step if isinstance(step, tuple) else (step, None)
      if change is not None:
        self.changes.append(SimpleNamespace(body=change))
      body = (('u', state),)
    elif method != 'AddMatch':
      self.calls.append((self.now, method))
    return SimpleNamespace(header=SimpleNamespace(message_type=MessageType.method_return), body=body)


class TestWifiWatchdog(OpenpilotTestCase):
  def run_watchdog(self, steps, errors=()):
    """Returns when it asked for a scan and when it allowed logins."""
    nm = FakeNetworkManager(steps, errors)
    with mock.patch.object(wifi_watchdog, 'open_dbus_connection', return_value=contextlib.nullcontext(nm)), \
         mock.patch.object(wifi_watchdog, 'time', SimpleNamespace(monotonic=lambda: nm.now, sleep=nm.sleep)), \
         mock.patch.object(wifi_watchdog, 'cloudlog') as self.cloudlog, self.assertRaises(Done):
      wifi_watchdog.main()
    registered = [t for t, method in nm.calls if method == 'Register']
    assert registered == [t for t, method in nm.calls if method == 'Unregister']
    return [t for t, method in nm.calls if method == 'RequestScan'], registered

  def test_scans_only_while_disconnected(self):
    scans, _ = self.run_watchdog([UP, UP, DOWN, DOWN, JOINING, JOINING, UP, UP, DOWN])
    assert scans == [20, 30, 80]

  def test_allows_logins_once_without_a_failure(self):
    _, allowed = self.run_watchdog([DOWN, (DOWN, OUT_OF_RANGE)] + [DOWN] * 50 + [UP] * 50)
    assert allowed == [0]

  def test_allows_logins_after_each_failed_one(self):
    _, allowed = self.run_watchdog([UP, (DOWN, LOGIN_FAILED), DOWN, DOWN, (DOWN, LOGIN_FAILED), DOWN, DOWN])
    assert allowed == [0, 30, 60]

  def test_allows_logins_while_on_another_network(self):
    _, allowed = self.run_watchdog([UP, (UP, LOGIN_FAILED), UP, UP])
    assert allowed == [0, 30]

  def test_goes_on_after_errors(self):
    scans, allowed = self.run_watchdog([DOWN] * 4, errors=['GetDeviceByIpIface', 'RequestScan'])
    assert scans == [20, 30, 40]
    assert allowed == [20]
    assert self.cloudlog.exception.call_count == 2
