import math
import time

from opendbc.car.vin import is_valid_vin

from openpilot.cereal import messaging

VIN_MESSAGE, VIN_BUS = 0x405, 1
VIN_TIME = 3.0  # s
POWER_MESSAGE, POWER_BUS = 0x221, 0
POWER_ACCESSORY = 2  # the screen is on
POWER_TIMEOUT = 60.0  # s without the message
POLL_WAIT = 0.1


class CanReader:
  """What the car says about itself on CAN."""

  def __init__(self):
    self._sock = messaging.sub_sock("can", conflate=True)
    self._last_used = -math.inf

  def _read(self) -> list:
    msg = messaging.recv_one_or_none(self._sock)
    return [] if msg is None else [can for can in msg.can if len(can.dat) == 8]

  def in_use(self) -> bool:
    """Whether someone is in the car. The comma itself only starts with the first shift out of Park, after the route is set."""
    for can in self._read():
      if can.address == POWER_MESSAGE and can.src == POWER_BUS:
        self._last_used = time.monotonic() if (can.dat[0] >> 5) & 3 >= POWER_ACCESSORY else -math.inf
    return time.monotonic() - self._last_used < POWER_TIMEOUT

  def wait(self, seconds: float):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
      self.in_use()  # only one in a few reads has the message
      time.sleep(POLL_WAIT)

  def read_vin(self) -> str | None:
    """The car sends it in three parts. CarParams doesn't have it for Teslas."""
    parts: dict[int, bytes] = {}
    deadline = time.monotonic() + VIN_TIME
    while time.monotonic() < deadline:
      parts.update({can.dat[0]: bytes(can.dat) for can in self._read() if can.address == VIN_MESSAGE and can.src == VIN_BUS})
      if parts.keys() >= {0x10, 0x11, 0x12}:
        vin = (parts[0x10][5:] + parts[0x11][1:] + parts[0x12][1:]).decode(errors="replace")
        return vin if is_valid_vin(vin) else None
      time.sleep(0.005)
    return None
