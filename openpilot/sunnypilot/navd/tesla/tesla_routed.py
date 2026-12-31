#!/usr/bin/env python3
"""Takes the destination set in a Tesla over Bluetooth and writes it to NavDestination.

The car only answers with a destination for about half a second after it is set. While the route runs its
answer is too long for Bluetooth, so this keeps asking, and tells the driver when it missed the moment.
"""
import contextlib
import math
import os
import signal
import sys
import time

from cryptography.hazmat.primitives import serialization
from cryptography.hazmat.primitives.asymmetric import ec
from opendbc.car.vin import is_valid_vin

from openpilot.cereal import messaging
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.common.utils import atomic_write
from openpilot.sunnypilot.navd.tesla.link import CarLink, find_car, open_socket
from openpilot.sunnypilot.navd.tesla.protocol import AnswerTooLong, Car, CarError, NotPaired, local_name, pair_request, pair_result, public_bytes

KEY_PATH = "/data/tools/tesla-ble/key.pem"
VIN_PATH = "/data/tools/tesla-ble/vin"
STATUS_KEY, PAIR_KEY, ADDRESS_KEY = "TeslaRouteStatus", "TeslaRoutePair", "TeslaRouteAddress"

SCAN_TIME = 10.0  # s
PAIR_TIME = 60.0
READ_WAIT = 0.05  # between reads: the destination is there for one or two of them
RETRY_WAIT = 2.0
POLL_WAIT = 0.1
REFUSED_WAIT = 60.0  # after the car didn't know the key
MAX_FAILURES = 3  # in a row, before the driver is told and the car is looked for again
MAX_GAP = 30.0  # without an answer, after which the route may be another one
GONE_READS = 2  # answers without a destination before the route counts as over
VIN_MESSAGE, VIN_BUS = 0x405, 1
VIN_TIME = 3.0  # s
POWER_MESSAGE, POWER_BUS = 0x221, 0
POWER_ACCESSORY = 2  # the screen is on
POWER_TIMEOUT = 60.0  # s without the message


def save(path: str, data: bytes):
  os.makedirs(os.path.dirname(path), mode=0o700, exist_ok=True)
  with atomic_write(path, "wb", overwrite=True) as f:  # only its owner can read it
    f.write(data)


def load_key() -> ec.EllipticCurvePrivateKey | None:
  try:
    with open(KEY_PATH, "rb") as f:
      key = serialization.load_pem_private_key(f.read(), None)
  except (OSError, ValueError):
    return None
  return key if isinstance(key, ec.EllipticCurvePrivateKey) else None


def create_key() -> ec.EllipticCurvePrivateKey:
  key = ec.generate_private_key(ec.SECP256R1())
  save(KEY_PATH, key.private_bytes(serialization.Encoding.PEM, serialization.PrivateFormat.PKCS8, serialization.NoEncryption()))
  return key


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


def get_vin(bus: CanReader) -> str | None:
  """While parked, the panda may not listen to the bus with the VIN: use the one from last time."""
  saved = None
  with contextlib.suppress(OSError):
    with open(VIN_PATH) as f:
      saved = f.read().strip()
  vin = bus.read_vin()
  if vin is None:
    return saved if saved is not None and is_valid_vin(saved) else None
  if vin != saved:
    with contextlib.suppress(OSError):
      save(VIN_PATH, vin.encode())
  return vin


class Route:
  """Keeps NavDestination in step with the car's answers."""

  def __init__(self, params):
    self._params = params
    self._destination: dict[str, float] | None = None
    self._empty = 0
    self._last_answer = 0.0
    self._status: str | None = None

  def set_status(self, status: str):
    if status != self._status:
      self._status = status
      self._params.put(STATUS_KEY, status)

  def on_destination(self, destination: tuple[float, float] | None, now: float):
    self._last_answer = now
    if destination is not None:
      self._empty = 0
      new = {"latitude": destination[0], "longitude": destination[1]}
      if new != self._destination:
        self._destination = new
        self._params.put("NavDestination", self._destination)
      self.set_status("route")
      return
    self._empty += 1
    if self._empty >= GONE_READS:
      self.clear()
      self.set_status("no_route")

  def on_running(self, now: float):
    """A route runs, but the car can't say where to."""
    if now - self._last_answer > MAX_GAP:
      self.clear()
    self._last_answer = now
    self._empty = 0
    if self._destination is not None and self._params.get_bool("IsOffroad") and self._params.get("NavDestination") is None:
      self._params.put("NavDestination", self._destination)  # a stop on the way cleared it
    self.set_status("route" if self._destination is not None else "missed")

  def on_failure(self, status: str):
    if self._destination is None:
      self.set_status(status)

  def clear(self):
    # another source may have set its own since
    if self._destination is not None and self._params.get("NavDestination") == self._destination:
      self._params.remove("NavDestination")
    self._destination = None


class Reader:
  def __init__(self, params, vin: str, bus: CanReader):
    self._params = params
    self._vin = vin
    self._bus = bus
    self._route = Route(params)
    self._address: tuple[str, int] | None = None
    self._key = load_key()
    self._failures = 0
    self._refused_until = 0.0
    self._route.set_status("searching")

  def close(self):
    self._route.clear()
    self._params.remove(PAIR_KEY)

  def step(self):
    """One connection to the car, for as long as it lasts."""
    if self._phone_wanted():
      return
    pair = self._params.get_bool(PAIR_KEY)
    if not pair and (self._key is None or time.monotonic() < self._refused_until):
      self._route.set_status("not_paired")
      return
    link = None
    try:
      if self._address is None:
        self._address = find_car(local_name(self._vin), SCAN_TIME)
        # bluetooth_manager must not take the car for a phone
        self._params.put(ADDRESS_KEY, self._address[0], block=True)
      link = CarLink(open_socket(*self._address))
      if pair:
        self._pair(link)
      self._read(link)
    except NotPaired:
      self._route.set_status("not_paired")
      self._refused_until = time.monotonic() + REFUSED_WAIT
    except (CarError, OSError, ValueError) as e:
      cloudlog.warning(f"tesla route: {type(e).__name__} {e}")
      self._on_failure(link is not None)
    finally:
      if link is not None:
        link.close()

  def _phone_wanted(self) -> bool:
    # the kernel doesn't advertise during a connection, so a new phone couldn't find the comma
    return (self._params.get("SunnylinkLocalConnectPhoneWindow") or {}).get("state", "closed") != "closed"

  def _on_failure(self, connected: bool):
    self._failures += 1
    if self._failures >= MAX_FAILURES:
      self._failures = 0
      self._address = None
      self._params.remove(PAIR_KEY)
      self._vin = get_vin(self._bus) or self._vin  # the saved one can be another car's
      phone = (self._params.get("SunnylinkLocalBluetoothStatus") or {}).get("connected")
      self._route.on_failure("no_answer" if connected else "phone" if phone else "no_car")

  def _pair(self, link: CarLink):
    self._params.remove(PAIR_KEY)
    self._route.set_status("pairing")
    self._key = load_key() or create_key()
    link.send(pair_request(public_bytes(self._key)))
    deadline = time.monotonic() + PAIR_TIME
    while (left := deadline - time.monotonic()) > 0:
      raw = link.receive(left)
      if raw is not None and (result := pair_result(raw)) is not None:
        cloudlog.warning(f"tesla route: key {'added' if result else 'refused'}")
        return

  def _read(self, link: CarLink):
    assert self._key is not None
    tesla = Car(link, self._key, self._vin)
    tesla.handshake()
    while self._bus.in_use() and not self._phone_wanted():
      try:
        self._route.on_destination(tesla.destination(), time.monotonic())
      except AnswerTooLong:
        self._route.on_running(time.monotonic())
      self._failures = 0
      link.idle(READ_WAIT)


def main():
  # also ends a wait for the car
  for sig in (signal.SIGINT, signal.SIGTERM):
    signal.signal(sig, lambda *_: sys.exit(0))

  params, bus = Params(), CanReader()
  reader = None
  try:
    while True:
      if bus.in_use():
        if reader is not None:
          reader.step()
        elif (vin := get_vin(bus)) is not None:
          reader = Reader(params, vin, bus)
          continue
        else:
          params.put(STATUS_KEY, "no_vin")
        bus.wait(RETRY_WAIT)
      elif params.get(STATUS_KEY) is not None:
        if reader is not None:
          reader.close()
          reader = None
        params.remove(STATUS_KEY)
      time.sleep(POLL_WAIT)
  finally:
    if reader is not None:
      reader.close()
    params.remove(STATUS_KEY)


if __name__ == "__main__":
  main()
