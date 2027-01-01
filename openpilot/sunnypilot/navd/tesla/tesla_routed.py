#!/usr/bin/env python3
"""Takes the destination set in a Tesla over Bluetooth and writes it to NavDestination.

The car only answers with a destination for about half a second after it is set. While the route runs its
answer is too long for Bluetooth, so this keeps asking, and tells the driver when it missed the moment.
"""
import contextlib
import signal
import sys
import time

from cryptography.hazmat.primitives import serialization
from cryptography.hazmat.primitives.asymmetric import ec
from opendbc.car.vin import is_valid_vin

from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.navd.private_file import save
from openpilot.sunnypilot.navd.route_source import RouteSource
from openpilot.sunnypilot.navd.tesla.can_reader import POLL_WAIT, CanReader
from openpilot.sunnypilot.navd.tesla.link import CarLink, RadioBusy, find_car, open_socket, power_off_radio
from openpilot.sunnypilot.navd.tesla.protocol import AnswerTooLong, Car, CarError, NotPaired, local_name, pair_request, pair_result, public_bytes

KEY_PATH = "/data/tools/tesla-ble/key.pem"
VIN_PATH = "/data/tools/tesla-ble/vin"
STATUS_KEY, PAIR_KEY, ADDRESS_KEY = "TeslaRouteStatus", "TeslaRoutePair", "TeslaRouteAddress"

SCAN_TIME = 10.0  # s
PAIR_TIME = 60.0
READ_WAIT = 0.05  # between reads: the destination is there for one or two of them
RETRY_WAIT = 2.0
REFUSED_WAIT = 60.0  # after the car didn't know the key
MAX_FAILURES = 3  # in a row, before the driver is told and the car is looked for again
MAX_BUSY = 2  # in a row, before the radio is powered off
POWER_OFF_WAIT = 60.0  # until the next time
MAX_GAP = 30.0  # without an answer, after which the route may be another one
GONE_READS = 2  # answers without a destination before the route counts as over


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


class Route(RouteSource):
  """Keeps NavDestination in step with the car's answers."""

  def __init__(self, params):
    super().__init__(params, STATUS_KEY)
    self._empty = 0
    self._last_answer = 0.0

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

  def on_failure(self, status: str, now: float):
    if self._destination is None or now - self._last_answer > MAX_GAP:
      self.clear()
      self.set_status(status)


class Reader:
  def __init__(self, params, vin: str, bus: CanReader):
    self._params = params
    self._vin = vin
    self._bus = bus
    self._route = Route(params)
    self._address: tuple[str, int] | None = None
    self._key = load_key()
    self._failures = 0
    self._busy = 0
    self._power_off_after = 0.0
    self._refused_until = 0.0
    self._route.set_status("searching")

  def close(self):
    self._route.clear()
    self._params.remove(PAIR_KEY)

  def step(self):
    """One connection to the car, for as long as it lasts."""
    if self._phone_wanted():
      self._route.on_failure("phone", time.monotonic())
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
      sock = open_socket(*self._address)
      self._busy = 0
      link = CarLink(sock)
      if pair:
        self._pair(link)
      self._read(link)
    except NotPaired:
      self._route.set_status("not_paired")
      self._refused_until = time.monotonic() + REFUSED_WAIT
    except (CarError, OSError, ValueError) as e:
      cloudlog.warning(f"tesla route: {type(e).__name__} {e}")
      self._busy = self._busy + 1 if isinstance(e, RadioBusy) else 0
      if self._busy >= MAX_BUSY and time.monotonic() >= self._power_off_after and self._free_radio():
        self._failures = 0  # the car gets new tries
      else:
        self._on_failure(link is not None)
    finally:
      if link is not None:
        link.close()

  def _phone_wanted(self) -> bool:
    # the kernel doesn't advertise during a connection, so a new phone couldn't find the comma
    return (self._params.get("SunnylinkLocalConnectPhoneWindow") or {}).get("state", "closed") != "closed"

  def _free_radio(self) -> bool:
    self._busy = 0
    try:
      if not power_off_radio(self._params.get(ADDRESS_KEY)):
        return False  # a phone is connected
    except CarError as e:
      cloudlog.warning(f"tesla route: {e}")
      return False
    cloudlog.warning("tesla route: powered the radio off, it stayed busy")
    self._power_off_after = time.monotonic() + POWER_OFF_WAIT
    return True

  def _on_failure(self, connected: bool):
    self._failures += 1
    if self._failures >= MAX_FAILURES:
      self._failures = 0
      self._address = None
      self._params.remove(PAIR_KEY)
      self._vin = get_vin(self._bus) or self._vin  # the saved one can be another car's
      phone = (self._params.get("SunnylinkLocalBluetoothStatus") or {}).get("connected")
      self._route.on_failure("no_answer" if connected else "phone" if phone else "no_car", time.monotonic())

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
