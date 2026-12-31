#!/usr/bin/env python3
"""Takes the car's destination from a small file that Home Assistant keeps, and writes it to NavDestination.

A backup for tesla_routed: it stands back while the car itself answers over Bluetooth.
No Tesla, Tessie or Home Assistant login is on this device, see tools/home_route.
"""
import json
import signal
import sys
import time

import requests
from cryptography.exceptions import InvalidTag
from cryptography.hazmat.primitives.ciphers.aead import AESGCM

from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.navd.home_link import load_link
from openpilot.sunnypilot.navd.tesla.tesla_routed import CanReader

STATUS_KEY, CAR_STATUS_KEY = "HomeRouteStatus", "TeslaRouteStatus"
CAR_ANSWERS = ("route", "no_route")  # Bluetooth knows for sure

READ_WAIT = 10.0  # s, Home Assistant asks Tessie this often
TIMEOUT = 5.0
MAX_AGE = 180.0  # it writes the file every minute
MAX_SIZE = 1000  # bytes
MAX_FAILURES = 6  # in a row, before the route counts as unknown


def read_destination(session: requests.Session, address: str, key: bytes, now: float) -> dict[str, float] | None:
  """None without a route. Raises ValueError or RequestException."""
  with session.get(address, timeout=TIMEOUT, allow_redirects=False, stream=True, headers={"Cache-Control": "no-cache"}) as response:
    if response.status_code != 200:
      raise ValueError(f"status {response.status_code}")
    data = b""
    for chunk in response.iter_content(MAX_SIZE):
      data += chunk
      if len(data) > MAX_SIZE:
        raise ValueError("too long")
  return parse(data, key, now)


def parse(data: bytes, key: bytes, now: float) -> dict[str, float] | None:
  try:
    answer = json.loads(AESGCM(key).decrypt(data[:12], data[12:], None))
    fresh = now - float(answer["time"]) <= MAX_AGE
    latitude, longitude = (float(answer[name]) for name in ("latitude", "longitude")) if "latitude" in answer else (None, None)
  except (InvalidTag, ValueError, TypeError, KeyError):
    raise ValueError("not a destination") from None  # json's own error holds the text
  if not fresh:
    raise ValueError("too old")
  if latitude is None or longitude is None:
    return None
  if not (abs(latitude) <= 90 and abs(longitude) <= 180):  # also NaN
    raise ValueError("not a destination")
  return {"latitude": latitude, "longitude": longitude}


class HomeRoute:
  """Keeps NavDestination in step with home, unless the car itself answers."""

  def __init__(self, params):
    self._params = params
    self._destination: dict[str, float] | None = None
    self._status: str | None = None
    self._failures = 0

  def set_status(self, status: str):
    if status != self._status:
      self._status = status
      self._params.put(STATUS_KEY, status)

  def stand_back(self) -> bool:
    """Whether the car itself answers over Bluetooth."""
    status = self._params.get(CAR_STATUS_KEY)
    if status not in CAR_ANSWERS:
      return False
    if status == "route":
      self._destination = None  # NavDestination is the car's now, maybe with the same value
    self.clear()
    self._failures = 0
    self.set_status("standby")
    return True

  def on_answer(self, destination: dict[str, float] | None):
    self._failures = 0
    if destination is None:
      self.clear()
      self.set_status("no_route")
      return
    # a stop on the way clears NavDestination, and so does arriving: only the first is put back
    cleared = self._params.get_bool("IsOffroad") and self._params.get("NavDestination") is None
    if destination != self._destination or cleared:
      self._destination = destination
      self._params.put("NavDestination", destination)
    self.set_status("route")

  def on_failure(self):
    self._failures += 1
    if self._failures >= MAX_FAILURES:
      self.clear()
      self.set_status("offline")

  def clear(self):
    # another source may have set its own since
    if self._destination is not None and self._params.get("NavDestination") == self._destination:
      self._params.remove("NavDestination")
    self._destination = None


def step(route: HomeRoute, session: requests.Session):
  link = load_link()
  if link is None:
    route.clear()
    route.set_status("no_link")
  elif not route.stand_back():
    try:
      destination = read_destination(session, *link, time.time())
    except (requests.RequestException, ValueError) as e:
      # requests' messages hold the address
      cloudlog.warning(f"home route: {e if type(e) is ValueError else type(e).__name__}")
      route.on_failure()
      return
    if not route.stand_back():  # the car may have answered since
      route.on_answer(destination)


def main():
  for sig in (signal.SIGINT, signal.SIGTERM):
    signal.signal(sig, lambda *_: sys.exit(0))

  params, bus = Params(), CanReader()
  route = HomeRoute(params)
  session = requests.Session()
  try:
    while True:
      if bus.in_use():
        step(route, session)
      else:
        route.clear()
        route.set_status("idle" if load_link() is not None else "no_link")
      bus.wait(READ_WAIT)
  finally:
    route.clear()
    params.remove(STATUS_KEY)


if __name__ == "__main__":
  main()
