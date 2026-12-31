import importlib.util
import os
import tempfile
from pathlib import Path
from typing import Any

import requests

from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.navd import home_link, home_routed
from openpilot.sunnypilot.navd.tests.test_tesla_route import FakeParams

KEY = bytes(range(16))
ADDRESS = "https://home.example/local/abc"
LINK = f"{ADDRESS}#AAECAwQFBgcICQoLDA0ODw"
SFU = {"latitude": 49.25, "longitude": -122.875}
GUILDFORD = {"latitude": 49.1875, "longitude": -122.8125}

spec = importlib.util.spec_from_file_location("comma_route", Path(__file__).parents[4] / "tools/home_route/comma_route.py")
assert spec is not None and spec.loader is not None
comma_route: Any = importlib.util.module_from_spec(spec)
spec.loader.exec_module(comma_route)


class FakeSession:
  def __init__(self, data: bytes = b"", status: int = 200):
    self.data, self.status_code = data, status
    self.asked: list[str] = []

  def get(self, address, **_):
    self.asked.append(address)
    return self

  def iter_content(self, size):
    return [self.data[i:i + size] for i in range(0, len(self.data), size)]

  def __enter__(self):
    return self

  def __exit__(self, *_):
    pass


class TestHomeLink(OpenpilotTestCase):
  def test_split(self):
    self.assertEqual(home_link.split_link(f" {LINK}\n"), (ADDRESS, KEY))
    self.assertEqual(home_link.split_link(LINK.removeprefix("https://")), (ADDRESS, KEY))
    for text in ("", ADDRESS, f"{ADDRESS}#AAEC", LINK.replace("https", "http"), LINK.replace("home", "me:pw@home"), "https://[x#AAECAwQFBgcICQoLDA0ODw"):
      self.assertIsNone(home_link.split_link(text), text)

  def test_only_its_owner_reads_it(self, monkeypatch):
    with tempfile.TemporaryDirectory() as folder:
      path = f"{folder}/home/link"
      monkeypatch.setattr(home_link, "LINK_PATH", path)
      self.assertIsNone(home_link.load_link())
      self.assertFalse(home_link.save_link(ADDRESS))
      self.assertTrue(home_link.save_link(LINK))
      self.assertEqual(os.stat(path).st_mode & 0o777, 0o600)
      self.assertEqual(home_link.load_link(), (ADDRESS, KEY))
      home_link.remove_link()
      home_link.remove_link()
      self.assertIsNone(home_link.load_link())


class TestFile(OpenpilotTestCase):
  def seal(self, *destination, now=1000.0):
    return comma_route.seal(KEY, list(destination), now)

  def read(self, data, status=200, now=1010.0):
    return home_routed.read_destination(FakeSession(data, status), ADDRESS, KEY, now)  # ty: ignore[invalid-argument-type]

  def test_round_trip(self):
    self.assertEqual(self.read(self.seal("49.25", "-122.875")), SFU)
    self.assertIsNone(self.read(self.seal("None", "None")))
    self.assertIsNone(self.read(self.seal()))

  def test_says_nothing_without_the_key(self):
    route, empty = self.seal("49.25", "-122.875"), self.seal()
    self.assertNotIn(b"49.25", route)
    self.assertEqual(len(route), len(empty))

  def test_bad_files(self):
    good = self.seal("49.25", "-122.875")
    for data, status, now in ((b"", 200, 1010.0), (b"<html>", 200, 1010.0), (good[:-1] + bytes([good[-1] ^ 1]), 200, 1010.0),
                              (good, 404, 1010.0),
                              (good, 200, 2000.0), (self.seal(), 200, 2000.0), (bytes(5000), 200, 1010.0), (self.seal("91", "0"), 200, 1010.0),
                              (self.seal("nan", "0"), 200, 1010.0)):
      with self.assertRaises(ValueError):
        self.read(data, status, now)

  def test_home_assistant_side(self):
    with tempfile.TemporaryDirectory() as folder:
      os.mkdir(f"{folder}/www")
      Path(folder, "comma_route.link").write_text(LINK + "\n")
      comma_route.main(folder, ["49.25", "-122.875"])
      self.assertEqual(os.listdir(f"{folder}/www"), ["abc"])
      self.assertEqual(home_routed.parse(Path(folder, "www/abc").read_bytes(), KEY, 0.0), SFU)


class TestHomeRoute(OpenpilotTestCase):
  def make(self, **values):
    params = FakeParams(**values)
    return home_routed.HomeRoute(params), params

  def test_follows_home(self):
    route, params = self.make()
    for destination, status in ((None, "no_route"), (SFU, "route"), (GUILDFORD, "route"), (None, "no_route")):
      route.on_answer(destination)
      self.assertEqual(params.get("NavDestination"), destination)
      self.assertEqual(params.get("HomeRouteStatus"), status)

  def test_put_back_after_a_stop_but_not_after_arriving(self):
    route, params = self.make()
    route.on_answer(SFU)
    params.remove("NavDestination")
    route.on_answer(SFU)
    self.assertIsNone(params.get("NavDestination"))
    params.put("IsOffroad", True)
    route.on_answer(SFU)
    self.assertEqual(params.get("NavDestination"), SFU)

  def test_the_car_goes_first(self):
    route, params = self.make()
    route.on_answer(SFU)
    params.put("TeslaRouteStatus", "route")  # the same place, from the car
    self.assertTrue(route.stand_back())
    self.assertEqual(params.get("NavDestination"), SFU)
    params.put("TeslaRouteStatus", "missed")
    self.assertFalse(route.stand_back())
    route.on_answer(GUILDFORD)
    params.put("TeslaRouteStatus", "no_route")
    self.assertTrue(route.stand_back())
    self.assertIsNone(params.get("NavDestination"))

  def test_short_outage(self):
    route, params = self.make()
    route.on_answer(SFU)
    for _ in range(home_routed.MAX_FAILURES - 1):
      route.on_failure(ValueError("status 502"))
    self.assertEqual(params.get("NavDestination"), SFU)
    route.on_failure(ValueError("status 502"))
    self.assertIsNone(params.get("NavDestination"))
    self.assertEqual(params.get("HomeRouteStatus"), "offline")

  def test_step(self, monkeypatch):
    route, params = self.make()
    session: Any = FakeSession()
    monkeypatch.setattr(home_routed, "load_link", lambda: None)
    home_routed.step(route, session, True)
    self.assertEqual((params.get("HomeRouteStatus"), session.asked), ("no_link", []))
    monkeypatch.setattr(home_routed, "load_link", lambda: (ADDRESS, KEY))
    session.data = comma_route.seal(KEY, ["49.25", "-122.875"], home_routed.time.time())
    home_routed.step(route, session, True)
    self.assertEqual((params.get("NavDestination"), session.asked), (SFU, [ADDRESS]))
    home_routed.step(route, session, False)
    self.assertEqual((params.get("HomeRouteStatus"), params.get("NavDestination"), session.asked), ("idle", None, [ADDRESS]))
    params.put("TeslaRouteStatus", "route")
    home_routed.step(route, session, True)
    self.assertEqual((params.get("HomeRouteStatus"), session.asked), ("standby", [ADDRESS]))

  def test_no_address_in_the_log(self, monkeypatch):
    route, _ = self.make()
    monkeypatch.setattr(home_routed, "load_link", lambda: (ADDRESS, KEY))
    lines: list[str] = []
    monkeypatch.setattr(home_routed.cloudlog, "warning", lines.append)

    def fail(*_, **__):
      raise requests.exceptions.InvalidURL(ADDRESS)
    session: Any = FakeSession()
    session.get = fail
    home_routed.step(route, session, True)
    self.assertEqual(lines, ["home route: InvalidURL"])
