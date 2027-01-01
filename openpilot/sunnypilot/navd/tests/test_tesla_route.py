import contextlib
import hashlib
import hmac
import os
import socket
import struct
import tempfile
import threading
from types import SimpleNamespace
from typing import Any

from cryptography.hazmat.primitives.asymmetric import ec
from cryptography.hazmat.primitives.ciphers.aead import AESGCM
from jeepney import HeaderFields, new_error, new_method_return

from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.navd.tesla import can_reader, link as car_link, protocol, tesla_routed
from openpilot.sunnypilot.navd.tesla.link import CarLink, RadioBusy, RX_UUID, TX_UUID
from openpilot.sunnypilot.navd.tesla.protocol import (AnswerTooLong, Car, CarError, Message, NotPaired, Reassembler, Session,
                                                      field, fixed32, local_name, metadata, pair_request, pair_result, public_bytes, to_chunks)

# the example in Tesla's pkg/protocol/protocol.md, with its published test keys
VIN = "5YJ30123456789ABC"
CLIENT_KEY = ec.derive_private_key(0x2538CDC29A97C19C1E99A637D6CF4F8C970C118B56EDE1E6323E6D162C4B30DB, ec.SECP256R1())
SESSION_INFO = bytes.fromhex("0806124104c7a1f47138486aa4729971494878d33b1a24e39571f748a6e16c5955b3d877d3a6aaa0e955166474af5d32c410f439a2234137ad1bb085fd" +
                             "4e8813c958f11d971a104c463f9cc0d3d26906e982ed224adde6255a0a0000")
SESSION_TAG = bytes.fromhex("996c1fe38331be138f8039c194b14db2198846ed7d8251e6749284d7b32ea002")
SESSION_UUID = bytes.fromhex("1588d5a30eabc6f8fc9a951b11f6fd11")
SHARED_KEY = bytes.fromhex("1b2fce19967b79db696f909cff89ea9a")
SFU = (49.25, -122.875)
EPOCH = bytes(range(16))
CAR, PHONE = "AA:BB:CC:DD:EE:FF", "11:22:33:44:55:66"


class FakeCar:
  """The car's side of the protocol. It answers each read with the next route: a destination, None, or 'running'."""

  def __init__(self, routes=(), paired=True):
    self.routes, self.paired = list(routes), paired
    self.key = ec.generate_private_key(ec.SECP256R1())
    self.shared = b""
    self.counter = 0
    self.faults: list[int] = []
    self.tamper = False
    self.requests: list[bytes] = []

  def answer(self, raw: bytes) -> list[bytes]:
    message: Any = Message(raw)
    if message.get_bytes(7) is None:
      self.paired = True
      self.requests.append(b"pair")
      return [field(4, field(1, 1)), field(4, field(3, field(1, 0)))]
    address, uuid = message.sub(7).get_bytes(2), message.get_bytes(51)
    head = field(6, field(2, address)) + field(7, field(1, protocol.INFOTAINMENT)) + field(50, uuid)
    if hello := message.sub(14):
      if not self.paired:
        return [head + field(15, field(5, 1))]
      peer = ec.EllipticCurvePublicKey.from_encoded_point(ec.SECP256R1(), hello.get_bytes(1))
      self.shared = hashlib.sha1(self.key.exchange(ec.ECDH(), peer)).digest()[:16]
      return [head + self.session_info(uuid)]

    if self.faults:
      return [head + field(12, field(1, 2) + field(2, self.faults.pop(0))) + self.session_info(uuid)]
    if not self.routes:
      raise CarError("connection lost")
    route = self.routes.pop(0)
    gcm = message.sub(13).sub(5)
    assert gcm.get_int(3) > self.counter
    self.counter = gcm.get_int(3)
    aad = metadata((0, b"\x05"), (1, b"\x03"), (2, VIN.encode()), (3, EPOCH), (4, gcm.get_fixed32(4)), (5, self.counter), (7, 2))
    self.requests.append(AESGCM(self.shared).decrypt(gcm.get_bytes(2), message.get_bytes(10) + gcm.get_bytes(5), hashlib.sha256(aad).digest()))
    if route == "running":
      return [head + field(12, field(1, 2) + field(2, 25))]
    drive = b""
    if route:
      drive = field(7, b"SFU") + field(12, varfloat(1, route[0]) + varfloat(2, route[1]))
    aad = metadata((0, b"\x09"), (1, b"\x03"), (2, VIN.encode()), (5, 1), (7, 0), (8, b"\x05" + gcm.get_bytes(5)), (9, 0))
    nonce = bytes(12)
    sealed = AESGCM(self.shared).encrypt(nonce, field(2, field(5, drive)), hashlib.sha256(aad).digest())
    if self.tamper:
      sealed = bytes([sealed[0] ^ 1]) + sealed[1:]
    return [head + field(10, sealed[:-16]) + field(13, field(9, field(1, nonce) + field(2, 1) + field(3, sealed[-16:])))]

  def session_info(self, uuid: bytes) -> bytes:
    info = field(1, self.counter) + field(2, public_bytes(self.key)) + field(3, EPOCH) + fixed32(4, 1000)
    key = hmac.digest(self.shared, b"session info", "sha256")
    tag = hmac.digest(key, metadata((0, b"\x06"), (2, VIN.encode()), (6, uuid)) + info, "sha256")
    return field(15, info) + field(13, field(6, field(1, tag)))


def varfloat(number: int, value: float) -> bytes:
  return protocol.varint(number << 3 | 5) + struct.pack("<f", value)


class MemoryLink:
  def __init__(self, tesla: FakeCar):
    self.tesla, self.inbox = tesla, []

  def send(self, message):
    self.inbox = self.tesla.answer(message)

  def receive(self, _timeout):
    return self.inbox.pop(0) if self.inbox else None

  def idle(self, _seconds):
    pass

  def close(self):
    pass


class TestProtocol(OpenpilotTestCase):
  def test_tesla_example(self):
    session = Session(CLIENT_KEY, VIN)
    session.update(SESSION_INFO, SESSION_TAG, SESSION_UUID, 100.0)
    self.assertEqual(session._shared, SHARED_KEY)
    for info, tag, vin in ((SESSION_INFO, bytes(32), VIN), (SESSION_INFO[:-1] + b"\x01", SESSION_TAG, VIN), (SESSION_INFO, SESSION_TAG, VIN[:-1] + "D")):
      with self.assertRaises(CarError):
        Session(CLIENT_KEY, vin).update(info, tag, SESSION_UUID, 0.0)

  def test_local_name(self):
    self.assertEqual(local_name("5YJS0000000000000"), "S1a87a5a75f3df858C")

  def test_only_asks_for_the_read_only_role(self):
    message: Any = Message(pair_request(bytes(65)))
    signed = message.sub(1)
    operation: Any = Message(signed.get_bytes(2)).sub(16)
    self.assertEqual(operation.sub(5).get_int(4), 5)  # ROLE_VEHICLE_MONITOR
    self.assertEqual(signed.get_int(3), 2)  # needs the key card

  def test_pair_result(self):
    self.assertIsNone(pair_result(field(4, field(1, 1))))
    self.assertTrue(pair_result(field(4, field(3, field(1, 0)))))
    self.assertIs(pair_result(field(4, field(1, 2) + field(3, field(1, 25)))), False)
    self.assertIsNone(pair_result(b"\x08"))

  def test_framing(self):
    chunks = to_chunks(bytes(range(200)), 20)
    reassembler = Reassembler()
    self.assertEqual([message for chunk in chunks for message in reassembler.feed(chunk, 1.0)], [bytes(range(200))])
    self.assertEqual(reassembler.feed(b"\x00\x05ab", 2.0), [])
    self.assertEqual(reassembler.feed(b"\x00\x02ok", 4.0), [b"ok"])  # the old half message is dropped

  def test_malformed(self):
    for data in ("08", "0aff", "0a05ab", "25ab", "0b", "00", "08" + "ff" * 11):
      with self.assertRaises(ValueError):
        Message(bytes.fromhex(data))


class TestCar(OpenpilotTestCase):
  def connect(self, tesla):
    client = Car(MemoryLink(tesla), CLIENT_KEY, VIN)
    client.handshake(timeout=0.2)
    return client

  def test_reads_the_destination(self):
    tesla = FakeCar([SFU, None, "running"])
    client = self.connect(tesla)
    self.assertEqual(client.destination(0.2), SFU)
    self.assertIsNone(client.destination(0.2))
    with self.assertRaises(AnswerTooLong):
      client.destination(0.2)
    self.assertEqual(set(tesla.requests), {protocol.DRIVE_REQUEST})

  def test_retries(self):
    tesla = FakeCar([SFU])
    client = self.connect(tesla)
    tesla.faults = [6, 17]
    self.assertEqual(client.destination(1.0), SFU)

  def test_unknown_key(self):
    with self.assertRaises(NotPaired):
      self.connect(FakeCar(paired=False))

  def test_answer_from_another_car(self):
    tesla = FakeCar([SFU])
    client = self.connect(tesla)
    tesla.tamper = True
    with self.assertRaises(CarError):
      client.destination(0.2)


class TestLink(OpenpilotTestCase):
  """CarLink against a small attribute server on the other end of a socket pair."""

  def serve(self, sock, tesla):
    reassembler = Reassembler()
    services = [(2, 3, 0x08, TX_UUID), (4, 5, 0x20, RX_UUID)]  # declaration, value, properties
    while packet := sock.recv(1024):
      kind = packet[0]
      if kind == 2:
        sock.send(struct.pack("<BH", 3, 60))
      elif kind == 8:
        start = struct.unpack_from("<H", packet, 1)[0]
        found = next((s for s in services if s[0] >= start), None)
        if found is None:
          sock.send(struct.pack("<BBHB", 1, 8, start, 10))
        else:
          sock.send(struct.pack("<BBHBH", 9, 21, found[0], found[2], found[1]) + found[3].bytes[::-1])
      elif kind == 4:
        sock.send(struct.pack("<BBHH", 5, 1, 6, 0x2902))
      elif kind == 0x12:
        handle = struct.unpack_from("<H", packet, 1)[0]
        sock.send(b"\x13")
        if handle == 6:
          self.assertEqual(packet[3:], b"\x02\x00")
        elif handle == 3:
          self.assertLessEqual(len(packet), 60)
          for message in reassembler.feed(packet[3:], 0.0):
            for answer in tesla.answer(message):
              for chunk in to_chunks(answer, 57):
                sock.send(struct.pack("<BH", 0x1d, 5) + chunk)
                self.assertEqual(sock.recv(1024), b"\x1e")

  def test_reads_over_the_socket(self):
    ours, theirs = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    self.addCleanup(theirs.close)
    server = threading.Thread(target=self.serve, args=(theirs, FakeCar([SFU])), daemon=True)
    server.start()
    link = CarLink(ours)
    client = Car(link, CLIENT_KEY, VIN)
    client.handshake()
    self.assertEqual(client.destination(), SFU)
    link.close()
    server.join(2.0)
    self.assertFalse(server.is_alive())

  def test_lost(self):
    ours, theirs = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    theirs.close()
    with self.assertRaises(CarError):
      CarLink(ours)


class FakeBlueZ:
  """Answers find_car and power_off_radio. busy: it refuses to scan."""

  def __init__(self, busy=True, connected=()):
    self.busy = busy
    self.devices = {address: address in connected for address in (CAR, PHONE)}
    self.powered = True

  def send_and_get_reply(self, message, timeout):
    message.header.serial = 1
    message.serialise()  # raises when a body does not match its signature  # codespell:ignore serialise
    member = message.header.fields[HeaderFields.member]
    if member == "GetManagedObjects":
      objects = {"/org/bluez/hci0": {car_link.ADAPTER: {}}} | {
        f"/org/bluez/hci0/{i}": {car_link.DEVICE: {"Address": ("s", address), "Connected": ("b", connected)}}
        for i, (address, connected) in enumerate(self.devices.items())}
      return new_method_return(message, "a{oa{sa{sv}}}", (objects,))
    if member == "StartDiscovery" and self.busy:
      return new_error(message, car_link.IN_PROGRESS, "s", ("Operation already in progress",))
    if member == "Set":
      assert message.body == (car_link.ADAPTER, "Powered", ("b", False))
      self.powered = False
    return new_method_return(message)

  @contextlib.contextmanager
  def filter(self, rule, bufsize):
    yield None

  def recv_until_filtered(self, signals, timeout):
    raise TimeoutError


class TestRadio(OpenpilotTestCase):
  def make(self, monkeypatch, **kwargs):
    bluez = FakeBlueZ(**kwargs)
    monkeypatch.setattr(car_link, "open_dbus_connection", lambda bus: contextlib.nullcontext(bluez))
    return bluez

  def test_tells_a_busy_radio_from_a_missing_car(self, monkeypatch):
    self.make(monkeypatch)
    with self.assertRaises(RadioBusy):
      car_link.find_car("car", 1.0)
    self.make(monkeypatch, busy=False)
    with self.assertRaises(CarError) as raised:
      car_link.find_car("car", 1.0)
    self.assertNotIsInstance(raised.exception, RadioBusy)

  def test_powers_off_unless_a_phone_is_connected(self, monkeypatch):
    for connected, off in (((), True), ((CAR,), True), ((PHONE,), False), ((CAR, PHONE), False)):
      bluez = self.make(monkeypatch, connected=connected)
      self.assertEqual(car_link.power_off_radio(CAR), off)
      self.assertEqual(bluez.powered, not off)


class FakeParams:
  def __init__(self, **values):
    self.values = values
    self.history: list[str] = []

  def get(self, key):
    return self.values.get(key)

  def get_bool(self, key):
    return bool(self.values.get(key))

  def put(self, key, value, block=False):
    self.values[key] = value
    if key == tesla_routed.STATUS_KEY:
      self.history.append(value)

  def remove(self, key):
    self.values.pop(key, None)


class TestRoute(OpenpilotTestCase):
  def test_follows_the_route(self):
    params = FakeParams()
    route = tesla_routed.Route(params)
    for _ in range(3):
      route.on_destination(None, 100.0)
    route.on_destination(SFU, 101.0)
    self.assertEqual(params.get("NavDestination"), {"latitude": SFU[0], "longitude": SFU[1]})
    route.on_running(102.0)
    route.on_destination(None, 103.0)  # one odd answer
    route.on_failure("no_car", 105.5)
    route.on_running(104.0)
    self.assertIsNotNone(params.get("NavDestination"))
    route.on_destination(None, 105.0)
    route.on_destination(None, 106.0)
    self.assertIsNone(params.get("NavDestination"))
    self.assertEqual(params.history, ["no_route", "route", "no_route"])

  def test_says_when_it_missed_the_destination(self):
    params = FakeParams()
    tesla_routed.Route(params).on_running(100.0)
    self.assertEqual(params.history, ["missed"])
    self.assertIsNone(params.get("NavDestination"))

  def test_old_destination_after_a_long_gap(self):
    params = FakeParams()
    route = tesla_routed.Route(params)
    route.on_destination(SFU, 100.0)
    params.remove("NavDestination")  # navd removes it on arrival
    route.on_running(110.0)
    self.assertIsNone(params.get("NavDestination"))
    params.put("IsOffroad", True)  # a stop on the way
    route.on_running(120.0)
    self.assertEqual(params.history, ["route"])
    self.assertIsNotNone(params.get("NavDestination"))
    route.on_running(160.0)
    self.assertEqual(params.history, ["route", "missed"])
    self.assertIsNone(params.get("NavDestination"))

  def test_lost_connection(self):
    params = FakeParams()
    route = tesla_routed.Route(params)
    route.on_destination(SFU, 100.0)
    route.on_failure("no_car", 120.0)
    self.assertIsNotNone(params.get("NavDestination"))
    route.on_failure("no_car", 140.0)
    self.assertIsNone(params.get("NavDestination"))
    self.assertEqual(params.history, ["route", "no_car"])

  def test_leaves_a_destination_from_elsewhere(self):
    params = FakeParams()
    route = tesla_routed.Route(params)
    route.on_destination(SFU, 100.0)
    params.put("NavDestination", {"latitude": 1.0, "longitude": 2.0})
    route.clear()
    self.assertIsNotNone(params.get("NavDestination"))


class TestReader(OpenpilotTestCase):
  def make(self, monkeypatch, tesla, key=CLIENT_KEY, **values):
    monkeypatch.setattr(tesla_routed, "find_car", lambda name, timeout: (CAR, 1))
    monkeypatch.setattr(tesla_routed, "open_socket", lambda address, kind: None)
    monkeypatch.setattr(tesla_routed, "CarLink", lambda sock: MemoryLink(tesla))
    monkeypatch.setattr(tesla_routed, "load_key", lambda: key)
    monkeypatch.setattr(tesla_routed, "create_key", lambda: CLIENT_KEY)
    params = FakeParams(**values)
    monkeypatch.setattr(tesla_routed, "VIN_PATH", "/dev/null/vin")
    bus: Any = SimpleNamespace(in_use=lambda: True, read_vin=lambda: VIN)
    return tesla_routed.Reader(params, VIN, bus), params

  def test_reads(self, monkeypatch):
    tesla = FakeCar([None, SFU, "running", "running"])
    reader, params = self.make(monkeypatch, tesla)
    reader.step()  # until the car runs out of answers
    self.assertEqual(params.history, ["searching", "route"])
    self.assertEqual(params.get("NavDestination"), {"latitude": SFU[0], "longitude": SFU[1]})
    self.assertEqual(params.get(tesla_routed.ADDRESS_KEY), CAR)
    reader.close()
    self.assertIsNone(params.get("NavDestination"))

  def test_pairs_only_when_asked(self, monkeypatch):
    tesla = FakeCar([SFU], paired=False)
    reader, params = self.make(monkeypatch, tesla, key=None)
    reader.step()
    self.assertEqual(tesla.requests, [])
    params.put(tesla_routed.PAIR_KEY, True)
    reader.step()
    self.assertEqual(tesla.requests[0], b"pair")
    self.assertEqual(params.history, ["searching", "not_paired", "pairing", "route"])
    self.assertFalse(params.get_bool(tesla_routed.PAIR_KEY))

  def test_removed_key(self, monkeypatch):
    tesla = FakeCar([SFU], paired=False)
    reader, params = self.make(monkeypatch, tesla)
    reader.step()
    reader.step()
    self.assertEqual(params.history, ["searching", "not_paired"])

  def test_leaves_the_radio_to_a_new_phone(self, monkeypatch):
    tesla = FakeCar([SFU])
    reader, _ = self.make(monkeypatch, tesla, SunnylinkLocalConnectPhoneWindow={"state": "open"})
    reader.step()
    self.assertEqual(tesla.requests, [])

  def test_forgets_a_request_that_failed(self, monkeypatch):
    reader, params = self.make(monkeypatch, FakeCar(), TeslaRoutePair=True)
    params.put(tesla_routed.PAIR_KEY, True)
    reader.close()
    self.assertFalse(params.get_bool(tesla_routed.PAIR_KEY))

  def test_frees_a_radio_that_stays_busy(self, monkeypatch):
    now = [0.0]
    monkeypatch.setattr(tesla_routed.time, "monotonic", lambda: now[0])
    reader, params = self.make(monkeypatch, FakeCar(), **{tesla_routed.PAIR_KEY: True})

    def powers_off(error, result, seconds=2.0):
      calls = []

      def fail(address, kind):
        raise error

      def power_off(address):
        calls.append(address)
        if isinstance(result, CarError):
          raise result
        return result
      monkeypatch.setattr(tesla_routed, "open_socket", fail)
      monkeypatch.setattr(tesla_routed, "power_off_radio", power_off)
      now[0] += seconds
      reader.step()
      return calls == [CAR]

    busy = RadioBusy("")
    self.assertFalse(powers_off(busy, True))
    self.assertFalse(powers_off(CarError(""), True))  # in between, so the count starts again
    for result in (False, CarError(""), True):  # a phone is connected, it failed, it worked
      reader._failures = 0
      self.assertFalse(powers_off(busy, result))
      self.assertTrue(powers_off(busy, result))
    self.assertEqual(reader._failures, 0)
    self.assertTrue(params.get_bool(tesla_routed.PAIR_KEY))
    self.assertFalse(powers_off(busy, True))
    self.assertFalse(powers_off(busy, True))  # too soon
    self.assertTrue(powers_off(busy, True, tesla_routed.POWER_OFF_WAIT))

  def test_says_when_the_car_is_not_there(self, monkeypatch):
    def not_found(name, timeout):
      raise CarError("car not found")
    for connected, status in (([], "no_car"), (["phone"], "phone")):
      reader, params = self.make(monkeypatch, FakeCar(), SunnylinkLocalBluetoothStatus={"connected": connected})
      monkeypatch.setattr(tesla_routed, "find_car", not_found)
      for _ in range(tesla_routed.MAX_FAILURES):
        reader.step()
      self.assertEqual(params.history, ["searching", status])


class TestCanReader(OpenpilotTestCase):
  def make(self, monkeypatch, *messages):
    """Each message is (address, bus, data)."""
    inbox = [SimpleNamespace(can=[SimpleNamespace(address=address, src=src, dat=data)]) for address, src, data in messages]
    monkeypatch.setattr(can_reader.messaging, "sub_sock", lambda *args, **kwargs: None)
    monkeypatch.setattr(can_reader.messaging, "recv_one_or_none", lambda sock: inbox.pop(0) if inbox else None)
    return can_reader.CanReader()

  def test_vin(self, monkeypatch):
    vin = VIN.encode()
    parts = [b"\x10" + bytes(4) + vin[:3], b"\x11" + vin[3:10], b"\x12" + vin[10:]]
    monkeypatch.setattr(can_reader, "VIN_TIME", 0.1)
    self.assertEqual(self.make(monkeypatch, *((0x405, 1, part) for part in parts)).read_vin(), VIN)
    self.assertIsNone(self.make(monkeypatch, *((0x405, 0, part) for part in parts)).read_vin())

  def test_only_with_someone_in_the_car(self, monkeypatch):
    def power(state):
      return 0x221, 0, bytes([state << 5]) + bytes(7)
    bus = self.make(monkeypatch, power(1), power(2), (0x100, 0, bytes(8)), power(3), power(0))
    self.assertEqual([bus.in_use() for _ in range(6)], [False, True, True, True, False, False])


class TestVin(OpenpilotTestCase):
  def test_keeps_the_last_one(self, monkeypatch):
    with tempfile.TemporaryDirectory() as folder:
      monkeypatch.setattr(tesla_routed, "VIN_PATH", f"{folder}/keys/vin")
      silent: Any = SimpleNamespace(read_vin=lambda: None)
      known: Any = SimpleNamespace(read_vin=lambda: VIN)
      self.assertEqual([tesla_routed.get_vin(bus) for bus in (silent, known, silent)], [None, VIN, VIN])
      self.assertEqual(os.stat(f"{folder}/keys/vin").st_mode & 0o777, 0o600)
