#!/usr/bin/env python3
"""Read-only test: get the active navigation destination from a Tesla over Bluetooth LE.

  keygen                  make a key for this device
  scan VIN                look for the car
  pair VIN                ask the car to accept the key, read-only role; the driver confirms with the key card
  drive VIN [--repeat N]  read the active route

Protocol: github.com/teslamotors/vehicle-command, pkg/protocol/protocol.md.
This file can build four messages: a sleep-status read, a session handshake, a drive-state read and the
pair request. None is built from caller input, so there is no way to send any other command.
"""
import argparse
import hashlib
import hmac
import os
import re
import secrets
import signal
import struct
import sys
import time

from cryptography.exceptions import InvalidTag
from cryptography.hazmat.primitives import serialization
from cryptography.hazmat.primitives.asymmetric import ec
from cryptography.hazmat.primitives.ciphers.aead import AESGCM
from jeepney import DBusAddress, HeaderFields, MessageType, new_method_call
from jeepney.io.blocking import open_dbus_connection

DEFAULT_DIR = "/data/tools/tesla-ble"

TX_UUID = "00000212-b2d1-43f0-9b88-960cebf8b91e"  # we write
RX_UUID = "00000213-b2d1-43f0-9b88-960cebf8b91e"  # the car answers
MAX_MESSAGE = 1024
RX_GAP = 1.0  # seconds between chunks before a half message is dropped

VCSEC, INFOTAINMENT = 2, 3
FLAG_ENCRYPT_RESPONSE = 2
SIG_GCM, SIG_HMAC, SIG_GCM_RESPONSE = 5, 6, 9
TAG_SIG, TAG_DOMAIN, TAG_VIN, TAG_EPOCH, TAG_EXPIRES, TAG_COUNTER, TAG_CHALLENGE, TAG_FLAGS, TAG_HASH, TAG_FAULT = range(10)

# CarServer.Action{vehicleAction{getVehicleData{getDriveState{}}}}: the only thing ever encrypted
DRIVE_REQUEST = bytes.fromhex("12040a022200")
# VCSEC.UnsignedMessage{InformationRequest{GET_STATUS}}: used for the sleep status only
STATUS_REQUEST = bytes.fromhex("0a00")

COMMAND_LIFETIME = 5  # seconds
REPLY_TIMEOUT = 3.0
RETRY_FAULTS = {1, 2, 5, 6, 11, 15, 17, 20}  # same list as retriableErrors in pkg/protocol/error.go
WAKING_FAULTS = {1, 2, 11}

FAULTS = {
  3: "Key not paired: the car does not know this key. Run 'pair' first.",
  4: "This key is disabled in the car.",
  7: "No permission: the car refused the read for this key's role (vehicle monitor) or in its current state.",
  8: "The car does not know the infotainment address (old firmware?).",
  9: "The car's firmware does not support this read.",
  12: "The car says the message was for another VIN. Check the VIN.",
  21: "Mobile access is switched off in the car (Controls > Safety).",
  23: "The car only allows this read through Tesla's servers, not over Bluetooth.",
  25: "The car's answer was too long for Bluetooth.",
}

PAIR_ERRORS = {
  4: "the car's key list is full", 18: "the car's key list is full",
  5: "adding keys is not allowed", 14: "the key card was not on the reader",
  13: "this key is already paired", 24: "it was refused on the car's screen",
  25: "no key card was tapped in time", 26: "it was not confirmed on the screen in time",
  27: "the car is in valet mode", 28: "it was cancelled",
}


class CarError(Exception):
  """A problem to show the user as one plain sentence."""


class LinkLost(CarError):
  pass


class BluezError(Exception):
  pass


def note(text: str):
  print(text, file=sys.stderr, flush=True)


# --- protobuf wire format, only what is needed ---

def varint(n: int) -> bytes:
  out = bytearray()
  while n > 0x7F:
    out.append(n & 0x7F | 0x80)
    n >>= 7
  out.append(n)
  return bytes(out)


def field(num: int, value: int | bytes) -> bytes:
  if isinstance(value, int):
    return varint(num << 3) + varint(value)
  return varint(num << 3 | 2) + varint(len(value)) + value


def fixed32(num: int, value: int) -> bytes:
  return varint(num << 3 | 5) + struct.pack("<I", value)


class Message:
  """A decoded protobuf message. Raises ValueError when malformed."""

  def __init__(self, data: bytes):
    self._fields: dict[tuple[int, int], list] = {}
    pos = 0

    def read_varint():
      nonlocal pos
      value = shift = 0
      while True:
        if pos >= len(data) or shift > 63:
          raise ValueError("bad varint")
        b = data[pos]
        pos += 1
        value |= (b & 0x7F) << shift
        shift += 7
        if b < 0x80:
          return value

    while pos < len(data):
      key = read_varint()
      num, wire = key >> 3, key & 7
      if num == 0:
        raise ValueError("bad field number")
      if wire == 0:
        value = read_varint()
      elif wire in (1, 2, 5):
        size = {1: 8, 5: 4}.get(wire) or read_varint()
        if wire == 2 and size > len(data) - pos:
          raise ValueError("truncated")
        value = data[pos:pos + size]
        if len(value) != size:
          raise ValueError("truncated")
        pos += size
      else:
        raise ValueError("unsupported wire type")
      self._fields.setdefault((num, wire), []).append(value)

  def _last(self, num: int, wire: int):
    values = self._fields.get((num, wire))
    return values[-1] if values else None

  def get_int(self, num: int) -> int | None:
    return self._last(num, 0)

  def get_bytes(self, num: int) -> bytes | None:
    return self._last(num, 2)

  def get_fixed32(self, num: int) -> int | None:
    raw = self._last(num, 5)
    return None if raw is None else struct.unpack("<I", raw)[0]

  def get_float(self, num: int) -> float | None:
    raw = self._last(num, 5)
    return None if raw is None else struct.unpack("<f", raw)[0]

  def sub(self, num: int) -> "Message | None":
    values = self._fields.get((num, 2))
    return Message(b"".join(values)) if values else None  # repeated occurrences merge


# --- framing: two-byte big-endian length, split into chunks that fit the MTU ---

def to_chunks(message: bytes, size: int) -> list[bytes]:
  data = len(message).to_bytes(2, "big") + message
  return [data[i:i + size] for i in range(0, len(data), size)]


class Reassembler:
  def __init__(self):
    self._buffer = b""
    self._last = 0.0

  def feed(self, chunk: bytes, now: float) -> list[bytes]:
    if now - self._last > RX_GAP:
      self._buffer = b""
    self._last = now
    self._buffer += chunk
    out = []
    while len(self._buffer) >= 2:
      size = int.from_bytes(self._buffer[:2], "big")
      if size > MAX_MESSAGE:
        self._buffer = b""
        break
      if len(self._buffer) < 2 + size:
        break
      out.append(self._buffer[2:2 + size])
      self._buffer = self._buffer[2 + size:]
    return out


# --- crypto ---

def public_bytes(key: ec.EllipticCurvePrivateKey) -> bytes:
  return key.public_key().public_bytes(serialization.Encoding.X962, serialization.PublicFormat.UncompressedPoint)


def metadata(*items: tuple[int, bytes | int]) -> bytes:
  out = b""
  for tag, value in sorted(items):
    if isinstance(value, int):
      value = value.to_bytes(4, "big")
    out += bytes([tag, len(value)]) + value
  return out + b"\xff"


class Session:
  """Authenticated session with the infotainment computer."""

  def __init__(self, key: ec.EllipticCurvePrivateKey, vin: str):
    self._private = key
    self._vin = vin.encode()
    self._shared = b""
    self.public = public_bytes(key)
    self.car_public = b""
    self.epoch = b""
    self.counter = 0
    self._clock = -1  # the car's clock in its last session info
    self._zero = 0.0  # local time at which the car's clock was 0

  @property
  def ready(self) -> bool:
    return bool(self._shared)

  def update(self, encoded: bytes, tag: bytes, challenge: bytes, now: float):
    """Take over session info from the car once its tag is verified."""
    info = Message(encoded)
    car_public, epoch = info.get_bytes(2) or b"", info.get_bytes(3) or b""
    if self.ready and car_public != self.car_public:
      raise CarError("The car's public key changed during the session.")
    if len(epoch) != 16:
      raise ValueError("bad epoch")
    shared = self._shared
    if not shared:
      peer = ec.EllipticCurvePublicKey.from_encoded_point(ec.SECP256R1(), car_public)
      shared = hashlib.sha1(self._private.exchange(ec.ECDH(), peer)).digest()[:16]
    info_key = hmac.digest(shared, b"session info", "sha256")
    meta = metadata((TAG_SIG, bytes([SIG_HMAC])), (TAG_VIN, self._vin), (TAG_CHALLENGE, challenge))
    if not hmac.compare_digest(hmac.digest(info_key, meta + encoded, "sha256"), tag):
      raise CarError("The car's handshake failed its authenticity check. Check the VIN.")

    self._shared, self.car_public = shared, car_public
    clock = info.get_fixed32(4) or 0
    if epoch != self.epoch or clock >= self._clock:
      self.counter = max(self.counter, info.get_int(1) or 0)  # never goes back
      self.epoch, self._clock, self._zero = epoch, clock, now - clock

  def seal_drive_request(self, address: bytes, uuid: bytes, now: float) -> tuple[bytes, bytes]:
    """The encrypted drive-state read, and the hash that binds the answer to it."""
    self.counter += 1
    expires = int(now - self._zero + COMMAND_LIFETIME)
    aad = hashlib.sha256(metadata(
      (TAG_SIG, bytes([SIG_GCM])), (TAG_DOMAIN, bytes([INFOTAINMENT])), (TAG_VIN, self._vin), (TAG_EPOCH, self.epoch),
      (TAG_EXPIRES, expires), (TAG_COUNTER, self.counter), (TAG_FLAGS, FLAG_ENCRYPT_RESPONSE))).digest()
    nonce = secrets.token_bytes(12)
    sealed = AESGCM(self._shared).encrypt(nonce, DRIVE_REQUEST, aad)
    ciphertext, tag = sealed[:-16], sealed[-16:]
    gcm = field(1, self.epoch) + field(2, nonce) + field(3, self.counter) + fixed32(4, expires) + field(5, tag)
    signature = field(1, field(1, self.public)) + field(5, gcm)
    message = routable(INFOTAINMENT, address, uuid, field(10, ciphertext) + field(13, signature), FLAG_ENCRYPT_RESPONSE)
    return message, bytes([SIG_GCM]) + tag

  def open_response(self, reply: Message, request_hash: bytes) -> bytes:
    """Decrypt an answer. A plain-text one (firmware before 2024.38) is refused: nothing proves it came from the car."""
    payload = reply.get_bytes(10) or b""
    signature = reply.sub(13)
    gcm = signature.sub(9) if signature else None
    if gcm is None:
      raise CarError("The car's answer was not encrypted, so it cannot be trusted (firmware older than 2024.38?).")
    aad = hashlib.sha256(metadata(
      (TAG_SIG, bytes([SIG_GCM_RESPONSE])), (TAG_DOMAIN, bytes([INFOTAINMENT])), (TAG_VIN, self._vin),
      (TAG_COUNTER, gcm.get_int(2) or 0), (TAG_FLAGS, reply.get_int(52) or 0), (TAG_HASH, request_hash),
      (TAG_FAULT, fault_of(reply)))).digest()
    nonce, tag = gcm.get_bytes(1) or b"", gcm.get_bytes(3) or b""
    if len(nonce) != 12 or len(tag) != 16:
      raise ValueError("bad nonce or tag")
    try:
      return AESGCM(self._shared).decrypt(nonce, payload + tag, aad)
    except InvalidTag:
      raise CarError("The car's answer failed its authenticity check.") from None


# --- messages ---

def routable(domain: int, address: bytes, uuid: bytes, payload: bytes, flags: int = 0) -> bytes:
  message = field(6, field(1, domain)) + field(7, field(2, address)) + payload + field(51, uuid)
  return message + (field(52, flags) if flags else b"")


def pair_request(public: bytes) -> bytes:
  # role 5 = ROLE_VEHICLE_MONITOR (reads only), form factor 9 = CLOUD_KEY (not a phone key)
  change = field(1, field(1, public)) + field(4, 5)
  unsigned = field(16, field(5, change) + field(6, field(1, 9)))
  return field(1, field(2, unsigned) + field(3, 2))  # 2 = PRESENT_KEY: the key card authorizes it


def fault_of(reply: Message) -> int:
  status = reply.sub(12)
  return (status.get_int(2) or 0) if status else 0


def is_busy(reply: Message) -> bool:
  status = reply.sub(12)
  return bool(status and status.get_int(1) == 1)


def local_name(vin: str) -> str:
  return f"S{hashlib.sha1(vin.encode()).digest()[:8].hex()}C"


# --- BlueZ over D-Bus ---

DEVICE, ADAPTER, CHAR = "org.bluez.Device1", "org.bluez.Adapter1", "org.bluez.GattCharacteristic1"
PROPS, OBJECTS = "org.freedesktop.DBus.Properties", "org.freedesktop.DBus.ObjectManager"
GONE = ("UnknownObject", "UnknownMethod", "UnknownInterface", "DoesNotExist")


class Bluez:
  def __init__(self):
    try:
      self._bus = open_dbus_connection(bus="SYSTEM")
    except (OSError, KeyError) as e:
      raise CarError(f"Cannot reach the system D-Bus: {e}") from None
    self._devices: dict[str, dict] = {}
    self._device: str | None = None
    self._lost = False
    self._rx = self._tx = ""
    self._chunk = 20
    self._inbox: list[bytes] = []
    self._reasm = Reassembler()
    self._owner = None
    dbus = ("/org/freedesktop/DBus", "org.freedesktop.DBus")
    self._call(*dbus, "AddMatch", "s", ("type='signal',sender='org.bluez'",), dest="org.freedesktop.DBus")
    try:
      self._owner = self._call(*dbus, "GetNameOwner", "s", ("org.bluez",), dest="org.freedesktop.DBus")[0]
    except BluezError:
      raise CarError("BlueZ is not running. Turn Bluetooth on in the comma's settings.") from None
    adapters = {p: i[ADAPTER] for p, i in self._objects().items() if ADAPTER in i}
    if not adapters:
      raise CarError("No Bluetooth adapter. Turn Bluetooth on in the comma's settings.")
    self._adapter = min(adapters)
    if not adapters[self._adapter]["Powered"][1]:
      raise CarError("The Bluetooth radio is off. Turn Bluetooth on in the comma's settings.")

  def close(self):
    self.disconnect()
    self._bus.close()

  def _objects(self) -> dict:
    return self._call("/", OBJECTS, "GetManagedObjects")[0]

  def _call(self, path: str, iface: str, method: str, signature: str | None = None, body: tuple = (), *,
            timeout: float = 5.0, dest: str = "org.bluez") -> tuple:
    serial = next(self._bus.outgoing_serial)
    self._bus.send(new_method_call(DBusAddress(path, dest, iface), method, signature, body), serial=serial)
    deadline = time.monotonic() + timeout
    while (left := deadline - time.monotonic()) > 0:
      try:
        message = self._bus.receive(timeout=left)
      except TimeoutError:
        break
      if message.header.fields.get(HeaderFields.reply_serial) == serial:
        if message.header.message_type == MessageType.error:
          name = message.header.fields.get(HeaderFields.error_name, "")
          raise BluezError(f"{name} {message.body[0] if message.body else ''}".strip())
        return message.body
      self._handle(message)
      if self._lost:
        raise LinkLost("The Bluetooth connection to the car was lost.")
    raise BluezError(f"{method} timed out")

  def _handle(self, message):
    fields = message.header.fields
    if message.header.message_type != MessageType.signal or fields.get(HeaderFields.sender) != self._owner:
      return
    path, member = fields.get(HeaderFields.path), fields.get(HeaderFields.member)
    if member == "InterfacesAdded":
      path, ifaces = message.body
      if DEVICE in ifaces:
        self._devices[path] = {k: v[1] for k, v in ifaces[DEVICE].items()}
    elif member == "InterfacesRemoved":
      path, ifaces = message.body
      if DEVICE in ifaces:
        self._devices.pop(path, None)
        self._lost |= path == self._device
    elif member == "PropertiesChanged":
      iface, changed, _ = message.body
      if iface == DEVICE:
        self._devices.setdefault(path, {}).update({k: v[1] for k, v in changed.items()})
        if path == self._device and changed.get("Connected", ("b", True))[1] is False:
          self._lost = True
      elif iface == CHAR and path == self._rx and "Value" in changed:
        self._inbox += self._reasm.feed(bytes(changed["Value"][1]), time.monotonic())

  def _wait(self, condition, timeout: float):
    """Handle signals until condition() is true; its value, or None after the timeout."""
    deadline = time.monotonic() + timeout
    while True:
      if self._lost:
        raise LinkLost("The Bluetooth connection to the car was lost.")
      if value := condition():
        return value
      try:
        self._handle(self._bus.receive(timeout=max(deadline - time.monotonic(), 0)))
      except TimeoutError:
        return None

  def find(self, name: str, timeout: float) -> tuple[str, str] | None:
    """Scan for the car. Its object path and a text on its signal."""
    self._devices = {}
    for path, ifaces in self._objects().items():
      if DEVICE in ifaces:
        # an RSSI from before this scan says nothing
        self._devices[path] = {k: v[1] for k, v in ifaces[DEVICE].items() if k != "RSSI"}

    def seen():
      for path, props in self._devices.items():
        if props.get("Name") == name:
          if "RSSI" in props:
            return path, f"signal {props['RSSI']} dBm"
          if props.get("Connected"):  # left over from a run that was killed
            return path, "already connected to this device"
      return None

    self._call(self._adapter, ADAPTER, "SetDiscoveryFilter", "a{sv}", ({"Transport": ("s", "le")},))
    self._call(self._adapter, ADAPTER, "StartDiscovery")
    try:
      return self._wait(seen, timeout)
    finally:
      try:
        self._call(self._adapter, ADAPTER, "StopDiscovery")
      except BluezError:
        pass

  def connect(self, name: str, timeout: float = 25.0):
    deadline = time.monotonic() + timeout
    failures = removed = 0
    where = ""
    while failures < 3 and (left := deadline - time.monotonic()) > 0:
      found = self.find(name, left)
      if found is None:
        break
      path, where = found
      self._device = path
      try:
        self._call(path, DEVICE, "Connect", timeout=8.0)
        self._open_characteristics(path)
        return
      except (BluezError, LinkLost) as e:
        # bluetooth_manager removes every unconnected device once a second: not the car's fault, scan again
        self._device, self._lost = None, False
        self.idle(0.2)  # the removal can be reported after the error
        self._device = path
        if path not in self._devices or any(g in str(e) for g in GONE):
          removed += 1
        else:
          failures += 1
        self.disconnect()
    if not where:
      raise CarError("Car not found. It is out of range, the VIN is wrong, or it is not advertising.")
    if removed > failures:
      raise CarError("The comma's own Bluetooth service kept removing the car before the connection was up. Try again.")
    raise CarError(f"Found the car ({where}) but could not connect. Most likely it already has too many Bluetooth "
                   "connections (about three, phone keys and key fobs count). Turn Bluetooth off on one phone and try again.")

  def _open_characteristics(self, path: str):
    resolved = self._call(path, PROPS, "Get", "ss", (DEVICE, "ServicesResolved"))[0][1]
    if not resolved and not self._wait(lambda: self._devices.get(path, {}).get("ServicesResolved"), 10.0):
      raise BluezError("service discovery timed out")
    chars = {i[CHAR]["UUID"][1].lower(): p for p, i in self._objects().items() if CHAR in i and p.startswith(path + "/")}
    if TX_UUID not in chars or RX_UUID not in chars:
      raise CarError("The car does not offer Tesla's Bluetooth command service.")
    self._tx, self._rx = chars[TX_UUID], chars[RX_UUID]
    self._inbox, self._reasm = [], Reassembler()
    self._call(self._rx, CHAR, "StartNotify", timeout=8.0)
    try:
      mtu = self._call(self._tx, PROPS, "Get", "ss", (CHAR, "MTU"))[0][1]
    except BluezError:
      mtu = 23
    self._chunk = min(max(mtu, 23), MAX_MESSAGE) - 3

  def disconnect(self):
    """Drop the connection and forget the car. It was never bonded, so BlueZ loses nothing."""
    path, self._device, self._lost = self._device, None, False
    if path is None:
      return
    for args in ((path, DEVICE, "Disconnect"), (self._adapter, ADAPTER, "RemoveDevice", "o", (path,))):
      try:
        self._call(*args, timeout=3.0)
      except (BluezError, OSError):
        pass

  def send(self, message: bytes):
    if len(message) > MAX_MESSAGE:
      raise ValueError("message too long")
    self._inbox.clear()
    for chunk in to_chunks(message, self._chunk):
      try:
        self._call(self._tx, CHAR, "WriteValue", "aya{sv}", (chunk, {"type": ("s", "request")}))
      except BluezError as e:
        raise LinkLost(f"Writing to the car failed: {e}") from None

  def receive(self, timeout: float) -> bytes | None:
    if not self._wait(lambda: self._inbox, timeout):
      return None
    return self._inbox.pop(0)

  def idle(self, seconds: float):
    self._wait(lambda: False, seconds)


# --- the car ---

class Car:
  def __init__(self, link, key: ec.EllipticCurvePrivateKey, vin: str):
    self._link = link
    self._session = Session(key, vin)

  def _exchange(self, domain: int, address: bytes, uuid: bytes, message: bytes, timeout: float) -> Message | None:
    """Send one message and return the answer to exactly that message."""
    self._link.send(message)
    deadline = time.monotonic() + timeout
    while (left := deadline - time.monotonic()) > 0:
      raw = self._link.receive(left)
      if raw is None:
        break
      try:
        reply = Message(raw)
        source, target = reply.sub(7), reply.sub(6)
      except ValueError:
        continue
      if source is None or target is None or source.get_int(1) != domain or target.get_bytes(2) != address:
        continue
      request_uuid = reply.get_bytes(50) or b""
      # the security computer usually leaves the uuid out; the one-time address identifies its answer
      if request_uuid == uuid or (domain == VCSEC and not request_uuid):
        return reply
    return None

  def is_asleep(self) -> bool:
    """Ask the always-on security computer, so that a sleeping main computer is left alone."""
    address, uuid = secrets.token_bytes(16), secrets.token_bytes(16)
    message = routable(VCSEC, address, uuid, field(10, STATUS_REQUEST), FLAG_ENCRYPT_RESPONSE)
    reply = self._exchange(VCSEC, address, uuid, message, REPLY_TIMEOUT)
    try:
      status = Message(reply.get_bytes(10) or b"").sub(1) if reply else None
      return status is not None and status.get_int(3) == 2
    except ValueError:
      return False

  def _check(self, reply: Message) -> bool:
    """True when the answer is good, False when the request may be sent again."""
    fault = fault_of(reply)
    if fault in RETRY_FAULTS or (not fault and is_busy(reply)):
      return False
    if fault:
      raise CarError(FAULTS.get(fault, f"The car refused the request (fault {fault})."))
    return True

  def _take_session_info(self, reply: Message, uuid: bytes) -> bool:
    encoded = reply.get_bytes(15)
    if encoded is None:
      return False
    if Message(encoded).get_int(5) == 1:
      raise CarError(FAULTS[3])
    signature = reply.sub(13)
    tag = signature.sub(6) if signature else None
    self._session.update(encoded, (tag.get_bytes(1) or b"") if tag else b"", uuid, time.monotonic())
    return True

  def handshake(self, timeout: float = 9.0):
    deadline = time.monotonic() + timeout
    address = secrets.token_bytes(16)
    while (left := deadline - time.monotonic()) > 0:
      uuid = secrets.token_bytes(16)
      message = routable(INFOTAINMENT, address, uuid, field(14, field(1, self._session.public)))
      reply = self._exchange(INFOTAINMENT, address, uuid, message, min(left, REPLY_TIMEOUT))
      if reply is None:
        continue
      try:
        if self._check(reply) and self._take_session_info(reply, uuid):
          return
      except ValueError:
        raise CarError("The car's handshake could not be read.") from None
      self._link.idle(1.0)
    raise CarError("Timeout: no usable answer from the car's main computer. It is probably asleep or still starting.")

  def drive_state(self, timeout: float = 9.0) -> tuple[Message, float]:
    """The DriveState message and the round-trip time in seconds."""
    deadline = time.monotonic() + timeout
    address, fault, waking = secrets.token_bytes(16), 0, False
    while (left := deadline - time.monotonic()) > 0:
      uuid = secrets.token_bytes(16)
      start = time.monotonic()
      message, request_hash = self._session.seal_drive_request(address, uuid, start)
      reply = self._exchange(INFOTAINMENT, address, uuid, message, min(left, REPLY_TIMEOUT))
      elapsed = time.monotonic() - start
      if reply is None:
        continue
      try:
        good = self._check(reply)
        # an error about counter, clock or epoch comes with fresh session info
        fresh = self._take_session_info(reply, uuid)
        if good and not fresh:
          return self._parse(self._session.open_response(reply, request_hash)), elapsed
        fault, waking = fault_of(reply), fault_of(reply) in WAKING_FAULTS or is_busy(reply)
      except ValueError:
        raise CarError("The car's answer could not be read.") from None
      self._link.idle(1.0)
    if waking:
      raise CarError("The car is busy or still waking up. Try again in a moment.")
    if fault:
      raise CarError(f"The car kept refusing the read (fault {fault}).")
    raise CarError("Timeout: the car did not answer the drive-state read.")

  @staticmethod
  def _parse(payload: bytes) -> Message:
    response = Message(payload)
    status = response.sub(1)
    if status and status.get_int(1) == 1:
      reason = status.sub(2)
      text = (reason.get_bytes(1) or b"").decode(errors="replace") if reason else ""
      raise CarError(f"The car refused the read: {text!r}")
    data = response.sub(2)
    drive = data.sub(5) if data else None
    if drive is None:
      raise CarError("The car answered, but without drive data.")
    return drive


def format_drive_state(state: Message) -> list[str]:
  """Only the five route fields; everything else in the answer is left out."""
  destination = state.get_bytes(7)
  point = state.sub(12)
  values = {
    "active_route_destination": None if destination is None else repr(destination.decode(errors="replace")),
    "active_route_coordinates": None if point is None else f"{point.get_float(1) or 0.0:.6f}, {point.get_float(2) or 0.0:.6f}",
    "active_route_minutes_to_arrival": state.get_float(8),
    "active_route_miles_to_arrival": state.get_float(9),
    "last_route_update": state.get_int(14),
  }
  return [f"{name:32} {'absent' if v is None else f'present  {v:.2f}' if isinstance(v, float) else f'present  {v}'}"
          for name, v in values.items()]


# --- commands ---

def key_path(args) -> str:
  return os.path.join(args.dir, "key.pem")


def load_key(args) -> ec.EllipticCurvePrivateKey:
  path = key_path(args)
  try:
    with open(path, "rb") as f:
      if os.fstat(f.fileno()).st_mode & 0o077:
        raise CarError(f"{path} is readable by others. Run: chmod 600 {path}")
      key = serialization.load_pem_private_key(f.read(), None)
  except FileNotFoundError:
    raise CarError(f"No key at {path}. Run 'keygen' first.") from None
  except (ValueError, TypeError):
    raise CarError(f"{path} is not a usable key.") from None
  if not isinstance(key, ec.EllipticCurvePrivateKey) or not isinstance(key.curve, ec.SECP256R1):
    raise CarError(f"{path} is not a P-256 key.")
  return key


def cmd_keygen(args):
  path = key_path(args)
  os.makedirs(args.dir, mode=0o700, exist_ok=True)
  try:
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
  except FileExistsError:
    raise CarError(f"{path} already exists. Not overwritten.") from None
  with os.fdopen(fd, "wb") as f:
    f.write(ec.generate_private_key(ec.SECP256R1()).private_bytes(
      serialization.Encoding.PEM, serialization.PrivateFormat.PKCS8, serialization.NoEncryption()))
  print(f"Key saved to {path}")


def cmd_scan(args):
  bluez = Bluez()
  try:
    name = local_name(args.vin)
    note(f"Looking for {name} ...")
    found = bluez.find(name, 15.0)
  finally:
    bluez.close()
  if found is None:
    raise CarError("Car not found. It is out of range, the VIN is wrong, or it is not advertising.")
  print(f"Found {name}, {found[1]}")


def pair_result(raw: bytes) -> str | None:
  """What the car says about the pair request: 'wait', 'ok', an error text, or None for other messages."""
  try:
    message = Message(raw)
    if message.get_bytes(6) is not None or message.get_bytes(7) is not None:  # wrapped in a RoutableMessage
      message = Message(message.get_bytes(10) or b"")
    status = message.sub(4)
    result = status.sub(3) if status else None
  except ValueError:
    return None
  if status is None:
    return None
  if code := (result.get_int(1) or 0) if result else 0:
    return PAIR_ERRORS.get(code, f"error {code}")
  if status.get_int(1) == 1:
    return "wait"
  return "ok" if result is not None and not status.get_int(1) else None  # a bare error is followed by a specific one


def watch_pairing(bluez: Bluez):
  """Only listens; the request needs no open connection."""
  deadline = time.monotonic() + 60
  waiting = False
  while (left := deadline - time.monotonic()) > 0:
    raw = bluez.receive(left)
    result = pair_result(raw) if raw else None
    if result == "ok":
      print("The car accepted the key. Next: drive VIN")
      return
    if result == "wait":
      if not waiting:
        print("The car is waiting for the key card.", flush=True)
      waiting = True
    elif result:
      raise CarError(f"Not paired: {result}.")
  print("The car sent no result within 60 s. If you tapped and confirmed, try: drive VIN")


def cmd_pair(args):
  key = load_key(args)
  bluez = Bluez()
  try:
    note("Connecting ...")
    bluez.connect(local_name(args.vin))
    bluez.send(pair_request(public_bytes(key)))
    print("Pair request sent (role: vehicle monitor, can only read data).\n"
          "Now, in the parked car:\n"
          "  1. Tap your key card on the console reader (behind the cup holders).\n"
          "  2. If the screen asks, check that it is this request and confirm.\n"
          "To refuse, do nothing: the request expires.", flush=True)
    try:
      watch_pairing(bluez)
    except LinkLost:
      print("The Bluetooth connection closed; the request may still be waiting in the car. After tapping, try: drive VIN")
  finally:
    bluez.close()


def cmd_drive(args):
  key = load_key(args)
  bluez = Bluez()
  try:
    car = None
    for i in range(args.repeat):
      try:
        if car is None:
          note("Connecting ...")
          bluez.connect(local_name(args.vin))
          car = Car(bluez, key, args.vin)
          if car.is_asleep():
            raise CarError("The car is asleep. Open a door or wake it with the Tesla app, then try again.")
          car.handshake()
        state, elapsed = car.drive_state()
        print("\n".join(format_drive_state(state) + [f"{'round trip':32} {elapsed * 1000:.0f} ms"]), flush=True)
        if i + 1 < args.repeat:
          print(flush=True)
          bluez.idle(1.0)
      except LinkLost as e:
        if i + 1 == args.repeat:
          raise
        note(f"{e} Reconnecting.")
        bluez.disconnect()
        car = None
  finally:
    bluez.close()


def vin_arg(text: str) -> str:
  text = text.strip().upper()
  if not re.fullmatch(r"[A-HJ-NPR-Z0-9]{17}", text):
    raise argparse.ArgumentTypeError("a VIN has 17 letters and digits, without I, O and Q")
  return text


def count_arg(text: str) -> int:
  if not text.isdecimal() or int(text) < 1:
    raise argparse.ArgumentTypeError("must be 1 or more")
  return int(text)


def main() -> int:
  parser = argparse.ArgumentParser(description="Read the active route from a Tesla over Bluetooth LE. Changes nothing in the car except "
                                               "the read-only key that 'pair' asks it to accept.")
  commands = parser.add_subparsers(dest="command", required=True)
  for name, run, text in (("keygen", cmd_keygen, "make a key for this device"),
                          ("scan", cmd_scan, "look for the car"),
                          ("pair", cmd_pair, "ask the car to accept the key (read-only role)"),
                          ("drive", cmd_drive, "read the active route")):
    sub = commands.add_parser(name, help=text)
    sub.set_defaults(run=run)
    if name != "keygen":
      sub.add_argument("vin", metavar="VIN", type=vin_arg)
    if name != "scan":
      sub.add_argument("--dir", default=DEFAULT_DIR, help=f"where key.pem is (default {DEFAULT_DIR})")
    if name == "drive":
      sub.add_argument("--repeat", type=count_arg, default=1, metavar="N", help="read N times, 1 s apart")
  args = parser.parse_args()

  # BlueZ keeps a connection after its client dies, so a closed SSH session must still disconnect
  for sig in (signal.SIGTERM, signal.SIGHUP):
    signal.signal(sig, lambda *_: sys.exit(1))
  try:
    args.run(args)
  except (CarError, BluezError, OSError) as e:
    print(f"Error: {e}", file=sys.stderr)
    return 1
  except KeyboardInterrupt:
    return 130
  return 0


if __name__ == "__main__":
  sys.exit(main())
