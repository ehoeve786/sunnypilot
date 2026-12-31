"""Reads the active route from a Tesla over Bluetooth, with a key that may only read.

Protocol: github.com/teslamotors/vehicle-command, pkg/protocol/protocol.md.
It can build three messages: a session handshake, a drive-state read and the request to add the read-only key.
None is built from caller input, so there is no way to send a command.
"""
import hashlib
import hmac
import secrets
import struct
import time

from cryptography.exceptions import InvalidTag
from cryptography.hazmat.primitives import serialization
from cryptography.hazmat.primitives.asymmetric import ec
from cryptography.hazmat.primitives.ciphers.aead import AESGCM

from openpilot.selfdrive.navigation.vector_tile import fields

MAX_MESSAGE = 1024
CHUNK_GAP = 1.0  # s between chunks before a half message is dropped

INFOTAINMENT = 3  # domain
FLAG_ENCRYPT_RESPONSE = 2
SIG_GCM, SIG_HMAC, SIG_GCM_RESPONSE = 5, 6, 9
TAG_SIG, TAG_DOMAIN, TAG_VIN, TAG_EPOCH, TAG_EXPIRES, TAG_COUNTER, TAG_CHALLENGE, TAG_FLAGS, TAG_HASH, TAG_FAULT = range(10)

# CarServer.Action{vehicleAction{getVehicleData{getDriveState{}}}}: the only thing ever encrypted
DRIVE_REQUEST = bytes.fromhex("12040a022200")
ROLE_VEHICLE_MONITOR = 5  # reads only
CLOUD_KEY = 9  # not a phone key
PRESENT_KEY = 2  # the key card authorizes the new key

COMMAND_LIFETIME = 5  # s
REPLY_TIMEOUT = 2.0
RETRY_WAIT = 0.5
RETRY_FAULTS = {1, 2, 5, 6, 11, 15, 17, 20}  # retriableErrors in pkg/protocol/error.go
FAULT_UNKNOWN_KEY, FAULT_TOO_LONG = 3, 25


class CarError(Exception):
  pass


class NotPaired(CarError):
  pass


class AnswerTooLong(CarError):
  """The whole route doesn't fit in an answer over Bluetooth: one is active."""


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
    for number, wire, value in fields(data):
      self._fields.setdefault((number, wire), []).append(value)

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


def to_chunks(message: bytes, size: int) -> list[bytes]:
  data = len(message).to_bytes(2, "big") + message
  return [data[i:i + size] for i in range(0, len(data), size)]


class Reassembler:
  def __init__(self):
    self._buffer = b""
    self._last = 0.0

  def feed(self, chunk: bytes, now: float) -> list[bytes]:
    if now - self._last > CHUNK_GAP:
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
    self._request_hash = b""  # binds an answer to its request
    self._clock = -1  # the car's clock in its last session info
    self._zero = 0.0  # local time at which the car's clock was 0

  def update(self, encoded: bytes, tag: bytes, challenge: bytes, now: float):
    """Take over session info from the car once its tag is verified."""
    info = Message(encoded)
    car_public, epoch = info.get_bytes(2) or b"", info.get_bytes(3) or b""
    if self._shared and car_public != self.car_public:
      raise CarError("the car's key changed")
    if len(epoch) != 16:
      raise ValueError("bad epoch")
    shared = self._shared
    if not shared:
      peer = ec.EllipticCurvePublicKey.from_encoded_point(ec.SECP256R1(), car_public)
      shared = hashlib.sha1(self._private.exchange(ec.ECDH(), peer)).digest()[:16]
    info_key = hmac.digest(shared, b"session info", "sha256")
    meta = metadata((TAG_SIG, bytes([SIG_HMAC])), (TAG_VIN, self._vin), (TAG_CHALLENGE, challenge))
    if not hmac.compare_digest(hmac.digest(info_key, meta + encoded, "sha256"), tag):
      raise CarError("the handshake isn't from this car")

    self._shared, self.car_public = shared, car_public
    clock = info.get_fixed32(4) or 0
    if epoch != self.epoch or clock >= self._clock:
      self.counter = max(self.counter, info.get_int(1) or 0)  # never goes back
      self.epoch, self._clock, self._zero = epoch, clock, now - clock

  def seal_drive_request(self, address: bytes, uuid: bytes, now: float) -> bytes:
    """The encrypted drive-state read."""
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
    self._request_hash = bytes([SIG_GCM]) + tag
    return routable(address, uuid, field(10, ciphertext) + field(13, signature), FLAG_ENCRYPT_RESPONSE)

  def open_response(self, reply: Message) -> bytes:
    """Decrypt the answer to the last request. A plain-text one (firmware before 2024.38) is refused: nothing proves it came from the car."""
    payload = reply.get_bytes(10) or b""
    signature = reply.sub(13)
    gcm = signature.sub(9) if signature else None
    if gcm is None:
      raise CarError("the answer isn't encrypted")
    aad = hashlib.sha256(metadata(
      (TAG_SIG, bytes([SIG_GCM_RESPONSE])), (TAG_DOMAIN, bytes([INFOTAINMENT])), (TAG_VIN, self._vin),
      (TAG_COUNTER, gcm.get_int(2) or 0), (TAG_FLAGS, reply.get_int(52) or 0), (TAG_HASH, self._request_hash),
      (TAG_FAULT, fault_of(reply)))).digest()
    nonce, tag = gcm.get_bytes(1) or b"", gcm.get_bytes(3) or b""
    if len(nonce) != 12 or len(tag) != 16:
      raise ValueError("bad nonce or tag")
    try:
      return AESGCM(self._shared).decrypt(nonce, payload + tag, aad)
    except InvalidTag:
      raise CarError("the answer isn't from this car") from None


def routable(address: bytes, uuid: bytes, payload: bytes, flags: int = 0) -> bytes:
  message = field(6, field(1, INFOTAINMENT)) + field(7, field(2, address)) + payload + field(51, uuid)
  return message + (field(52, flags) if flags else b"")


def pair_request(public: bytes) -> bytes:
  """Ask the car to add the read-only key. The driver taps the key card to agree."""
  change = field(1, field(1, public)) + field(4, ROLE_VEHICLE_MONITOR)
  unsigned = field(16, field(5, change) + field(6, field(1, CLOUD_KEY)))
  return field(1, field(2, unsigned) + field(3, PRESENT_KEY))


def fault_of(reply: Message) -> int:
  status = reply.sub(12)
  return (status.get_int(2) or 0) if status else 0


def is_busy(reply: Message) -> bool:
  status = reply.sub(12)
  return bool(status and status.get_int(1) == 1)


def local_name(vin: str) -> str:
  """What the car calls itself over Bluetooth."""
  return f"S{hashlib.sha1(vin.encode()).digest()[:8].hex()}C"


def pair_result(raw: bytes) -> bool | None:
  """Whether the car added the key, None while it waits or for other messages."""
  try:
    message = Message(raw)
    if message.get_bytes(6) is not None or message.get_bytes(7) is not None:  # wrapped in a RoutableMessage
      message = Message(message.get_bytes(10) or b"")
    status = message.sub(4)
    result = status.sub(3) if status else None
  except ValueError:
    return None
  if status is None or result is None:
    return None
  if result.get_int(1):
    return False
  return True if not status.get_int(1) else None


class Car:
  def __init__(self, link, key: ec.EllipticCurvePrivateKey, vin: str):
    self._link = link
    self._session = Session(key, vin)
    self._address = secrets.token_bytes(16)

  def _exchange(self, uuid: bytes, message: bytes, timeout: float) -> Message | None:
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
      if (source is not None and target is not None and source.get_int(1) == INFOTAINMENT and
          target.get_bytes(2) == self._address and reply.get_bytes(50) == uuid):
        return reply
    return None

  def _check(self, reply: Message) -> bool:
    """True when the answer is good, False when the request may be sent again."""
    fault = fault_of(reply)
    if fault in RETRY_FAULTS or (not fault and is_busy(reply)):
      return False
    if fault == FAULT_TOO_LONG:
      raise AnswerTooLong
    if fault == FAULT_UNKNOWN_KEY:
      raise NotPaired
    if fault:
      raise CarError(f"fault {fault}")
    return True

  def _take_session_info(self, reply: Message, uuid: bytes) -> bool:
    encoded = reply.get_bytes(15)
    if encoded is None:
      return False
    if Message(encoded).get_int(5) == 1:
      raise NotPaired
    signature = reply.sub(13)
    tag = signature.sub(6) if signature else None
    self._session.update(encoded, (tag.get_bytes(1) or b"") if tag else b"", uuid, time.monotonic())
    return True

  def _request(self, build, timeout: float) -> Message | None:
    """Send build(uuid) until there is a good answer: None when it only held session info."""
    deadline = time.monotonic() + timeout
    while (left := deadline - time.monotonic()) > 0:
      uuid = secrets.token_bytes(16)
      reply = self._exchange(uuid, build(uuid), min(left, REPLY_TIMEOUT))
      if reply is None:
        continue
      good = self._check(reply)
      # an error about the counter, clock or epoch comes with new session info
      fresh = self._take_session_info(reply, uuid)
      if good:
        return None if fresh else reply
      self._link.idle(RETRY_WAIT)
    raise CarError("no usable answer")

  def handshake(self, timeout: float = 4.0):
    hello = field(14, field(1, self._session.public))
    if self._request(lambda uuid: routable(self._address, uuid, hello), timeout) is not None:
      raise CarError("no session info")

  def destination(self, timeout: float = 4.0) -> tuple[float, float] | None:
    """(latitude, longitude) of the active route, None without one. Raises AnswerTooLong while the car sends the whole route."""
    reply = self._request(lambda uuid: self._session.seal_drive_request(self._address, uuid, time.monotonic()), timeout)
    if reply is None:
      raise CarError("no answer to the read")
    data = Message(self._session.open_response(reply)).sub(2)
    drive = data.sub(5) if data else None
    if drive is None:
      raise CarError("no drive data")
    point = drive.sub(12)
    # a cancelled route loses its name at once, its coordinates only later
    if not drive.get_bytes(7) or point is None:
      return None
    latitude, longitude = point.get_float(1), point.get_float(2)
    return (latitude, longitude) if latitude and longitude else None
