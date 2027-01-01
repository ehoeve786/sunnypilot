"""A Bluetooth connection to the car.

The kernel's attribute socket is used instead of BlueZ's GATT client: bluetooth_manager removes every
unconnected device once a second, which breaks BlueZ connections while they are set up.
"""
import contextlib
import ctypes
import errno
import select
import socket
import struct
import time
import uuid

from jeepney import DBusAddress, HeaderFields, MatchRule, message_bus, new_method_call
from jeepney.io.blocking import open_dbus_connection
from jeepney.wrappers import DBusErrorResponse, Properties, unwrap_msg

from openpilot.sunnypilot.navd.tesla.protocol import MAX_MESSAGE, CarError, Reassembler, to_chunks

TX_UUID = uuid.UUID("00000212-b2d1-43f0-9b88-960cebf8b91e")  # to the car
RX_UUID = uuid.UUID("00000213-b2d1-43f0-9b88-960cebf8b91e")

BLUEZ, DEVICE, ADAPTER = "org.bluez", "org.bluez.Device1", "org.bluez.Adapter1"
IN_PROGRESS = "org.bluez.Error.InProgress"

AF_BLUETOOTH = 31
ATT_CHANNEL = 4
PUBLIC, RANDOM = 1, 2  # address types
CONNECT_TIMEOUT = 4.0  # s
ATT_TIMEOUT = 4.0
CALL_TIMEOUT = 4.0
POWER_TIMEOUT = 8.0  # the kernel waits up to 5 s for open connections
ATT_MTU = 517

ERROR, MTU_REQUEST, MTU_ANSWER, FIND_REQUEST, FIND_ANSWER, TYPE_REQUEST, TYPE_ANSWER = 1, 2, 3, 4, 5, 8, 9
WRITE_REQUEST, WRITE_ANSWER, NOTIFICATION, INDICATION, CONFIRMATION = 0x12, 0x13, 0x1b, 0x1d, 0x1e
CLIENT_REQUESTS = (FIND_REQUEST, 6, TYPE_REQUEST, 10, 12, 14, 16, WRITE_REQUEST)
NOT_FOUND = 10
CHARACTERISTIC, CLIENT_CONFIG = 0x2803, 0x2902

libc = ctypes.CDLL(None, use_errno=True)


class RadioBusy(CarError):
  """The radio refuses to scan or connect. After a lost connection that can last until it is powered off."""


@contextlib.contextmanager
def _bluez(failure: str):
  try:
    with open_dbus_connection(bus="SYSTEM") as bus:
      yield bus
  except (DBusErrorResponse, OSError, KeyError) as e:  # TimeoutError is an OSError
    error = RadioBusy if isinstance(e, DBusErrorResponse) and e.name == IN_PROGRESS else CarError
    raise error(f"{failure}: {type(e).__name__} {e}") from None


def find_car(name: str, timeout: float) -> tuple[str, int]:
  """Scan for the car: its address and address type."""
  with _bluez("car not found") as bus:
    return _scan(bus, name, timeout)


def power_off_radio(car_address: str | None) -> bool:
  """Resets the radio: bluetooth_manager powers it on again. Does nothing while a phone is connected."""
  with _bluez("radio not powered off") as bus:
    adapter, objects = _get_objects(bus)
    devices = [interfaces[DEVICE] for interfaces in objects.values() if DEVICE in interfaces]
    if any(device["Connected"][1] and device["Address"][1] != car_address for device in devices):
      return False
    off = Properties(DBusAddress(adapter, BLUEZ, ADAPTER)).set("Powered", "b", False)
    unwrap_msg(bus.send_and_get_reply(off, timeout=POWER_TIMEOUT))
  return True


def _call(bus, path: str, interface: str, method: str, signature: str | None = None, body: tuple = ()) -> tuple:
  message = new_method_call(DBusAddress(path, BLUEZ, interface), method, signature, body)
  return unwrap_msg(bus.send_and_get_reply(message, timeout=CALL_TIMEOUT))


def _get_objects(bus) -> tuple[str, dict]:
  """The adapter's path, and everything BlueZ knows."""
  objects = _call(bus, "/", "org.freedesktop.DBus.ObjectManager", "GetManagedObjects")[0]
  adapter = next((path for path, interfaces in objects.items() if ADAPTER in interfaces), None)
  if adapter is None:
    raise CarError("no Bluetooth adapter")
  return adapter, objects


def _scan(bus, name: str, timeout: float) -> tuple[str, int]:
  unwrap_msg(bus.send_and_get_reply(message_bus.AddMatch(MatchRule(type="signal", sender=BLUEZ)), timeout=CALL_TIMEOUT))
  adapter, _ = _get_objects(bus)

  devices: dict[str, dict] = {}
  deadline = time.monotonic() + timeout
  # the filter sees unique bus names, so it can't match the sender
  with bus.filter(MatchRule(type="signal"), bufsize=1000) as signals:
    _call(bus, adapter, ADAPTER, "SetDiscoveryFilter", "a{sv}", ({"Transport": ("s", "le")},))
    _call(bus, adapter, ADAPTER, "StartDiscovery")
    try:
      while (left := deadline - time.monotonic()) > 0:
        message = bus.recv_until_filtered(signals, timeout=left)
        fields, body = message.header.fields, message.body
        if fields.get(HeaderFields.member) == "InterfacesAdded" and DEVICE in body[1]:
          path, changed = body[0], body[1][DEVICE]
        elif fields.get(HeaderFields.member) == "PropertiesChanged" and body[0] == DEVICE:
          path, changed = fields[HeaderFields.path], body[1]
        else:
          continue
        device = devices.setdefault(path, {})
        device.update({key: value[1] for key, value in changed.items()})
        if device.get("Name") == name and "Address" in device:
          return device["Address"], RANDOM if device.get("AddressType") == "random" else PUBLIC
    finally:
      with contextlib.suppress(DBusErrorResponse, OSError):
        _call(bus, adapter, ADAPTER, "StopDiscovery")
  raise TimeoutError


def _address(address: str, kind: int) -> bytes:
  """struct sockaddr_l2 for the attribute channel"""
  return struct.pack("<HH6sHBx", AF_BLUETOOTH, 0, bytes.fromhex(address.replace(":", ""))[::-1], ATT_CHANNEL, kind)


def open_socket(address: str, kind: int) -> socket.socket:
  sock = socket.socket(AF_BLUETOOTH, socket.SOCK_SEQPACKET, 0)
  try:
    # Python's own address format has no field for the channel
    local, remote = _address("00:00:00:00:00:00", PUBLIC), _address(address, kind)
    if libc.bind(sock.fileno(), local, len(local)):
      raise OSError(ctypes.get_errno(), "bind")
    sock.setblocking(False)
    if libc.connect(sock.fileno(), remote, len(remote)) and ctypes.get_errno() != errno.EINPROGRESS:
      raise OSError(ctypes.get_errno(), "connect")
    poll = select.poll()
    poll.register(sock, select.POLLOUT)
    if not poll.poll(CONNECT_TIMEOUT * 1000):
      raise OSError(errno.ETIMEDOUT, "connect")
    if error := sock.getsockopt(socket.SOL_SOCKET, socket.SO_ERROR):
      raise OSError(error, "connect")
  except OSError as e:
    sock.close()
    failure = RadioBusy if e.errno == errno.EBUSY else CarError
    raise failure(f"{e.strerror}: {errno.errorcode.get(e.errno or 0)}") from None
  return sock


class CarLink:
  """Whole messages to and from the car over a connected attribute socket."""

  def __init__(self, sock: socket.socket):
    self._sock = sock
    self._inbox: list[bytes] = []
    self._reassembler = Reassembler()
    self._rx = 0
    try:
      self._open()
    except CarError:
      self.close()
      raise

  def _open(self):
    mtu = 23
    answer = self._request(struct.pack("<BH", MTU_REQUEST, ATT_MTU))
    if answer[0] == MTU_ANSWER:
      mtu = max(min(ATT_MTU, struct.unpack_from("<H", answer, 1)[0]), mtu)
    self._chunk = min(mtu, MAX_MESSAGE) - 3

    handles: dict[uuid.UUID, tuple[int, int]] = {}  # value handle and properties
    start = 1
    while start < 0xffff:
      answer = self._request(struct.pack("<BHHH", TYPE_REQUEST, start, 0xffff, CHARACTERISTIC))
      if answer[0] != TYPE_ANSWER or answer[1] < 7:
        break
      size = answer[1]
      for at in range(2, len(answer) - size + 1, size):
        declaration, properties, value = struct.unpack_from("<HBH", answer, at)
        if size == 21:
          handles[uuid.UUID(bytes=answer[at + 5:at + size][::-1])] = value, properties
        start = declaration + 1
    if TX_UUID not in handles or RX_UUID not in handles:
      raise CarError("no command service")
    self._tx = handles[TX_UUID][0]
    self._rx, properties = handles[RX_UUID]

    answer = self._request(struct.pack("<BHH", FIND_REQUEST, self._rx + 1, self._rx + 4))
    config = None
    if answer[:2] == bytes([FIND_ANSWER, 1]):
      config = next((handle for handle, kind in struct.iter_unpack("<HH", answer[2:2 + (len(answer) - 2) // 4 * 4]) if kind == CLIENT_CONFIG), None)
    if config is None:
      raise CarError("no notifications")
    indicate = bool(properties & 0x20)
    if self._request(struct.pack("<BHH", WRITE_REQUEST, config, 2 if indicate else 1))[0] != WRITE_ANSWER:
      raise CarError("notifications refused")

  def _receive(self, timeout: float) -> bytes | None:
    """An answer from the car. Everything else it sends is handled here."""
    poll = select.poll()
    poll.register(self._sock, select.POLLIN)
    if not poll.poll(max(timeout, 0) * 1000):
      return None
    try:
      packet = self._sock.recv(1024)
    except OSError as e:
      raise CarError(e.strerror) from None
    if not packet:
      raise CarError("closed")
    kind = packet[0]
    if kind in (NOTIFICATION, INDICATION):
      if kind == INDICATION:
        self._write(bytes([CONFIRMATION]))
      if len(packet) > 3 and struct.unpack_from("<H", packet, 1)[0] == self._rx:
        self._inbox += self._reassembler.feed(packet[3:], time.monotonic())
    elif kind == MTU_REQUEST:
      self._write(struct.pack("<BH", MTU_ANSWER, ATT_MTU))
    elif kind in CLIENT_REQUESTS:
      self._write(struct.pack("<BBHB", ERROR, kind, 1, NOT_FOUND))
    else:
      return packet
    return None

  def _write(self, packet: bytes):
    try:
      self._sock.send(packet)
    except OSError as e:
      raise CarError(e.strerror) from None

  def _request(self, packet: bytes) -> bytes:
    self._write(packet)
    deadline = time.monotonic() + ATT_TIMEOUT
    while (left := deadline - time.monotonic()) > 0:
      if answer := self._receive(left):
        return answer
    raise CarError("no answer")

  def send(self, message: bytes):
    self._inbox.clear()
    for chunk in to_chunks(message, self._chunk):
      if self._request(struct.pack("<BH", WRITE_REQUEST, self._tx) + chunk)[0] != WRITE_ANSWER:
        raise CarError("write refused")

  def receive(self, timeout: float) -> bytes | None:
    deadline = time.monotonic() + timeout
    while not self._inbox:
      if (left := deadline - time.monotonic()) <= 0:
        return None
      self._receive(left)
    return self._inbox.pop(0)

  def idle(self, seconds: float):
    """Wait, but keep answering the car."""
    deadline = time.monotonic() + seconds
    while (left := deadline - time.monotonic()) > 0:
      self._receive(left)

  def close(self):
    self._sock.close()
