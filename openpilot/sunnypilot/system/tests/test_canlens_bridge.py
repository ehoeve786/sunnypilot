import multiprocessing
import os
import socket
import struct
import time
from unittest import mock

import openpilot.cereal.messaging as messaging
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.system import canlens_bridge
from openpilot.system.manager.process import ensure_running
from openpilot.system.manager.process_config import managed_processes

SUBSCRIBE, UNSUBSCRIBE = b'\x01', b'\x00'


class Phone:
  """The ZeroMQ subscriber CANLens has: ZMTP 3.0 over a plain socket."""
  def __init__(self, port, request=SUBSCRIBE):
    until = time.monotonic() + 10
    while True:
      try:
        self.sock = socket.create_connection(('127.0.0.1', port), timeout=5)
        break
      except OSError:
        if time.monotonic() > until:
          raise
        time.sleep(0.05)
    self.file = self.sock.makefile('rb')
    self.sock.sendall(b'\xff' + bytes(8) + b'\x7f\x03\x00' + b'NULL'.ljust(20, b'\0') + bytes(32))
    greeting = self.file.read(64)
    assert greeting[0] == 0xff and greeting[10] >= 3
    ready = b'\x05READY\x0bSocket-Type' + struct.pack('>I', 3) + b'SUB'
    self.sock.sendall(bytes([4, len(ready)]) + ready)
    flags, reply = self.frame()
    assert flags & 4 and reply.startswith(b'\x05READY')
    self.send(request)

  def send(self, data):
    self.sock.sendall(bytes([0, len(data)]) + data)

  def frame(self):
    flags = self.file.read(1)[0]
    size = struct.unpack('>Q', self.file.read(8))[0] if flags & 2 else self.file.read(1)[0]
    return flags, self.file.read(size)

  def close(self):
    self.file.close()
    self.sock.close()


def free_ports():
  socks = [socket.create_server(('', 0)) for _ in canlens_bridge.SERVICES]
  ports = {s: sock.getsockname()[1] for s, sock in zip(canlens_bridge.SERVICES, socks, strict=True)}
  for sock in socks:
    sock.close()
  return ports


class TestCanLensBridge(OpenpilotTestCase):
  def setup_method(self):
    self.pubs = {s: messaging.pub_sock(s) for s in canlens_bridge.SERVICES}
    self.ports = free_ports()

  def start(self):
    with mock.patch.multiple(canlens_bridge, port=self.ports.get, BIND_RETRY=0.1):
      proc = multiprocessing.Process(target=canlens_bridge.main)
      proc.start()
    self.addCleanup(proc.join)
    self.addCleanup(proc.kill)

  def phone(self, service, **kwargs):
    phone = Phone(self.ports[service], **kwargs)
    self.addCleanup(phone.close)
    return phone

  def readers(self, service):
    with open(f"/dev/shm/msgq_{os.environ['OPENPILOT_PREFIX']}/{service}", 'rb') as f:
      return struct.unpack('Q', f.read(8))[0]

  def first(self, phone, service, tag):
    """Publishes numbered messages until one arrives, and returns it."""
    phone.sock.settimeout(0.05)
    for i in range(200):
      self.pubs[service].send(b'%s %d' % (tag, i))
      try:
        phone.sock.recv(1, socket.MSG_PEEK)
        break
      except TimeoutError:
        pass
    phone.sock.settimeout(5)
    return phone.frame()[1]

  def test_ports_are_the_ones_canlens_opens(self):
    assert [canlens_bridge.port(s) for s in canlens_bridge.SERVICES] == [62300, 9041, 17667, 50420, 44328, 52879, 38747]

  def test_every_service_arrives_unchanged_and_in_order(self):
    self.start()
    for service, pub in self.pubs.items():
      phone = self.phone(service)
      self.first(phone, service, b'first')
      sent = [os.urandom(n) for n in (8, 255, 256, 60_000)]
      for dat in sent:
        pub.send(dat)
      got = []
      while len(got) < len(sent):
        dat = phone.frame()[1]
        if not dat.startswith(b'first'):
          got.append(dat)
      assert got == sent, service

  def test_a_port_in_use_is_taken_once_it_is_free(self):
    other = socket.create_server(('', self.ports['can']))
    self.start()
    assert self.first(self.phone('carState'), 'carState', b'x').startswith(b'x')
    other.shutdown(socket.SHUT_RDWR)  # the bridge's process has a copy of it too
    other.close()
    assert self.first(self.phone('can'), 'can', b'x').startswith(b'x')

  def test_reconnects_reuse_the_reader_and_skip_old_messages(self):
    self.start()
    for i in range(30):  # more than msgq has reader slots
      phone = self.phone('can')
      assert self.first(phone, 'can', b'round %d' % i).startswith(b'round %d ' % i)
      phone.close()
      time.sleep(0.05)
      self.pubs['can'].send(b'nobody is subscribed')
    assert self.readers('can') == 1

  def test_other_clients_do_not_disturb_a_subscriber(self):
    self.start()
    phone = self.phone('can')
    self.first(phone, 'can', b'x')
    self.phone('can').close()
    self.phone('can', request=b'nonsense')
    self.phone('can', request=SUBSCRIBE + b'topic').send(UNSUBSCRIBE + b'topic')
    time.sleep(0.3)
    self.pubs['can'].send(b'last')
    while phone.frame()[1] != b'last':
      pass

  def test_the_switch_starts_and_stops_it(self):
    params, proc = Params(), managed_processes['canlens_bridge']
    self.addCleanup(proc.stop)
    ensure_running([proc], False, params, None)
    assert proc.proc is None  # off by default

    params.put_bool("CanLensBridge", True, block=True)
    for started in (False, True):
      ensure_running([proc], started, params, None)
      assert proc.proc.is_alive()

    stuck = Phone(62300)  # never reads: more waits for it than the sockets hold
    self.addCleanup(stuck.close)
    self.first(stuck, 'can', b'x')
    for _ in range(300):
      self.pubs['can'].send(bytes(60_000))
      time.sleep(0.002)

    params.put_bool("CanLensBridge", False, block=True)
    ensure_running([proc], True, params, None)
    t = time.monotonic()
    proc.stop()
    assert time.monotonic() - t < 2
    with self.assertRaises(ConnectionRefusedError):
      socket.create_connection(('127.0.0.1', 62300), timeout=5)
