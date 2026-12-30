import fcntl
import multiprocessing
import os
import socket
import struct
import tempfile
import threading
import time
from unittest import mock

import openpilot.cereal.messaging as messaging
from opendbc.car.structs import car
from openpilot.cereal.services import SERVICE_LIST
from openpilot.common.hardware.hw import Paths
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
  socks = [socket.create_server(('', 0)) for _ in canlens_bridge.PORTS]
  ports = {s: sock.getsockname()[1] for s, sock in zip(canlens_bridge.PORTS, socks, strict=True)}
  for sock in socks:
    sock.close()
  return ports


class TestCanLensBridge(OpenpilotTestCase):
  def setup_method(self):
    self.pubs = {s: messaging.pub_sock(s) for s in canlens_bridge.PORTS}
    self.ports = free_ports()
    self.lock = self.enterContext(tempfile.NamedTemporaryFile())
    self.enterContext(mock.patch.object(canlens_bridge, 'CAN_LOCK', self.lock.name))

  def start(self):
    with mock.patch.multiple(canlens_bridge, PORTS=self.ports, BIND_RETRY=0.1, KEEP_BUSES=0.2, SUBSCRIBE_WITHIN=1):
      proc = multiprocessing.Process(target=canlens_bridge.main)
      proc.start()
    self.addCleanup(proc.join)
    self.addCleanup(proc.kill)
    return proc

  def phone(self, service, **kwargs):
    phone = Phone(self.ports[service], **kwargs)
    self.addCleanup(phone.close)
    return phone

  def readers(self, service):
    with open(f"{Paths.shm_path()}/msgq_{os.environ['OPENPILOT_PREFIX']}/{service}", 'rb') as f:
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

  def test_the_services_exist(self):
    assert canlens_bridge.PORTS.keys() <= SERVICE_LIST.keys()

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

  def test_a_busy_service_is_not_held_up(self):
    self.start()
    phone = self.phone('can')
    self.first(phone, 'can', b'x')
    delays = []

    def read():
      while (dat := phone.frame()[1]) != b'end':
        if len(dat) == 8:
          delays.append(time.monotonic() - struct.unpack('d', dat)[0])
    reader = threading.Thread(target=read)
    reader.start()
    for _ in range(150):
      self.pubs['can'].send(struct.pack('d', time.monotonic()))
      time.sleep(0.01)
    self.pubs['can'].send(b'end')
    reader.join()
    assert len(delays) == 150 and sorted(delays)[75] < 0.1, delays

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
    for request in (b'nonsense', SUBSCRIBE + b'topic'):
      assert self.phone('can', request=request).sock.recv(1) == b''  # hung up on
    flood = self.phone('can')
    with self.assertRaises(OSError):
      for _ in range(1000):
        flood.sock.sendall(b'\x02' + bytes(65_536))
    self.pubs['can'].send(b'last')
    while phone.frame()[1] != b'last':
      pass

  def test_silent_connections_do_not_push_a_subscriber_out(self):
    self.start()
    phone = self.phone('can')
    self.first(phone, 'can', b'x')
    silent = [socket.create_connection(('127.0.0.1', self.ports['can'])) for _ in range(canlens_bridge.MAX_CLIENTS * 2)]
    self.assertTrue(silent[0].recv(100))  # served
    self.pubs['can'].send(b'last')
    while phone.frame()[1] != b'last':
      pass
    silent[-1].settimeout(5)
    while silent[-1].recv(100):  # until it's hung up on
      pass
    for sock in silent:
      sock.close()

  def test_the_oldest_client_makes_room(self):
    self.start()
    phones = []
    for _ in range(canlens_bridge.MAX_CLIENTS + 1):
      phones.append(self.phone('can'))
      self.first(phones[-1], 'can', b'x')  # subscribed before the next one comes
    with self.assertRaises((ConnectionError, IndexError)):
      while True:
        phones[0].frame()

  def test_log_records_that_can_hold_upload_keys_stay_here(self):
    self.start()
    phone = self.phone('logMessage')
    self.first(phone, 'logMessage', b'x')
    kept = b'{"msg": "started", "level": "INFO", "levelnum": 20, "filename": "manager.py"}'
    for record in (b'{"msg": "upload_url v1.4 https://a/b?sig=c", "level": "DEBUG", "levelnum": 10, "filename": "uploader.py"}',
                   b'{"msg": "debug", "levelnum": 10}',
                   b'{"msg": "call_method", "level": "INFO", "levelnum": 20, "filename": "athenad.py"}',
                   b'{"msg": "Max retries exceeded with url: /b?sig=c", "level": "ERROR", "levelnum": 40, "filename": "uploader.py"}', kept):
      self.pubs['logMessage'].send(record)
    while (dat := phone.frame()[1]).startswith(b'x'):
      pass
    assert dat == kept

  def test_can_is_locked_only_while_it_is_read(self):
    def wait_for(locked):  # as pandad asks
      until = time.monotonic() + 5
      while True:
        answer = fcntl.fcntl(self.lock, fcntl.F_GETLK, struct.pack('hhqqi4x', fcntl.F_WRLCK, os.SEEK_SET, 0, 0, 0))
        if (struct.unpack('hhqqi4x', answer)[0] != fcntl.F_UNLCK) == locked:
          return
        assert time.monotonic() < until
        time.sleep(0.02)
    proc = self.start()
    self.first(self.phone('carState'), 'carState', b'x')
    wait_for(False)
    phone = self.phone('can')
    wait_for(True)
    phone.close()
    wait_for(False)
    self.phone('can')
    wait_for(True)
    proc.kill()
    wait_for(False)

  def test_the_switch_starts_and_stops_it(self):
    params, proc, port = Params(), managed_processes['canlens_bridge'], self.ports['can']
    self.addCleanup(proc.stop)
    self.enterContext(mock.patch.object(canlens_bridge, 'PORTS', self.ports))

    def running(started):
      ensure_running({proc.name: proc}.values(), started, params, car.CarParams())
      return proc.proc is not None and proc.proc.is_alive() and not proc.shutting_down
    assert not running(False)  # off by default
    params.put_bool("CanLensBridge", True, block=True)
    assert running(False) and running(True)

    stuck = Phone(port)  # never reads: more waits for it than the sockets hold
    self.addCleanup(stuck.close)
    self.first(stuck, 'can', b'x')
    for _ in range(100):
      self.pubs['can'].send(bytes(60_000))
      time.sleep(0.002)

    params.put_bool("CanLensBridge", False, block=True)
    assert not running(True)
    t = time.monotonic()
    proc.stop()
    assert time.monotonic() - t < 2
    with self.assertRaises(ConnectionRefusedError):
      socket.create_connection(('127.0.0.1', port), timeout=5)
