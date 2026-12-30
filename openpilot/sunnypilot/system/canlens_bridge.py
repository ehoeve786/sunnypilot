#!/usr/bin/env python3
# Publishes the services CANLens reads the way cereal's old ZeroMQ bridge did. It only sends, and reads a service only
# while someone is subscribed. ZMTP 3.0 on plain sockets: libzmq keeps whatever a client sends it, without a limit.
import errno
import fcntl
import os
import re
import select
import socket
import struct
import time

import openpilot.cereal.messaging as messaging
from openpilot.common.realtime import set_core_affinity
from openpilot.common.swaglog import cloudlog

# the old bridge's ports (a hash of the name)
PORTS = {'can': 62300, 'carState': 9041, 'deviceState': 17667, 'pandaStates': 50420, 'managerState': 44328, 'logMessage': 52879,
         'errorLogMessage': 38747}
CAN_LOCK = '/dev/shm/canlens_can'  # pandad keeps every CAN bus on while this is locked, parked too
KEEP_BUSES = 10.0  # s after the last phone left: one that lost the connection is back by then
BIND_RETRY = 5.0
MAX_CLIENTS = 4  # per service. One more takes the place of the oldest, so a phone that reconnects always gets in
SUBSCRIBE_WITHIN = 5  # s for a client to subscribe
MAX_QUEUE = 2 * 1024 * 1024  # bytes waiting for a client before it's dropped
GONE_AFTER = 30  # s without an answer before a client is dropped

GREETING = b'\xff' + bytes(8) + b'\x7f\x03\x00' + b'NULL'.ljust(20, b'\0') + bytes(32)
READY = b'\x05READY\x0bSocket-Type\x00\x00\x00\x03PUB'
HELLO = GREETING + bytes([4, len(READY)]) + READY
SUBSCRIBE, UNSUBSCRIBE = b'\x01', b'\x00'  # to everything: services have no topics

# log records that can hold upload addresses and their keys
PRIVATE = re.compile(rb'"level(num)?": ("DEBUG"|10\b)|"filename": "athenad\.py"|://|url: /')


def listen(port):
  server = socket.create_server(('', port))
  server.setblocking(False)
  server.setsockopt(socket.IPPROTO_IP, socket.IP_TTL, 1)  # same network only: nothing gets past a router, the modem's included
  server.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
  server.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
  server.setsockopt(socket.IPPROTO_TCP, socket.TCP_KEEPIDLE, GONE_AFTER)
  server.setsockopt(socket.IPPROTO_TCP, socket.TCP_KEEPINTVL, 5)
  server.setsockopt(socket.IPPROTO_TCP, socket.TCP_USER_TIMEOUT, GONE_AFTER * 1000)
  return server


class Client:
  def __init__(self, sock):
    sock.setblocking(False)
    self.sock = sock
    self.received = b''
    self.queue = bytearray(HELLO)
    self.greeted = self.subscribed = False
    self.since = time.monotonic()

  def read(self):
    data = self.sock.recv(1024)
    if not data:
      raise ConnectionError("closed")
    self.received += data
    if not self.greeted:
      if len(self.received) < len(GREETING):
        return
      if self.received[0] != 0xff or self.received[10] < 3:
        raise ConnectionError("not a ZMTP 3 client")
      self.received = self.received[len(GREETING):]
      self.greeted = True
    while len(self.received) >= 2 and len(self.received) >= 2 + self.received[1]:
      flags, body = self.received[0], self.received[2:2 + self.received[1]]
      self.received = self.received[2 + len(body):]
      if flags == 0 and body in (SUBSCRIBE, UNSUBSCRIBE):
        self.subscribed = body == SUBSCRIBE
      elif flags != 4:  # a command: its READY
        raise ConnectionError("not a subscriber")

  def send(self, dat):
    if len(self.queue) > MAX_QUEUE:
      raise ConnectionError("too slow")
    self.queue += struct.pack('>BB', 0, len(dat)) if len(dat) < 256 else struct.pack('>BQ', 2, len(dat))
    self.queue += dat

  def flush(self):
    if not self.subscribed and time.monotonic() - self.since > SUBSCRIBE_WITHIN:
      raise ConnectionError("didn't subscribe")
    if self.queue:
      del self.queue[:self.sock.send(self.queue)]


class Service:
  def __init__(self, name, port):
    self.name, self.port = name, port
    self.server = None
    self.sub = None
    self.active = False
    self.clients = []

  def bind(self):
    try:
      self.server = listen(self.port)
    except OSError as e:  # another bridge, or an outgoing connection
      return e
    return None

  def each(self, act, clients=None):
    for client in list(self.clients if clients is None else clients):
      try:
        act(client)
      except BlockingIOError:
        pass
      except OSError:  # gone, or not one of ours
        client.sock.close()
        self.clients.remove(client)

  def update(self, ready):
    if self.server is not None and self.server in ready:
      try:
        self.clients.append(Client(self.server.accept()[0]))
      except OSError:  # left already
        pass
      if len(self.clients) > MAX_CLIENTS:  # one that isn't subscribed goes first
        oldest = min(self.clients[:-1], key=lambda c: c.subscribed)
        oldest.sock.close()
        self.clients.remove(oldest)
    self.each(Client.read, [c for c in self.clients if c.sock in ready])

    subscribed = any(c.subscribed for c in self.clients)
    if subscribed and not self.active:
      if self.sub is None:  # kept once opened: msgq never frees a reader's slot, and evicts every reader when they run out
        self.sub = messaging.sub_sock(self.name)
      while self.sub.receive(non_blocking=True) is not None:  # what came while nobody was subscribed
        pass
    self.active = subscribed
    if self.active:
      for dat in messaging.drain_sock_raw(self.sub):
        if self.name in ('logMessage', 'errorLogMessage') and PRIVATE.search(dat):
          continue
        self.each(lambda c, dat=dat: c.send(dat), [c for c in self.clients if c.subscribed])
    self.each(Client.flush)


def main():
  os.nice(10)
  set_core_affinity([0, 1, 2, 3])
  services = [Service(name, port) for name, port in PORTS.items()]
  warned, next_bind = {}, 0.0
  lock, locked_until = open(CAN_LOCK, 'a+'), 0.0

  while True:
    if time.monotonic() >= next_bind:  # the others work meanwhile
      next_bind = time.monotonic() + BIND_RETRY
      failed = {s.name: errno.errorcode.get(e.errno, str(e)) for s in services if s.server is None and (e := s.bind())}
      if failed and failed != warned:
        cloudlog.warning(f"canlens_bridge: can't open {failed}, trying again")
      warned = failed

    socks = [s.server for s in services if s.server] + [c.sock for s in services for c in s.clients]
    busy = any(s.clients for s in services)
    ready = set(select.select(socks, [], [], 0 if busy else 1)[0])
    for service in services:
      service.update(ready)
    if any(s.active for s in services if s.name == 'can'):
      locked_until = time.monotonic() + KEEP_BUSES
    fcntl.lockf(lock, fcntl.LOCK_SH if time.monotonic() < locked_until else fcntl.LOCK_UN)
    time.sleep(0.01)  # also what a client that keeps sending gets


if __name__ == '__main__':
  main()
