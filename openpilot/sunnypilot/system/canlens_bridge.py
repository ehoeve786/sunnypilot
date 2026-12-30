#!/usr/bin/env python3
# Publishes the services CANLens reads over ZeroMQ, on the ports cereal's old bridge used. It only sends, and reads a
# service only while someone is subscribed to it.
import os
import time

import zmq

import openpilot.cereal.messaging as messaging
from openpilot.common.realtime import set_core_affinity
from openpilot.common.swaglog import cloudlog

SERVICES = ('can', 'carState', 'deviceState', 'pandaStates', 'managerState', 'logMessage', 'errorLogMessage')
BIND_RETRY = 5.0
SOCKET_OPTIONS = {
  zmq.LINGER: 0,  # stop at once, whatever is still queued
  zmq.MAXMSGSIZE: 1024,  # clients only send their handshake and subscriptions
  zmq.TCP_MAXRT: 30_000,  # ms until a phone that left is dropped, along with its queue
  zmq.TCP_KEEPALIVE: 1,  # the same on a service with nothing to send
  zmq.TCP_KEEPALIVE_IDLE: 30,
  zmq.TCP_KEEPALIVE_INTVL: 10,
}


def port(service):
  h = 0xcbf29ce484222325
  for c in service.encode():
    h = (h ^ c) * 0x100000001b3 & 0xffffffffffffffff
  return 8023 + h % (65535 - 8023)


def bind(ctx, service):
  pub = ctx.socket(zmq.XPUB)
  try:
    for option, value in SOCKET_OPTIONS.items():
      pub.setsockopt(option, value)
    pub.bind(f'tcp://*:{port(service)}')
    return pub
  except zmq.ZMQError:
    pub.close()
    return None


def main():
  os.nice(10)
  set_core_affinity([0, 1, 2, 3])
  ctx, poller = zmq.Context(), zmq.Poller()
  pubs, subs, active = {}, {}, set()
  missing, next_bind = None, 0.0

  while True:
    # a port can be taken, by another bridge or by an outgoing connection: keep trying, the others work meanwhile
    if missing != [] and time.monotonic() >= next_bind:
      next_bind = time.monotonic() + BIND_RETRY
      was_missing = missing
      for service in SERVICES:
        if service not in pubs and (pub := bind(ctx, service)) is not None:
          pubs[service] = pub
          poller.register(pub, zmq.POLLIN)
      missing = [s for s in SERVICES if s not in pubs]
      if missing and missing != was_missing:
        cloudlog.warning(f"canlens_bridge: ports in use for {missing}, trying again")

    ready = dict(poller.poll(10 if active else 1000))
    for service, pub in pubs.items():
      if pub in ready:
        # one flag, then the topic. Services have no topics, so anything longer isn't a subscriber of ours.
        request = pub.recv()
        if request == b'\x01':  # the first subscriber came
          # Kept once opened: msgq never frees a reader's slot, and evicts every reader when they run out.
          if service not in subs:
            subs[service] = messaging.sub_sock(service)
          messaging.drain_sock_raw(subs[service])  # what came while nobody was subscribed
          active.add(service)
        elif request == b'\x00':  # the last one left
          active.discard(service)
    for service in active:
      for dat in messaging.drain_sock_raw(subs[service]):
        pubs[service].send(dat, zmq.NOBLOCK)


if __name__ == '__main__':
  main()
