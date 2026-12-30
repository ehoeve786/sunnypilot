#!/usr/bin/env python3
# Publishes the services CANLens reads over ZeroMQ. It only sends, and reads a service only while someone is subscribed.
import os
import signal
import time

import zmq

import openpilot.cereal.messaging as messaging
from openpilot.common.realtime import set_core_affinity
from openpilot.common.swaglog import cloudlog

# the ports cereal's old bridge used (a hash of the name)
PORTS = {'can': 62300, 'carState': 9041, 'deviceState': 17667, 'pandaStates': 50420, 'managerState': 44328, 'logMessage': 52879,
         'errorLogMessage': 38747}
BIND_RETRY = 5.0
SOCKET_OPTIONS = {
  zmq.LINGER: 0,  # stop at once, whatever is still queued
  zmq.MAXMSGSIZE: 1024,  # clients only send their handshake and subscriptions
  zmq.TCP_MAXRT: 30_000,  # ms until a phone that left is dropped, along with its queue
  zmq.TCP_KEEPALIVE: 1,  # the same on a service with nothing to send
  zmq.TCP_KEEPALIVE_IDLE: 30,
  zmq.TCP_KEEPALIVE_INTVL: 10,
}


def bind(ctx, port):
  pub = ctx.socket(zmq.XPUB)
  try:
    for option, value in SOCKET_OPTIONS.items():
      pub.setsockopt(option, value)
    pub.bind(f'tcp://*:{port}')
    return pub
  except zmq.ZMQError:
    pub.close()
    return None


def main():
  os.nice(10)
  set_core_affinity([0, 1, 2, 3])
  # msgq signals its readers at every message, and pyzmq's poll starts its timeout over at every signal
  signal.pthread_sigmask(signal.SIG_BLOCK, {signal.SIGUSR2})
  ctx, poller = zmq.Context(), zmq.Poller()
  services, subs, active = {}, {}, {}  # socket: service, service: msgq reader, socket: reader while someone is subscribed
  warned, next_bind = [], 0.0

  while True:
    # a port can be taken, by another bridge or by an outgoing connection: keep trying, the others work meanwhile
    if len(services) < len(PORTS) and time.monotonic() >= next_bind:
      next_bind = time.monotonic() + BIND_RETRY
      for service in PORTS.keys() - services.values():
        if (pub := bind(ctx, PORTS[service])) is not None:
          services[pub] = service
          poller.register(pub, zmq.POLLIN)
      missing = sorted(PORTS.keys() - services.values())
      if missing and missing != warned:
        cloudlog.warning(f"canlens_bridge: ports in use for {missing}, trying again")
        warned = missing

    for pub, _ in poller.poll(10 if active else 1000):
      # one flag, then the topic. Services have no topics, so anything longer isn't a subscriber of ours.
      request = pub.recv()
      if request == b'\x01':  # the first subscriber came
        service = services[pub]
        # Kept once opened: msgq never frees a reader's slot, and evicts every reader when they run out.
        if service not in subs:
          subs[service] = messaging.sub_sock(service)
        while subs[service].receive(non_blocking=True) is not None:  # what came while nobody was subscribed
          pass
        active[pub] = subs[service]
      elif request == b'\x00':  # the last one left
        active.pop(pub, None)
    for pub, sub in active.items():
      for dat in messaging.drain_sock_raw(sub):
        pub.send(dat, zmq.NOBLOCK)


if __name__ == '__main__':
  main()
