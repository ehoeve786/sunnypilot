#!/usr/bin/env python3
"""Runs in Home Assistant: comma_route.py [latitude longitude]

Writes the car's destination, encrypted, to a file in www that the comma reads. comma_route.link next to this
script holds the same link as the comma: https://address/local/name#key
"""
import base64
import json
import os
import sys
import time
from urllib.parse import urlsplit

from cryptography.hazmat.primitives.ciphers.aead import AESGCM

FOLDER = os.path.dirname(os.path.abspath(__file__))


def seal(key: bytes, destination: list[str], now: float) -> bytes:
  content = {"time": now}
  if len(destination) == 2 and "None" not in destination:
    content |= {"latitude": float(destination[0]), "longitude": float(destination[1])}
  nonce = os.urandom(12)
  # padded: the size doesn't tell whether there is a route
  return nonce + AESGCM(key).encrypt(nonce, json.dumps(content).ljust(120).encode(), None)


def main(folder: str = FOLDER, arguments: list[str] | None = None):
  with open(os.path.join(folder, "comma_route.link")) as f:
    link = urlsplit(f.read().strip())
  key = base64.urlsafe_b64decode(link.fragment + "=" * (-len(link.fragment) % 4))
  path = os.path.join(folder, "www", os.path.basename(link.path))
  with open(path + ".new", "wb") as f:
    f.write(seal(key, sys.argv[1:] if arguments is None else arguments, time.time()))
  os.replace(path + ".new", path)


if __name__ == "__main__":
  main()
