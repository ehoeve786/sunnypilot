import os

from openpilot.common.utils import atomic_write


def save(path: str, data: bytes):
  os.makedirs(os.path.dirname(path), mode=0o700, exist_ok=True)
  with atomic_write(path, "wb", overwrite=True) as f:  # only its owner can read it
    f.write(data)
