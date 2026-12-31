"""The link to the destination at home: https://address/of/file#key. The key opens the file and is never sent.

It isn't a param, so it stays out of the logs and out of sunnylink's reach.
"""
import base64
import contextlib
import os
from urllib.parse import urlsplit

from openpilot.sunnypilot.navd.private_file import save

LINK_PATH = "/data/tools/home-route/link"
KEY_SIZE = 16


def split_link(text: str) -> tuple[str, bytes] | None:
  """The address and the key."""
  text = text.strip()
  try:
    parts = urlsplit(text if "://" in text else f"https://{text}")
    key = base64.urlsafe_b64decode(parts.fragment + "=" * (-len(parts.fragment) % 4))
    if parts.scheme != "https" or not parts.hostname or parts.username is not None or len(key) != KEY_SIZE:
      return None
  except ValueError:
    return None
  return parts._replace(fragment="").geturl(), key


def load_link() -> tuple[str, bytes] | None:
  try:
    with open(LINK_PATH) as f:
      return split_link(f.read())
  except (OSError, ValueError):
    return None


def save_link(text: str) -> bool:
  if split_link(text) is None:
    return False
  save(LINK_PATH, text.strip().encode())
  return True


def remove_link():
  with contextlib.suppress(FileNotFoundError):
    os.unlink(LINK_PATH)
