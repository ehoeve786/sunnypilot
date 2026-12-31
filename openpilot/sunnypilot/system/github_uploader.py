#!/usr/bin/env python3
# Sends finished rlogs, and the video picked in Settings > Developer, to a private GitHub repository. Files go in a release
# per day (UTC), named like CANLens names its own, and stay on this device until the deleter needs the space.
import getpass
import hashlib
import os
import re
import sys
import time
from collections import Counter
from datetime import UTC, datetime

import requests
from jeepney import DBusAddress, Properties
from jeepney.io.blocking import open_dbus_connection

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log
from openpilot.common.hardware.hw import Paths
from openpilot.common.params import Params
from openpilot.common.realtime import set_core_affinity
from openpilot.common.swaglog import cloudlog
from openpilot.common.utils import atomic_write
from openpilot.sunnypilot.system.wifi_watchdog import call
from openpilot.system.loggerd.uploader import listdir_by_creation
from openpilot.system.loggerd.xattr_cache import getxattr, setxattr
from openpilot.system.ui.lib.networkmanager import NM, NM_IFACE, NM_PATH

NetworkType = log.DeviceState.NetworkType

REPO = 'ehoeve786/canlens-logs'
API = f'https://api.github.com/repos/{REPO}'
UPLOADS = f'https://uploads.github.com/repos/{REPO}'
TOKEN = '/data/tools/github-upload-token'  # not a param: rlogs, backups and Sunnylink carry those
TOKEN_FORM = re.compile(r'github_pat_\w+', re.ASCII)  # fine-grained only: a classic token opens every repository
VIDEO = ((), ('qcamera.ts',), ('qcamera.ts', 'fcamera.hevc'), ('qcamera.ts', 'fcamera.hevc', 'ecamera.hevc', 'dcamera.hevc'))
SENT_ATTR = 'user.github.upload'

MAX_ASSETS = 1000  # GitHub's limit per release
PAGE = 100
ATTEMPTS = 10  # to send a file, before a break
DRIVING_RATE = 2e6  # bytes/s
CHECK_PERIOD = 5.0  # s between looks at the network during an upload
IDLE_WAIT = 15.0
GAP = 1.0  # GitHub asks for a second between uploads
MAX_WAIT = 900.0  # after errors from GitHub
MAX_LINK_WAIT = 120.0


class Interrupted(Exception):
  """The file may not go on: the network changed, or the token."""


class GithubError(Exception):
  """The message is shown in Settings."""
  def __init__(self, message, wait=0.0):
    super().__init__(message)
    self.wait = wait


def read_token():
  try:
    with open(TOKEN) as f:
      token = f.read().strip()
  except OSError:
    return ''
  return token if TOKEN_FORM.fullmatch(token) else ''


def save_token(token):
  token = token.strip()
  if not TOKEN_FORM.fullmatch(token):
    raise ValueError("That isn't a fine-grained GitHub token. Those start with github_pat_.")
  os.makedirs(os.path.dirname(TOKEN), exist_ok=True)
  with atomic_write(TOKEN, overwrite=True) as f:  # only its owner can read it
    f.write(token)


def remove_token():
  try:
    os.remove(TOKEN)
  except FileNotFoundError:
    pass


def waiting(params):
  """The finished files that aren't on GitHub yet: rlogs before video, oldest first."""
  if not params.get_bool("GithubUploads") or not read_token():
    return []
  wanted = {name: [] for name in ('rlog.zst', *VIDEO[params.get("GithubUploadVideo", return_default=True)])}
  for segment in listdir_by_creation(Paths.log_root()):
    segment = os.path.join(Paths.log_root(), segment)
    try:
      names = os.listdir(segment)
      if any(name.endswith('.lock') for name in names):
        continue
      for name in wanted.keys() & names:
        path = os.path.join(segment, name)
        if getxattr(path, SENT_ATTR) is None and os.path.getsize(path):
          wanted[name].append(path)
    except OSError:  # just deleted
      pass
  return [path for paths in wanted.values() for path in paths]


def metered(device_state):
  if device_state.networkType != NetworkType.wifi:
    return device_state.networkMetered
  # deviceState only knows what was set by hand. NetworkManager also recognizes a phone's hotspot.
  try:
    with open_dbus_connection(bus='SYSTEM') as conn:
      return call(conn, Properties(DBusAddress(NM_PATH, NM, NM_IFACE)).get('Metered'))[0][1] in (1, 3)  # yes, yes (guessed)
  except Exception:
    cloudlog.exception("github_uploader: is the network metered?")
    return True


class Body:
  """A file as a request's body. Hashes what is sent, slows down while driving, and stops when it may not go on."""
  def __init__(self, f, uploader):
    self.f = f
    self.size = os.fstat(f.fileno()).st_size
    self.uploader = uploader
    self.sha256 = hashlib.sha256()
    self.next_check = 0.0
    self.driving = False

  def __len__(self):
    return self.size

  def read(self, size=-1):
    now = time.monotonic()
    if now >= self.next_check:
      if not self.uploader.network_allowed() or read_token() != self.uploader.token:
        raise Interrupted
      self.driving = not self.uploader.params.get_bool("IsOffroad")
      self.next_check = now + CHECK_PERIOD
    data = self.f.read(size)
    self.sha256.update(data)
    if self.driving:
      time.sleep(len(data) / DRIVING_RATE)
    return data


class Uploader:
  def __init__(self):
    self.params = Params()
    self.sm = messaging.SubMaster(['deviceState'])
    self.session = requests.Session()
    self.session.headers.update({'Accept': 'application/vnd.github+json', 'X-GitHub-Api-Version': '2022-11-28'})
    self.day = None  # whose release is loaded
    self.release = 0
    self.room = 0
    self.assets = {}  # name: (id, digest)
    self.failures = 0
    self.attempts = Counter()
    self.token = ''
    self.status = None

  def show(self, status):
    if status != self.status:
      self.params.put("GithubUploadStatus", status)
      self.status = status

  def network_allowed(self):
    self.sm.update(0)
    device_state = self.sm['deviceState']
    if device_state.networkType == NetworkType.none:
      return False
    return self.params.get_bool("GithubUploadMetered") or not metered(device_state)

  def request(self, method, url, ok=(200,), **kwargs):
    r = self.session.request(method, url, timeout=(10, 60), **kwargs)
    if r.status_code in ok:
      return r
    cloudlog.warning(f"github_uploader: {method} {url} {r.status_code} {r.text[:500]}")
    if r.status_code == 401:
      raise GithubError("GitHub refused the token")
    if r.status_code in (403, 429):
      if r.status_code == 429 or 'Retry-After' in r.headers or 'rate limit' in r.text.lower():
        raise GithubError("GitHub asked to wait", wait=float(r.headers.get('Retry-After', 60)))
      raise GithubError("The token isn't allowed to upload")
    if r.status_code == 404:
      raise GithubError("The token can't open the repository")
    raise GithubError(f"GitHub error {r.status_code}")

  def load_release(self, day):
    """Finds or makes the release with room for this day's files, and what is on GitHub already."""
    self.assets = {}
    for suffix in ('', *(f'-{c}' for c in 'bcdefghijklmnopqrstuvwxyz')):
      tag = f'drives-{day}{suffix}'
      r = self.request('GET', f'{API}/releases/tags/{tag}', ok=(200, 404))
      if r.status_code == 404:
        r = self.request('POST', f'{API}/releases', ok=(201,), json={
          'tag_name': tag, 'name': tag, 'body': "Drive logs, uploaded by the comma.", 'make_latest': 'false'})
      self.release = r.json()['id']
      assets = []
      for page in range(1, MAX_ASSETS // PAGE + 1):
        found = self.request('GET', f'{API}/releases/{self.release}/assets', params={'per_page': PAGE, 'page': page}).json()
        assets += found
        if len(found) < PAGE:
          break
      self.assets |= {a['name']: (a['id'], a['digest']) for a in assets}
      self.room = MAX_ASSETS - len(assets)
      if self.room > 0:
        return
    raise GithubError(f"The releases of {day} are full")

  def upload(self, path):
    if self.request('GET', API).json().get('private') is not True:
      raise GithubError("The repository isn't private")

    with open(path, 'rb') as f:
      day = datetime.fromtimestamp(os.fstat(f.fileno()).st_mtime, UTC).strftime('%Y-%m-%d')
      loaded, self.day = self.day, None  # after a failure, look again at what is on GitHub
      if day != loaded or self.room <= 0:
        self.load_release(day)

      name = f'{os.path.basename(os.path.dirname(path))}--{os.path.basename(path)}'
      asset, digest = self.assets.get(name, (None, None))
      if asset is None or digest != f"sha256:{hashlib.file_digest(f, 'sha256').hexdigest()}":
        if asset is not None:  # cut off halfway
          self.request('DELETE', f'{API}/releases/assets/{asset}', ok=(204, 404))
          f.seek(0)
        self.attempts[path] += 1
        body = Body(f, self)
        r = self.request('POST', f'{UPLOADS}/releases/{self.release}/assets', ok=(201, 400, 422), params={'name': name}, data=body,
                         headers={'Content-Type': 'application/octet-stream'})
        if r.status_code != 201:
          cloudlog.error(f"github_uploader: {name} refused: {r.status_code} {r.text[:500]}")
          raise GithubError("GitHub refused a file")
        if r.json()['digest'] != f'sha256:{body.sha256.hexdigest()}':
          raise GithubError("A file arrived damaged")
        self.room -= 1
      self.day = day

    setxattr(path, SENT_ATTR, b'1')

  def backoff(self, longest):
    self.failures = min(self.failures + 1, 10)
    return min(IDLE_WAIT * 2 ** self.failures, longest)

  def step(self, token):
    """Uploads a file. Returns how long to wait before the next one."""
    if not token:
      self.show("No token")
      return IDLE_WAIT
    unsent = waiting(self.params)
    files = [f for f in unsent if self.attempts[f] < ATTEMPTS]
    if unsent and not files:
      self.show(f"{len(unsent)} files failed")
      self.attempts.clear()
      return MAX_WAIT
    if not files:
      self.show("Up to date")
      return IDLE_WAIT
    if not self.network_allowed():
      self.failures = 0
      self.show(f"{len(files)} files waiting for a network")
      return IDLE_WAIT

    self.show(f"{len(files)} files to go")
    self.token = token
    self.session.headers['Authorization'] = f'Bearer {token}'
    try:
      self.upload(min(files, key=lambda f: self.attempts[f]))  # one that keeps failing doesn't hold up the rest
    except Interrupted:
      return 0.0
    except requests.RequestException:
      cloudlog.exception("github_uploader: no answer")
      self.show("No answer from GitHub")
      return self.backoff(MAX_LINK_WAIT)
    except GithubError as e:
      self.show(str(e))
      return max(e.wait, self.backoff(MAX_WAIT))
    except FileNotFoundError:  # the deleter was first
      return 0.0
    self.failures = 0
    return GAP


def main():
  os.nice(19)
  set_core_affinity([0, 1, 2, 3])
  uploader = Uploader()
  while True:
    token = read_token()
    try:
      wait = uploader.step(token)
    except Exception:
      cloudlog.exception("github_uploader failed")
      wait = 60.0
    until = time.monotonic() + wait
    while time.monotonic() < until and read_token() == token:  # a new token gets its try at once
      time.sleep(1.0)


if __name__ == "__main__":
  if sys.argv[1:] == ['token']:
    save_token(getpass.getpass("GitHub token (nothing shows while you paste it): "))
    print("Saved.")
  else:
    main()
