#!/usr/bin/env python3
# Sends finished rlogs, qlogs, startup and error logs, and the video picked in Settings > Developer, to a private repository of the GitHub account
# signed in there. Files go in a release per day (UTC) and stay on this device until the deleter needs the space.
import hashlib
import os
import re
import stat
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
from openpilot.sunnypilot.system import github_login
from openpilot.sunnypilot.system.github_login import GithubError
from openpilot.sunnypilot.system.wifi_watchdog import call
from openpilot.system.loggerd.uploader import listdir_by_creation
from openpilot.system.loggerd.xattr_cache import getxattr, setxattr
from openpilot.system.ui.lib.networkmanager import NM, NM_IFACE, NM_PATH

NetworkType = log.DeviceState.NetworkType

UPLOADS = 'https://uploads.github.com'
LOGS = ('rlog.zst', 'qlog.zst')
OTHER = 'other logs'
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
  """The file may not go on: the network changed, or the login."""


def waiting(params):
  """The finished files that aren't on GitHub yet: rlogs, qlogs, startup and error logs, then video, each oldest first."""
  if not params.get_bool("GithubUploads") or not github_login.load().get('token'):
    return []
  root = Paths.log_root()
  wanted = {name: [] for name in (*LOGS, OTHER, *VIDEO[params.get("GithubUploadVideo", return_default=True)])}
  for folder in (Paths.crash_log_root(), *(os.path.join(root, d) for d in listdir_by_creation(root))):
    is_other = folder == Paths.crash_log_root() or os.path.basename(folder) == 'boot'
    try:
      names = sorted(os.listdir(folder))
    except OSError:  # none yet, or just deleted
      continue
    if any(name.endswith('.lock') for name in names):
      continue
    for name in names:
      files = wanted.get(OTHER if is_other else name)
      if files is None:
        continue
      path = os.path.join(folder, name)
      try:
        st = os.stat(path)
        if stat.S_ISREG(st.st_mode) and st.st_size and getxattr(path, SENT_ATTR) != sent_mark(st):
          files.append(path)
      except OSError:  # just deleted
        pass
  return [path for paths in wanted.values() for path in paths]


def sent_mark(st):
  return str(st.st_mtime_ns).encode()  # an error log may grow after it was sent


def asset_name(path, changed):
  folder, name = os.path.split(path)
  if folder == Paths.crash_log_root():
    name = f'{changed:%H%M%S}--{name}'
  # GitHub renames files with other characters
  return re.sub(r'[^A-Za-z0-9._-]', '_', f'{os.path.basename(folder)}--{name}')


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
    self.size = self.left = os.fstat(f.fileno()).st_size
    self.uploader = uploader
    self.sha256 = hashlib.sha256()
    self.next_check = 0.0
    self.driving = False

  def __len__(self):
    return self.size

  def read(self, size=-1):
    now = time.monotonic()
    if now >= self.next_check:
      if not self.uploader.network_allowed() or github_login.load() != self.uploader.login:
        raise Interrupted
      self.driving = not self.uploader.params.get_bool("IsOffroad")
      self.next_check = now + CHECK_PERIOD
    try:
      data = self.f.read(self.left if size < 0 else min(size, self.left))
    except OSError as e:  # not a network error, as requests would take it for
      raise GithubError("A file can't be read") from e
    self.left -= len(data)
    self.sha256.update(data)
    if self.driving:
      time.sleep(len(data) / DRIVING_RATE)
    return data


class Uploader:
  def __init__(self):
    self.params = Params()
    self.sm = messaging.SubMaster(['deviceState'])
    self.session = requests.Session()
    self.session.headers.update(github_login.HEADERS)
    self.login = {}
    self.repo = ''
    self.day = None  # whose release is loaded
    self.release = 0
    self.room = 0
    self.assets = {}  # name: (id, digest)
    self.failures = 0
    self.attempts = Counter()
    self.retry_at = 0.0  # when the files that failed too often get another chance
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

  def request(self, method, url, **kwargs):
    return github_login.request(self.session, method, url, **kwargs)

  def load_release(self, day):
    """Finds or makes the release with room for this day's files, and what is on GitHub already."""
    self.assets = {}
    for suffix in ('', *(f'-{c}' for c in 'bcdefghijklmnopqrstuvwxyz')):
      tag = f'drives-{day}{suffix}'
      r = self.request('GET', f'{github_login.API}/repos/{self.repo}/releases/tags/{tag}', ok=(200, 404))
      if r.status_code == 404:
        r = self.request('POST', f'{github_login.API}/repos/{self.repo}/releases', ok=(201,), json={
          'tag_name': tag, 'name': tag, 'body': "Drive logs, uploaded by the comma.", 'make_latest': 'false'})
      self.release = r.json()['id']
      assets = []
      for page in range(1, MAX_ASSETS // PAGE + 1):
        found = self.request('GET', f'{github_login.API}/repos/{self.repo}/releases/{self.release}/assets', params={'per_page': PAGE, 'page': page}).json()
        assets += found
        if len(found) < PAGE:
          break
      self.assets |= {a['name']: (a['id'], a['digest']) for a in assets}
      self.room = MAX_ASSETS - len(assets)
      if self.room > 0:
        return
    raise GithubError(f"The releases of {day} are full")

  def use(self, login):
    self.login = login
    self.day = None
    self.session.headers['Authorization'] = f"Bearer {login.get('token')}"

  def check_repo(self):
    url = f"{github_login.API}/repos/{self.login['repo']}"
    r = self.request('GET', url, ok=(200, 401))
    if r.status_code == 401:
      self.use(github_login.renew(self.login))
      r = self.request('GET', url)
    if r.json()['private'] is not True:
      raise GithubError("The repository isn't private")
    self.repo = r.json()['full_name']  # it may have a new name

  def upload(self, path):
    self.check_repo()

    with open(path, 'rb') as f:
      st = os.fstat(f.fileno())
      changed = datetime.fromtimestamp(st.st_mtime, UTC)
      day = f'{changed:%Y-%m-%d}'
      loaded, self.day = self.day, None  # after a failure, look again at what is on GitHub
      if day != loaded or self.room <= 0:
        self.load_release(day)

      name = asset_name(path, changed)
      asset, digest = self.assets.get(name, (None, None))
      if asset is None or digest != f"sha256:{hashlib.file_digest(f, 'sha256').hexdigest()}":
        if asset is not None:  # cut off halfway
          self.request('DELETE', f'{github_login.API}/repos/{self.repo}/releases/assets/{asset}', ok=(204, 404))
          f.seek(0)
        self.attempts[path] += 1
        self.retry_at = time.monotonic() + MAX_WAIT
        body = Body(f, self)
        r = self.request('POST', f'{UPLOADS}/repos/{self.repo}/releases/{self.release}/assets', ok=(201, 400, 422), params={'name': name}, data=body,
                         headers={'Content-Type': 'application/octet-stream'})
        if r.status_code != 201:
          cloudlog.error(f"github_uploader: {name} refused: {r.status_code} {r.text[:500]}")
          raise GithubError("GitHub refused a file")
        asset = r.json()
        if asset['digest'] != f'sha256:{body.sha256.hexdigest()}':
          raise GithubError("A file arrived damaged")
        self.assets[name] = asset['id'], asset['digest']
        self.room -= 1
      self.day = day

    setxattr(path, SENT_ATTR, sent_mark(st))

  def backoff(self, longest):
    self.failures = min(self.failures + 1, 10)
    return min(IDLE_WAIT * 2 ** self.failures, longest)

  def step(self, login):
    """Uploads a file. Returns how long to wait before the next one."""
    if login != self.login:
      self.use(login)
    if not login.get('token'):
      self.show("Sign in again" if login else "Not signed in")
      return IDLE_WAIT
    unsent = waiting(self.params)
    files = [f for f in unsent if self.attempts[f] < ATTEMPTS]
    if unsent and not files:
      self.show(f"{len(unsent)} files failed")
      if time.monotonic() >= self.retry_at:
        self.attempts.clear()
      return IDLE_WAIT
    if not files:
      self.show("Up to date")
      return IDLE_WAIT
    if not self.network_allowed():
      self.failures = 0
      self.show(f"{len(files)} files waiting for a network")
      return IDLE_WAIT

    self.show(f"{len(files)} files to go")
    try:
      path = min(files, key=lambda f: self.attempts[f])  # one that keeps failing doesn't hold up the rest
      self.upload(path)
    except Interrupted:
      self.attempts[path] -= 1
      return 0.0
    except requests.RequestException:
      cloudlog.exception("github_uploader: no answer")
      self.show("No answer from GitHub")
      return self.backoff(MAX_LINK_WAIT)
    except GithubError as e:
      self.show(str(e))
      return max(e.wait, self.backoff(MAX_WAIT))
    except OSError:  # the deleter was first, or it isn't ours
      cloudlog.exception("github_uploader: can't read or mark a file")
      self.attempts[path] += 1
      return GAP
    self.failures = 0
    return GAP


def main():
  os.nice(19)
  set_core_affinity([0, 1, 2, 3])
  uploader = Uploader()
  while True:
    try:
      wait = uploader.step(github_login.load())
    except Exception:
      cloudlog.exception("github_uploader failed")
      wait = 60.0
    until = time.monotonic() + wait
    while time.monotonic() < until and github_login.load() == uploader.login:  # a new login gets its try at once
      time.sleep(1.0)


if __name__ == "__main__":
  main()
