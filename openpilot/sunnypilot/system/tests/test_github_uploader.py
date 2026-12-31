import hashlib
import json
import os
import re
import tempfile
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from types import SimpleNamespace
from unittest import mock
from urllib.parse import parse_qs, urlsplit

from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.system import github_login, github_uploader
from openpilot.system.loggerd import xattr_cache

REPO = '/repos/me/comma-drives'
LOGIN = {'token': 'ghu_1', 'refresh_token': 'ghr_1', 'repo': 'me/comma-drives'}
DAY = 1798675200  # 2026-12-31
NetworkType = github_uploader.NetworkType


class FakeGithub(ThreadingHTTPServer):
  def __init__(self):
    super().__init__(('127.0.0.1', 0), Handler)
    self.private = True
    self.token, self.refresh_token = 'ghu_1', 'ghr_1'
    self.name = 'me/comma-drives'
    self.limited = self.cut_off = self.lose_reply = False
    self.refuse = '\0'  # in a file's name
    self.requests, self.tags, self.assets = [], [], []


class Handler(BaseHTTPRequestHandler):
  def log_message(self, format, *args):  # noqa: A002
    pass

  def answer(self, code, body=None, headers=()):
    data = b'' if body is None else json.dumps(body).encode()
    self.send_response(code)
    for k, v in (('Content-Length', len(data)), *headers):
      self.send_header(k, str(v))
    self.end_headers()
    self.wfile.write(data)

  def handle_any(self):
    s = self.server
    assert isinstance(s, FakeGithub)
    url = urlsplit(self.path)
    query = {k: v[0] for k, v in parse_qs(url.query).items()}
    s.requests.append((self.command, url.path))
    if url.path == '/login/oauth/access_token':
      form = {k: v[0] for k, v in parse_qs(self.rfile.read(int(self.headers['Content-Length'])).decode()).items()}
      if form['grant_type'] != 'refresh_token' or form['refresh_token'] != s.refresh_token:
        return self.answer(200, {'error': 'bad_refresh_token'})
      s.token, s.refresh_token = s.token + '1', s.refresh_token + '1'
      return self.answer(200, {'access_token': s.token, 'refresh_token': s.refresh_token})
    if self.headers['Authorization'] != f'Bearer {s.token}':
      return self.answer(401, {'message': 'Bad credentials'})
    if s.limited:
      return self.answer(403, {'message': 'You have exceeded a secondary rate limit.'}, [('Retry-After', 120)])

    if url.path == REPO:
      return self.answer(200, {'private': s.private, 'full_name': s.name})
    if m := re.fullmatch(f'/repos/{s.name}/releases/tags/(.+)', url.path):
      return self.answer(200, {'id': s.tags.index(m[1])}) if m[1] in s.tags else self.answer(404, {'message': 'Not Found'})
    if self.command == 'POST' and url.path == f'/repos/{s.name}/releases':
      s.tags.append(json.loads(self.rfile.read(int(self.headers['Content-Length'])))['tag_name'])
      return self.answer(201, {'id': len(s.tags) - 1})
    if self.command == 'DELETE':
      s.assets = [a for a in s.assets if a['id'] != int(url.path.rsplit('/', 1)[1])]
      return self.answer(204)

    release = int(url.path.split('/')[5])
    here = [a for a in s.assets if a['release'] == release]
    if self.command == 'GET':
      n, page = int(query['per_page']), int(query['page'])
      return self.answer(200, here[(page - 1) * n:page * n])
    size = int(self.headers['Content-Length'])
    data = self.rfile.read(size // 2 if s.cut_off else size)
    whole = len(data) == size
    asset = {'id': len(s.requests), 'release': release, 'name': query['name'], 'digest': f'sha256:{hashlib.sha256(data).hexdigest()}' if whole else None}
    if s.refuse in query['name'] or any(a['name'] == asset['name'] for a in here):
      return self.answer(422, {'message': 'Validation Failed'})
    s.assets.append(asset)
    if not whole or s.lose_reply:
      self.close_connection = True
      return None
    return self.answer(201, asset)

  do_GET = do_POST = do_DELETE = handle_any


class TestGithubUploader(OpenpilotTestCase):
  def setup_method(self):
    self.root = Path(self.enterContext(tempfile.TemporaryDirectory()))
    self.logs = self.root / 'logs'
    self.logs.mkdir()

    self.github = FakeGithub()
    threading.Thread(target=self.github.serve_forever, args=(0.01,), daemon=True).start()
    self.addCleanup(self.github.server_close)
    self.addCleanup(self.github.shutdown)

    url = f'http://127.0.0.1:{self.github.server_port}'
    self.enterContext(mock.patch.object(github_uploader, 'UPLOADS', url))
    for name, value in (('API', url), ('LOGIN_API', f'{url}/login'), ('FILE', str(self.root / 'tools' / 'login'))):
      self.enterContext(mock.patch.object(github_login, name, value))
    self.enterContext(mock.patch.object(github_uploader.Paths, 'log_root', lambda: str(self.logs)))
    self.crashes = self.root / 'crashes'
    self.enterContext(mock.patch.object(github_uploader.Paths, 'crash_log_root', lambda: str(self.crashes)))

    # not every file system tests run on has these
    self.attrs = {}
    self.enterContext(mock.patch.object(xattr_cache, '_cached_attributes', {}))
    self.enterContext(mock.patch.object(xattr_cache, '_getxattr', lambda path, name: self.attrs.get((path, name))))
    self.enterContext(mock.patch.object(xattr_cache, '_setxattr', lambda path, name, value: self.attrs.update({(path, name): value})))

    self.params = Params()
    self.params.put_bool("GithubUploads", True, block=True)
    self.params.put_bool("IsOffroad", True, block=True)
    self.network = SimpleNamespace(networkType=NetworkType.wifi, networkMetered=False)
    self.metered = self.enterContext(mock.patch.object(github_uploader, 'metered', return_value=False))
    self.enterContext(mock.patch.object(github_uploader.messaging, 'SubMaster', return_value=mock.MagicMock(__getitem__=lambda *_: self.network)))
    self.uploader = self.new_uploader()
    github_login.save(LOGIN)

  def new_uploader(self):
    uploader = github_uploader.Uploader()
    self.addCleanup(uploader.session.close)
    return uploader

  def segment(self, n, names=('rlog.zst', 'qlog.zst', 'qcamera.ts', 'fcamera.hevc', 'ecamera.hevc'), mtime=DAY):
    d = self.logs / f'0000000{n}--abcdef0123--0'
    d.mkdir()
    for name in names:
      (d / name).write_bytes(f'{n} {name}'.encode() * 5000)
      os.utime(d / name, (mtime, mtime))
    return d

  def run_until_idle(self):
    while self.uploader.step(github_login.load()) < github_uploader.IDLE_WAIT:
      pass

  def status(self):
    return self.uploader.status

  def on_github(self):
    return [a['name'].split('--', 3)[0][-1] + ' ' + a['name'].split('--')[-1] for a in self.github.assets if a['digest']]

  def test_logs_go_first_then_the_picked_video(self):
    for n in (1, 2):
      self.segment(n)
    self.segment(3, ['rlog.zst', 'rlog.lock'])
    self.run_until_idle()
    assert self.on_github() == ['1 rlog.zst', '2 rlog.zst', '1 qlog.zst', '2 qlog.zst', '1 qcamera.ts', '2 qcamera.ts']
    assert self.github.assets[0]['name'] == '00000001--abcdef0123--0--rlog.zst'
    assert self.github.tags == ['drives-2026-12-31'] and self.status() == "Up to date"

    self.params.put("GithubUploadVideo", 3, block=True)
    self.run_until_idle()
    assert self.on_github()[6:] == ['1 fcamera.hevc', '2 fcamera.hevc', '1 ecamera.hevc', '2 ecamera.hevc']

    sent = len(self.github.requests)
    self.uploader = self.new_uploader()  # a restart sends nothing twice
    self.run_until_idle()
    assert len(self.github.requests) == sent

  def test_startup_and_error_logs(self):
    for d, name in ((self.logs / 'boot', '00000001--abcdef0123.zst'), (self.crashes, 'error.txt')):
      (d / 'folder').mkdir(parents=True)
      (d / name).write_text("one")
      os.utime(d / name, (DAY, DAY))
    self.run_until_idle()
    with open(self.crashes / 'error.txt', 'a') as f:  # goes again once it grew
      f.write("two")
    os.utime(self.crashes / 'error.txt', (DAY + 61, DAY + 61))
    self.run_until_idle()
    assert [a['name'] for a in self.github.assets] == ['crashes--000000--error.txt', 'boot--00000001--abcdef0123.zst', 'crashes--000101--error.txt']

  def test_nothing_goes_to_a_public_repository(self):
    self.segment(1)
    self.github.private = False
    assert self.uploader.step(github_login.load()) > github_uploader.GAP
    assert self.github.requests == [('GET', REPO)] and self.status() == "The repository isn't private"

  def test_only_over_an_allowed_network(self):
    self.segment(1, ['rlog.zst'])
    self.metered.return_value = True
    self.params.put_bool("GithubUploadMetered", False, block=True)
    self.run_until_idle()
    assert not self.github.requests and self.status() == "1 files waiting for a network"
    self.params.put_bool("GithubUploadMetered", True, block=True)
    self.network.networkType = NetworkType.none
    self.run_until_idle()
    assert not self.github.requests
    self.network.networkType = NetworkType.wifi
    self.run_until_idle()
    assert self.on_github() == ['1 rlog.zst']

  def test_stops_when_the_network_changes_halfway(self):
    f = self.segment(1, ['rlog.zst']) / 'rlog.zst'
    f.write_bytes(bytes(5_000_000))
    self.params.put_bool("GithubUploadMetered", False, block=True)
    with mock.patch.object(github_uploader, 'CHECK_PERIOD', 0.0):
      self.metered.side_effect = [False] * 5 + [True] * 1000
      self.run_until_idle()
    assert not self.on_github() and self.status() == "1 files waiting for a network"
    while not self.github.assets:  # what arrived of it
      time.sleep(0.01)
    self.metered.side_effect = None
    self.run_until_idle()
    assert self.on_github() == ['1 rlog.zst'] and len(self.github.assets) == 1

  def test_stops_when_signed_out_halfway(self):
    self.segment(1, ['rlog.zst'])
    self.metered.side_effect = lambda device_state: github_login.sign_out()
    self.params.put_bool("GithubUploadMetered", False, block=True)
    self.uploader.step(github_login.load())
    assert not self.on_github()

  def test_goes_on_after_a_dropped_link(self):
    self.segment(1, ['rlog.zst'])
    for how in ('cut_off', 'lose_reply'):
      self.github.assets.clear()
      self.attrs.clear()
      self.uploader.day = None
      xattr_cache._cached_attributes.clear()
      setattr(self.github, how, True)
      assert self.uploader.step(github_login.load()) == 2 * github_uploader.IDLE_WAIT and self.status() == "No answer from GitHub"
      setattr(self.github, how, False)
      assert not self.attrs and len(self.github.assets) == 1
      posts = self.github.requests.count(('POST', f'{REPO}/releases/0/assets'))
      self.run_until_idle()
      assert self.on_github() == ['1 rlog.zst'] and len(self.github.assets) == 1 and self.status() == "Up to date"
      # what arrived whole isn't sent again
      assert self.github.requests.count(('POST', f'{REPO}/releases/0/assets')) - posts == (how == 'cut_off')

  def test_a_full_release_gets_a_follower(self):
    for n in range(1, 6):
      self.segment(n, ['rlog.zst'], mtime=DAY + n)
    self.segment(6, ['rlog.zst'], mtime=DAY + 86400)
    with mock.patch.object(github_uploader, 'MAX_ASSETS', 2), mock.patch.object(github_uploader, 'PAGE', 1):
      self.run_until_idle()
    assert self.github.tags == ['drives-2026-12-31', 'drives-2026-12-31-b', 'drives-2026-12-31-c', 'drives-2027-01-01']
    assert [a['release'] for a in self.github.assets] == [0, 0, 1, 1, 2, 3]

  def test_a_file_that_keeps_failing_doesnt_hold_up_the_rest(self):
    self.segment(1, ['rlog.zst'])
    self.segment(2, ['rlog.zst'])
    self.github.refuse = '00000001'
    assert self.uploader.step(github_login.load()) == 2 * github_uploader.IDLE_WAIT and self.status() == "GitHub refused a file"
    assert self.uploader.step(github_login.load()) == github_uploader.GAP and self.on_github() == ['2 rlog.zst']
    waits = [self.uploader.step(github_login.load()) for _ in range(github_uploader.ATTEMPTS)]
    assert waits == [30.0, 60.0, 120.0, 240.0, 480.0, 900.0, 900.0, 900.0, 900.0, github_uploader.IDLE_WAIT]
    assert self.status() == "1 files failed"
    self.github.refuse = '\0'
    self.segment(3, ['rlog.zst'])  # doesn't have to wait for it
    self.run_until_idle()
    assert self.on_github() == ['2 rlog.zst', '3 rlog.zst'] and self.status() == "1 files failed"
    self.uploader.retry_at = 0.0
    self.run_until_idle()
    self.run_until_idle()
    assert self.on_github() == ['2 rlog.zst', '3 rlog.zst', '1 rlog.zst']

  def test_a_file_deleted_on_the_way(self):
    f = self.segment(1, ['rlog.zst']) / 'rlog.zst'
    with mock.patch.object(github_uploader, 'waiting', return_value=[str(f)]):
      f.unlink()
      assert self.uploader.step(github_login.load()) == github_uploader.GAP

  def test_a_file_that_cant_be_marked_doesnt_hold_up_the_rest(self):
    self.segment(1, ['rlog.zst'])
    self.segment(2, ['rlog.zst'])
    mark = xattr_cache._setxattr
    with mock.patch.object(xattr_cache, '_setxattr', side_effect=lambda path, *args: mark(path, *args) if '00000002' in path else open('/nonexistent')):
      for _ in range(3):
        self.uploader.step(github_login.load())
    assert sorted(self.on_github()) == ['1 rlog.zst', '2 rlog.zst'] and len(self.attrs) == 1

  def test_a_file_that_grows_on_the_way_is_sent_as_it_was(self):
    f = self.segment(1, ['rlog.zst']) / 'rlog.zst'
    size = f.stat().st_size
    self.metered.side_effect = lambda device_state: f.open('a').write("more") == 0
    self.params.put_bool("GithubUploadMetered", False, block=True)
    self.uploader.step(github_login.load())
    assert self.uploader.failures == 0 and self.on_github() == ['1 rlog.zst'] and f.stat().st_size > size

  def test_waits_as_long_as_github_asks(self):
    self.segment(1)
    self.github.limited = True
    assert self.uploader.step(github_login.load()) == 120
    assert self.status() == "GitHub asked to wait"

  def test_gets_a_new_token_when_the_old_one_expired(self):
    self.segment(1, ['rlog.zst'])
    self.github.token = 'ghu_other'
    self.run_until_idle()
    assert self.on_github() == ['1 rlog.zst']
    assert github_login.load() == LOGIN | {'token': 'ghu_other1', 'refresh_token': 'ghr_11'}

  def test_signs_out_when_the_login_lapsed(self):
    self.segment(1, ['rlog.zst'])
    self.uploader.step({})
    assert self.status() == "Not signed in" and not self.github.requests
    self.github.token = self.github.refresh_token = 'other'
    self.uploader.step(LOGIN)
    assert self.status() == "Sign in to GitHub again" and github_login.load() == {'repo': LOGIN['repo']}
    self.uploader.step(github_login.load())
    assert self.status() == "Sign in again"

  def test_follows_a_renamed_repository(self):
    self.segment(1, ['rlog.zst'])
    self.github.name = 'me/drives'
    self.run_until_idle()
    assert self.on_github() == ['1 rlog.zst']

  def test_slows_down_while_driving(self):
    f = self.segment(1, ['rlog.zst']) / 'rlog.zst'
    f.write_bytes(bytes(1_000_000))
    now = [0.0]
    self.uploader.login = LOGIN
    clock = SimpleNamespace(monotonic=lambda: now[0], sleep=lambda s: now.__setitem__(0, now[0] + s))
    with mock.patch.object(github_uploader, 'time', clock):
      for offroad in (True, False):
        self.params.put_bool("IsOffroad", offroad, block=True)
        with open(f, 'rb') as opened:
          body = github_uploader.Body(opened, self.uploader)
          start = now[0]
          while body.read(16384):
            pass
        assert abs(now[0] - start - (0 if offroad else 0.5)) < 0.05


class TestMetered(OpenpilotTestCase):
  def test_networkmanager_knows_a_hotspot(self):
    wifi = SimpleNamespace(networkType=NetworkType.wifi, networkMetered=False)
    with mock.patch.object(github_uploader, 'open_dbus_connection'), mock.patch.object(github_uploader, 'call') as call:
      for value, expected in ((0, False), (1, True), (2, False), (3, True), (4, False)):
        call.return_value = (('u', value),)
        assert github_uploader.metered(wifi) == expected
      call.side_effect = OSError
      assert github_uploader.metered(wifi)
      assert not github_uploader.metered(SimpleNamespace(networkType=NetworkType.cell4G, networkMetered=False))
