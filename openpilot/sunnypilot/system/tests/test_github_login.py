import stat
import tempfile
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

import requests

from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.system import github_login

CODE = {'device_code': 'secret', 'user_code': 'ABCD-1234', 'interval': 5, 'expires_in': 900}
PENDING = {'error': 'authorization_pending'}
TOKENS = {'access_token': 'ghu_1', 'refresh_token': 'ghr_1'}


class TestGithubLogin(OpenpilotTestCase):
  def setup_method(self):
    self.file = Path(self.enterContext(tempfile.TemporaryDirectory())) / 'tools' / 'login'
    self.enterContext(mock.patch.object(github_login, 'FILE', str(self.file)))
    self.now = 0.0
    self.enterContext(mock.patch.object(github_login, 'time', SimpleNamespace(monotonic=lambda: self.now)))
    self.waits, self.cancel_after = [], float('inf')
    self.installations = [('someorg', 'all'), ('me', 'selected')]
    self.repos: dict[str, bool | None] = {}  # name: private, None when the app can't see it
    self.created: list[str] = []
    self.drops = 0
    self.empty = ''

  def sign_in(self, *answers):
    """Runs a sign-in with these answers from the login pages."""
    s = github_login.SignIn()
    self.addCleanup(s.session.close)
    self.shown = []
    self.enterContext(mock.patch.object(s, 'request', self.request))

    def wait(seconds):
      self.now += seconds
      self.waits.append(seconds)
      self.shown.append((s.code, s.hint))
      return self.now > self.cancel_after
    s.canceled = mock.Mock(wait=wait, is_set=lambda: self.now > self.cancel_after)
    with mock.patch.object(github_login, 'ask', side_effect=answers) as self.ask:
      s.run()
    return s

  def request(self, method, path, ok=(200,), json=None, params=None):
    if self.drops:
      self.drops -= 1
      raise requests.ConnectionError
    json = json or {}
    if path == '/user':
      code, body = 200, {'login': 'me'}
    elif path == '/user/installations':
      code, body = 200, {'installations': [{'id': i, 'account': {'login': a}, 'repository_selection': s}
                                        for i, (a, s) in enumerate(self.installations)]}
    elif path == '/user/installations/1/repositories':
      code, body = 200, {'repositories': [{'full_name': 'me/comma-drives'}, {'full_name': 'me/other'}]}
    elif method == 'POST':
      assert json['private'] and json['auto_init']
      code, body = (422, {}) if json['name'] in self.repos else (201, {'private': True, 'archived': False, 'full_name': f"me/{json['name']}"})
      if code == 201:
        self.created.append(json['name'])
    elif path.endswith('/commits'):
      code, body = 409 if path.split('/')[3] == self.empty else 200, {}
    else:
      name = path.rsplit('/', 1)[1]
      private = self.repos.get(name)
      code, body = (404, {}) if private is None else (200, {'private': private, 'archived': False, 'full_name': f'me/{name}'})
    assert code in ok
    return SimpleNamespace(status_code=code, json=lambda: body)

  def test_signs_in_and_makes_the_repository(self):
    s = self.sign_in(CODE, PENDING, {'error': 'slow_down', 'interval': 10}, requests.ConnectionError(), TOKENS)
    assert (s.repo, s.others, s.error) == ('me/comma-drives', ['me/other'], '') and self.created == ['comma-drives']
    assert self.waits == [5, 5, 10, 10] and self.shown[0] == ('ABCD-1234', '')
    assert github_login.load() == {'token': 'ghu_1', 'refresh_token': 'ghr_1', 'repo': 'me/comma-drives'}
    assert stat.S_IMODE(self.file.stat().st_mode) == 0o600
    github_login.sign_out()
    github_login.sign_out()
    assert github_login.load() == {}

  def test_an_old_code_is_replaced(self):
    old = CODE | {'expires_in': 5}
    assert self.sign_in(old, PENDING, CODE | {'user_code': 'NEW'}, {'error': 'expired_token'}, CODE, TOKENS).repo
    assert [code for code, _ in self.shown] == ['ABCD-1234', 'NEW', 'ABCD-1234']

  def test_what_ends_it(self):
    for answers, error in (([CODE, {'error': 'access_denied'}], "Canceled on GitHub."),
                           ([CODE, {'error': 'device_flow_disabled'}], "GitHub refused to sign this device in."),
                           ([{'error': 'Not Found'}], "GitHub gave no code.")):
      s = self.sign_in(*answers)
      assert (s.repo, s.error) == ('', error) and github_login.load() == {}

  def test_closing_the_screen_saves_nothing(self):
    self.cancel_after = 7
    s = self.sign_in(CODE, PENDING)
    assert (s.repo, s.error) == ('', '') and github_login.load() == {}

  def test_waits_for_an_installation_on_picked_repositories(self):
    for installations, hint in (([], "isn't installed"), ([('me', 'all')], "all your repositories")):
      self.now, self.cancel_after = 0.0, 12
      self.installations = installations
      s = self.sign_in(CODE, TOKENS)
      assert hint in s.hint and not self.created and github_login.load() == {}

  def test_goes_on_after_the_link_dropped(self):
    self.drops = 2
    s = self.sign_in(requests.ConnectionError(), CODE, TOKENS)
    assert s.repo == 'me/comma-drives' and self.waits == [5, 5, 5, 5] and self.shown[0] == ('', github_login.NO_ANSWER)

  def test_picks_a_repository(self):
    self.repos = {'comma-drives': True}  # made by an earlier sign-in
    assert self.sign_in(CODE, TOKENS).repo == 'me/comma-drives' and not self.created
    self.repos = {'comma-drives': None, 'comma-drives-2': False}  # not the app's, public
    assert self.sign_in(CODE, TOKENS).repo == 'me/comma-drives-3' and self.created == ['comma-drives-3']
    self.repos, self.empty = {'comma-drives': True, 'x': None}, 'comma-drives'
    assert self.sign_in(CODE, TOKENS).repo == 'me/comma-drives-2'
    self.repos = dict.fromkeys(['comma-drives', *(f'comma-drives-{n}' for n in range(2, 10))])
    assert 'all taken' in self.sign_in(CODE, TOKENS).error

  def test_signing_out_while_renewing_stays_signed_out(self):
    login = {'token': 'a', 'refresh_token': 'b', 'repo': 'me/x'}
    github_login.save(login)
    with mock.patch.object(github_login, 'ask', side_effect=lambda *_, **__: github_login.sign_out() or TOKENS):
      assert github_login.renew(login) == login | {'token': 'ghu_1', 'refresh_token': 'ghr_1'}
    assert github_login.load() == {}
    with mock.patch.object(github_login, 'ask', return_value={'error': 'bad_refresh_token'}), self.assertRaises(github_login.GithubError):
      github_login.renew(login)
    assert github_login.load() == {}
