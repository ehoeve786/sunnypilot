# Signs this device in to GitHub for github_uploader. The person installs the fork's GitHub App on their account and types a
# code there (OAuth's device flow, which needs no secret). The app may only use the repositories picked for it and those it
# makes, so a stolen login opens no other repository.
import json
import os
import threading
import time

import requests

from openpilot.common.swaglog import cloudlog
from openpilot.common.utils import atomic_write

APP = 'ehoeve786-drive-logs'
CLIENT_ID = ''
INSTALL_URL = f'https://github.com/apps/{APP}/installations/new'  # sends them on to CODE_URL
CODE_URL = 'github.com/login/device'
LOGIN_API = 'https://github.com/login'
API = 'https://api.github.com'
REPO = 'comma-drives'
HEADERS = {'Accept': 'application/vnd.github+json', 'X-GitHub-Api-Version': '2022-11-28'}
FILE = '/data/tools/github-login'  # not a param: rlogs, backups and Sunnylink carry those
TIMEOUT = (10, 60)
CHECK_PERIOD = 5.0


class GithubError(Exception):
  """The message is shown in Settings."""
  def __init__(self, message, wait=0.0):
    super().__init__(message)
    self.wait = wait


def load():
  """The saved login: token, refresh_token and repo. Empty when signed out."""
  try:
    with open(FILE) as f:
      return json.load(f)
  except (OSError, ValueError):
    return {}


def save(login):
  os.makedirs(os.path.dirname(FILE), exist_ok=True)
  with atomic_write(FILE, overwrite=True) as f:  # only its owner can read it
    json.dump(login, f)


def sign_out():
  try:
    os.remove(FILE)
  except FileNotFoundError:
    pass


def ask(path, **data):
  """A question to GitHub's login pages. These answer an error with a 200 too."""
  answer = requests.post(LOGIN_API + path, data={'client_id': CLIENT_ID, **data}, headers={'Accept': 'application/json'}, timeout=TIMEOUT)
  try:
    return answer.json()
  except ValueError:
    raise GithubError(f"GitHub error {answer.status_code}") from None


def renew(login):
  """A token lasts 8 hours. A refresh token gets the next pair, once, within 6 months."""
  answer = ask('/oauth/access_token', grant_type='refresh_token', refresh_token=login['refresh_token'])
  if 'access_token' not in answer:
    cloudlog.error(f"github_login: not renewed: {answer.get('error')}")
    if answer.get('error') == 'bad_refresh_token':
      sign_out()
    raise GithubError("Sign in to GitHub again")
  new = login | {'token': answer['access_token'], 'refresh_token': answer['refresh_token']}
  if load() == login:  # not signed out meanwhile
    save(new)
  return new


class SignIn(threading.Thread):
  """Runs until it's signed in, failed or canceled. What to show is in code and hint, how it ended in repo or error."""
  def __init__(self):
    super().__init__(daemon=True)
    self.canceled = threading.Event()
    self.code = ''
    self.hint = ''
    self.repo = ''
    self.others = []  # what else the app may write to
    self.installation = 0
    self.error = ''
    self.session = requests.Session()
    self.session.headers.update(HEADERS)

  def run(self):
    try:
      tokens = None
      while tokens is None and not self.canceled.is_set():
        tokens = self.get_tokens()
      if tokens is None:
        return
      self.code = ''
      self.session.headers['Authorization'] = f"Bearer {tokens['access_token']}"
      user = self.request('GET', '/user').json()['login']
      while not self.installed(user):
        if self.canceled.wait(CHECK_PERIOD):
          return
      self.hint = "Making the repository"
      repo = self.make_repo(user)
      if not self.canceled.is_set():
        repos = self.request('GET', f'/user/installations/{self.installation}/repositories', params={'per_page': 100}).json()['repositories']
        self.others = [r['full_name'] for r in repos if r['full_name'] != repo]
        save({'token': tokens['access_token'], 'refresh_token': tokens['refresh_token'], 'repo': repo})
        self.repo = repo
    except GithubError as e:
      self.error = str(e)
    except requests.RequestException:
      cloudlog.exception("github_login: no answer")
      self.error = "No answer from GitHub. Check the internet connection."
    except Exception:
      cloudlog.exception("github_login failed")
      self.error = "Signing in to GitHub failed."

  def get_tokens(self):
    """Shows a code and waits for it to be typed in. None once it's too old."""
    answer = ask('/device/code')
    if 'user_code' not in answer:
      cloudlog.error(f"github_login: no code: {answer.get('error')}")
      raise GithubError("GitHub gave no code.")
    self.code = answer['user_code']
    interval, until = answer['interval'], time.monotonic() + answer['expires_in']
    while time.monotonic() < until and not self.canceled.wait(interval):
      try:
        tokens = ask('/oauth/access_token', device_code=answer['device_code'], grant_type='urn:ietf:params:oauth:grant-type:device_code')
      except requests.RequestException:  # the hotspot may drop while the phone is in use
        continue
      if 'access_token' in tokens:
        return tokens
      error = tokens.get('error')
      if error == 'slow_down':
        interval = tokens.get('interval', interval + 5)
      elif error == 'access_denied':
        raise GithubError("Canceled on GitHub.")
      elif error == 'expired_token':
        break
      elif error != 'authorization_pending':
        cloudlog.error(f"github_login: {error}")
        raise GithubError("GitHub refused to sign this device in.")
    return None

  def request(self, method, path, ok=(200,), **kwargs):
    r = self.session.request(method, API + path, timeout=TIMEOUT, **kwargs)
    if r.status_code not in ok:
      cloudlog.error(f"github_login: {method} {path} {r.status_code} {r.text[:500]}")
      raise GithubError(f"GitHub error {r.status_code}")
    return r

  def installed(self, user):
    for installation in self.request('GET', '/user/installations', params={'per_page': 100}).json()['installations']:
      if installation['account']['login'] == user:
        if installation['repository_selection'] == 'selected':
          self.installation = installation['id']
          return True
        self.hint = "The app may use all your repositories. Scan again and pick Only select repositories."
        return False
    self.hint = "The app isn't installed yet. Scan the QR code and tap Install."
    return False

  def make_repo(self, user):
    for name in (REPO, *(f'{REPO}-{n}' for n in range(2, 10))):
      r = self.request('GET', f'/repos/{user}/{name}', ok=(200, 404))
      if r.status_code == 404:  # free, or one the app may not see
        r = self.request('POST', '/user/repos', ok=(201, 422), json={
          'name': name, 'private': True, 'auto_init': True, 'has_issues': False, 'has_wiki': False,  # a release needs a first commit
          'description': "Drive logs from a comma. They show where you drive: keep this private."})
      if r.status_code != 422 and r.json()['private'] is True:
        return r.json()['full_name']
    raise GithubError(f"The names {REPO} to {REPO}-9 are all taken on GitHub.")
