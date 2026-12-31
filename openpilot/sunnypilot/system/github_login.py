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

APP = 'comma-drive-logs'
CLIENT_ID = 'Iv23liyhew4A3kDvcgvl'  # not a secret
INSTALL_URL = f'https://github.com/apps/{APP}/installations/new'  # sends them on to CODE_URL
CODE_URL = 'github.com/login/device'
LOGIN_API = 'https://github.com/login'
API = 'https://api.github.com'
REPO = 'comma-drives'
HEADERS = {'Accept': 'application/vnd.github+json', 'X-GitHub-Api-Version': '2022-11-28'}
FILE = '/data/tools/github-login'  # not a param: rlogs, backups and Sunnylink carry those
TIMEOUT = (10, 60)
CHECK_PERIOD = 5.0
NO_ANSWER = "No answer from GitHub, trying again"


class GithubError(Exception):
  """The message is shown in Settings."""
  def __init__(self, message, wait=0.0):
    super().__init__(message)
    self.wait = wait


def request(session, method, url, ok=(200,), **kwargs):
  r = session.request(method, url, timeout=TIMEOUT, **kwargs)
  if r.status_code in ok:
    return r
  cloudlog.warning(f"github: {method} {url} {r.status_code} {r.text[:500]}")
  if r.status_code >= 500:
    r.raise_for_status()
  if r.status_code == 401:
    raise GithubError("GitHub refused the login")
  if r.status_code in (403, 429):
    if r.status_code == 429 or 'Retry-After' in r.headers or 'rate limit' in r.text.lower():
      raise GithubError("GitHub asked to wait", wait=float(r.headers.get('Retry-After', 60)))
    raise GithubError("GitHub doesn't allow it")
  if r.status_code == 404:
    raise GithubError("The repository can't be opened")
  raise GithubError(f"GitHub error {r.status_code}")


def load():
  """The saved login: token, refresh_token and repo. Only the repo once it lapsed, empty when signed out."""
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
  return requests.post(LOGIN_API + path, data={'client_id': CLIENT_ID, **data}, headers={'Accept': 'application/json'}, timeout=TIMEOUT).json()


def renew(login):
  """A token lasts 8 hours. A refresh token gets the next pair, once, within 6 months."""
  answer = ask('/oauth/access_token', grant_type='refresh_token', refresh_token=login['refresh_token'])
  if 'access_token' not in answer:
    cloudlog.error(f"github_login: not renewed: {answer.get('error')}")
    if answer.get('error') == 'bad_refresh_token' and load() == login:
      save({'repo': login['repo']})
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
      while not self.set_up(tokens) and not self.canceled.wait(CHECK_PERIOD):
        pass
    except GithubError as e:
      self.error = str(e)
    except Exception:
      cloudlog.exception("github_login failed")
      self.error = "Signing in to GitHub failed."

  def set_up(self, tokens):
    """Finds the app's installation, makes the repository and saves the login. False when it has to be tried again."""
    try:
      user = self.request('GET', '/user').json()['login']
      installations = self.request('GET', '/user/installations', params={'per_page': 100}).json()['installations']
      mine = [i for i in installations if i['account']['login'] == user]
      if not mine:
        self.hint = "The app isn't installed yet. Scan the QR code and tap Install."
        return False
      if mine[0]['repository_selection'] != 'selected':
        self.hint = "The app may use all your repositories. Scan again and pick Only select repositories."
        return False
      self.hint = "Making the repository"
      repo = self.make_repo(user)
      repos = self.request('GET', f"/user/installations/{mine[0]['id']}/repositories", params={'per_page': 100}).json()['repositories']
    except requests.RequestException:  # the hotspot may drop while the phone is in use
      self.hint = NO_ANSWER
      return False
    if not self.canceled.is_set():
      save({'token': tokens['access_token'], 'refresh_token': tokens['refresh_token'], 'repo': repo})
      self.others = [r['full_name'] for r in repos if r['full_name'] != repo]
      self.repo = repo
    return True

  def get_tokens(self):
    """Shows a code and waits for it to be typed in. None once it's too old."""
    try:
      answer = ask('/device/code')
    except requests.RequestException:
      self.hint = NO_ANSWER
      self.canceled.wait(CHECK_PERIOD)
      return None
    self.hint = ''
    if 'user_code' not in answer:
      cloudlog.error(f"github_login: no code: {answer.get('error')}")
      raise GithubError("GitHub gave no code.")
    self.code = answer['user_code']
    interval, until = answer['interval'], time.monotonic() + answer['expires_in']
    while time.monotonic() < until and not self.canceled.wait(interval):
      try:
        tokens = ask('/oauth/access_token', device_code=answer['device_code'], grant_type='urn:ietf:params:oauth:grant-type:device_code')
      except requests.RequestException:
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

  def request(self, method, path, **kwargs):
    return request(self.session, method, API + path, **kwargs)

  def make_repo(self, user):
    for name in (REPO, *(f'{REPO}-{n}' for n in range(2, 10))):
      r = self.request('GET', f'/repos/{user}/{name}', ok=(200, 404))
      if r.status_code == 200 and self.request('GET', f'/repos/{user}/{name}/commits', ok=(200, 409), params={'per_page': 1}).status_code == 409:
        continue  # empty: it can't have releases
      if r.status_code == 404:  # free, or one the app may not see
        r = self.request('POST', '/user/repos', ok=(201, 422), json={
          'name': name, 'private': True, 'auto_init': True, 'has_issues': False, 'has_wiki': False,  # a release needs a first commit
          'description': "Drive logs from a comma. They show where you drive: keep this private."})
      if r.status_code != 422 and r.json()['private'] is True and not r.json()['archived']:
        return r.json()['full_name']
    raise GithubError(f"The names {REPO} to {REPO}-9 are all taken on GitHub.")
