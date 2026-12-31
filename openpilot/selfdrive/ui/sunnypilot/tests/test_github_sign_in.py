from types import SimpleNamespace
from unittest import mock

import raylib_nb as rl

from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui.sunnypilot.layouts.settings import developer, github_sign_in
from openpilot.system.ui.widgets import DialogResult


class TestGithubSignIn(OpenpilotTestCase):
  def setUp(self):
    super().setUp()
    self.ui_state = SimpleNamespace(started=True)
    self.now = 0.0
    texture = SimpleNamespace(id=0, width=64, height=64)
    for target, name, value in (
      (github_sign_in, "make_texture", mock.Mock(return_value=texture)),
      (github_sign_in, "ui_state", self.ui_state),
      (github_sign_in, "device", mock.Mock()),
      (github_sign_in, "time", SimpleNamespace(monotonic=lambda: self.now)),
      (github_sign_in, "alert_dialog", lambda text: text),
      (github_sign_in.github_login, "SignIn", lambda: SimpleNamespace(code='', hint='', repo='', error='', others=[], start=mock.Mock(), canceled=mock.Mock())),
      (github_sign_in.gui_app, "texture", mock.Mock(return_value=texture)),
      (github_sign_in.gui_app, "font", mock.Mock(return_value=SimpleNamespace(texture=SimpleNamespace(id=1)))),
      (github_sign_in.gui_app, "pop_widget", mock.Mock()),
      (github_sign_in.gui_app, "push_widget", mock.Mock()),
    ):
      patcher = mock.patch.object(target, name, value)
      patcher.start()
      self.addCleanup(patcher.stop)
    self.gui_app = github_sign_in.gui_app
    self.dialog = github_sign_in.GithubSignIn()

  def test_ends_with_what_came_of_it(self):
    self.dialog._update_state()
    self.gui_app.pop_widget.assert_not_called()
    self.dialog.sign_in.error = "Canceled on GitHub."
    self.dialog._update_state()
    self.gui_app.push_widget.assert_called_with("Canceled on GitHub.")
    self.dialog.sign_in.error, self.dialog.sign_in.repo, self.dialog.sign_in.others = '', 'me/comma-drives', ['me/other']
    self.dialog._update_state()
    text = self.gui_app.push_widget.call_args.args[0]
    assert 'me/comma-drives' in text and 'me/other' in text

  def test_closes_when_forgotten_or_the_car_is_turned_on(self):
    self.ui_state.started = False
    self.dialog._update_state()
    self.gui_app.pop_widget.assert_not_called()
    self.ui_state.started = True
    self.dialog._update_state()
    self.gui_app.pop_widget.assert_called_once()
    self.dialog = github_sign_in.GithubSignIn()
    self.now = github_sign_in.OPEN_TIME + 1
    self.dialog._update_state()
    assert self.gui_app.pop_widget.call_count == 2
    self.gui_app.push_widget.assert_not_called()

  def test_everything_fits_on_the_screen(self):
    drawn = []
    self.dialog.sign_in.code = 'ABCD-1234'
    self.dialog.sign_in.hint = "The app may use all your repositories. Scan again and pick Only select repositories."
    with mock.patch("openpilot.system.ui.lib.wrap_text.measure_text_cached", side_effect=lambda _, text, size, *__: rl.Vector2(len(text) * size * 0.55, size)), \
         mock.patch.multiple(github_sign_in.rl, clear_background=mock.DEFAULT, draw_texture_pro=mock.DEFAULT,
                             draw_text_ex=lambda font, text, pos, size, *_: drawn.append((text, pos.y + (text.count("\n") + 1) * size))), \
         mock.patch.object(self.dialog._close_btn, "render"), mock.patch.object(self.dialog, "_render_qr_code"):
      self.dialog._render(rl.Rectangle(0, 0, 2160, 1080))
    assert 'ABCD-1234' in [text for text, _ in drawn] and drawn[-1][1] <= 1080

  def test_the_button_signs_in_and_out(self):
    login = {}
    layout = developer.DeveloperLayoutSP.__new__(developer.DeveloperLayoutSP)
    with mock.patch.object(developer.github_login, "load", lambda: login), mock.patch.object(developer.github_login, "sign_out") as sign_out, \
         mock.patch.object(developer, "GithubSignIn", return_value="sign in"), \
         mock.patch.object(developer, "ConfirmDialog", side_effect=lambda text, confirm_text, callback: callback):
      layout._on_github_account_clicked()
      self.gui_app.push_widget.assert_called_with("sign in")
      login['token'] = 'ghu_1'
      layout._on_github_account_clicked()
      confirmed = self.gui_app.push_widget.call_args.args[0]
      confirmed(DialogResult.CANCEL)
      sign_out.assert_not_called()
      confirmed(DialogResult.CONFIRM)
      sign_out.assert_called_once()
