import time

import raylib_nb as rl

from openpilot.common.qrcode import make_texture
from openpilot.selfdrive.ui.ui_state import device, ui_state
from openpilot.selfdrive.ui.widgets.pairing_dialog import PairingDialog
from openpilot.sunnypilot.system import github_login
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.wrap_text import wrap_text
from openpilot.system.ui.widgets.confirm_dialog import alert_dialog

OPEN_TIME = 20 * 60  # s: a code lasts 15 minutes
MARGIN, TITLE, TEXT, CODE = 70, 75, 47, 110


class GithubSignIn(PairingDialog):
  def __init__(self):
    super().__init__()
    self.sign_in = github_login.SignIn()
    self.qr_texture = make_texture(github_login.INSTALL_URL)
    self.close_at = time.monotonic() + OPEN_TIME
    self.started = ui_state.started

  def show_event(self):
    super().show_event()
    device.set_override_interactive_timeout(OPEN_TIME)
    self.sign_in.start()

  def hide_event(self):
    super().hide_event()
    device.set_override_interactive_timeout(None)
    self.sign_in.canceled.set()

  def _update_state(self):
    self.started = self.started and ui_state.started
    if time.monotonic() > self.close_at or ui_state.started != self.started:  # forgotten, or the car was just turned on
      gui_app.pop_widget()
    elif self.sign_in.repo or self.sign_in.error:
      gui_app.pop_widget()
      text = self.sign_in.error or tr("Signed in. Drives go to {}.").format(self.sign_in.repo)
      if self.sign_in.others:
        text += " " + tr("The app may also change {}. You can remove that under Settings > Applications on GitHub."
                         ).format(", ".join(self.sign_in.others[:3]))
      gui_app.push_widget(alert_dialog(text))

  def _render(self, rect: rl.Rectangle) -> int:
    rl.clear_background(rl.Color(224, 224, 224, 255))
    self._close_btn.render(rl.Rectangle(rect.x + MARGIN - 20, rect.y + MARGIN - 20, 120, 120))

    half = (rect.width - 2 * MARGIN) / 2
    qr_size = min(half, rect.height - 2 * MARGIN) - 40
    self._render_qr_code(rl.Rectangle(rect.x + rect.width - MARGIN - qr_size, rect.y + MARGIN, qr_size, qr_size))

    y = rect.y + MARGIN + 120
    for text, weight, size in (
      (tr("Sign in to GitHub"), FontWeight.NORMAL, TITLE),
      (tr("1. Scan the QR code. Pick Only select repositories, and if it wants one, one that doesn't matter to you. Tap Install."), FontWeight.BOLD, TEXT),
      (tr("2. Type this code at {} and approve:").format(github_login.CODE_URL), FontWeight.BOLD, TEXT),
      (self.sign_in.code or "...", FontWeight.BOLD, CODE),
      (self.sign_in.hint or tr("Installed it before? Go straight to step 2."), FontWeight.NORMAL, TEXT),
    ):
      font = gui_app.font(weight)
      lines = wrap_text(font, text, size, int(half - 40))
      rl.draw_text_ex(font, "\n".join(lines), rl.Vector2(rect.x + MARGIN, y), size, 0.0, rl.BLACK)
      y += len(lines) * size + 40
    return -1
