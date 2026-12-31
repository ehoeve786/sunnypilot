"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import datetime
import os
from pathlib import Path

from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.selfdrive.ui.layouts.settings.developer import DeveloperLayout
from openpilot.common.hardware import PC
from openpilot.common.hardware.hw import Paths
from openpilot.selfdrive.ui.sunnypilot.layouts.settings.github_sign_in import GithubSignIn
from openpilot.sunnypilot.system import github_login
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets import DialogResult
from openpilot.system.ui.widgets.confirm_dialog import ConfirmDialog
from openpilot.system.ui.widgets.list_view import button_item

from openpilot.system.ui.sunnypilot.widgets.html_render import HtmlModalSP
from openpilot.system.ui.sunnypilot.widgets.list_view import button_item_sp, multiple_button_item_sp, toggle_item_sp

PREBUILT_PATH = os.path.join(Paths.comma_home(), "prebuilt") if PC else "/data/openpilot/prebuilt"


class DeveloperLayoutSP(DeveloperLayout):
  def __init__(self):
    super().__init__()
    self.error_log_path = os.path.join(Paths.crash_log_root(), "error.log")
    self._is_release_branch: bool = self._is_release or ui_state.params.get_bool("IsReleaseSpBranch")
    self._is_development_branch: bool = ui_state.params.get_bool("IsTestedBranch") or ui_state.params.get_bool("IsDevelopmentBranch")
    self._github_login: dict = {}
    self._github_status = ""
    self._initialize_items()

    for item in self.items:
      self._scroller.add_widget(item)

  def _initialize_items(self):
    self.show_advanced_controls = toggle_item_sp(tr("Show Advanced Controls"),
                                                 tr("Toggle visibility of advanced sunnypilot controls.<br>This only changes the visibility of the toggles; " +
                                                    "it does not change the actual enabled/disabled state."), param="ShowAdvancedControls")

    self.enable_github_runner_toggle = toggle_item_sp(tr("GitHub Runner Service"), tr("Enables or disables the GitHub runner service."),
                                                      param="EnableGithubRunner")

    self.enable_copyparty_toggle = toggle_item_sp(tr("copyparty Service"),
                                                  tr("copyparty is a very capable file server, you can use it to download your routes, view your logs " +
                                                     "and even make some edits on some files from your browser. " +
                                                     "Requires you to connect to your comma locally via its IP address."), param="EnableCopyparty")

    self.canlens_bridge_toggle = toggle_item_sp(tr("CANLens Bridge"),
                                                tr("Lets the CANLens app read this device over Wi-Fi. While this is on, anyone on the same network can read " +
                                                   "the car's data and this device's logs. Nothing can be sent to the car through it. With the car " +
                                                   "parked, all of its buses stay on while the app is connected."), param="CanLensBridge")

    self.github_uploads_toggle = toggle_item_sp(tr("GitHub Uploads"),
                                                tr("Uploads the logs of every drive, startup and crash logs, and the video picked below to GitHub. " +
                                                   "They show where you drive: nothing is sent unless the repository is private. " +
                                                   "An hour of driving is about 0.9 GB."), param="GithubUploads")
    self.github_account_btn = button_item_sp(tr("GitHub Account"), lambda: tr("SIGN OUT") if self._github_login.get("token") else tr("SIGN IN"),
                                             self._github_account_description, callback=self._on_github_account_clicked)
    self.github_account_btn.action_item.set_value(lambda: self._github_status)
    self.github_video_buttons = multiple_button_item_sp(tr("GitHub Video"),
                                                        tr("Small is low resolution, about 0.14 GB an hour. Road adds the road camera, about 4.5 GB an hour. " +
                                                           "All adds the wide camera, about as much again, and the driver camera if it is recorded."),
                                                        [tr("Off"), tr("Small"), tr("Road"), tr("All")], param="GithubUploadVideo")
    self.github_metered_toggle = toggle_item_sp(tr("GitHub Uploads Over Mobile Data"),
                                                tr("Also uploads over a phone's hotspot, this device's own SIM and other metered networks."),
                                                param="GithubUploadMetered")

    self.prebuilt_toggle = toggle_item_sp(tr("Quickboot Mode"), "", param="QuickBootToggle", callback=self._on_prebuilt_toggled)

    self.error_log_btn = button_item(tr("Error Log"), tr("VIEW"), tr("View the error log for sunnypilot crashes."), callback=self._on_error_log_clicked)

    self.items: list = [self.show_advanced_controls, self.enable_github_runner_toggle, self.enable_copyparty_toggle, self.canlens_bridge_toggle,
                        self.github_uploads_toggle, self.github_account_btn, self.github_video_buttons, self.github_metered_toggle,
                        self.prebuilt_toggle, self.error_log_btn,]

  def _github_account_description(self):
    if self._github_login.get("token"):
      return tr("Drives go to {}. The login is kept on this device, readable to anyone with SSH access.").format(self._github_login["repo"])
    return tr("Scan a QR code with your phone to sign in. A private repository for your drives is made for you.")

  @staticmethod
  def _on_github_account_clicked():
    def sign_out(result):
      if result == DialogResult.CONFIRM:
        github_login.sign_out()

    if github_login.load().get('token'):
      gui_app.push_widget(ConfirmDialog(tr("Sign out of GitHub? Uploads stop until you sign in again."), tr("Sign out"), callback=sign_out))
    else:
      gui_app.push_widget(GithubSignIn())

  @staticmethod
  def _on_prebuilt_toggled(state):
    if state:
      Path(PREBUILT_PATH).touch(exist_ok=True)
    else:
      os.remove(PREBUILT_PATH)
    ui_state.params.put_bool("QuickBootToggle", state)

  def _on_delete_confirm(self, result):
    if result == DialogResult.CONFIRM:
      if os.path.exists(self.error_log_path):
        os.remove(self.error_log_path)

  def _on_error_log_closed(self, result, log_exists):
    if result == DialogResult.CONFIRM and log_exists:
      dialog2 = ConfirmDialog(tr("Would you like to delete this log?"), tr("Yes"), tr("No"), rich=False, callback=self._on_delete_confirm)
      gui_app.push_widget(dialog2)

  def _on_error_log_clicked(self):
    text = ""
    if os.path.exists(self.error_log_path):
      text = f"<b>{datetime.datetime.fromtimestamp(os.path.getmtime(self.error_log_path)).strftime('%d-%b-%Y %H:%M:%S').upper()}</b><br><br>"
      try:
        with open(self.error_log_path) as file:
          text += file.read()
      except Exception:
        pass
    dialog = HtmlModalSP(text=text, callback=lambda result: self._on_error_log_closed(result, os.path.exists(self.error_log_path)))
    gui_app.push_widget(dialog)

  def _update_state(self):
    disable_updates = ui_state.params.get_bool("DisableUpdates")
    show_advanced = ui_state.params.get_bool("ShowAdvancedControls")

    if (prebuilt_file := os.path.exists(PREBUILT_PATH)) != ui_state.params.get_bool("QuickBootToggle"):
      ui_state.params.put_bool("QuickBootToggle", prebuilt_file)
      self.prebuilt_toggle.action_item.set_state(prebuilt_file)

    self.prebuilt_toggle.set_visible(show_advanced and not (self._is_release_branch or self._is_development_branch))
    self.prebuilt_toggle.action_item.set_enabled(disable_updates)

    if disable_updates:
      self.prebuilt_toggle.set_description(tr("When toggled on, this creates a prebuilt file to allow accelerated boot times. When toggled off, it " +
                                              "removes the prebuilt file so compilation of locally edited cpp files can be made."))
    else:
      self.prebuilt_toggle.set_description(tr("Quickboot mode requires updates to be disabled.<br>Enable 'Disable Updates' in the Software panel first."))

    github_uploads = ui_state.params.get_bool("GithubUploads")
    self._github_login = github_login.load()
    self._github_status = ui_state.params.get("GithubUploadStatus") or "" if github_uploads else ""
    self.github_account_btn.set_visible(github_uploads or bool(self._github_login))
    self.github_video_buttons.set_visible(github_uploads)
    self.github_metered_toggle.set_visible(github_uploads)

    self.enable_copyparty_toggle.set_visible(show_advanced)
    self.enable_github_runner_toggle.set_visible(show_advanced and not self._is_release_branch)
    self.error_log_btn.set_visible(not self._is_release_branch)
