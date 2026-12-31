from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui.sunnypilot.layouts.settings import developer
from openpilot.sunnypilot.system import github_uploader
from openpilot.system.ui.widgets import DialogResult


class TestGithubToken(OpenpilotTestCase):
  def test_add_and_remove(self, mocker):
    token, answer = [''], [DialogResult.CANCEL, '']
    mocker.patch.object(github_uploader, "read_token", side_effect=lambda: token[0])
    mocker.patch.object(github_uploader, "remove_token", side_effect=lambda: token.__setitem__(0, ''))
    save = mocker.patch.object(github_uploader, "save_token", side_effect=lambda text: token.__setitem__(0, text))
    mocker.patch.object(developer, "InputDialogSP", side_effect=lambda title, callback, min_text_size:
                        mocker.Mock(show=lambda: callback(*answer)))
    mocker.patch.object(developer, "ConfirmDialog", side_effect=lambda text, confirm_text, callback: lambda: callback(answer[0]))
    alert = mocker.patch.object(developer, "alert_dialog", side_effect=lambda text: lambda: None)
    mocker.patch.object(developer.gui_app, "push_widget", side_effect=lambda dialog: dialog())
    layout = developer.DeveloperLayoutSP.__new__(developer.DeveloperLayoutSP)

    layout._on_github_token_clicked()
    save.assert_not_called()
    answer[:] = DialogResult.CONFIRM, 'github_pat_x'
    layout._on_github_token_clicked()
    assert token == ['github_pat_x']

    answer[0] = DialogResult.CANCEL
    layout._on_github_token_clicked()
    assert token == ['github_pat_x']
    answer[0] = DialogResult.CONFIRM
    layout._on_github_token_clicked()
    assert token == ['']

    save.side_effect = PermissionError("no space")
    layout._on_github_token_clicked()
    alert.assert_called_once_with("no space")
