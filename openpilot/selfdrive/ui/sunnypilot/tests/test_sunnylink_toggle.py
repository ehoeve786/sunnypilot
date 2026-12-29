from types import SimpleNamespace
from unittest import mock

from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.common.version import sunnylink_consent_version
from openpilot.selfdrive.ui.sunnypilot.layouts.settings import sunnylink as big
from openpilot.selfdrive.ui.sunnypilot.mici.layouts import sunnylink as small


class TestSunnylinkToggle(OpenpilotTestCase):
  def setup_method(self):
    self.params = Params()
    self.params.put("CompletedSunnylinkConsentVersion", sunnylink_consent_version, block=True)
    self.params.put_bool("SunnylinkEnabled", False, block=True)

  def tap(self, layout, cls, dialogs):
    """Taps the toggle on, with stand-ins for the dialogs; returns what was put on the screen."""
    ui_state = SimpleNamespace(params=mock.MagicMock(wraps=self.params), update_params=lambda: None)
    ui_state.params.put_bool.side_effect = lambda key, value: self.params.put_bool(key, value, block=True)
    self.enterContext(mock.patch.object(layout, 'ui_state', ui_state))
    gui_app = self.enterContext(mock.patch.object(layout, 'gui_app'))
    for dialog in dialogs:
      self.enterContext(mock.patch.object(layout, dialog))
    cls._sunnylink_toggle_callback(mock.MagicMock(), True)
    return gui_app.push_widget

  def test_big_screen(self):
    push = self.tap(big, big.SunnylinkLayout, ['ConfirmDialog'])
    push.assert_called_once()
    answer = big.ConfirmDialog.call_args.kwargs['callback']  # ty: ignore[unresolved-attribute]
    answer(big.DialogResult.CANCEL)
    assert not self.params.get_bool("SunnylinkEnabled")
    answer(big.DialogResult.CONFIRM)
    assert self.params.get_bool("SunnylinkEnabled")

  def test_small_screen(self):
    self.tap(small, small.SunnylinkLayoutMici, ['BigDialog', 'BigConfirmationDialog'])
    # closing the warning only brings up the slider
    small.BigDialog.return_value.set_back_callback.call_args.args[0]()  # ty: ignore[unresolved-attribute]
    assert not self.params.get_bool("SunnylinkEnabled")
    small.BigConfirmationDialog.call_args.args[2]()  # ty: ignore[unresolved-attribute]
    assert self.params.get_bool("SunnylinkEnabled")
