from types import SimpleNamespace

from opendbc.sunnypilot.car.tesla.turn_signal import Request, Status
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui.sunnypilot.layouts.settings.vehicle.brands import tesla
from openpilot.system.ui.lib.application import gui_app


class TestTurnSignalSettings(OpenpilotTestCase):
  def text(self, mocker, started=True, received=True, flags=TeslaFlagsSP.TURN_SIGNAL_TEST, side=Request.NONE, status=Status.OFF):
    mocker.patch.object(tesla, "ui_state", SimpleNamespace(
      started=started, received_since_started=lambda service: received, CP_SP=SimpleNamespace(flags=int(flags)),
      sm={"carStateSP": SimpleNamespace(turnSignalSide=int(side), turnSignalStatus=int(status))}))
    settings = tesla.TeslaSettings.__new__(tesla.TeslaSettings)
    return settings._turn_signal_status()

  def test_every_status_has_its_own_text(self, mocker):
    texts = [self.text(mocker, side=Request.LEFT, status=status) for status in Status]
    assert all(texts) and len(set(texts)) == len(Status)
    assert self.text(mocker, side=Request.RIGHT, status=Status.ON) not in texts

  def test_needs_the_car_on(self, mocker):
    for state in ({"started": False}, {"received": False}, {"flags": 0}):
      assert self.text(mocker, status=Status.ON, **state) == "Only with the car on"

  def test_buttons(self, mocker):
    params = mocker.MagicMock()
    params.get_bool.return_value = True
    car_state = SimpleNamespace(turnSignalSide=int(Request.NONE), turnSignalStatus=int(Status.OFF))
    flags = int(TeslaFlagsSP.HAS_VEHICLE_BUS | TeslaFlagsSP.TURN_SIGNAL_TEST)
    mocker.patch.object(tesla, "ui_state", SimpleNamespace(
      started=True, is_offroad=lambda: False, received_since_started=lambda service: True, CP_SP=SimpleNamespace(flags=flags),
      params=params, sm={"carStateSP": car_state}, tesla_route_status="", home_route_status=""))
    mocker.patch.object(gui_app, "font", return_value=SimpleNamespace(texture=SimpleNamespace(id=1)))
    settings = tesla.TeslaSettings()
    settings.update_settings()
    buttons, cancel = settings.turn_signal_buttons.action_item, settings.turn_signal_cancel.action_item
    left, right = buttons.left_button, buttons.right_button

    assert settings.turn_signal_buttons.is_visible and settings.turn_signal_cancel.is_visible
    assert left.enabled and right.enabled and not cancel.enabled
    left._click_callback()
    right._click_callback()
    assert [call.args for call in params.put.call_args_list] == [("TeslaTurnSignalRequest", int(side)) for side in (Request.LEFT, Request.RIGHT)]

    car_state.turnSignalSide = int(Request.LEFT)
    assert not left.enabled and not right.enabled and cancel.enabled

    assert settings.highway_lane_change_toggle.is_visible

    params.get_bool.return_value = False
    settings.update_settings()
    assert not settings.turn_signal_buttons.is_visible and not settings.turn_signal_cancel.is_visible

    tesla.ui_state.CP_SP.flags = 0
    settings.update_settings()
    assert not settings.highway_lane_change_toggle.is_visible
