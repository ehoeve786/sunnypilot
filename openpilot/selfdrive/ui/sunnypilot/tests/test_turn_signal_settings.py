from types import SimpleNamespace

from opendbc.sunnypilot.car.tesla.turn_signal import Request, Status
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui.sunnypilot.layouts.settings.vehicle.brands import tesla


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
