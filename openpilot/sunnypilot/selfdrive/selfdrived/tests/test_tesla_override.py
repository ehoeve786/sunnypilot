from types import SimpleNamespace
from typing import Any

from opendbc.car.interfaces import ACCEL_MAX
from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.selfdrived.events import ET, EVENTS
from openpilot.selfdrive.selfdrived.helpers import ExcessiveActuationCheck, ExcessiveActuationType, MIN_ENGAGE_BUFFER, MIN_EXCESSIVE_ACTUATION_COUNT


class TestTeslaOverride(OpenpilotTestCase):
  def test_actuation_check_waits_after_gas(self):
    # openpilot stays longActive on gas, so the driver's own acceleration must not count as openpilot's
    check: Any = ExcessiveActuationCheck()  # takes the stand-ins below
    accel = ACCEL_MAX * 2 + 0.5
    pose = SimpleNamespace(acceleration=SimpleNamespace(x=accel), angular_velocity=SimpleNamespace(yaw=0.0))
    CS = car.CarState(aEgo=accel)
    CC = car.CarControl(longActive=True)
    sm = {'carControl': CC, 'vehicleParameters': log.VehicleParameters(), 'controlsState': log.ControlsState()}

    CC.cruiseControl.override = True
    assert not any(check.update(sm, CS, pose) for _ in range(3 * MIN_ENGAGE_BUFFER))
    CC.cruiseControl.override = False
    assert not any(check.update(sm, CS, pose) for _ in range(MIN_ENGAGE_BUFFER))
    assert [check.update(sm, CS, pose) for _ in range(MIN_EXCESSIVE_ACTUATION_COUNT + 1)][-1] == ExcessiveActuationType.LONGITUDINAL

  def test_soft_disable_always_sounds(self):
    # control is about to be dropped, also when it is the car's own Autopilot that took over
    CP, CS = car.CarParams(brand="tesla"), car.CarState()
    for name, event in EVENTS.items():
      if ET.SOFT_DISABLE in event:
        alert: Any = event[ET.SOFT_DISABLE]
        for time_left in (300, 10):
          a = alert(CP, CS, None, True, time_left, None) if callable(alert) else alert
          assert a.audible_alert != car.CarControl.HUDControl.AudibleAlert.none, (name, time_left)
