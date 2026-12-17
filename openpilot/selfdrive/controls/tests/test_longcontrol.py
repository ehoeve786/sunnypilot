from opendbc.car.structs import car
from openpilot.common.test import OpenpilotTestCase
from openpilot.cereal import custom
from openpilot.selfdrive.controls.lib.longcontrol import LongControl, LongCtrlState, long_control_state_trans
from openpilot.sunnypilot.selfdrive.controls.lib.tests.test_soft_stop import lead_and_plan


class TestLongControlStateTransition(OpenpilotTestCase):

  def test_stay_stopped(self):
    CP_SP = custom.CarParamsSP.new_message()
    active = True
    current_state = LongCtrlState.stopping
    next_state = long_control_state_trans(CP_SP, active, current_state,
                             should_stop=True, brake_pressed=False, cruise_standstill=False)
    assert next_state == LongCtrlState.stopping
    next_state = long_control_state_trans(CP_SP, active, current_state,
                             should_stop=False, brake_pressed=True, cruise_standstill=False)
    assert next_state == LongCtrlState.stopping
    next_state = long_control_state_trans(CP_SP, active, current_state,
                             should_stop=False, brake_pressed=False, cruise_standstill=True)
    assert next_state == LongCtrlState.stopping
    next_state = long_control_state_trans(CP_SP, active, current_state,
                             should_stop=False, brake_pressed=False, cruise_standstill=False)
    assert next_state == LongCtrlState.pid
    active = False
    next_state = long_control_state_trans(CP_SP, active, current_state,
                             should_stop=False, brake_pressed=False, cruise_standstill=False)
    assert next_state == LongCtrlState.off

  def test_engage(self):
    CP_SP = custom.CarParamsSP.new_message()
    active = True
    current_state = LongCtrlState.off
    next_state = long_control_state_trans(CP_SP, active, current_state,
                             should_stop=True, brake_pressed=False, cruise_standstill=False)
    assert next_state == LongCtrlState.stopping
    next_state = long_control_state_trans(CP_SP, active, current_state,
                             should_stop=False, brake_pressed=True, cruise_standstill=False)
    assert next_state == LongCtrlState.stopping
    next_state = long_control_state_trans(CP_SP, active, current_state,
                             should_stop=False, brake_pressed=False, cruise_standstill=True)
    assert next_state == LongCtrlState.stopping
    next_state = long_control_state_trans(CP_SP, active, current_state,
                             should_stop=False, brake_pressed=False, cruise_standstill=False)
    assert next_state == LongCtrlState.pid

  def test_starting(self):
    CP_SP = custom.CarParamsSP.new_message()
    for current_state in (LongCtrlState.off, LongCtrlState.stopping):
      next_state = long_control_state_trans(CP_SP, True, current_state, should_stop=False, brake_pressed=False,
                                            cruise_standstill=False, starting_state=True, started=False)
      assert next_state == LongCtrlState.starting
    for should_stop, started, expected in ((False, False, LongCtrlState.starting), (False, True, LongCtrlState.pid),
                                           (True, False, LongCtrlState.stopping)):
      next_state = long_control_state_trans(CP_SP, True, LongCtrlState.starting, should_stop=should_stop, brake_pressed=False,
                                            cruise_standstill=False, starting_state=True, started=started)
      assert next_state == expected


class TestLaunch:
  def test_start_accel_until_starting_speed(self):
    CP = car.CarParams.new_message(brand='tesla', startingState=True, startAccel=1.0, vEgoStarting=1.0)
    CP.longitudinalTuning.kiBP, CP.longitudinalTuning.kiV = [0.0], [0.0]
    LoC = LongControl(CP, custom.CarParamsSP.new_message())
    lead, plan = lead_and_plan(a_target=0.3, end_speed=3.0)
    CS = car.CarState.new_message(vEgo=0.0, standstill=True)
    assert LoC.update(True, CS, 0.3, False, (-3.5, 2.0), lead=lead, plan=plan) == 1.0
    assert LoC.long_control_state == LongCtrlState.starting
    assert LoC.update(True, CS, 0.0, False, (-3.5, 2.0), lead=lead, plan=plan) == 0.0  # plan holds: no push
    CS.vEgo, CS.standstill = 1.2, False
    assert LoC.update(True, CS, 0.3, False, (-3.5, 2.0), lead=lead, plan=plan) == 0.3
    assert LoC.long_control_state == LongCtrlState.pid
