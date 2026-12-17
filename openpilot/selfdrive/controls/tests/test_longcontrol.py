from opendbc.car.structs import car
from openpilot.common.test import OpenpilotTestCase
from openpilot.cereal import custom, log
from openpilot.selfdrive.controls.lib.longcontrol import LongControl, LongCtrlState, long_control_state_trans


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


class TestLaunch:
  def setup_method(self):
    self.LoC = LongControl(self.car_params(brand="tesla", startAccel=1.0, vEgoStarting=1.0), custom.CarParamsSP.new_message())

  @staticmethod
  def car_params(**kwargs):
    CP = car.CarParams.new_message(**kwargs)
    CP.longitudinalTuning.kiBP, CP.longitudinalTuning.kiV = [0.0], [0.0]
    return CP

  def step(self, v, a_target, lead=None):
    CS = car.CarState.new_message(vEgo=v, aEgo=0.0, standstill=v < 0.01)
    return self.LoC.update(True, CS, a_target, False, (-3.5, 2.0), lead=lead or log.RadarState.LeadData.new_message(),
                           plan=log.LongitudinalPlan.new_message())

  def test_push_from_standstill_until_starting_speed(self):
    assert self.step(0.0, 0.3) == 1.0
    assert self.step(0.6, 0.3) == 1.0
    assert self.step(1.2, 0.3) == 0.3
    # no push again until the car stops
    assert self.step(0.6, 0.3) == 0.3

  def test_no_push_when_plan_holds_or_lead_stopped_close(self):
    assert self.step(0.0, 0.0) <= 0.0
    lead = log.RadarState.LeadData.new_message(present=True, dRel=5.0, vLead=0.2)
    assert self.step(0.0, 0.3, lead) == 0.3
    lead.vLead = 1.5
    assert self.step(0.0, 0.3, lead) == 1.0

  def test_no_push_without_start_accel(self):
    self.LoC = LongControl(self.car_params(brand="toyota"), custom.CarParamsSP.new_message())
    assert self.step(0.0, 0.3) == 0.3
