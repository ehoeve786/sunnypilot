from opendbc.car.structs import car
import openpilot.cereal.messaging as messaging
from openpilot.cereal import custom
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.longcontrol import LongControl, LongCtrlState
from openpilot.sunnypilot.selfdrive.controls.lib.soft_stop import SoftStop, CAP


def lead_and_plan(lead_d=None, a_target=-0.5, end_speed=0.0):
  # real messages, so a wrong field name fails here and not in the car
  lead = messaging.new_message('radarState').radarState.leadOne
  if lead_d is not None:
    lead.present, lead.dRel = True, lead_d
  plan = messaging.new_message('longitudinalPlan').longitudinalPlan
  plan.aTarget, plan.speeds = a_target, [end_speed]
  return lead, plan


class TestSoftStop(OpenpilotTestCase):
  def test_wants(self):
    ss = SoftStop()
    lead, plan = lead_and_plan(lead_d=8.0)
    assert ss.wants(False, plan, lead, 2.0)
    assert not ss.wants(False, plan, lead, 4.0)
    assert not ss.wants(False, lead_and_plan(a_target=-0.5)[1], lead_and_plan()[0], 2.0)  # no lead
    assert not ss.wants(False, lead_and_plan(lead_d=8.0, a_target=0.3)[1], lead, 0.0)  # moving up

  def test_never_brakes_less_than_plan(self):
    lead, _ = lead_and_plan()
    ss, out = SoftStop(), -2.5
    for _ in range(50):
      out = ss.update(-2.5, 2.0, lead, True, out)
    assert out <= -2.5

  def test_stops_behind_lead(self):
    lead, _ = lead_and_plan(lead_d=8.0)
    ss, out = SoftStop(), 0.0
    for _ in range(200):
      out = ss.update(-0.2, 2.0, lead, False, out)
    assert -CAP <= out <= -0.2

  def test_creep(self):
    lead, _ = lead_and_plan()
    ss, out = SoftStop(), -0.25
    for _ in range(300):
      out = ss.update(0.0, 0.1, lead, True, out)
    assert out < -0.25 - 0.5


class TestLongControlSoftStop(OpenpilotTestCase):
  def test_soft_then_stopping_then_release(self):
    CP = car.CarParams.new_message(brand='tesla', stopAccel=-2.0)
    CP.longitudinalTuning.kiBP, CP.longitudinalTuning.kiV = [0.0], [0.0]
    LoC = LongControl(CP, custom.CarParamsSP.new_message())
    lead, plan = lead_and_plan()
    CS = car.CarState.new_message(vEgo=0.25)
    LoC.update(True, CS, -0.5, True, (-3.5, 2.0), lead=lead, plan=plan)
    assert LoC.long_control_state == LongCtrlState.pid  # soft stop, not the stopping state yet
    CS.vEgo, CS.standstill = 0.0, True
    LoC.update(True, CS, -0.5, True, (-3.5, 2.0), lead=lead, plan=plan)
    assert LoC.long_control_state == LongCtrlState.stopping
    plan.aTarget = 0.3
    LoC.update(True, CS, 0.3, False, (-3.5, 2.0), lead=lead, plan=plan)
    assert LoC.long_control_state == LongCtrlState.starting  # the pull-away push
