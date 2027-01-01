import openpilot.cereal.messaging as messaging
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.sunnypilot.selfdrive.controls.lib.e2e_tuning import E2ETuning, CRUISE_ACCEL_MAX


def make_sm(v_model, lead_d=None, lead_v=0.0):
  # real messages, so a wrong field name fails here and not in the car
  sm = {s: getattr(messaging.new_message(s), s) for s in ('modelV2', 'radarState', 'selfdriveState')}
  sm['modelV2'].velocity.x = [v_model] * len(ModelConstants.T_IDXS)
  sm['selfdriveState'].personality = 'standard'
  if lead_d is not None:
    lead = sm['radarState'].leadOne
    lead.present, lead.modelProb, lead.dRel, lead.vLead = True, 0.9, lead_d, lead_v
  return sm


def run(sm, v_ego, a_model, a_mpc, a_cruise, v_cruise, distance_control=True, frames=40):
  # long enough for the boost to finish rising
  t, a = E2ETuning(distance_control=distance_control), a_model
  for _ in range(frames):
    a = t.update(sm, v_ego, a_model, a_mpc, a_cruise, v_cruise)
  return a


class TestE2ETuning(OpenpilotTestCase):
  def test_converges_to_set_speed(self):
    assert abs(run(make_sm(20.0), 20.0, 0.0, 2.0, 2.0, 30.0, distance_control=False) - CRUISE_ACCEL_MAX) < 1e-9

  def test_boost_rises_gradually(self):
    assert run(make_sm(20.0), 20.0, 0.0, 2.0, 2.0, 30.0, frames=1) < 0.1

  def test_no_convergence_when_model_slows_or_stops(self):
    assert run(make_sm(16.0), 20.0, 0.0, 2.0, 2.0, 30.0) == 0.0
    assert run(make_sm(20.0), 20.0, -0.4, 2.0, 2.0, 30.0) == -0.4
    assert run(make_sm(0.0), 1.2, 0.0, 2.0, 2.0, 30.0) == 0.0

  def test_no_boost_in_lane_change(self):
    sm = make_sm(20.0)
    sm['modelV2'].meta.laneChangeState = 'laneChangeStarting'
    assert run(sm, 20.0, 0.0, 2.0, 2.0, 30.0) == 0.0

  def test_never_lowers_the_model_ask(self):
    assert run(make_sm(20.0), 20.0, 1.5, 2.0, 2.0, 20.0) == 1.5

  def test_closes_large_gap_to_lead(self):
    # at the set speed, so only the distance follow can raise the ask
    assert run(make_sm(10.0), 10.0, 0.0, 1.0, 1.0, 10.0) == 0.0
    assert abs(run(make_sm(10.0, lead_d=80.0, lead_v=10.0), 10.0, 0.0, 1.0, 1.0, 10.0) - 0.4) < 1e-9  # standard personality
    assert run(make_sm(10.0, lead_d=80.0, lead_v=10.0), 10.0, 0.0, 1.0, 1.0, 10.0, distance_control=False) == 0.0

  def test_no_gap_closing_near_lead_or_braking_lead(self):
    assert run(make_sm(10.0, lead_d=20.0, lead_v=10.0), 10.0, 0.0, 1.0, 1.0, 10.0) == 0.0
    sm = make_sm(10.0, lead_d=80.0, lead_v=10.0)
    sm['radarState'].leadOne.aLeadK = -1.0
    assert run(sm, 10.0, 0.0, 1.0, 1.0, 10.0) == 0.0

  def test_capped_by_lead_plan(self):
    assert abs(run(make_sm(10.0, lead_d=80.0, lead_v=10.0), 10.0, 0.0, 0.1, 1.0, 10.0) - 0.1) < 1e-9

  def test_reset(self):
    t = E2ETuning(distance_control=False)
    for _ in range(40):
      t.update(make_sm(20.0), 20.0, 0.0, 2.0, 2.0, 30.0)
    t.reset()
    assert t.update(make_sm(20.0), 20.0, 0.0, 2.0, 2.0, 30.0) < 0.1

  def test_boost_drops_when_model_brakes(self):
    for a_model in (-0.4, -1.0):
      t = E2ETuning(distance_control=False)
      for _ in range(40):
        t.update(make_sm(20.0), 20.0, 0.0, 2.0, 2.0, 30.0)
      assert t.boost > 0.5
      assert t.update(make_sm(20.0), 20.0, a_model, 2.0, 2.0, 30.0) == a_model  # at once

  def test_no_boost_while_closing_on_a_slower_lead(self):
    def held(v_rel, a_model, a_boosted, present=True, lane_change='off'):
      sm = make_sm(28.0, lead_d=110.0, lead_v=28.0 + v_rel)
      sm['radarState'].leadOne.vRel, sm['radarState'].leadOne.present = v_rel, present
      sm['modelV2'].meta.laneChangeState = lane_change
      t = E2ETuning(distance_control=False)
      for _ in range(40):
        a = t.hold_back(sm, a_model, a_boosted)
      return a

    assert abs(held(-4.0, -0.1, 0.6) + 0.1) < 1e-6
    assert held(-0.5, -0.1, 0.6) == 0.6  # following at its speed
    assert held(-4.0, -0.1, 0.6, present=False) == 0.6
    assert held(-4.0, -0.1, 0.6, lane_change='laneChangeStarting') == 0.6  # passing it
    assert held(-4.0, -0.1, -0.5) == -0.5  # never less braking
