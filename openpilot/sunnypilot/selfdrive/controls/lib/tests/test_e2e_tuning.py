import openpilot.cereal.messaging as messaging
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


def tuning(distance_control=True):
  t = E2ETuning()
  t.distance_control = distance_control
  return t


class TestE2ETuning:
  def test_converges_to_set_speed(self):
    a = tuning(False).update(make_sm(20.0), 20.0, 0.0, 2.0, 2.0, 30.0)
    assert a == CRUISE_ACCEL_MAX

  def test_no_convergence_when_model_slows(self):
    assert tuning(False).update(make_sm(16.0), 20.0, 0.0, 2.0, 2.0, 30.0) == 0.0
    assert tuning(False).update(make_sm(20.0), 20.0, -0.4, 2.0, 2.0, 30.0) == -0.4

  def test_never_lowers_the_model_ask(self):
    assert tuning().update(make_sm(20.0), 20.0, 1.5, 2.0, 2.0, 20.0) == 1.5

  def test_closes_large_gap_to_lead(self):
    # at the set speed, so only the distance follow can raise the ask
    a = tuning().update(make_sm(10.0), 10.0, 0.0, 1.0, 1.0, 10.0)
    assert a == 0.0
    a = tuning().update(make_sm(10.0, lead_d=80.0, lead_v=10.0), 10.0, 0.0, 1.0, 1.0, 10.0)
    assert a == 0.4  # standard personality
    a = tuning(False).update(make_sm(10.0, lead_d=80.0, lead_v=10.0), 10.0, 0.0, 1.0, 1.0, 10.0)
    assert a == 0.0

  def test_no_gap_closing_near_lead_or_braking_lead(self):
    assert tuning().update(make_sm(10.0, lead_d=20.0, lead_v=10.0), 10.0, 0.0, 1.0, 1.0, 10.0) == 0.0
    sm = make_sm(10.0, lead_d=80.0, lead_v=10.0)
    sm['radarState'].leadOne.aLeadK = -1.0
    assert tuning().update(sm, 10.0, 0.0, 1.0, 1.0, 10.0) == 0.0

  def test_capped_by_lead_plan(self):
    a = tuning().update(make_sm(10.0, lead_d=80.0, lead_v=10.0), 10.0, 0.0, 0.1, 1.0, 10.0)
    assert abs(a - 0.1) < 1e-9
