from types import SimpleNamespace

import numpy as np

from openpilot.common.realtime import DT_MDL
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.controls.lib.lead_closing import CORRECTION_MAX, LeadClosing

V_EGO = 28.0


def step(lc, d, v_rel, d_std=None, a_lead=0.0, v_ego=V_EGO, **kwargs):
  """One frame: returns the corrected v_rel."""
  lead = SimpleNamespace(**{'present': True, 'radar': False, 'dRel': d, 'vRel': v_rel, 'vLead': v_ego + v_rel,
                            'vLeadK': v_ego + v_rel, 'aLeadK': a_lead} | kwargs)
  lc.correct(lead, 0.05 * d if d_std is None else d_std, v_ego)
  assert abs(lead.vLead - v_ego - lead.vRel) < 1e-6 and lead.vLeadK == lead.vLead
  return lead.vRel


def drive(rate, v_rel, d=100.0, t=4.0, noise=1.0, d_std=None, lc=None):
  """The distance changes at rate while the model reads v_rel."""
  lc, rng = lc or LeadClosing(), np.random.default_rng(0)
  return np.array([step(lc, d + rate * k * DT_MDL + noise * rng.normal() * 0.012 * d, v_rel, d_std) for k in range(round(t / DT_MDL))])


class TestLeadClosing(OpenpilotTestCase):
  def test_finds_the_true_closing_speed(self):
    v_rel = drive(rate=-7.0, v_rel=-1.0)
    assert v_rel[0] == -1.0
    assert abs(v_rel[-20:].mean() + 7.0) < 1.5

  def test_keeps_a_right_speed(self):
    for v in (-7.0, 0.0, 3.0):
      assert np.abs(drive(rate=v, v_rel=v) - v).max() < 1.0

  def test_never_makes_the_lead_faster(self):
    assert (drive(rate=5.0, v_rel=-2.0) <= -2.0).all()

  def test_follows_a_lead_that_speeds_up(self):
    lc, d, v = LeadClosing(), 50.0, 10.0
    for _ in range(160):
      v += 2.0 * DT_MDL
      d += (v - 10.0) * DT_MDL
      assert step(lc, d, v - 10.0, a_lead=2.0, v_ego=10.0) > v - 10.5

  def test_leaves_near_leads_alone(self):
    assert (drive(rate=-3.0, v_rel=-1.0, d=19.0, noise=0.0) == -1.0).all()

  def test_ignores_a_slide_between_two_cars(self):
    assert (drive(rate=-20.0, v_rel=1.0, t=2.0, d_std=15.0) == 1.0).all()

  def test_cut_in_gets_nothing_from_the_car_before(self):
    for d in (12.0, 45.0):
      lc = LeadClosing()
      assert drive(rate=-7.0, v_rel=-1.0, lc=lc)[-1] < -4.0
      assert min(step(lc, d, 0.0) for _ in range(40)) > -0.5

  def test_rides_out_a_short_doubt(self):
    lc = LeadClosing()
    drive(rate=-7.0, v_rel=-1.0, noise=0.0, lc=lc)
    for k in range(5):
      assert step(lc, 72.0 - 7.0 * k * DT_MDL, -1.0, d_std=15.0) < -4.0
    step(lc, 0.0, 0.0, present=False)
    assert step(lc, 70.0, -1.0) < -4.0
    for _ in range(10):
      step(lc, 0.0, 0.0, present=False)
    assert step(lc, 67.0, -1.0) == -1.0

  def test_correction_is_limited(self):
    assert drive(rate=-25.0, v_rel=0.0, d=150.0, noise=0.0).min() >= -CORRECTION_MAX

  def test_leaves_radar_leads_alone(self):
    lc = LeadClosing()
    assert all(step(lc, 100.0 - 7.0 * k * DT_MDL, -1.0, radar=True) == -1.0 for k in range(60))
