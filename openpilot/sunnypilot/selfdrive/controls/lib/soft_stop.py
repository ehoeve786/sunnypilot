import numpy as np
from opendbc.car.interfaces import ACCEL_MIN
from openpilot.common.realtime import DT_CTRL

MAX_SPEED = 3.0  # m/s, the final stop this takes over
HOLD_SPEED = 0.05  # m/s, hand over to the stopping state below this (0.15 once the car reports standstill)
LEAD_BUFFER = 3.0  # m, stop this far behind the lead
CAP = 1.5  # m/s^2 braking cap in the final stop: the Tesla overshoots near 0 as friction brakes take over from regen
CAP_MARGIN = 2.0  # m, the cap gives way if it wouldn't stop this far short of the lead
URGENT = 3.0  # m/s^2, past this a harder plan ask wins and isn't jerk limited
JERK = 2.5  # m/s^3
CREEP_RATE = 0.5  # m/s^2 per second of extra braking while speed stops falling


class SoftStop:
  """Tesla final stop: lands at a gentle decel, stops within the gap to the lead and keeps braking under CAP
  unless the lead is too close for that. Concept from IQ.Pilot's smooth stops."""

  def __init__(self):
    self.reset()

  def reset(self):
    self.v_low = float('inf')
    self.creep_t = 0.0

  @staticmethod
  def wants(should_stop, plan_stops, has_lead, v_ego):
    return v_ego <= MAX_SPEED and (should_stop or (plan_stops and has_lead))

  @staticmethod
  def holding(should_stop, v_ego, standstill):
    return should_stop and (v_ego <= HOLD_SPEED or (standstill and v_ego <= 0.15))

  def update(self, a_target, v_ego, lead_dist, has_lead, last_accel):
    has_gap = has_lead and lead_dist > 0.0
    # 0.25 m/s^2 at the very end, 0.8 from 1 m/s up; more if the gap needs it
    a = -float(np.interp(v_ego, [0.0, 1.0], [0.25, 0.8]))
    if has_gap:
      a = min(a, -v_ego ** 2 / (2.0 * max(lead_dist - LEAD_BUFFER, 0.5)))

    # speed not falling: brake a bit more each second so the car can't creep
    if v_ego < self.v_low - 0.02:
      self.v_low, self.creep_t = v_ego, 0.0
    else:
      self.creep_t += DT_CTRL
    a = max(a - CREEP_RATE * self.creep_t, ACCEL_MIN)

    # with a gap, a stops within it already: a later, harsher plan ask only wins past URGENT
    if not has_gap or a_target <= -URGENT:
      a = min(a, a_target)

    urgent = has_gap and v_ego ** 2 / (2.0 * max(lead_dist - CAP_MARGIN, 0.1)) > CAP
    if not urgent:
      a = max(a, -CAP)
    elif a <= -URGENT:
      return a
    return float(np.clip(a, last_accel - JERK * DT_CTRL, last_accel + JERK * DT_CTRL))
