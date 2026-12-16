import numpy as np
from opendbc.car.interfaces import ACCEL_MIN
from openpilot.common.realtime import DT_CTRL

MAX_SPEED = 3.0  # m/s, the final stop this takes over
HOLD_SPEED = 0.05  # m/s, hand over to the stopping state below this (0.15 once the car reports standstill)
LEAD_BUFFER = 3.0  # m, stop this far behind where the lead would stop
LEAD_DECEL = 3.0  # m/s^2, assumed for a moving lead's own stop
CAP = 1.5  # m/s^2 braking cap in the final stop: the Tesla overshoots near 0 as friction brakes take over from regen
CAP_MARGIN = 2.0  # m, the cap gives way if it wouldn't stop this far short of the lead
URGENT = 3.0  # m/s^2, a plan ask this hard always wins
JERK = 2.5  # m/s^3, 10 when the cap gives way
CREEP_DELAY, CREEP_RATE, CREEP_MAX = 0.3, 0.5, 1.0  # s, m/s^2 per s, m/s^2: more braking while speed isn't falling


class SoftStop:
  """Tesla final stop: lands at a gentle decel, or at least what stops just behind the lead, keeping braking
  under CAP unless the lead is too close for that or the plan asks for URGENT. Concept from IQ.Pilot's smooth stops."""

  def __init__(self):
    self.reset()

  def reset(self):
    self.v_low = float('inf')
    self.creep_t = 0.0

  @staticmethod
  def wants(should_stop, plan_stops, has_lead, v_ego):
    return v_ego <= MAX_SPEED and (should_stop or (plan_stops and has_lead))

  @staticmethod
  def holding(v_ego, standstill):
    return v_ego <= HOLD_SPEED or (standstill and v_ego <= 0.15)

  @staticmethod
  def room(lead):
    # where the lead stops, less the buffer
    return lead.dRel + max(lead.vLead, 0.0) ** 2 / (2 * LEAD_DECEL) - LEAD_BUFFER

  def update(self, a_target, v_ego, lead, should_stop, last_accel):
    if lead.status:
      # just enough to stop behind the lead
      room = self.room(lead)
      a = -v_ego ** 2 / (2.0 * max(room, 0.5))
      urgent = v_ego ** 2 / (2.0 * max(room + LEAD_BUFFER - CAP_MARGIN, 0.1)) > CAP
    else:
      # 0.25 m/s^2 at the very end, 0.8 from 1 m/s up
      a = -float(np.interp(v_ego, [0.0, 1.0], [0.25, 0.8]))
      urgent = False
    # the plan's own ask still counts (a stop line short of the lead), under the cap unless urgent
    a = min(a, a_target)
    if not urgent and a_target > -URGENT:
      a = max(a, -CAP)

    # stopping but speed not falling: brake a bit more each second so the car can't creep
    if v_ego < self.v_low - 0.02:
      self.v_low, self.creep_t = v_ego, 0.0
    else:
      self.creep_t += DT_CTRL
    if should_stop:
      a -= min(CREEP_RATE * max(self.creep_t - CREEP_DELAY, 0.0), CREEP_MAX)

    jerk = (10.0 if urgent or a_target <= -URGENT else JERK) * DT_CTRL
    return float(np.clip(max(a, ACCEL_MIN), last_accel - jerk, last_accel + jerk))
