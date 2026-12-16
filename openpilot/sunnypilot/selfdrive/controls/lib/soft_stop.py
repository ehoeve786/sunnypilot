from opendbc.car import rate_limit
from opendbc.car.interfaces import ACCEL_MIN
from openpilot.common.realtime import DT_CTRL

MAX_SPEED = 3.0  # m/s, the final stop this takes over
HOLD_SPEED = 0.05  # m/s, hand over to the stopping state below this
STANDSTILL_HOLD_SPEED = 0.15  # m/s, same once the car reports standstill
PLAN_STOP_SPEED = 0.3  # m/s, the plan ends in a stop (same as drive_helpers.should_stop)
LEAD_BUFFER = 3.0  # m, stop this far behind where the lead would stop
LEAD_DECEL = 3.0  # m/s^2, assumed for a moving lead's own stop
CAP = 1.5  # m/s^2: the Tesla overshoots near 0 as friction brakes take over from regen
CAP_MARGIN = 2.0  # m, the cap gives way if it wouldn't stop this far short of the lead
URGENT = 3.0  # m/s^2, a plan ask this hard always wins
JERK = 2.5  # m/s^3, 10 when urgent
CREEP_DELAY, CREEP_RATE, CREEP_MAX = 0.3, 0.5, 1.0  # s, m/s^2 per s, m/s^2


class SoftStop:
  """Tesla final stop below MAX_SPEED. Concept from IQ.Pilot's smooth stops."""

  def __init__(self):
    self.reset()

  def reset(self):
    self.v_low = float('inf')
    self.creep_t = 0.0

  @staticmethod
  def wants(should_stop, plan, lead, v_ego):
    plan_stops = len(plan.speeds) > 0 and plan.speeds[-1] < PLAN_STOP_SPEED
    return v_ego <= MAX_SPEED and (should_stop or (plan_stops and lead.status))

  @staticmethod
  def holding(v_ego, standstill):
    return v_ego <= HOLD_SPEED or (standstill and v_ego <= STANDSTILL_HOLD_SPEED)

  def update(self, a_target, v_ego, lead, should_stop, last_accel):
    urgent = a_target <= -URGENT
    if lead.status:
      # just enough to stop LEAD_BUFFER behind where the lead stops
      room = lead.dRel + max(lead.vLead, 0.0) ** 2 / (2 * LEAD_DECEL) - LEAD_BUFFER
      a = -v_ego ** 2 / (2.0 * max(room, 0.5))
      urgent = urgent or v_ego ** 2 / (2.0 * max(room + LEAD_BUFFER - CAP_MARGIN, 0.1)) > CAP
    else:
      a = -(0.25 + 0.55 * min(max(v_ego, 0.0), 1.0))  # 0.25 m/s^2 at 0, 0.8 from 1 m/s
    # the plan's own ask still counts (a stop line short of the lead)
    a = min(a, a_target)
    if not urgent:
      a = max(a, -CAP)

    # speed not falling while stopping: add braking so the car can't creep
    if v_ego < self.v_low - 0.02:
      self.v_low, self.creep_t = v_ego, 0.0
    else:
      self.creep_t += DT_CTRL
    if should_stop:
      a -= min(CREEP_RATE * max(self.creep_t - CREEP_DELAY, 0.0), CREEP_MAX)

    jerk = (10.0 if urgent else JERK) * DT_CTRL
    return rate_limit(max(a, ACCEL_MIN), last_accel, -jerk, jerk)
