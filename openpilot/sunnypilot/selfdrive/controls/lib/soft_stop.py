from opendbc.car import rate_limit
from opendbc.car.interfaces import ACCEL_MIN
from openpilot.common.realtime import DT_CTRL

MAX_SPEED = 3.0  # m/s, the final stop this takes over (3.5 once it has)
HOLD_SPEED = 0.05  # m/s, hand over to the stopping state below this
STANDSTILL_HOLD_SPEED = 0.15  # m/s, same once the car reports standstill
PLAN_STOP_SPEED = 0.3  # m/s, MPC speed 2.5 s ahead that counts as stopping (as drive_helpers.should_stop)
LEAD_BUFFER = 3.0  # m, stop this far behind where the lead would stop
LEAD_DECEL = 3.0  # m/s^2, assumed for a moving lead's own stop
CAP = 1.5  # m/s^2, a lead needing more than this to stop CAP_MARGIN short of it gets the fast jerk
CAP_MARGIN = 2.0  # m
JERK, JERK_FAST = 2.5, 10.0  # m/s^3
CREEP_DELAY, CREEP_RATE, CREEP_MAX = 0.3, 0.5, 1.0  # s, m/s^2 per s, m/s^2


class SoftStop:
  """Tesla final stop below MAX_SPEED: never brakes less than the plan. Concept from IQ.Pilot's smooth stops."""

  def __init__(self):
    self.reset()

  def reset(self):
    self.engaged = False
    self.v_low = float('inf')
    self.creep_t = 0.0

  def wants(self, should_stop, plan, lead, v_ego):
    # the MPC slowing to a stop behind a lead; not while it asks to move up
    plan_stops = plan.aTarget < 0.0 and len(plan.speeds) > 0 and plan.speeds[-1] < PLAN_STOP_SPEED
    v_max = MAX_SPEED + 0.5 if self.engaged else MAX_SPEED
    return v_ego <= v_max and (should_stop or (plan_stops and lead.present))

  @staticmethod
  def holding(v_ego, standstill):
    return v_ego <= HOLD_SPEED or (standstill and v_ego <= STANDSTILL_HOLD_SPEED)

  def update(self, a_target, v_ego, lead, should_stop, last_accel):
    self.engaged = True
    fast = False
    a = -(0.25 + 0.55 * min(max(v_ego, 0.0), 1.0))  # 0.25 m/s^2 at 0, 0.8 from 1 m/s
    if lead.present:
      # just enough to stop LEAD_BUFFER behind where the lead stops (and no less than the floor when stopping)
      room = lead.dRel + max(lead.vLead, 0.0) ** 2 / (2 * LEAD_DECEL) - LEAD_BUFFER
      a_lead = -v_ego ** 2 / (2.0 * max(room, 0.5))
      a = min(a, a_lead) if should_stop else a_lead
      fast = fast or v_ego ** 2 / (2.0 * max(room + LEAD_BUFFER - CAP_MARGIN, 0.1)) > CAP
    a = min(a, a_target)

    # speed not falling while stopping or stopped: add braking so the car can't creep
    if not (should_stop or v_ego <= HOLD_SPEED):
      self.v_low, self.creep_t = float('inf'), 0.0
    elif v_ego < self.v_low - 0.02:
      self.v_low, self.creep_t = v_ego, 0.0
    else:
      self.creep_t += DT_CTRL
      a -= min(CREEP_RATE * max(self.creep_t - CREEP_DELAY, 0.0), CREEP_MAX)

    # ease in the soft stop's own extra braking; the plan's ask always applies at once
    jerk = (JERK_FAST if fast else JERK) * DT_CTRL
    return min(rate_limit(max(a, ACCEL_MIN), last_accel, -jerk, jerk), a_target)
