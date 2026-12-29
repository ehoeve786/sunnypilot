import numpy as np
from opendbc.car import rate_limit
from opendbc.car.interfaces import ACCEL_MAX
from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.longcontrol import START_ACCEL_MIN, V_EGO_STARTING

REGEN_DECEL = 1.8  # m/s^2, the most regen gives
REGEN_DECEL_MIN = 1.0  # m/s^2, regen weaker than this is not worth waiting for
REGEN_SOFTEN = 0.2  # m/s^2
SLIP_MAX_ACCEL = 0.5  # m/s^2
SLIP_START_ACCEL = START_ACCEL_MIN - 0.05  # m/s^2, too little for the pull-away push
LAUNCH_MAX_ACCEL = 1.8  # m/s^2, a green release from a light stop
STOP_LOOKAHEAD = 150.0  # m, DAS_road controls nearer than this are acted on
RED, GREEN, YELLOW = 1, 2, 3  # DAS_trafficLightColor
CT_LIGHT = 3  # DAS_trafficControlType
CT_YIELD = (4, 20, 22)  # yield, T-junctions
TURN_SPEED_LEFT, TURN_SPEED_RIGHT = 5.56, 4.17  # m/s at the line (20, 15 km/h)
TURN_LOOKAHEAD = 120.0  # m
LANE_CHANGING = (log.LaneChangeState.laneChangeStarting, log.LaneChangeState.laneChangeFinishing)
STOP_DECEL, STOP_DECEL_LATE = 3.0, 3.4  # m/s^2, the most a light or sign stop may need when it is taken on
EASE_JERK = 2.5  # m/s^3, how fast light braking builds once it is behind
ASK_DELAY = 0.4  # s, from the ask to the car braking
STOP_SHORT = 4.0  # m, a light or sign stop ends this far before the line
GO_DIST = 10.0  # m, the accelerator this close to a stop sign's line is the driver going
AT_LINE_DIST = 6.0  # m, a car stopped nearer than this is at the line
MOVE_UP_DECEL = 0.5  # m/s^2
PASS_SPEED = 5.0  # m/s, over the line faster than this the stop is given up
NEW_LINE_JUMP = 10.0  # m
# kg, curb mass plus 136 kg cargo; opendbc dropped CarParams.mass (opendbc #3858)
TESLA_MASS = {"TESLA_MODEL_3": 2035.0, "TESLA_MODEL_Y": 2208.0, "TESLA_MODEL_X": 2631.0}


def decel(v_from, v_to, d):
  # constant accel from v_from to v_to over d m
  return (v_to ** 2 - v_from ** 2) / (2 * d)


def eased_stop_dist(v, a, a_stop, jerk=EASE_JERK):
  """Distance to stop from v when braking builds from accel a to a_stop (< 0) at jerk, then holds."""
  v = max(v, 0.0)  # vEgo dips below 0 as the car comes to rest
  t = min(max(a - a_stop, 0.0), a + (a * a + 2 * jerk * v) ** 0.5) / jerk  # the ease ends at a_stop or at standstill
  v_t = v + a * t - jerk * t ** 2 / 2
  return v * t + a * t ** 2 / 2 - jerk * t ** 3 / 6 + v_t ** 2 / (2 * -a_stop)


class TeslaRoad:
  """Planner use of Tesla's DAS_road, regen, wet-road and wheelspin signals (carStateSP)."""

  def __init__(self, CP):
    self.mass = TESLA_MASS.get(CP.carFingerprint, TESLA_MASS["TESLA_MODEL_Y"])
    self.light_stop = self.light_brake = self.sign_coast = self.sign_done = False
    self.light_ignore = self.light_had_yellow = self.lead_short = self.slow_ok = self.wet = False
    self.light_passed = self.move_up = False
    self.dist_last = 0.0
    self.light_green = self.light_yellow = self.light_seen = self.green_launch = self.slip_t = self.light_a = 0.0
    self.since_green = self.since_red = 9.0

  def update_e2e(self, sm, v_ego, a_e2e, stop_e2e, a_prev):
    """Adjust the model's accel ask: regen, lights, stop and yield signs. Returns (accel, should_stop)."""
    cs, sp, lead = sm['carState'], sm['carStateSP'], sm['radarState'].leadOne
    self.wet = sp.wetRoad or 0 < sp.wiperSpeed < 15

    # leave model braking just past what regen gives (BMS max regen / (m*v)) to regen: the full ask from 2 * REGEN_SOFTEN past
    a_regen = min(sp.regenPowerKw * 1e3 / (self.mass * max(v_ego, 1.0)), REGEN_DECEL)
    excess = -a_e2e - a_regen
    if a_regen > REGEN_DECEL_MIN and excess > 0:
      a_e2e += min(excess, max(2 * REGEN_SOFTEN - excess, 0.0))

    # traffic lights and stop signs: stop at the line on red/yellow, at a stop sign, or before an intersection blocked by a stopped lead
    dist = sp.stopLineDist
    s_line = dist - STOP_SHORT  # reaching 5 km/h 1.6 m before the stop
    if v_ego > 1.5 and s_line > 2.6:
      a_light = decel(v_ego, 1.5, s_line - 1.6)
    else:
      a_light = decel(v_ego, 0.0, max(s_line, 0.2))
    a_light = max(a_light, -STOP_DECEL_LATE)
    red_or_yellow = sp.trafficLight in (RED, YELLOW)
    a_firm = -1.0 if self.wet else -1.3

    # a flashing green left arrow reads as red/green alternating: with the left signal on it's the model's call
    self.since_green = 0.0 if sp.trafficLight == GREEN else self.since_green + DT_MDL
    # red/yellow blips under 0.3 s don't restart the green count
    if sp.trafficLight == GREEN:
      self.light_green += DT_MDL
    elif self.since_green >= 0.3:
      self.light_green = 0.0
    arrow_go = cs.leftBlinker and self.since_green < 1.0
    # sign_done, light_ignore and light_passed belong to one stop line: a line that jumps farther away is the next one
    new_line = dist > self.dist_last + NEW_LINE_JUMP
    self.dist_last = dist
    self.sign_done = sp.stopSign and dist < STOP_LOOKAHEAD and not new_line and (self.sign_done or (cs.gasPressed and dist < GO_DIST))

    # under 0.3 s of anything else doesn't restart what is known about a red or yellow
    self.since_red = 0.0 if red_or_yellow else self.since_red + DT_MDL
    if red_or_yellow:
      self.light_seen += DT_MDL
    elif self.since_red >= 0.3:
      self.light_seen = 0.0
    self.light_had_yellow = self.since_red < 0.3 and (self.light_had_yellow or sp.trafficLight == YELLOW)
    fresh_red = sp.trafficLight == RED and not self.light_had_yellow
    # a red that a moving lead crosses within 2 s, having been short of the line on red, belongs to another lane:
    # ignore it until the light changes
    self.lead_short = sp.trafficLight == RED and dist > 0.0 and lead.present and (self.lead_short or lead.dRel < dist)
    lead_through = self.light_seen < 2.0 and self.lead_short and lead.vLead > 3.0 and lead.dRel > dist + 2.0
    self.light_ignore = sp.trafficLight == RED and not new_line and (self.light_ignore or lead_through)
    # over the line on the accelerator, or too fast to stop near it: that light is done until it changes
    drove_on = self.light_stop and dist <= 0.0 and (cs.gasPressed or v_ego > PASS_SPEED)
    self.light_passed = self.since_red < 0.3 and not new_line and (self.light_passed or drove_on)
    blocked = sp.controlType == CT_LIGHT and lead.present and lead.vLead < 1.0 and 2.0 < lead.dRel - dist < 25.0
    held = self.light_stop and v_ego < 0.3

    # yellows here last ~3 s: if we'd reach the line after red, allow up to 3.4 m/s^2
    self.light_yellow = self.light_yellow + DT_MDL if sp.trafficLight == YELLOW else 0.0
    late = sp.trafficLight == RED or (sp.trafficLight == YELLOW and dist > v_ego * (3.0 - self.light_yellow))
    green_wait = self.light_stop and sp.trafficLight == GREEN and self.light_green < (0.5 if v_ego < 0.5 else 1.0) and not arrow_go
    light = red_or_yellow and not arrow_go and not self.light_ignore and not self.light_passed
    target = dist < STOP_LOOKAHEAD and (light or (sp.stopSign and not self.sign_done) or blocked or green_wait)
    # taken on only if full braking, once the car reacts, still stops by the line
    in_reach = v_ego * ASK_DELAY + v_ego ** 2 / (2 * (STOP_DECEL_LATE if late else STOP_DECEL)) < dist
    self.light_stop = target and (self.light_stop or ((v_ego < 0.5 or (dist > 5.0 and in_reach)) and
                                                      (self.light_seen >= 0.2 or not red_or_yellow)))
    # stopped in a queue well short of the line: let the car move up, at speeds that leave an easy stop
    queued = v_ego < 0.3 and dist > AT_LINE_DIST and lead.present and lead.dRel < dist
    self.move_up = self.light_stop and (self.move_up or queued)
    self.light_brake = self.light_stop and not self.move_up and (self.light_brake or a_light < a_firm)
    if self.move_up:
      a_e2e = min(a_e2e, (2 * MOVE_UP_DECEL * max(s_line, 0.0)) ** 0.5 - v_ego)
    # stop signs: coast lightly while < 0.6 m/s^2 would do, then brake firm again
    self.sign_coast = self.light_brake and sp.stopSign and not red_or_yellow and v_ego > 2.0 and \
                      (a_light > -0.6 or (self.sign_coast and a_light > a_firm))
    # eased in at 1.2 m/s^3 (2.5 once 0.4 behind) and out at 1.0; straight through past 2.2 m/s^2 on a settled light,
    # and whenever easing in would no longer stop by the line
    j = 1.2 if self.light_a - a_light < 0.4 else EASE_JERK
    if not self.light_brake:
      self.light_a = a_prev
    elif a_light < -2.2 and self.light_seen > 1.0 and not fresh_red:
      self.light_a = a_light
    elif v_ego * ASK_DELAY + eased_stop_dist(v_ego, self.light_a, -STOP_DECEL_LATE) > dist - STOP_SHORT / 2:
      self.light_a = min(a_light, self.light_a)
    else:
      self.light_a = rate_limit(-0.15 if self.sign_coast else a_light, self.light_a, -j * DT_MDL, DT_MDL)
    if fresh_red and self.light_seen < 1.5 and a_light > -1.5:  # a red with no yellow first, while the stop needs little
      self.light_a = max(self.light_a, -1.0)
    if self.light_brake and self.light_a <= a_e2e:  # never less braking than the model asks
      a_e2e = self.light_a
      stop_e2e = self.at_line(v_ego, dist)

    # green release from a light stop: launch unless the model brakes, a pedestrian is ahead or a turn signal is on
    launch = held and not self.light_stop and sp.trafficLight == GREEN
    if launch:
      self.green_launch = 3.0
    elif v_ego < 5.0:
      self.green_launch = max(self.green_launch - DT_MDL, 0.0)
    else:
      self.green_launch = 0.0
    if self.green_launch > 0.0 and a_e2e > -0.3 and not sp.pedestrianAhead and not (cs.leftBlinker or cs.rightBlinker):
      a_e2e, stop_e2e = max(a_e2e, LAUNCH_MAX_ACCEL), False

    # yield / T-junction: ease to 18 km/h at the line, never a forced stop
    a_slow = decel(v_ego, 5.0, max(dist, 1.0))
    self.slow_ok = sp.controlType in CT_YIELD and 2.0 < dist < STOP_LOOKAHEAD and (self.slow_ok or a_slow > -1.5)
    if self.slow_ok and a_slow < -1.0:
      a_e2e = min(a_e2e, a_slow)

    # a turn from the outer lane (no lane beyond it on the signaled side, so not a lane change): ease to turn speed at the line
    left = cs.leftBlinker
    outer = left != cs.rightBlinker and sp.dasLanesValid and not (sp.dasLeftLane if left else sp.dasRightLane)
    if outer and 2.0 < dist < TURN_LOOKAHEAD and sm['modelV2'].meta.laneChangeState not in LANE_CHANGING:
      a_turn = decel(v_ego, TURN_SPEED_LEFT if left else TURN_SPEED_RIGHT, dist)
      if a_turn < -0.8:
        a_e2e = min(a_e2e, max(a_turn, -2.0))
    return a_e2e, stop_e2e or (self.light_stop and self.at_line(v_ego, dist))

  def cap(self, sm, v_ego, a_target):
    """Cap the chosen accel: wheelspin, wet road, mid-curve, and the model path's curvature ahead."""
    self.slip_t = 2.0 if sm['carStateSP'].rearSlip > max(0.4, 0.05 * v_ego) else max(self.slip_t - DT_MDL, 0.0)
    a_slip = SLIP_MAX_ACCEL if v_ego > V_EGO_STARTING else SLIP_START_ACCEL
    a_target = min(a_target, a_slip if self.slip_t > 0.0 else 1.2 if self.wet else ACCEL_MAX)

    # hold speed mid-curve: no accel cap at <= 1.0 m/s^2 lateral, 0.2 at >= 2.5
    a_y = v_ego ** 2 * abs(sm['controlsState'].curvature)
    a_target = min(a_target, float(np.interp(a_y, [1.0, 2.5], [ACCEL_MAX, 0.2])))

    # above 30 km/h, slow early so lateral accel on the model path stays <= 2.8 m/s^2 (2.0 wet)
    md = sm['modelV2']
    if v_ego > 8.33:
      vel, rate, pos = np.asarray(md.velocity.x), np.asarray(md.orientationRate.z), np.asarray(md.position.x)
      if len(vel) == len(rate) == len(pos) > 0:
        v_lim2 = (2.0 if self.wet else 2.8) * np.maximum(vel, 5.0) / np.maximum(np.abs(rate), 1e-4)
        a_curve = float(np.min((v_lim2 - v_ego ** 2) / (2 * np.maximum(pos, max(v_ego, 1.0)))))
        a_target = min(a_target, max(a_curve, -2.0))
    return a_target

  @staticmethod
  def at_line(v_ego, dist):
    return v_ego < 0.5 and dist < AT_LINE_DIST
