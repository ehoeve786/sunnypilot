import numpy as np

from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import get_safe_obstacle_distance, get_stopped_equivalence_factor, get_T_FOLLOW
from openpilot.selfdrive.modeld.constants import ModelConstants

LaneChangeState = log.LaneChangeState
Personality = log.LongitudinalPersonality

# set-speed convergence: while the model holds speed, ease toward the set speed with this time constant
CRUISE_TAU = 6.0  # s
CRUISE_ACCEL_MAX = 1.0  # m/s^2
MODEL_SPEED_T = 5.0  # s, model speed compared to v_ego
ACCEL_INTENT_BP = [-0.3, -0.1]  # model accel: no convergence at -0.3, full at -0.1
SPEED_INTENT_BP = [-3.0, -1.5]  # model speed in 5 s minus v_ego: none at -3.0, full at -1.5

# distance follow: a lead well past the follow distance lets the model's ask rise toward the lead plan
FOLLOW_ACCEL_MAX = {Personality.aggressive: 0.5, Personality.standard: 0.4, Personality.relaxed: 0.3}  # m/s^2
MIN_LEAD_PROB = 0.5
MAX_LAT_ACCEL = 1.5  # m/s^2


class E2ETuning:
  """Raise the model's accel ask when it lags the set speed or hangs far back from a lead. The cruise and lead MPC
  candidates still cap the result, so this only ever brings the model up to them."""

  def __init__(self):
    self.distance_control = Params().get_bool("E2EDistanceControl")

  def update(self, sm, v_ego, a_model, a_mpc, a_cruise, v_cruise):
    md = sm['modelV2']
    if len(md.velocity.x) != len(ModelConstants.T_IDXS):
      return a_model
    model_v = np.asarray(md.velocity.x)
    v_model = float(np.interp(MODEL_SPEED_T, ModelConstants.T_IDXS, model_v))

    weight = np.interp(a_model, ACCEL_INTENT_BP, [0.0, 1.0]) * np.interp(v_model - v_ego, SPEED_INTENT_BP, [0.0, 1.0])
    a_conv = float(np.clip((v_cruise - v_ego) / CRUISE_TAU, 0.0, CRUISE_ACCEL_MAX))
    a_out = a_model + weight * max(a_conv - a_model, 0.0)

    if self.distance_control:
      a_out = max(a_out, a_model + self.follow_boost(sm, v_ego, a_model, a_mpc, a_cruise, model_v, v_model))
    return a_out

  @staticmethod
  def follow_boost(sm, v_ego, a_model, a_mpc, a_cruise, model_v, v_model):
    md, lead = sm['modelV2'], sm['radarState'].leadOne
    v_short = min(model_v[np.asarray(ModelConstants.T_IDXS) <= MODEL_SPEED_T].min(), v_model)
    lane_changing = md.meta.laneChangeState in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing)
    curving = abs(md.action.desiredCurvature) * v_ego ** 2 > MAX_LAT_ACCEL
    model_braking = a_model <= -0.5 or v_short < v_ego - 1.0 or min(model_v) <= 0.5
    lead_ok = lead.present and lead.modelProb > MIN_LEAD_PROB and lead.dRel > 0.0 and lead.vLead > 1.0 and lead.aLeadK >= -0.5
    if lane_changing or curving or model_braking or not lead_ok or v_ego <= 1.0:
      return 0.0

    personality = sm['selfdriveState'].personality
    follow_dist = get_safe_obstacle_distance(v_ego, get_T_FOLLOW(personality)) - get_stopped_equivalence_factor(lead.vLead)
    excess = lead.dRel - follow_dist
    weight = np.interp(excess, [2.0, 10.0], [0.0, 1.0]) * np.interp(v_ego, [1.0, 3.0], [0.0, 1.0]) * np.interp(a_model, [-0.5, -0.1], [0.0, 1.0])
    headroom = max(min(a_mpc, a_cruise) - a_model, 0.0)
    return float(weight * min(headroom, FOLLOW_ACCEL_MAX.get(personality, FOLLOW_ACCEL_MAX[Personality.standard])))
