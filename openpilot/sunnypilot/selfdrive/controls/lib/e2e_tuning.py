import numpy as np

from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import get_safe_obstacle_distance, get_stopped_equivalence_factor, get_T_FOLLOW
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.sunnypilot.selfdrive.controls.lib.tesla_road import LANE_CHANGING

Personality = log.LongitudinalPersonality
T_IDXS = np.array(ModelConstants.T_IDXS)

# set-speed convergence: while the model holds speed, ease toward the set speed
CRUISE_TAU = 6.0  # s
CRUISE_ACCEL_MAX = 1.0  # m/s^2
MODEL_SPEED_T = 5.0  # s, model speed compared to v_ego
N_SHORT = int(np.searchsorted(T_IDXS, MODEL_SPEED_T, side='right'))
ACCEL_INTENT_BP = [-0.3, -0.1]  # model accel: none at -0.3, full at -0.1
SPEED_INTENT_BP = [-3.0, -1.5]  # model speed in 5 s minus v_ego: none at -3.0, full at -1.5

# distance follow: a lead well past the follow distance lets the model's ask rise toward the lead plan
FOLLOW_EXCESS_BP = [2.0, 10.0]  # m past the follow distance: none, full
FOLLOW_SPEED_BP = [1.0, 3.0]  # m/s
FOLLOW_ACCEL_BP = [-0.5, -0.1]  # model accel
MIN_LEAD_PROB = 0.5
MAX_LAT_ACCEL = 1.5  # m/s^2, neither boost in curves
BOOST_RISE, BOOST_FALL = 1.0, 2.5  # m/s^3; the boost drops at once when the model brakes


def follow_accel_max(personality):
  return 0.5 if personality == Personality.aggressive else 0.3 if personality == Personality.relaxed else 0.4


class E2ETuning:
  """Raise the model's accel ask when it lags the set speed or hangs far back from a lead.
  The cruise and lead MPC candidates still cap the result."""

  def __init__(self, distance_control=None):
    if distance_control is None:
      params = Params()
      distance_control = params.get("E2EDistanceControl") is None or params.get_bool("E2EDistanceControl")  # unset: on
    self.distance_control = distance_control
    self.boost = 0.0

  def update(self, sm, v_ego, a_model, a_mpc, a_cruise, v_cruise):
    target = self.boost_target(sm, v_ego, a_model, a_mpc, a_cruise, v_cruise)
    fall = self.boost if a_model < -0.5 else BOOST_FALL * DT_MDL
    self.boost = float(np.clip(target, self.boost - fall, self.boost + BOOST_RISE * DT_MDL))
    return a_model + self.boost

  def boost_target(self, sm, v_ego, a_model, a_mpc, a_cruise, v_cruise):
    md = sm['modelV2']
    if len(md.velocity.x) != len(T_IDXS) or md.action.shouldStop:
      return 0.0
    if md.meta.laneChangeState in LANE_CHANGING or abs(md.action.desiredCurvature) * v_ego ** 2 > MAX_LAT_ACCEL:
      return 0.0
    model_v = np.asarray(md.velocity.x)
    if model_v.min() <= 0.5:  # model plans a stop
      return 0.0
    v_short = min(model_v[:N_SHORT].min(), float(np.interp(MODEL_SPEED_T, T_IDXS, model_v)))  # lowest model speed within 5 s

    weight = np.interp(a_model, ACCEL_INTENT_BP, [0.0, 1.0]) * np.interp(v_short - v_ego, SPEED_INTENT_BP, [0.0, 1.0])
    a_conv = float(np.clip((v_cruise - v_ego) / CRUISE_TAU, 0.0, CRUISE_ACCEL_MAX))
    boost = weight * max(a_conv - a_model, 0.0)

    if self.distance_control:
      boost = max(boost, self.follow_boost(sm, v_ego, a_model, min(a_mpc, a_cruise), v_short))
    return float(boost)

  @staticmethod
  def follow_boost(sm, v_ego, a_model, a_limit, v_short):
    lead = sm['radarState'].leadOne
    if not (lead.present and lead.modelProb > MIN_LEAD_PROB and lead.dRel > 0.0 and lead.vLead > 1.0 and lead.aLeadK >= -0.5):
      return 0.0
    if v_short < v_ego - 1.0:  # model slowing
      return 0.0

    personality = sm['selfdriveState'].personality
    excess = lead.dRel - (get_safe_obstacle_distance(v_ego, get_T_FOLLOW(personality)) - get_stopped_equivalence_factor(lead.vLead))
    weight = (np.interp(excess, FOLLOW_EXCESS_BP, [0.0, 1.0]) * np.interp(v_ego, FOLLOW_SPEED_BP, [0.0, 1.0]) *
              np.interp(a_model, FOLLOW_ACCEL_BP, [0.0, 1.0]))
    return float(weight * min(max(a_limit - a_model, 0.0), follow_accel_max(personality)))
