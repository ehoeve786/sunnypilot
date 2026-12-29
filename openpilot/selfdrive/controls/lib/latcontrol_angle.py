import math

from openpilot.cereal import log
from opendbc.car import rate_limit
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.selfdrive.controls.lib.latcontrol import LatControl

# TODO This is speed dependent
STEER_ANGLE_SATURATION_THRESHOLD = 2.5  # Degrees
# Tesla only: below HOLD_SPEED the wheel angle is held. While creeping it moves once the asked angle stays far from it
HOLD_SPEED = 1.5  # m/s
HOLD_MAX_ERROR, HOLD_MIN_ERROR = 10.0, 2.0  # deg, starts and ends that move
HOLD_ERROR_TAU = 0.5  # s
HOLD_MOVE_RATE = 60.0  # deg/s


class LatControlAngle(LatControl):
  def __init__(self, CP, CP_SP, CI, dt):
    super().__init__(CP, CP_SP, CI, dt)
    self.sat_check_min_speed = 5.
    self.use_steer_limited_by_safety = CP.brand in ("tesla", "hyundai")
    self.hold_at_low_speed = CP.brand == "tesla"
    # cooperative steering adds the driver's part itself, so there the hold starts from the last asked angle, not the wheel's
    self.hold_asked = self.hold_at_low_speed and bool(CP_SP.flags & TeslaFlagsSP.COOP_STEERING)
    self.last_asked = None
    self.hold = None  # angle held below HOLD_SPEED
    self.hold_moving = False
    self.hold_error = FirstOrderFilter(0.0, HOLD_ERROR_TAU, dt)

  def hold_angle(self, CS, angle):
    # keep the wheel where it is when nearly stopped, unless the driver steers or signals while moving
    signaling = (CS.leftBlinker or CS.rightBlinker) and not CS.standstill
    if CS.vEgo >= HOLD_SPEED or signaling or CS.steeringPressed:
      self.hold = None
      self.last_asked = angle
      return angle

    if self.hold is None:
      self.hold = self.last_asked if self.hold_asked and self.last_asked is not None else float(CS.steeringAngleDeg)
      self.hold_error.x = 0.0
    if CS.standstill:
      self.hold_error.x = 0.0
    else:
      self.hold_error.update(angle - self.hold)
    self.hold_moving = abs(self.hold_error.x) > (HOLD_MIN_ERROR if self.hold_moving else HOLD_MAX_ERROR)
    if self.hold_moving:
      self.hold = rate_limit(angle, self.hold, -HOLD_MOVE_RATE * self.dt, HOLD_MOVE_RATE * self.dt)
    return self.hold

  def update(self, active, CS, VM, params, steer_limited_by_safety, desired_curvature, calibrated_pose, curvature_limited, lat_delay):
    angle_log = log.ControlsState.LateralAngleState.new_message()

    if not active:
      angle_log.active = False
      self.hold = self.last_asked = None
      angle_steers_des = float(CS.steeringAngleDeg)
    else:
      angle_log.active = True
      angle_steers_des = math.degrees(VM.get_steer_from_curvature(-desired_curvature, CS.vEgo, params.roll))
      angle_steers_des += params.angleOffsetDeg
      if self.hold_at_low_speed:
        angle_steers_des = self.hold_angle(CS, angle_steers_des)

    if self.use_steer_limited_by_safety:
      # these cars' carcontrollers calculate max lateral accel and jerk, so we can rely on carOutput for saturation
      angle_control_saturated = steer_limited_by_safety
    else:
      # for cars which use a method of limiting torque such as a torque signal (Nissan and Toyota)
      # or relying on EPS (Ford Q3), carOutput does not capture maxing out torque  # TODO: this can be improved
      angle_control_saturated = abs(angle_steers_des - CS.steeringAngleDeg) > STEER_ANGLE_SATURATION_THRESHOLD
    angle_log.saturated = bool(self._check_saturation(angle_control_saturated, CS, False, curvature_limited))
    angle_log.steeringAngleDeg = float(CS.steeringAngleDeg)
    angle_log.steeringAngleDesiredDeg = angle_steers_des
    return 0, float(angle_steers_des), angle_log
