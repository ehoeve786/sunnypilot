import math

from openpilot.cereal import log
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.selfdrive.controls.lib.latcontrol import LatControl

# TODO This is speed dependent
STEER_ANGLE_SATURATION_THRESHOLD = 2.5  # Degrees
# Tesla only: below HOLD_SPEED the wheel angle is held, until a creeping car is asked for one this far away on average
HOLD_SPEED = 1.5  # m/s
HOLD_MAX_ERROR = 10.0  # deg
HOLD_ERROR_TAU = 0.5  # s


class LatControlAngle(LatControl):
  def __init__(self, CP, CP_SP, CI, dt):
    super().__init__(CP, CP_SP, CI, dt)
    self.sat_check_min_speed = 5.
    self.use_steer_limited_by_safety = CP.brand in ("tesla", "hyundai")
    # not with cooperative steering, which would add the driver's part to an angle that already has it
    self.hold_at_low_speed = CP.brand == "tesla" and not CP_SP.flags & TeslaFlagsSP.COOP_STEERING
    self.hold = None  # angle held below HOLD_SPEED
    self.hold_error = FirstOrderFilter(0.0, HOLD_ERROR_TAU, dt)

  def hold_angle(self, CS, angle):
    # keep the wheel where it is when nearly stopped, unless the driver steers or signals while moving
    signaling = (CS.leftBlinker or CS.rightBlinker) and not CS.standstill
    if CS.vEgo >= HOLD_SPEED or signaling or CS.steeringPressed:
      self.hold = None
      return angle

    if self.hold is None or CS.standstill:
      self.hold_error.x = 0.0
    if self.hold is None:
      self.hold = float(CS.steeringAngleDeg)
    if abs(self.hold_error.x) < HOLD_MAX_ERROR:
      if not CS.standstill:
        self.hold_error.update(angle - self.hold)
      return self.hold
    self.hold = float(CS.steeringAngleDeg)  # released until the car stops: that is where it holds next
    return angle

  def update(self, active, CS, VM, params, steer_limited_by_safety, desired_curvature, calibrated_pose, curvature_limited, lat_delay):
    angle_log = log.ControlsState.LateralAngleState.new_message()

    if not active:
      angle_log.active = False
      self.hold = None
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
