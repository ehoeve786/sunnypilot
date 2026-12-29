from opendbc.car import rate_limit
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP
from openpilot.common.filter_simple import FirstOrderFilter

MAX_SPEED = 1.5  # m/s, the wheel is held below this
MAX_ERROR, MIN_ERROR = 10.0, 2.0  # deg, starts and ends a move while creeping
ERROR_TAU = 0.5  # s
MOVE_RATE = 60.0  # deg/s


class WheelHold:
  """Tesla: keeps the wheel where it is when nearly stopped, unless the driver steers or signals while moving.
  While the car creeps, the wheel moves over once the asked angle stays far from the held one."""

  def __init__(self, CP_SP, dt):
    self.dt = dt
    # cooperative steering adds the driver's part to the asked angle, so hold the last asked angle, not the wheel's
    self.hold_asked = bool(CP_SP.flags & TeslaFlagsSP.COOP_STEERING)
    self.error = FirstOrderFilter(0.0, ERROR_TAU, dt)
    self.reset()

  def reset(self):
    self.held: float | None = None
    self.last_asked: float | None = None
    self.moving = False

  def update(self, CS, angle):
    signaling = (CS.leftBlinker or CS.rightBlinker) and not CS.standstill
    if CS.vEgo >= MAX_SPEED or signaling or CS.steeringPressed:
      self.held, self.last_asked = None, angle
      return angle

    if self.held is None:
      self.held = self.last_asked if self.hold_asked and self.last_asked is not None else float(CS.steeringAngleDeg)
      self.error.x = 0.0
    if CS.standstill:
      self.error.x = 0.0
    else:
      self.error.update(angle - self.held)
    self.moving = abs(self.error.x) > (MIN_ERROR if self.moving else MAX_ERROR)
    if self.moving:
      self.held = rate_limit(angle, self.held, -MOVE_RATE * self.dt, MOVE_RATE * self.dt)
    return self.held
