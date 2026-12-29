import numpy as np
from opendbc.car.structs import car
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N
from openpilot.common.pid import PIDController
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.sunnypilot.selfdrive.controls.lib.soft_stop import SoftStop

CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]

LongCtrlState = car.CarControl.Actuators.LongControlState
# Tesla pull-away: at least START_ACCEL until V_EGO_STARTING once the plan asks for more than START_ACCEL_MIN
START_ACCEL = 1.0  # m/s^2
V_EGO_STARTING = 1.0  # m/s
START_ACCEL_MIN = 0.2  # m/s^2, a creep stays a creep


def long_control_state_trans(CP_SP, active, long_control_state,
                             should_stop, brake_pressed, cruise_standstill, starting_state=False, started=True):
  # Gas Interceptor
  cruise_standstill = cruise_standstill and not CP_SP.enableGasInterceptor

  starting_condition = (not should_stop and
                        not cruise_standstill and
                        not brake_pressed)

  if not active:
    long_control_state = LongCtrlState.off

  else:
    if long_control_state == LongCtrlState.off:
      if not starting_condition:
        long_control_state = LongCtrlState.stopping
      elif starting_state and not started:
        long_control_state = LongCtrlState.starting
      else:
        long_control_state = LongCtrlState.pid

    elif long_control_state == LongCtrlState.stopping:
      if starting_condition and starting_state and not started:
        long_control_state = LongCtrlState.starting
      elif starting_condition:
        long_control_state = LongCtrlState.pid

    elif long_control_state == LongCtrlState.starting:
      if not starting_condition:
        long_control_state = LongCtrlState.stopping
      elif started:
        long_control_state = LongCtrlState.pid

    elif long_control_state == LongCtrlState.pid:
      if should_stop:
        long_control_state = LongCtrlState.stopping

  return long_control_state

class LongControl:
  def __init__(self, CP, CP_SP):
    self.CP = CP
    self.CP_SP = CP_SP
    self.long_control_state = LongCtrlState.off
    self.pid = PIDController(0.0, (CP.longitudinalTuning.kiBP, CP.longitudinalTuning.kiV),
                             rate=1 / DT_CTRL)
    self.last_output_accel = 0.0
    self.soft_stop = SoftStop() if CP.brand == "tesla" else None  # Tesla also has the starting state

  def reset(self):
    self.pid.reset()

  def update(self, active, CS, a_target, should_stop, accel_limits, freeze_integrator=False,
             lead=None, plan=None):
    """Update longitudinal control. This updates the state machine and runs a PID loop"""
    self.pid.neg_limit = accel_limits[0]
    self.pid.pos_limit = accel_limits[1]

    # Tesla: the soft stop brings the car to a crawl before the stopping state takes over; should_stop alone leaves it
    hold = should_stop
    stop = self.soft_stop is not None and lead is not None and self.soft_stop.wants(should_stop, plan, lead, CS.vEgo)
    if stop and not freeze_integrator and self.long_control_state != LongCtrlState.stopping:
      hold = should_stop and SoftStop.holding(CS.vEgo, CS.standstill)
    self.long_control_state = long_control_state_trans(self.CP_SP, active, self.long_control_state,
                                                       hold, CS.brakePressed,
                                                       CS.cruiseState.standstill, self.soft_stop is not None,
                                                       CS.vEgo > V_EGO_STARTING or stop)  # soft stop runs in pid
    soft = stop and self.long_control_state == LongCtrlState.pid and not freeze_integrator
    if self.soft_stop is not None and not soft:
      self.soft_stop.reset()
    if self.long_control_state == LongCtrlState.off:
      self.reset()
      output_accel = 0.

    elif self.long_control_state == LongCtrlState.stopping:
      output_accel = self.last_output_accel
      if freeze_integrator:  # the driver is on the gas: no braking builds up for when they lift off
        output_accel = min(a_target, 0.0)
      elif output_accel > self.CP.stopAccel:
        output_accel = min(output_accel, 0.0)
        # TODO: can we just go straight to stopAccel?
        output_accel -= 1.0 * DT_CTRL  # m/s^2/s while trying to stop
      self.reset()

    elif self.long_control_state == LongCtrlState.starting:
      output_accel = max(a_target, START_ACCEL) if a_target > START_ACCEL_MIN else a_target
      self.reset()

    elif soft and self.soft_stop is not None:
      output_accel = self.soft_stop.update(a_target, CS.vEgo, lead, should_stop, self.last_output_accel)
      self.reset()

    else:  # LongCtrlState.pid
      error = a_target - CS.aEgo
      output_accel = self.pid.update(error, speed=CS.vEgo,
                                     feedforward=a_target,
                                     freeze_integrator=freeze_integrator)

    self.last_output_accel = np.clip(output_accel, accel_limits[0], accel_limits[1])
    return self.last_output_accel
