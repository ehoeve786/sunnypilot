import numpy as np
from opendbc.car.structs import car
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N
from openpilot.common.pid import PIDController
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.sunnypilot.selfdrive.controls.lib.soft_stop import SoftStop

CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]
LAUNCH_LEAD_DIST = 8.0  # m, no launch push toward a lead this close that isn't moving off yet

LongCtrlState = car.CarControl.Actuators.LongControlState


def long_control_state_trans(CP_SP, active, long_control_state,
                             should_stop, brake_pressed, cruise_standstill):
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
      else:
        long_control_state = LongCtrlState.pid

    elif long_control_state == LongCtrlState.stopping:
      if starting_condition:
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
    self.soft_stop = SoftStop() if CP.brand == "tesla" else None
    self.launch = False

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
                                                       CS.cruiseState.standstill)
    soft = stop and self.long_control_state == LongCtrlState.pid and not freeze_integrator
    if self.soft_stop is not None and not soft:
      self.soft_stop.reset()
    # a launch runs from standstill until vEgoStarting
    self.launch = CS.standstill or (self.launch and CS.vEgo < self.CP.vEgoStarting)
    if self.long_control_state == LongCtrlState.off:
      self.reset()
      output_accel = 0.

    elif self.long_control_state == LongCtrlState.stopping:
      output_accel = self.last_output_accel
      if output_accel > self.CP.stopAccel:
        output_accel = min(output_accel, 0.0)
        # TODO: can we just go straight to stopAccel?
        output_accel -= 1.0 * DT_CTRL  # m/s^2/s while trying to stop
      self.reset()

    elif soft:
      output_accel = self.soft_stop.update(a_target, CS.vEgo, lead, should_stop, self.last_output_accel)
      self.reset()

    else:  # LongCtrlState.pid
      error = a_target - CS.aEgo
      output_accel = self.pid.update(error, speed=CS.vEgo,
                                     feedforward=a_target,
                                     freeze_integrator=freeze_integrator)
      lead_stopped = lead is not None and lead.present and lead.dRel < LAUNCH_LEAD_DIST and lead.vLead < 1.0
      if self.launch and self.CP.startAccel > 0.0 and a_target > 0.0 and not lead_stopped:
        output_accel = max(output_accel, self.CP.startAccel)

    self.last_output_accel = np.clip(output_accel, accel_limits[0], accel_limits[1])
    return self.last_output_accel
