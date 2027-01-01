import numpy as np
from opendbc.car.structs import car
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N
from openpilot.common.pid import PIDController
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.kovapilot.longitudinal.velocity_feedback import apply_velocity_feedback  # KOVA kova_velfbc_1219, kova_sorstopfix_1229: carrot speed feedback
from openpilot.kovapilot.longitudinal.stop_go import apply_stop_go  # KOVA kova_stopgo2_1223, kova_sorstopfix_1229: Hyundai/Kia CAN-FD and CAN stop

CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]

LongCtrlState = car.CarControl.Actuators.LongControlState


def long_control_state_trans(active, long_control_state, should_stop, brake_pressed, cruise_standstill):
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
  def __init__(self, CP):
    self.CP = CP
    self.long_control_state = LongCtrlState.off
    self.pid = PIDController(0.0, (CP.longitudinalTuning.kiBP, CP.longitudinalTuning.kiV),
                             rate=1 / DT_CTRL)
    self.last_output_accel = 0.0

  def reset(self):
    self.pid.reset()

  def update(self, active, CS, a_target, should_stop, accel_limits):
    """Update longitudinal control. This updates the state machine and runs a PID loop"""
    self.pid.neg_limit = accel_limits[0]
    self.pid.pos_limit = accel_limits[1]

    self.long_control_state = long_control_state_trans(active, self.long_control_state, should_stop,
                                                       CS.brakePressed, CS.cruiseState.standstill)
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

    else:  # LongCtrlState.pid
      error = a_target - CS.aEgo
      output_accel = self.pid.update(error, speed=CS.vEgo,
                                     feedforward=a_target)
      output_accel = apply_velocity_feedback(self, CS, output_accel)  # KOVA kova_velfbc_1219, kova_sorstopfix_1229: + KP x (plan speed now - vEgo)

    # KOVA kova_stopgo2_1223 (janpoo 12/23 16:42:17, message 1585200864056975502): Hyundai/Kia CAN-FD with openpilot longitudinal,
    # stopping: min(plan, 0), 0 after 0.2 s standing, stopAccel if it rolls or on an uphill as before; every other car as it is.
    # KOVA: 현대·기아 CAN-FD 서라 상태만 — min(계획, 0)·선 뒤 0.2초 0·구르면 -2.0·오르막 그대로(kovapilot/longitudinal/stop_go.py).
    # KOVA kova_sorstopfix_1229 (janpoo 12/29 14:06:19 '1. B'): Hyundai/Kia CAN with openpilot longitudinal too (stop_go_hyundai_kia).
    # KOVA: (kova_sorstopfix_1229) 위 'CAN-FD 만'에 현대·기아 CAN 콤마 종방향도 더함(같은 셈).
    output_accel = apply_stop_go(self, CS, a_target, output_accel)

    self.last_output_accel = np.clip(output_accel, accel_limits[0], accel_limits[1])
    return self.last_output_accel
