"""Standstill hold (kova_hillhold_fix_1201): comma keeps the standing car from rolling back on a slope.

janpoo 12/01 08:26: "밀림은 크루즈 상태, 종방향 제어 상태에 상관없이 경사에서는 안전을 위해 밀림 방지가 되었으면해";
08:31: the maker's standard, the safe side; 08:35: the car itself sets the parking brake (door open etc.), also on flat
ground. Hyundai CAN-FD angle steering with openpilot longitudinal only (hold_available): opendbc sends the hold frame
(SCC_CONTROL StopReq with a deceleration, opendbc/car/hyundai/standstill_hold.py) while CarControl.kovaStandstillHold is
set, and panda accepts it without controls only while the car stands or rolls slower than 1.0 m/s.

One state, the same for every cruise state (engaged, standby, off with the MAIN off): idle or holding.
Holding starts (all of them):
- Drive, an uphill of HOLD_MIN_PITCH_DEG or more (comma's calibrated pitch), neither pedal, no stock AUTO HOLD holding, no
  parking brake,
- the car stands, rolls back, or is stopping (slower than HOLD_START_SPEED and slowing down): before it rolls back,
- with openpilot longitudinal active, only while longcontrol stops (or the car rolls back): driving is the planner's.
Soft hold (decision 1 A, also on flat ground): openpilot engaged standing within SOFT_ENGAGE_WINDOW_NS after the brake was
released (pedal_resume's soft hold start, standing with the brake longer than 0.6 s) holds until the accelerator, or until
the planner starts behind a lead (a car ahead that drives off); without a lead it stays until the accelerator.
Holding ends:
- at once to the driver or the car: the brake, a gear other than Drive (P, R, N), the stock AUTO HOLD holding (decision 2 A:
  AUTO HOLD first), the parking brake (the car sets it, e.g. with a door open: comma does not let go first for a door or a
  long stop, the car decides),
- the accelerator held GAS_RELEASE_NS (the drive force builds while the brake still holds; flat soft hold: at once),
- openpilot longitudinal starting (longcontrol out of stopping with an acceleration above 0) for GO_CONFIRM_NS: opendbc
  then keeps StopReq until the sent acceleration holds the slope (decision 3 B).
openpilot cruise is never engaged by the hold itself (cruise rule 7), and a cancelled cruise stays cancelled (rule 4).
"""
import math
from dataclasses import dataclass

from opendbc.car.hyundai.values import HyundaiFlags

HOLD_MIN_PITCH_DEG = 1.5               # janpoo 12/01 08:31 (the approved plan: uphill 1.5 degrees and up)
HOLD_START_SPEED = 0.5                 # m/s: stopping, slower than this and slowing down
HOLD_START_DECEL = -0.05               # m/s^2: aEgo below this is slowing down
GAS_RELEASE_NS = 1_000_000_000         # accelerator held this long before the hold lets go (see the report: no torque signal)
GO_CONFIRM_NS = 200_000_000            # longcontrol starting this long before the hold lets go (sunnypilot's 0.2 s)
SOFT_ENGAGE_WINDOW_NS = 1_000_000_000  # an engagement standing this soon after the brake release is a soft hold


def hold_available(CP) -> bool:
  return (CP.brand == "hyundai" and bool(CP.flags & HyundaiFlags.CANFD) and bool(CP.flags & HyundaiFlags.CANFD_ANGLE_STEERING)
          and CP.openpilotLongitudinalControl)


def pitch_deg(orientation_ned) -> float:
  """CarControl.orientationNED [roll, pitch, yaw] pitch in degrees (above 0 = nose up), nan without calibration."""
  if len(orientation_ned) != 3 or not math.isfinite(orientation_ned[1]):
    return math.nan
  return math.degrees(orientation_ned[1])


@dataclass(frozen=True)
class StandstillHoldInputs:
  now_ns: int
  drive: bool
  pitch_deg: float          # nan when unknown
  v_ego: float
  a_ego: float
  standstill: bool
  rolling_backward: bool    # carState.kovaRollingBackward
  brake_pressed: bool
  gas_pressed: bool
  oem_hold: bool            # carState.brakeHoldActive (stock AUTO HOLD holding)
  parking_brake: bool
  enabled: bool             # openpilot engaged (selfdriveState.enabled)
  long_active: bool         # CarControl.longActive
  stopping: bool            # longcontrol in its stopping state
  accel: float              # actuators.accel
  has_lead: bool            # longitudinalPlan.hasLead


def hold_inputs(now_ns: int, CS, CC, stopping: bool, has_lead: bool) -> StandstillHoldInputs:
  """controlsd: the inputs from this frame's carState and the carControl it publishes (orientationNED already set)."""
  return StandstillHoldInputs(
    now_ns=now_ns, drive=str(CS.gearShifter) == "drive", pitch_deg=pitch_deg(list(CC.orientationNED)), v_ego=CS.vEgo,
    a_ego=CS.aEgo, standstill=CS.standstill, rolling_backward=CS.kovaRollingBackward, brake_pressed=CS.brakePressed,
    gas_pressed=CS.gasPressed, oem_hold=CS.brakeHoldActive, parking_brake=CS.parkingBrake, enabled=CC.enabled,
    long_active=CC.longActive, stopping=stopping, accel=CC.actuators.accel, has_lead=has_lead,
  )


class StandstillHold:
  def __init__(self):
    self.holding = False
    self.soft = False
    self.gas_since: int | None = None
    self.go_since: int | None = None
    self.brake_release_ns: int | None = None
    self.brake_prev = False
    self.enabled_prev = False

  def _reset(self) -> None:
    self.holding = False
    self.soft = False
    self.gas_since = None
    self.go_since = None

  def update(self, i: StandstillHoldInputs) -> bool:
    if self.brake_prev and not i.brake_pressed:
      self.brake_release_ns = i.now_ns
    engaged_now = i.enabled and not self.enabled_prev
    self.brake_prev, self.enabled_prev = i.brake_pressed, i.enabled
    if (engaged_now and i.standstill and not i.gas_pressed and self.brake_release_ns is not None and
        i.now_ns - self.brake_release_ns <= SOFT_ENGAGE_WINDOW_NS):
      self.soft = True

    if not i.drive or i.brake_pressed or i.oem_hold or i.parking_brake:
      self._reset()
      return False
    if self.soft and not i.enabled:
      self.soft = False

    uphill = math.isfinite(i.pitch_deg) and i.pitch_deg >= HOLD_MIN_PITCH_DEG
    self.gas_since = (self.gas_since if self.gas_since is not None else i.now_ns) if i.gas_pressed else None
    go = i.long_active and not i.stopping and i.accel > 0.0
    self.go_since = (self.go_since if self.go_since is not None else i.now_ns) if go else None

    if self.holding:
      if self.gas_since is not None and (not uphill or i.now_ns - self.gas_since >= GAS_RELEASE_NS):
        self._reset()
      elif self.go_since is not None and i.now_ns - self.go_since >= GO_CONFIRM_NS and (not self.soft or i.has_lead):
        self._reset()
      elif not uphill and not self.soft:
        self._reset()
      return self.holding

    if i.gas_pressed:
      return False
    if self.soft and i.enabled and i.standstill:
      self.holding = True
    elif uphill:
      stopping_now = i.standstill or i.rolling_backward or (i.v_ego < HOLD_START_SPEED and i.a_ego < HOLD_START_DECEL)
      self.holding = stopping_now and (not i.long_active or i.stopping or i.rolling_backward)
    return self.holding
