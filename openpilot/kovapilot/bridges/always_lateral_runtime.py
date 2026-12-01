"""Always-on lateral (steering.always_on): steering assist that outlives cruise.

Panda safety (ALT_EXP_ALWAYS_ON_LATERAL) allows lateral commands without cruise after a
driver engagement while the car moves and the RX checks are valid, also while the driver brakes.
This runtime owns the openpilot side, which must stay within that permission:

- arm: a cruise engagement (openpilot enabled rising edge), or the LFA button where the
  safety mode reads it (Hyundai/Kia/Genesis CAN FD). Refused while an entry block is present.
- LFA button while steering (always-on lateral or engaged cruise): steering off, also while cruise is engaged (cruise then
  drives without steering, driver_off, selfdriveState.alwaysOnLateralDriverOff; the cluster hides the LFA icon), until
  the next LFA press turns it on again (janpoo 11/29 22:06 "lfa를 눌렀을 때 없어지면 돼 ... 꺼진 상태에서 켜면 다시 녹색으로";
  sunnypilot MADS: LFA with cruise engaged is manualSteeringRequired, lateral off and cruise on). A new cruise engagement
  turns it on again, like any steering that is off (vault 10-Rules/FEATURE_DEFINITIONS.md: "크루즈가 켜질 때 조향이 꺼져
  있으면 같이 켠다"). Before, with cruise engaged the press only disarmed always-on lateral and cruise kept steering.
- disarm (needs a new request): LFA button again, a system or steering fault (as
  openpilot would soft or immediately disable), terminal driver monitoring alert or lockout,
  or panda safety blocking our steering frames in two pandaStates intervals in a row (copies of stock frames that panda
  drops by design, counted in carState.copyTxRejected, are not our steering: in the 11/29 drive they alone turned it off
  8 times; in 000007b0 the uncounted camera MDPS mirror copies 0xEA twice, opendbc now counts them).
- alert: turned off by the driver (LFA button) it shows the small "Always-on Steering Off" with the short disengage
  sound; any other cause, also a real fault at the same moment as a gear change, warns with "TAKE CONTROL" (janpoo 11/28).
- a gear change to N, P or R alone pauses it silently and it resumes back in Drive, whatever the automatic cruise
  setting (janpoo 11/29, vault 10-Rules/FEATURE_DEFINITIONS.md; before only with the automatic engagement on). sunnypilot
  MADS pauses in wrongGear/reverseGear and resumes (mads.py:128-133, state.py paused); carrot steers whenever the gear is
  a driving gear (controlsd.py lateral_control_allowed). panda keeps its lateral engagement over the gear change and
  still needs the car moving.
- the driver's belt or door is a driver condition, not a fault (janpoo 11/30, engagement/driver_condition.py): stopped
  (P, R, N or standing still) it pauses silently like the gear change and resumes with the belt latched, the door closed
  and Drive; driving it keeps steering, the car events only warn. Before (7391d8f1e, 11/28) any SOFT_DISABLE was a
  fault, so unlatching the belt in Park turned it off with "TAKE CONTROL" (000007b5 4516.05 s, 000007b1, 000007b2).
- pause (resumes by itself): regen braking, driver steering until released, and in controlsd
  standstill and steering faults that openpilot only warns about. The brake pedal ends cruise
  (longitudinal) only; steering continues while the driver brakes.
- the driver's steering toward the lane change side while a lane change waits or runs (DesireHelper preLaneChange or
  laneChangeStarting, modelV2.meta) is the nudge that confirms it, not a pause: steering continues as with cruise engaged
  (the Hyundai angle carcontroller lowers its torque ceiling while the driver steers). Before, the pause turned lateral off
  and DesireHelper (not lateral_active) ended the lane change at once, so a nudge could never start one with always-on
  steering alone (000007c3 16:48:50.43, 16:49:01.37, 16:49:03.93: preLaneChange right, driver torque to the right, steering
  paused and the lane change off within 0.05 s). Steering the other way still pauses it.
  KOVA: 상시 조향만 켜진 때 차선 변경 확인으로 깜빡이 쪽으로 핸들을 밀면 멈춤으로 보지 않는다(7c3에서 미는 순간 차선 변경이 꺼짐).
"""
from openpilot.cereal import log
from opendbc.car.structs import car
from openpilot.common.realtime import DT_CTRL
from openpilot.kovapilot.bridges.driver_monitoring import monitoring_is_disabled
from openpilot.kovapilot.engagement.always_lateral import LateralInputs, LateralState, next_lateral_state
from openpilot.kovapilot.engagement.driver_condition import DRIVER_CONDITION_EVENTS, STOPPED_GEARS, stopped
from openpilot.kovapilot.vehicle.always_lateral import always_on_lateral_enabled, lfa_button_engages
from openpilot.selfdrive.selfdrived.events import ET, EVENTS

EventName = log.OnroadEvent.EventName
ButtonType = car.CarState.ButtonEvent.Type
GearShifter = car.CarState.GearShifter
AlertLevel = log.DriverMonitoringState.AlertLevel
LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection
# DesireHelper states where the driver's steering toward the lane change side confirms the lane change
LANE_CHANGE_NUDGE_STATES = (LaneChangeState.preLaneChange, LaneChangeState.laneChangeStarting)

# Events about cruise and longitudinal control only, or handled as a pause.
NOT_LATERAL_EVENTS = frozenset((
  EventName.accFaulted, EventName.radarFault, EventName.radarTempUnavailable, EventName.cruiseDisabled,
  EventName.speedTooLow, EventName.belowEngageSpeed, EventName.wrongCarMode, EventName.wrongCruiseMode,
  EventName.resumeBlocked, EventName.buttonCancel, EventName.pedalPressed,
  # the cruise MAIN off (carState.cruiseState.available, the driver MAIN off with openpilot longitudinal on CAN-FD
  # camera SCC cars): cruise only, the LFA button still turns always-on lateral on
  EventName.wrongCarMode,
))
# Gears the driver selects to leave Drive: their own SOFT_DISABLE (wrongGear) is the gear change, not a fault.
GEAR_CHANGE_GEARS = STOPPED_GEARS
GEAR_CHANGE_EVENTS = frozenset((EventName.wrongGear,))
# Pauses, not faults: the gear change and the driver's belt or door (disable types only while stopped)
PAUSE_EVENTS = GEAR_CHANGE_EVENTS | DRIVER_CONDITION_EVENTS
# The driver must release the wheel this long before steering resumes.
DRIVER_RELEASE_FRAMES = int(0.5 / DT_CTRL)
# Panda safety blocking this many frames between two pandaStates while we steer means it
# does not allow our lateral control (a single frame can race a brake press). Rejected stock-frame
# copies (carState.copyTxRejected) are left out, like sunnypilot MADS looks at panda's lateral
# permission (controlsAllowedLateral) and not at frames panda drops for other reasons.
TX_BLOCKED_LIMIT = 5
# ... in this many pandaStates intervals in a row. pandaStates.safetyTxBlocked and the rejected copies (returned in the CAN
# stream) are not read at the same moment, so a few copies fall into the neighboring interval: in the 11/29 drive 000007b0
# (rlog pandaStates against the returned rejected copies) blocked minus copies per interval while always-on lateral steered
# alone ran from -6 to +6 (1,547 of 1,615 intervals 0, both +5 and +6 right after a -5 and -6), never 5 or more in two
# intervals in a row. Panda refusing our steering frames (100 Hz) blocks about 10 in every interval.
# KOVA: 000007b0에서 '막힘-사본'은 읽는 때가 어긋나 한 칸에 -6~+6으로 흔들렸다(+5·+6 옆엔 항상 -5·-6). 두 칸 잇따라 5 이상일 때만 본다.
TX_BLOCKED_INTERVALS = 2


def steering_requested(ss) -> bool:
  """controlsd: openpilot steers when engaged unless the driver turned the steering off with the LFA button
  (selfdriveState.alwaysOnLateralDriverOff, cruise then drives without steering), or always-on lateral is active."""
  return bool((ss.active and not ss.alwaysOnLateralDriverOff) or ss.alwaysOnLateralActive)


def lane_change_nudge(CS, sm) -> bool:
  """The driver steers toward the side of a lane change that waits or runs (DesireHelper, modelV2.meta; positive
  steeringTorque is to the left as in DesireHelper's torque_applied): the nudge that confirms it, not the driver taking over."""
  if not CS.steeringPressed:
    return False
  try:
    meta = sm['modelV2'].meta
  except (KeyError, TypeError):
    return False
  if meta.laneChangeState not in LANE_CHANGE_NUDGE_STATES:
    return False
  if meta.laneChangeDirection == LaneChangeDirection.left:
    return CS.steeringTorque > 0
  if meta.laneChangeDirection == LaneChangeDirection.right:
    return CS.steeringTorque < 0
  return False


def has_event_type(events, event_type: str, ignored=frozenset()) -> bool:
  return any(event_type in EVENTS.get(name, {}) for name in events.names if name not in NOT_LATERAL_EVENTS and name not in ignored)


class AlwaysLateralRuntime:
  def __init__(self, CP):
    self.available = always_on_lateral_enabled(CP)
    self.lfa_button = self.available and lfa_button_engages(CP)
    self.state = LateralState.DISABLED
    self.released_frames = DRIVER_RELEASE_FRAMES
    self.enabled_prev = False
    self.owner_prev = False  # always-on lateral was the only lateral owner
    self.tx_blocked_prev: int | None = None
    self.tx_blocked_over = 0  # pandaStates intervals in a row with TX_BLOCKED_LIMIT or more of our frames blocked
    self.copy_rejected_prev = 0
    self.output_prev = False
    self.active = False
    self.paused = False  # a gear change out of Drive, or the driver's belt or door while stopped
    self.driver_off = False  # the driver turned the steering off with the LFA button

  @property
  def engaged(self) -> bool:
    return self.state is not LateralState.DISABLED

  def _safety_rejected(self, sm, CS, steering_alone: bool) -> bool:
    if not sm.updated['pandaStates']:
      return False
    if CS.copyTxRejected < self.copy_rejected_prev:
      self.tx_blocked_prev = None  # a new card process counts from 0 again: start over
      self.tx_blocked_over = 0
    self.copy_rejected_prev = CS.copyTxRejected
    # copyTxRejected also counts the late turn signal frames (SPAS1/SPAS2, steering.auto_blinker) panda drops by design
    blocked = sum(ps.safetyTxBlocked for ps in sm['pandaStates']) - CS.copyTxRejected
    over = (self.tx_blocked_prev is not None and steering_alone and self.output_prev and
            blocked - self.tx_blocked_prev >= TX_BLOCKED_LIMIT)
    self.tx_blocked_over = self.tx_blocked_over + 1 if over else 0
    rejected = self.tx_blocked_over >= TX_BLOCKED_INTERVALS
    self.tx_blocked_prev = blocked
    self.output_prev = steering_alone
    return rejected

  def update(self, CS, sm, events, enabled: bool) -> None:
    """Call once per selfdrived step after the state machine; adds the alert events."""
    if not self.available:
      return

    lfa_pressed = self.lfa_button and any(be.type == ButtonType.lkas and be.pressed for be in CS.buttonEvents)
    cruise_engaged = enabled and not self.enabled_prev
    self.enabled_prev = enabled

    dm = sm['driverMonitoringState']
    dm_terminal = not monitoring_is_disabled(sm) and (dm.lockout or dm.alertLevel == AlertLevel.three)
    park_or_reverse = CS.gearShifter in (GearShifter.park, GearShifter.reverse)
    rejected = self._safety_rejected(sm, CS, self.active and not enabled)
    system_fault = (has_event_type(events, ET.IMMEDIATE_DISABLE, DRIVER_CONDITION_EVENTS) or
                    has_event_type(events, ET.SOFT_DISABLE, DRIVER_CONDITION_EVENTS))
    # one pause for the gear change out of Drive (janpoo 11/28) and the driver's belt or door while stopped (janpoo 11/30),
    # with nothing else wrong at that moment
    other_fault = (dm_terminal or rejected or has_event_type(events, ET.IMMEDIATE_DISABLE, PAUSE_EVENTS) or
                   has_event_type(events, ET.SOFT_DISABLE, PAUSE_EVENTS))
    driver_condition = any(name in DRIVER_CONDITION_EVENTS for name in events.names)
    pause_only = not other_fault and (CS.gearShifter in GEAR_CHANGE_GEARS or (driver_condition and stopped(CS)))
    # the driver steering pauses it, except the nudge that confirms a lane change (see lane_change_nudge)
    driver_steering = CS.steeringPressed and not lane_change_nudge(CS, sm)

    # paused: steering waits, resumes by itself
    if self.engaged and pause_only and not lfa_pressed:
      self.paused = True
      self.active = False
      self.released_frames = 0 if driver_steering else min(self.released_frames + 1, DRIVER_RELEASE_FRAMES)
      self.owner_prev = self.engaged and not enabled
      return
    self.paused = False

    # steering now: always-on lateral, or engaged cruise unless the driver turned the steering off
    steering = self.engaged or (enabled and not self.driver_off)
    toggle_off = lfa_pressed and steering
    request = cruise_engaged or (lfa_pressed and not steering and not has_event_type(events, ET.NO_ENTRY))

    self.released_frames = 0 if driver_steering else min(self.released_frames + 1, DRIVER_RELEASE_FRAMES)
    was_engaged = self.engaged
    self.state = next_lateral_state(self.state, LateralInputs(
      mode_enabled=not toggle_off,
      engage_requested=request,
      lateral_permitted=not (park_or_reverse or dm_terminal),
      safety_disable=system_fault or rejected,
      driver_steering=driver_steering,
      driver_release_confirmed=self.released_frames >= DRIVER_RELEASE_FRAMES,
    ))
    self.active = self.state is LateralState.ACTIVE and not CS.regenBraking
    if toggle_off:
      self.driver_off = True
    elif self.engaged:
      self.driver_off = False  # on again: the LFA button or a new cruise engagement

    # alerts only matter while openpilot is not engaged, otherwise its own alerts apply
    owner = self.engaged and not enabled
    if owner and not self.owner_prev:
      events.add(EventName.alwaysLateralEngaged)
    elif was_engaged and not self.engaged and not enabled:
      events.add(EventName.alwaysLateralDisengaged if toggle_off else EventName.alwaysLateralUnavailable)
    elif enabled and toggle_off:
      events.add(EventName.alwaysLateralDisengaged)  # cruise keeps driving without steering
    elif enabled and lfa_pressed and self.engaged and not was_engaged:
      events.add(EventName.alwaysLateralEngaged)  # steering on again with cruise engaged
    self.owner_prev = owner
