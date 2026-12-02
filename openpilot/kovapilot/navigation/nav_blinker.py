"""KOVA automatic turn signal (steering.auto_blinker): 0 off, 1 navigation turns and forks, 2 that and lane changes.

1 (navigation turns and forks): when the carrot-compatible navigation app (WebSocket v2, kovaNavigation from navcamd)
guides a left or right turn, a fork or an exit (TMAP turn codes as carrot carrot_serv._update_tbt, TURN_TYPES), the turn
signal on that side comes on within TURN_START_DISTANCE_M of the guide point (janpoo 2026-11-30 10:27: 100 m) and goes off
once the wheel came back within TURN_DONE_ANGLE_DEG after turning that way (TURN_STEERED_ANGLE_DEG, carrot
blink_turn_journey) or TURNED_PAST_DISTANCE_M past the point (wheel distance since the last guide report). It comes on also
in the outermost lane (janpoo 10:57): the outermost-lane block (kovapilot/lateral/auto_lane_change.py) stops only an
automatic lane change, never this turn signal, and this turn signal never starts a lane change (driver_blinkers below).
2 (and lane changes): also while openpilot moves into the next lane (DesireHelper laneChangeStarting), off when that ends;
a lane change that did not start (outermost lane, blind spot, ...) gets no turn signal (carrot desire_helper: never in
preLaneChange).

Both only in Drive with openpilot steering (carControl.latActive), with the driver's stalk at rest and known
(carState.blinkerStalkFresh): touching the stalk, the other side's turn signal, a cruise cancel (the cancel button or
openpilot disengaging) or lost navigation stops it at once, and the same guide point does not light it again (the driver's
hand on the wheel does not: before a turn it is common, janpoo 2026-11-30 10:57 stop list). Only a lane change's turn signal
goes on through openpilot disengaging by the cruise MAIN off: that lane change is finished (auto_lane_change.py), so its turn
signal stays on until it ends (janpoo 2026-12-01 12:52). A turn signal does not start
while a lane change is pending or running (it would end the driver's lane change).

The car lights it from CarControl.kovaLeftTurnSignal / kovaRightTurnSignal on Hyundai CAN-FD camera-SCC cars with the
parking ECU's SPAS frames (CarParams.kovaSpasBlinker, opendbc car/hyundai/spas_blinker.py) once card set the panda flag
for the session (kovapilot/vehicle/auto_blinker.py); on other cars the setting is unavailable (gateway condition
blinkerOutput) and nothing is requested.

The lamp openpilot lights is not the driver's turn signal: DesireHelper and AutoLaneChange see driver_blinkers(), the lamp
without the side openpilot lights (and MASK_TAIL_S after, while the lamp still flashes), unless the driver touched the
stalk on that side, which hands the lamp back to the driver.
"""
from dataclasses import dataclass

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL

AUTO_BLINKER_KEY = "steering.auto_blinker"
MODE_OFF, MODE_TURN, MODE_LANE = 0, 1, 2
MODE_DEFAULT = MODE_OFF
LEFT, RIGHT = "left", "right"
# carrot _update_tbt: off ramps (slight left/right), forks, and left/right turns (xTurnInfo 1-4)
TURN_TYPES = {
  **dict.fromkeys((12, 16), LEFT), **dict.fromkeys((13, 19), RIGHT),  # turn left / sharp left, turn right / sharp right
  **dict.fromkeys((102, 105, 112, 115, 7, 44, 17, 75, 76, 118), LEFT),
  **dict.fromkeys((101, 104, 111, 114, 6, 43, 73, 74, 123, 124, 117), RIGHT),
}
NAVIGATION_TIMEOUT_NS = 2_000_000_000  # kovaNavigation comes every 0.2 s; older is lost navigation
MAX_GUIDANCE_DISTANCE_M = 5000
TURN_START_DISTANCE_M = 100.0  # janpoo 2026-11-30 10:27
TURNED_PAST_DISTANCE_M = 30.0  # carrot blink_turn_journey: the turn point + 30 m
TURN_STEERED_ANGLE_DEG = 30.0  # carrot blink_turn_journey: steered that way this far = turned
TURN_DONE_ANGLE_DEG = 20.0  # carrot: back within 20 degrees after turning
SAME_POINT_M = 50.0  # a guide point within this of the previous one is the same point (the guide distance jumps a little)
TURN_MAX_S = 300.0  # carrot blink_turn_journey
MASK_TAIL_S = 3.0  # the lamp may keep flashing after the request ends [unverified on the car]
SETTING_POLL_FRAMES = int(1.0 / DT_MDL)

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection
TurnSignal = log.KovaTurnSignal


def nav_blinker_output_supported(CP) -> bool:
  """Vehicles where openpilot can turn the turn signal on (opendbc spas_blinker.py, CarParams.kovaSpasBlinker)."""
  return bool(getattr(CP, "kovaSpasBlinker", False))


def read_auto_blinker(params) -> int:
  """Runtime reader: never raises, a missing or broken store means off."""
  try:
    from openpilot.kovapilot.config.kova_params import KovaParamsStore, ParamsKovaParamsBackend
    value = KovaParamsStore(ParamsKovaParamsBackend(params)).values()[AUTO_BLINKER_KEY]
    return value if type(value) is int and value in (MODE_OFF, MODE_TURN, MODE_LANE) else MODE_DEFAULT
  except Exception:
    return MODE_DEFAULT


@dataclass(frozen=True)
class Guidance:
  side: str  # LEFT or RIGHT
  distance_m: float
  turn_type: int


def navigation_live(navigation, received_ns: int, now_ns: int) -> bool:
  # received_ns is the message's logMonoTime: never later than now in modeld (a replay may order it a few ms after)
  try:
    return (str(navigation.source) == "kovaNaviV2" and not navigation.offRoute and received_ns > 0 and
            now_ns - received_ns <= NAVIGATION_TIMEOUT_NS)
  except (AttributeError, TypeError):
    return False


def guidance_from_navigation(navigation) -> Guidance | None:
  """Turn, fork or exit guidance from kovaNavigation (the current guide distance there follows wheel distance between
  reports); None for anything else."""
  try:
    if str(navigation.source) != "kovaNaviV2" or navigation.offRoute or not navigation.current.valid:
      return None
    turn_type = int(navigation.current.turnType)
    side = TURN_TYPES.get(turn_type)
    distance = float(navigation.current.distanceM)
  except (AttributeError, TypeError, ValueError):
    return None
  if side is None or not 0 <= distance <= MAX_GUIDANCE_DISTANCE_M:
    return None
  return Guidance(side, distance, turn_type)


def nav_lane(navigation, received_ns: int, now_ns: int) -> tuple[int, int] | None:
  """(lane count, current lane, 1 the leftmost) while navcamd reports fresh lane info (kova_navi_v2 LANE_TIMEOUT_NS and
  the message itself within NAVIGATION_TIMEOUT_NS); None otherwise."""
  try:
    if not navigation_live(navigation, received_ns, now_ns) or not navigation.laneValid:
      return None
    count, current = int(navigation.laneCount), int(navigation.currentLane)
  except (AttributeError, TypeError, ValueError):
    return None
  return (count, current) if 1 <= current <= count else None


def nav_edge(lane, direction) -> bool:
  """The navigation lane says there is no lane on that side: the leftmost lane going left, the rightmost going right."""
  if lane is None:
    return False
  count, current = lane
  return (direction == LaneChangeDirection.left and current == 1) or (direction == LaneChangeDirection.right and current == count)


def _signal(side) -> int:
  return TurnSignal.left if side == LEFT else TurnSignal.right if side == RIGHT else TurnSignal.none


class _DriverBlinkerState:
  """carState with the lamp openpilot lights taken out (attribute access forwards to carState)."""

  def __init__(self, CS, left: bool, right: bool):
    self._cs = CS
    self.leftBlinker = left
    self.rightBlinker = right

  def __getattr__(self, name):
    return getattr(self._cs, name)


class NavBlinker:
  """Which turn signal openpilot lights. update() once per model frame after DesireHelper.update(); driver_blinkers()
  before it."""

  def __init__(self, CP, params=None, mode: int | None = None):
    self.supported = nav_blinker_output_supported(CP)
    self.params = params
    self.fixed = mode
    self.mode = mode if mode is not None else (read_auto_blinker(params) if params is not None else MODE_DEFAULT)
    self.poll_frame = 0
    self.odo = 0.0  # m of wheel distance since start
    self.side: str | None = None  # the side lit now
    self.reason = ""  # 'turn' or 'lane' while lit
    self.mask_side: str | None = None  # the side whose lamp is openpilot's (lit now or MASK_TAIL_S after)
    self.mask_frames = 0
    self.driver_took = False  # the driver touched the stalk on the masked side: the lamp is the driver's
    self.enabled_prev = False
    # the turn journey
    self.turn_side: str | None = None
    self.turn_point = 0.0  # odo at the guide point
    self.turn_frames = 0
    self.turned = False
    self.done_side: str | None = None  # the last guide point lit (or stopped): not again
    self.done_point = 0.0
    self.lane_stopped = False  # the driver stopped the turn signal of this lane change
    self.stop_reason = ""  # why the last turn signal for a guide point went off
    self.wait_reason = ""  # why a guide point within TURN_START_DISTANCE_M is not lit now ('' lit or none)

  # ---- the setting
  def poll_setting(self) -> None:
    if self.fixed is not None or self.params is None:
      return
    self.poll_frame += 1
    if self.poll_frame >= SETTING_POLL_FRAMES:
      self.poll_frame = 0
      self.mode = read_auto_blinker(self.params)

  # ---- the lamp seen by DesireHelper and AutoLaneChange
  def driver_blinkers(self, CS):
    """carState with openpilot's lamp taken out; carState itself when openpilot lights nothing."""
    side = self.mask_side
    if side is None:
      return CS
    stalk = CS.leftBlinkerStalk if side == LEFT else CS.rightBlinkerStalk
    if stalk or self.driver_took:
      self.driver_took = True
      return CS
    left = bool(CS.leftBlinker) and side != LEFT
    right = bool(CS.rightBlinker) and side != RIGHT
    return _DriverBlinkerState(CS, left, right)

  # ---- one model frame
  def update(self, sm, now_ns: int, lane_change_state, lane_change_direction) -> int:
    """The turn signal to light now (log.KovaTurnSignal)."""
    self.poll_setting()
    CS = sm["carState"]
    CC = sm["carControl"]
    self.odo += max(float(CS.vEgo), 0.0) * DT_MDL
    try:
      navigation, nav_ns = sm["kovaNavigation"], sm.logMonoTime["kovaNavigation"]
    except (KeyError, AttributeError):
      navigation, nav_ns = None, 0
    live = navigation is not None and navigation_live(navigation, nav_ns, now_ns)

    enabled = bool(CC.enabled)
    disengaged = self.enabled_prev and not enabled
    cancel_pressed = any(be.type == "cancel" and be.pressed for be in CS.buttonEvents)
    cancelled = disengaged or cancel_pressed
    self.enabled_prev = enabled
    stalk = bool(CS.leftBlinkerStalk) or bool(CS.rightBlinkerStalk)
    # why nothing may be lit now ('' = allowed)
    blocked = ("unsupported" if not self.supported else "off" if self.mode < MODE_TURN else
               "lat_off" if not CC.latActive else "gear" if str(CS.gearShifter) != "drive" else
               "stalk_unknown" if not CS.blinkerStalkFresh else "stalk" if stalk else "cancel" if cancelled else "")
    # The cruise MAIN off during a lane change (janpoo 12/01 12:52): the lane change is finished (AutoLaneChange.abort_reason,
    # decision 12/01 00:52 2 A) and its turn signal stays on until it ends, then goes off; no new lane change starts with the
    # MAIN off (AutoLaneChange.lane_change_disabled). Only the disengagement by the MAIN off: the cancel button, a disengagement
    # with the MAIN on and the navigation turn signal stop as before.
    main_off_disengage = blocked == "cancel" and not cancel_pressed and not CS.cruiseState.available
    lane_blocked = "" if main_off_disengage else blocked

    side = self._turn(CS, navigation if live else None, blocked, lane_change_state)
    reason = "turn" if side is not None else ""
    if side is None:
      side = self._lane(CS, lane_blocked == "" and self.mode >= MODE_LANE, lane_change_state, lane_change_direction)
      reason = "lane" if side is not None else ""
    self.side, self.reason = side, reason

    # the lamp of this side is openpilot's while lit and MASK_TAIL_S after
    if side is not None:
      if side != self.mask_side:
        self.driver_took = False
      self.mask_side, self.mask_frames = side, 0
    elif self.mask_side is not None:
      self.mask_frames += 1
      lamp = CS.leftBlinker if self.mask_side == LEFT else CS.rightBlinker
      if self.mask_frames * DT_MDL >= MASK_TAIL_S or (not lamp and self.mask_frames * DT_MDL >= 1.0):
        self.mask_side, self.mask_frames, self.driver_took = None, 0, False
    return _signal(side)

  def _opposite(self, CS, side) -> str:
    """'opposite_lamp' while the other side's lamp is on, '' otherwise."""
    lamp = CS.rightBlinker if side == LEFT else CS.leftBlinker
    return "opposite_lamp" if lamp else ""

  def _stop_turn(self, why: str) -> None:
    self.done_side, self.done_point = self.turn_side, self.turn_point
    self.turn_side, self.turned, self.turn_frames = None, False, 0
    self.stop_reason = why

  def _turn(self, CS, navigation, blocked: str, lane_change_state) -> str | None:
    guidance = guidance_from_navigation(navigation) if navigation is not None else None
    if self.turn_side is not None:
      # the same guide point: follow its distance; another one (or none) leaves the point where it was
      if guidance is not None and guidance.side == self.turn_side and guidance.distance_m > 0.0:
        point = self.odo + guidance.distance_m
        if abs(point - self.turn_point) < SAME_POINT_M:
          self.turn_point = point
      self.turn_frames += 1
      angle = float(CS.steeringAngleDeg) * (1.0 if self.turn_side == LEFT else -1.0)  # left positive
      if angle >= TURN_STEERED_ANGLE_DEG:
        self.turned = True
      why = (blocked or ("nav_lost" if navigation is None else "") or self._opposite(CS, self.turn_side) or
             ("turned" if self.turned and abs(float(CS.steeringAngleDeg)) < TURN_DONE_ANGLE_DEG else "") or
             ("passed" if self.odo - self.turn_point >= TURNED_PAST_DISTANCE_M else "") or
             ("time" if self.turn_frames * DT_MDL > TURN_MAX_S else ""))
      if why:
        self._stop_turn(why)
        return None
      return self.turn_side
    self.wait_reason = ""
    if guidance is None or not 0.0 < guidance.distance_m <= TURN_START_DISTANCE_M:
      return None
    point = self.odo + guidance.distance_m
    if guidance.side == self.done_side and abs(point - self.done_point) < SAME_POINT_M:
      return None  # this guide point was lit or stopped already
    self.wait_reason = (blocked or ("lane_change" if lane_change_state != LaneChangeState.off else "") or
                        self._opposite(CS, guidance.side))
    if self.wait_reason:
      return None
    self.turn_side, self.turn_point, self.turned, self.turn_frames = guidance.side, point, False, 0
    return self.turn_side

  def _lane(self, CS, allowed: bool, lane_change_state, lane_change_direction) -> str | None:
    if lane_change_state != LaneChangeState.laneChangeStarting or lane_change_direction == LaneChangeDirection.none:
      self.lane_stopped = False
      return None
    side = LEFT if lane_change_direction == LaneChangeDirection.left else RIGHT
    if self.lane_stopped:
      return None
    if not allowed or (CS.rightBlinker if side == LEFT else CS.leftBlinker):
      # stopped for this lane change, also when allowed again later in it
      self.lane_stopped = self.side == side and self.reason == "lane"
      return None
    return side
