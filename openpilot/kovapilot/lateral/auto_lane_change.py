"""KOVA lane change mode (steering.lane_change_mode): 0 off, 1 on steering input (nudge), 2 automatic.

0 (off): openpilot does not change lanes: a turn signal does not start the stock lane change, the car
keeps its lane and the driver changes lanes by hand.

1 (on steering input) and 2 (automatic) start a lane change only when the side lane is clear by every side-lane source
(side_lane_clear): the car blind-spot monitor is present, its frame is fresh and that side has been clear for
BLINDSPOT_CLEAR_TIME (BLINDSPOT_CLEAR_TIME_NO_RADAR without radar data), the model has seen a lane there for
SIDE_LANE_HOLD, and on cars whose radar is used
(CarParams.radarUnavailable False) the radar has seen no object in that lane near or closing (RadarTrackSource) for
RADAR_CLEAR_TIME. 1 starts when the driver nudges the wheel that way, as stock openpilot. 2 also starts without the nudge
a start delay after the driver turns on one blinker (by driving personality, kovapilot/config/personality_weights.py
LANE_CHANGE_START_DELAY_S: 0.7 / 1.0 / 1.3 / 1.5 s for distance levels 1-4, standard 1.0 s; the side-lane checks do not
follow the personality) when

  * openpilot is engaged (cruise; not always-on steering alone),
  * the speed is at least AUTO_LANE_CHANGE_MIN_SPEED,
  * the side lane is clear (above),
  * the navigation app does not report the leftmost lane going left or the rightmost lane going right (kovaNavigation
    laneCount / currentLane within 2 s, nav_blinker.nav_edge; janpoo 2026-11-30 10:46: a camera or navigation outermost
    lane blocks, the camera through the model lane check above; without lane info only the camera and radar decide;
    selfdrived shows 'Outermost Lane'; the nudge and the driver's own lane change are not changed),
  * driver monitoring is off, or on and not warning,
  * the driver has not braked or steered the other way since the blinker came on, and this blinker has not already
    started an automatic lane change (one automatic lane change per blinker).

Vehicles without a blind-spot monitor keep the stock nudge in 1 and 2 (a radar object still blocks it, below). Before the
car has crossed into the new lane, a blind-spot warning or a radar object on the target side, braking, steering the other
way, disengaging or a stale blind-spot frame cancels an automatic lane change and steers back to the centre of the original
lane (return_curvature); once it has crossed, the lane change is left to finish in the new lane. A lane change the driver
started with the nudge (1 and 2, cars with a blind-spot monitor) is watched the same way after it starts (janpoo
2026-11-29 19:50, safety decision): before crossing, a blind-spot warning, a radar object or a rear cell car on the target
side, or the driver steering the other way, cancels it and steers back; braking, a stale blind-spot frame and driving
without cruise do not (the driver drives it). The driver wins (driver_pushes): while the driver keeps steering towards the
target side (steeringPressed with the torque that way, DRIVER_PUSH_HOLD_TIME across a short release) a side car does not
cancel either lane change, and a return to the original lane ends when the driver steers back towards the target side, so
openpilot never pulls against the driver (2026-11-28 IONIQ 9 drive 0000079f segment 58: the driver kept pushing through a
blind-spot warning that came on during the change and finished it). Before 2026-11-29 the nudge lane change was not
watched after it started, as in stock openpilot, carrot and sunnypilot.

A radar object blocks the nudge exactly as a blind-spot warning does in stock openpilot (DesireHelper stays in
preLaneChange, selfdrived shows the stock laneChangeBlocked alert through modelV2.meta.kovaLaneChangeBlocked) on every car
whose radar is used. An object standing still (RADAR_STATIONARY_SPEED: guard rails, tunnel walls, parked cars) blocks only
while it is within RADAR_NEAR_DIST of the front bumper; moving objects also while closing in. Cars without radar tracks, or
with stale or faulted radar data, use the other sources only. The front radar sees the side lane ahead of and beside the
front of the car only; behind it is the blind-spot monitor. A side-lane track the radar loses while it is near has moved
beside the car, between the radar and the blind-spot monitor: the side stays occupied until the blind-spot warning on that
side comes on or for the time it needs to fall behind (RADAR_LOST_*, 2026-11-29 IONIQ 9 drive 000007ab segment 18).

On cars that send the stock camera's surrounding-vehicle cells (carState.sideCells, Hyundai CAN-FD CCNC_0x162, flag
CANFD_SIDE_CELLS) the rear cell of the target side also blocks like a blind-spot warning (RearCellSource): a car in it
within REAR_CELL_NEAR_DIST at any speed, or closing in to REAR_CELL_CLOSE_DIST within REAR_CELL_HORIZON at the closing
speed from the cell distance, for REAR_CELL_HOLD_FRAMES, and stays occupied REAR_CELL_KEEP_TIME after that, also while
the cells stop being trusted (the stock HDA icon flickers 0/3 every few tenths of a second, 2026-11-29 drive 000007ab).
The cells are trusted only while the stock HDA is on (CCNC_0x161 HDA_ICON >= 1) and both frames are fresh (0.2 s): with
the stock HDA off the camera leaves them empty even with a car there (IONIQ 9 rlogs 2026-11-28; comma rlogs 000007aa~
000007af 2026-11-29: on roads the car navigation reports as LINK_CLASS 0 / 2 / 5 the HDA icon was off in 99.5% or more
of the frames and the rear cells empty in every frame, 33,249 side frames of them with the blind-spot warning on; on
LINK_CLASS 1 a warning frame had the cell filled in 99.6% left / 98.7% right). On other roads the camera turns its HDA on
only for the highway copy of the road class (steering.stock_hda_road_override, setting off on every recorded drive): its
cells then block like on a highway (a block is the safe side) but are not known to be complete there, so the lane change
speed does not raise for them (side_cells_on_stock_highway).
An empty cell never counts as a clear side, the front cells are not used, and fast cars from behind stay with the
blind-spot monitor. Untrusted or missing cells change no decision (janpoo 2026-11-28 23:35, 11-29 01:07).
"""
from collections import deque
from dataclasses import dataclass

import numpy as np

from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.config.personality_weights import LANE_CHANGE_START_DELAY_S, personality_value
from openpilot.kovapilot.navigation.nav_blinker import nav_edge, nav_lane

LANE_CHANGE_MODE_KEY = "steering.lane_change_mode"
MODE_OFF, MODE_NUDGE, MODE_AUTO = 0, 1, 2
MODE_DEFAULT = MODE_NUDGE  # the catalog default, also when the store cannot be read
AutoState = log.KovaAutoLaneChange
LaneChangeDirection = log.LaneChangeDirection
LaneChangeState = log.LaneChangeState
DmDisableReason = log.DriverMonitoringState.DisableReason

AUTO_LANE_CHANGE_MIN_SPEED = 30 * CV.KPH_TO_MS  # one constant, to be tuned after car tests
# s the blind spot must have been clear. 1.0 s until 2026-11-29; 2.0 s as carrot (desire_helper update_obstacles
# bsd_hold_sec=2.0, carrot-wip befd9965) by the janpoo 2026-11-29 19:50 safety decision
BLINDSPOT_CLEAR_TIME = 2.0
# without radar data (CarParams.radarUnavailable, or stale or faulted radar tracks) nothing sees a car that has just left
# the blind spot ahead of the mirror; the same 2.0 s since BLINDSPOT_CLEAR_TIME is 2.0 s
BLINDSPOT_CLEAR_TIME_NO_RADAR = 2.0  # s
# The driver keeps steering towards the lane change side: steeringPressed with that torque sign within this time (bridges
# a short release of the steering-pressed flag while the driver holds the wheel)
DRIVER_PUSH_HOLD_TIME = 0.2  # s
SIDE_LANE_MIN_WIDTH = 2.5  # m from the current lane line to the next line and to the road edge
SIDE_LANE_HOLD = 0.2  # s
SIDE_LANE_LOOKAHEAD = 1.0  # s ahead
SIDE_EDGE_LOOKAHEAD = 2.0  # s ahead, road edge only
SETTING_POLL_FRAMES = int(1.0 / DT_MDL)

# Side-lane radar objects (radarTracks). Values from the 2026-11-28 IONIQ 9 drive 0000079f (front radar group 3): of the
# 14 lane changes the driver made, the tightest side-lane objects were 3.5 m ahead moving away at 2.6 m/s and 10 m ahead
# closing at 2.0 m/s; cars beside the front of the car (0-2 m) and slow traffic closing at 7-11 m/s were blocked.
RADAR_TO_CAMERA = 1.52  # m, the radar is ahead of the model frame origin (selfdrive/controls/radard.py)
RADAR_LANE_MIN = 0.5  # m: the object centre is at least this far past the current lane line towards that side
RADAR_LANE_EXTRA = 1.0  # m: and at most the current lane width plus this past the line
RADAR_LANE_WIDTH_MIN, RADAR_LANE_WIDTH_MAX = 2.5, 4.5  # m, clip of the current lane width used for the side lane
RADAR_NEAR_DIST = 3.0  # m from the front bumper to the object rear (0 = beside the car)
RADAR_HORIZON = 3.0  # s: blocks when nearer than RADAR_NEAR_DIST now or, at its relative speed, within this time
RADAR_HOLD_FRAMES = 3  # model frames (0.15 s) one track must keep blocking before it counts
RADAR_CLEAR_TIME = 1.0  # s the side must have been clear of radar objects before a start, as the blind spot
# A side-lane object standing still (speed over the ground |vEgo + vRel| below this) blocks only within RADAR_NEAR_DIST,
# not for closing in within RADAR_HORIZON: at 100 km/h that reaches 86 m ahead, guard rails, tunnel walls and parked cars
# included. 2026-11-28 IONIQ 9 drives (108 worker rlogs, side-lane tracks seen 10 frames or more): the track medians of
# |vEgo + vRel| reach 1.8 m/s on the impossible negative side (going backwards), so objects that stand still read up
# to about 2 m/s; these drives stay below 80 km/h.
RADAR_STATIONARY_SPEED = 2.0  # m/s
# A side-lane track lost while near. 2026-11-29 IONIQ 9 drive 000007ab segment 18 (83 km/h): a car 3.5 m/s slower in the
# left lane came to dRel 0.0 m and the radar lost it at 1115.63 s; the car blind-spot warning came on only at 1116.57 s and
# the automatic lane change started at 1116.58 s, the radar side having been clear for 1.0 s. The lost track keeps the
# side occupied until the blind-spot warning on that side comes on (it takes over) or for the time it needs to fall
# RADAR_LOST_PASS_DIST behind at its last relative speed, at least RADAR_LOST_KEEP_MIN unless it stood still.
RADAR_LOST_NEAR_DIST = 10.0  # m dRel at which a lost track has moved beside the car, not away
RADAR_LOST_SEEN_FRAMES = RADAR_HOLD_FRAMES  # model frames in a row in the side lane before a loss counts (not one-frame ghosts)
RADAR_LOST_PASS_DIST = 15.0  # m: the car length, its length and a margin
RADAR_LOST_KEEP_MIN, RADAR_LOST_KEEP_MAX = 2.0, 8.0  # s

# Going back to the original lane
# Stock rear cells (RearCellSource). The rear cell has no speed and its distance ends at 25.0 m; the closing speed is the
# distance change over REAR_CELL_RATE_FRAMES with the cell detected in every frame (0.5 s, so 0.65 s with the hold).
# Thresholds from the IONIQ 9 replay of 108 segments (vault 2026-11-28-CORNER-RADAR-PLAN G): 3 m, 3 s, 0.15 s; the near
# distance raised to 10 m and the 1 s keep on 2026-11-29 (vault 2026-11-29-LANE-CHANGE-SAFETY).
REAR_CELL_HDA_MIN = 1  # CCNC_0x161 HDA_ICON: 0 = stock HDA off, the cells are not filled
NAV_LINK_CLASS_HIGHWAY = 1  # NAV_0x4A3 LINK_CLASS of a controlled-access road (opendbc stock_hda_road.py)
# 2026-11-29 drive 000007ab segment 18: the car beside was in the left rear cell at 0.0-4.1 m, falling back at 2.5 m/s,
# when the automatic lane change started; 3 m did not block it. A car this near in the rear cell blocks whatever its speed
# (carrot blocks a rear corner object nearer than 7 m the same way; 10 m is 0.45 s at 80 km/h).
REAR_CELL_NEAR_DIST = 10.0  # m as the stock camera reports it
REAR_CELL_CLOSE_DIST = 3.0  # m a closing car must not reach within REAR_CELL_HORIZON
REAR_CELL_KEEP_TIME = 1.0  # s the side stays occupied after the rear cell stops blocking or stops being trusted
REAR_CELL_HORIZON = 3.0  # s
REAR_CELL_HOLD_FRAMES = 3  # model frames (0.15 s)
REAR_CELL_RATE_FRAMES = 10  # model frames (0.5 s)
CROSSED_JUMP = 1.5  # m: the current-lane centre jumps by about a lane width when the model relabels the lines
CROSSED_OFFSET = 0.5  # m past the line towards the target lane
RETURN_LOOKAHEAD_TIME = 1.2  # s
RETURN_LOOKAHEAD_MIN, RETURN_LOOKAHEAD_MAX = 12.0, 40.0  # m
RETURN_MAX_LAT_ACCEL = 2.0  # m/s^2, below the controls' own limit
RETURN_DONE_OFFSET = 0.3  # m from the lane centre
RETURN_DONE_TIME = 1.0  # s
RETURN_DONE_PROB = 0.02  # model lane change probability, as DesireHelper
RETURN_TIME_MAX = 10.0  # s


def auto_lane_change_supported(CP) -> bool:
  """Vehicles whose blind-spot monitor is read by the car port (Hyundai, Kia, Genesis with HAS_BSM)."""
  if CP.brand != "hyundai" or CP.passive or CP.dashcamOnly or CP.notCar:
    return False
  from opendbc.car.hyundai.values import HyundaiFlags
  return bool(CP.flags & HyundaiFlags.HAS_BSM)


def read_lane_change_mode(params) -> int:
  """Display and runtime reader: never raises, a missing or broken store means MODE_DEFAULT."""
  try:
    from openpilot.kovapilot.config.kova_params import KovaParamsStore, ParamsKovaParamsBackend
    value = KovaParamsStore(ParamsKovaParamsBackend(params)).values()[LANE_CHANGE_MODE_KEY]
    return value if type(value) is int and value in (MODE_OFF, MODE_NUDGE, MODE_AUTO) else MODE_DEFAULT
  except Exception:
    return MODE_DEFAULT


def current_personality(sm):
  """selfdriveState.personality once selfdrived has published it; None (standard) before that or without it."""
  seen = getattr(sm, "seen", None)
  try:
    if seen is not None and not seen["selfdriveState"]:
      return None
    return sm["selfdriveState"].personality
  except KeyError:
    return None


def _side(direction) -> int:
  return 0 if direction == LaneChangeDirection.left else 1


@dataclass(frozen=True)
class SideReport:
  """What one side-lane source says about one side. available False: the source has no current data (ignored,
  except that the blind-spot monitor is required). occupied True: it blocks a lane change to that side."""
  source: str
  available: bool
  occupied: bool = False
  ready: bool = True  # available and clear long enough to start


class BlindSpotSource:
  name = "blindspot"

  def __init__(self, supported: bool):
    self.supported = supported
    self.clear_frames = [0, 0]
    self.clear_time = BLINDSPOT_CLEAR_TIME  # AutoLaneChange sets it from the radar (blindspot_clear_time)

  def update(self, CS) -> None:
    fresh = self.supported and CS.blindspotFresh
    for i, occupied in enumerate((CS.leftBlindspot, CS.rightBlindspot)):
      self.clear_frames[i] = self.clear_frames[i] + 1 if fresh and not occupied else 0

  def report(self, CS, side: int) -> SideReport:
    if not (self.supported and CS.blindspotFresh):
      return SideReport(self.name, False)
    occupied = (CS.leftBlindspot, CS.rightBlindspot)[side]
    return SideReport(self.name, True, occupied, not occupied and self.clear_frames[side] * DT_MDL >= self.clear_time)


def blindspot_clear_time(radar_available: bool) -> float:
  """How long the blind spot must have been clear: BLINDSPOT_CLEAR_TIME with radar data, BLINDSPOT_CLEAR_TIME_NO_RADAR
  without (no radar tracks, or stale or faulted). Runs at the same time as the start delay after the turn signal."""
  return BLINDSPOT_CLEAR_TIME if radar_available else BLINDSPOT_CLEAR_TIME_NO_RADAR


def side_lane_width(model, side: int, v_ego: float) -> tuple[float, float, float]:
  """(lane width, road edge distance, road edge distance farther ahead) in m on that side from the current lane line:
  the lane width is the distance to the next lane line or the road edge, whichever is nearer, SIDE_LANE_LOOKAHEAD
  ahead; the far edge distance is SIDE_EDGE_LOOKAHEAD ahead (carrot lane_math.calculate_lane_width). modelV2
  lateral positions grow to the right."""
  lines, edges = model.laneLines, model.roadEdges
  if len(lines) < 4 or len(edges) < 2:
    return 0.0, 0.0, 0.0
  inner, outer, edge = (lines[1], lines[0], edges[0]) if side == 0 else (lines[2], lines[3], edges[1])
  if len(inner.x) == 0 or len(outer.x) == 0 or len(edge.x) == 0:
    return 0.0, 0.0, 0.0
  x = max(v_ego * SIDE_LANE_LOOKAHEAD, 5.0)
  y_inner = float(np.interp(x, inner.x, inner.y))
  to_edge = abs(y_inner - float(np.interp(x, edge.x, edge.y)))
  width = min(abs(y_inner - float(np.interp(x, outer.x, outer.y))), to_edge)
  x_far = max(v_ego * SIDE_EDGE_LOOKAHEAD, 10.0)
  to_edge_far = abs(float(np.interp(x_far, inner.x, inner.y)) - float(np.interp(x_far, edge.x, edge.y)))
  return width, to_edge, to_edge_far


def side_lane_seen(model, side: int, v_ego: float) -> bool:
  """A lane wide enough to the next line and the edge, or a road edge far enough now and farther ahead (carrot
  side_state lane_available / edge_available). The outer line probability is not used: on the 2026-11-27 IONIQ 9
  drive it was 0.02-0.28 at 6 of 7 turn signals the driver used for lane changes."""
  width, to_edge, to_edge_far = side_lane_width(model, side, v_ego)
  return width > SIDE_LANE_MIN_WIDTH or (to_edge > SIDE_LANE_MIN_WIDTH and to_edge_far > SIDE_LANE_MIN_WIDTH)


class ModelLaneSource:
  name = "model_lane"

  def __init__(self):
    self.seen_frames = [0, 0]

  def update(self, model, v_ego: float) -> None:
    for side in (0, 1):
      self.seen_frames[side] = self.seen_frames[side] + 1 if side_lane_seen(model, side, v_ego) else 0

  def report(self, CS, side: int) -> SideReport:
    seen = self.seen_frames[side] * DT_MDL >= SIDE_LANE_HOLD
    return SideReport(self.name, True, False, seen)


def radar_points(sm):
  """radarTracks points when they are current and the radar reports no error; None otherwise."""
  try:
    tracks = sm["radarTracks"]
  except KeyError:
    return None
  alive = getattr(sm, "alive", None)
  if alive is not None and not alive.get("radarTracks", False):
    return None
  errors = tracks.errors
  if errors.canError or errors.radarFault or errors.wrongConfig or errors.radarUnavailableTemporary:
    return None
  return tracks.points


def side_radar_objects(points, model, side: int) -> list[tuple[int, float, float, float]]:
  """(trackId, dRel, vRel, lateral) of the points in the lane on that side of the current lane at their distance;
  lateral is m past the current lane line towards that side. Radar yRel grows to the left, modelV2 y to the right."""
  lines = model.laneLines
  if len(lines) < 4 or len(lines[1].x) == 0 or len(lines[2].x) == 0:
    return []
  towards = -1.0 if side == 0 else 1.0
  objects = []
  for point in points:
    x = point.dRel + RADAR_TO_CAMERA
    left, right = float(np.interp(x, lines[1].x, lines[1].y)), float(np.interp(x, lines[2].x, lines[2].y))
    width = float(np.clip(abs(right - left), RADAR_LANE_WIDTH_MIN, RADAR_LANE_WIDTH_MAX))
    lateral = towards * (-point.yRel - (left if side == 0 else right))
    if RADAR_LANE_MIN <= lateral <= width + RADAR_LANE_EXTRA:
      objects.append((point.trackId, point.dRel, point.vRel, lateral))
  return objects


def radar_object_stationary(v_rel: float, v_ego: float) -> bool:
  """The object speed over the ground (vEgo + vRel) is below RADAR_STATIONARY_SPEED."""
  return abs(v_ego + v_rel) < RADAR_STATIONARY_SPEED


def radar_object_blocks(d_rel: float, v_rel: float, v_ego: float | None = None) -> bool:
  """Nearer than RADAR_NEAR_DIST now, or, unless it stands still (radar_object_stationary), at this relative speed
  within RADAR_HORIZON (time to RADAR_NEAR_DIST). Without v_ego every object counts as moving."""
  if d_rel < RADAR_NEAR_DIST:
    return True
  if v_ego is not None and radar_object_stationary(v_rel, v_ego):
    return False
  return v_rel < 0.0 and d_rel + v_rel * RADAR_HORIZON < RADAR_NEAR_DIST


def _v_ego(sm) -> float | None:
  try:
    return float(sm["carState"].vEgo)
  except (KeyError, AttributeError, TypeError, ValueError):
    return None


def _blindspot_on(sm) -> tuple[bool, bool]:
  """(left, right) car blind-spot warnings in a fresh frame; (False, False) without them."""
  try:
    CS = sm["carState"]
    fresh = bool(getattr(CS, "blindspotFresh", False))
    return bool(CS.leftBlindspot) and fresh, bool(CS.rightBlindspot) and fresh
  except (KeyError, AttributeError, TypeError, ValueError):
    return False, False


def radar_lost_keep(v_rel: float, v_ego: float | None) -> float:
  """s a side-lane track lost near keeps the side occupied: the time to fall RADAR_LOST_PASS_DIST behind at v_rel, within
  RADAR_LOST_KEEP_MIN (not for objects standing still) and RADAR_LOST_KEEP_MAX; RADAR_LOST_KEEP_MIN for a track that was
  moving ahead (v_rel > 0: it does not fall back beside the car, the radar dropped it)."""
  if v_rel > 0.0:
    return RADAR_LOST_KEEP_MIN
  keep = RADAR_LOST_PASS_DIST / max(-v_rel, RADAR_LOST_PASS_DIST / RADAR_LOST_KEEP_MAX)
  if v_ego is None or not radar_object_stationary(v_rel, v_ego):
    keep = max(keep, RADAR_LOST_KEEP_MIN)
  return min(keep, RADAR_LOST_KEEP_MAX)


class RadarTrackSource:
  """Side-lane objects from the car radar (radarTracks) on cars whose radar is used. A side is occupied while one track
  in that lane has been near or closing (radar_object_blocks; near only when it stands still) for RADAR_HOLD_FRAMES;
  ready once it has been clear for
  RADAR_CLEAR_TIME. Without radar, or with stale or faulted radar data, it has no data and changes no decision."""
  name = "radar_tracks"

  def __init__(self, has_radar: bool = False):
    self.has_radar = has_radar
    self.available = False
    self.hold: list[dict[int, int]] = [{}, {}]  # trackId -> model frames it has blocked in a row
    self.seen: list[dict[int, tuple[float, float, int]]] = [{}, {}]  # trackId -> (dRel, vRel, frames in a row) last frame
    self.lost_frames = [0, 0]  # model frames the side stays occupied for a track lost near (radar_lost_keep)
    self.prev_blindspot = [False, False]
    self.occupied = [False, False]
    self.clear_frames = [0, 0]

  def update(self, sm, model=None) -> None:
    points = radar_points(sm) if self.has_radar and model is not None else None
    self.available = points is not None
    v_ego = _v_ego(sm)
    blindspot = _blindspot_on(sm)
    for side in (0, 1):
      hold, seen = {}, {}
      if points is not None:
        for track_id, d_rel, v_rel, _ in side_radar_objects(points, model, side):
          seen[track_id] = (d_rel, v_rel, self.seen[side].get(track_id, (0.0, 0.0, 0))[2] + 1)
          if radar_object_blocks(d_rel, v_rel, v_ego):
            hold[track_id] = self.hold[side].get(track_id, 0) + 1
      # a near track gone this frame (also when the radar data stops) has moved beside the car
      for track_id, (d_rel, v_rel, frames) in self.seen[side].items():
        if track_id not in seen and d_rel < RADAR_LOST_NEAR_DIST and frames >= RADAR_LOST_SEEN_FRAMES:
          self.lost_frames[side] = max(self.lost_frames[side], round(radar_lost_keep(v_rel, v_ego) / DT_MDL))
      if blindspot[side] and not self.prev_blindspot[side]:
        self.lost_frames[side] = 0  # the blind-spot warning has it now and keeps blocking while it is on
      self.prev_blindspot[side] = blindspot[side]
      self.seen[side] = seen
      self.hold[side] = hold
      lost = self.lost_frames[side] > 0
      self.lost_frames[side] = max(self.lost_frames[side] - 1, 0)
      self.occupied[side] = lost or any(frames >= RADAR_HOLD_FRAMES for frames in hold.values())
      self.clear_frames[side] = self.clear_frames[side] + 1 if self.available and not self.occupied[side] else 0

  def report(self, CS, side: int) -> SideReport:
    occupied = self.occupied[side]
    if not self.available:
      # no radar data: only a track lost near just before still counts
      return SideReport(self.name, True, True, False) if occupied else SideReport(self.name, False)
    return SideReport(self.name, True, occupied, not occupied and self.clear_frames[side] * DT_MDL >= RADAR_CLEAR_TIME)


def side_cells_trusted(CS) -> bool:
  """carState.sideCells can be used: the car sends them, both frames are fresh and the stock HDA is on."""
  cells = getattr(CS, "sideCells", None)
  if cells is None:
    return False
  try:
    return bool(cells.available) and bool(cells.fresh) and int(cells.hdaIcon) >= REAR_CELL_HDA_MIN
  except (AttributeError, TypeError, ValueError):
    return False


def side_cells_on_stock_highway(CS) -> bool:
  """The car's own navigation reports a controlled-access road (carState.sideCells.navLinkClass 1, a frame within 1 s): there
  the camera fills the cells by itself and they matched the blind-spot monitor (comma rlogs 2026-11-29). False on other
  roads (also with the highway copy to the camera), without the road class and on logs before the field."""
  cells = getattr(CS, "sideCells", None)
  try:
    return bool(getattr(cells, "navValid", False)) and int(getattr(cells, "navLinkClass", 0)) == NAV_LINK_CLASS_HIGHWAY
  except (AttributeError, TypeError, ValueError):
    return False


def rear_cell(CS, side: int):
  """The stock rear cell on that side (0 left, 1 right)."""
  cells = CS.sideCells
  return cells.leftRear if side == 0 else cells.rightRear


def rear_cell_closing(distances) -> float:
  """m/s the rear cell car closes in, from the first and last of REAR_CELL_RATE_FRAMES + 1 distances in a row; 0 before."""
  if len(distances) < REAR_CELL_RATE_FRAMES + 1:
    return 0.0
  return (distances[0] - distances[-1]) / (REAR_CELL_RATE_FRAMES * DT_MDL)


def rear_cell_blocks(distances) -> bool:
  """Within REAR_CELL_NEAR_DIST now (whatever its speed), or closing in to REAR_CELL_CLOSE_DIST within REAR_CELL_HORIZON."""
  if not distances:
    return False
  distance = distances[-1]
  closing = rear_cell_closing(distances)
  return distance <= REAR_CELL_NEAR_DIST or (closing > 0.0 and distance - closing * REAR_CELL_HORIZON <= REAR_CELL_CLOSE_DIST)


class RearCellSource:
  """The stock rear cells (carState.sideCells) on cars that send them. A side is occupied while its rear cell has blocked
  (rear_cell_blocks) for REAR_CELL_HOLD_FRAMES. Only blocks: an empty cell is not a clear side (ready follows the
  other sources). Without trusted cells (side_cells_trusted) it has no data and changes no decision."""
  name = "rear_cells"

  def __init__(self):
    self.available = False
    self.distances = [deque(maxlen=REAR_CELL_RATE_FRAMES + 1), deque(maxlen=REAR_CELL_RATE_FRAMES + 1)]
    self.hold = [0, 0]
    self.keep = [0, 0]  # model frames left of REAR_CELL_KEEP_TIME
    self.occupied = [False, False]

  def update(self, CS) -> None:
    self.available = side_cells_trusted(CS)
    for side in (0, 1):
      blocks = False
      if self.available and rear_cell(CS, side).detected:
        self.distances[side].append(float(rear_cell(CS, side).distance))
        blocks = rear_cell_blocks(self.distances[side])
      else:
        self.distances[side].clear()
      self.hold[side] = self.hold[side] + 1 if blocks else 0
      if self.hold[side] >= REAR_CELL_HOLD_FRAMES:
        self.keep[side] = round(REAR_CELL_KEEP_TIME / DT_MDL)
      self.occupied[side] = self.keep[side] > 0
      self.keep[side] = max(self.keep[side] - 1, 0)

  def report(self, CS, side: int) -> SideReport:
    occupied = self.occupied[side]
    if not self.available:
      # untrusted now: a car the cell held just before still counts
      return SideReport(self.name, True, True, False) if occupied else SideReport(self.name, False)
    return SideReport(self.name, True, occupied, not occupied)


def side_lane_clear(reports) -> tuple[bool, str]:
  """Combine the sources for one side. (start allowed, reason). The blind-spot monitor must have data; any
  available source that says occupied blocks; every available source must be ready."""
  by_name = {report.source: report for report in reports}
  blindspot = by_name.get(BlindSpotSource.name)
  if blindspot is None or not blindspot.available:
    return False, "no_blindspot"
  for report in reports:
    if report.available and report.occupied:
      return False, report.source
  for report in reports:
    if report.available and not report.ready:
      return False, report.source + "_wait"
  return True, "clear"


def lane_change_blocked_alert(CS, meta) -> bool:
  """selfdrived laneChangeBlocked during preLaneChange: the stock blind-spot check, or the side radar (modeld)."""
  direction = meta.laneChangeDirection
  return bool((CS.leftBlindspot and direction == LaneChangeDirection.left) or
              (CS.rightBlindspot and direction == LaneChangeDirection.right) or meta.kovaLaneChangeBlocked)


def lane_centre_offset(model) -> float | None:
  """Lateral position (m, right positive) of the current lane centre at the car."""
  lines = model.laneLines
  if len(lines) < 4 or len(lines[1].y) == 0 or len(lines[2].y) == 0:
    return None
  return (float(lines[1].y[0]) + float(lines[2].y[0])) / 2.0


def return_curvature(model, v_ego: float) -> float | None:
  """modelV2.action.desiredCurvature that steers to the centre of the current lane: pure pursuit to the lane centre
  RETURN_LOOKAHEAD_TIME ahead, limited to RETURN_MAX_LAT_ACCEL. openpilot curvature grows to the right like the modelV2
  lateral positions (the plan yaw in the device frame, selfdrive/controls/lib/drive_helpers.get_curvature_from_plan;
  controlsd curvature = -VehicleModel.calc_curvature(steering angle, left positive)). Until 2026-11-29 this had the
  opposite sign and steered into the target lane: drive 000007ab segment 18, -0.0038 (the limit) for 3 s, the car
  crossed into the lane of the car the blind-spot monitor warned about."""
  lines = model.laneLines
  if len(lines) < 4 or len(lines[1].x) == 0 or len(lines[2].x) == 0:
    return None
  look = float(np.clip(v_ego * RETURN_LOOKAHEAD_TIME, RETURN_LOOKAHEAD_MIN, RETURN_LOOKAHEAD_MAX))
  y = (float(np.interp(look, lines[1].x, lines[1].y)) + float(np.interp(look, lines[2].x, lines[2].y))) / 2.0
  curvature = 2.0 * y / look ** 2
  limit = RETURN_MAX_LAT_ACCEL / max(v_ego, 1.0) ** 2
  return float(np.clip(curvature, -limit, limit))


class AutoLaneChange:
  """State for DesireHelper. update() once per model frame before DesireHelper.update()."""

  def __init__(self, CP, params=None, enabled: bool | None = None, mode: int | None = None):
    # mode fixes the setting (tests, replays); enabled is the old on / off: on = MODE_AUTO, off = MODE_NUDGE
    if mode is None and enabled is not None:
      mode = MODE_AUTO if enabled else MODE_NUDGE
    self.params = params
    self.supported = auto_lane_change_supported(CP)
    self.fixed = mode
    if mode is not None:
      self.setting = mode
    else:
      self.setting = read_lane_change_mode(params) if params is not None else MODE_DEFAULT
    self.mode = self.setting
    self.enabled = self.supported and self.mode == MODE_AUTO  # automatic start without the nudge
    self.poll_frame = 0
    self.blindspot = BlindSpotSource(self.supported)
    self.model_lane = ModelLaneSource()
    self.radar = RadarTrackSource(not getattr(CP, "radarUnavailable", True))
    self.rear_cells = RearCellSource()
    self.sources = (self.blindspot, self.model_lane, self.radar, self.rear_cells)
    self.CS = None
    self.engaged = False
    self.dm_ok = False
    self.v_ego = 0.0
    self.blinker_frames = 0
    self.blinker_dir = LaneChangeDirection.none
    self.start_delay = personality_value(LANE_CHANGE_START_DELAY_S, None)  # s after the blinker comes on
    self.used = False  # this blinker started an automatic lane change
    self.cancelled = False  # braking or opposite steering since this blinker came on
    self.reason = ""
    # the automatic lane change in progress
    self.active_dir = LaneChangeDirection.none
    self.active_auto = False  # started automatically (False: by the nudge)
    self.crossed = False
    self.prev_offset = None
    self.push_frames = [0, 0]  # model frames since the driver last steered towards that side (driver_pushes)
    self.returning = False
    self.return_dir = LaneChangeDirection.none  # the side of the cancelled lane change while returning
    self.return_frames = 0
    self.centred_frames = 0
    self.lane_change_prob = 0.0
    self.nav_lane = None  # (lane count, current lane) from the navigation app, None unknown (nav_blinker.nav_lane)
    self.state = AutoState.none

  # ---- inputs
  def poll_setting(self, lane_change_off: bool) -> None:
    if self.fixed is not None or self.params is None:
      return
    self.poll_frame += 1
    if self.poll_frame >= SETTING_POLL_FRAMES:
      self.poll_frame = 0
      self.setting = read_lane_change_mode(self.params)
    if lane_change_off:  # a change applies outside a lane change
      self.mode = self.setting
      self.enabled = self.supported and self.mode == MODE_AUTO

  def update(self, sm, model, lane_change_state, lane_change_prob: float = 0.0, CS=None, now_ns: int | None = None) -> None:
    # CS: carState with the lamp openpilot lights taken out (nav_blinker.NavBlinker.driver_blinkers); sm carState otherwise
    CS = sm["carState"] if CS is None else CS
    self.CS = CS
    self.v_ego = CS.vEgo
    self.lane_change_prob = lane_change_prob
    self.nav_lane = self.read_nav_lane(sm, now_ns)
    self.poll_setting(lane_change_state == LaneChangeState.off and not self.returning)
    self.engaged = bool(sm["carControl"].enabled)
    self.start_delay = personality_value(LANE_CHANGE_START_DELAY_S, current_personality(sm))
    dm = sm["driverMonitoringState"]
    self.dm_ok = dm.disableReason != DmDisableReason.none or dm.alertLevel == log.DriverMonitoringState.AlertLevel.none
    for source in self.sources:
      if source is self.blindspot or source is self.rear_cells:
        source.update(CS)
      elif source is self.model_lane:
        source.update(model, CS.vEgo)
      else:
        source.update(sm, model)
    self.blindspot.clear_time = blindspot_clear_time(self.radar.available)

    one_blinker = CS.leftBlinker != CS.rightBlinker
    direction = (LaneChangeDirection.left if CS.leftBlinker else LaneChangeDirection.right) if one_blinker else LaneChangeDirection.none
    if not one_blinker or direction != self.blinker_dir:
      self.blinker_frames, self.used, self.cancelled = 0, False, False
    self.blinker_dir = direction
    if one_blinker:
      self.blinker_frames += 1
      if CS.brakePressed or self.opposite_steer(direction):
        self.cancelled = True
    hold = round(DRIVER_PUSH_HOLD_TIME / DT_MDL)
    for side, pushes in ((0, CS.steeringTorque > 0), (1, CS.steeringTorque < 0)):  # left torque is positive
      self.push_frames[side] = 0 if (CS.steeringPressed and pushes) else min(self.push_frames[side] + 1, hold + 1)

    if self.active_dir != LaneChangeDirection.none:
      self.track_crossing(model)
    if self.returning:
      self.update_return(model, CS)

  def opposite_steer(self, direction) -> bool:
    CS = self.CS
    return bool(CS.steeringPressed) and ((direction == LaneChangeDirection.left and CS.steeringTorque < 0) or
                                         (direction == LaneChangeDirection.right and CS.steeringTorque > 0))

  def driver_pushes(self, direction) -> bool:
    """The driver steers towards that side now or did within DRIVER_PUSH_HOLD_TIME: the driver wins over a side car."""
    return direction != LaneChangeDirection.none and self.push_frames[_side(direction)] < round(DRIVER_PUSH_HOLD_TIME / DT_MDL)

  def reports(self, direction):
    side = _side(direction)
    return [source.report(self.CS, side) for source in self.sources]

  @staticmethod
  def read_nav_lane(sm, now_ns: int | None):
    """The navigation lane while fresh (2 s); None without kovaNavigation in sm (tests, old replays) or a time."""
    if now_ns is None:
      return None
    try:
      navigation, received = sm["kovaNavigation"], sm.logMonoTime["kovaNavigation"]
    except (KeyError, AttributeError, TypeError):
      return None
    return nav_lane(navigation, received, now_ns)

  # ---- DesireHelper hooks
  def lane_change_disabled(self) -> bool:
    """0 off: DesireHelper does not start the stock lane change, the car keeps its lane."""
    return self.mode == MODE_OFF

  def judged(self) -> bool:
    """1 and 2 on cars with a blind-spot monitor: every start, the nudge included, needs side_lane_clear."""
    return self.supported and self.mode in (MODE_NUDGE, MODE_AUTO)

  def side_reason(self, direction) -> str:
    """Why the side lane does not allow a start ('' = clear by every source)."""
    clear, reason = side_lane_clear(self.reports(direction))
    return "" if clear else reason

  def nudge_allowed(self, direction) -> bool:
    """The nudge: in 1 and 2 the same side-lane check as the automatic start; stock without a blind-spot monitor."""
    if not self.judged():
      return True
    self.reason = self.side_reason(direction)
    return self.reason == ""

  def nudge_started(self, direction) -> None:
    """A lane change started by the nudge: watched until it crosses like an automatic one (abort_reason), on cars whose
    lane changes are judged (1 and 2 with a blind-spot monitor); stock otherwise."""
    self.reset()
    if self.judged():
      self.active_dir = direction
      self.active_auto = False
      self.crossed = False
      self.prev_offset = None

  def radar_occupied(self, direction) -> bool:
    """The radar sees an object in the lane on that side, or lost one there just now: blocks the start like a blind-spot
    warning, nudge included."""
    return direction != LaneChangeDirection.none and self.radar.occupied[_side(direction)]

  def rear_cell_occupied(self, direction) -> bool:
    """The stock rear cell on that side holds a near or closing car: blocks the start like a blind-spot warning."""
    return direction != LaneChangeDirection.none and self.rear_cells.occupied[_side(direction)]

  def lane_change_blocked(self, lane_change_state, direction) -> bool:
    """For modelV2.meta.kovaLaneChangeBlocked (the stock laneChangeBlocked alert) after DesireHelper.update()."""
    return lane_change_state == LaneChangeState.preLaneChange and (self.radar_occupied(direction) or
                                                                    self.rear_cell_occupied(direction))

  def speed_min(self, default: float) -> float:
    return min(default, AUTO_LANE_CHANGE_MIN_SPEED) if self.enabled and self.engaged else default

  def start_allowed(self, direction) -> bool:
    self.reason = self.block_reason(direction)
    return self.reason == ""

  def block_reason(self, direction) -> str:
    if not self.enabled:
      return "off"
    if not self.engaged:
      return "not_engaged"
    if direction == LaneChangeDirection.none or direction != self.blinker_dir:
      return "no_blinker"
    if self.used:
      return "used"
    if self.cancelled:
      return "cancelled"
    if self.returning:
      return "returning"
    if self.v_ego < AUTO_LANE_CHANGE_MIN_SPEED:
      return "slow"
    if nav_edge(self.nav_lane, direction):
      # the navigation says this is the leftmost / rightmost lane (janpoo 2026-11-30 10:46): no automatic start that way
      return "nav_edge"
    if not self.dm_ok:
      return "driver_monitoring"
    clear, reason = side_lane_clear(self.reports(direction))
    if not clear:
      return reason
    if self.blinker_frames * DT_MDL < self.start_delay:
      return "delay"
    return ""

  def started(self, direction, model=None) -> None:
    self.used = True
    self.active_dir = direction
    self.active_auto = True
    self.crossed = False
    self.prev_offset = None

  def abort_reason(self, direction) -> str:
    """Why an automatic lane change in progress must stop before crossing ('' = keep going)."""
    if self.active_dir == LaneChangeDirection.none or self.crossed:
      return ""
    CS = self.CS
    if self.active_auto:
      if not self.engaged:
        return "not_engaged"
      if CS.brakePressed:
        return "brake"
    if self.opposite_steer(direction):
      return "opposite_steer"
    for report in self.reports(direction):
      if report.source == BlindSpotSource.name and not report.available:
        if self.active_auto:
          return "blindspot_stale"
        continue
      if report.available and report.occupied:
        # the driver keeps steering into it: the driver wins, openpilot does not steer against the driver
        return "" if self.driver_pushes(direction) else report.source
    return ""

  def begin_return(self) -> None:
    self.returning = True
    self.return_dir = self.active_dir
    self.return_frames = 0
    self.centred_frames = 0

  def stopped(self) -> None:
    """DesireHelper dropped the lane change (lateral control paused or off, time limit): an automatic lane change
    that has not crossed goes back to the original lane once lateral control runs again (one started by the nudge
    does not)."""
    if self.active_dir != LaneChangeDirection.none and not self.crossed and self.active_auto:
      self.begin_return()
    self.finished()

  def finished(self) -> None:
    self.active_dir = LaneChangeDirection.none
    self.active_auto = False
    self.crossed = False
    self.prev_offset = None

  def reset(self) -> None:
    self.finished()
    self.returning = False
    self.return_dir = LaneChangeDirection.none

  # ---- progress
  def track_crossing(self, model) -> None:
    offset = lane_centre_offset(model)
    if offset is None:
      return
    towards = -1.0 if self.active_dir == LaneChangeDirection.left else 1.0  # target lane side, right positive
    # moving towards the target lane pushes the current-lane centre away from it; it jumps back by about a lane
    # width when the car crosses the line and the model relabels the lines
    jumped = self.prev_offset is not None and (offset - self.prev_offset) * towards > CROSSED_JUMP
    if jumped or offset * towards > CROSSED_OFFSET:
      self.crossed = True
    self.prev_offset = offset

  def update_return(self, model, CS) -> None:
    self.return_frames += 1
    offset = lane_centre_offset(model)
    centred = offset is not None and abs(offset) < RETURN_DONE_OFFSET and self.lane_change_prob < RETURN_DONE_PROB
    self.centred_frames = self.centred_frames + 1 if centred else 0
    # the driver steers back towards the cancelled side: the driver wins, the return stops pulling
    driver_wins = self.return_dir != LaneChangeDirection.none and self.push_frames[_side(self.return_dir)] == 0
    if self.centred_frames * DT_MDL >= RETURN_DONE_TIME or self.return_frames * DT_MDL > RETURN_TIME_MAX or driver_wins:
      self.reset()

  def return_curvature(self, model, v_ego: float) -> float | None:
    return return_curvature(model, v_ego) if self.returning else None

  def publish_state(self, lane_change_state):
    """State for modelV2.meta.kovaAutoLaneChange after DesireHelper.update()."""
    self.state = self.display_state(lane_change_state)
    return self.state

  def display_state(self, lane_change_state):
    if self.returning:
      return AutoState.returning
    if lane_change_state != LaneChangeState.preLaneChange:
      return AutoState.none
    waits = (BlindSpotSource.name + "_wait", ModelLaneSource.name + "_wait", RadarTrackSource.name + "_wait")
    if self.enabled:
      reason = self.block_reason(self.blinker_dir)
      if reason in ("", "delay"):
        return AutoState.pending
      if reason == "nav_edge":
        return AutoState.edgeLane
      if reason in waits:
        return AutoState.waiting
    # 1 and 2: the nudge waits for the side lane as well (an object there shows the stock laneChangeBlocked instead)
    if self.judged() and self.side_reason(self.blinker_dir) in (*waits, "no_blindspot"):
      return AutoState.waiting
    return AutoState.none
