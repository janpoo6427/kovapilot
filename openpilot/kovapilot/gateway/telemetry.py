"""Allowlisted road-scene snapshots from cereal."""

import math
import time

import numpy as np

from openpilot.kovapilot.config.auto_engage_settings import applied_auto_engage
from openpilot.kovapilot.config.cruise_sync_settings import applied_cruise_sync
from openpilot.kovapilot.config.curve_slowdown_settings import applied_curve_slowdown, applied_nav_turn_slowdown
from openpilot.kovapilot.config.parked_setting import fresh_message, parked_and_disengaged, parked_for_settings as parked_for_settings
from openpilot.kovapilot.gateway.bev_motion import MotionSession, motion_fields
from openpilot.kovapilot.gateway.navigation_status import (LIMIT_FRESH_NS, NAVIGATION_FRESH_NS, AutoLaneChangeSetting,
                                                          auto_lane_change_fields, cluster_lane_change_fields, limit_fields,
                                                          navigation_fields, section_average_fields)
from openpilot.kovapilot.gateway.radar_objects import RadarObjects


LANE_MIN_PROB = 0.2  # below this the app hides even an already shown ego lane line
# KOVA kova_lcdisplay_1205: clusterLaneChange only from a carControl this new and valid, the same 0.5 s as the other cereal
# sources (parked_setting.fresh_message); a missing service (older test samples) is not fresh
CAR_CONTROL_FRESH_NS = 500_000_000
# KOVA kova_laneturn_1231 (janpoo 12/30 12:41:01 '2. 승인'): laneTurn only from a kovaModelMeta this new and valid (the same 0.5 s); left out
# otherwise (an older kovapilot, an old record) and the app draws nothing (as clusterLaneChange). KOVA: 0.5초 안·valid 일 때만, 없으면 칸 없음
LANE_TURN_FRESH_NS = 500_000_000


def lane_turn_fields(meta) -> dict:
  """KOVA kova_laneturn_1231: {'laneTurn': {direction: none|left|right, state: off|active|clearing|locked, reason: the short reason or None}}
  from kovaModelMeta (kovapilot/lateral/lane_turn.py REASONS), {} when it cannot be read. KOVA: Lane Turn 기록(방향·상태·까닭)."""
  try:
    direction, state, reason = str(meta.laneTurnDirection), str(meta.laneTurnState), str(meta.laneTurnReason)
  except (AttributeError, TypeError):
    return {}
  return {"laneTurn": {"direction": direction, "state": state, "reason": reason or None}}


def _kova(sm, name):
  """KOVA kova_up10_1215 5부 B: our message sent just before its comma message, None where this SubMaster has none (the frame
  goes out without its fields, as from an older kovapilot; never raises). KOVA: 우리 메시지(없으면 None — 그 칸 없이 보냄)."""
  try:
    return sm[name]
  except KeyError:
    return None


def _points(line, limit=33):
  """Display points in the app frame: x forward, y left (the model's y points right), cm."""
  try:
    xs, ys = line.x, line.y
    points = []
    for index in range(min(len(xs), len(ys), limit)):
      x, y = xs[index], ys[index]
      if math.isfinite(x) and math.isfinite(y):
        points.append({"x": round(x, 2), "y": round(-y, 2)})
    return points
  except Exception:
    return []


# KOVA kova_gwlight_1222 (janpoo 12/22 18:48:10 '게이트웨이는 최대한 가벼워야해', 19:06:46 진행): the points of every model line of
# a frame in one numpy pass instead of a Python loop a point - the same lists, the same JSON bytes as _points: a line whose
# values are not all floats (a test sample with ints) or that fails goes through _points itself, and the rounding is
# Python's round wherever numpy's could differ (_round2). KOVA: 선 점을 한꺼번에 옮김 — 보내는 글자는 _points 와 같음.
_FLOATS = {float}
_ROUND_EXACT_BELOW = 1e6  # numpy rounding is used below this size only (model points are within a few hundred meters)


def _round2(values):
  """round(v, 2) of each float64 value - the very floats Python's round gives. numpy rounds the product v * 100, Python the
  exact value: they can differ only when that product lands on (or next to) a half, or for huge values; those few are
  rounded by Python."""
  scaled = values * 100.0
  out = np.rint(scaled) / 100.0
  with np.errstate(invalid="ignore"):
    frac = np.abs(scaled - np.trunc(scaled))
    exact = (np.abs(values) < _ROUND_EXACT_BELOW) & (np.abs(frac - 0.5) > 1e-6)
  for index in np.flatnonzero(~exact & np.isfinite(values)):
    out[index] = round(float(values[index]), 2)
  return out


def _points_batch(lines, limit=33):
  """_points of each line (a list a line, in order), worked out together."""
  out = [None] * len(lines)
  xs_all: list[float] = []
  ys_all: list[float] = []
  spans = []
  for index, line in enumerate(lines):
    try:
      xs, ys = line.x, line.y
      count = min(len(xs), len(ys), limit)
      x, y = list(xs)[:count], list(ys)[:count]
      plain = set(map(type, x)) <= _FLOATS and set(map(type, y)) <= _FLOATS
    except Exception:
      plain = False
    if not plain:
      out[index] = _points(line, limit)
      continue
    spans.append((index, len(xs_all), count))
    xs_all.extend(x)
    ys_all.extend(y)
  if spans:
    x = np.array(xs_all, dtype=np.float64)
    y = -np.array(ys_all, dtype=np.float64)
    keep = (np.isfinite(x) & np.isfinite(y)).tolist()
    rx, ry = _round2(x).tolist(), _round2(y).tolist()
    for index, start, count in spans:
      out[index] = [{"x": rx[i], "y": ry[i]} for i in range(start, start + count) if keep[i]]
  return out


def _model_fields(model):
  """Planned path, lane lines (index, probability) and road edges (std); display only, never raises."""
  try:
    return _model_fields_batch(model)
  except Exception:
    return _model_fields_lines(model)  # KOVA kova_gwlight_1222: any surprise takes the line by line way below, as before


def _model_fields_batch(model):
  """KOVA kova_gwlight_1222: _model_fields_lines with the points of all its lines from one _points_batch; raises where that
  one would have stopped, so _model_fields answers it the old way."""
  frame_id = int(model.frameId)
  position = model.position
  probs = list(model.laneLineProbs)
  shown = []
  for index, line in enumerate(list(model.laneLines)[:4]):
    prob = probs[index] if index < len(probs) else 0.
    if math.isfinite(prob) and prob >= LANE_MIN_PROB:
      shown.append((index, prob, line))
  stds = list(model.roadEdgeStds)
  road_edges = list(model.roadEdges)[:2]
  points = _points_batch([position] + [line for _, _, line in shown] + road_edges)
  fields = {"modelFrameId": frame_id, "plannedPath": points[0]}
  lanes = []
  for number, (index, prob, _) in enumerate(shown):
    if len(points[1 + number]) >= 2:
      lanes.append({"index": index, "probability": round(min(max(prob, 0.), 1.), 3), "points": points[1 + number]})
  fields["laneLines"] = lanes
  edges, edge_stds = [], []
  for index in range(len(road_edges)):
    edge = points[1 + len(shown) + index]
    std = stds[index] if index < len(stds) else float("inf")
    if len(edge) >= 2 and math.isfinite(std):
      edges.append(edge)
      edge_stds.append(round(std, 3))
  if len(edges) == 2:
    fields["roadEdges"] = edges
    fields["roadEdgeStds"] = edge_stds
  return fields


def _model_fields_lines(model):
  """The model fields a line at a time (what _model_fields did before kova_gwlight_1222)."""
  fields = {}
  try:
    fields["modelFrameId"] = int(model.frameId)
    fields["plannedPath"] = _points(model.position)
    probs = list(model.laneLineProbs)
    lanes = []
    for index, line in enumerate(list(model.laneLines)[:4]):
      prob = probs[index] if index < len(probs) else 0.
      if math.isfinite(prob) and prob >= LANE_MIN_PROB:
        points = _points(line)
        if len(points) >= 2:
          lanes.append({"index": index, "probability": round(min(max(prob, 0.), 1.), 3), "points": points})
    fields["laneLines"] = lanes
    stds = list(model.roadEdgeStds)
    edges, edge_stds = [], []
    for index, edge in enumerate(list(model.roadEdges)[:2]):
      points = _points(edge)
      std = stds[index] if index < len(stds) else float("inf")
      if len(points) >= 2 and math.isfinite(std):
        edges.append(points)
        edge_stds.append(round(std, 3))
    if len(edges) == 2:
      fields["roadEdges"] = edges
      fields["roadEdgeStds"] = edge_stds
  except Exception:
    return {key: value for key, value in fields.items() if key == "plannedPath"}
  return fields


class ModelFieldsCache:
  """KOVA kova_gwlight_1222: the model fields of the modelV2 a SubMaster holds, worked out again only for a newer message
  (its recv_frame, logMonoTime and reader) - the same fields as _model_fields; a sample without recv_frame (tests) is worked
  out every time. KOVA: 모델 선은 새 modelV2 때만 다시 만듦."""

  def __init__(self):
    self.key = None
    self.value = None

  def __call__(self, sm):
    model = sm["modelV2"]
    key = None
    frames = getattr(sm, "recv_frame", None)
    if isinstance(frames, dict):
      try:
        key = (frames["modelV2"], sm.logMonoTime["modelV2"], id(model))
      except (AttributeError, KeyError, TypeError):
        key = None
    if key is not None and key == self.key:
      return self.value
    value = _model_fields(model)
    self.key, self.value = key, value
    return value


def _bev_control_fields(sm, now_ns, car, control):
  """Report controlsd decisions, not actuator feedback or a proxy for engaged.

  Both scalar bools default to False in an empty Cap'n Proto message. In the managed
  road pipeline controlsd *assigns both* and fills the HUD (including both visible
  lanes) on every publish. Require evidence of that pipeline and payload before
  interpreting either bool; a schema or a fresh envelope alone is not evidence.
  """
  if getattr(car, "canValid", None) is not True or getattr(car, "canTimeout", None) is not False:
    return {}
  if not _fresh(sm, now_ns, "managerState", 2_000_000_000):
    return {}
  live = {p.name for p in getattr(sm["managerState"], "processes", ()) if p.running and p.pid > 0}
  if not {"controlsd", "card"} <= live or "joystickd" in live:
    return {}
  hud = getattr(control, "hudControl", None)
  if getattr(hud, "leftLaneVisible", None) is not True or getattr(hud, "rightLaneVisible", None) is not True:
    return {}
  return {key: value for key in ("latActive", "longActive") if isinstance(value := getattr(control, key, None), bool)}


def road_scene(sm, now_ns, auto_lane_change_setting: int | None = None, radar_objects=None, driving_model=None,
               model_fields=None, motion_session=None):
  if not fresh_message(sm, now_ns, "carState"):
    return None
  car = sm["carState"]
  if not math.isfinite(car.vEgo):
    return None
  gear = str(car.gearShifter)
  scene = {
    "schemaVersion": 2, "monotonicTimeNanos": now_ns, "speedMps": car.vEgo,
    "gear": gear if gear in ("park", "reverse", "neutral", "drive") else "unknown",
    "leftBlinker": car.leftBlinker, "rightBlinker": car.rightBlinker, "brakeActive": car.brakePressed,
  }
  scene.update(motion_fields(sm, now_ns, car, gear, motion_session))
  door = getattr(car, "doorOpen", None)
  if isinstance(door, bool):
    scene["doorOpen"] = door  # any door, never a specific door
  if math.isfinite(car.steeringAngleDeg):
    scene["steeringAngleDegrees"] = car.steeringAngleDeg
  # the set speed the driver set and the cluster shows (vCruise is the planner set speed in wheel speed units)
  if math.isfinite(car.vCruiseCluster) and 0 < car.vCruiseCluster < 250:
    scene["setSpeedMps"] = car.vCruiseCluster / 3.6
  if fresh_message(sm, now_ns, "selfdriveState"):
    scene["engaged"] = sm["selfdriveState"].enabled
    # comma is getting ready after ignition until it can engage (janpoo 11/30 08:45); kovalink shows "준비 중".
    # Sent only while true: the app reads a missing field as not preparing (also from older kovapilot).
    if getattr(_kova(sm, "kovaSelfdriveState"), "kovaPreparing", False):  # KOVA kova_up10_1215 5부 B: sent just before selfdriveState
      scene["preparing"] = True
  if fresh_message(sm, now_ns, "modelV2"):
    # KOVA kova_gwlight_1222: model_fields(sm) = a ModelFieldsCache (the same fields, once a modelV2)
    scene.update(_model_fields(sm["modelV2"]) if model_fields is None else model_fields(sm))
  if _fresh(sm, now_ns, "kovaNavigation", NAVIGATION_FRESH_NS):
    scene.update(navigation_fields(sm["kovaNavigation"], now_ns))
    # KOVA kova_sectionavgimpl_1213: the section zone average while in a zone (the key left out otherwise). KOVA: 구간 안일 때만.
    scene.update(section_average_fields(sm["kovaNavigation"]))
  # KOVA kova_limitshow_1215: KovaLink LIMIT = the comma screen limit number (navigation_status.limit_fields), left out without a
  # fresh longitudinalPlan. KOVA: 링크 LIMIT = 콤마 화면 제한 숫자(새 longitudinalPlan 없으면 뺌).
  if _fresh(sm, now_ns, "longitudinalPlan", LIMIT_FRESH_NS):
    scene.update(limit_fields(_kova(sm, "kovaLongitudinalPlan")))  # KOVA kova_up10_1215 5부 B: our two fields, sent just before it
  fresh_model = fresh_message(sm, now_ns, "modelV2")
  scene.update(auto_lane_change_fields(sm["modelV2"] if fresh_model else None, car,
                                       auto_lane_change_setting, _kova(sm, "kovaModelMeta") if fresh_model else None))  # KOVA
  # KOVA kova_laneturn_1231: Lane Turn's record from a kovaModelMeta within LANE_TURN_FRESH_NS and valid, left out otherwise
  if _fresh(sm, now_ns, "kovaModelMeta", LANE_TURN_FRESH_NS):
    scene.update(lane_turn_fields(_kova(sm, "kovaModelMeta")))
  # KOVA kova_lcdisplay_1205: the cluster lane change display (carControl.hudControl), left out without a fresh carControl
  if _fresh(sm, now_ns, "carControl", CAR_CONTROL_FRESH_NS):
    scene.update(cluster_lane_change_fields(sm["carControl"]))
    scene.update(_bev_control_fields(sm, now_ns, car, sm["carControl"]))
  # radar vehicles for the road view; left out without current, error free radar tracks (radar_objects.py)
  objects = radar_objects(sm, now_ns) if radar_objects is not None else None
  if objects is not None:
    scene["objects"] = objects
  # KOVA kova_modelname_1202: the running driving model's name, same evidence as /v1/vehicle-info (vehicle_info.py)
  if driving_model is not None:
    try:
      scene["drivingModel"] = driving_model()
    except Exception:
      pass
  return scene


FRONT_GREEN_LATE_FRESH_NS = 1_000_000_000  # KOVA kova_greenlag_1230: kovaLongitudinalPlan (20 Hz) this fresh for front_green_late


def _fresh(sm, now_ns, service, window_ns) -> bool:
  try:
    return bool(sm.valid[service] and sm.alive[service] and 0 <= now_ns - sm.logMonoTime[service] <= window_ns)
  except KeyError:
    return False


class CerealTelemetry:
  def __init__(self, driving_model=None):
    from openpilot.common.params import Params
    from openpilot.cereal.messaging import SubMaster as cereal_sub_master
    from openpilot.kovapilot.gateway.quiet_sub import quiet

    # KOVA kova_gwlight2_1222: made in the gateway's parked thread (gateway/quiet_sub.py) - the same subscription, read the same
    # way (update(0)), without waking the event loop for every message. KOVA: 구독은 쉬는 실에서 만듦 — 읽는 값은 그대로.
    SubMaster = quiet(cereal_sub_master)
    # KOVA kova_limitshow_1215: longitudinalPlan for KovaLink LIMIT (the comma screen limit number)
    self.sm = SubMaster(["carState", "carControl", "selfdriveState", "modelV2", "managerState", "kovaNavigation",
                         "longitudinalPlan", "radarTracks", "radarState",
                         "kovaSelfdriveState", "kovaModelMeta", "kovaLongitudinalPlan"])  # KOVA kova_up10_1215 5부 B: our fields with them
    self.motion_session = MotionSession(Params())
    self.auto_lane_change_setting = AutoLaneChangeSetting()
    self.radar_objects = RadarObjects()
    # vehicle_info.DrivingModelName (set by the Gateway main), or None: frames without drivingModel
    self.driving_model = driving_model
    self.model_fields = ModelFieldsCache()  # KOVA kova_gwlight_1222: the model lines worked out once a modelV2

  def _scene(self):
    return road_scene(self.sm, time.monotonic_ns(), self.auto_lane_change_setting(), self.radar_objects, self.driving_model,
                      self.model_fields, self.motion_session)

  def __call__(self):
    self.sm.update(0)
    return self._scene()

  def frame_if_new(self, marker):
    """KOVA kova_gwlight_1222: one update, then (marker, frame) - a frame only when a message of the frame came after
    `marker` (what this returned before; recv_frame of every service, whoever updated), else (marker, None) and nothing is
    made. KOVA: 새 메시지가 없으면 장을 안 만듦."""
    self.sm.update(0)
    try:
      current = tuple(self.sm.recv_frame[s] for s in self.sm.services)
    except (AttributeError, KeyError, TypeError):
      current = None  # a sample SubMaster without them (tests): every frame is new
    if current is not None and current == marker:
      return marker, None
    return (current if current is not None else object()), self._scene()

  def is_parked(self) -> bool:
    self.sm.update(0)
    return parked_for_settings(self.sm, time.monotonic_ns())

  def is_parked_and_disengaged(self) -> bool:
    self.sm.update(0)
    return parked_and_disengaged(self.sm, time.monotonic_ns())

  def model_v2(self) -> tuple[int, bool] | None:
    """(logMonoTime, big) of the last modelV2, for the vehicle info (vehicle_info.py)."""
    self.sm.update(0)
    return self.last_model_v2()

  def last_model_v2(self) -> tuple[int, bool] | None:
    """model_v2 without a new SubMaster update (the telemetry frame being built has just updated it)."""
    if not self.sm.seen["modelV2"]:
      return None
    return int(self.sm.logMonoTime["modelV2"]), bool(self.sm["modelV2"].big)

  def applied_cruise_sync(self) -> int | None:
    return applied_cruise_sync(self._running_pid("card"))

  def applied_curve_slowdown(self) -> int | str | None:
    return applied_curve_slowdown(self._running_pid("plannerd"))

  def applied_nav_turn_slowdown(self) -> int | str | None:
    return applied_nav_turn_slowdown(self._running_pid("plannerd"))

  def applied_auto_engage(self) -> dict | None:
    return applied_auto_engage(self._running_pid("selfdrived"), time.monotonic_ns())

  def front_green_late(self) -> bool | None:
    """KOVA kova_greenlag_1230: kovaLongitudinalPlan.kovaFrontGreenLate of the last message if it is under FRONT_GREEN_LATE_FRESH_NS old -
    the front green start held off as its detector is behind (front_green.FrontGreenLate); None: none that fresh. KOVA: 감지 늦음(1초 안 것만)."""
    self.sm.update(0)
    try:
      service = "kovaLongitudinalPlan"
      if not self.sm.seen[service] or not 0 <= time.monotonic_ns() - self.sm.logMonoTime[service] <= FRONT_GREEN_LATE_FRESH_NS:
        return None
      return bool(self.sm[service].kovaFrontGreenLate)
    except Exception:
      return None

  def _running_pid(self, name: str) -> int | None:
    self.sm.update(0)
    service = "managerState"
    age = time.monotonic_ns() - self.sm.logMonoTime[service]
    if not self.sm.valid[service] or not 0 <= age <= 2_000_000_000:
      return None
    for process in self.sm[service].processes:
      if process.name == name and process.running:
        return process.pid
    return None
