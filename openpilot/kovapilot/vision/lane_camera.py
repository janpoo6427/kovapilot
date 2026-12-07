"""KOVA lane line camera check for the navigation outermost lane (steering.lane_camera_nav_edge, kova_laneguardfix_1203).

The setting and the pure parts of rule R, shared by the process kovalaned (laned.py, which counts) and the automatic lane
change in modeld (kovapilot/lateral/auto_lane_change.py, which decides):

  0 off (default): kovalaned is not started (manager: process_config.lane_line_camera), nothing changes.
  1 record only: kovalaned runs and kovaLaneLine is logged; the automatic lane change only records in
    modelV2.meta.kovaLaneCameraRelease when R would have lifted the navigation outermost-lane block (wouldRelease).
  2 record and release: as 1, and while R holds on the blinker side the automatic lane change does not stop at the
    navigation outermost-lane block (nav_edge) of that side (released). Every other block stays: blind spot, model side
    lane, radar, rear cells, driver monitoring, start delay, speed. R never adds a block.
  kova_settingsfix_1204 (decision 4 A): 1 and 2 run kovalaned only while the lane change is 'Automatic' (2) on a car with
  the blind-spot monitor (the setting's conditions; KovaLink hides it otherwise, and a hidden setting is off on the car).

Rule R (janpoo 2026-12-03 22:40 A, 23:09 carrot frame, 23:35 plan approved; fixed before counting, kova_laneguard_1203):
the last LANE_CAMERA_MIN_DASHED (3) lane camera results of the blinker side are all dashed, neighbouring results are at
most DASHED_MAX_GAP_NS (1.5 s) apart and the last one is at most LANE_CAMERA_MAX_AGE_NS (1.5 s) old. A solid line, no
candidate or an invalid result counts again from 0. kovalaned infers only while the automatic lane change waits at that
block, a result every 0.65 s on core 6 (kova_lanecam_1207), so on a dashed line R holds about 2 s after the wait starts.
Both times were 0.8 s until kova_dashwin_1207 (janpoo 2026-12-07 21:50:49 B, 23:04:33 approved): on the 12/07 drive the
results came 1.15-1.25 s apart (kova_drivecpu_1207) and R never held, and one late result restarted the count.
Dashed / solid are carrot lane_inference.py's (class 1 dashed; 0, 2, 5 solid).
"""

LANE_CAMERA_KEY = "steering.lane_camera_nav_edge"
MODE_OFF, MODE_RECORD, MODE_RELEASE = 0, 1, 2
MODE_DEFAULT = MODE_OFF  # the catalog default, also when the store cannot be read
MODES = (MODE_OFF, MODE_RECORD, MODE_RELEASE)

LINE_NONE, LINE_DASHED, LINE_SOLID = -1, 0, 1  # lane_inference leftLine / rightLine
LANE_CAMERA_MIN_DASHED = 3
# KOVA kova_dashwin_1207 (janpoo 12/07 21:50:49 B, 23:04:33 approved): 0.8 -> 1.5 s, results 1.15-1.25 s apart on 12/07
# KOVA: 점선 결과 사이·마지막 결과 나이 0.8 → 1.5초(janpoo 12/07 B·승인, 차에서 결과 1.15~1.25초마다)
DASHED_MAX_GAP_NS = 1_500_000_000  # neighbouring results at most 1.5 s apart
LANE_CAMERA_MAX_AGE_NS = 1_500_000_000  # the last result at most 1.5 s old (its logMonoTime)
COUNT_MAX = 255  # kovaLaneLine leftDashedCount / rightDashedCount are UInt8
MODE_CACHE_S = 1.0  # the manager reads the setting at most once a second


def read_lane_camera_mode(params) -> int:
  """Never raises: a missing or broken store, or a value outside 0 / 1 / 2, means MODE_DEFAULT (0 off)."""
  try:
    # KOVA kova_setlite_1207 (janpoo 12/07 07:05:21 'C'): one cache per Params (kova_params_cache.kova_values), same values
    # KOVA: Params 하나에 캐시 하나(설정 목록은 한 번, 저장 값은 바뀔 때만 풂), 값은 앞과 같음
    from openpilot.kovapilot.config.kova_params_cache import kova_values
    value = kova_values(params)[LANE_CAMERA_KEY]
    return value if type(value) is int and value in MODES else MODE_DEFAULT
  except Exception:
    return MODE_DEFAULT


def read_lane_camera_values(params) -> dict:
  """The saved values the manager needs for kovalaned (this setting and the lane change it depends on), one store read
  (kova_settingsfix_1204). Never raises: a missing or broken store gives no values (off)."""
  try:
    from openpilot.kovapilot.config.kova_params import KovaParamsStore, ParamsKovaParamsBackend
    return KovaParamsStore(ParamsKovaParamsBackend(params)).values()
  except Exception:
    return {}


def running_lane_camera_mode(values: dict, CP) -> int:
  """The mode kovalaned runs with on this car (kova_settingsfix_1204, janpoo 12/04 decision 4 A: a setting hidden by its
  conditions is off on the car too): the saved mode while its conditions hold - the lane change 'Automatic' (2) on a car
  with the blind-spot monitor, as KovaLink shows it (config/setting_conditions.py) - else MODE_OFF. Never raises."""
  mode = values.get(LANE_CAMERA_KEY, MODE_DEFAULT)
  if type(mode) is not int or mode not in MODES:
    return MODE_DEFAULT
  try:
    from openpilot.kovapilot.config.kova_params import bundled_setting
    from openpilot.kovapilot.config.setting_conditions import car_effective
    effective = car_effective(bundled_setting(LANE_CAMERA_KEY), values, CP)
    return effective if type(effective) is int and effective in MODES else MODE_OFF
  except Exception:
    return MODE_OFF


class CachedLaneCameraMode:
  """The saved values at most every MODE_CACHE_S (the manager asks every loop, about twice a second). get() with CP gives
  the mode kovalaned runs with on that car (running_lane_camera_mode, worked out again only after a new read or another
  CarParams); without CP the saved mode, as before."""

  def __init__(self, reader=read_lane_camera_values, max_age: float = MODE_CACHE_S):
    self.reader = reader
    self.max_age = max_age
    self.value = MODE_DEFAULT
    self.read_at: float | None = None
    self._running: int | None = None
    self._running_cp = None

  def _values(self) -> dict:
    # a reader of the mode alone (tests) gives an int
    return self.value if isinstance(self.value, dict) else {LANE_CAMERA_KEY: self.value}

  def get(self, params, now: float, CP=None) -> int:
    if self.read_at is None or not (0.0 <= now - self.read_at < self.max_age):
      self.value = self.reader(params)
      self.read_at = now
      self._running = None
    if CP is None:
      mode = self._values().get(LANE_CAMERA_KEY, MODE_DEFAULT)
      return mode if type(mode) is int and mode in MODES else MODE_DEFAULT
    if self._running is None or self._running_cp is not CP:
      self._running, self._running_cp = running_lane_camera_mode(self._values(), CP), CP
    return self._running


def next_dashed_count(count: int, prev_ns: int | None, now_ns: int, valid: bool, line: int) -> int:
  """Dashed results in a row on one side after this result (rule R counting)."""
  if not valid or line != LINE_DASHED:
    return 0
  if prev_ns is None or count <= 0 or not (0 <= now_ns - prev_ns <= DASHED_MAX_GAP_NS):
    return 1
  return min(count + 1, COUNT_MAX)


class DashedCounter:
  """Both sides of next_dashed_count; t_ns is the result's frame time (camera start of frame)."""

  def __init__(self):
    self.left = 0
    self.right = 0
    self.prev_ns: int | None = None

  def update(self, t_ns: int, valid: bool, left: int, right: int) -> tuple[int, int]:
    self.left = next_dashed_count(self.left, self.prev_ns, t_ns, valid, left)
    self.right = next_dashed_count(self.right, self.prev_ns, t_ns, valid, right)
    self.prev_ns = t_ns
    return self.left, self.right


def lane_camera_counts(line, received_ns: int, now_ns: int) -> tuple[int, int] | None:
  """(left, right) dashed results in a row of a kovaLaneLine received at received_ns while it is at most
  LANE_CAMERA_MAX_AGE_NS old and valid; None otherwise."""
  try:
    if not received_ns or not (0 <= now_ns - received_ns <= LANE_CAMERA_MAX_AGE_NS) or not line.valid:
      return None
    return int(line.leftDashedCount), int(line.rightDashedCount)
  except (AttributeError, TypeError, ValueError):
    return None


def dashed_on_side(counts: tuple[int, int] | None, left_side: bool) -> bool:
  """Rule R holds on that side."""
  if counts is None:
    return False
  return counts[0 if left_side else 1] >= LANE_CAMERA_MIN_DASHED
