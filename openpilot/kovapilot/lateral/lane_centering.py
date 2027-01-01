"""KOVA lane centering (steering.lane_centering): 0 off (default), 1 on = carrot LanelessCentering 100 %.

kova_lanemode2_1202 (janpoo 2026-12-02 11:41 "1. A": curves too the carrot way, 11:43 start). A port of the carrot Rust
controlsd centering (ajouatom/openpilot 1792e639 controlsd/src/centering.rs, used in controller.rs 222-240) to modeld:
in laneless driving the model's curvature gets a small, bounded curvature toward the centre of the ego lane
(modelV2.laneLines 1 and 2), and nothing else. The carrot notes on why (its drives, not measured here): the models held
their path about 0.19 m off the lane centre without a lead and 0.32-0.37 m inside firm curves.

* P: the pure-pursuit curvature that moves the model's path point at the lookahead L (2 s of travel, 15..50 m) onto the
  lane centre at L, 2 (centre - path) / L^2. Path and centre bend together in a curve, so only their offset counts.
* I: the car's own offset from the lane centre 5 m ahead (less the bend the car's own curvature puts there), integrated
  (0.02 m/s^2 per m per s, at most 0.08 m/s^2, leaking over 2 s while off), to remove what the model pulls back.

Both in lateral acceleration (curvature x v^2). The sum is capped at 0.15 m/s^2 on a straight road plus 0.15 per m/s^2 of
the road's lateral acceleration (the model's curvature x v^2, counted up to 3 m/s^2). It is smoothed over 0.5 s and may
change by 0.4 m/s^2 per second (carrot: a correction taken as it came shook at 2-3 Hz, felt as a tapping wheel), and it
ramps in over 1 s and out over 0.5 s. It acts only above 30 km/h with both ego lane lines at probability 0.5 or more and
2.6-4.3 m apart, a road gentler than an 80 m radius (50 m with both lines at 0.6 or more), the car within 0.8 m and the
model's path within 0.6 m (0.9 m in a curve) of the lane centre; with both lines at 0.6 or more a curve accepts 1.5 m of
car and 2.0 m of path offset (these curve allowances grow with the road's lateral acceleration up to 1.5 m/s^2). A jump
of more than 0.7 m of the lane centre at the car point between two model frames (the model swapping lanes) holds it off
for 1 s.

KOVA keeps the car inside (kova_lanemode3_1202, janpoo 2026-12-02 12:49 decision 1 A): when the car already is past the
lane centre to the left (the centre line side) or, in a curve (the road's lateral acceleration over 0.5 m/s^2), to its
outside, the correction toward that side is cut to 0 in that same frame (not through the 0.5 s smoothing) and the
integral does not grow toward that side; the correction back toward the centre stays as it is (kova_rampfix_0101 below:
down to 0 over 0.5 s instead of in that frame). The car's side is the car offset 5 m ahead (car_offset, the one the
integral uses). carrot pulls on there: the open-loop replay of
kova_lanemode2_1202 counted 576 curve and 6,469 centre line side frames of it.

KOVA finds the lookahead point on a path that turns back (kova_rampinA_1224, janpoo 2026-12-24 06:48:29 'A로하자'): the
model's path (modelV2.position, 10 s on a time grid) bends past 90 degrees in a tight ramp curve, so its x turns back and
at() refused the whole path (a grid that does not increase gives no point), though the one point needed, the lookahead
15-50 m ahead, lies before the turn. On the 12/24 06:11 and 06:13 ramp curves (radius 55-62 m, 36-46 km/h) that held this
correction off (on in 0-8 % of the frames, the path turning back in 85-98 %) while the model's path cut 0.8-1.2 m inside
10 m ahead. offsets() now takes the lookahead point on the part of the path before it turns back (path_ahead(),
turn_back_end(): where x first stops increasing the step is at least TURN_BACK_STEP_MIN long and goes more sideways than
back, the step before already more sideways than forward to the same side) and gives None when the lookahead lies beyond
that part. A path whose x increases all along gives the same bytes as before; a path that stops or wobbles (a stop ahead,
x hardly moving) still gives None; geometry_low() (below 30 km/h) keeps path_at() as before. Every limit, the strength and
the smoothing stay as they are.

KOVA counts the lane lines as sure in a curve whose outer line alone is faint (kova_rampfix_1229, janpoo 2026-12-29
08:41:33 '1 고치고 바로올려줘'): on the 12/29 07:51 ramp (radius 53-58 m, 42-44 km/h) the model drew the outer line at
probability 0.33 and the inner one at 0.91, 3.1-3.2 m apart, while its path cut 0.8 m inside 10 m ahead; the 0.5 line test,
the 80 m radius limit and the 0.9 m path limit held this correction off (on in 6 % of the frames) and the car stayed
1.05-1.25 m inside. In a curve (the road's lateral acceleration over OUTSIDE_CURVE_ACCEL) with the inner line (the side the
model curves to) at 0.6 or more, the outer one at 0.2 or more and the lane 5 m ahead 2.8-3.8 m wide (outer_line_faint()),
offsets() counts the lines as sure: the 0.5 line test passes and the sure numbers hold (50 m radius, 2.0 m path, 1.5 m
car). Every other frame gives the same bytes as before; every limit, the strength and the smoothing stay as they are, and
geometry_low() (below 30 km/h) keeps its own test.

KOVA ramps the cut down and holds 'both lines sure' (kova_rampfix_0101, janpoo 2026-12-31 20:57:00 '2. A'): on the 12/31
19:38 ramp (00000876, radius 47-250 m, 29-49 km/h, both lines seen) the correction went between 0 and 0.31 m/s^2 outward
every 1-2 s and the wheel wound and unwound at about 2 s with it: the cut to an outer side above put it to 0 in one frame
while the 20 m path pursuit pulled outward again, and the inner line around 0.6 switched 'both lines sure' (the 50 m
radius limit) 18 times in 23 s. The correction toward an outer side now goes down to 0 over CUT_RAMP_S from the force of
the frame before the cut began, the same step every frame and never more than the frame's update gives (it never grows
outward while the cut lasts); once the cut ends it comes back through the smoothing and the rate limit as before, and the
pull back toward the centre is untouched. 'Both lines sure' comes on with both lines at CONFIDENT_PROB or more as before
and, once on, goes off only when one of them falls below CONFIDENT_OFF_PROB (Centering.lines_sure, lines_sure()); it starts
over wherever the centring starts over (a new Centering). Every other limit and value, the faint outer line rule and
geometry_low() stay as they are; a frame neither rule touches gives the same bytes as before.

KOVA conditions on top (LaneCentering): steering active (carControl.latActive; always-on steering without cruise the
same), no driver steering (and 1 s after), no turn signal of the driver (also while a lane change waits), no lane change
in progress or by the automatic lane change, no return after a cancelled lane change (AutoLaneChange.returning) or settle
into the new lane after a crossing (AutoLaneChange.settling, kova_lcsettle_1204), no
navigation turn signal (modelV2.meta.kovaTurnSignal), no turn or lane change desire of the model (carrot: desireState
1-4 summed at 0.2 or more), each of these 2 s after it ends. Without latActive it resets (carrot resets it outside laneless
lateral control).

modeld runs at 20 Hz (DT_MDL) and carrot's controlsd at 100 Hz: every time value here is in seconds as there.
Signs: the modelV2 lateral positions and the openpilot curvature both grow to the right (auto_lane_change.return_curvature),
so a lane centre right of the path gives a curvature to the right, as in carrot.

modeld adds the correction to modelV2.action.desiredCurvature after the model curvature and before the return after a
cancelled lane change (AutoLaneChange.return_curvature), which still overwrites it; the model's own curvature
(prev_action) stays uncorrected. With the setting 0 the correction is exactly 0 and the curvature is not touched.

KOVA low-speed lane centering (steering.lane_centering_low, kova_lclowflag_1205; janpoo 2026-12-05 22:50 "make the
correction a switch, I take it out if it is not needed", 23:05 "put it in switched on": default 1, on). Below 30 km/h and
apart from the setting above (that one acts from 30 km/h) it learns where the car stays in the lane and moves the model's
target that much toward the lane centre (LowLearner, the kova_centerpath2_1205 prototype lc_L2): a learned value s per
speed band (7.5, 15, 25 km/h, linear between, + when the car stays right of the centre), at most 0.30 m, learned only on a
straight road at 5-30 km/h with both lines seen and 3 s after it came on, with the growing time constant (LOW_LEARN_T_GROW:
60 s + 0.9 x the seconds learned in the band, 60-600 s; or LOW_LEARN_T_S fixed); the shift used follows s at 1 cm/s and from the
first frame never moves the target past the
lane centre to the left (the centre line side) or to the outside of a curve (the model path offset filtered over 17 s for
that bound). It ramps in and out over 3 s (out over 5 s once the lines were lost for 10 s), holds as it is while standing
(under 3 km/h; it starts above 5 km/h) and hands over between 25 and 30 km/h: 0.0 from 30 km/h, the same bytes as without
it there. The KOVA conditions above (driver steering, turn signals, lane changes, returns, settles, navigation turn
signals, desires and their holds) and broken model output ramp it out over 3 s. What it learned is kept for one car and
model like the sr learner (Params KovaLaneCenteringLearned, every minute and when steering ends): another car, model or
LEARNED_VERSION starts from 0, and nothing is learned or used before modeld knows its model (model_key()). With the
setting 0 none of it runs: the same bytes as before at every speed, and the saved values are not touched.
"""
from dataclasses import dataclass, field, replace
import math

import numpy as np

from openpilot.cereal import custom  # KOVA kova_up10_1215 3부: our capnp types are in custom.capnp
from openpilot.common.realtime import DT_CTRL, DT_MDL

LANE_CENTERING_KEY = "steering.lane_centering"
SETTING_OFF = 0
SETTING_ON = 1
SETTING_DEFAULT = SETTING_OFF
SETTING_POLL_FRAMES = int(round(1.0 / DT_MDL))

# carrot centering.rs, in seconds (carrot DT 0.01 s at 100 Hz, here DT_MDL 0.05 s)
DT = DT_MDL
MIN_SPEED = 30. / 3.6
LOOKAHEAD_S = 2.
LOOKAHEAD_MIN = 15.
LOOKAHEAD_MAX = 50.
CAR_POINT = 5.
INTEGRAL_GAIN = 0.02  # m/s^2 of integral per metre of car offset per second
INTEGRAL_MAX = 0.08
INTEGRAL_LEAK_S = 2.
ACCEL_MAX = 0.15
STRENGTH_MAX = 2.
RAMP_IN_S = 1.
RAMP_OUT_S = 0.5
LINE_PROB_MIN = 0.5
WIDTH_MIN = 2.6
WIDTH_MAX = 4.3
CAR_OFFSET_MAX = 1.0
LOW_CAR_OFFSET_MAX = 0.8
PATH_OFFSET_MAX = 0.6
PATH_OFFSET_MAX_CURVE = 0.9
CURVE_CAP_GAIN = 0.15  # m/s^2 of cap per m/s^2 of the road's lateral acceleration
CURVE_ACCEL_MAX = 3.
CURVE_FULL = 1.5
CURVATURE_MAX = 1. / 80.
CONFIDENT_PROB = 0.6
# KOVA kova_rampfix_0101 (janpoo 2026-12-31 20:57:00 '2. A'): once both lines were at CONFIDENT_PROB they stay sure until one
# of them falls below this (lines_sure(), Centering.lines_sure)
# KOVA: '두 선 확실' 되돌이 — 두 선 다 0.6 이상에서 켜고, 켠 뒤엔 어느 한 선이 0.5 밑일 때만 끔
CONFIDENT_OFF_PROB = 0.5
PATH_OFFSET_MAX_CONFIDENT = 2.0
CAR_OFFSET_MAX_CONFIDENT = 1.5
CURVATURE_MAX_CONFIDENT = 1. / 50.
LANE_JUMP = 0.7
LANE_JUMP_HOLD_S = 1.
ACCEL_TAU_S = 0.5
ACCEL_RATE_MAX = 0.4  # m/s^2 per second
# KOVA kova_rampfix_0101 (janpoo 2026-12-31 20:57:00 '2. A'): the correction toward an outer side goes down to 0 over this
# from the force of the frame before the cut began, the same step every frame (Centering.update)
# KOVA: 바깥 쪽 자르기 — 한 장에 0 대신 자르기가 시작된 앞 장 힘에서 같은 기울기로 이 시간에 0
CUT_RAMP_S = 0.5
# KOVA kova_rampinA_1224 (janpoo 2026-12-24 06:48:29 'A로하자'): the model path turns back (turn_back_end()) only when
# the step where its x first stops increasing is at least this long (a stop or a wobble ahead moves less)
# KOVA: 경로 x 가 처음 늘지 않는 한 칸이 이만큼은 움직여야 '돌아서 되돌음'(정차·흔들림 예측은 이보다 덜 움직임)
TURN_BACK_STEP_MIN = 0.5  # m

# KOVA: a side of the lane is the outside of a curve above this road lateral acceleration (|model curvature| x v^2)
OUTSIDE_CURVE_ACCEL = 0.5
# KOVA kova_rampfix_1229 (janpoo 2026-12-29 08:41:33 '1 고치고 바로올려줘'): in a curve (the road's lateral acceleration
# over OUTSIDE_CURVE_ACCEL) the lane lines count as sure (the CONFIDENT_PROB numbers, the LINE_PROB_MIN test passed) also
# when only the outer line is faint: the inner line (the side the model curves to) at least this sure, the outer one at
# least this and the lane 5 m ahead (centre() at CAR_POINT) this wide (outer_line_faint())
# KOVA: 굽이(옆가속 0.5 넘음)에서 안쪽 선(모델이 굽는 쪽) 0.6↑·바깥 선 0.2↑·차 앞 5 m 폭 2.8~3.8 m 면 바깥 선만 흐려도 '두 선 확실'로 셈
FAINT_OUTER_INNER_PROB = 0.6
FAINT_OUTER_OUTER_PROB = 0.2
FAINT_OUTER_WIDTH_MIN = 2.8  # m
FAINT_OUTER_WIDTH_MAX = 3.8  # m
LEFT = -1.
RIGHT = 1.

# KOVA holds after the condition ends
DRIVER_STEER_HOLD_S = 1.0
LANE_CHANGE_HOLD_S = 2.0
DESIRE_MIN = 0.2  # carrot: model desire 1-4 (turn and lane change) summed

# KOVA cluster LKA icon (CCNC_0x161 LKA_ICON, hudControl.laneCentering) while openpilot steers, CenteringIcon: green after
# both lane lines were seen for more than ICON_HOLD_S, gray after they were not for more than ICON_HOLD_S (kova_lkaicona_1203,
# janpoo 12/03 10:35 plan A; from kova_lanemode2_1202 it showed this correction acting, so always gray with the setting off)
ICON_HOLD_S = 1.0

# KOVA steering.lane_centering_low (kova_lclowflag_1205, the kova_centerpath2_1205 prototype lc_L2, one set of numbers)
LOW_KEY = "steering.lane_centering_low"
LOW_DEFAULT = SETTING_ON
LEARNED_PARAM = "KovaLaneCenteringLearned"  # Params, persistent JSON: what was learned, for one car and one model
LEARNED_VERSION = 1  # bump this to start every car from 0 again
LOW_BANDS_KPH = (7.5, 15., 25.)  # learned value per band centre, linear between, the end value outside
LOW_SHIFT_MAX = 0.30  # m
LOW_SHIFT_RATE = 0.01  # m/s: the shift used follows the learned one this fast
LOW_RAMP_S = 3.
LOW_ON_KPH = 5.  # starts above this (at first and after steering came back)
LOW_OFF_KPH = 3.  # holds as it is below this (standing)
LOW_LEARN_KPH_MIN = 5.
LOW_LEARN_KPH_MAX = 30.
LOW_LEARN_DELAY_S = 3.  # learns only this long after it came on, unblocked and with the lines measured
LOW_ROAD_CURVATURE_MAX = 1. / 300.  # learns only on a straight road (the lane centre fitted over LOW_ROAD_FIT_X)
LOW_ROAD_FIT_X = 30.  # m
LOW_LOST_S = 10.  # the lines lost longer than this: out over LOW_LOST_RAMP_S
LOW_LOST_RAMP_S = 5.
LOW_HANDOVER_KPH = (25., 30.)  # all of it below 25 km/h, none from 30 km/h
LOW_CURVATURE_SANE = 0.2  # 1/m: a model curvature beyond this is broken output
LOW_CLAMP_TAU_S = 17.  # the bound 'not past the centre' takes the model path offset filtered over this
# the learning time constant: with LOW_LEARN_T_GROW 60 s + 0.9 x the seconds learned in the band (60-600 s: quick at first,
# slower once learned, like the sr learner; janpoo 2026-12-06 01:14 "B"), else LOW_LEARN_T_S fixed
LOW_LEARN_T_GROW = True
LOW_LEARN_T_S = 300.
LOW_T_GROW_BASE_S = 60.
LOW_T_GROW_GAIN = 0.9
LOW_T_GROW_MAX_S = 600.
LOW_SAVE_S = 60.  # saved every minute (and when steering ends), like the sr learner


class State:
  """modelV2.meta.kovaLaneCentering (custom.KovaLaneCentering)."""
  off = 0      # setting off
  idle = 1     # nothing added: a condition is not met
  active = 2   # the correction acts (also while ramping in)
  fading = 3   # a condition ended, the correction ramps out


STATE_NAMES = {State.off: "off", State.idle: "idle", State.active: "active", State.fading: "fading"}


def read_setting(params) -> int:
  """Runtime reader: never raises, a missing or broken store means SETTING_DEFAULT."""
  try:
    # KOVA kova_setlite_1207 (janpoo 12/07 07:05:21 'C'): one cache per Params (kova_params_cache.kova_values), same values
    # KOVA: Params 하나에 캐시 하나(설정 목록은 한 번, 저장 값은 바뀔 때만 풂), 값은 앞과 같음
    from openpilot.kovapilot.config.kova_params_cache import kova_values
    value = kova_values(params)[LANE_CENTERING_KEY]
    return value if type(value) is int and value in (SETTING_OFF, SETTING_ON) else SETTING_DEFAULT
  except Exception:
    return SETTING_DEFAULT


def read_low_setting(params) -> int:
  """steering.lane_centering_low: never raises, a missing or broken store means LOW_DEFAULT (on)."""
  try:
    # KOVA kova_setlite_1207 (janpoo 12/07 07:05:21 'C'): one cache per Params (kova_params_cache.kova_values), same values
    # KOVA: Params 하나에 캐시 하나(설정 목록은 한 번, 저장 값은 바뀔 때만 풂), 값은 앞과 같음
    from openpilot.kovapilot.config.kova_params_cache import kova_values
    value = kova_values(params)[LOW_KEY]
    return value if type(value) is int and value in (SETTING_OFF, SETTING_ON) else LOW_DEFAULT
  except Exception:
    return LOW_DEFAULT


def model_key(chestnut: bool, selected_sha: str | None, provenance) -> str | None:
  """modeld: the model it runs, for steering.lane_centering_low ('big:<sha256>' or 'local:<sha256>'): the chosen eGPU
  model's sha256 (helpers.selected_big_model(), checked at its load), else the whole sha256 of the file it runs from the
  KovaModelProvenance record (provenance: ModelProvenance.record(), hashed after the loads). None before that hash."""
  slot = "big" if chestnut else "local"
  if chestnut and selected_sha:
    return f"{slot}:{selected_sha}"
  try:
    sha = provenance[slot]["sha256Full"]
  except Exception:
    return None
  return f"{slot}:{sha}" if isinstance(sha, str) and len(sha) == 64 else None


@dataclass
class Sample:
  """What one model frame needs (carrot Sample)."""
  strength: float  # setting / 100 % (carrot LanelessCentering x 0.01); 0 switches it off
  allowed: bool  # nothing else owns the path
  speed: float
  model_curvature: float
  lane_x: np.ndarray  # ego lane lines (laneLines[1] left, [2] right): shared x, each y
  left_y: np.ndarray
  right_y: np.ndarray
  left_prob: float
  right_prob: float
  path_x: np.ndarray  # modelV2.position
  path_y: np.ndarray
  # KOVA kova_cpuopt4_1207 (janpoo 12/07 10:17:31): what this model frame worked out already (centre(), path_at(), the grids
  # increasing), shared by the samples of one frame (LaneCentering.step: same lines, same path); None works it all out
  # KOVA: 한 프레임에 같은 선·같은 거리 보간을 한 번만(값은 그대로), None 이면 전처럼 매번.
  memo: dict | None = field(default=None, repr=False, compare=False)
  # KOVA kova_rampfix_0101: Centering's '두 선 확실' hysteresis holds the lines sure this frame though one of them is under
  # CONFIDENT_PROB (both at CONFIDENT_OFF_PROB or more); offsets() counts them sure. False: as before
  # KOVA: 되돌이가 붙든 장만 참(두 선 0.5~0.6), 거짓이면 앞과 같음
  sure_held: bool = field(default=False, repr=False, compare=False)


def at(xs, ys, x: float, memo: dict | None = None, grid: str = "") -> float | None:
  """Linear interpolation of y at x along increasing xs; None outside the data (carrot at()).
  memo/grid (kova_cpuopt4_1207): whether xs increases is looked at once per frame for that grid name."""
  if len(xs) < 2 or len(xs) != len(ys) or not math.isfinite(x):
    return None
  if x < xs[0] or x > xs[-1]:
    return None
  increasing = memo.get(grid) if memo is not None else None
  if increasing is None:
    increasing = bool(np.all(np.diff(xs) > 0.))
    if memo is not None:
      memo[grid] = increasing
  if not increasing:  # KOVA: a grid that does not increase gives no point
    return None
  value = float(np.interp(x, xs, ys))
  return value if math.isfinite(value) else None


def lookahead(speed: float) -> float:
  return float(np.clip(speed * LOOKAHEAD_S, LOOKAHEAD_MIN, LOOKAHEAD_MAX))


def curve_accel(sample: Sample) -> float:
  """The road's lateral acceleration as the model drives it, capped for the allowances."""
  return min(abs(sample.model_curvature * sample.speed ** 2), CURVE_ACCEL_MAX)


def centre(sample: Sample, x: float) -> tuple[float, float] | None:
  """The lane centre and width at x."""
  memo = sample.memo
  key = ("centre", x)
  if memo is not None and key in memo:
    return memo[key]
  left = at(sample.lane_x, sample.left_y, x, memo, "lane_x")
  right = at(sample.lane_x, sample.right_y, x, memo, "lane_x")
  found = None if left is None or right is None else ((left + right) / 2., right - left)
  if memo is not None:
    memo[key] = found
  return found


def path_at(sample: Sample, x: float) -> float | None:
  """The model path's lateral position at x (kova_cpuopt4_1207: once per frame with the memo)."""
  memo = sample.memo
  key = ("path", x)
  if memo is not None and key in memo:
    return memo[key]
  point = at(sample.path_x, sample.path_y, x, memo, "path_x")
  if memo is not None:
    memo[key] = point
  return point


def turn_back_end(sample: Sample) -> int | None:
  """KOVA kova_rampinA_1224: the index of the last model path point before the path turns back, None when it does not.
  The path turns back when it bends past 90 degrees: at the first step where x does not increase that step is at least
  TURN_BACK_STEP_MIN long and goes more sideways than back, and the step before it already went more sideways than
  forward, to the same side. A path whose x increases all along, stops or wobbles (a stop ahead: x hardly moves) or jumps
  back gives None. Once per frame with the memo.
  KOVA: 경로가 90° 넘게 돌아 x 가 되돌아온 때만 되돌기 전 마지막 점 번호 — 다 느는·멈춘·흔들린·뒤로 뛴 경로는 None."""
  memo = sample.memo
  if memo is not None and "path_turn_back" in memo:
    return memo["path_turn_back"]
  end = None
  xs = np.asarray(sample.path_x, dtype=float)
  ys = np.asarray(sample.path_y, dtype=float)
  if len(xs) >= 3 and len(xs) == len(ys):
    dx = np.diff(xs)
    stops = np.flatnonzero(~(dx > 0.))
    k = int(stops[0]) if len(stops) else 0
    if k >= 1 and np.all(np.isfinite(xs[:k + 2])) and np.all(np.isfinite(ys[:k + 2])):
      back, side = float(dx[k]), float(ys[k + 1] - ys[k])
      before, before_side = float(dx[k - 1]), float(ys[k] - ys[k - 1])
      if (math.hypot(back, side) >= TURN_BACK_STEP_MIN and abs(side) >= -back and abs(before_side) >= before and
          side * before_side > 0.):
        end = k
  if memo is not None:
    memo["path_turn_back"] = end
  return end


def path_ahead(sample: Sample, x: float) -> float | None:
  """offsets(): path_at(), and when the path turns back (turn_back_end(), KOVA kova_rampinA_1224) the part of it before
  the turn: x beyond that part gives None. A path whose x increases all along gives path_at() as it is."""
  point = path_at(sample, x)
  if point is not None:
    return point
  end = turn_back_end(sample)
  if end is None:
    return None
  memo = sample.memo
  key = ("path_ahead", x)
  if memo is not None and key in memo:
    return memo[key]
  point = at(np.asarray(sample.path_x, dtype=float)[:end + 1], np.asarray(sample.path_y, dtype=float)[:end + 1], x)
  if memo is not None:
    memo[key] = point
  return point


def car_offset(sample: Sample) -> float | None:
  """The centre 5 m ahead less the bend the car's own curvature puts there (k 5^2 / 2)."""
  c = centre(sample, CAR_POINT)
  if c is None:
    return None
  return c[0] - sample.model_curvature * CAR_POINT * CAR_POINT / 2.


def lines_sure(sample: Sample, was_sure: bool) -> bool:
  """KOVA kova_rampfix_0101 (janpoo 2026-12-31 20:57:00 '2. A'): 'both lines sure' with a hysteresis - on with both lane
  lines at CONFIDENT_PROB or more (offsets()' test), once on (was_sure) off only when one of them falls below
  CONFIDENT_OFF_PROB. NaN gives False.
  KOVA: 두 선 다 0.6 이상이면 켬, 켠 뒤엔 어느 한 선이 0.5 밑으로 내려갈 때만 끔(NaN 은 끔)."""
  low = CONFIDENT_OFF_PROB if was_sure else CONFIDENT_PROB
  return sample.left_prob >= low and sample.right_prob >= low


def outer_line_faint(sample: Sample) -> bool:
  """KOVA kova_rampfix_1229: a curve whose outer line alone is faint, counted as sure by offsets(): the road's lateral
  acceleration (|model curvature| x v^2) over OUTSIDE_CURVE_ACCEL, the inner line (the right one when the model curves
  right, else the left one) at FAINT_OUTER_INNER_PROB or more, the outer one at FAINT_OUTER_OUTER_PROB or more and the lane
  5 m ahead (centre() at CAR_POINT, the width offsets() checks) FAINT_OUTER_WIDTH_MIN..FAINT_OUTER_WIDTH_MAX wide. NaN gives
  False.
  KOVA: 바깥 선만 흐린 굽이 — 옆가속 0.5 넘음·안쪽 선 0.6↑·바깥 선 0.2↑·차 앞 5 m 폭 2.8~3.8 m(안쪽 = 모델 곡률 부호)."""
  if not abs(sample.model_curvature * sample.speed ** 2) > OUTSIDE_CURVE_ACCEL:
    return False
  if sample.model_curvature > 0.:
    inner, outer = sample.right_prob, sample.left_prob
  else:
    inner, outer = sample.left_prob, sample.right_prob
  if not (inner >= FAINT_OUTER_INNER_PROB and outer >= FAINT_OUTER_OUTER_PROB):
    return False
  near = centre(sample, CAR_POINT)
  return near is not None and FAINT_OUTER_WIDTH_MIN <= near[1] <= FAINT_OUTER_WIDTH_MAX


def offsets(sample: Sample) -> tuple[float, float] | None:
  """The car's offset from the lane centre and the path's offset from it at the lookahead (both + when the centre is to
  the right), or None when the geometry or the conditions do not allow centring."""
  # KOVA kova_rampfix_0101 (janpoo 12/31 20:57:00 '2. A'): Centering's hysteresis may hold both lines sure (Sample.sure_held)
  # KOVA: 켠 뒤 두 선이 0.5~0.6 이면 Centering 되돌이가 '두 선 확실'을 붙듦(sure_held 거짓인 장은 앞과 같음)
  sure = (sample.left_prob >= CONFIDENT_PROB and sample.right_prob >= CONFIDENT_PROB) or sample.sure_held
  # KOVA kova_rampfix_1229 (janpoo 12/29 08:41:33 '1 고치고 바로올려줘'): a curve whose outer line alone is faint counts as
  # sure, the 0.5 line test included (outer_line_faint()); every other frame as before
  # KOVA: 바깥 선만 흐린 굽이(안쪽 0.6↑·바깥 0.2↑·폭 2.8~3.8 m·옆가속 0.5 넘음)도 '두 선 확실' — 두 선 0.5 문도 통과, 숫자는 확실 쪽 그대로
  faint_outer = not sure and outer_line_faint(sample)
  sure = sure or faint_outer
  curvature_max = CURVATURE_MAX_CONFIDENT if sure else CURVATURE_MAX
  if (not sample.allowed or sample.speed < MIN_SPEED or abs(sample.model_curvature) > curvature_max or
      (not faint_outer and (sample.left_prob < LINE_PROB_MIN or sample.right_prob < LINE_PROB_MIN))):
    return None
  near = centre(sample, CAR_POINT)
  car = car_offset(sample)
  look = lookahead(sample.speed)
  far = centre(sample, look)
  # KOVA kova_rampinA_1224 (janpoo 12/24 06:48:29 'A로하자'): on a path that turns back, the part before the turn
  # KOVA: 꽉 도는 굽이에서 10초 경로가 90° 넘게 돌아 x 가 되돌아도 앞볼 점(20~24 m)은 되돌기 전 부분에서 찾음
  point = path_ahead(sample, look)
  if near is None or car is None or far is None or point is None:
    return None
  width = near[1]
  path = far[0] - point
  curve = min(curve_accel(sample) / CURVE_FULL, 1.)
  if sure:
    path_max = PATH_OFFSET_MAX + (PATH_OFFSET_MAX_CONFIDENT - PATH_OFFSET_MAX) * curve
    car_max = CAR_OFFSET_MAX + (CAR_OFFSET_MAX_CONFIDENT - CAR_OFFSET_MAX) * curve
  else:
    path_max = PATH_OFFSET_MAX + (PATH_OFFSET_MAX_CURVE - PATH_OFFSET_MAX) * curve
    car_max = CAR_OFFSET_MAX
  if WIDTH_MIN <= width <= WIDTH_MAX and abs(car) <= car_max and abs(path) <= path_max:
    return car, path
  return None


def outer_sides(sample: Sample, car: float | None) -> tuple[float, ...]:
  """KOVA: the sides (LEFT -1, RIGHT +1) the car already is past the lane centre on, toward which nothing may pull: the
  left (centre line side) when the car is left of the centre, the outside of a curve (road lateral acceleration over
  OUTSIDE_CURVE_ACCEL) when the car is on that side of the centre. car: car_offset() (+ when the centre is to the right of
  the car); None (no lane lines at the car) gives none."""
  if car is None or not math.isfinite(car):
    return ()
  position = -car  # the car from the lane centre, + right
  sides = []
  if position < 0.:
    sides.append(LEFT)
  if abs(sample.model_curvature * sample.speed ** 2) > OUTSIDE_CURVE_ACCEL:
    outside = -math.copysign(1., sample.model_curvature)
    if position * outside > 0. and outside not in sides:
      sides.append(outside)
  return tuple(sides)


class Centering:
  """carrot Centering: blend, integral, the lane centre last frame (lane swap), the hold after a swap and the lateral
  acceleration added (m/s^2, + right). KOVA: cut (the correction toward an outer side cut this frame: to 0 over CUT_RAMP_S,
  kova_rampfix_0101), integral_held (the integral kept from growing toward one), lines_sure (the 'both lines sure'
  hysteresis, kova_rampfix_0101) and the cut ramp (cut_level: the force toward cut_side allowed now, None without a cut;
  cut_step: its step down per frame)."""

  def __init__(self, dt: float = DT):
    self.dt = dt
    self.blend = 0.
    self.integral = 0.
    self.last_car: float | None = None
    self.hold = 0.
    self.accel = 0.
    self.acting = False  # the conditions held this frame (offsets found, no hold)
    self.cut = False
    self.integral_held = False
    self.lines_sure = False  # KOVA kova_rampfix_0101
    self.cut_level: float | None = None
    self.cut_step = 0.
    self.cut_side = 0.

  def update(self, sample: Sample) -> float:
    """The curvature to add to the model's this frame."""
    dt = self.dt
    car = car_offset(sample)
    if car is not None and self.last_car is not None and abs(car - self.last_car) > LANE_JUMP:
      self.hold = LANE_JUMP_HOLD_S
    self.last_car = car
    sides = outer_sides(sample, car)
    self.cut = False
    self.integral_held = False
    held = self.hold > 0.
    self.hold = max(self.hold - dt, 0.)
    out_before = self.blend * self.accel  # KOVA kova_rampfix_0101: the force of the frame before (a cut ramps down from it)
    # KOVA kova_rampfix_0101 (janpoo 12/31 20:57:00 '2. A'): 'both lines sure' with its hysteresis every frame (lines_sure());
    # only a frame it alone holds sure gives offsets() the lines sure (Sample.sure_held), every other one the sample as before
    # KOVA: 되돌이만으로 확실인 장(두 선 0.5~0.6)만 sure_held — 그 밖 장은 앞과 같은 표본
    self.lines_sure = lines_sure(sample, self.lines_sure)
    if self.lines_sure and not (sample.left_prob >= CONFIDENT_PROB and sample.right_prob >= CONFIDENT_PROB):
      sample = replace(sample, sure_held=True)
    found = offsets(sample) if sample.strength > 0. and not held else None
    self.acting = found is not None
    if found is not None:
      car, path = found
      self.blend = min(self.blend + dt / RAMP_IN_S, 1.)
      scale = min(sample.strength, STRENGTH_MAX)
      limit = INTEGRAL_MAX * scale
      integral = float(np.clip(self.integral + INTEGRAL_GAIN * scale * car * dt, -limit, limit))
      if any((integral - self.integral) * side > 0. for side in sides):  # KOVA: no wind-up toward an outer side
        integral = self.integral
        self.integral_held = True
      self.integral = integral
      look = lookahead(sample.speed)
      pursuit = 2. * path * sample.speed ** 2 / look ** 2
      cap = (ACCEL_MAX + CURVE_CAP_GAIN * curve_accel(sample)) * scale
      target = float(np.clip(scale * pursuit + self.integral, -cap, cap))
      filtered = self.accel + (target - self.accel) * dt / ACCEL_TAU_S
      step = ACCEL_RATE_MAX * scale * dt
      self.accel += float(np.clip(filtered - self.accel, -step, step))
    else:
      self.blend = max(self.blend - dt / RAMP_OUT_S, 0.)
      if self.blend < 1e-9:  # KOVA: 1.0 less ten 0.1 steps is 1.4e-16, not 0 (ramp out in 0.5 s = 10 frames)
        self.blend = 0.
      self.integral *= math.exp(-dt / INTEGRAL_LEAK_S)
      if sample.strength <= 0.:
        self.integral = 0.
    # KOVA: nothing further out. KOVA kova_rampfix_0101 (janpoo 12/31 20:57:00 '2. A'): not to 0 in one frame but down to 0
    # over CUT_RAMP_S from the force of the frame before the cut began, the same step every frame and never more than this
    # frame's update gives (never growing outward while the cut lasts); the pull back toward the centre as it is
    # KOVA: 바깥 쪽 자르기 — 자르기가 시작된 앞 장 힘에서 0.5초에 같은 기울기로 0(그동안 바깥으로 커지는 장 0), 풀리면 고르기·오름 한도대로
    side = next((s for s in sides if self.accel * s > 0.), None) if self.blend > 0. else None
    if side is None:
      self.cut_level = None
    else:
      if self.cut_level is None or side != self.cut_side:
        self.cut_side = side
        self.cut_level = max(out_before * side, 0.)
        self.cut_step = self.cut_level * dt / CUT_RAMP_S
      level = min(self.cut_level - self.cut_step, self.blend * self.accel * side)
      self.cut_level = level if level > 1e-9 else 0.
      self.accel = side * self.cut_level / self.blend if self.cut_level > 0. else 0.
      self.cut = True
    if self.blend == 0.:
      self.accel = 0.
      return 0.
    return self.blend * self.accel / max(sample.speed, MIN_SPEED) ** 2


@dataclass
class Inputs:
  """One model frame of the KOVA conditions and the model geometry (LaneCentering.step)."""
  lat_active: bool
  v_ego: float
  steering_pressed: bool
  driver_blinker: bool  # the driver's turn signal (the lamp openpilot lights taken out)
  lane_change: bool  # DesireHelper lane change state not off (waiting, starting, finishing)
  auto_lane_change: bool  # AutoLaneChange lane change in progress
  returning: bool  # AutoLaneChange.returning
  nav_turn_signal: bool  # modelV2.meta.kovaTurnSignal not none
  desire: float  # modelV2.meta.desireState 1-4 summed
  model_curvature: float
  lane_x: np.ndarray
  left_y: np.ndarray
  right_y: np.ndarray
  left_prob: float
  right_prob: float
  path_x: np.ndarray
  path_y: np.ndarray
  memo: dict | None = field(default=None, repr=False, compare=False)  # kova_cpuopt4_1207: Sample.memo of this frame


def _arr(values) -> np.ndarray:
  return np.asarray(list(values), dtype=float)


def model_shape_ok(model) -> bool:
  """modelV2 as the driving model fills it: 4 lane lines and their probabilities, 2 road edges, 33 points."""
  try:
    lines = model.laneLines
    return (len(lines) == 4 and len(model.laneLineProbs) == 4 and len(model.roadEdges) == 2 and len(model.position.x) == 33 and
            len(model.position.y) == 33 and all(len(line.x) == 33 and len(line.y) == 33 for line in lines))
  except Exception:
    return False


# ---- KOVA steering.lane_centering_low: the learner (kova_centerpath2_1205 prototype lc_L2 Learner, mode 'LA') -----------
def band_weights(bands, kph: float) -> list[float]:
  n = len(bands)
  w = [0.] * n
  if n == 1 or kph <= bands[0]:
    w[0] = 1.
    return w
  if kph >= bands[-1]:
    w[-1] = 1.
    return w
  for k in range(n - 1):
    if bands[k] <= kph < bands[k + 1]:
      f = (kph - bands[k]) / (bands[k + 1] - bands[k])
      w[k], w[k + 1] = 1. - f, f
      return w
  w[-1] = 1.
  return w


def road_curvature(sample: Sample) -> float | None:
  """The lane centre's curvature from a quadratic fit over 0..LOW_ROAD_FIT_X m (1/m, + right), None without both lines."""
  xs = np.asarray(sample.lane_x, dtype=float)
  if len(xs) < 3 or len(sample.left_y) != len(xs) or len(sample.right_y) != len(xs):
    return None
  m = (xs >= 0.) & (xs <= LOW_ROAD_FIT_X)
  if m.sum() < 3:
    return None
  c = (np.asarray(sample.left_y, dtype=float)[m] + np.asarray(sample.right_y, dtype=float)[m]) / 2.
  if not np.all(np.isfinite(c)):
    return None
  a = np.polyfit(xs[m], c, 2)[0]
  return float(2. * a)


def geometry_low(sample: Sample, shift: float):
  """offsets() without its speed and allowed tests, with the model path point shifted by -shift (the target after the
  shift): (car offset 5 m, path offset after the shift at the lookahead, width, ok of the base car/path/width/curvature
  limits, model path point - lane centre at the lookahead). None without the lane lines or the path at the points."""
  sure = sample.left_prob >= CONFIDENT_PROB and sample.right_prob >= CONFIDENT_PROB
  curvature_max = CURVATURE_MAX_CONFIDENT if sure else CURVATURE_MAX
  near = centre(sample, CAR_POINT)
  car = car_offset(sample)
  look = lookahead(sample.speed)
  far = centre(sample, look)
  point = path_at(sample, look)
  if near is None or car is None or far is None or point is None:
    return None
  width = near[1]
  path_shifted = far[0] - (point - shift)
  curve = min(curve_accel(sample) / CURVE_FULL, 1.)
  if sure:
    path_max = PATH_OFFSET_MAX + (PATH_OFFSET_MAX_CONFIDENT - PATH_OFFSET_MAX) * curve
    car_max = LOW_CAR_OFFSET_MAX + (CAR_OFFSET_MAX_CONFIDENT - LOW_CAR_OFFSET_MAX) * curve
  else:
    path_max = PATH_OFFSET_MAX + (PATH_OFFSET_MAX_CURVE - PATH_OFFSET_MAX) * curve
    car_max = LOW_CAR_OFFSET_MAX
  ok = (abs(sample.model_curvature) <= curvature_max and WIDTH_MIN <= width <= WIDTH_MAX and abs(car) <= car_max and
        abs(path_shifted) <= path_max)
  return car, path_shifted, width, ok, (point - far[0])


class LowLearner:
  """steering.lane_centering_low below 30 km/h. s: the learned shift per LOW_BANDS_KPH band (m, + when the car stays right of
  the lane centre: the target moves left by s), n: the seconds learned per band (the growing time constant), both kept
  for the car and the model by LaneCentering. update() gives the curvature to add (0.0 from 30 km/h)."""

  def __init__(self, dt: float = DT, s=None, n=None, t_learn: float | None = None, t_grow: bool | None = None):
    self.bands = LOW_BANDS_KPH
    self.t_learn = float(LOW_LEARN_T_S if t_learn is None else t_learn)
    self.t_grow = bool(LOW_LEARN_T_GROW if t_grow is None else t_grow)
    self.s = [float(x) for x in s] if s is not None else [0.] * len(self.bands)
    self.n = [float(x) for x in n] if n is not None else [0.] * len(self.bands)
    self.dt = dt
    self.s_use: float | None = None
    self.g = 0.
    self.on = False
    self.on_t = 0.  # s since this unblocked, measured, moving stretch began
    self.lost_t = 0.
    self.last_car: float | None = None
    self.jump_hold = 0.
    self.dk = 0.
    self.learning = False
    self.clamped = 0  # -1 / +1: the side the shift was held at the centre this frame
    self.held = ''
    self.bad = 0
    self.e0: float | None = None
    self.at_cap = False
    self.p_f: float | None = None  # filtered model path - lane centre at the lookahead (+ right) for the bound
    self.p_last: float | None = None

  def disengage(self) -> None:
    """latActive off: nothing added, the learned values stay."""
    self.g = 0.
    self.on = False
    self.on_t = 0.
    self.lost_t = 0.
    self.s_use = None
    self.dk = 0.
    self.learning = False
    self.last_car = None
    self.jump_hold = 0.
    self.p_f = None

  def shift_target(self, kph: float) -> float:
    w = band_weights(self.bands, max(kph, LOW_LEARN_KPH_MIN))
    return float(np.clip(sum(wk * sk for wk, sk in zip(w, self.s, strict=True)), -LOW_SHIFT_MAX, LOW_SHIFT_MAX))

  def handover(self, kph: float) -> float:
    lo, hi = LOW_HANDOVER_KPH
    return float(np.clip((hi - kph) / (hi - lo), 0., 1.))

  def update(self, sample: Sample, blocked: bool, shape_ok: bool) -> float:
    dt = self.dt
    v = sample.speed
    kph = v * 3.6
    self.learning = False
    self.clamped = 0
    self.held = ''
    lane_ok = sample.left_prob >= LINE_PROB_MIN and sample.right_prob >= LINE_PROB_MIN
    finite = (shape_ok and math.isfinite(sample.model_curvature) and abs(sample.model_curvature) <= LOW_CURVATURE_SANE and
              math.isfinite(v) and all(np.all(np.isfinite(np.asarray(a, dtype=float))) for a in
                                       (sample.lane_x, sample.left_y, sample.right_y, sample.path_x, sample.path_y)))
    car5 = car_offset(sample) if finite else None
    if car5 is not None and self.last_car is not None and abs(car5 - self.last_car) > LANE_JUMP:
      self.jump_hold = LANE_JUMP_HOLD_S
    self.last_car = car5
    jumped = self.jump_hold > 0.
    self.jump_hold = max(self.jump_hold - dt, 0.)
    if self.s_use is None:
      self.s_use = self.shift_target(kph)
    s_t = self.shift_target(kph)
    geo = geometry_low(sample, self.s_use) if finite else None
    c0 = centre(sample, 0.) if finite else None
    self.e0 = None if c0 is None else -c0[0]
    measured = finite and lane_ok and geo is not None and WIDTH_MIN <= geo[2] <= WIDTH_MAX and not jumped
    if not finite:
      self.bad += 1
    # on / off / hold
    target_g = None  # None: hold g as it is
    if not finite or blocked:
      target_g = 0.
      self.on_t = 0.
    elif kph < LOW_OFF_KPH:
      self.held = 'stopped'
      self.on_t = 0.
    elif not self.on and kph < LOW_ON_KPH:
      target_g = 0.
    else:
      self.on = True
      if not measured:
        self.held = 'lines'
        self.lost_t += dt
        self.on_t = 0.
        if self.lost_t > LOW_LOST_S:
          target_g = 0.
      elif not geo[3]:
        target_g = 0.
        self.lost_t = 0.
        self.on_t = 0.
      else:
        target_g = 1.
        self.lost_t = 0.
        self.on_t += dt
    if target_g is not None:
      ramp = LOW_LOST_RAMP_S if (self.held == 'lines' and target_g == 0.) else LOW_RAMP_S
      if target_g > self.g:
        self.g = min(self.g + dt / LOW_RAMP_S, 1.)
      elif target_g < self.g:
        self.g = max(self.g - dt / ramp, 0.)
        if self.g < 1e-9:
          self.g = 0.
    # outer sides on the shifted target (left = centre line side always, the curve outside above 0.5 m/s^2)
    outside = -math.copysign(1., sample.model_curvature) if (finite and abs(sample.model_curvature * v * v) > OUTSIDE_CURVE_ACCEL) else 0.
    if geo is not None:
      p = geo[4]  # model path point - lane centre at the lookahead (+ right)
      self.p_last = p
      # the bound takes p filtered (first order, LOW_CLAMP_TAU_S); the first frame after (re)engagement takes p as it is
      self.p_f = p if self.p_f is None else self.p_f + (p - self.p_f) * min(dt / LOW_CLAMP_TAU_S, 1.)
    pf = self.p_f
    if pf is not None:
      if s_t > 0. and pf - s_t < 0.:  # the target moved left past the centre: left is always an outer side
        s_t = max(pf, 0.)
        self.clamped = -1
      elif s_t < 0. and outside > 0. and pf - s_t > 0.:  # moved right past the centre to a right outside (left curve)
        s_t = min(pf, 0.)
        self.clamped = 1
    step = LOW_SHIFT_RATE * dt
    self.s_use += float(np.clip(s_t - self.s_use, -step, step))
    if pf is not None:  # the shift used inside the bound from the first frame, every frame: cut at once (regrows 1 cm/s above)
      if self.s_use > 0. and pf - self.s_use < 0.:
        self.s_use = max(pf, 0.)
        self.clamped = -1
      elif self.s_use < 0. and outside > 0. and pf - self.s_use > 0.:
        self.s_use = min(pf, 0.)
        self.clamped = 1
    # learn
    rc = road_curvature(sample) if measured else None
    lo_ok = kph >= LOW_LEARN_KPH_MIN and kph < LOW_LEARN_KPH_MAX
    if (measured and geo[3] and not blocked and lo_ok and self.on and target_g == 1. and self.on_t >= LOW_LEARN_DELAY_S and
        rc is not None and abs(rc) <= LOW_ROAD_CURVATURE_MAX and self.e0 is not None):
      e = self.e0
      w = band_weights(self.bands, kph)
      for k, wk in enumerate(w):
        if wk <= 0.:
          continue
        t_k = self.t_learn
        if self.t_grow:  # growing time constant: quick at first, slow once learned (like the sr learner)
          t_k = float(np.clip(LOW_T_GROW_BASE_S + LOW_T_GROW_GAIN * self.n[k], LOW_T_GROW_BASE_S, LOW_T_GROW_MAX_S))
        ds = wk * dt / t_k * e
        if self.clamped == -1 and ds > 0. or self.clamped == 1 and ds < 0.:
          continue  # no growth toward an outer side the shift is held at
        self.s[k] = float(np.clip(self.s[k] + ds, -LOW_SHIFT_MAX, LOW_SHIFT_MAX))
        self.n[k] += wk * dt
      self.learning = True
    self.at_cap = any(abs(x) >= LOW_SHIFT_MAX - 1e-9 for x in self.s)
    h = self.handover(kph)
    if self.g <= 0. or h <= 0. or self.s_use == 0.:
      self.dk = 0.
      return 0.
    look = lookahead(v)
    self.dk = float(-2. * self.g * h * self.s_use / look ** 2)
    return self.dk


def learned_values(record, car, key) -> tuple[list[float], list[float]] | None:
  """The saved s and n when the record is this version, car and model and every |s| is at most LOW_SHIFT_MAX, else None."""
  try:
    if (not isinstance(record, dict) or record.get("version") != LEARNED_VERSION or record.get("carFingerprint") != car or
        key is None or record.get("modelKey") != key):
      return None
    s = [float(x) for x in record["s"]]
    n = [float(x) for x in record["n"]]
  except Exception:
    return None
  bands = len(LOW_BANDS_KPH)
  if len(s) != bands or len(n) != bands:
    return None
  if not all(math.isfinite(x) and abs(x) <= LOW_SHIFT_MAX for x in s) or not all(math.isfinite(x) and x >= 0. for x in n):
    return None
  return s, n


class LaneCentering:
  """modeld: update_modeld() once per model frame after DesireHelper.update() and NavBlinker.update(), before
  AutoLaneChange.return_curvature(). Returns the curvature to add (exactly 0.0 when off). KOVA kova_lclowflag_1205: with
  steering.lane_centering_low on (low) and the model known (set_model_key()) the LowLearner part is added below 30 km/h,
  whatever steering.lane_centering is."""

  def __init__(self, params=None, setting: int | None = None, dt: float = DT_MDL, low: int | None = None,
               car: str | None = None, model_key: str | None = None):
    self.params = params
    self.fixed = setting
    self.setting = setting if setting is not None else (read_setting(params) if params is not None else SETTING_DEFAULT)
    self.poll_frame = 0
    self.dt = dt
    self.centering = Centering(dt)
    self.steer_hold_frames = int(round(DRIVER_STEER_HOLD_S / dt))
    self.change_hold_frames = int(round(LANE_CHANGE_HOLD_S / dt))
    self.steer_hold = 0  # frames left after the driver steered
    self.change_hold = 0  # frames left after a turn signal, a lane change, a return, a navigation turn signal or a desire
    self.state = State.off if self.setting != SETTING_ON else State.idle
    self.accel = 0.  # lateral acceleration added this frame (m/s^2, + right)
    self.reason = ""
    # steering.lane_centering_low: low fixes it (tests), else it is read with the setting above
    self.low_fixed = low
    self.low = low if low is not None else (read_low_setting(params) if params is not None else LOW_DEFAULT)
    self.car = car  # CarParams.carFingerprint: what was learned belongs to this car
    self.model_key: str | None = None  # model_key(): nothing is learned or used before modeld knows its model
    self.learner = LowLearner(dt)
    self.low_dk = 0.  # the curvature steering.lane_centering_low added this frame
    self.cond_reason = ""  # block_reason() without the setting above and latActive
    self.shape_ok = True  # the model output has its shape (update_modeld)
    self.stored: dict | None = None  # the record last read or saved (LEARNED_PARAM)
    self.stored_read = False
    self.save_frames = 0
    self.save_every = int(round(LOW_SAVE_S / dt))
    self.was_lat = False
    if model_key is not None:
      self.set_model_key(model_key)

  def poll_setting(self) -> None:
    if self.params is None or (self.fixed is not None and self.low_fixed is not None):
      return
    self.poll_frame += 1
    if self.poll_frame >= SETTING_POLL_FRAMES:
      self.poll_frame = 0
      if self.fixed is None:
        self.setting = read_setting(self.params)
      if self.low_fixed is None:
        self.set_low(read_low_setting(self.params))

  def low_active(self) -> bool:
    """steering.lane_centering_low runs: the setting on and the model known."""
    return self.low == SETTING_ON and self.model_key is not None

  def set_low(self, value: int) -> None:
    if value != SETTING_ON and self.low == SETTING_ON:
      self.learner.disengage()  # 0 at once; what was learned stays (not saved with the setting off)
      self.low_dk = 0.
    self.low = value

  def stored_record(self):
    """LEARNED_PARAM as read once (or as last saved), None when there is none or it cannot be read."""
    if not self.stored_read:
      self.stored_read = True
      try:
        self.stored = self.params.get(LEARNED_PARAM) if self.params is not None else None
      except Exception:
        self.stored = None
    return self.stored

  def set_model_key(self, key: str | None) -> None:
    """modeld: the model it runs (model_key()). Another model saves what the last one learned, then takes what was learned
    with this one on this car (LEARNED_PARAM, learned_values()) or starts from 0; None learns and uses nothing."""
    if key == self.model_key:
      return
    self.save_learned()
    self.model_key = key
    saved = learned_values(self.stored_record(), self.car, key) if key is not None else None
    s, n = saved if saved is not None else (None, None)
    self.learner = LowLearner(self.dt, s=s, n=n)
    self.low_dk = 0.
    self.save_frames = 0

  def learned_record(self) -> dict:
    return {"version": LEARNED_VERSION, "carFingerprint": self.car, "modelKey": self.model_key,
            "s": [float(x) for x in self.learner.s], "n": [float(x) for x in self.learner.n]}

  def save_learned(self) -> None:
    """LEARNED_PARAM (sr learner style): nothing with the setting off, without a model or when nothing changed."""
    if self.params is None or self.low != SETTING_ON or self.model_key is None:
      return
    record = self.learned_record()
    if record == self.stored_record():
      return
    try:
      self.params.put(LEARNED_PARAM, record)
    except Exception:
      return
    self.stored = record

  def store_tick(self, lat_active: bool) -> None:
    """Every frame steering.lane_centering_low runs: saves every LOW_SAVE_S and when steering ends."""
    self.save_frames += 1
    if self.save_frames >= self.save_every or (self.was_lat and not lat_active):
      self.save_frames = 0
      self.save_learned()
    self.was_lat = lat_active

  @staticmethod
  def condition_reason(i: Inputs, change_held: bool, steer_held: bool) -> str:
    """The KOVA condition alone (no setting, no latActive) with the holds counted by block_reason()."""
    if i.returning:
      return "returning"
    if i.lane_change or i.auto_lane_change:
      return "lane_change"
    if i.driver_blinker:
      return "blinker"
    if i.nav_turn_signal:
      return "nav_turn_signal"
    if i.desire >= DESIRE_MIN:
      return "desire"
    if change_held:
      return "lane_change_hold"
    if i.steering_pressed:
      return "steering"
    if steer_held:
      return "steering_hold"
    return ""

  def block_reason(self, i: Inputs) -> str:
    """The KOVA condition that blocks the correction this frame ('' none), with the holds after it."""
    # the holds count the frames after the condition: DRIVER_STEER_HOLD_S = 20 frames blocked after the last pressed one
    steer_held = False
    if i.steering_pressed:
      self.steer_hold = self.steer_hold_frames
    elif self.steer_hold > 0:
      self.steer_hold -= 1
      steer_held = True
    change = (i.driver_blinker or i.lane_change or i.auto_lane_change or i.returning or i.nav_turn_signal or
              i.desire >= DESIRE_MIN)
    change_held = False
    if change:
      self.change_hold = self.change_hold_frames
    elif self.change_hold > 0:
      self.change_hold -= 1
      change_held = True
    self.cond_reason = self.condition_reason(i, change_held, steer_held)
    if self.setting != SETTING_ON:
      return "off"
    if not i.lat_active:
      return "lat"
    return self.cond_reason

  def step(self, i: Inputs) -> float:
    base = self.step_base(i)
    if not self.low_active():
      return base
    out = self.step_low(i, base)
    self.store_tick(i.lat_active)
    return out

  def step_base(self, i: Inputs) -> float:
    """steering.lane_centering (from 30 km/h)."""
    self.reason = self.block_reason(i)
    if self.setting != SETTING_ON or not i.lat_active:
      # carrot resets the centring outside laneless lateral control; the setting off zeroes it at once too
      self.centering = Centering(self.dt)
      self.accel = 0.
      self.state = State.off if self.setting != SETTING_ON else State.idle
      return 0.
    sample = Sample(strength=1.0, allowed=self.reason == "", speed=i.v_ego, model_curvature=i.model_curvature,
                    lane_x=i.lane_x, left_y=i.left_y, right_y=i.right_y, left_prob=i.left_prob, right_prob=i.right_prob,
                    path_x=i.path_x, path_y=i.path_y, memo=i.memo)
    correction = self.centering.update(sample)
    if not math.isfinite(correction):
      self.centering = Centering(self.dt)
      correction = 0.
    self.accel = correction * max(i.v_ego, MIN_SPEED) ** 2
    if self.centering.acting and self.centering.blend > 0.:
      self.state = State.active
    elif self.centering.blend > 0.:
      self.state = State.fading
    else:
      self.state = State.idle
    return float(correction)

  def step_low(self, i: Inputs, base: float) -> float:
    """steering.lane_centering_low on top of base (the prototype LaneCenteringL.step, mode 'LA')."""
    if not i.lat_active:
      self.learner.disengage()
      self.low_dk = 0.
      return base
    sample = Sample(strength=1.0, allowed=True, speed=i.v_ego, model_curvature=i.model_curvature, lane_x=i.lane_x,
                    left_y=i.left_y, right_y=i.right_y, left_prob=i.left_prob, right_prob=i.right_prob, path_x=i.path_x,
                    path_y=i.path_y, memo=i.memo)
    dk = self.learner.update(sample, self.cond_reason != "", self.shape_ok)
    if not math.isfinite(dk):
      self.learner.disengage()
      dk = 0.
    self.low_dk = dk
    if dk == 0.:
      return base
    if self.learner.g > 0.:
      self.state = State.active
    return float(base + dk)

  def update_modeld(self, sm, model, CS, lane_change_state, alc, v_ego: float, kova_meta=None) -> float:
    """model: this frame's modelV2 builder (action, laneLines, position, meta filled); CS: carState with the lamp openpilot
    lights taken out (NavBlinker.driver_blinkers); alc: AutoLaneChange after DesireHelper.update(); kova_meta: this frame's
    kovaModelMeta builder (its kovaTurnSignal; kova_up10_1215 5부 B), model.meta-like objects in tests when None."""
    self.poll_setting()
    if self.setting != SETTING_ON and not self.low_active():
      return self.step_off()
    if len(model.laneLines) < 3 or len(model.laneLineProbs) < 3:
      return self.step_off(lat_active=bool(sm["carControl"].latActive))
    # steering.lane_centering_low: broken model output ramps it out over 3 s (as the prototype replay checked it)
    self.shape_ok = model_shape_ok(model) if self.low_active() else True
    return self.step(self.model_inputs(sm, model, CS, lane_change_state, alc, v_ego, kova_meta))

  @staticmethod
  def model_inputs(sm, model, CS, lane_change_state, alc, v_ego: float, kova_meta=None) -> Inputs:
    """This frame's Inputs (update_modeld's arguments; kova_id4laneguard_1224: lane_guard reads the same)."""
    from openpilot.cereal import log
    meta = model.meta
    lines = model.laneLines
    probs = list(model.laneLineProbs)
    desire_state = list(meta.desireState)
    return Inputs(
      lat_active=bool(sm["carControl"].latActive),
      v_ego=float(v_ego),
      steering_pressed=bool(CS.steeringPressed),
      driver_blinker=bool(CS.leftBlinker or CS.rightBlinker),
      lane_change=lane_change_state != log.LaneChangeState.off,
      auto_lane_change=getattr(alc, "active_dir", log.LaneChangeDirection.none) != log.LaneChangeDirection.none,
      # kova_lcsettle_1204: the new-lane settle after a crossing steers the car like a return; it waits the same way
      returning=bool(getattr(alc, "returning", False) or getattr(alc, "settling", False)),
      # kova_up10_1215 5부 B: kovaModelMeta's (modeld); a model message alone has none (as the field's default)
      nav_turn_signal=getattr(meta if kova_meta is None else kova_meta, "kovaTurnSignal", custom.KovaTurnSignal.none) !=
      custom.KovaTurnSignal.none,
      desire=float(sum(desire_state[1:5])) if len(desire_state) >= 5 else 0.,
      model_curvature=float(model.action.desiredCurvature),
      lane_x=_arr(lines[1].x), left_y=_arr(lines[1].y), right_y=_arr(lines[2].y),
      left_prob=float(probs[1]), right_prob=float(probs[2]),
      path_x=_arr(model.position.x), path_y=_arr(model.position.y),
      memo={},  # KOVA kova_cpuopt4_1207: one per model frame (Sample.memo)
    )

  def step_off(self, lat_active: bool = False) -> float:
    self.centering = Centering(self.dt)
    self.accel = 0.
    self.reason = "off" if self.setting != SETTING_ON else ("lat" if not lat_active else "no_lines")
    self.state = State.off if self.setting != SETTING_ON else State.idle
    return 0.

  def publish(self, meta) -> None:
    """kovaModelMeta.kovaLaneCentering / kovaLaneCenteringAccel (kova_up10_1215 5부 B: were modelV2.meta)."""
    meta.kovaLaneCentering = STATE_NAMES[self.state]
    meta.kovaLaneCenteringAccel = float(self.accel)


def corrected_curvature(model_curvature: float, correction: float) -> float:
  """modelV2.action.desiredCurvature with the correction; the model curvature itself (untouched) with none."""
  if correction == 0.:
    return model_curvature
  return float(model_curvature + correction)


class CenteringIcon:
  """controlsd: hudControl.laneCentering for the cluster LKA icon while openpilot steers, "steering with the lane lines
  seen" (kova_lkaicona_1203, janpoo 12/03 10:35 plan A). Green after lines_seen (kovapilot/hud/lane_display.py
  lka_icon_lines_seen: both lane lines next to the car above 0.5) held for more than ICON_HOLD_S, gray after it was off
  for more than ICON_HOLD_S (a shorter change keeps the colour); gray from the start of steering, off at once without
  steering. It reads neither steering.lane_centering nor this correction: the same with the setting on or off. The name
  stays with the hudControl field (opendbc reads laneCentering)."""

  def __init__(self, dt: float = DT_CTRL):
    self.frames = int(round(ICON_HOLD_S / dt))
    self.green = False
    self.count = 0

  def update(self, steering: bool, lines_seen: bool) -> bool:
    if not steering:
      self.green, self.count = False, 0
      return False
    if lines_seen != self.green:
      self.count += 1
      if self.count > self.frames:
        self.green, self.count = lines_seen, 0
    else:
      self.count = 0
    return self.green
