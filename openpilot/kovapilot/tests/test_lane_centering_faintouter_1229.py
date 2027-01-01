"""KOVA kova_rampfix_1229 (janpoo 2026-12-29 08:41:33 '1 고치고 바로올려줘'): lane centering counts the lane lines as sure in
a curve whose outer line alone is faint (lane_centering.offsets(), outer_line_faint()).

On the 12/29 07:51 ramp (right, radius 53-58 m, 42-44 km/h) the model drew the outer (left) line at probability 0.33 and the
inner one at 0.91, 3.1-3.2 m apart, and its path cut 0.8 m inside 10 m ahead: the two-line 0.5 test, the 80 m radius limit
and the 0.9 m path limit held the correction off (on in 6 % of the frames) while the car stayed 1.05-1.25 m inside. In a
curve (the road's lateral acceleration, |model curvature| x v^2, over OUTSIDE_CURVE_ACCEL) with the inner line (the side the
model curves to) at FAINT_OUTER_INNER_PROB or more, the outer one at FAINT_OUTER_OUTER_PROB or more and the lane 5 m ahead
FAINT_OUTER_WIDTH_MIN..FAINT_OUTER_WIDTH_MAX wide, offsets() now counts the lines as sure: the 0.5 test passes and the sure
numbers hold (radius 50 m, path 2.0 m, car 1.5 m), the cap, the smoothing and the rate as they are. Hand-made curves only
(no logs): 1 every bound blocks just outside and passes just inside 2 the 07:51 shape gets the correction toward the lane
centre (the outside) within the cap 3 left and right curves mirror 4 a faint inner line with a strong outer one stays
blocked 5 both lines sure, a straight road, a gentle curve and every frame the old code took give the same bytes as the old
code (offsets() and LaneCentering) 6 every other limit still holds 7 below 30 km/h nothing changes 8 the memo changes
nothing 9 the numbers. 'The old code' is _old_offsets() below: 8d598ced1 offsets() as it was.

KOVA: 바깥 선만 흐린 꽉 도는 굽이(안쪽 선 0.6↑·바깥 선 0.2↑·차 앞 5 m 폭 2.8~3.8 m·옆가속 0.5 넘음)도 '두 선 확실'로 셈 —
손으로 만든 굽이로 1~9 (옛 코드 = 아래 _old_offsets(), 8d598ced1 offsets() 그대로)."""
import dataclasses
import math

import numpy as np
import pytest

from openpilot.kovapilot.lateral import lane_centering as lc
from openpilot.kovapilot.lateral.lane_centering import Inputs, LaneCentering, Sample, State

T_IDXS = np.array([10. * (i / 32.) ** 2 for i in range(33)])  # modelV2.position: 10 s on this time grid
X_IDXS = np.array([192. * (i / 32.) ** 2 for i in range(33)])  # modelV2.laneLines x
MODEL_KEY = "local:" + "0" * 64
# the 12/29 07:51 ramp (right, its middle 07:51:39-46): inner line 0.91, outer 0.33, 3.15 m wide, radius 56 m, 43 km/h, the
# car 1.05 m inside the lane centre, the model path 0.78 m inside from 10 m ahead
RAMP = {"radius": 56., "kph": 43., "cut": 0.78, "car_in": 1.05, "width": 3.15, "inner": 0.91, "outer": 0.33}


def _old_offsets(sample):
  """8d598ced1 lane_centering.offsets() as it was: the 0.5 line test on both lines, 'sure' only with both at 0.6."""
  sure = sample.left_prob >= lc.CONFIDENT_PROB and sample.right_prob >= lc.CONFIDENT_PROB
  curvature_max = lc.CURVATURE_MAX_CONFIDENT if sure else lc.CURVATURE_MAX
  if (not sample.allowed or sample.speed < lc.MIN_SPEED or abs(sample.model_curvature) > curvature_max or
      sample.left_prob < lc.LINE_PROB_MIN or sample.right_prob < lc.LINE_PROB_MIN):
    return None
  near = lc.centre(sample, lc.CAR_POINT)
  car = lc.car_offset(sample)
  look = lc.lookahead(sample.speed)
  far = lc.centre(sample, look)
  point = lc.path_ahead(sample, look)
  if near is None or car is None or far is None or point is None:
    return None
  width = near[1]
  path = far[0] - point
  curve = min(lc.curve_accel(sample) / lc.CURVE_FULL, 1.)
  if sure:
    path_max = lc.PATH_OFFSET_MAX + (lc.PATH_OFFSET_MAX_CONFIDENT - lc.PATH_OFFSET_MAX) * curve
    car_max = lc.CAR_OFFSET_MAX + (lc.CAR_OFFSET_MAX_CONFIDENT - lc.CAR_OFFSET_MAX) * curve
  else:
    path_max = lc.PATH_OFFSET_MAX + (lc.PATH_OFFSET_MAX_CURVE - lc.PATH_OFFSET_MAX) * curve
    car_max = lc.CAR_OFFSET_MAX
  if lc.WIDTH_MIN <= width <= lc.WIDTH_MAX and abs(car) <= car_max and abs(path) <= path_max:
    return car, path
  return None


def ramp(radius, kph, cut=0., car_in=0., width=3.5, inner=0.9, outer=0.9, curvature=None):
  """A curve of `radius` m (+ right, - left, math.inf straight) at `kph`: the lane lines `width` apart around the lane centre
  circle, the inner one (the side it curves to; the right one on a straight road) at probability `inner`, the outer at
  `outer`, the model path driven 10 s at that speed on the same circle and `cut` m to the inside from 10 m ahead on; car_in
  moves the car that much inside the lane centre (lanes and path together). curvature: the model's (default 1 / radius)."""
  v = kph / 3.6
  side = 1. if radius > 0 else -1.
  r = abs(radius)
  s = v * T_IDXS
  if math.isfinite(r):
    theta = s / r
    px, py = r * np.sin(theta), side * r * (1. - np.cos(theta))
    centre = side * (r - np.sqrt(np.maximum(r * r - X_IDXS * X_IDXS, 0.)))
  else:
    px, py = s.copy(), np.zeros_like(s)
    centre = np.zeros_like(X_IDXS)
  shift = -car_in * side
  centre = centre + shift
  py = py + side * cut * np.minimum(px / 10., 1.) + shift
  left_prob, right_prob = (outer, inner) if side > 0 else (inner, outer)
  return Sample(strength=1., allowed=True, speed=v, model_curvature=side / r if curvature is None else curvature,
                lane_x=X_IDXS.copy(), left_y=centre - width / 2., right_y=centre + width / 2., left_prob=left_prob,
                right_prob=right_prob, path_x=px, path_y=py)


def faint(side=1., **kw):
  """The 07:51 shape on that side (+1 right, -1 left), with these changes."""
  args = dict(RAMP)
  args.update(kw)
  args["radius"] = side * abs(args["radius"])
  return ramp(**args)


def faint_ay(side, ay, **kw):
  """The 07:51 lines (car and path 0.3 m inside) at 43 km/h on the curve whose road lateral acceleration is ay m/s^2."""
  v = 43. / 3.6
  return faint(side, radius=v * v / ay, cut=0.3, car_in=0.3, **kw)


def inputs(s, memo=True):
  return Inputs(lat_active=True, v_ego=s.speed, steering_pressed=False, driver_blinker=False, lane_change=False,
                auto_lane_change=False, returning=False, nav_turn_signal=False, desire=0., model_curvature=s.model_curvature,
                lane_x=s.lane_x, left_y=s.left_y, right_y=s.right_y, left_prob=s.left_prob, right_prob=s.right_prob,
                path_x=s.path_x, path_y=s.path_y, memo={} if memo else None)


def run(samples, low=0, model_key=None, learned=None):
  """LaneCentering (steering.lane_centering on) over these model frames: per frame the curvature added, the lateral
  acceleration, the state, the reason and the low-speed part (learned: its learned shift per band)."""
  centring = LaneCentering(setting=lc.SETTING_ON, low=low, car="HYUNDAI_IONIQ_9", model_key=model_key)
  if learned is not None:
    centring.learner = lc.LowLearner(centring.dt, s=learned)
  out = []
  for s in samples:
    k = centring.step(inputs(s))
    out.append((k, centring.accel, centring.state, centring.reason, centring.low_dk))
  return out


SIDES = pytest.mark.parametrize("side", [1., -1.], ids=["right", "left"])


# *** 1 every bound: blocked just outside, passes just inside (the old code blocks them all: the outer line under 0.5) ***

BOUNDS = [
  # (what, changes from the 07:51 lines with the car and the path 0.3 m inside, found)
  ("outer line 0.19", {"outer": 0.19}, False),
  ("outer line 0.21", {"outer": 0.21}, True),
  ("inner line 0.59", {"inner": 0.59}, False),
  ("inner line 0.61", {"inner": 0.61}, True),
  ("lane 2.79 m wide", {"width": 2.79}, False),
  ("lane 2.81 m wide", {"width": 2.81}, True),
  ("lane 3.79 m wide", {"width": 3.79}, True),
  ("lane 3.81 m wide", {"width": 3.81}, False),
  ("road lateral acceleration 0.49 m/s^2", {"ay": 0.49}, False),
  ("road lateral acceleration 0.51 m/s^2", {"ay": 0.51}, True),
]


@SIDES
@pytest.mark.parametrize(("what", "kw", "found"), BOUNDS, ids=[case[0] for case in BOUNDS])
def test_every_bound_blocks_just_outside_and_passes_just_inside(what, kw, found, side):
  kw = dict(kw)
  ay = kw.pop("ay", None)
  s = faint_ay(side, ay, **kw) if ay is not None else faint(side, cut=0.3, car_in=0.3, **kw)
  assert _old_offsets(s) is None, what
  got = lc.offsets(s)
  assert (got is not None) == found, (what, got)
  if found:
    car, path = got
    assert car * side < 0. and path * side < 0., (what, got)  # the lane centre is to the outside of the car and the path
    assert repr(got) == repr((lc.car_offset(s), lc.centre(s, lc.lookahead(s.speed))[0] - lc.path_ahead(s, lc.lookahead(s.speed))))


# *** 2 the 07:51 shape: the correction toward the lane centre (the outside of the curve), within the cap ***

@SIDES
def test_the_0751_ramp_shape_gets_the_correction_toward_the_lane_centre_within_the_cap(side, monkeypatch):
  s = faint(side)
  assert _old_offsets(s) is None  # 07:51: held off
  car, path = lc.offsets(s)
  assert car == pytest.approx(-1.05 * side, abs=0.02) and path == pytest.approx(-0.78 * side, abs=0.06)
  frames = [s] * 80  # 4 s
  new = run(frames)
  cap = lc.ACCEL_MAX + lc.CURVE_CAP_GAIN * lc.curve_accel(s)
  assert all(state == State.active and reason == "" for _, _, state, reason, _ in new)
  assert all(k * side < 0. and accel * side < 0. for k, accel, _, _, _ in new)  # toward the outside: the lane centre
  assert max(abs(accel) for _, accel, _, _, _ in new) <= cap
  assert abs(new[-1][1]) > 0.3  # most of the way to the cap within 4 s
  monkeypatch.setattr(lc, "offsets", _old_offsets)
  old = run(frames)
  assert all(k == 0. and accel == 0. and state == State.idle for k, accel, state, _, _ in old)


# *** 3 left and right curves mirror ***

MIRROR = {
  "07:51": {},
  "outer line 0.21": {"outer": 0.21, "cut": 0.3, "car_in": 0.3},
  "lane 3.79 m wide": {"width": 3.79, "cut": 0.5, "car_in": 0.6},
  "radius 51 m at 40 km/h": {"radius": 51., "kph": 40.},
}


@pytest.mark.parametrize("name", sorted(MIRROR))
def test_left_and_right_curves_mirror(name):
  right, left = faint(1., **MIRROR[name]), faint(-1., **MIRROR[name])
  r, lf = lc.offsets(right), lc.offsets(left)
  assert r is not None and lf is not None, name
  assert lf[0] == pytest.approx(-r[0], rel=0., abs=1e-12) and lf[1] == pytest.approx(-r[1], rel=0., abs=1e-12)
  out_r, out_l = run([right] * 60), run([left] * 60)
  for a, b in zip(out_r, out_l, strict=True):
    assert b[0] == pytest.approx(-a[0], rel=0., abs=1e-14) and b[1] == pytest.approx(-a[1], rel=0., abs=1e-12)
    assert a[2] == b[2] == State.active


# *** 4 a faint inner line with a strong outer one stays blocked, as before ***

@SIDES
def test_a_faint_inner_line_with_a_strong_outer_one_stays_blocked(side, monkeypatch):
  s = faint(side, inner=0.33, outer=0.91)
  assert lc.offsets(s) is None and _old_offsets(s) is None
  for inner, outer in ((0.59, 0.91), (0.33, 0.61), (0.45, 0.45), (0.19, 0.95)):
    t = faint(side, inner=inner, outer=outer, cut=0.3, car_in=0.3)
    assert lc.offsets(t) is None and _old_offsets(t) is None, (inner, outer)
  new = run([s] * 60)
  assert all(k == 0. for k, *_ in new)
  monkeypatch.setattr(lc, "offsets", _old_offsets)
  assert repr(run([s] * 60)) == repr(new)


# *** 5 both lines sure, a straight road, a gentle curve, every frame the old code took: the old bytes ***

SAME = {
  # both lines sure: as before, with their limits
  "sure 07:51 both lines 0.91": {"radius": 56., "kph": 43., "cut": 0.78, "car_in": 1.05, "width": 3.15, "inner": 0.91, "outer": 0.91},
  "sure left 0.6 and 0.6": {"radius": -60., "kph": 40., "cut": 0.8, "car_in": 0.5, "inner": 0.6, "outer": 0.6},
  "sure radius 49 m": {"radius": 49., "kph": 40., "cut": 0.8, "inner": 0.95, "outer": 0.7},
  "sure path 2.1 m": {"radius": 60., "kph": 40., "cut": 2.1},
  "sure car 1.55 m": {"radius": -60., "kph": 40., "car_in": 1.55},
  "sure gentle": {"radius": 300., "kph": 60., "cut": 0.3, "car_in": 0.2, "inner": 0.99, "outer": 0.98},
  # unsure lines whose inner one is under 0.6: as before
  "unsure 0.55 and 0.55 radius 85 m": {"radius": 85., "kph": 50., "cut": 0.5, "inner": 0.55, "outer": 0.55},
  "inner 0.59 outer 0.55 radius 100 m": {"radius": -100., "kph": 60., "cut": 0.5, "inner": 0.59, "outer": 0.55},
  # a straight road, any lines
  "straight inner 0.91 outer 0.33": {"radius": math.inf, "kph": 70., "cut": 0.3, "car_in": 0.3, "width": 3.15, "inner": 0.91,
                                     "outer": 0.33},
  "straight inner 0.33 outer 0.91": {"radius": -math.inf, "kph": 70., "cut": 0.3, "car_in": -0.3, "width": 3.15, "inner": 0.33,
                                     "outer": 0.91},
  "straight both 0.9": {"radius": math.inf, "kph": 70., "cut": 0.3, "car_in": 0.3},
  "straight both 0.5": {"radius": math.inf, "kph": 50., "cut": 0.2, "inner": 0.5, "outer": 0.5},
  "straight 0.95 and 0.19": {"radius": math.inf, "kph": 50., "cut": 0.2, "inner": 0.95, "outer": 0.19},
  # a gentle curve under 0.5 m/s^2 with the outer line faint: blocked as before
  "gentle 0.45 m/s^2 outer 0.33": {"radius": (43. / 3.6) ** 2 / 0.45, "kph": 43., "cut": 0.3, "car_in": 0.3, "width": 3.15,
                                   "inner": 0.91, "outer": 0.33},
}


@pytest.mark.parametrize("name", sorted(SAME))
def test_both_lines_sure_a_straight_road_and_a_gentle_curve_give_the_old_bytes(name, monkeypatch):
  s = ramp(**SAME[name])
  assert repr(lc.offsets(s)) == repr(_old_offsets(s)), name
  frames = [s] * 60
  new = run(frames)
  monkeypatch.setattr(lc, "offsets", _old_offsets)
  assert repr(run(frames)) == repr(new), name


def test_the_same_bytes_cases_include_frames_the_correction_acts_in():
  found = [name for name, kw in SAME.items() if _old_offsets(ramp(**kw)) is not None]
  assert len(found) >= 6, found


def test_every_frame_the_old_code_took_keeps_its_bytes_and_the_new_ones_are_faint_outer_curves():
  rng = np.random.default_rng(1229)
  radii = [40., 45., 49., 52., 56., 65., 79., 81., 100., 150., 280., 300., 600., 2000., math.inf]
  took = new_only = 0
  for _ in range(3000):
    side = 1. if rng.random() < 0.5 else -1.
    radius = side * radii[int(rng.integers(len(radii)))]
    probs = rng.uniform(0., 1., 2) if rng.random() < 0.3 else np.array([rng.uniform(0.5, 1.), rng.uniform(0.1, 0.7)])
    s = ramp(radius, float(rng.uniform(25., 90.)), cut=float(rng.uniform(-2.2, 2.2)), car_in=float(rng.uniform(-1.7, 1.7)),
             width=float(rng.uniform(2.5, 4.5)), inner=float(probs[0]), outer=float(probs[1]))
    old, new = _old_offsets(s), lc.offsets(s)
    if old is not None:
      took += 1
      assert repr(new) == repr(old)  # a frame the old code took: the same bytes
    elif new is not None:
      new_only += 1
      ay = abs(s.model_curvature) * s.speed ** 2
      inner, outer = (s.right_prob, s.left_prob) if s.model_curvature > 0. else (s.left_prob, s.right_prob)
      width = lc.centre(s, lc.CAR_POINT)[1]
      assert ay > 0.5 and inner >= 0.6 and outer >= 0.2 and 2.8 <= width <= 3.8, (ay, inner, outer, width)
      assert not (s.left_prob >= 0.6 and s.right_prob >= 0.6)
  assert took > 100 and new_only > 20, (took, new_only)


# *** 6 every other limit still holds in a faint outer curve (the sure numbers) ***

LIMITS = [
  ("radius 49 m", {"radius": 49., "kph": 40.}, False),
  ("radius 51 m", {"radius": 51., "kph": 40.}, True),
  ("car 1.55 m inside", {"car_in": 1.55}, False),
  ("car 1.45 m inside", {"car_in": 1.45}, True),
  ("path 2.1 m inside", {"cut": 2.1}, False),
  ("path 1.9 m inside", {"cut": 1.9}, True),
  ("29.9 km/h", {"kph": 29.9}, False),
  ("30.1 km/h", {"kph": 30.1}, True),
]


@SIDES
@pytest.mark.parametrize(("what", "kw", "found"), LIMITS, ids=[case[0] for case in LIMITS])
def test_every_other_limit_still_holds_in_a_faint_outer_curve(what, kw, found, side):
  s = faint(side, **kw)
  assert _old_offsets(s) is None, what
  assert (lc.offsets(s) is not None) == found, (what, lc.offsets(s))
  assert lc.offsets(dataclasses.replace(s, allowed=False)) is None, what  # the KOVA conditions as before


# *** 7 below 30 km/h (geometry_low(), steering.lane_centering_low): nothing changes ***

def test_below_30_kph_nothing_changes(monkeypatch):
  s = faint(1., kph=25., cut=0.3, car_in=0.3)
  assert lc.offsets(s) is None and _old_offsets(s) is None
  straight = ramp(math.inf, 20.)
  frames = [straight] * 100 + [s] * 80 + [faint(-1., kph=27., cut=0.3, car_in=0.3)] * 40 + [straight] * 40
  learned = [-0.2, -0.2, -0.2]
  new = run(frames, low=1, model_key=MODEL_KEY, learned=learned)
  assert any(frame[4] != 0. for frame in new)  # the low-speed part acts in these frames
  monkeypatch.setattr(lc, "offsets", _old_offsets)
  assert repr(run(frames, low=1, model_key=MODEL_KEY, learned=learned)) == repr(new)


# *** 8 the memo (kova_cpuopt4_1207: once per frame) changes nothing ***

def test_the_memo_changes_nothing():
  for s in (faint(1.), faint(-1.), faint(1., width=3.81), faint_ay(1., 0.51), faint_ay(-1., 0.49), faint(-1., outer=0.19)):
    plain = dataclasses.replace(s, memo=None)
    memo = dataclasses.replace(s, memo={})
    first = repr(lc.offsets(memo))
    assert repr(lc.offsets(plain)) == first == repr(lc.offsets(memo))  # the second call reads the memo


# *** 9 the numbers: the ones shown to janpoo (kova_rampin_1229 RESULT 3, ①A1), the sure numbers as they are ***

def test_the_numbers():
  assert (lc.FAINT_OUTER_INNER_PROB, lc.FAINT_OUTER_OUTER_PROB) == (0.6, 0.2)
  assert (lc.FAINT_OUTER_WIDTH_MIN, lc.FAINT_OUTER_WIDTH_MAX) == (2.8, 3.8)
  assert lc.OUTSIDE_CURVE_ACCEL == 0.5
  assert (lc.CONFIDENT_PROB, lc.LINE_PROB_MIN, lc.CURVATURE_MAX, lc.CURVATURE_MAX_CONFIDENT) == (0.6, 0.5, 1. / 80., 1. / 50.)
  assert (lc.PATH_OFFSET_MAX_CONFIDENT, lc.CAR_OFFSET_MAX_CONFIDENT, lc.ACCEL_MAX, lc.CURVE_CAP_GAIN) == (2.0, 1.5, 0.15, 0.15)
