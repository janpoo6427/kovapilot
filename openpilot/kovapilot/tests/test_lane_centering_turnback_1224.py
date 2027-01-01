"""KOVA kova_rampinA_1224 (janpoo 2026-12-24 06:48:29 'A로하자'): lane centering finds its lookahead point on a model path
that turns back (lane_centering.offsets(), path_ahead(), turn_back_end()).

The model's path (modelV2.position) is 10 s on a time grid: in a tight ramp curve (12/24 06:11 and 06:13, radius 55-62 m,
36-46 km/h) it bends past 90 degrees, its x turns back and offsets() refused the whole path, though the lookahead point
(20-24 m there) lies before the turn. Hand-made paths only (no logs): 1 a 60 m radius curve at 40 km/h gets the correction
the old code did not give 2 a turned-back part shorter than the lookahead still gives none 3 a path whose x increases all
along (straight, radius 90-300 m) gives the same bytes as the old code (offsets() and LaneCentering) 4 a stop ahead (x stops
or wobbles) and other paths that do not bend round still give none 5 below 30 km/h (geometry_low()) nothing changes 6 every
other limit still holds on a path that turns back 7 the memo changes nothing. 'The old code' is _old_offsets() below:
e0dfacd41 offsets() as it was (the lookahead point by path_at() on the whole path; path_at() itself did not change).

KOVA: 10초 경로가 90° 넘게 돌아 x 가 되돌아도 20~24 m 앞 점은 되돌기 전 부분에서 찾음 — 손으로 만든 경로로 1~7
(옛 코드 = 아래 _old_offsets(), e0dfacd41 offsets() 그대로)."""
import dataclasses
import math

import numpy as np
import pytest

from openpilot.kovapilot.lateral import lane_centering as lc
from openpilot.kovapilot.lateral.lane_centering import Inputs, LaneCentering, Sample, State

T_IDXS = np.array([10. * (i / 32.) ** 2 for i in range(33)])  # modelV2.position: 10 s on this time grid
X_IDXS = np.array([192. * (i / 32.) ** 2 for i in range(33)])  # modelV2.laneLines x
WIDTH = 3.5
MODEL_KEY = "local:" + "0" * 64


def _old_offsets(sample):
  """e0dfacd41 lane_centering.offsets() as it was: the lookahead point by path_at() on the whole path."""
  sure = sample.left_prob >= lc.CONFIDENT_PROB and sample.right_prob >= lc.CONFIDENT_PROB
  curvature_max = lc.CURVATURE_MAX_CONFIDENT if sure else lc.CURVATURE_MAX
  if (not sample.allowed or sample.speed < lc.MIN_SPEED or abs(sample.model_curvature) > curvature_max or
      sample.left_prob < lc.LINE_PROB_MIN or sample.right_prob < lc.LINE_PROB_MIN):
    return None
  near = lc.centre(sample, lc.CAR_POINT)
  car = lc.car_offset(sample)
  look = lc.lookahead(sample.speed)
  far = lc.centre(sample, look)
  point = lc.path_at(sample, look)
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


def ramp(radius, kph, cut=0., car_in=0., width=WIDTH, probs=(0.9, 0.9), curvature=None, path_radius=None):
  """A curve of `radius` m (+ right, - left, math.inf straight) at `kph`: the lane lines `width` apart around the lane
  centre circle, the model path driven 10 s at that speed on the circle of `path_radius` (default the same) and `cut` m to
  the inside from 10 m ahead on; car_in moves the car that much inside the lane centre (lanes and path together).
  curvature: the model's (default 1 / radius)."""
  v = kph / 3.6
  side = 1. if radius > 0 else -1.
  r = abs(radius)
  pr = abs(path_radius) if path_radius is not None else r
  s = v * T_IDXS
  if math.isfinite(pr):
    theta = s / pr
    px, py = pr * np.sin(theta), side * pr * (1. - np.cos(theta))
  else:
    px, py = s.copy(), np.zeros_like(s)
  shift = -car_in * side
  centre = side * (r - np.sqrt(np.maximum(r * r - X_IDXS * X_IDXS, 0.))) if math.isfinite(r) else np.zeros_like(X_IDXS)
  centre = centre + shift
  py = py + side * cut * np.minimum(px / 10., 1.) + shift
  return Sample(strength=1., allowed=True, speed=v, model_curvature=side / r if curvature is None else curvature,
                lane_x=X_IDXS.copy(), left_y=centre - width / 2., right_y=centre + width / 2., left_prob=probs[0],
                right_prob=probs[1], path_x=px, path_y=py)


def stop_path(kph, t_stop, radius=math.inf, wobble=0., lateral=0.):
  """A stop ahead: the model path slows to 0 at t_stop (x stops), then wobbles +-wobble m in x and +-lateral m in y."""
  v = kph / 3.6
  t = np.minimum(T_IDXS, t_stop)
  s = v * t - v * t * t / (2. * t_stop)
  base = ramp(radius, kph)
  if math.isfinite(radius):
    theta = s / abs(radius)
    px, py = abs(radius) * np.sin(theta), math.copysign(1., radius) * abs(radius) * (1. - np.cos(theta))
  else:
    px, py = s.copy(), np.zeros_like(s)
  sign = np.where(np.arange(33) % 2 == 0, 1., -1.) * (T_IDXS > t_stop)
  return dataclasses.replace(base, path_x=px + wobble * sign, path_y=py + lateral * sign)


def inputs(s, memo=True):
  return Inputs(lat_active=True, v_ego=s.speed, steering_pressed=False, driver_blinker=False, lane_change=False,
                auto_lane_change=False, returning=False, nav_turn_signal=False, desire=0., model_curvature=s.model_curvature,
                lane_x=s.lane_x, left_y=s.left_y, right_y=s.right_y, left_prob=s.left_prob, right_prob=s.right_prob,
                path_x=s.path_x, path_y=s.path_y, memo={} if memo else None)


def run(samples, low=0, model_key=None, memo=True, learned=None):
  """LaneCentering (steering.lane_centering on) over these model frames: per frame the curvature added, the lateral
  acceleration, the state, the reason and the low-speed part (learned: its learned shift per band)."""
  centring = LaneCentering(setting=lc.SETTING_ON, low=low, car="HYUNDAI_IONIQ_9", model_key=model_key)
  if learned is not None:
    centring.learner = lc.LowLearner(centring.dt, s=learned)
  out = []
  for s in samples:
    k = centring.step(inputs(s, memo))
    out.append((k, centring.accel, centring.state, centring.reason, centring.low_dk))
  return out


def turns_back(s):
  return bool(np.any(np.diff(s.path_x) <= 0.))


# *** 1 the ramp curve: the old code refused the path, the new one finds the lookahead point before the turn ***

@pytest.mark.parametrize("radius", [60., -60.])
def test_a_60_m_ramp_at_40_kph_turning_past_90_degrees_gets_its_lookahead_point(radius, monkeypatch):
  # 12/24 06:13:35-48: radius 55-62 m at 36-46 km/h, the car 0.65 m inside, the model path 0.8 m inside 10 m ahead
  s = ramp(radius, 40., cut=0.8, car_in=0.5)
  side = math.copysign(1., radius)
  look = lc.lookahead(s.speed)
  assert turns_back(s)  # 10 s at 11.1 m/s is 111 m: past 90 degrees on a 60 m radius
  end = lc.turn_back_end(s)
  assert end is not None and s.path_x[end] > 50. > look
  assert _old_offsets(s) is None  # the old code: no point on the whole path
  found = lc.offsets(s)
  assert found is not None
  car, path = found
  assert car * side == pytest.approx(-0.5, abs=0.05)  # the centre 0.5 m to the outside of the car
  assert path == lc.centre(s, look)[0] - float(np.interp(look, s.path_x[:end + 1], s.path_y[:end + 1]))
  assert path * side == pytest.approx(-0.8, abs=0.05)  # the path's 0.8 m cut
  new = run([s] * 60)
  assert new[-1][2] == State.active
  assert new[-1][0] * side < 0. and new[-1][1] * side < -0.3  # toward the outside (the lane centre)
  assert abs(new[-1][1]) <= lc.ACCEL_MAX + lc.CURVE_CAP_GAIN * lc.curve_accel(s) + 1e-12  # the cap as before
  monkeypatch.setattr(lc, "offsets", _old_offsets)
  old = run([s] * 60)
  assert all(frame[0] == 0. for frame in old) and old[-1][2] == State.idle


# *** 2 a turned-back part that ends before the lookahead: no point, as before ***

def test_a_turned_back_part_shorter_than_the_lookahead_gives_no_point():
  # the lanes of a 60 m curve, the path on a 15 m circle: it turns back about 15 m ahead, before the 22 m lookahead
  s = ramp(60., 40., path_radius=15.)
  look = lc.lookahead(s.speed)
  end = lc.turn_back_end(s)
  assert end is not None and s.path_x[end] < look
  assert lc.path_ahead(s, look) is None
  assert lc.offsets(s) is None and _old_offsets(s) is None
  # on a 26 m circle it turns back just beyond the lookahead: the point is there (the path offset then refuses it)
  s26 = ramp(60., 40., path_radius=26.)
  end26 = lc.turn_back_end(s26)
  assert end26 is not None and s26.path_x[end26] > look
  assert lc.path_ahead(s26, look) is not None
  assert lc.offsets(s26) is None and _old_offsets(s26) is None


# *** 3 a path whose x increases all along: the same bytes as the old code ***

INCREASING = [(math.inf, 35.), (math.inf, 80.), (math.inf, 120.), (300., 50.), (-300., 120.), (200., 80.), (-200., 60.),
              (150., 60.), (-120., 50.), (90., 50.), (-90., 40.), (90., 35.)]


@pytest.mark.parametrize(("radius", "kph"), INCREASING)
def test_a_path_whose_x_increases_all_along_gives_the_old_bytes(radius, kph, monkeypatch):
  frames = []
  for n in range(160):
    cut = 0.6 * math.sin(n / 13.)  # the model's cut wanders inside and outside
    car_in = 0.4 * math.sin(n / 29.)
    probs = (0.9, 0.9) if n % 50 < 35 else (0.55, 0.7)
    frames.append(ramp(radius, kph, cut=cut, car_in=car_in, probs=probs))
  assert not any(turns_back(s) for s in frames)
  assert all(lc.turn_back_end(s) is None for s in frames)
  assert sum(lc.offsets(dataclasses.replace(s, memo={})) is not None for s in frames) > 50  # it acts in most of them
  for s in frames:
    assert repr(lc.offsets(dataclasses.replace(s, memo={}))) == repr(_old_offsets(dataclasses.replace(s, memo={})))
    assert repr(lc.offsets(s)) == repr(_old_offsets(s))
  new = run(frames)
  monkeypatch.setattr(lc, "offsets", _old_offsets)
  old = run(frames)
  assert repr(new) == repr(old)
  assert any(frame[2] == State.active for frame in new)


# *** 4 a stop ahead, a jump back, a kink: x does not bend round past 90 degrees - no point, as before ***

NOT_A_TURN = {
  "stop_straight": stop_path(35., 6.),  # x stops 29 m ahead (the lookahead 19 m is before it)
  "stop_wobble": stop_path(40., 6., wobble=0.03),
  "stop_wobble_side": stop_path(40., 6., wobble=0.03, lateral=0.1),
  "stop_in_a_curve": stop_path(35., 7., radius=100.),
  "stop_in_a_left_curve": stop_path(50., 8., radius=-150.),
}


def _jump_back():
  s = ramp(math.inf, 50.)
  px = s.path_x.copy()
  px[20:] -= 8.  # x jumps back (8 m less, more than the 5 m step) with no side step: not a turn
  return dataclasses.replace(s, path_x=px)


def _kink():
  s = ramp(math.inf, 50.)
  px, py = s.path_x.copy(), s.path_y.copy()
  px[24:] -= px[24] - px[23] + 0.1  # one step 0.1 m back and 3 m to the side, after a straight path
  py[24:] += 3.
  return dataclasses.replace(s, path_x=px, path_y=py)


def _nan():
  s = ramp(60., 40., cut=0.8, car_in=0.5)
  px = s.path_x.copy()
  px[27] = math.nan
  return dataclasses.replace(s, path_x=px)


NOT_A_TURN.update(jump_back=_jump_back(), kink=_kink(), nan=_nan())


@pytest.mark.parametrize("name", sorted(NOT_A_TURN))
def test_a_path_that_does_not_bend_round_still_gives_no_point(name, monkeypatch):
  s = NOT_A_TURN[name]
  assert turns_back(s) or name == "nan"  # x does not increase all along
  assert lc.turn_back_end(s) is None
  assert lc.path_ahead(s, lc.lookahead(s.speed)) is None
  assert lc.offsets(s) is None and _old_offsets(s) is None
  new = run([s] * 40)
  monkeypatch.setattr(lc, "offsets", _old_offsets)
  assert repr(new) == repr(run([s] * 40))
  assert all(frame[0] == 0. for frame in new)


def test_a_stop_ahead_wobbles_far_less_than_a_turn_back_step():
  # the length of the step where x first stops increasing: a stop or a wobble under TURN_BACK_STEP_MIN, a turn back far over
  def first_step(s):
    dx = np.diff(s.path_x)
    k = int(np.flatnonzero(~(dx > 0.))[0])
    return math.hypot(dx[k], s.path_y[k + 1] - s.path_y[k])
  for name in ("stop_straight", "stop_wobble", "stop_wobble_side", "stop_in_a_curve", "stop_in_a_left_curve"):
    assert first_step(NOT_A_TURN[name]) < lc.TURN_BACK_STEP_MIN / 2., name
  for radius, kph in ((55., 36.), (62., 46.), (-60., 40.), (50., 31.), (85., 50.)):
    s = ramp(radius, kph)
    assert turns_back(s) and first_step(s) > 4. * lc.TURN_BACK_STEP_MIN, (radius, kph)
    assert lc.turn_back_end(s) is not None


# *** 5 below 30 km/h: geometry_low() keeps path_at() on the whole path ***

def test_low_speed_centering_keeps_its_old_path_point_on_a_path_that_turns_back(monkeypatch):
  s = ramp(35., 25., cut=0.3)  # 25 km/h on a 35 m radius: 10 s is 69 m, past 90 degrees
  look = lc.lookahead(s.speed)
  assert turns_back(s) and lc.turn_back_end(s) is not None
  assert lc.path_ahead(s, look) is not None  # the new lookup would find it...
  assert lc.geometry_low(s, 0.) is None and lc.geometry_low(s, 0.2) is None  # ...geometry_low() does not, as before
  straight = ramp(math.inf, 20.)
  frames = [straight] * 100 + [s] * 80 + [straight] * 40
  learned = [-0.2, -0.2, -0.2]  # the car stays left: the target moves right (a straight road does not bound that)
  new = run(frames, low=1, model_key=MODEL_KEY, learned=learned)
  assert any(frame[4] != 0. for frame in new)  # the low-speed part acts in these frames

  def boom(*args, **kwargs):
    raise AssertionError("path_ahead() below 30 km/h")
  monkeypatch.setattr(lc, "path_ahead", boom)
  assert repr(run(frames, low=1, model_key=MODEL_KEY, learned=learned)) == repr(new)
  monkeypatch.setattr(lc, "offsets", _old_offsets)
  assert repr(run(frames, low=1, model_key=MODEL_KEY, learned=learned)) == repr(new)


# *** 6 every other limit still holds on a path that turns back ***

LIMITS = [
  # (what, sample, found): the blocked one and its neighbour that passes, all on paths that turn back
  # KOVA kova_rampfix_1229 (janpoo 12/29): the inner line 0.55, not 0.9 - a faint outer line with a sure inner one in a curve
  # counts as sure now (lane_centering.outer_line_faint()); 0.55 keeps this case on the 0.5 line test
  ("line probability 0.49", {"radius": 85., "kph": 50., "cut": 0.5, "probs": (0.49, 0.55)}, False),
  ("line probability 0.5", {"radius": 85., "kph": 50., "cut": 0.5, "probs": (0.5, 0.9)}, True),
  ("unsure lines, radius 79 m", {"radius": 79., "kph": 50., "cut": 0.5, "probs": (0.55, 0.55)}, False),
  ("unsure lines, radius 81 m", {"radius": 81., "kph": 50., "cut": 0.5, "probs": (0.55, 0.55)}, True),
  ("sure lines, radius 49 m", {"radius": 49., "kph": 40., "cut": 0.8}, False),
  ("sure lines, radius 51 m", {"radius": 51., "kph": 40., "cut": 0.8}, True),
  ("sure curve, path 2.05 m", {"radius": 60., "kph": 40., "cut": 2.05}, False),
  ("sure curve, path 1.95 m", {"radius": 60., "kph": 40., "cut": 1.95}, True),
  ("unsure curve, path 0.95 m", {"radius": -85., "kph": 50., "cut": 0.95, "probs": (0.55, 0.55)}, False),
  ("unsure curve, path 0.85 m", {"radius": -85., "kph": 50., "cut": 0.85, "probs": (0.55, 0.55)}, True),
  ("no road curvature, path 0.65 m", {"radius": 60., "kph": 40., "cut": 0.65, "curvature": 0.}, False),
  ("no road curvature, path 0.55 m", {"radius": 60., "kph": 40., "cut": 0.55, "curvature": 0.}, True),
  ("sure curve, car 1.55 m", {"radius": -60., "kph": 40., "car_in": 1.55}, False),
  ("sure curve, car 1.45 m", {"radius": -60., "kph": 40., "car_in": 1.45}, True),
  ("no road curvature, car 1.09 m", {"radius": 60., "kph": 40., "car_in": 1.3, "curvature": 0.}, False),
  ("no road curvature, car 0.79 m", {"radius": 60., "kph": 40., "car_in": 1.0, "curvature": 0.}, True),
  ("lane 2.55 m wide", {"radius": 60., "kph": 40., "width": 2.55}, False),
  ("lane 4.35 m wide", {"radius": 60., "kph": 40., "width": 4.35}, False),
  ("lane 3.5 m wide", {"radius": 60., "kph": 40., "width": 3.5}, True),
  ("29.9 km/h", {"radius": 30., "kph": 29.9, "cut": 0.3}, False),
]


@pytest.mark.parametrize(("what", "kw", "found"), LIMITS, ids=[case[0] for case in LIMITS])
def test_every_other_limit_still_holds_on_a_path_that_turns_back(what, kw, found):
  s = ramp(**kw)
  assert turns_back(s) and lc.turn_back_end(s) is not None, what
  assert lc.path_ahead(s, lc.lookahead(s.speed)) is not None, what  # the point itself is found
  assert _old_offsets(s) is None, what
  assert (lc.offsets(s) is not None) == found, (what, lc.offsets(s))
  assert lc.offsets(dataclasses.replace(s, allowed=False)) is None, what  # the KOVA conditions as before


# *** 7 the memo (kova_cpuopt4_1207: once per frame) changes nothing ***

def test_the_memo_changes_nothing_and_a_path_that_increases_does_no_more_work():
  samples = ([ramp(r, kph, cut=0.8, car_in=0.5) for r, kph in ((60., 40.), (-55., 36.), (62., 46.), (51., 40.))] +
             [ramp(r, kph, cut=0.3) for r, kph in INCREASING] + list(NOT_A_TURN.values()))
  for s in samples:
    plain = dataclasses.replace(s, memo=None)
    memo = dataclasses.replace(s, memo={})
    first = repr(lc.offsets(memo))
    assert repr(lc.offsets(plain)) == first == repr(lc.offsets(memo))  # the second call reads the memo
    for x in (5., 15., 19.4, 22.2, 27.8, 40., 60.):
      assert repr(lc.path_ahead(plain, x)) == repr(lc.path_ahead(memo, x)), x
    if turns_back(s):
      assert "path_turn_back" in memo.memo  # worked out once for the frame
    else:
      assert "path_turn_back" not in memo.memo  # x increases: path_at() found it, nothing more
  frames = [ramp(60., 40., cut=0.8, car_in=0.5)] * 30 + [ramp(90., 50., cut=0.4)] * 30 + [NOT_A_TURN["stop_wobble"]] * 20
  assert repr(run(frames, memo=True)) == repr(run(frames, memo=False))
