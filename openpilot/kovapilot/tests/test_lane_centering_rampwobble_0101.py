"""KOVA kova_rampfix_0101 (janpoo 2026-12-31 20:57:00 '2. A'): lane centering on the 12/31 19:38 ramp (00000876, d81cbdac8) -
1 the cut toward an outer side goes down to 0 over CUT_RAMP_S (0.5 s) instead of in one frame, 2 'both lines sure' with a
hysteresis (on with both lines at CONFIDENT_PROB 0.6, off only below CONFIDENT_OFF_PROB 0.5), 3 inputs neither rule
touches give the bytes of the code before.

On that ramp (radius 47-250 m, 29-49 km/h, both lines seen) the correction went between 0 and 0.31 m/s^2 outward every 1-2 s:
the cut put it to 0 in one frame 5 times while the 20 m path pursuit pulled outward again, and the inner line around 0.6
switched 'both lines sure' (the 50 m radius limit) 18 times in 23 s. Hand-made lanes only (no logs). 'The code before' is
_old_update() below: d81cbdac8 Centering.update as it was, with lane_centering's own offsets() and outer_sides() (offsets()
gives the old bytes for a sample with sure_held False, as every sample here).

KOVA: 12/31 19:38 램프 — 1 바깥 쪽 자르기를 한 장 0 대신 0.5초에 걸쳐 0 으로(그동안 바깥으로 커지는 장 0) 2 '두 선 확실' 되돌이(0.6
켬·0.5 밑에서만 끔) 3 둘 다 안 걸리는 입력은 앞 코드(아래 _old_update(), d81cbdac8 그대로)와 바이트 같음 — 손으로 만든 차로만."""
import math

import numpy as np
import pytest

from openpilot.kovapilot.lateral import lane_centering as lc
from openpilot.kovapilot.lateral.lane_centering import DT, Centering, Inputs, LaneCentering, Sample, State

XS = np.array([192. * (i / 32.) ** 2 for i in range(33)])  # modelV2's x grid
RAMP_FRAMES = int(round(lc.CUT_RAMP_S / DT))  # 10 model frames


def straight(centre, path):
  """A straight lane 3.5 m wide whose centre is `centre` m right of the car, the model's path `path` m right everywhere."""
  return np.full(33, centre - 1.75), np.full(33, centre + 1.75), np.full(33, float(path))


def curve(curvature, inside, car_in=0.):
  """A curve of `curvature` (+ right): lane centre and car on it, the path `inside` m to the inside (from 10 m on); car_in
  moves the car that much to the inside of the lane centre (- to the outside), lanes and path together."""
  c = curvature * XS * XS / 2.
  shift = -car_in * math.copysign(1., curvature)
  return (c - 1.75 + shift, c + 1.75 + shift,
          c + inside * math.copysign(1., curvature) * np.minimum(XS / 10., 1.) + shift)


def sample(speed, lines, **kw):
  s = Sample(strength=1., allowed=True, speed=speed, model_curvature=0., lane_x=XS, left_y=lines[0], right_y=lines[1],
             left_prob=0.9, right_prob=0.9, path_x=XS, path_y=lines[2])
  for k, v in kw.items():
    setattr(s, k, v)
  return s


def force(c):
  """The lateral acceleration it adds this frame (m/s^2, + right) = LaneCentering.accel."""
  return c.blend * c.accel


def state(c):
  return (c.blend, c.integral, c.accel, c.acting, c.cut, c.integral_held, c.last_car, c.hold)


def _old_update(c, s):
  """d81cbdac8 Centering.update as it was: the correction toward an outer side cut to 0 in that frame, 'sure' with both lines
  at CONFIDENT_PROB in that frame only."""
  dt = c.dt
  car = lc.car_offset(s)
  if car is not None and c.last_car is not None and abs(car - c.last_car) > lc.LANE_JUMP:
    c.hold = lc.LANE_JUMP_HOLD_S
  c.last_car = car
  sides = lc.outer_sides(s, car)
  c.cut = False
  c.integral_held = False
  held = c.hold > 0.
  c.hold = max(c.hold - dt, 0.)
  found = lc.offsets(s) if s.strength > 0. and not held else None
  c.acting = found is not None
  if found is not None:
    car, path = found
    c.blend = min(c.blend + dt / lc.RAMP_IN_S, 1.)
    scale = min(s.strength, lc.STRENGTH_MAX)
    limit = lc.INTEGRAL_MAX * scale
    integral = float(np.clip(c.integral + lc.INTEGRAL_GAIN * scale * car * dt, -limit, limit))
    if any((integral - c.integral) * side > 0. for side in sides):
      integral = c.integral
      c.integral_held = True
    c.integral = integral
    look = lc.lookahead(s.speed)
    pursuit = 2. * path * s.speed ** 2 / look ** 2
    cap = (lc.ACCEL_MAX + lc.CURVE_CAP_GAIN * lc.curve_accel(s)) * scale
    target = float(np.clip(scale * pursuit + c.integral, -cap, cap))
    filtered = c.accel + (target - c.accel) * dt / lc.ACCEL_TAU_S
    step = lc.ACCEL_RATE_MAX * scale * dt
    c.accel += float(np.clip(filtered - c.accel, -step, step))
  else:
    c.blend = max(c.blend - dt / lc.RAMP_OUT_S, 0.)
    if c.blend < 1e-9:
      c.blend = 0.
    c.integral *= math.exp(-dt / lc.INTEGRAL_LEAK_S)
    if s.strength <= 0.:
      c.integral = 0.
  if c.blend > 0. and any(c.accel * side > 0. for side in sides):
    c.accel = 0.
    c.cut = True
  if c.blend == 0.:
    c.accel = 0.
    return 0.
  return c.blend * c.accel / max(s.speed, lc.MIN_SPEED) ** 2


# *** 1 the cut goes down to 0 over CUT_RAMP_S ***

@pytest.mark.parametrize("k", (1. / 150., -1. / 150.))
def test_the_cut_goes_down_to_0_over_half_a_second_and_never_grows_outward(k):
  # the model cuts 0.5 m inside: the correction pulls out; then the car drifts 1 cm past the centre to the outside and stays
  speed = 50. / 3.6
  inside = sample(speed, curve(k, 0.5, car_in=0.05), model_curvature=k)
  outside = sample(speed, curve(k, 0.5, car_in=-0.01), model_curvature=k)
  c, old = Centering(), Centering()
  for _ in range(int(round(3. / DT))):
    c.update(inside)
    _old_update(old, inside)
  start = force(c)
  assert start * math.copysign(1., k) < -0.1 and not c.cut and c.blend == 1.  # pulling out (away from the curve's inside)
  assert repr(state(c)) == repr(state(old))  # the same as before up to the cut
  forces = []
  for _ in range(3 * RAMP_FRAMES):
    corr = c.update(outside)
    forces.append(force(c))
    assert c.acting and (c.cut or forces[-1] == 0.)
    assert corr == pytest.approx(forces[-1] / max(speed, lc.MIN_SPEED) ** 2, abs=1e-15)
  step = abs(start) * DT / lc.CUT_RAMP_S
  prev = start
  for f in forces:
    assert f * k <= 0.  # outward or 0: the cut never turns it inward
    assert f == 0. or abs(f) <= abs(prev) - step + 1e-12  # down by at least the same step every frame
    prev = f
  assert forces[0] == pytest.approx(start * (1. - DT / lc.CUT_RAMP_S), rel=1e-9)  # one step down, not 0 at once
  assert forces[RAMP_FRAMES - 2] != 0. and forces[RAMP_FRAMES - 1] == 0.  # 0 at the 10th frame of the cut (0.5 s)
  assert all(f == 0. for f in forces[RAMP_FRAMES - 1:])  # and 0 while the car stays outside
  # the code before: 0 in the first frame of the cut
  assert _old_update(old, outside) == 0. and old.cut and old.accel == 0.


def test_the_cut_on_the_centre_line_side_goes_down_the_same_way():
  # a straight road, the car right of the centre pulled left, then 2 cm left of the centre: the left pull goes down over 0.5 s
  c = Centering()
  for _ in range(60):
    c.update(sample(70. / 3.6, straight(-0.3, 0.)))  # right of the centre, pulled left
  start = force(c)
  assert start < -0.05
  forces = []
  for _ in range(15):
    c.update(sample(70. / 3.6, straight(0.02, 0.32)))  # 2 cm left of the centre, still pulled left
    forces.append(force(c))
  prev = start
  for f in forces:
    assert f <= 0. and abs(f) <= abs(prev) + 1e-15
    prev = f
  assert forces[0] != 0. and forces[RAMP_FRAMES - 1] == 0. and c.cut


def test_the_cut_goes_down_the_same_way_while_ramping_out():
  c = Centering()
  for _ in range(60):
    c.update(sample(70. / 3.6, straight(-0.3, 0.)))  # right of the centre, pulled left
  start = force(c)
  assert start < -0.05
  # blocked (driver, turn signal ...) and the car now left of the centre: the left pull still ramping out goes down to 0
  forces = []
  for _ in range(15):
    c.update(sample(70. / 3.6, straight(0.05, -0.3), allowed=False))
    forces.append(force(c))
    assert c.cut or forces[-1] == 0.
  prev = start
  for f in forces:
    assert f <= 0. and abs(f) <= abs(prev) + 1e-15
    prev = f
  assert forces[0] != 0. and forces[RAMP_FRAMES - 1] == 0. and c.blend == 0.


def test_a_cut_while_ramping_in_never_grows_outward():
  speed, k = 50. / 3.6, 1. / 150.
  c = Centering()
  for _ in range(6):  # 0.3 s: still ramping in
    c.update(sample(speed, curve(k, 0.5, car_in=0.05), model_curvature=k))
  assert 0. < c.blend < 1.
  prev = force(c)
  assert prev * k < 0.
  for _ in range(15):
    c.update(sample(speed, curve(k, 0.5, car_in=-0.01), model_curvature=k))
    f = force(c)
    assert c.cut or f == 0.
    assert f * k <= 0. and abs(f) <= abs(prev) + 1e-15
    prev = f
  assert prev == 0. and c.blend == 1.


@pytest.mark.parametrize("k", (1. / 150., -1. / 150.))
def test_nothing_outward_before_the_cut_gives_nothing_outward_during_it(k):
  # the car outside the centre from the first frame: 0 outward all along, as before (the code before: the same bytes)
  speed = 50. / 3.6
  s = sample(speed, curve(k, 0.5, car_in=-0.05), model_curvature=k)
  c, old = Centering(), Centering()
  for n in range(int(round(5. / DT))):
    a, b = c.update(s), _old_update(old, s)
    assert repr(a) == repr(b) and repr(state(c)) == repr(state(old)), n
    assert a * k >= 0. and force(c) * k >= 0.
  assert c.acting and c.cut


@pytest.mark.parametrize("k", (1. / 150., -1. / 150.))
def test_after_the_cut_the_pull_comes_back_through_the_smoothing_and_the_rate(k):
  speed = 50. / 3.6
  c = Centering()
  for _ in range(60):
    c.update(sample(speed, curve(k, 0.5, car_in=0.05), model_curvature=k))
  for _ in range(5):  # half way down
    c.update(sample(speed, curve(k, 0.5, car_in=-0.01), model_curvature=k))
  assert c.cut and force(c) * k < 0.
  before = c.accel
  for _ in range(20):  # inside again: from where the ramp left it, at most 0.4 m/s^2 per second
    c.update(sample(speed, curve(k, 0.5, car_in=0.05), model_curvature=k))
    assert not c.cut and abs(c.accel - before) <= lc.ACCEL_RATE_MAX * DT + 1e-12
    before = c.accel
  assert force(c) * k < 0.


def test_every_cut_never_grows_outward_and_is_0_within_half_a_second():
  # the car goes in and out past the lane centre at random (the 19:38 ramp: 0.00-0.03 m past it): every cut, from the force
  # of the frame before it, only goes down, by 0 at its 10th frame
  rng = np.random.default_rng(101)
  speed, k = 45. / 3.6, 1. / 70.
  c = Centering()
  frames = []
  for seg in range(160):
    car_in = 0.05 if seg % 2 == 0 else -float(rng.uniform(0.001, 0.03))
    for _ in range(int(rng.integers(2, 40))):
      before = force(c)
      c.update(sample(speed, curve(k, 0.6, car_in=car_in), model_curvature=k))
      frames.append((c.cut, before, force(c)))
  cuts = full = 0
  i = 0
  while i < len(frames):
    if not frames[i][0]:
      i += 1
      continue
    prev, j = frames[i][1], i
    while j < len(frames) and frames[j][0]:
      f = frames[j][2]
      assert f * k <= 0. and abs(f) <= abs(prev) + 1e-15, j
      if j - i >= RAMP_FRAMES - 1:
        assert f == 0., j
      prev, j = f, j + 1
    cuts += 1
    full += (j - i) >= RAMP_FRAMES
    i = j
  assert cuts > 40 and full > 10


@pytest.mark.parametrize("k", (1. / 150., -1. / 150.))
def test_the_pull_back_toward_the_centre_is_as_before(k):
  # the car left of the centre / outside a curve and the correction toward the centre: no cut, the bytes of before
  speed = 50. / 3.6
  cases = [sample(70. / 3.6, straight(0.3, 0.)), sample(70. / 3.6, straight(-0.3, 0.)),
           sample(speed, curve(k, -0.3, car_in=-0.1), model_curvature=k), sample(speed, curve(k, 0.3, car_in=0.2), model_curvature=k)]
  for s in cases:
    c, old = Centering(), Centering()
    for n in range(int(round(5. / DT))):
      a, b = c.update(s), _old_update(old, s)
      assert repr(a) == repr(b) and repr(state(c)) == repr(state(old)), n
      assert not c.cut
    assert any(x != 0. for x in state(c)[1:3])


# *** 2 'both lines sure' with a hysteresis ***

def test_lines_sure_comes_on_with_both_lines_at_0_6_and_goes_off_only_below_0_5():
  def s(left, right):
    return sample(70. / 3.6, straight(0., 0.), left_prob=left, right_prob=right)
  assert not lc.lines_sure(s(0.55, 0.9), False) and not lc.lines_sure(s(0.59, 0.9), False)
  assert not lc.lines_sure(s(0.9, 0.58), False)
  assert lc.lines_sure(s(0.6, 0.6), False) and lc.lines_sure(s(0.62, 0.9), False)
  assert lc.lines_sure(s(0.58, 0.9), True) and lc.lines_sure(s(0.5, 0.5), True) and lc.lines_sure(s(0.9, 0.55), True)
  assert not lc.lines_sure(s(0.49, 0.9), True) and not lc.lines_sure(s(0.9, 0.49), True)
  assert not lc.lines_sure(s(math.nan, 0.9), True) and not lc.lines_sure(s(math.nan, 0.9), False)


def ramp(inner, k, outer=0.9, speed=40. / 3.6):
  """A 60 m radius curve (tighter than 80 m: centring there needs 'both lines sure') at 40 km/h, the car 10 cm inside the lane
  centre (no outer side), the model path 0.3 m inside: the inner line at `inner`, the outer one at `outer`."""
  left, right = (outer, inner) if k > 0 else (inner, outer)
  return sample(speed, curve(k, 0.3, car_in=0.1), model_curvature=k, left_prob=left, right_prob=right)


@pytest.mark.parametrize("k", (1. / 60., -1. / 60.))
def test_an_inner_line_going_0_58_0_62_keeps_both_lines_sure_once_on(k):
  wobble = [ramp(0.62 if n % 2 == 0 else 0.58, k) for n in range(int(round(4. / DT)))]
  c = Centering()
  acting = []
  for s in wobble:
    c.update(s)
    acting.append(c.acting)
    assert c.lines_sure and not c.cut
  assert all(acting)
  for _ in range(int(round(3. / DT))):  # 0.58 for 3 s after it came on: still sure
    c.update(ramp(0.58, k))
    assert c.lines_sure and c.acting
  # the code before switched with it: on at 0.62, off at 0.58 (the 80 m radius limit without 'sure')
  old = Centering()
  old_acting = []
  for s in wobble:
    _old_update(old, s)
    old_acting.append(old.acting)
  assert old_acting[0] and not old_acting[1] and sum(old_acting) == len(old_acting) // 2


@pytest.mark.parametrize("k", (1. / 60., -1. / 60.))
def test_one_line_below_0_5_turns_it_off_and_it_needs_0_6_again(k):
  c = Centering()
  c.update(ramp(0.62, k))
  assert c.lines_sure and c.acting
  for _ in range(20):
    c.update(ramp(0.55, k))
    assert c.lines_sure and c.acting
  c.update(ramp(0.49, k))
  assert not c.lines_sure and not c.acting  # under 0.5: off (the 0.5 line test holds it too)
  for _ in range(20):
    c.update(ramp(0.58, k))
    assert not c.lines_sure and not c.acting  # 0.58 does not bring it back (the 80 m limit)
  c.update(ramp(0.6, k))
  assert c.lines_sure and c.acting
  c.update(ramp(0.9, k, outer=0.49))
  # the outer line under 0.5: the hysteresis off, the 12/29 faint outer line rule (as it was) takes it
  assert not c.lines_sure and c.acting


@pytest.mark.parametrize("k", (1. / 60., -1. / 60.))
def test_it_comes_on_only_with_both_lines_at_0_6(k):
  for inner, outer in ((0.55, 0.9), (0.59, 0.9), (0.55, 0.55)):
    c = Centering()
    for _ in range(40):
      c.update(ramp(inner, k, outer=outer))
      assert not c.lines_sure and not c.acting, (inner, outer)
  # the outer line at 0.58: not 'both lines sure' either; the 12/29 faint outer line rule (as it was) decides, as before
  c, old = Centering(), Centering()
  for _ in range(40):
    c.update(ramp(0.9, k, outer=0.58))
    _old_update(old, ramp(0.9, k, outer=0.58))
    assert not c.lines_sure and c.acting == old.acting
  assert repr(state(c)) == repr(state(old))


def test_the_hysteresis_starts_over_where_the_centring_does():
  # LaneCentering starts the centring over (a new Centering) without latActive, with the setting off and without lane lines:
  # the hysteresis with it
  k = 1. / 60.
  lines = curve(k, 0.3, car_in=0.1)

  def inputs(inner, lat=True):
    return Inputs(lat_active=lat, v_ego=40. / 3.6, steering_pressed=False, driver_blinker=False, lane_change=False,
                  auto_lane_change=False, returning=False, nav_turn_signal=False, desire=0., model_curvature=k, lane_x=XS,
                  left_y=lines[0], right_y=lines[1], left_prob=0.9, right_prob=inner, path_x=XS, path_y=lines[2])
  lcn = LaneCentering(setting=1, low=0)
  lcn.step(inputs(0.62))
  lcn.step(inputs(0.58))
  assert lcn.centering.lines_sure and lcn.centering.acting and lcn.state == State.active
  lcn.step(inputs(0.58, lat=False))
  assert not lcn.centering.lines_sure
  lcn.step(inputs(0.58))
  assert not lcn.centering.lines_sure and not lcn.centering.acting
  lcn.step(inputs(0.62))
  assert lcn.centering.lines_sure
  lcn.step_off(lat_active=True)
  assert not lcn.centering.lines_sure


def test_lines_at_0_55_from_the_start_take_a_70_m_curve_out_within_1_s_by_the_80_m_limit():
  # KOVA kova_rampup_0101 (janpoo 2027-01-01 10:47:57 '1.A'): test_lane_centering.py test_carrot_geometry_conditions[curve
  # tighter than 80 m with unsure lines] from the start: the lines never at 0.6 (0.55 all along), not 'both lines sure', so the
  # 80 m limit takes a 70 m curve out within 1 s; the same lines go on in a 90 m curve (the 80 m limit, not the 0.5 line test)
  # KOVA: 처음부터 두 선 0.55(0.6 에 안 닿음) — '두 선 확실' 아님, 70 m 굽이는 80 m 한도로 1초 안에 0 · 같은 선 90 m 굽이는 계속(0.5 선 문 아님)
  lines = straight(0.3, 0.)

  def inputs(k=0.):
    return Inputs(lat_active=True, v_ego=70. / 3.6, steering_pressed=False, driver_blinker=False, lane_change=False,
                  auto_lane_change=False, returning=False, nav_turn_signal=False, desire=0., model_curvature=k, lane_x=XS,
                  left_y=lines[0], right_y=lines[1], left_prob=0.55, right_prob=0.55, path_x=XS, path_y=lines[2])

  def run(lcn, i, seconds):
    return [lcn.step(i) for _ in range(int(round(seconds / DT)))]

  for k, goes_on in ((1. / 70., False), (1. / 90., True)):
    lcn = LaneCentering(setting=1)
    assert run(lcn, inputs(), 3.)[-1] > 0. and lcn.state == State.active  # 0.55 passes the 0.5 line test
    out = run(lcn, inputs(k), 1.)
    assert not lcn.centering.lines_sure
    if goes_on:
      assert out[-1] != 0. and lcn.state == State.active, k
    else:
      assert out[-1] == 0. and lcn.state == State.idle, k
  assert lc.CURVATURE_MAX < 1. / 70. < lc.CURVATURE_MAX_CONFIDENT and 1. / 90. < lc.CURVATURE_MAX
  assert lc.LINE_PROB_MIN <= 0.55 < lc.CONFIDENT_PROB


# *** 3 inputs neither rule touches: the bytes of the code before ***

def test_frames_neither_rule_touches_give_the_bytes_of_before():
  # the car right of the lane centre all along (no outer side: gentle curves under 0.5 m/s^2), the lines constant (never from
  # 0.6 or more into 0.5-0.6): every output and the whole state as d81cbdac8, frame by frame
  for probs in ((0.9, 0.9), (0.55, 0.7), (0.62, 0.95), (0.45, 0.9)):
    c, old = Centering(), Centering()
    for n in range(1200):
      speed = (60. + 30. * math.sin(n / 90.)) / 3.6
      k = 0.4 / speed ** 2 * math.sin(n / 37.)
      centre = -0.15 - 0.4 * (1. + math.sin(n / 23.)) / 2.  # the lane centre 0.15-0.55 m left of the car
      s = sample(speed, straight(centre, centre + 0.3 * math.sin(n / 11.)), model_curvature=k, left_prob=probs[0],
                 right_prob=probs[1])
      a, b = c.update(s), _old_update(old, s)
      assert repr(a) == repr(b) and repr(state(c)) == repr(state(old)), (probs, n)
      assert not c.cut
    assert probs[0] < 0.5 or c.acting


@pytest.mark.parametrize("name,kw", [
  ("straight right of the centre", {"lines": straight(-0.3, 0.), "k": 0.}),
  ("gentle curve R300, car inside", {"lines": curve(1. / 300., 0.3, car_in=0.2), "k": 1. / 300.}),
  ("curve R150, car inside, lines 0.55", {"lines": curve(-1. / 150., 0.3, car_in=0.2), "k": -1. / 150., "probs": (0.55, 0.55)}),
  ("curve R60, car inside, both lines sure", {"lines": curve(1. / 60., 0.3, car_in=0.1), "k": 1. / 60.}),
])
def test_straight_roads_and_curves_with_the_car_inside_give_the_bytes_of_before(name, kw):
  probs = kw.get("probs", (0.9, 0.9))
  for kph in (40., 70., 100.):
    s = sample(kph / 3.6, kw["lines"], model_curvature=kw["k"], left_prob=probs[0], right_prob=probs[1])
    c, old = Centering(), Centering()
    for n in range(int(round(5. / DT))):
      a, b = c.update(s), _old_update(old, s)
      assert repr(a) == repr(b) and repr(state(c)) == repr(state(old)), (name, kph, n)
      assert not c.cut


def test_the_numbers():
  assert (lc.CUT_RAMP_S, lc.CONFIDENT_OFF_PROB, lc.CONFIDENT_PROB, RAMP_FRAMES) == (0.5, 0.5, 0.6, 10)
  assert (lc.CURVATURE_MAX, lc.CURVATURE_MAX_CONFIDENT, lc.LINE_PROB_MIN, lc.MIN_SPEED) == (1. / 80., 1. / 50., 0.5, 30. / 3.6)
  assert (lc.ACCEL_TAU_S, lc.ACCEL_RATE_MAX, lc.RAMP_IN_S, lc.RAMP_OUT_S, lc.OUTSIDE_CURVE_ACCEL) == (0.5, 0.4, 1., 0.5, 0.5)
  assert (lc.FAINT_OUTER_INNER_PROB, lc.FAINT_OUTER_OUTER_PROB, lc.WIDTH_MIN, lc.WIDTH_MAX) == (0.6, 0.2, 2.6, 4.3)
