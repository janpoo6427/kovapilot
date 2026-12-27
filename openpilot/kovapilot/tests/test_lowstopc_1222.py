"""KOVA kova_lowstopc_1222 (janpoo 12/22 18:33:48 '거의 정지할 쯤에 핸들을 너무 많이 틀어버리는데?', 19:14:08 'C로 해줘'): the floor of
steering.low_speed_curvature (kovapilot/lateral/low_speed_curvature.py) is FLOOR = LOW_SPEED / sqrt(MAX_GAIN) = 2.0412 m/s (7.35 km/h),
so below it the curvature is at most MAX_GAIN (1.5) times the stock one (kova_lowstop_1222 RESULT 5 'C'; 1.5 kova_lowstop15_1223).

1 on, 0.3 < v < 2.5: the raw curvature (no smoothing: low_speed_curvature with prev = raw gives raw back) over the stock a / 2.5**2 is
  at most 1.5 (+1e-12), at or below FLOOR exactly 1.5 (1e-12), from FLOOR to 2.5 the c9a5bd3f2 sum a / max(1.0, v)**2 (1e-12); it is
  the kova_lowstop_1222 replay rule C with 1.5, a * min(1 / max(1.0, v)**2, 1.5 / 6.25); from FLOOR to 2.5 the smoothed value is
  c9a5bd3f2's
2 the join at FLOOR: the curvatures at FLOOR - eps and FLOOR + eps differ by the order of eps (no step)
3 the constants: MAX_GAIN 1.5, FLOOR 7.35 km/h (0.01), LOW_SPEED, MIN_SPEED, DIST, TAU_MAX, READ_EVERY as in c9a5bd3f2
4 the description: ko '7.3 km' and '1.5배', en '7.3 km/h' and '1.5 times'; the 1 m/s floor is gone; the lines test 7 of
  test_lowspeedsteer_1222 reads are there
5 the 18:33 scene of kova_lowstop_1222 (src/detail.txt 18:33:03.75 and 18:33:04.25 of #8, 18:32:45.25 of #6): the replay's model
  frames (v, the recovered a, the curvature before = the C replay's frame before) give the C replay's curvature (1e-6) and its
  wheel angle in detail.txt (0.1 degree); with 1.5 the C1.5 replay's (kova_lowstop15_1223 out/scene15.txt, the same frames)
KOVA: 저속 꺾기 C 시험(순정의 최대 2배 -> 1.5배(kova_lowstop15_1223), 6.4 -> 7.3 km 이음, 상수, 설명, 18:33 장면 숫자).
"""
import math

import pytest

from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.config.kova_params import bundled_setting
from openpilot.kovapilot.lateral.low_speed_curvature import (DIST, FLOOR, LOW_SPEED, LOW_SPEED_CURVATURE_KEY, MAX_GAIN, MIN_SPEED,
                                                              READ_EVERY, TAU_MAX, low_speed_curvature)
from openpilot.selfdrive.controls.lib.drive_helpers import smooth_value

V_POINTS = (0.31, 0.5, 0.8, 1.0, 1.3, 1.6, 1.75, FLOOR, 1.77, 1.8, 2.0, 2.3, 2.49)
A_POINTS = (-0.11, -0.05, -0.02, 0.006, 0.03, 0.08)


def _stock(a_lat):
  """Stock get_action_from_model below 2.5 m/s: a / max(2.5, v)**2 = a / 2.5**2."""
  return a_lat / LOW_SPEED ** 2


def _c9a5bd3f2(a_lat, prev, v):
  """low_speed_curvature as c9a5bd3f2 had it: a / max(1.0, v)**2, the same smoothing."""
  tau = min(max(DIST / max(v, MIN_SPEED) - DIST / LOW_SPEED, 0.0), TAU_MAX)
  return float(smooth_value(a_lat / max(1.0, v) ** 2, prev, tau, DT_MDL))


# ---- 1 at most twice the stock curvature ---------------------------------------------------------------------------------
@pytest.mark.parametrize("v", V_POINTS)
@pytest.mark.parametrize("a_lat", A_POINTS)
def test_1_below_9_kmh_at_most_twice_stock(v, a_lat):
  assert MIN_SPEED < v < LOW_SPEED
  raw = a_lat / max(FLOOR, v) ** 2
  # no smoothing: prev = raw gives raw back (alpha > 0 below 2.5 m/s, so another raw in the function would show)
  got = low_speed_curvature(a_lat, raw, v)
  assert abs(got - raw) <= 1e-12 * abs(raw), (v, a_lat, got, raw)
  ratio = got / _stock(a_lat)
  assert 0.0 < ratio <= MAX_GAIN + 1e-12, (v, ratio)
  assert abs(got - a_lat * min(1.0 / max(1.0, v) ** 2, 1.5 / 6.25)) <= 1e-12 * abs(raw)  # kova_lowstop_1222 replay rule C, 1.5 (kova_lowstop15_1223)
  if v <= FLOOR:
    assert abs(ratio - 1.5) < 1e-12, (v, ratio)
  if v >= FLOOR:
    assert abs(got - a_lat / max(1.0, v) ** 2) <= 1e-12 * abs(raw), v  # the c9a5bd3f2 sum
    for prev in (-0.02, -0.004, 0.0, 0.011):
      assert abs(low_speed_curvature(a_lat, prev, v) - _c9a5bd3f2(a_lat, prev, v)) < 1e-12, (v, prev)


def test_1_below_floor_it_is_less_than_c9a5bd3f2():
  # the change: below FLOOR the raw curvature is the one at FLOOR (c9a5bd3f2 grew up to 6.25 times stock at 1 m/s and below)
  for v in (0.31, 0.6, 1.0, 1.4, 1.7):
    for a_lat in (-0.05, 0.03):
      new = low_speed_curvature(a_lat, a_lat / FLOOR ** 2, v)
      assert abs(new) < abs(a_lat / max(1.0, v) ** 2), v
      assert abs(new - 1.5 * _stock(a_lat)) < 1e-12, v


# ---- 2 no step at FLOOR ----------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("a_lat, prev_c", [(-0.05, -0.008), (0.03, 0.011), (-0.02, 0.0)])
def test_2_no_step_at_floor(a_lat, prev_c):
  rates = []
  for eps in (1e-3, 1e-4, 1e-5, 1e-6):
    step = abs(low_speed_curvature(a_lat, prev_c, FLOOR + eps) - low_speed_curvature(a_lat, prev_c, FLOOR - eps))
    rates.append(step / eps)
  # of the order of eps: step / eps settles (the slopes on the two sides); a step would grow as 1 / eps
  assert all(abs(r - rates[-1]) <= 0.1 * rates[-1] + 1e-9 for r in rates), rates
  assert rates[-1] < 0.05, rates


# ---- 3 the constants -------------------------------------------------------------------------------------------------------
def test_3_the_constants():
  assert MAX_GAIN == 1.5
  assert FLOOR == LOW_SPEED / math.sqrt(MAX_GAIN)
  assert abs(FLOOR * 3.6 - 7.35) < 0.01 and abs(FLOOR - 2.0412) < 1e-4
  assert abs(MAX_GAIN * FLOOR ** 2 - LOW_SPEED ** 2) < 1e-12
  assert (LOW_SPEED, MIN_SPEED, DIST, TAU_MAX, READ_EVERY) == (2.5, 0.3, 0.5, 2.0, 20)  # as in c9a5bd3f2


# ---- 4 the description -----------------------------------------------------------------------------------------------------
def test_4_the_description_says_6_4_kmh_and_twice():
  s = bundled_setting(LOW_SPEED_CURVATURE_KEY)
  ko, en = s["description"]["ko"], s["description"]["en"]
  assert "7.3 km" in ko and "1.5배" in ko
  assert "7.3 km/h" in en and "1.5 times" in en
  assert "초속 1 m 보다 느리면 1 m 로" not in ko and "1 m/s when slower than 1 m/s" not in en
  for text in ("시속 9 km 밑에서도 모델이 원하는 만큼 조향합니다.", "시속 3 km 0.4초, 6 km 0.1초, 9 km 부터 0", "차에서는 아직 확인 전입니다."):
    assert text in ko, text
  assert "9 km/h" in en and "Not checked on a car yet." in en


# ---- 5 the 18:33 scene (kova_lowstop_1222) ---------------------------------------------------------------------------------
# kova_lowstop_1222 out/ks_8_9_12_13_14_15_16.npz (s/ana.py, the speed read at the frame start): v, the recovered model acceleration
# a, the C replay's curvature of the frame before (prev, a steering frame) and of the frame; the wheel of src/detail.txt's C column
# (wheel = 1.00 - 3200.8 x curvature, the controlsd fit of ana.txt); with 1.5 (kova_lowstop15_1223): the prev and the curvature of the
# C1.5 replay of the commit's module at the same frames (out/scene15.txt: the frames' v, a and the C replay values found as above)
SCENE = [
  ("18:33:03.712 #8, 3.4 km/h", 0.9423633813858032, -0.02854919151602774, -0.007598521938612589, -0.007493708178636188, 25.0),
  ("18:33:04.212 #8, 1.6 km/h", 0.44225433468818665, -0.01471709182568514, -0.00617989105965131, -0.006041378673346637, 20.3),
  ("18:32:45.211 #6, 6.8 km/h", 1.8940261602401733, 0.008160488374543279, 0.0018122224199093333, 0.001891548463680235, -5.1),
]


@pytest.mark.parametrize("name, v, a_lat, prev_c, want, wheel", SCENE)
def test_5_the_1833_scene_gives_the_c_replay(name, v, a_lat, prev_c, want, wheel):
  assert MIN_SPEED < v < LOW_SPEED, name
  got = low_speed_curvature(a_lat, prev_c, v)
  assert abs(got - want) < 1e-6, (name, got, want)
  assert round(1.00 - 3200.8 * got, 1) == wheel, name
  # c9a5bd3f2 (the car at 18:33) turned more below FLOOR; above FLOOR the same
  old = _c9a5bd3f2(a_lat, prev_c, v)
  assert (abs(old) > abs(got)) if v < FLOOR else (abs(old - got) < 1e-12), (name, old, got)
