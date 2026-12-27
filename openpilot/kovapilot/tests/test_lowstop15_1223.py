"""KOVA kova_lowstop15_1223 (janpoo 12/23 09:21:56 '1.5배로 하는데, 수정전에 영상 로그도 받아서 한번 원인을 더 정확하게 체크해보자'): the
labs low speed curvature (steering.low_speed_curvature, kovapilot/lateral/low_speed_curvature.py) is at most MAX_GAIN = 1.5 times the
stock curvature: below FLOOR = LOW_SPEED / sqrt(1.5) = 2.0412 m/s (7.35 km/h) exactly 1.5 times; d305a501e had MAX_GAIN 2.0 (FLOOR
1.7678 m/s, 6.36 km/h).

1 below FLOOR (0.31~2.03 m/s): the raw curvature, taken out of low_speed_curvature itself (two prev values), is exactly 1.5 times the
  stock a / 2.5**2 (1e-12); from FLOOR to LOW_SPEED low_speed_curvature is d305a501e's (1e-12, the smoothing included); at or above
  LOW_SPEED, at or below MIN_SPEED, off and on an error apply gives the action it was given (the same object)
2 no step at the new FLOOR: the curvatures at FLOOR - eps and FLOOR + eps differ by the order of eps
3 everywhere (0.3 < v < 2.5, both signs) the raw curvature is at most 1.5 times the stock one (+1e-12)
4 against d305a501e: below 1.77 m/s new / old = 0.75, from 1.77 to 2.04 m/s less (v**2 / FLOOR**2), from 2.04 to 2.5 m/s the same
5 the smoothing (the weight of the new value) and the switching (decision 1 A) are d305a501e's
6 the constants: MAX_GAIN 1.5, FLOOR 2.0412 m/s (7.35 km/h), MAX_GAIN x FLOOR**2 = LOW_SPEED**2, the others as in d305a501e
7 the description: ko '7.3 km' and '1.5배', en '7.3 km/h' and '1.5 times'; the 6.4 km and the twice are gone
KOVA: 저속 꺾기 1.5배 시험(바닥 밑 순정 x 1.5, 바닥~9 km 는 전과 같음, 이음, 어디서나 최대 1.5, 옛 판 대비 0.75, 다듬기·켜고 끄기 같음, 상수, 설명).
"""
import math

import numpy as np
import pytest

from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.config import kova_params_cache
from openpilot.kovapilot.config.kova_params import bundled_setting
from openpilot.kovapilot.lateral import low_speed_curvature as lsc
from openpilot.kovapilot.lateral.low_speed_curvature import (DIST, FLOOR, LOW_SPEED, LOW_SPEED_CURVATURE_KEY, MAX_GAIN, MIN_SPEED,
                                                              READ_EVERY, TAU_MAX, LowSpeedCurvature, low_speed_curvature)
from openpilot.kovapilot.tests.test_lowspeedsteer_1222 import ANGLE_RAW, FakeLog, _action, _made, _out
from openpilot.selfdrive.controls.lib.drive_helpers import smooth_value

OLD_GAIN = 2.0  # d305a501e (kova_lowstopc_1222)
OLD_FLOOR = LOW_SPEED / math.sqrt(OLD_GAIN)  # 1.7678 m/s
BELOW = (0.31, 0.5, 0.8, 1.0, 1.3, 1.6, 1.7, 1.75, 1.77, 1.8, 1.9, 2.0, 2.03)
ABOVE = (FLOOR, 2.05, 2.1, 2.2, 2.3, 2.4, 2.49)
A_POINTS = (-0.11, -0.05, -0.02, 0.006, 0.03, 0.08)
PREVS = (-0.02, -0.004, 0.0, 0.011)


@pytest.fixture(autouse=True)
def _fresh_cache(monkeypatch):
  monkeypatch.setattr(kova_params_cache, "_shared", None)


def _stock(a_lat):
  """Stock get_action_from_model below 2.5 m/s: a / max(2.5, v)**2 = a / 2.5**2."""
  return a_lat / LOW_SPEED ** 2


def _d305a501e(a_lat, prev, v):
  """low_speed_curvature as d305a501e has it: a / max(LOW_SPEED / sqrt(2), v)**2, the same smoothing."""
  tau = min(max(DIST / max(v, MIN_SPEED) - DIST / LOW_SPEED, 0.0), TAU_MAX)
  return float(smooth_value(a_lat / max(OLD_FLOOR, v) ** 2, prev, tau, DT_MDL))


def _raw_and_weight(fn, a_lat, v):
  """The raw curvature and the weight of the new value of a smoothed sum fn(a, prev, v) = w * raw + (1 - w) * prev (two prevs)."""
  r0 = fn(a_lat, 0.0, v)
  r1 = fn(a_lat, 1.0, v)
  w = 1.0 - (r1 - r0)
  return r0 / w, w


# ---- 1 below FLOOR 1.5 times stock, from FLOOR as before, the action itself ------------------------------------------------
@pytest.mark.parametrize("v", BELOW)
@pytest.mark.parametrize("a_lat", A_POINTS)
def test_1_below_the_floor_exactly_1_5_times_stock(v, a_lat):
  assert MIN_SPEED < v < FLOOR
  raw, w = _raw_and_weight(low_speed_curvature, a_lat, v)
  assert 0.0 < w <= 1.0
  assert abs(raw / _stock(a_lat) - 1.5) < 1e-12, (v, a_lat, raw)
  assert abs(raw - a_lat / FLOOR ** 2) <= 1e-12 * abs(raw), (v, a_lat)  # the module's sum a / max(FLOOR, v)**2
  assert abs(low_speed_curvature(a_lat, raw, v) - raw) <= 1e-12 * abs(raw)  # prev = raw gives raw back


@pytest.mark.parametrize("v", ABOVE)
@pytest.mark.parametrize("a_lat", A_POINTS)
def test_1_from_the_floor_to_9_kmh_as_d305a501e(v, a_lat):
  assert FLOOR <= v < LOW_SPEED
  for prev in PREVS:
    assert abs(low_speed_curvature(a_lat, prev, v) - _d305a501e(a_lat, prev, v)) < 1e-12, (v, a_lat, prev)


@pytest.mark.parametrize("case", ["at 2.5 m/s", "above 2.5 m/s", "at 0.3 m/s", "below 0.3 m/s", "saved 0", "labs off", "an error"])
def test_1_out_of_range_off_and_an_error_give_the_action_itself(case, monkeypatch):
  values = {"labs.enabled": 1, LOW_SPEED_CURVATURE_KEY: 1}
  if case == "saved 0":
    values[LOW_SPEED_CURVATURE_KEY] = 0
  elif case == "labs off":
    values["labs.enabled"] = 0
  ls = _made(ANGLE_RAW, values)
  monkeypatch.setattr(lsc, "cloudlog", FakeLog())
  v = {"at 2.5 m/s": LOW_SPEED, "above 2.5 m/s": 4.0, "at 0.3 m/s": MIN_SPEED, "below 0.3 m/s": 0.1}.get(case, 1.5)
  out = {"action": "a string"} if case == "an error" else _out()
  for i in range(3 * READ_EVERY):
    action = _action()
    assert ls.apply(action, out, _action(-0.004), v, i % 3 != 0) is action, (case, i)
  assert ls.active == (case not in ("saved 0", "labs off")), case
  if ls.active:  # on: below FLOOR the new curvature (a new Action, the given one unchanged)
    action, prev, out = _action(), _action(-0.004), _out()
    got = ls.apply(action, out, prev, 1.5, True)
    assert got is not action and action.desiredCurvature == float(np.float32(-0.008))
    assert got.desiredCurvature == float(np.float32(low_speed_curvature(float(out["action"][0, 0]), float(prev.desiredCurvature), 1.5)))


# ---- 2 no step at the new FLOOR -------------------------------------------------------------------------------------------
@pytest.mark.parametrize("a_lat, prev_c", [(-0.05, -0.008), (0.03, 0.011), (-0.02, 0.0), (-0.11, 0.0)])
def test_2_no_step_at_the_new_floor(a_lat, prev_c):
  rates = []
  for eps in (1e-3, 1e-4, 1e-5, 1e-6):
    step = abs(low_speed_curvature(a_lat, prev_c, FLOOR + eps) - low_speed_curvature(a_lat, prev_c, FLOOR - eps))
    rates.append(step / eps)
  # a step of size J would give J / eps (1e6 J at 1e-6); the sum's slopes on the two sides are below 0.1 per m/s
  assert max(rates) < 0.1, rates


# ---- 3 at most 1.5 times stock everywhere ----------------------------------------------------------------------------------
def test_3_at_most_1_5_times_stock_everywhere():
  n = 0
  for v in np.linspace(MIN_SPEED + 1e-6, LOW_SPEED - 1e-6, 400):
    for a_lat in (-0.11, -0.03, 0.004, 0.08):
      raw, _ = _raw_and_weight(low_speed_curvature, a_lat, float(v))
      ratio = raw / _stock(a_lat)
      assert 1.0 - 1e-12 <= ratio <= MAX_GAIN + 1e-12, (v, a_lat, ratio)  # never under stock, never over 1.5 times
      n += 1
  assert n == 1600


# ---- 4 against d305a501e ---------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("a_lat", A_POINTS)
def test_4_against_d305a501e(a_lat):
  for v in (0.31, 0.5, 0.8, 1.0, 1.3, 1.6, 1.7, 1.75, 1.76):  # below 1.77 m/s: 0.75 (1.5 / 2)
    new, _ = _raw_and_weight(low_speed_curvature, a_lat, v)
    old, _ = _raw_and_weight(_d305a501e, a_lat, v)
    assert abs(new / old - 0.75) < 1e-12, (v, new / old)
  for v in (1.78, 1.85, 1.9, 1.95, 2.0, 2.04):  # from 1.77 to 2.04 m/s: less, by v**2 / FLOOR**2
    new, _ = _raw_and_weight(low_speed_curvature, a_lat, v)
    old, _ = _raw_and_weight(_d305a501e, a_lat, v)
    assert abs(new) < abs(old) and abs(new / old - v ** 2 / FLOOR ** 2) < 1e-12, (v, new / old)
  for v in ABOVE:  # from 2.04 to 2.5 m/s: the same
    new, _ = _raw_and_weight(low_speed_curvature, a_lat, v)
    old, _ = _raw_and_weight(_d305a501e, a_lat, v)
    assert abs(new / old - 1.0) < 1e-12, (v, new / old)


# ---- 5 the smoothing and the switching as d305a501e --------------------------------------------------------------------------
def test_5_the_smoothing_is_d305a501e():
  for v in np.linspace(MIN_SPEED + 1e-6, LOW_SPEED - 1e-6, 200):
    for a_lat in (-0.05, 0.03):
      _, w_new = _raw_and_weight(low_speed_curvature, a_lat, float(v))
      _, w_old = _raw_and_weight(_d305a501e, a_lat, float(v))
      assert abs(w_new - w_old) < 1e-12, v
  assert (DIST, TAU_MAX) == (0.5, 2.0)
  # 0.4 s at 3 km/h, 0.1 s at 6 km/h, 0 from 9 km/h (kova_params.json description)
  for kph, want in ((3.0, 0.4), (6.0, 0.1), (9.0, 0.0)):
    v = kph / 3.6
    assert abs(max(DIST / max(v, MIN_SPEED) - DIST / LOW_SPEED, 0.0) - want) < 1e-9, kph


def test_5_the_switching_is_decision_1_a(monkeypatch):
  wanted, reads = {"on": True}, []

  def running(params, CP):
    reads.append(len(reads))
    return wanted["on"]
  monkeypatch.setattr(lsc, "running_low_speed_curvature", running)
  monkeypatch.setattr(lsc, "cloudlog", FakeLog())
  ls = LowSpeedCurvature(None, None)

  def step(v, lat):
    action = _action()
    return ls.apply(action, _out(), _action(-0.004), v, lat) is not action

  assert not any(step(1.5, True) for _ in range(30)) and ls.wanted and not ls.active  # on read, not taken while steering
  assert step(1.5, False) and ls.active  # taken on a frame without lateral control
  wanted["on"] = False
  assert all(step(1.0, True) for _ in range(20)) and not ls.wanted and ls.active  # off read (frame 40), waits while steering
  assert not step(LOW_SPEED, True) and not ls.active  # taken at 2.5 m/s
  assert len(reads) == ls.reads == math.ceil(52 / READ_EVERY) == 3
  assert [line for line in lsc.cloudlog.lines if line[0] == "info"] == [("info", "kova_low_speed_curvature: on"),
                                                                        ("info", "kova_low_speed_curvature: off")]


# ---- 6 the constants -------------------------------------------------------------------------------------------------------
def test_6_the_constants():
  assert MAX_GAIN == 1.5
  assert FLOOR == LOW_SPEED / math.sqrt(MAX_GAIN)
  assert abs(FLOOR - 2.0412) < 1e-4 and abs(FLOOR * 3.6 - 7.35) < 0.01
  assert abs(MAX_GAIN * FLOOR ** 2 - LOW_SPEED ** 2) < 1e-12
  assert (LOW_SPEED, MIN_SPEED, DIST, TAU_MAX, READ_EVERY) == (2.5, 0.3, 0.5, 2.0, 20)  # as in d305a501e
  assert LOW_SPEED_CURVATURE_KEY == "steering.low_speed_curvature"


# ---- 7 the description -----------------------------------------------------------------------------------------------------
def test_7_the_description_says_7_3_kmh_and_1_5_times():
  s = bundled_setting(LOW_SPEED_CURVATURE_KEY)
  ko, en = s["description"]["ko"], s["description"]["en"]
  assert "시속 7.3 km 보다 느리면 7.3 km 로 셈해 순정의 최대 1.5배까지만" in ko
  assert "7.3 km/h when slower than 7.3 km/h, so at most 1.5 times the stock steering" in en
  assert "6.4 km" not in ko and "2배" not in ko and "6.4 km/h" not in en and "2 times" not in en
