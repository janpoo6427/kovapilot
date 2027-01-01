"""kova_gapstop3_1228 (janpoo 2026-12-28 23:01:38 message 1587108269057380353 '그럼 더 일찍 조절하면 안되?', 23:16:07 message
1587111913332940954 '그냥 바로 하면 안되? 아침에 쓸수있게'): the glide's early adjustment (kovapilot/longitudinal/stand_creep.py
glide_short / glide_late) - a glide started under 12 km/h asking more than the plan it starts from brakes as its cap while the others
brake less (down to 1.0 m/s^2 at most) and, with a late car, sees the distance left at its own deceleration. The farthest level from
10 km/h towards a standing lead stands without a jolt and never past the target; in the scenes below glides started over 12 km/h, the
other levels and every other car are as with the adjustment off (GLIDE_EARLY_SPEED 0), frame for frame (a short glide started under
12 km/h on another level elsewhere may change: kova_gapstop3_1228 RESULT3 3). The scenes are test_creepgo_1224's closed loop (stop_drive).
Numbers: seconds, metres, m/s, m/s^2.
KOVA: 일찍 조절 새 시험 — 더 멂 단 시속 10 km '툭' 없음·목표 안 지나침 · 앞 계획이 덜 밟으면 1.0 m/s² 까지만 더 · 늦은 차 · 아래 장면에서는 시속 12 km 넘어
켠 A·다른 단·다른 차가 일찍 조절 끔과 장마다 같음(다른 장면의 다른 단 짧은 자리 A 는 바뀔 수 있음 — RESULT3 3절). 옛 시험 손 0."""
import pytest

from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.longitudinal import stand_creep as sc
from openpilot.kovapilot.tests import test_creepgo_1224 as cg
from openpilot.kovapilot.tests import test_creepgo4_1224 as c4
from openpilot.kovapilot.tests import test_jamfix_1223 as jf
from openpilot.kovapilot.tests import test_lead_go_1207 as lg

P = cg.P
FAR = P.moreRelaxed


def off(fn, *a, **kw):
  """The early adjustment off (GLIDE_EARLY_SPEED 0: no glide is short) - 795f63219 on every path. KOVA: 일찍 조절 끔"""
  mp = pytest.MonkeyPatch()
  try:
    mp.setattr(sc, "GLIDE_EARLY_SPEED", 0.0)
    return fn(*a, **kw)
  finally:
    mp.undo()


def same(rows, old):
  return len(rows) == len(old) and all(r["a"] == o["a"] and r["v"] == o["v"] and r["stop"] == o["stop"] and r["why"] == o["why"]
                                       for r, o in zip(rows, old, strict=True))


def start(*, v, d, a_prev, a_ego, level=FAR):
  """11 frames (20 Hz) of the same inputs with carState.aEgo, the lead standing from the first (0.5 s at the 11th); the creep."""
  creep = sc.StandCreep(jf.car_params(), DT_MDL)
  for i in range(11):
    sm = cg.fake(d=d)
    sm["carState"].aEgo = a_ego
    creep.update(sm, allowed=True, standing=False, v_ego=v, personality=level, lead_go_state=0, restoring=False, a_prev=a_prev,
                 normal_stop_distance=cg.NORMAL[level], now_ns=lg.T0 + i * lg.DT_NS)
  return creep


def test_the_numbers():
  assert (sc.GLIDE_EARLY_SPEED, sc.GLIDE_EARLY_DECEL, sc.GLIDE_LATE_CAR_GAP) == (12.0 / 3.6, 1.0, 0.5)


def test_a_short_glide_and_a_late_car_are_marked_at_the_start():
  """10 km/h 8 m behind the lead on the farthest level (the target 4.5 m - the glide asks -1.82) with the last plan -1.1: short; the car
  braking as the plan: not late; not braking yet: late. At 15 km/h, or with the last plan -2.0, not short."""
  c = start(v=10.0 / 3.6, d=8.0, a_prev=-1.1, a_ego=-1.1)
  assert c.glide and c.reason == "start gliding" and c.glide_short and not c.glide_late
  c = start(v=10.0 / 3.6, d=8.0, a_prev=-1.1, a_ego=0.0)
  assert c.glide and c.glide_short and c.glide_late
  c = start(v=15.0 / 3.6, d=8.0, a_prev=-1.1, a_ego=0.0)
  assert c.glide and not c.glide_short and not c.glide_late
  c = start(v=10.0 / 3.6, d=8.0, a_prev=-2.0, a_ego=0.0)
  assert c.glide and not c.glide_short and not c.glide_late


@pytest.mark.parametrize("k_true", [0.0, 0.25])
@pytest.mark.parametrize("tau", [0.15, 0.35, 0.45])
def test_the_farthest_level_from_10_kmh_stands_without_a_jolt(tau, k_true):
  """From 10 km/h behind a lead standing all along (test_creepgo4's scene): one stand at the target +0 to +1.0 (never past it), at the
  stand -0.35 at most, the plan never over 0, no FCW. The car of 0.45 s stood 0.9 m short at -0.49 with the adjustment off (measured
  5.415 m, -0.489) - the late car stands at the target +0.1 now (4.601 m, -0.05)."""
  target = sc.creep_target(FAR)
  kw = {"tau": tau, "v0": 10.0 / 3.6, "radar_bias_s": k_true, "seconds": 30.0}
  s = c4.stop_numbers(cg.stop_drive(FAR, **kw))
  assert s["glide"] is not None and s["stands"] == 1 and s["rises"] == 0, s
  assert target - 1e-6 <= s["final"] <= target + 1.0 and s["closest"] >= target - 1e-6, s
  assert s["stand_acar"] >= -0.35 and s["plan_max"] <= 1e-9 and not s["fcw"], s
  if tau == 0.45:
    o = c4.stop_numbers(off(cg.stop_drive, FAR, **kw))
    assert o["stand_acar"] < -0.45 and o["final"] > target + 0.8, o


@pytest.mark.parametrize("tau", [0.15, 0.3])
@pytest.mark.parametrize("d_model", [3.6, 4.0])
@pytest.mark.parametrize("v0k", [10.0, 12.0])
def test_a_model_stopping_near_the_lead_lets_the_glide_hold_on(v0k, d_model, tau):
  """The model stopping near the lead (3.6 / 4.0 m) and the lead MPC letting go (log 00000869 #9): the short glide brakes as its cap
  while they brake less - never nearer the lead than with the adjustment off (with the car of 0.15 s 0.2 m farther at least), the plan
  never under the lower of off's lowest and -GLIDE_EARLY_DECEL (0.001 m/s^2 for the others' own frames - 0.0003 measured), no FCW.
  KOVA: 모델이 앞차 가까이 서려 하고 MPC 가 풀 때 — 끔보다 가깝지 않음"""
  kw = {"tau": tau, "v0": v0k / 3.6, "d_model": d_model, "decel": 0.8, "seconds": 30.0}
  rows, old = cg.stop_drive(FAR, **kw), off(cg.stop_drive, FAR, **kw)
  s, o = c4.stop_numbers(rows), c4.stop_numbers(old)
  assert s["glide"] is not None and s["stands"] == 1 and not s["fcw"], s
  assert s["closest"] >= o["closest"] - 1e-6 + (0.2 if tau == 0.15 else 0.0), (s, o)
  low_old = min(r["a"] for r in old)
  assert min(r["a"] for r in rows) >= min(low_old, -sc.GLIDE_EARLY_DECEL) - 1e-3


@pytest.mark.parametrize("v0k", [30.0, 20.0, 10.0])
@pytest.mark.parametrize("tau", [0.15, 0.45])
@pytest.mark.parametrize("level", [P.aggressive, P.standard, P.relaxed])
def test_the_other_levels_are_as_before(level, tau, v0k):
  kw = {"tau": tau, "v0": v0k / 3.6, "seconds": 30.0}
  assert same(cg.stop_drive(level, **kw), off(cg.stop_drive, level, **kw))


@pytest.mark.parametrize("tau", [0.15, 0.45])
@pytest.mark.parametrize("v0k", [30.0, 20.0])
def test_a_glide_started_over_12_kmh_is_as_before(v0k, tau):
  kw = {"tau": tau, "v0": v0k / 3.6, "seconds": 30.0}
  assert same(cg.stop_drive(FAR, **kw), off(cg.stop_drive, FAR, **kw))


@pytest.mark.parametrize("name,long,radar", [("HYUNDAI_IONIQ_9", True, False), ("HYUNDAI_IONIQ_9", False, True), ("HYUNDAI_SONATA", True, True),
                                             ("TOYOTA_RAV4_TSS2", True, True), ("TESLA_MODEL_Y", True, True)])
def test_every_other_car_is_as_before(name, long, radar):
  cp = jf.car_params(name, long=long, radar=radar)
  assert not sc.creep_car(cp)
  kw = {"cp": cp, "v0": 10.0 / 3.6, "seconds": 20.0}
  assert same(cg.stop_drive(FAR, **kw), off(cg.stop_drive, FAR, **kw))
