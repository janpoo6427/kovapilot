"""kova_stopsmooth_1228 (janpoo 2026-12-28 09:47:08 message 1586908326292099213 '정1 B 에 C 더해서', the parent's plan 09:51:21 message
1586909389728518346, approved 10:48:37 message 1586923801562583114 '일단 계획대로 하자'): Hyundai / Kia CAN-FD with a radar only
(kovapilot/longitudinal/stand_creep.py) - 정1 the glide's cap lets go at most GLIDE_RELEASE_JERK and its deceleration has no switch
between 0.7 and 0.3 m left (the distance left counts at least 0.05 m as before), so it never lets go and brakes again before the stand
(log 00000869 07:41:56.9-59.2: -0.61 -> -0.15 -> -0.55 m/s^2). The scenes are test_creepgo_1224's closed loop (stop_drive). Numbers:
seconds, metres, m/s, m/s^2.
KOVA: 정1 B+C 새 시험 — 감속 셈 갈래 이음(바닥 그대로) · 상한 풀림 한도 · 레이더 0.1 m 계단 닫힌 고리(풀렸다 다시 밟힘 0.15 밑) ·
다른 차 장마다 같음. 옛 시험 손 0."""
from itertools import pairwise

import pytest

from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.longitudinal import stand_creep as sc
from openpilot.kovapilot.tests import test_creepgo_1224 as cg
from openpilot.kovapilot.tests import test_creepgo4_1224 as c4
from openpilot.kovapilot.tests import test_jamfix_1223 as jf
from openpilot.kovapilot.tests import test_lead_go_1207 as lg

P = cg.P
LEVELS = cg.LEVELS


def twitch(series):
  """Let go and braked again: for every peak the smaller of its rise over the lowest before it and its fall to the lowest after it,
  the largest (0 when it only lets go). KOVA: 풀렸다 다시 밟힘 폭."""
  best = 0.0
  for i in range(1, len(series) - 1):
    p = series[i]
    best = max(best, min(p - min(series[:i + 1]), p - min(series[i:])))
  return best


# --- 정1 C: the deceleration ---------------------------------------------------------------------------------------------------------

def test_the_glide_deceleration_has_no_switch_left_0_7_to_0_3_m():
  """Over GLIDE_TAIL_SPEED the even deceleration (at most twice the direct one) goes into the direct one straight between 0.7 and 0.3
  m left: never more than 0.1 m/s^2 a centimetre (it halved at the tail's distance, 0.506 m); as before over 0.7 and under 0.3 m."""
  keep = sc.GLIDE_TAIL_SPEED ** 2 / (2.0 * sc.GLIDE_TAIL_DECEL)
  for v in (0.5, 0.6, 0.7, 0.8):
    a = [sc.glide_accel(c / 100.0, v) for c in range(90, 19, -1)]
    assert max(abs(y - x) for x, y in pairwise(a)) <= 0.1, v
    for d in (0.75, 0.9):
      assert sc.glide_accel(d, v) == pytest.approx(-max(min((v * v - sc.GLIDE_TAIL_SPEED ** 2) / (2.0 * max(d - keep, 0.05)),
                                                             v * v / d), sc.GLIDE_TAIL_MIN))
    assert sc.glide_accel(0.25, v) == pytest.approx(-max(v * v / 0.5, sc.GLIDE_TAIL_MIN))
  assert (sc.GLIDE_BLEND_HIGH_M, sc.GLIDE_BLEND_LOW_M, sc.GLIDE_LEFT_MIN_M) == (0.7, 0.3, 0.05)


def test_the_distance_left_floor_is_as_before():
  """The distance left still counts at least 0.05 m (0.2 m stood the closed loop's car past the target - the parent asks): at 0.05 m
  or less left (or past it) the direct deceleration is v^2 / 0.1, under GLIDE_TAIL_SPEED as before."""
  for d in (0.05, 0.0, -0.2):
    assert sc.glide_accel(d, 0.3) == pytest.approx(-0.3 * 0.3 / (2.0 * 0.05))
  assert sc.glide_accel(0.6, 0.3) == pytest.approx(-0.3 * 0.3 / 1.2)


# --- 정1 B: the cap lets go slowly -------------------------------------------------------------------------------------------------

def glide_frames(a_prev, n=40, v=10.0 / 3.6, d0=8.0):
  """A glide started at 10 km/h 8 m behind a standing lead from the last plan a_prev, then n frames on the same speed and the lead
  coming in by our travel; the caps."""
  creep = c4.gate(a_prev=a_prev, v=v, d=d0)
  assert creep.glide and creep.cap == a_prev
  caps, d = [creep.cap], d0
  for i in range(11, 11 + n):
    d -= v * DT_MDL
    creep.update(cg.fake(d=d), allowed=True, standing=False, v_ego=v, personality=P.standard, lead_go_state=0, restoring=False,
                 a_prev=caps[-1], normal_stop_distance=cg.NORMAL[P.standard], now_ns=lg.T0 + i * lg.DT_NS)
    if not creep.glide:
      break
    caps.append(creep.cap)
  return caps


@pytest.mark.parametrize("a_prev", [-1.6, -1.3])
def test_the_glide_cap_lets_go_at_most_glide_release_jerk(a_prev):
  """From its start (the last plan) the cap rises at most GLIDE_RELEASE_JERK x dt a frame (was CREEP_RELEASE_JERK, 3.0) and goes down at
  most END_JERK x dt, never over 0; the rolled creep's and the creep's own limits as they are."""
  caps = glide_frames(a_prev)
  ups = [b - a for a, b in pairwise(caps)]
  assert len(ups) > 10 and max(ups) > 0.0
  assert max(ups) <= sc.GLIDE_RELEASE_JERK * DT_MDL + 1e-9 and min(ups) >= -sc.END_JERK * DT_MDL - 1e-9 and max(caps) <= 0.0
  assert 0.5 <= sc.GLIDE_RELEASE_JERK <= 1.0 and (sc.CREEP_RELEASE_JERK, sc.CREEP_JERK, sc.END_JERK) == (3.0, 0.5, 1.0)


# --- 정1: closed loop on the radar's 0.1 m steps -------------------------------------------------------------------------------------

def radar_steps(t, sm):
  """The radar's dRel in 0.1 m steps (log 00000869 07:41:58: 3.8 -> 3.7 m)."""
  ld = sm["radarState"].leadOne
  if ld.present:
    ld.dRel = round(float(ld.dRel) * 10.0) / 10.0


# KOVA kova_gapstop_1228 (janpoo 12/28 21:27:51 message 1587084666740154371 '1. A', 22:00:09 message 1587092796739948676 'A'):
# with each target 1.0 m farther these cells only (10 km/h relaxed tau 0.45, moreRelaxed tau 0.35 / 0.45) stand up to the target +
# 1.0 m (inside the creep's start door, it stays there - 4.34 / 5.04 / 5.45 m measured); every other cell as it was.
# KOVA: 그 칸만 끝 띠 목표 +0.3 → +1.0 m, 다른 칸 그대로
GAPSTOP_FAR = {(10.0, P.relaxed, 0.45), (10.0, P.moreRelaxed, 0.35), (10.0, P.moreRelaxed, 0.45)}


@pytest.mark.parametrize("tau", [0.15, 0.35, 0.45])
@pytest.mark.parametrize("level", LEVELS)
@pytest.mark.parametrize("v0k", [20.0, 10.0])
def test_a_glide_on_radar_steps_never_lets_go_and_brakes_again(v0k, level, tau):
  """From 20 / 10 km/h behind a lead standing all along, the radar's dRel in 0.1 m steps: the plan from the glide to the stand lets go
  and brakes again under 0.15 m/s^2 (the log: 0.40), one stand at the target -0.05 to +0.3, never closer than the target - 0.3, no
  FCW, the speed never up again."""
  target = sc.creep_target(level)
  rows = cg.stop_drive(level, tau=tau, v0=v0k / 3.6, seconds=30.0, event=radar_steps)
  s = c4.stop_numbers(rows)
  assert s["glide"] is not None and s["stands"] == 1 and s["rises"] == 0, s
  assert twitch([r["a"] for r in rows[s["glide"]:s["last"] + 1]]) < 0.15
  far = target + (1.0 if (v0k, level, tau) in GAPSTOP_FAR else 0.3)  # KOVA kova_gapstop_1228: those cells only
  assert target - 0.05 <= s["final"] <= far and s["closest"] >= target - 0.3 and not s["fcw"], s


# --- every other car -------------------------------------------------------------------------------------------------------------

OLD = {"GLIDE_RELEASE_JERK": 3.0, "GLIDE_BLEND_HIGH_M": 0.50625, "GLIDE_BLEND_LOW_M": 0.50624}


@pytest.mark.parametrize("name,long,radar", [("HYUNDAI_IONIQ_9", True, False), ("HYUNDAI_IONIQ_9", False, True), ("HYUNDAI_SONATA", True, True),
                                             ("TOYOTA_RAV4_TSS2", True, True), ("TESLA_MODEL_Y", True, True), ("VOLKSWAGEN_GOLF_MK7", True, True)])
def test_every_other_car_is_as_before(name, long, radar, monkeypatch):
  """A Hyundai CAN-FD without a radar or without openpilot longitudinal, a Hyundai CAN, a Toyota, a Tesla and a VW: no creep at all and
  every frame as with this task's numbers at their former values (the scene from 30 km/h to a standing lead and a launch)."""
  cp = jf.car_params(name, long=long, radar=radar)
  assert not sc.creep_car(cp)
  for kw in ({"cp": cp}, {"cp": cp, "v0": 0.0, "lead": c4.leave_lead, "seconds": 12.0}):
    rows = cg.stop_drive(**kw)
    with monkeypatch.context() as m:
      for k, v in OLD.items():
        m.setattr(sc, k, v)
      old = cg.stop_drive(**kw)
    assert rows == old
    assert not any(r["creep"] or r["end"] for r in rows)
