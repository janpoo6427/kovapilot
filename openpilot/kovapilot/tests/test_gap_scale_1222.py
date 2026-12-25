"""KOVA kova_gap70_1222 (janpoo 12/22 18:47:13 '1. A 현대 기아도 반영해줘', 18:52:48 '1,2,3,4단 모두 비율적으로 적절이 조절해줘 안전에 크게
영향받지 않게', 18:54:25 '급정지 판단이 되면 부딛히지 않게 감속하게 한다면?', 19:01:44 '속도별로 하지말고 차간 간격을 비율로 줄인다면?' = 꼴 B):
Tesla and Hyundai (Kia, Genesis) following time x 0.70 / 0.75 / 0.80 / 0.85 by gap level at every speed (6 m stop distance stays), the
hard brake restore (1.0 at once when the lead brakes hard, back over 3 s after 2 s calm), every other brand the same bytes.
KOVA kova_gap70_1222: 테슬라·현대 차간 배율(성향마다 하나)·급정지 되돌림·그 밖 브랜드 바이트 같음 시험.
KOVA kova_stopscale_1222 (janpoo 12/22 20:52:15 'B'): the expected distances of test_following_distance_numbers have the stop distance
x the scale too (13.3 -> 11.5 m ...). KOVA: 따라가는 거리 기대값만 멈춤 6 m x 배율로 바꿈.
KOVA kova_gapc2_1222 (janpoo 12/22 22:02:53 'C2'): the scale goes by the speed (60 km/h and down the level's scale, 100 km/h and
up 1.0, straight between): test_scale_same_at_every_speed is test_scale_by_speed and the expected distances over 60 km/h of
test_following_distance_numbers are the C2 ones (28.5 -> 40.7 m ...). KOVA: 시속 60 km 넘는 기대값만 C2 로 바꿈.
KOVA kova_gaph13_1223 (janpoo 12/23 05:42:10 'B 하자' = H1.3): over 100 km/h the scale goes on up (1.0 -> 1.3 at 130 km/h, 1.3
above): the expected scales over 100 km/h of test_scale_by_speed and the 120 km/h distance of test_following_distance_numbers
(47.7 -> 57.2 m) are the H1.3 ones. KOVA: 시속 100 km 넘는 기대값만 H1.3 으로 바꿈.
"""
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.config import upstream_v10
from openpilot.kovapilot.longitudinal import gap_scale as gs
from openpilot.kovapilot.tests.gap_car_params import car_params
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import STOP_DISTANCE, get_T_FOLLOW
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.controls.radard import KalmanParams, Track
from openpilot.selfdrive.test.longitudinal_maneuvers.maneuver import Maneuver

P = log.LongitudinalPersonality
LEVELS = (P.aggressive, P.standard, P.relaxed, P.moreRelaxed)
SPEEDS_KPH = (0.0, 30.0, 59.9, 60.0, 80.0, 100.0, 120.0, 130.0)
SCALE_B = {P.aggressive: 0.70, P.standard: 0.75, P.relaxed: 0.80, P.moreRelaxed: 0.85}


def lead(present=True, d=30.0, v_rel=0.0, a=0.0, v_lead=15.0):
  return SimpleNamespace(present=present, dRel=d, vRel=v_rel, aLeadK=a, vLead=v_lead)


@pytest.mark.parametrize("brand", ["tesla", "hyundai", "toyota"])
@pytest.mark.parametrize("level", LEVELS)
def test_scale_by_speed(brand, level):
  # KOVA kova_gapc2_1222: the level's scale at 60 km/h and down, 1.0 at 100 km/h, straight between (was: the same at every
  # speed); kova_gaph13_1223: 1.0 -> 1.3 straight from 100 to 130 km/h, 1.3 above (was: 1.0 at 100 km/h and up).
  # KOVA: 시속 따라(옛: 속도 상관없이 같음 · C2 100 km 위 1.0 -> H1.3 130 km 위 1.3)
  scale = gs.GapScale(DT_MDL, gs.gap_scale_car(car_params(brand)))
  for kph in SPEEDS_KPH:
    got = scale.update(level, lead(v_lead=kph * CV.KPH_TO_MS), kph * CV.KPH_TO_MS)
    low = SCALE_B[level]
    want = (low + (1.0 - low) * min(max((kph - 60.0) / 40.0, 0.0), 1.0) + 0.3 * min(max((kph - 100.0) / 30.0, 0.0), 1.0)
            if brand in ("tesla", "hyundai") else 1.0)
    assert got == pytest.approx(want, abs=1e-12), (brand, level, kph)
  assert gs.table_scale(level) == SCALE_B[level]


def test_scale_cars():
  assert gs.gap_scale_car(car_params("tesla")) and gs.gap_scale_car(car_params("hyundai"))
  assert not gs.gap_scale_car(car_params("toyota"))
  # stock longitudinal (the MPC is FCW only there) and unknown levels keep 1.0
  assert not gs.gap_scale_car(car_params("tesla", op_long=False)) and not gs.gap_scale_car(car_params("hyundai", op_long=False))
  assert gs.table_scale(99) == 1.0


@pytest.mark.parametrize("level, kph, metres", [
  (P.aggressive, 30, 11.5), (P.aggressive, 50, 16.4), (P.aggressive, 100, 40.7), (P.aggressive, 120, 57.2),
  (P.standard, 50, 19.6), (P.standard, 100, 46.3), (P.relaxed, 100, 54.6), (P.moreRelaxed, 100, 61.6),
])
def test_following_distance_numbers(level, kph, metres):
  # the lead MPC distance at equal speed: T x scale x v + 6 m x scale (kova_stopscale_1222; long_mpc: safe obstacle distance - the
  # lead's stopping one)
  if level == P.relaxed and upstream_v10.GAP_RELAXED_145:
    pytest.skip("relaxed 1.45 s with GAP_RELAXED_145 on")
  v = kph * CV.KPH_TO_MS
  k = gs.speed_scale(level, v)  # KOVA kova_gapc2_1222: the scale at that speed (kova_gaph13_1223: 1.0 at 100, 1.2 at 120 km/h)
  assert round(get_T_FOLLOW(level) * k * v + gs.stop_distance(k, STOP_DISTANCE), 1) == metres
  assert round(get_T_FOLLOW(level) * gs.table_scale(level), 4) == {P.aggressive: 0.875, P.standard: 1.0875, P.relaxed: 1.4,
                                                                   P.moreRelaxed: 1.7}[level]


def test_hard_brake_thresholds():
  assert gs.hard_brake(lead(a=-2.0)) and not gs.hard_brake(lead(a=-1.99))
  assert gs.hard_brake(lead(v_rel=-0.51, d=2.49 * 0.51))
  assert not gs.hard_brake(lead(v_rel=-0.51, d=2.5 * 0.51))  # time to collision 2.5 s: not under it
  assert not gs.hard_brake(lead(v_rel=-0.5, d=0.2))           # -0.5 m/s is not closing in
  assert not gs.hard_brake(lead(present=False, a=-5.0)) and not gs.hard_brake(None)
  assert gs.calm(lead(a=-0.49)) and not gs.calm(lead(a=-0.5))
  assert gs.calm(lead(v_rel=-1.0, d=4.01)) and not gs.calm(lead(v_rel=-1.0, d=4.0))
  assert gs.calm(lead(present=False, a=-9.0)) and gs.calm(None)


def run_frames(scale, items):
  out = []
  for level, ld in items:
    out.append(scale.update(level, ld))
  return np.array(out)


def test_restore_hold_and_ramp():
  s = gs.GapScale(DT_MDL, True)
  calm_lead, brake = lead(), lead(a=-3.0)
  assert run_frames(s, [(P.aggressive, calm_lead)] * 5)[-1] == 0.70
  # the hard brake frame itself is 1.0
  assert s.update(P.aggressive, brake) == 1.0 and s.restoring and s.restore_count == 1
  hold = round(gs.RELEASE_HOLD_TIME / DT_MDL)  # 40 frames
  out = run_frames(s, [(P.aggressive, calm_lead)] * (hold - 1))
  assert np.all(out == 1.0) and s.restoring  # 1.95 s calm: still 1.0
  first = s.update(P.aggressive, calm_lead)  # 2.0 s calm: released, the 3 s ramp starts
  assert not s.restoring and first == pytest.approx(1.0 - 0.30 * DT_MDL / gs.RELEASE_RAMP_TIME)
  ramp = round(gs.RELEASE_RAMP_TIME / DT_MDL)  # 60 frames
  out = run_frames(s, [(P.aggressive, calm_lead)] * (ramp - 1))
  assert np.all(np.diff(np.r_[first, out]) < 0.0) and out[-1] == 0.70 and s.ramp is None
  assert s.update(P.aggressive, calm_lead) == 0.70


def test_restore_timer_restarts_and_ramp_breaks():
  s = gs.GapScale(DT_MDL, True)
  s.update(P.standard, lead(a=-2.5))
  run_frames(s, [(P.standard, lead())] * 30)
  # not calm (lead braking -1.0) in the hold: the 2 s count starts again, still 1.0
  assert s.update(P.standard, lead(a=-1.0)) == 1.0 and s.calm_time == 0.0
  run_frames(s, [(P.standard, lead())] * 39)
  assert s.restoring
  s.update(P.standard, lead())
  assert not s.restoring
  run_frames(s, [(P.standard, lead())] * 10)  # on the ramp
  assert 0.75 < s.scale < 1.0
  assert s.update(P.standard, lead(v_rel=-5.0, d=10.0)) == 1.0 and s.restore_count == 2  # closing in, 2 s to go: 1.0 at once
  # no lead for 2 s releases too
  out = run_frames(s, [(P.standard, lead(present=False))] * 40)
  assert out[-2] == 1.0 and out[-1] < 1.0


def test_restore_off_and_disabled():
  s = gs.GapScale(DT_MDL, True, restore=False)
  assert s.update(P.relaxed, lead(a=-6.0)) == 0.80 and s.restore_count == 0
  d = gs.GapScale(DT_MDL, False)
  assert d.update(P.aggressive, lead(a=-6.0)) == 1.0 and d.update(P.aggressive, lead()) == 1.0


def maneuver_run(CP, personality, v0, d0, breakpoints, v_lead_values, duration):
  m = Maneuver("gap70", duration, initial_speed=v0, lead_relevancy=True, initial_distance_lead=d0,
               speed_lead_values=v_lead_values, breakpoints=breakpoints, cruise_values=[v0 + 5.0] * len(breakpoints),
               personality=personality)
  m.planner = LongitudinalPlanner(CP, init_v=m.v_ego[0])
  m.track = Track(0, float(m.v_lead[0]), KalmanParams(DT_MDL))
  t_follow, scales = [], []
  for i in range(len(m.t) - 1):
    m._step(i)
    t_follow.append(float(m.planner.mpc.params[0, 4]))
    scales.append(float(m.planner.kova_gap_scale))
  d_rel = m.x_lead[:len(m.t)] - m.x_ego
  return m, np.array(t_follow), np.array(scales), d_rel


@pytest.mark.parametrize("brand", ["tesla", "hyundai", "toyota"])
@pytest.mark.parametrize("level", [P.aggressive, P.standard])
def test_mpc_follow_time_is_scaled(brand, level):
  v = 50 * CV.KPH_TO_MS
  d0 = get_T_FOLLOW(level) * v + STOP_DISTANCE
  m, t_follow, scales, _ = maneuver_run(car_params(brand), level, v, d0, [0.0, 10.0], [v, v], 10.0)
  want = get_T_FOLLOW(level) * (SCALE_B[level] if brand != "toyota" else 1.0)
  assert np.all(t_follow == want), (brand, level, np.unique(t_follow))
  if brand == "toyota":  # other brands: exactly the stock following time every frame, scale 1.0
    assert np.all(scales == 1.0) and not m.planner.kova_gap.enabled and m.planner.mpc.kova_gap_scale == 1.0


@pytest.mark.parametrize("brand", ["tesla", "hyundai"])
@pytest.mark.parametrize("kph", [30, 50, 80, 100])
def test_lead_hard_stop_restores_no_crash(brand, kph):
  # following at the new gap, the lead stops at -4 m/s^2: the restore is 1.0 within the first frames of the stop, no crash
  v = kph * CV.KPH_TO_MS
  d0 = get_T_FOLLOW(P.aggressive) * SCALE_B[P.aggressive] * v + STOP_DISTANCE
  t_stop = v / 4.0
  m, t_follow, scales, d_rel = maneuver_run(car_params(brand), P.aggressive, v, d0, [0.0, 3.0, 3.0 + t_stop, 40.0],
                                            [v, v, 0.0, 0.0], 40.0)
  assert d_rel.min() > 2.0, (brand, kph, d_rel.min())
  restored = np.flatnonzero(scales == 1.0)
  assert len(restored) and m.t[restored[0]] < 3.0 + 1.0, (brand, kph)
  assert np.all(t_follow[scales == 1.0] == get_T_FOLLOW(P.aggressive))


def test_other_brand_hard_stop_stock_follow_time():
  # Toyota through a hard stop: the stock following time every frame and no restore count (bytes as before)
  v = 80 * CV.KPH_TO_MS
  m, t_follow, scales, _ = maneuver_run(car_params("toyota"), P.aggressive, v, 40.0, [0.0, 3.0, 8.5, 30.0], [v, v, 0.0, 0.0], 30.0)
  assert np.all(t_follow == get_T_FOLLOW(P.aggressive)) and np.all(scales == 1.0) and m.planner.kova_gap.restore_count == 0
