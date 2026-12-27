"""KOVA kova_gapc2_1222 (janpoo 12/22 22:02:53 글 1584919159295180814 'C2', 22:03:15 글 1584919251276271712 '그럼 고속에서는 거리를 좀
더 두자'): on Tesla and Hyundai (Kia, Genesis) with openpilot longitudinal the gap scale goes by the speed - the gap level's scale
(0.70 / 0.75 / 0.80 / 0.85) at 60 km/h and down, 1.0 (the original gap) at 100 km/h and up, straight between; the stop distance is
6 m x that scale, the hard brake restore 1.0 at any speed and its 3 s ramp back to the frame's speed scale; every other brand and
stock longitudinal the same bytes.
KOVA kova_gapc2_1222: 테슬라·현대 차간 배율 시속 따라(60 km 밑 성향 배율·100 km 위 1.0·사이 곧게)·멈춤 6 m x 배율·되돌림 1.0·그 밖
브랜드 같은 바이트 시험.
KOVA kova_gaph13_1223 (janpoo 12/23 05:42:10 'B 하자' = H1.3): 1.0 -> 1.3 straight from 100 to 130 km/h and 1.3 above, the restore
max(1.0, the speed scale): want_scale and the expected values over 100 km/h (130 km/h 1.3 and 7.8 m, the restore at 120 km/h 1.2
and 7.2 m, the 120 km/h hard stops from the H1.3 gap) are the H1.3 ones; test_restore_is_one_at_any_speed is
test_restore_is_never_under_the_speed_scale. KOVA: 시속 100 km 넘는 기대값만 H1.3 으로 바꿈(되돌림 시험 이름도).
"""
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.longitudinal import gap_scale as gs
from openpilot.kovapilot.tests.gap_car_params import car_params
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LEAD_DANGER_FACTOR, STOP_DISTANCE, get_T_FOLLOW
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.controls.radard import KalmanParams, Track
from openpilot.selfdrive.test.longitudinal_maneuvers.maneuver import Maneuver

P = log.LongitudinalPersonality
LEVELS = (P.aggressive, P.standard, P.relaxed, P.moreRelaxed)
LOW = {P.aggressive: 0.70, P.standard: 0.75, P.relaxed: 0.80, P.moreRelaxed: 0.85}
SPEEDS_KPH = (0.0, 30.0, 59.0, 60.0, 70.0, 80.0, 90.0, 100.0, 130.0)
# the late Hyundai plant of the kova_stopscale_1222 simulation (sim_real.py, the 12/18 IONIQ 9 record): the command 0.5 s late and
# 87 % of it under -1.5 m/s^2. KOVA: 반응 늦은 현대 꼴(0.5 초 늦음·센 감속 87 %)
LATE_DELAY = 0.5
LATE_RATIO_BP, LATE_RATIO_V = [-1.5, -1.0], [0.87, 1.0]


def lead(present=True, d=30.0, v_rel=0.0, a=0.0, v_lead=15.0):
  return SimpleNamespace(present=present, dRel=d, vRel=v_rel, aLeadK=a, vLead=v_lead)


def want_scale(level, kph):
  # C2: the level's scale at 60 km/h and down, 1.0 at 100 km/h, straight between; kova_gaph13_1223 (H1.3): 1.0 -> 1.3 straight
  # from 100 to 130 km/h, 1.3 above (was: 1.0 at 100 km/h and up)
  low = LOW[level]
  return low + (1.0 - low) * min(max((kph - 60.0) / 40.0, 0.0), 1.0) + 0.3 * min(max((kph - 100.0) / 30.0, 0.0), 1.0)


def restore_scale(m, rec):
  # KOVA kova_gaph13_1223: the restore scale of each frame = max(1.0, the speed scale at that frame's carState.vEgo = m.v_ego[i])
  return np.array([max(1.0, want_scale(P.aggressive, float(v) * 3.6)) for v in m.v_ego[:len(rec["scale"])]])


class LateManeuver(Maneuver):
  def __init__(self, *args, **kwargs):
    super().__init__(*args, **kwargs)
    self.cmd = []

  def _step(self, i):
    self.planner.update(self._make_messages(i))
    a_cmd = self.planner.output_a_target
    if self.planner.output_should_stop:
      a_cmd = min(-0.5, a_cmd)
    self.cmd.append(float(a_cmd))
    k = round(LATE_DELAY / DT_MDL)
    a_ego = self.cmd[-1 - k] if len(self.cmd) > k else float(self.a_ego[i])
    a_ego = a_ego * float(np.interp(a_ego, LATE_RATIO_BP, LATE_RATIO_V))
    v_ego = self.v_ego[i] + a_ego * DT_MDL
    if v_ego <= 0.:
      v_ego = a_ego = 0.
    self.v_ego[i + 1] = v_ego
    self.a_ego[i + 1] = a_ego
    self.x_ego[i + 1] = self.x_ego[i] + v_ego * DT_MDL


def plan_run(CP, personality, v0, d0, breakpoints, v_lead_values, duration, cruise, gap=None, late=False):
  m = (LateManeuver if late else Maneuver)("gapc2", duration, initial_speed=v0, lead_relevancy=True, initial_distance_lead=d0,
                                            speed_lead_values=v_lead_values, breakpoints=breakpoints,
                                            cruise_values=[cruise] * len(breakpoints), personality=personality)
  m.planner = LongitudinalPlanner(CP, init_v=m.v_ego[0])
  if gap is not None:
    m.planner.kova_gap = gap
  m.track = Track(0, float(m.v_lead[0]), KalmanParams(DT_MDL))
  rec = {"a": [], "stop": [], "params": [], "scale": [], "S": [], "mpc_S": [], "restoring": []}
  fcw = 0
  for i in range(len(m.t) - 1):
    m._step(i)
    pl = m.planner
    rec["a"].append(float(pl.output_a_target))
    rec["stop"].append(bool(pl.output_should_stop))
    rec["params"].append(pl.mpc.params.copy())
    rec["scale"].append(float(pl.kova_gap_scale))
    rec["S"].append(float(pl.kova_stop_distance))
    rec["mpc_S"].append(float(pl.mpc.kova_stop_distance))
    rec["restoring"].append(bool(pl.kova_gap.restoring))
    fcw += int(pl.fcw)
  out = {k: np.array(v) for k, v in rec.items()}
  out["fcw"] = fcw
  return m, out, m.x_lead[:len(m.t)] - m.x_ego


@pytest.mark.parametrize("brand", ["tesla", "hyundai", "toyota"])
@pytest.mark.parametrize("level", LEVELS)
def test_scale_and_stop_distance_by_speed(brand, level):
  # 0 / 30 / 59 / 60 km/h the level's scale, 70 / 80 / 90 straight, 100 exactly 1.0 and 6 m, 130 exactly 1.3 and 7.8 m
  # (kova_gaph13_1223; was 1.0 and 6 m) (Toyota 1.0 and 6 m everywhere)
  on = brand != "toyota"
  g = gs.GapScale(DT_MDL, gs.gap_scale_car(car_params(brand)))
  assert g.enabled == on
  for kph in SPEEDS_KPH:
    k = g.update(level, lead(), kph * CV.KPH_TO_MS)
    want = want_scale(level, kph) if on else 1.0
    assert k == pytest.approx(want, abs=1e-12), (brand, level, kph, k)
    assert gs.stop_distance(k, STOP_DISTANCE) == pytest.approx(STOP_DISTANCE * want, abs=1e-12)
    if on and kph <= 60.0:
      assert k == LOW[level]
    if kph == 100.0 or not on:
      assert k == 1.0 and gs.stop_distance(k, STOP_DISTANCE) == STOP_DISTANCE
    if on and kph >= 130.0:  # KOVA kova_gaph13_1223: 1.3 and 7.8 m (was 1.0 and 6 m)
      assert k == 1.3 and gs.stop_distance(k, STOP_DISTANCE) == pytest.approx(7.8, abs=1e-12)
  assert gs.speed_scale(level, float("nan")) == 1.0 and gs.speed_scale(99, 10.0) == 1.0


@pytest.mark.parametrize("brand", ["tesla", "hyundai"])
@pytest.mark.parametrize("kph", [30.0, 80.0, 120.0])
def test_restore_is_never_under_the_speed_scale(brand, kph):
  # KOVA kova_gaph13_1223: the restore is max(1.0, the speed scale) - 1.0 and 6 m at 30 / 80 km/h, 1.2 and 7.2 m at 120 km/h
  # (was test_restore_is_one_at_any_speed: 1.0 and 6 m at any speed)
  g = gs.GapScale(DT_MDL, gs.gap_scale_car(car_params(brand)))
  v = kph * CV.KPH_TO_MS
  for _ in range(10):
    assert g.update(P.aggressive, lead(), v) == pytest.approx(want_scale(P.aggressive, kph), abs=1e-12)
  want = max(1.0, want_scale(P.aggressive, kph))
  for _ in range(20):
    assert g.update(P.aggressive, lead(a=-4.0), v) == pytest.approx(want, abs=1e-12) and g.restoring
    assert gs.stop_distance(g.scale, STOP_DISTANCE) == pytest.approx(STOP_DISTANCE * want, abs=1e-12)
    if kph <= 100.0:
      assert g.scale == 1.0 and gs.stop_distance(g.scale, STOP_DISTANCE) == STOP_DISTANCE
  assert g.restore_count == 1


def test_ramp_goes_back_to_the_speed_scale():
  # after 2 s calm the 3 s ramp goes to the frame's speed scale: the speed 90 -> 50 km/h along the ramp and after it
  g = gs.GapScale(DT_MDL, True)
  v0 = 90.0 * CV.KPH_TO_MS
  assert g.update(P.aggressive, lead(a=-4.0), v0) == 1.0 and g.restoring
  frames = 0
  while g.restoring:
    g.update(P.aggressive, lead(), v0)
    frames += 1
  assert frames * DT_MDL == pytest.approx(gs.RELEASE_HOLD_TIME, abs=DT_MDL + 1e-9)
  assert g.scale == pytest.approx(1.0 + (want_scale(P.aggressive, 90.0) - 1.0) * DT_MDL / gs.RELEASE_RAMP_TIME, abs=1e-9)
  n = round(gs.RELEASE_RAMP_TIME / DT_MDL)
  kphs = np.linspace(90.0, 50.0, n + 10)
  for j, kph in enumerate(kphs[1:], start=2):
    k = g.update(P.aggressive, lead(), kph * CV.KPH_TO_MS)
    r = min(1.0, j * DT_MDL / gs.RELEASE_RAMP_TIME)
    assert k == pytest.approx(1.0 + (want_scale(P.aggressive, kph) - 1.0) * r, abs=1e-9), (j, kph, k)
  assert g.ramp is None and g.scale == gs.speed_scale(P.aggressive, 50.0 * CV.KPH_TO_MS) == 0.70


@pytest.mark.parametrize("brand, op_long", [("toyota", True), ("tesla", False), ("hyundai", False)])
def test_other_cars_same_bytes(brand, op_long):
  # other brands and stock longitudinal: the lead 50 -> 110 -> 50 km/h and a stop - every frame the same plan, MPC params and
  # speeds as with the scale off, 1.0, 6 m and the stock danger factor
  v50, v110 = 50 * CV.KPH_TO_MS, 110 * CV.KPH_TO_MS
  bp, vl = [0.0, 8.0, 14.0, 20.0, 26.0, 36.0], [v50, v110, v110, v50, 0.0, 0.0]
  CP = car_params(brand, op_long)
  m, rec, _ = plan_run(CP, P.aggressive, v50, 30.0, bp, vl, 36.0, v110 + 3.0)
  m0, rec0, _ = plan_run(car_params(brand, op_long), P.aggressive, v50, 30.0, bp, vl, 36.0, v110 + 3.0,
                         gap=gs.GapScale(DT_MDL, False))
  assert not m.planner.kova_gap.enabled
  for key in ("a", "stop", "params", "scale", "S", "mpc_S"):
    assert np.array_equal(rec[key], rec0[key]), (brand, key)
  assert np.array_equal(m.v_ego, m0.v_ego) and np.array_equal(m.x_ego, m0.x_ego)
  assert np.all(rec["scale"] == 1.0) and np.all(rec["S"] == STOP_DISTANCE) and np.all(rec["mpc_S"] == STOP_DISTANCE)
  assert np.all(rec["params"][:, :, 4] == get_T_FOLLOW(P.aggressive)) and np.all(rec["params"][:, :, 5] == LEAD_DANGER_FACTOR)
  assert m.planner.kova_gap.restore_count == 0


@pytest.mark.parametrize("brand", ["tesla", "hyundai"])
@pytest.mark.parametrize("kph, want", [(100.0, 40.7), (50.0, 16.4)])
def test_follow_gap_by_speed(brand, kph, want):
  # closed loop, aggressive, from the old gap: the gap it settles at (mean of the last 5 s) - 100 km/h the old 40.7 m, 50 km/h 16.4 m
  v = kph * CV.KPH_TO_MS
  m, rec, d = plan_run(car_params(brand), P.aggressive, v, get_T_FOLLOW(P.aggressive) * v + STOP_DISTANCE, [0.0, 45.0], [v, v],
                       45.0, v + 3.0)
  last = m.t >= 45.0 - 5.0
  assert abs(d[last].mean() - want) <= 0.9, (brand, kph, d[last].mean())
  # KOVA kova_gaph13_1223: the scale at the last frame's speed (a hair over 100 km/h is over 1.0 with H1.3; was want_scale(kph),
  # 1e-9) - within 1e-6 as the planner reads carState.vEgo as a float32
  assert rec["scale"][-1] == pytest.approx(want_scale(P.aggressive, float(m.v_ego[-2]) * 3.6), abs=1e-6)
  assert d.min() > 0.4


def stop_run(brand, kph, decel, late=False):
  # following at the C2 gap (T x k x v + 6 m x k), the lead stops at decel m/s^2 after 4 s
  v = kph * CV.KPH_TO_MS
  k = want_scale(P.aggressive, kph)
  d0 = get_T_FOLLOW(P.aggressive) * k * v + STOP_DISTANCE * k
  t_stop = v / decel
  dur = 4.0 + t_stop + 12.0
  return plan_run(car_params(brand), P.aggressive, v, d0, [0.0, 4.0, 4.0 + t_stop, dur], [v, v, 0.0, 0.0], dur, v + 3.0, late=late)


@pytest.mark.parametrize("brand", ["tesla", "hyundai"])
def test_lead_hard_stop_minus6_from_120(brand):
  # not late: at least 4.0 m, no crash, no FCW, 6 m x max(1.0, the frame's speed scale) while restoring (kova_gaph13_1223: from
  # the H1.3 gap; was 6 m)
  m, rec, d = stop_run(brand, 120.0, 6.0)
  assert d.min() >= 4.0 and rec["fcw"] == 0, (brand, d.min(), rec["fcw"])
  r = rec["restoring"]
  assert r.any() and np.allclose(rec["S"][r], STOP_DISTANCE * restore_scale(m, rec)[r], atol=1e-9)


def test_late_hyundai_hard_stop_minus6_from_120():
  # the late Hyundai plant (0.5 s, 87 %): no crash (the stock maneuver line 0.4 m) - the old gap gave 0.46 m, the B gap a crash
  # (kova_gaph13_1223: from the H1.3 gap, the restore max(1.0, the frame's speed scale); was 1.0)
  m, rec, d = stop_run("hyundai", 120.0, 6.0, late=True)
  assert d.min() >= 0.4, d.min()
  r = rec["restoring"]
  assert r.any() and np.allclose(rec["scale"][r], restore_scale(m, rec)[r], atol=1e-9)
