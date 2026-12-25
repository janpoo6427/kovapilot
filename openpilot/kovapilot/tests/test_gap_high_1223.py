"""KOVA kova_gaph13_1223 (janpoo 12/23 05:42:10 글 1585034739318915145 'B 하자 그 이하의 속도에서는 우리가 적용한 배율만큼 앞차와의
거리가 가까워진거지?' = H1.3; 12/22 22:03:15 '그럼 고속에서는 거리를 좀 더 두자', 22:48:37 '더 빠른 속도에서는 어떻게 되는지 보고해줘',
23:42:51 '앞차가 정지차일때도 안전을 위한거야'): on Tesla and Hyundai (Kia, Genesis) with openpilot longitudinal the gap scale goes on up
over 100 km/h - 1.0 at 100 km/h, 1.3 at 130 km/h and up, straight between (60 km/h and down the gap level's scale as C2); the stop
distance is 6 m x that scale (7.8 m at 130 km/h and up); the hard brake restore is max(1.0, the frame's speed scale) and its ramp
back never under the speed scale; 100 km/h and down, every other brand and stock longitudinal the same bytes as before.
KOVA kova_gaph13_1223: 테슬라·현대 차간 고속 더 두기(100 km 1.0 -> 130 km 위 1.3)·멈춤 6 m x 배율(7.8 m)·되돌림 max(1.0, 속도 배율)·
100 km 밑·그 밖 브랜드 같은 바이트·닫힌 고리(따라가기·급정거) 시험.
"""
from math import isfinite
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.longitudinal import gap_scale as gs
from openpilot.kovapilot.tests.gap_car_params import car_params
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import COMFORT_BRAKE, LEAD_DANGER_FACTOR, STOP_DISTANCE, LongitudinalMpc, get_T_FOLLOW
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.controls.radard import KalmanParams, Track
from openpilot.selfdrive.test.longitudinal_maneuvers.maneuver import Maneuver

P = log.LongitudinalPersonality
LEVELS = (P.aggressive, P.standard, P.relaxed, P.moreRelaxed)
LOW = {P.aggressive: 0.70, P.standard: 0.75, P.relaxed: 0.80, P.moreRelaxed: 0.85}
KPH = CV.KPH_TO_MS
SPEEDS_KPH = (0.0, 30.0, 59.0, 60.0, 80.0, 99.0, 100.0, 101.0, 110.0, 115.0, 120.0, 129.0, 130.0, 131.0, 140.0, 145.0, 160.0)
RESTORE_KPH = (30.0, 80.0, 100.0, 115.0, 130.0, 145.0)
# the late Hyundai plant of the kova_stopscale_1222 / kova_gaphigh_1222 simulation (the 12/18 IONIQ 9 record): the command 0.5 s late
# and 87 % of it under -1.5 m/s^2. KOVA: 반응 늦은 현대 꼴(0.5 초 늦음·센 감속 87 %)
LATE_DELAY = 0.5
LATE_RATIO_BP, LATE_RATIO_V = [-1.5, -1.0], [0.87, 1.0]


def lead(present=True, d=30.0, v_rel=0.0, a=0.0, v_lead=15.0):
  return SimpleNamespace(present=present, dRel=d, vRel=v_rel, aLeadK=a, vLead=v_lead)


def h13(level, kph):
  # H1.3: the level's scale at 60 km/h and down, 1.0 at 100 km/h, 1.3 at 130 km/h and up, straight between
  low = LOW[level]
  return low + (1.0 - low) * min(max((kph - 60.0) / 40.0, 0.0), 1.0) + 0.3 * min(max((kph - 100.0) / 30.0, 0.0), 1.0)


def c2_scale(level, v):
  # the C2 code (70a758473 speed_scale): two points, 1.0 at 100 km/h and up - the bytes to keep at 100 km/h and down
  return float(np.interp(v, [gs.SCALE_LOW_SPEED, gs.SCALE_HIGH_SPEED], [gs.table_scale(level), 1.0]))


class GapScaleC2(gs.GapScale):
  """The C2 code (70a758473 gap_scale.GapScale.update, the same lines): the two point speed scale, the restore and the start of
  its ramp 1.0 - the reference for 'the same bytes at 100 km/h and down'."""
  def update(self, personality, lead, v_ego=0.0):
    if not self.enabled:
      self.scale = 1.0
      return self.scale
    target = 1.0 if not isfinite(v_ego) else float(np.interp(v_ego, [gs.SCALE_LOW_SPEED, gs.SCALE_HIGH_SPEED],
                                                             [gs.table_scale(personality, self.table), 1.0]))
    if self.restore and gs.hard_brake(lead):
      if not self.restoring:
        self.restore_count += 1
      self.restoring = True
      self.calm_time = 0.0
      self.ramp = None
    elif self.restoring:
      self.calm_time = self.calm_time + self.dt if gs.calm(lead) else 0.0
      if self.calm_time >= gs.RELEASE_HOLD_TIME - 1e-9:
        self.restoring = False
        self.ramp = 0.0
    if self.restoring:
      self.scale = 1.0
    elif self.ramp is not None:
      self.ramp = min(1.0, self.ramp + self.dt / gs.RELEASE_RAMP_TIME)
      self.scale = 1.0 + (target - 1.0) * self.ramp
      if self.ramp >= 1.0 - 1e-9:
        self.ramp = None
        self.scale = target
    else:
      self.scale = target
    return self.scale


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
  m = (LateManeuver if late else Maneuver)("gaph13", duration, initial_speed=v0, lead_relevancy=True, initial_distance_lead=d0,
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
def test_scale_and_stop_distance_high(brand, level):
  # 0-60 km/h the level's scale, to 100 km/h straight to 1.0 (the C2 bytes), 100 -> 130 km/h straight to 1.3, over it 1.3 and
  # 7.8 m; Toyota 1.0 and 6 m everywhere. KOVA: 시속마다 배율·멈춤 거리(100 km 밑 C2 와 같은 바이트, 130 km 위 1.3·7.8 m)
  on = brand != "toyota"
  g = gs.GapScale(DT_MDL, gs.gap_scale_car(car_params(brand)))
  assert g.enabled == on
  for kph in SPEEDS_KPH:
    v = kph * KPH
    k = g.update(level, lead(), v)
    want = h13(level, kph) if on else 1.0
    assert k == pytest.approx(want, abs=1e-12), (brand, level, kph, k)
    assert gs.stop_distance(k, STOP_DISTANCE) == pytest.approx(STOP_DISTANCE * want, abs=1e-12)
    if not on:
      assert k == 1.0 and gs.stop_distance(k, STOP_DISTANCE) == STOP_DISTANCE
    elif kph <= 100.0:
      assert k == c2_scale(level, v), (level, kph)  # the same bytes as C2
    elif kph >= 130.0:
      assert k == 1.3 and gs.stop_distance(k, STOP_DISTANCE) == pytest.approx(7.8, abs=1e-12)
    else:
      assert 1.0 < k < 1.3
  assert gs.SCALE_TOP == 1.3 and gs.SCALE_TOP_SPEED == 130.0 * KPH and gs.SCALE_HIGH_SPEED == 100.0 * KPH
  # an unknown gap level and a speed that is not a number: 1.0 at any speed, over 100 km/h too
  for kph in SPEEDS_KPH:
    assert gs.speed_scale(99, kph * KPH) == 1.0
  assert gs.speed_scale(level, float("nan")) == 1.0 and gs.speed_scale(level, float("inf")) == 1.0


@pytest.mark.parametrize("brand", ["tesla", "hyundai"])
@pytest.mark.parametrize("kph", RESTORE_KPH)
def test_restore_is_max_of_one_and_the_speed_scale(brand, kph):
  # the hard brake restore: 1.0 and 6 m at 100 km/h and down (as C2), the speed scale over it (never under it, never under 1.0)
  g = gs.GapScale(DT_MDL, gs.gap_scale_car(car_params(brand)))
  v = kph * KPH
  for _ in range(10):
    g.update(P.aggressive, lead(), v)
  want = max(1.0, h13(P.aggressive, kph))
  for _ in range(20):
    k = g.update(P.aggressive, lead(a=-4.0), v)
    assert g.restoring and k == pytest.approx(want, abs=1e-12), (brand, kph, k)
    assert k >= gs.speed_scale(P.aggressive, v) and k >= 1.0
    assert gs.stop_distance(k, STOP_DISTANCE) == pytest.approx(STOP_DISTANCE * want, abs=1e-12)
    if kph <= 100.0:
      assert k == 1.0 and gs.stop_distance(k, STOP_DISTANCE) == STOP_DISTANCE
  assert g.restore_count == 1


@pytest.mark.parametrize("kph0, kph1", [(130.0, 130.0), (145.0, 110.0), (120.0, 80.0), (90.0, 50.0)])
def test_ramp_never_under_the_speed_scale(kph0, kph1):
  # after 2 s calm the 3 s ramp: max(the C2 ramp from 1.0, the frame's speed scale) while the speed goes kph0 -> kph1
  g = gs.GapScale(DT_MDL, True)
  v0 = kph0 * KPH
  assert g.update(P.aggressive, lead(a=-4.0), v0) == pytest.approx(max(1.0, h13(P.aggressive, kph0)), abs=1e-12)
  while g.restoring:
    k = g.update(P.aggressive, lead(), v0)
  t0 = h13(P.aggressive, kph0)
  assert k == pytest.approx(max(1.0 + (t0 - 1.0) * DT_MDL / gs.RELEASE_RAMP_TIME, t0), abs=1e-9)
  n = round(gs.RELEASE_RAMP_TIME / DT_MDL)
  kphs = np.linspace(kph0, kph1, n + 10)
  for j, kph in enumerate(kphs[1:], start=2):
    k = g.update(P.aggressive, lead(), kph * KPH)
    r = min(1.0, j * DT_MDL / gs.RELEASE_RAMP_TIME)
    t = h13(P.aggressive, kph)
    assert k == pytest.approx(max(1.0 + (t - 1.0) * r, t), abs=1e-9), (j, kph, k)
    assert k >= gs.speed_scale(P.aggressive, kph * KPH) - 1e-12
  assert g.ramp is None and g.scale == gs.speed_scale(P.aggressive, kph1 * KPH)


@pytest.mark.parametrize("brand", ["tesla", "hyundai"])
def test_under_100_same_bytes_as_c2(brand):
  # closed loop under 100 km/h (lead 60 -> 95 km/h, a -3.8 m/s^2 drop to 40 km/h, a -4 m/s^2 stop; the restore twice and the ramp):
  # every frame the same plan, MPC params, scale and stop distance as the C2 code. KOVA: 100 km 밑 닫힌 고리 C2 와 같은 바이트
  v60, v95, v40 = 60 * KPH, 95 * KPH, 40 * KPH
  bp = [0.0, 8.0, 20.0, 24.0, 40.0, 40.0 + v40 / 4.0, 52.0]
  vl = [v60, v95, v95, v40, v40, 0.0, 0.0]
  CP = car_params(brand)
  m, rec, d = plan_run(CP, P.aggressive, v60, 30.0, bp, vl, 52.0, 98 * KPH)
  m0, rec0, _ = plan_run(car_params(brand), P.aggressive, v60, 30.0, bp, vl, 52.0, 98 * KPH,
                         gap=GapScaleC2(DT_MDL, gs.gap_scale_car(CP)))
  assert m.v_ego.max() < 100 * KPH and m.planner.kova_gap.restore_count >= 2 and rec["restoring"].any()
  for key in ("a", "stop", "params", "scale", "S", "mpc_S", "restoring"):
    assert np.array_equal(rec[key], rec0[key]), (brand, key)
  assert np.array_equal(m.v_ego, m0.v_ego) and np.array_equal(m.x_ego, m0.x_ego) and d.min() > 0.4


@pytest.mark.parametrize("brand, op_long", [("toyota", True), ("tesla", False), ("hyundai", False)])
def test_other_cars_same_bytes_high(brand, op_long):
  # other brands and stock longitudinal: the lead 110 -> 145 -> 110 km/h and a stop - every frame the same plan, MPC params and
  # speeds as with the scale off, 1.0, 6 m, the stock following time and danger factor
  v110, v145 = 110 * KPH, 145 * KPH
  bp, vl = [0.0, 10.0, 22.0, 32.0, 40.0, 40.0 + v110 / 5.0, 58.0], [v110, v145, v145, v110, v110, 0.0, 0.0]
  CP = car_params(brand, op_long)
  m, rec, _ = plan_run(CP, P.aggressive, v110, 50.0, bp, vl, 58.0, v145 + 3.0)
  m0, rec0, _ = plan_run(car_params(brand, op_long), P.aggressive, v110, 50.0, bp, vl, 58.0, v145 + 3.0,
                         gap=gs.GapScale(DT_MDL, False))
  assert not m.planner.kova_gap.enabled
  for key in ("a", "stop", "params", "scale", "S", "mpc_S"):
    assert np.array_equal(rec[key], rec0[key]), (brand, key)
  assert np.array_equal(m.v_ego, m0.v_ego) and np.array_equal(m.x_ego, m0.x_ego)
  assert np.all(rec["scale"] == 1.0) and np.all(rec["S"] == STOP_DISTANCE) and np.all(rec["mpc_S"] == STOP_DISTANCE)
  assert np.all(rec["params"][:, :, 4] == get_T_FOLLOW(P.aggressive)) and np.all(rec["params"][:, :, 5] == LEAD_DANGER_FACTOR)
  assert m.planner.kova_gap.restore_count == 0


def radar_lead(d, v_lead, prob):
  return SimpleNamespace(present=True, dRel=d, vLead=v_lead, aLeadK=0.0, aLeadTau=1.5, modelProb=prob, vRel=v_lead - 12.0)


def mpc_frame(s, x_gap, prob=0.95):
  # one MPC update without the solver (run caught), as test_stop_scale_1222.mpc_frame: the previous solution's speeds 36 -> 20 m/s
  mpc = LongitudinalMpc()
  mpc.kova_stop_distance = s
  mpc.x0[1] = 36.0
  mpc.x_sol[:, 1] = np.linspace(36.0, 20.0, len(mpc.x_sol))
  lead_xv = mpc.process_lead(None, radar_lead(70.0, 30.0, prob))
  mpc.x_sol[:, 0] = lead_xv[:, 0] - x_gap
  caught = []
  mpc.run = lambda: caught.append(mpc.params.copy())
  radarstate = SimpleNamespace(leadOne=radar_lead(70.0, 30.0, prob), leadTwo=SimpleNamespace(present=False))
  mpc.update(None, radarstate, personality=P.aggressive)
  return mpc, caught[0]


@pytest.mark.parametrize("s", [6.6, 7.2, 7.8])
def test_mpc_block_stop_distance_over_6(s):
  # S over 6 m (first with H1.3): the obstacles move back (delta < 0) and the danger factor goes under 0.75 - the distance cost and
  # the slack constraint of S exactly (the previous solution's speed); source and crash_cnt use the lead before the move
  mpc6, p6 = mpc_frame(STOP_DISTANCE, 0.2)
  mpcs, ps = mpc_frame(s, 0.2)
  delta = STOP_DISTANCE - s
  assert delta < 0.0
  v = np.maximum(mpcs.x_sol[:, 1], 0.0)
  t = ps[:, 4]
  assert np.all(p6[:, 5] == LEAD_DANGER_FACTOR) and np.all(ps[:, [0, 1, 3, 4]] == p6[:, [0, 1, 3, 4]])
  assert np.allclose(ps[:, 2], p6[:, 2] + delta, atol=1e-9)
  assert np.all(ps[:, 5] < LEAD_DANGER_FACTOR) and np.all(ps[:, 5] > 0.5)
  d6 = v**2 / (2 * COMFORT_BRAKE) + t * v + STOP_DISTANCE
  ds = v**2 / (2 * COMFORT_BRAKE) + t * v + s
  for x in (0.0, 5.0, 20.0, -10.0):
    assert np.allclose((ps[:, 2] - x) - d6, (p6[:, 2] - x) - ds, atol=1e-9)                       # the distance cost
    assert np.allclose((ps[:, 2] - x) - ps[:, 5] * d6, (p6[:, 2] - x) - LEAD_DANGER_FACTOR * ds, atol=1e-9)  # the constraint
  assert mpcs.source == mpc6.source and mpcs.crash_cnt == mpc6.crash_cnt


@pytest.mark.parametrize("brand", ["tesla", "hyundai"])
@pytest.mark.parametrize("kph, want", [(100.0, 40.7), (130.0, 66.5), (145.0, 73.2)])
def test_follow_gap_high(brand, kph, want):
  # closed loop, aggressive, from the H1.3 gap: the gap it settles at (mean of the last 5 s) - 100 km/h 40.7 m (as C2), 130 km/h
  # 66.5 m, 145 km/h 73.2 m (T x 1.3 x v + 7.8 m) +- 0.9 m
  v = kph * KPH
  k = h13(P.aggressive, kph)
  m, rec, d = plan_run(car_params(brand), P.aggressive, v, get_T_FOLLOW(P.aggressive) * k * v + STOP_DISTANCE * k, [0.0, 45.0],
                       [v, v], 45.0, v + 3.0)
  last = m.t >= 45.0 - 5.0
  assert abs(d[last].mean() - want) <= 0.9, (brand, kph, d[last].mean())
  assert rec["scale"][-1] == pytest.approx(h13(P.aggressive, float(m.v_ego[-2]) * 3.6), abs=1e-6)
  assert d.min() > 0.4 and rec["fcw"] == 0


def stop_run(brand, kph, decel, late=False):
  # following at the H1.3 gap (T x k x v + 6 m x k), the lead stops at decel m/s^2 after 4 s (the gaphigh_1222 frame)
  v = kph * KPH
  k = h13(P.aggressive, kph)
  d0 = get_T_FOLLOW(P.aggressive) * k * v + STOP_DISTANCE * k
  t_stop = v / decel
  dur = 4.0 + t_stop + 12.0
  return plan_run(car_params(brand), P.aggressive, v, d0, [0.0, 4.0, 4.0 + t_stop, dur], [v, v, 0.0, 0.0], dur, v + 3.0, late=late)


@pytest.mark.parametrize("brand", ["tesla", "hyundai"])
def test_lead_hard_stop_minus6_from_130(brand):
  # not late, the lead stops at -6 m/s^2 from 130 km/h: at least 4.0 m, no crash; the restore never under the speed scale
  m, rec, d = stop_run(brand, 130.0, 6.0)
  assert d.min() >= 4.0, (brand, d.min())
  r = rec["restoring"]
  want = np.array([max(1.0, h13(P.aggressive, float(x) * 3.6)) for x in m.v_ego[:len(rec["scale"])]])
  assert r.any() and np.allclose(rec["scale"][r], want[r], atol=1e-9) and np.allclose(rec["S"][r], STOP_DISTANCE * want[r], atol=1e-9)


@pytest.mark.parametrize("kph, decel, floor", [(140.0, 4.0, 2.0), (130.0, 5.0, 1.5)])
def test_late_hyundai_hard_stop_high(kph, decel, floor):
  # the late Hyundai plant (0.5 s, 87 %), aggressive: -4 m/s^2 from 140 km/h at least 2.0 m, -5 m/s^2 from 130 km/h at least 1.5 m
  # (the C2 gap hit at both - gaphigh_1222 table 2)
  _, rec, d = stop_run("hyundai", kph, decel, late=True)
  assert d.min() >= floor, (kph, decel, d.min())
  assert rec["restoring"].any()
