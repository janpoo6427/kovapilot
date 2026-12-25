"""KOVA kova_stopscale_1222 (janpoo 12/22 20:52:15 글 1584901383566663691 'B' = 정할 것 3 B): on Tesla and Hyundai (Kia, Genesis) with
openpilot longitudinal the 6 m stop distance (long_mpc STOP_DISTANCE) x the frame's gap scale too - 4.2 / 4.5 / 4.8 / 5.1 m, 6 m while
the hard brake restore holds and back along its 3 s ramp; every other brand 6 m and the same bytes.
KOVA kova_stopscale_1222: 테슬라·현대 멈춤 6 m x 그 장 차간 배율(4.2·4.5·4.8·5.1 m, 되돌림 동안 6 m)·그 밖 브랜드 바이트 같음 시험.
"""
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.longitudinal import gap_scale as gs
from openpilot.kovapilot.tests.gap_car_params import car_params
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import (
  COMFORT_BRAKE,
  CRASH_DISTANCE,
  FCW_IDXS,
  LEAD_DANGER_FACTOR,
  STOP_DISTANCE,
  LongitudinalMpc,
  get_T_FOLLOW,
)
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.controls.radard import KalmanParams, Track
from openpilot.selfdrive.test.longitudinal_maneuvers.maneuver import Maneuver

P = log.LongitudinalPersonality
LEVELS = (P.aggressive, P.standard, P.relaxed, P.moreRelaxed)
S_B = {P.aggressive: 4.2, P.standard: 4.5, P.relaxed: 4.8, P.moreRelaxed: 5.1}


def lead(present=True, d=30.0, v_rel=0.0, a=0.0, v_lead=15.0):
  return SimpleNamespace(present=present, dRel=d, vRel=v_rel, aLeadK=a, vLead=v_lead)


def run_maneuver(CP, personality, v0, d0, breakpoints, v_lead_values, duration, cruise=None):
  m = Maneuver("stopscale", duration, initial_speed=v0, lead_relevancy=True, initial_distance_lead=d0,
               speed_lead_values=v_lead_values, breakpoints=breakpoints,
               cruise_values=[(v0 + 5.0) if cruise is None else cruise] * len(breakpoints), personality=personality)
  m.planner = LongitudinalPlanner(CP, init_v=m.v_ego[0])
  m.track = Track(0, float(m.v_lead[0]), KalmanParams(DT_MDL))
  rec = {"S": [], "scale": [], "mpc_S": [], "restoring": [], "p5": [], "should_stop": []}
  fcw = 0
  for i in range(len(m.t) - 1):
    m._step(i)
    pl = m.planner
    rec["S"].append(float(pl.kova_stop_distance))
    rec["scale"].append(float(pl.kova_gap_scale))
    rec["mpc_S"].append(float(pl.mpc.kova_stop_distance))
    rec["restoring"].append(bool(pl.kova_gap.restoring))
    rec["p5"].append(pl.mpc.params[:, 5].copy())
    rec["should_stop"].append(bool(pl.output_should_stop))
    fcw += int(pl.fcw)
  out = {k: np.array(v) for k, v in rec.items()}
  out["fcw"] = fcw
  return m, out, m.x_lead[:len(m.t)] - m.x_ego


def test_stop_distance_function():
  # 6 m x the scale; exactly STOP_DISTANCE at 1.0 (other brands, the restore)
  assert gs.stop_distance(1.0, STOP_DISTANCE) == STOP_DISTANCE == 6.0
  for level in LEVELS:
    assert gs.stop_distance(gs.table_scale(level), STOP_DISTANCE) == pytest.approx(S_B[level], abs=1e-12)


@pytest.mark.parametrize("brand", ["tesla", "hyundai", "toyota"])
@pytest.mark.parametrize("level", LEVELS)
def test_stop_distance_by_level(brand, level):
  # calm following at 50 km/h: the planner and the MPC get S = 6 m x the level's scale every frame (Toyota: 6 m)
  v = 50 * CV.KPH_TO_MS
  _, rec, _ = run_maneuver(car_params(brand), level, v, get_T_FOLLOW(level) * v + STOP_DISTANCE, [0.0, 3.0], [v, v], 3.0)
  want = S_B[level] if brand != "toyota" else STOP_DISTANCE
  assert np.allclose(rec["S"], want, atol=1e-12) and np.all(rec["mpc_S"] == rec["S"]), (brand, level, np.unique(rec["S"]))
  if brand == "toyota":  # exactly 6 m and the stock danger factor: the KOVA MPC block never runs
    assert np.all(rec["S"] == STOP_DISTANCE) and np.all(rec["p5"] == LEAD_DANGER_FACTOR)


def test_restore_six_metres_and_ramp():
  # the hard brake restore: 6 m at once and while it holds; after 2 s calm back to 4.2 m with the 3 s ramp of the scale
  g = gs.GapScale(DT_MDL, True)
  seq = [lead()] * 10 + [lead(a=-4.0)] * 10 + [lead()] * 200
  S, scale, restoring = [], [], []
  for item in seq:
    k = g.update(P.aggressive, item)
    S.append(gs.stop_distance(k, STOP_DISTANCE))
    scale.append(k)
    restoring.append(g.restoring)
  S, scale, restoring = np.array(S), np.array(scale), np.array(restoring)
  assert np.allclose(S, STOP_DISTANCE * scale, atol=1e-12)
  assert np.allclose(S[:10], 4.2) and np.all(S[10:20] == 6.0) and np.all(S[restoring] == 6.0)
  ramp = np.flatnonzero(~restoring[20:] & (S[20:] < 6.0) & (S[20:] > 4.2 + 1e-9)) + 20
  assert len(ramp) and abs(len(ramp) - round(gs.RELEASE_RAMP_TIME / DT_MDL)) <= 1, len(ramp)
  assert np.all(np.diff(S[ramp]) < 0) and np.allclose(S[ramp[-1] + 1:], 4.2)
  assert (ramp[0] - 20) * DT_MDL == pytest.approx(gs.RELEASE_HOLD_TIME, abs=DT_MDL + 1e-9)


def radar_lead(d, v_lead, prob):
  return SimpleNamespace(present=True, dRel=d, vLead=v_lead, aLeadK=0.0, aLeadTau=1.5, modelProb=prob, vRel=v_lead - 12.0)


def mpc_frame(s, x_gap, prob=0.95):
  # one MPC update without the solver (run caught): the previous solution's speeds 12 -> 4 m/s, ego positions x_gap behind the lead
  mpc = LongitudinalMpc()
  mpc.kova_stop_distance = s
  mpc.x0[1] = 12.0
  mpc.x_sol[:, 1] = np.linspace(12.0, 4.0, len(mpc.x_sol))
  lead_xv = mpc.process_lead(None, radar_lead(25.0, 8.0, prob))
  mpc.x_sol[:, 0] = lead_xv[:, 0] - x_gap
  caught = []
  mpc.run = lambda: caught.append(mpc.params.copy())
  radarstate = SimpleNamespace(leadOne=radar_lead(25.0, 8.0, prob), leadTwo=SimpleNamespace(present=False))
  mpc.update(None, radarstate, personality=P.aggressive)
  return mpc, caught[0]


@pytest.mark.parametrize("s", [4.2, 4.5, 4.8, 5.1])
def test_mpc_block_is_the_stop_distance(s):
  # the moved obstacle and the danger factor give the distance cost and the slack constraint of S exactly (the previous solution's
  # speed); the stock params (6 m) are untouched, source and crash_cnt use the lead before the move
  mpc6, p6 = mpc_frame(STOP_DISTANCE, 0.2)
  mpcs, ps = mpc_frame(s, 0.2)
  delta = STOP_DISTANCE - s
  v = np.maximum(mpcs.x_sol[:, 1], 0.0)
  t = ps[:, 4]
  assert np.all(p6[:, 5] == LEAD_DANGER_FACTOR) and np.all(ps[:, [0, 1, 3, 4]] == p6[:, [0, 1, 3, 4]])
  assert np.allclose(ps[:, 2], p6[:, 2] + delta, atol=1e-9)
  d6 = v**2 / (2 * COMFORT_BRAKE) + t * v + STOP_DISTANCE
  ds = v**2 / (2 * COMFORT_BRAKE) + t * v + s
  for x in (0.0, 5.0, 20.0, -10.0):
    assert np.allclose((ps[:, 2] - x) - d6, (p6[:, 2] - x) - ds, atol=1e-9)                       # the distance cost
    assert np.allclose((ps[:, 2] - x) - ps[:, 5] * d6, (p6[:, 2] - x) - LEAD_DANGER_FACTOR * ds, atol=1e-9)  # the constraint
  assert mpcs.source == mpc6.source
  # ego 0.2 m behind the unmoved lead (< CRASH_DISTANCE): both count; with the moved obstacle it would be 0.2 + delta
  assert 0.2 < CRASH_DISTANCE < 0.2 + delta and FCW_IDXS.any()
  assert mpc6.crash_cnt == 1 and mpcs.crash_cnt == 1
  _, ps_far = mpc_frame(s, 0.3)
  mpc6_far, _ = mpc_frame(STOP_DISTANCE, 0.3)
  assert mpc6_far.crash_cnt == 0 and np.allclose(ps_far[:, 2], ps[:, 2], atol=1e-9)


def test_other_brand_same_bytes():
  # Toyota through a hard stop: 6 m every frame, the stock danger factor, no restore (the KOVA lines never run)
  v = 80 * CV.KPH_TO_MS
  m, rec, d_rel = run_maneuver(car_params("toyota"), P.aggressive, v, 40.0, [0.0, 3.0, 8.5, 30.0], [v, v, 0.0, 0.0], 30.0)
  assert np.all(rec["S"] == STOP_DISTANCE) and np.all(rec["mpc_S"] == STOP_DISTANCE) and np.all(rec["p5"] == LEAD_DANGER_FACTOR)
  assert np.all(rec["scale"] == 1.0) and m.planner.kova_gap.restore_count == 0 and d_rel.min() > 0.4


@pytest.mark.parametrize("brand, want", [("tesla", 3.06), ("hyundai", 3.51)])
def test_standing_lead_stop_gap(brand, want):
  # closed loop: a standing car 120 m ahead from 50 km/h (aggressive) - the stop gap of the B_S simulation (sim_stop.py) +-0.2 m
  v = 50 * CV.KPH_TO_MS
  m, rec, d_rel = run_maneuver(car_params(brand), P.aggressive, v, 120.0, [0.0, 40.0], [0.0, 0.0], 40.0, cruise=v + 3.0)
  assert abs(d_rel[-1] - want) <= 0.2, (brand, d_rel[-1])
  assert d_rel.min() > 0.4 and rec["fcw"] == 0 and m.v_ego[-1] < 0.05


@pytest.mark.parametrize("brand", ["tesla", "hyundai"])
def test_lead_hard_stop_minus6_from_100(brand):
  # closed loop: following at the B gap at 100 km/h, the lead stops at -6 m/s^2: at least 4.0 m, no crash, no FCW, 6 m while restoring
  v = 100 * CV.KPH_TO_MS
  d0 = get_T_FOLLOW(P.aggressive) * gs.table_scale(P.aggressive) * v + S_B[P.aggressive]
  t_stop = v / 6.0
  _, rec, d_rel = run_maneuver(car_params(brand), P.aggressive, v, d0, [0.0, 4.0, 4.0 + t_stop, 4.0 + t_stop + 12.0],
                               [v, v, 0.0, 0.0], 4.0 + t_stop + 12.0, cruise=v + 3.0)
  assert d_rel.min() >= 4.0 and rec["fcw"] == 0, (brand, d_rel.min(), rec["fcw"])
  assert rec["restoring"].any() and np.all(rec["S"][rec["restoring"]] == STOP_DISTANCE)
  assert np.all(rec["mpc_S"][rec["restoring"]] == STOP_DISTANCE)
