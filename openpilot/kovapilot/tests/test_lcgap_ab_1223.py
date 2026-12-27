"""KOVA kova_lcgapab_1223 (janpoo 2026-12-23 15:51:22, message 1585188050982539335: '가로 하고 실차 테스트 후에 결정할께 우선
가로 진행하자'): the side front gap of the automatic lane change start, decision '가' = A + B at 0.7 s, to be decided again
after a test on the car.

A kovapilot/lateral/auto_lane_change.py RADAR_FRONT_GAP_TIME 1.0 -> 0.7 s (the radar side front gap and the stock front
  cell use the same constant): a moving car ahead in the target lane nearer than max(10 m, 0.7 s x own speed) now or 2 s
  from now keeps the start waiting (80 km/h 15.6 m, 100 km/h 19.4 m, 120 km/h 23.3 m, 10 m below 51 km/h). The 10 m least,
  the 2 s look ahead, the 1 s clear time and the 0.15 s count are as before.
B kovapilot/longitudinal/lane_change_speed.py: while the start waits, the side front fit aims at that allowed gap plus
  SIDE_FRONT_GAP_MARGIN (3 m), max(10 m, 0.7 s x own speed) + 3 m, instead of 6 m + the following time (distance level) x
  its speed; the same at every distance level. The own lead limit, front_speed, the side rear car, being passed and the
  setting are as before.

New behaviour (fail against the code before): test_constants_and_allowed_gap, test_radar_gap_boundary[15.8-0.0-80-False,
21.3-...-80-False, 19.7-0.0-100-False, 23.5-0.0-120-False, 12.0-0.0-60-False], test_front_cell_gap_boundary (the same
cells), test_a_car_18_m_ahead_is_allowed_after_the_start_delay, test_side_front_cap_is_the_allowed_gap_plus_3_m,
test_side_front_cap_is_the_same_at_every_distance_level.
As before (pass against the code before too): the rest. This file reads the new names through the modules, inside the new
behaviour tests only, so it also runs against the code before.
KOVA: 측전방 허용 0.7초(레이더·옆앞 칸 같은 상수) + 기다리는 동안 늦춤 목표 = 허용 거리 + 3 m(간격 단계 안 씀), 나머지 그대로.
"""
from collections import deque
from types import SimpleNamespace

import numpy as np
import pytest

from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.lateral import auto_lane_change as alc_mod
from openpilot.kovapilot.lateral.auto_lane_change import RADAR_CLEAR_TIME, AutoState, front_cell_gap_short
from openpilot.kovapilot.longitudinal import lane_change_speed as lcs
from openpilot.kovapilot.longitudinal.lane_change_speed import LaneChangeSpeed, front_speed, rear_speed
from openpilot.kovapilot.tests.test_auto_lane_change import LCD, LCS
from openpilot.kovapilot.tests.test_blindspot_lane_change_start2_1205 import SpeedScene
from openpilot.kovapilot.tests.test_front_cell_lane_change_1209 import cell, empty
from openpilot.kovapilot.tests.test_lane_change_speed import KPH, LANE_Y, LINE_X, LINES, NS, Scene, make_cp
from openpilot.kovapilot.tests.test_radar_lane_change import LEFT_LANE_Y, RadarDrive, point

# the decision (janpoo 2026-12-23 15:51:22 '가'): 0.7 s at the own speed, at least 10 m, also 2 s from now; the speed side
# aims 3 m past that gap
GAP_TIME, GAP_MIN, GAP_HORIZON, MARGIN = 0.7, 10.0, 2.0, 3.0
TEN_SLOWER = -10 / 3.6  # m/s: the side car 10 km/h slower
T_FOLLOWS = (0.875, 1.25, 1.45, 1.75, 2.0, 2.6)  # s: the distance levels 1-4 with the speed scale (0.7 ... 1.3)


def allowed(v_ego):
  return max(GAP_MIN, GAP_TIME * v_ego)


def drive(kph, **kw):
  d = RadarDrive(**kw)
  d.cs.vEgo = kph / 3.6
  return d


def run_car(d, d_rel, v_rel, seconds, y=LEFT_LANE_Y, track=7):
  for _ in range(round(seconds / DT_MDL)):
    d.points = [point(track, d_rel, y, v_rel)]
    d.step()
    d_rel += v_rel * DT_MDL
  return d_rel


def states(d, seconds, set_frame=None):
  out = []
  for i in range(round(seconds / DT_MDL)):
    if set_frame is not None:
      set_frame(d, i)
    d.step()
    out.append((d.dh.lane_change_state, d.alc.block_reason(d.alc.blinker_dir), d.blocked[-1], d.alc.state))
  return out


def cells_ns(left_front=None, left_rear=None):
  return SimpleNamespace(available=True, fresh=True, hdaIcon=2, leftFront=left_front or empty(), rightFront=empty(),
                         leftRear=left_rear or empty(), rightRear=empty(), navValid=True, navLinkClass=1)


# ---- ① the constants and the allowed gap (A) -------------------------------------------------------------------------
def test_constants_and_allowed_gap():
  assert (alc_mod.RADAR_FRONT_GAP_TIME, alc_mod.RADAR_FRONT_GAP_MIN, alc_mod.RADAR_FRONT_GAP_HORIZON, RADAR_CLEAR_TIME) == \
    (0.7, 10.0, 2.0, 1.0)
  # the speed side reads the same two constants (one place moves the allowed gap and the slowing target together)
  assert lcs.RADAR_FRONT_GAP_TIME is alc_mod.RADAR_FRONT_GAP_TIME and lcs.RADAR_FRONT_GAP_MIN is alc_mod.RADAR_FRONT_GAP_MIN
  assert lcs.SIDE_FRONT_GAP_MARGIN == 3.0
  # 30 / 36 / 50 / 80 / 100 / 120 km/h: 10.0 / 10.0 / 10.0 / 15.6 / 19.4 / 23.3 m (10 m below 51 km/h)
  kphs = (30, 36, 50, 80, 100, 120)
  want = [10.0, 10.0, 10.0, 15.6, 19.4, 23.3]
  assert [round(max(alc_mod.RADAR_FRONT_GAP_MIN, alc_mod.RADAR_FRONT_GAP_TIME * k / 3.6), 1) for k in kphs] == want
  for k, gap in zip(kphs, want, strict=True):  # the rule itself (same speed): short just under the gap, not just over it
    exact = allowed(k / 3.6)
    assert round(exact, 1) == gap
    assert alc_mod.radar_front_gap_short(exact - 0.05, 0.0, k / 3.6) and not alc_mod.radar_front_gap_short(exact + 0.05, 0.0, k / 3.6)


# ---- ② the boundary, radar and front cell (A) ------------------------------------------------------------------------
BOUNDARY = [
  (15.4, 0.0, 80, True),
  (15.8, 0.0, 80, False),  # 1.0 s: short (22.2 m)
  (8.0, 0.0, 80, True),  # a near car waits as before
  (21.0, TEN_SLOWER, 80, True),  # 15.4 m 2 s from now
  (21.3, TEN_SLOWER, 80, False),  # 15.7 m 2 s from now; 1.0 s: short
  (19.2, 0.0, 100, True),
  (19.7, 0.0, 100, False),
  (23.1, 0.0, 120, True),
  (23.5, 0.0, 120, False),
  (11.5, 0.0, 60, True),
  (12.0, 0.0, 60, False),  # 60 km/h 11.7 m
  (9.9, 0.0, 35, True),
  (10.1, 0.0, 35, False),  # 10 m at the least, as before
]


@pytest.mark.parametrize("d_rel,v_rel,kph,short", BOUNDARY)
def test_radar_gap_boundary(d_rel, v_rel, kph, short):
  assert alc_mod.radar_front_gap_short(d_rel, v_rel, kph / 3.6) is short


@pytest.mark.parametrize("d_rel,v_rel,kph,short", BOUNDARY)
def test_front_cell_gap_boundary(d_rel, v_rel, kph, short):
  # the cell closing speed from 11 readings (0.5 s) ending at d_rel; the same boundary as the radar
  closing = -v_rel
  distances = deque([d_rel + closing * DT_MDL * (10 - i) for i in range(11)], maxlen=11)
  assert alc_mod.rear_cell_closing(distances) == pytest.approx(closing, abs=1e-9)
  assert front_cell_gap_short(distances, kph / 3.6) is short


# ---- ③ the scene: radar car, distance level 2, 80 km/h (A) -----------------------------------------------------------
def test_a_car_18_m_ahead_is_allowed_after_the_start_delay():
  # the same speed 18 m ahead in the left lane: 1.0 s waited all along (22.2 m), 0.7 s starts after the start delay
  d = drive(80)
  d.blinker("left")
  out = states(d, 3.0, lambda d, i: setattr(d, "points", [point(7, 18.0, LEFT_LANE_Y, 0.0)]))
  start = next((i for i, s in enumerate(out) if s[0] == LCS.laneChangeStarting), None)
  ref = drive(80)
  ref.blinker("left")
  ref_out = states(ref, 3.0)
  ref_start = next(i for i, s in enumerate(ref_out) if s[0] == LCS.laneChangeStarting)
  assert start == ref_start and abs(start * DT_MDL - 1.0) <= 2 * DT_MDL  # 1 s after the turn signal, as without the car
  assert not any(b for _, _, b, _ in out)


def test_a_car_10_m_ahead_still_waits():
  d = drive(80)
  d.blinker("left")
  out = states(d, 5.0, lambda d, i: setattr(d, "points", [point(7, 10.0, LEFT_LANE_Y, 0.0)]))
  assert all(s == LCS.preLaneChange for s, *_ in out)
  assert out[-1][1] == "radar_tracks_wait" and out[-1][3] == AutoState.waiting and not any(b for _, _, b, _ in out)


@pytest.mark.parametrize("near", [8.0, 10.0, 15.0])
def test_the_same_car_in_the_front_cell_only_waits_the_same(near):
  # 80 km/h, the car within the new gap seen by the front cell only: it waits like the radar one
  d = drive(80)
  d.blinker("left")
  out = states(d, 4.0, lambda d, i: setattr(d.cs, "sideCells", cells_ns(left_front=cell(near))))
  assert all(s == LCS.preLaneChange for s, *_ in out) and out[-1][1] == "radar_tracks_wait"


# ---- ④ the lane change speed (B) -------------------------------------------------------------------------------------
@pytest.mark.parametrize("kph,near", [(80, 8.0), (80, 15.0), (100, 5.0), (60, 8.0)])
def test_side_front_cap_is_the_allowed_gap_plus_3_m(kph, near):
  v0 = kph / 3.6
  r = SpeedScene(v0, v0, phase="wait", bsm=(0.0, 0.0), front=(near, v0), duration=8.0).run()
  x = DT_MDL * (np.cumsum(r["v"]) - r["v"][0])  # SpeedScene moves the car after the frame
  gap = near + v0 * r["t"] - x
  low = max(v0 - 20 / 3.6, 35 / 3.6)
  v_ego = r["v"].astype(np.float32).astype(float)  # carState.vEgo is float32
  want = np.array([max(lcs.gap_speed(v0, g, allowed(v) + MARGIN), low) for g, v in zip(gap, v_ego, strict=True)])
  n = lcs.SEEN_FRAMES - 1
  assert np.isnan(r["cap"][:n]).all()
  np.testing.assert_allclose(r["cap"][n:], want[n:], rtol=0, atol=1e-5)
  assert set(r["reason"][n:]) == {"front"}
  assert r["a"].min() >= lcs.ACCEL_MIN - 1e-6  # slows within ACCEL_MIN as before
  assert gap[-1] > gap[0]  # the gap opens towards the target while it waits


def lane_change_plan(t_follow, *, front=None, rear=None, lead=None, v_ego=80 / 3.6, frames=12, enabled=True):
  """LaneChangeSpeed.update alone for `frames` model frames, the left turn signal waiting; front / lead: (distance, speed),
  rear: (distance, closing m/s) of the left rear cell."""
  f = LaneChangeSpeed(make_cp(), enabled=enabled)
  plan = None
  for i in range(frames):
    now = 10**12 + i * NS
    pts = []
    if front is not None:
      pts.append({"trackId": 1, "dRel": front[0], "yRel": LANE_Y["left"], "vRel": front[1] - v_ego})
    f.receive_radar(car.RadarData(points=pts, errors={"radarFault": False}), now)
    sc = {"available": True, "fresh": True, "hdaIcon": 2, "navValid": True, "navLinkClass": 1}
    if rear is not None:
      sc["leftRear"] = {"status": 1, "detected": True, "distance": rear[0] - rear[1] * DT_MDL * i}
    ld = (log.RadarState.LeadData(dRel=lead[0], vRel=lead[1] - v_ego, vLead=lead[1], vLeadK=lead[1], present=True, radar=True,
                                  modelProb=1.0) if lead is not None else log.RadarState.LeadData())
    sm = {"radarState": log.RadarState(leadOne=ld),
          "modelV2": log.ModelDataV2(laneLines=[{"x": LINE_X, "y": y} for y in LINES],
                                     meta={"laneChangeState": "preLaneChange", "laneChangeDirection": "left"}),
          "carState": car.CarState(vEgo=v_ego, leftBlinker=True, rightBlinker=False, cruiseState={"enabled": True}, sideCells=sc)}
    plan = f.update(sm, now, v_cruise=110 / 3.6, t_follow=t_follow, reset_state=False)
  return plan


def test_side_front_cap_is_the_same_at_every_distance_level():
  # 80 km/h, the side front car 30 m ahead at the same speed: 1.0 s gave v - 0.95 .. v - 3.0 m/s by the level; now one value
  v = 80 / 3.6
  v32 = float(np.float32(v))
  caps = [lane_change_plan(t, front=(30.0, v)).cap for t in T_FOLLOWS]
  want = lcs.gap_speed(v32, 30.0, allowed(v32) + MARGIN)
  assert caps == pytest.approx([want] * len(T_FOLLOWS), abs=1e-5)
  assert want == pytest.approx(v + (30.0 - (GAP_TIME * v + MARGIN)) / 4.0, abs=1e-5)  # 18.6 m target: + 2.86 m/s


@pytest.mark.parametrize("d_rel", [8.0, 18.0, 40.0])
def test_side_front_cap_low_speed_uses_10_m(d_rel):
  # 40 km/h (0.7 s = 7.8 m): the target is 10 m + 3 m
  v = 40 / 3.6
  v32 = float(np.float32(v))
  plan = lane_change_plan(1.45, front=(d_rel, v), v_ego=v)
  low = max(v32 - 20 / 3.6, 35 / 3.6)
  assert plan.cap == pytest.approx(max(v32 + float(np.clip((d_rel - 13.0) / 4.0, -3.0, 3.0)), low), abs=1e-5)


# ---- ④ as before: own lead limit, front_speed, rear_speed, the setting off --------------------------------------------
def test_own_lead_limit_still_follows_the_distance_level():
  # 80 km/h, a side rear car 8 m behind closing at 1.5 m/s (raise) and the own lead 55 m ahead at the same speed: the
  # raise stops at front_speed(lead, t_follow) of the distance level, as before (1.25 / 1.45 s: 25.2, 1.75 s: 24.8 m/s,
  # 2.0 s: no raise)
  v32 = float(np.float32(80 / 3.6))
  got = {}
  for t in (1.25, 1.45, 1.75, 2.0):
    plan = lane_change_plan(t, rear=(8.0, 1.5), lead=(55.0, 80 / 3.6), frames=14)
    assert plan.reason == "rear" and plan.rear is not None and plan.cap is None
    got[t] = plan.floor
    if plan.floor is not None:
      assert plan.floor == pytest.approx(min(plan.rear, 110 / 3.6, v32 + lcs.RISE_MAX, front_speed(55.0, v32, t)), abs=1e-4)
  assert got[1.25] is not None and got[1.75] is not None and got[2.0] is None
  assert got[1.75] < got[1.25] - 0.3
  assert front_speed(40.0, 20.0, 1.45) == pytest.approx(20.0 + np.clip((40.0 - (6.0 + 1.45 * 20.0)) / 4.0, -3.0, 3.0))


def test_front_speed_and_rear_speed_are_as_before():
  v = 20.0
  for t in (1.25, 1.45, 1.75, 2.0):
    assert front_speed(6.0 + t * v, v, t) == pytest.approx(v)
    assert front_speed(0.0, v, t) == pytest.approx(v - 3.0) and front_speed(200.0, v, t) == pytest.approx(v + 3.0)
  assert rear_speed(6.0 + 1.0 * v, v) == pytest.approx(v)
  assert rear_speed(0.0, v) == pytest.approx(v + 3.0)
  assert (lcs.STOP_DISTANCE, lcs.GAP_CLOSE_TIME, lcs.REL_SPEED_MAX, lcs.ACCEL_MIN) == (6.0, 4.0, 3.0, -1.0)
  assert (lcs.SEEN_FRAMES, lcs.FRONT_MAX_DIST, lcs.DROP_MAX, lcs.RISE_MAX) == (3, 100.0, 20 * KPH, 15 * KPH)


def test_the_setting_off_gives_nothing():
  plan = lane_change_plan(1.45, front=(12.0, 80 / 3.6), enabled=False)
  assert plan.reason == "off" and plan.cap is None and plan.floor is None and not plan.active


# ---- ⑤ as before: standing objects, oncoming cars, the rear cell, the blind-spot warning, being passed -------------------
@pytest.mark.parametrize("kph,pts", [
  (80, [point(7, 12.0, LEFT_LANE_Y, -80 / 3.6)]),  # standing still 12 m ahead: the 3 m rule only
  (50, [point(1501, 93.0, LEFT_LANE_Y, -31.8)]),  # the other carriageway (000007cf 28)
])
def test_standing_and_oncoming_objects_change_nothing(kph, pts):
  ref = drive(kph)
  ref.blinker("left")
  expected = states(ref, 3.0)
  d = drive(kph)
  d.blinker("left")
  assert states(d, 3.0, lambda d, i: setattr(d, "points", list(pts))) == expected
  assert any(s == LCS.laneChangeStarting for s, *_ in expected)


def test_a_standing_object_beside_still_blocks():
  d = drive(80)
  d.blinker("left")
  out = states(d, 3.0, lambda d, i: setattr(d, "points", [point(7, 2.0, LEFT_LANE_Y, -80 / 3.6)]))
  assert all(s == LCS.preLaneChange for s, *_ in out) and d.alc.radar_occupied(LCD.left)


def test_the_rear_cell_still_blocks():
  d = drive(80)
  d.blinker("left")
  out = states(d, 3.0, lambda d, i: setattr(d.cs, "sideCells", cells_ns(left_rear=cell(5.0))))
  assert all(s == LCS.preLaneChange for s, *_ in out) and d.alc.rear_cell_occupied(LCD.left)


def test_the_blind_spot_warning_still_blocks():
  d = drive(80)
  d.blinker("left")
  d.cs.leftBlindspot = True
  out = states(d, 3.0)
  assert all(s == LCS.preLaneChange for s, *_ in out) and out[-1][1] not in ("", "delay")


def test_being_passed_is_as_before():
  low = 84 * KPH - lcs.DROP_MAX
  assert lcs.being_passed(4.0, -3.2, 84 * KPH - 3.2, low)
  assert not lcs.being_passed(46.0, -4.0, 86 * KPH - 4.0, 86 * KPH - lcs.DROP_MAX)
  r = Scene(25.0, 25.0, front=(1.0, 22.0), duration=1.0).run()
  assert np.all(np.isnan(r["cap"]))
