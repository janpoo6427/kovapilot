"""KOVA kova_startsoft_1228 (janpoo 2026-12-28 14:39:27 message 1586981891133808651 '1. A', the parent's 14:36 message
1586981173047861379 1.): the creep after a stand in one go even when the car jumps (ⓒ), the start from a stand in two steps (ⓐ) and
the creep's 'lead moves' by the same number's place (ⓑ) - Hyundai / Kia CAN-FD with openpilot longitudinal and a radar only.
The car of these closed loops (log 00000869, kova_stopsmooth_1228 RESULT 0-2, kova_stopcarrot_1228 RESULT 2-2): a first order lag on
the plan, off a stand only `hold_s` after the plan asks over `hill` with the stop off, then the jump - 0 -> `jump_kmh` in 0.2 s (the log:
1.9 km/h, aEgo +1.6 to +2.3), the plan again after it. It cannot tell how big the jump of a real car is (the car's own, unknown).
KOVA: 튀어도 한 번에 목표 ±0.3 m(ⓒ)·서 있는 동안 +0.15 두 단 출발(ⓐ)·다가감 끝 앞차 움직임은 같은 번호 자리 0.5 m(ⓑ) 새 시험 — 옛 시험 손 0.
"""
from itertools import pairwise
from math import exp
from pathlib import Path

import pytest

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.bridges.launch_runtime import LaunchRuntime
from openpilot.kovapilot.longitudinal import launch_profile as lp
from openpilot.kovapilot.longitudinal import stand_creep as sc
from openpilot.kovapilot.tests import test_jamfix_1223 as jf
from openpilot.kovapilot.tests import test_lead_go_1207 as lg
from openpilot.kovapilot.tests import test_stopgo_1223 as sg
from openpilot.kovapilot.tests.model_leads import model_lead, no_model_leads
from openpilot.kovapilot.tests.test_camera_runtime import planner_inputs
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner

P = log.LongitudinalPersonality
LEVELS = (P.aggressive, P.standard, P.relaxed, P.moreRelaxed)
JUMP_S, JUMP_KMH = 0.2, 1.9  # the log's jump: 0 -> 1.9 km/h in 0.2 s (KOVA: 기록 튐)
OP = Path(__file__).resolve().parents[2]


def drive(level=P.moreRelaxed, *, stand=9.0, seconds=20.0, jump_kmh=4.2, tau=0.3, k=0.0, hill=0.0, hold_s=1.0, lead=None, CP=None,
          model=None):
  """Closed loop, 20 Hz: the planner with LaunchRuntime on a Hyundai CAN-FD car with a radar (jf.car_params), standing `stand` m
  behind a standing radar lead the model sees (track 7001, the model saying stop; model(t, v) -> (stop, accel, speed 10 s ahead)).
  The car as the module text; radar k: vLead off by aEgo x k. Rows per frame: t, v, acar, d, a, stop, why, creep, end, fcw."""
  CP = jf.car_params() if CP is None else CP
  model = (lambda t, v: (True, 0.02, 2.0)) if model is None else model
  planner, runtime = LongitudinalPlanner(CP), LaunchRuntime(CP)
  lead = (lambda t: {"track": 7001, "x": stand, "v": 0.0}) if lead is None else lead
  sm = lg.Inputs(planner_inputs(vEgo=0.0, vCruise=60.0, standstill=True, gearShifter="drive"))
  sm["carControl"].enabled = True
  sm["selfdriveState"].active = True
  sm["carState"].cruiseState.enabled = True
  sm["carControl"].cruiseControl.cancel = True
  sm.valid = dict.fromkeys(sm, True)
  sm.alive = dict.fromkeys(sm, True)
  sm.logMonoTime = {}
  v = x = a_plan = a_car = go_for = 0.0
  jump_t = None
  a_p = jump_kmh / 3.6 / JUMP_S  # the jump: 0 -> jump_kmh in JUMP_S, then the plan again (KOVA: 0.2초에 그 속도로 튀 뒤 계획대로)
  alpha = 1.0 - exp(-DT_MDL / tau)
  rows = []
  for i in range(int(round(seconds / DT_MDL))):
    t = i * DT_MDL
    now = lg.T0 + i * lg.DT_NS
    sm.logMonoTime.update(dict.fromkeys(sm, now))
    sm["selfdriveState"].personality = level
    cs = sm["carState"]
    cs.vEgo, cs.aEgo, cs.standstill = v, a_car, v < 0.01
    cs.gasPressed = cs.brakePressed = False
    cs.gearShifter = "drive"
    cs.buttonEvents = []
    ld = lead(t)
    lg.set_lead(sm, ld, x, v)
    if ld is not None and k:
      sm["radarState"].leadOne.vLead = sm["radarState"].leadOne.vLeadK = ld["v"] + a_car * k
    lg.set_model(sm, *model(t, v), v=v)
    d = None if ld is None else ld["x"] - x
    if d is not None and ld.get("radar", True):
      model_lead(sm["modelV2"], d=d + sc.RADAR_TO_CAMERA, v=ld["v"], a=0.0, prob=0.9)
    else:
      no_model_leads(sm["modelV2"])
    runtime.select(level)
    planner.update(sm, launch=runtime, now_ns=now)
    a, stop = float(planner.output_a_target), bool(planner.output_should_stop)
    creep = planner.kova_stand_creep
    rows.append({"t": round(t, 3), "v": v, "acar": a_car, "d": d, "a": a, "stop": stop, "why": creep.reason, "creep": creep.active,
                 "end": creep.ending, "fcw": bool(planner.fcw)})
    cmd = (min(a, -0.5) if v > 0.0 else min(a, 0.0)) if stop else a
    if v <= 0.0:
      go_for = go_for + DT_MDL if (cmd > hill and not stop) else 0.0
      if go_for < hold_s - 1e-9:
        cmd = min(cmd, 0.0)
      elif jump_kmh > 0.0 and jump_t is None:
        jump_t = 0.0
    a_plan += alpha * (cmd - a_plan)
    extra = 0.0
    if jump_t is not None:
      extra = a_p if jump_t < JUMP_S - 1e-9 else 0.0
      jump_t += DT_MDL
    a_car = a_plan + extra
    if v <= 0.0 and a_car < 0.0:
      a_car = a_plan = 0.0
    v = max(0.0, v + a_car * DT_MDL)
    if v == 0.0:
      a_plan = a_car = max(a_car, 0.0) if cmd > 0.0 else 0.0
      if cmd <= 0.0:
        jump_t = None
    x += v * DT_MDL
  return rows


def starts(rows):
  return sum(1 for i, r in enumerate(rows) if r["why"] == "start" and (i == 0 or rows[i - 1]["why"] != "start"))


def stand_of(level):
  return sc.creep_target(level) + 5.5  # the log's 07:58:47: 9.0 m on 'more relaxed' (3.5 m) - 5.5 m to go


# --- ⓒ ------------------------------------------------------------------------------------------------------------------

def test_c_the_numbers():
  """The safe door 6 km/h, the old door 3 km/h as it is, the end ramp's distance: 4.2 km/h 1.65 m, 6 km/h 3.19 m (from 0); from -0.5
  at 1 m/s 1.0 m; standing 0. KOVA: 안전 문 시속 6 km·옛 문 3 km 그대로·끝 램프로 서는 거리."""
  assert sc.CREEP_SAFE_SPEED == pytest.approx(6.0 / 3.6) and sc.CREEP_SPEED == pytest.approx(3.0 / 3.6)
  assert sc.creep_stop_m(4.2 / 3.6, 0.0) == pytest.approx(1.65, abs=0.01)
  assert sc.creep_stop_m(6.0 / 3.6, 0.0) == pytest.approx(3.19, abs=0.01)
  assert sc.creep_stop_m(1.0, -0.5) == pytest.approx(1.0) and sc.creep_stop_m(0.0, -0.2) == 0.0
  assert sc.creep_stop_m(0.75, 0.3) == pytest.approx(sc.creep_stop_m(0.75, 0.0))
  assert sc.creep_stop_m(0.1, 0.0) == pytest.approx(2.0 / 3.0 * 0.1 * (2.0 * 0.1) ** 0.5, rel=1e-6)  # stands on the ramp: 2/3 v t
  src = (OP / "kovapilot/longitudinal/stand_creep.py").read_text()
  assert "kova_startsoft_1228" in src and "14:39:27" in src


@pytest.mark.parametrize("level", LEVELS)
@pytest.mark.parametrize("jump_kmh", [1.9, 4.2])
@pytest.mark.parametrize("tau", [0.15, 0.3, 0.45])
@pytest.mark.parametrize("over", [2.5, 5.5])
def test_c_a_jump_creeps_in_one_go(level, jump_kmh, tau, over):
  """Standing 2.5 / 5.5 m over the target (the log's #14 08:01:41 / #12 07:58:47), the car jumping to 1.9 / 4.2 km/h: one creep,
  standing at the target +-0.3 m, never nearer than the target - 0.3 m, under 6 km/h, no FCW (before: the 3 km/h door ended it and it
  went again). KOVA: 튀어도 한 번."""
  target = sc.creep_target(level)
  rows = drive(level, stand=target + over, jump_kmh=jump_kmh, tau=tau)
  ds = [r["d"] for r in rows if r["d"] is not None]
  assert starts(rows) == 1, [(r["t"], r["why"]) for r in rows if r["why"].startswith(("start", "end"))][:8]
  assert abs(rows[-1]["d"] - target) <= 0.3 and min(ds) >= target - 0.3, (rows[-1]["d"], min(ds))
  assert max(r["v"] for r in rows) < sc.CREEP_SAFE_SPEED and not any(r["fcw"] for r in rows)


@pytest.mark.parametrize("level", [P.standard, P.moreRelaxed])
def test_c_under_3_kmh_as_before(level, monkeypatch):
  """No jump (the creep stays under 3 km/h): the same frames as with the old door (CREEP_SAFE_SPEED at CREEP_SPEED - the stop distance
  door then never comes first). KOVA: 시속 3 km 밑은 옛 문과 장마다 같음."""
  rows = drive(level, stand=stand_of(level), jump_kmh=0.0)
  monkeypatch.setattr(sc, "CREEP_SAFE_SPEED", sc.CREEP_SPEED)
  old = drive(level, stand=stand_of(level), jump_kmh=0.0)
  assert [(r["a"], r["v"], r["why"]) for r in rows] == [(r["a"], r["v"], r["why"]) for r in old]
  assert max(r["v"] for r in rows) < sc.CREEP_SPEED


@pytest.mark.parametrize("level", [P.standard, P.moreRelaxed])
def test_c_no_room_at_the_old_door_as_before(level, monkeypatch):
  """Standing 1.5 m over the target, the car jumping to 4.2 km/h: at 3 km/h there is no room to ramp in (the end ramp's distance + 0.5 s
  of our speed + 0.3 m) - the same frames as the old door. KOVA: 옛 문에서 여유가 없으면 장마다 지금과 같음."""
  stand = sc.creep_target(level) + 1.5
  rows = drive(level, stand=stand, jump_kmh=4.2)
  monkeypatch.setattr(sc, "CREEP_SAFE_SPEED", sc.CREEP_SPEED)
  old = drive(level, stand=stand, jump_kmh=4.2)
  assert [(r["a"], r["v"], r["why"]) for r in rows] == [(r["a"], r["v"], r["why"]) for r in old]
  assert any(r["why"] == "end: speed" for r in rows)


def test_c_a_hard_jump_ends_as_before(monkeypatch):
  """A jump to 7 km/h (past 6 km/h within 0.1 s at its acceleration): the creep ends by speed at the old door, the same frames as
  before. KOVA: 0.1초 안에 6 km 를 넘을 튐은 옛 문에서 지금과 장마다 같이 끝."""
  rows = drive(P.moreRelaxed, stand=9.0, jump_kmh=7.0)
  monkeypatch.setattr(sc, "CREEP_SAFE_SPEED", sc.CREEP_SPEED)
  old = drive(P.moreRelaxed, stand=9.0, jump_kmh=7.0)
  assert [(r["a"], r["v"], r["why"]) for r in rows] == [(r["a"], r["v"], r["why"]) for r in old]
  k = next(i for i, r in enumerate(rows) if r["v"] >= sc.CREEP_SPEED)
  assert rows[k - 1]["creep"] and rows[k]["why"] == "end: speed" and rows[k]["end"]


# --- ⓐ ------------------------------------------------------------------------------------------------------------------

def first_ask(rows):
  return next(i for i, r in enumerate(rows) if r["a"] > 0.0 and not r["stop"])


def test_a_the_numbers():
  """+0.15 standing, rolling over 0.3 km/h or 1.0 s, up at 0.5 m/s^3 to the go cap +0.3 as it is. KOVA: 두 단 숫자."""
  assert (lp.GO_SOFT_ACCEL, lp.GO_SOFT_WAIT_NS, lp.GO_SOFT_JERK, lp.GO_CAP_ACCEL) == (0.15, 1_000_000_000, 0.5, 0.3)
  assert lp.GO_SOFT_MOVE_SPEED == pytest.approx(0.3 / 3.6) and sc.GO_SOFT_ACCEL == lp.GO_SOFT_ACCEL
  src = (OP / "kovapilot/longitudinal/launch_profile.py").read_text()
  assert "kova_startsoft_1228" in src and "14:39:27" in src


@pytest.mark.parametrize("level", LEVELS)
def test_a_standing_it_asks_0_15_until_the_wheels_roll(level):
  """The car off its stand 0.6 s after the plan asks, jumping (1.9 km/h in 0.2 s): standing (within the 1.0 s wait), the plan at most
  +0.15 (reaching it); rolling, up at most 0.5 m/s^3 a frame and never over +0.3 while creeping. KOVA: 서 있는 동안 +0.15, 구르면 0.5 m/s³ 로 +0.3."""
  rows = drive(level, stand=stand_of(level), jump_kmh=1.9, hold_s=0.6)
  k0 = first_ask(rows)
  k1 = next(i for i in range(k0, len(rows)) if rows[i]["v"] > lp.GO_SOFT_MOVE_SPEED)
  assert rows[k1]["t"] - rows[k0]["t"] < 1.0
  assert max(r["a"] for r in rows[k0:k1]) == pytest.approx(lp.GO_SOFT_ACCEL, abs=1e-6)
  after = [r["a"] for r in rows[k1:] if r["creep"]]
  assert max(after) <= sc.CREEP_ACCEL + 1e-6 and all(b - a <= lp.GO_SOFT_JERK * DT_MDL + 1e-6 for a, b in pairwise(after))


@pytest.mark.parametrize("level", [P.standard, P.moreRelaxed])
def test_a_a_hill_gets_0_3_after_1_s(level):
  """The car does not roll on +0.15 (over +0.2 only - a hill under the hold's 1.5 deg): 1.0 s after the plan asks it rises to +0.3
  (0.3 s at 0.5 m/s^3), the car still standing, and goes 1.0 s later. KOVA: 오르막 흉내 — 1초 뒤 +0.3 으로 오르고 출발."""
  rows = drive(level, stand=stand_of(level), jump_kmh=0.0, hill=0.2)
  k0 = first_ask(rows)
  t0 = rows[k0]["t"]
  assert all(r["a"] <= lp.GO_SOFT_ACCEL + 1e-6 for r in rows if t0 <= r["t"] < t0 + 1.0 - 1e-9)
  k3 = next(i for i in range(k0, len(rows)) if rows[i]["a"] >= sc.CREEP_ACCEL - 1e-6)
  assert rows[k3]["t"] - t0 <= 1.0 + 0.3 + 2 * DT_MDL + 1e-9 and all(r["v"] == 0.0 for r in rows[k0:k3])
  mv = next(i for i in range(k3, len(rows)) if rows[i]["v"] > 0.0)
  assert rows[mv]["t"] - rows[k3]["t"] <= 1.2


@pytest.mark.parametrize("level", LEVELS)
def test_a_the_start_waits_no_longer(level, monkeypatch):
  """The jump car on flat ground: the plan's first ask to the wheels rolling at most 0.5 s over the one step (the first step at the
  go cap). KOVA: 출발 늦음(요청 → 바퀴)은 한 단과 견줘 0.5초 안."""
  def delay(rows):
    k0 = first_ask(rows)
    return next(r["t"] for r in rows[k0:] if r["v"] > 0.0) - rows[k0]["t"]
  new = delay(drive(level, stand=stand_of(level), jump_kmh=1.9))
  monkeypatch.setattr(lp, "GO_SOFT_ACCEL", lp.GO_CAP_ACCEL)
  monkeypatch.setattr(sc, "GO_SOFT_ACCEL", sc.CREEP_ACCEL)
  old = delay(drive(level, stand=stand_of(level), jump_kmh=1.9))
  assert new - old <= 0.5 + 1e-9, (new, old)


@pytest.mark.parametrize("level", LEVELS)
def test_a_following_off_starts_in_two_steps(level):
  """Standing at the target + 0.8 m (no creep), the lead leaves at 1 m/s and the model path goes, the car off its stand 0.6 s after the
  plan asks: following off from the stand asks at most +0.15 until the wheels roll. KOVA: 서 있다 따라 출발도 구를 때까지 +0.15."""
  target = sc.creep_target(level)

  def lead(t):
    return {"track": 7001, "x": target + 0.8 + max(0.0, t - 3.0), "v": 1.0 if t >= 3.0 else 0.0}
  rows = drive(level, lead=lead, jump_kmh=1.9, hold_s=0.6, seconds=15.0, model=lambda t, v: (True, 0.02, 6.2 if t >= 2.5 else 2.0))
  k0 = first_ask(rows)
  k1 = next(i for i in range(k0, len(rows)) if rows[i]["v"] > lp.GO_SOFT_MOVE_SPEED)
  assert not any(r["creep"] for r in rows)
  assert max(r["a"] for r in rows[k0:k1]) <= lp.GO_SOFT_ACCEL + 1e-6, [(r["t"], r["a"]) for r in rows[k0:k1]]


@pytest.mark.parametrize("personality", LEVELS)
def test_a_no_radar_lead_the_go_cap_as_before(personality, monkeypatch):
  """test_stopgo_1223's launch (no lead): the same outputs as the one step. KOVA: 레이더 앞차 없으면 출발 묶음 그대로."""
  new = sg.launch(personality, roll_s=0.95)
  monkeypatch.setattr(lp, "GO_SOFT_ACCEL", lp.GO_CAP_ACCEL)
  assert new == sg.launch(personality, roll_s=0.95)


@pytest.mark.parametrize("name,radar", [("VOLKSWAGEN_GOLF_MK7", True), ("TESLA_MODEL_Y", True), ("HYUNDAI_IONIQ_9", False)])
def test_a_other_cars_and_no_radar_as_before(name, radar, monkeypatch):
  """VW, Tesla and a Hyundai CAN-FD without a radar, standing behind a lead that leaves (the model path going): the same frames as
  with the one step and the 3 km/h door. KOVA: VW·테슬라·레이더 없는 차는 장마다 같음."""
  CP = jf.car_params(name, radar=radar)

  def lead(t):
    return {"track": 7001, "x": 9.0 + max(0.0, t - 3.0), "v": 1.0 if t >= 3.0 else 0.0, "radar": radar}

  def go(t, v):
    return (True, 0.02, 6.2 if t >= 2.5 else 2.0)
  new = drive(CP=CP, lead=lead, jump_kmh=1.9, seconds=12.0, model=go)
  monkeypatch.setattr(lp, "GO_SOFT_ACCEL", lp.GO_CAP_ACCEL)
  monkeypatch.setattr(sc, "GO_SOFT_ACCEL", sc.CREEP_ACCEL)
  monkeypatch.setattr(sc, "CREEP_SAFE_SPEED", sc.CREEP_SPEED)
  old = drive(CP=CP, lead=lead, jump_kmh=1.9, seconds=12.0, model=go)
  assert [(r["a"], r["stop"], r["v"]) for r in new] == [(r["a"], r["stop"], r["v"]) for r in old]
  assert not any(r["creep"] for r in new)


# --- ⓑ ------------------------------------------------------------------------------------------------------------------

def test_b_the_numbers():
  """The lead's place 0.5 m either way. KOVA: 앞차 자리 0.5 m."""
  assert sc.CREEP_LEAD_MOVE_M == 0.5 and sc.LEAD_STOPPED_SPEED == 0.25


@pytest.mark.parametrize("level", LEVELS)
@pytest.mark.parametrize("tau", [0.15, 0.3, 0.45])
def test_b_a_jump_read_as_the_lead_moving_does_not_end_it(level, tau):
  """The radar reads the standing lead off by aEgo x 0.25 s (+0.66 m/s in the jump): one creep at the target +-0.3 m, never nearer than
  the target - 0.3 m - the same number's place stays (before: 'lead moves' in the jump). KOVA: 튀 때 레이더 속도 흔들려도 한 번에."""
  target = sc.creep_target(level)
  rows = drive(level, stand=stand_of(level), jump_kmh=4.2, tau=tau, k=0.25)
  ds = [r["d"] for r in rows if r["d"] is not None]
  assert starts(rows) == 1, [(r["t"], r["why"]) for r in rows if r["why"].startswith(("start", "end"))][:8]
  assert abs(rows[-1]["d"] - target) <= 0.3 and min(ds) >= target - 0.3 and not any(r["fcw"] for r in rows)


@pytest.mark.parametrize("speed", [1.0, -1.0])
def test_b_the_lead_moving_0_5_m_ends_it(speed):
  """Creeping from 9.0 m, the lead goes off (or backs) at 1 m/s from 5.0 s: the creep ends 'lead moves' in the first frame its place
  moved over 0.5 m (after 0.5 s), to the stopping side (the end ramp, the stop on). KOVA: 앞차 자리 0.5 m 넘게 움직이면 그 장에 끝."""
  t_x = 5.0

  def lead(t):
    return {"track": 7001, "x": 9.0 + speed * max(0.0, t - t_x), "v": speed if t >= t_x else 0.0}
  rows = drive(P.moreRelaxed, lead=lead, jump_kmh=0.0, seconds=8.0)
  k = next(i for i, r in enumerate(rows) if r["t"] >= t_x and not r["creep"])
  assert rows[k - 1]["creep"] and rows[k]["why"] == "end: lead moves" and rows[k]["end"], (rows[k]["t"], rows[k]["why"])
  assert t_x + 0.5 - DT_MDL - 1e-9 <= rows[k]["t"] <= t_x + 0.5 + DT_MDL + 1e-9  # 0.5 m at 1 m/s: 0.5 s (a frame either way)


def test_b_another_number_or_no_radar_ends_it_as_before():
  """Another number nearer (a cut in) or the radar lead gone: the creep ends in that frame as before. KOVA: 번호 바뀜·레이더 놓침은 그대로 그 장에."""
  for case in ("cut_in", "gone"):
    def lead(t, case=case):
      if t >= 4.0:
        return {"track": 7002, "x": 6.0, "v": 0.0} if case == "cut_in" else None
      return {"track": 7001, "x": 9.0, "v": 0.0}
    rows = drive(P.moreRelaxed, lead=lead, jump_kmh=0.0, seconds=6.0)
    k = int(round(4.0 / DT_MDL))
    assert rows[k - 1]["creep"] and not rows[k]["creep"], (case, rows[k]["why"])
    assert rows[k]["why"] == ("end: another track" if case == "cut_in" else "end: radar lead gone")
