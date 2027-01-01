"""kova_jamfix_1223 (janpoo 2026-12-23 20:17:07 message 1585254926878253118 '1. B 2.A로하고 standard 일 때 3m 정도로 하자', 20:38:21
message 1585260272535216192 '가까움 2m 보통 2.5m 멂 3m 더멂 3.5m 해줘 / 달리다 서는 자리는 4.5m'): the start sooner in a jam
(① (가) following the lead off at 1.5 m, (나) no standing release confirm while following) and the creep closer to a stopped lead
(② kovapilot/longitudinal/stand_creep.py, Hyundai / Kia CAN-FD with a radar). The scenes are numbers: seconds, metres, m/s.
A (the parent 12/23 21:28 '10. A 후보'): the 1.5 m door is the former evidence's alone (1.0 m/s, 20 m, 1.0 m aside); the same number's
evidence on the alert's thresholds keeps 3 m - the safety tests of a car coming in and of a renumbered lead pass as they were.
KOVA: 정체 출발 B(앞차 1.5 m·확인 0)·서 있는 앞차 뒤 슬금 다가감(단별 2.0/2.5/3.0/3.5 m) 새 시험 — 옛 시험은 손 0.
A: 1.5 m 는 옛 증거(1.0 m/s)만, 같은 번호 증거(알림 문턱)는 3 m 그대로."""
from pathlib import Path

import pytest
from opendbc.car.car_helpers import interfaces
from opendbc.car.hyundai.values import HyundaiFlags

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.bridges.launch_runtime import LaunchRuntime
from openpilot.kovapilot.longitudinal import launch_profile as lp
from openpilot.kovapilot.longitudinal import stand_creep as sc
from openpilot.kovapilot.longitudinal.gap_scale import GAP_SCALE
from openpilot.kovapilot.longitudinal.launch_profile import LEAD_GO_STAND_RELEASE_CONFIRM_NS, LeadGoState
from openpilot.kovapilot.longitudinal.lead_restart import (DEPARTURE_CONFIRM_NS, LEAD_GO_DEPARTURE_M, LEAD_GO_FOLLOW_DEPARTURE_M,
                                                           LEAD_GO_DEPARTURE_MPS)
from openpilot.kovapilot.tests import test_lead_go_1207 as lg
from openpilot.kovapilot.tests.model_leads import model_lead, no_model_leads
from openpilot.kovapilot.tests.test_camera_runtime import planner_inputs
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.controls import radard

P = log.LongitudinalPersonality
LEVELS = (P.aggressive, P.standard, P.relaxed, P.moreRelaxed)
FOLLOWING, DEPARTED, NONE = LeadGoState.following, LeadGoState.departed, LeadGoState.none
CONFIRM = DEPARTURE_CONFIRM_NS // lg.DT_NS
STOP_PATH = lambda t, v: (True, 0.02, 2.0)  # noqa: E731  the model says stop, its path 10 s ahead does not go
GO_PATH = lambda t, v: (True, 0.02, 6.2)  # noqa: E731  the model says stop, its path 10 s ahead goes (over 3 m/s)
OP = Path(__file__).resolve().parents[2]


def leaving(speed=1.2, until=None, t_dep=lg.T_DEP, stand=lg.STAND_D, track=3015):
  """Standing `stand` m ahead until t_dep, then leaving at a steady `speed` (m/s), standing again `until` m beyond (None: never)."""
  def lead(t):
    tau = max(0.0, t - t_dep)
    gone = speed * tau
    if until is not None and gone >= until:
      return {"track": track, "x": stand + until, "v": 0.0}
    return {"track": track, "x": stand + gone, "v": speed if t >= t_dep else 0.0}
  return lead


def states(rows):
  return [r["lg"] for r in rows]


def first(rows, cond):
  return lg.first(rows, cond)


def plan_goes(r):
  return not r["stop"] and r["a"] > 0.1


# --- ① (가) following the lead off at 1.5 m, the alert only at 3 m -------------------------------------------------

def test_values():
  assert (LEAD_GO_FOLLOW_DEPARTURE_M, LEAD_GO_DEPARTURE_M, LEAD_GO_DEPARTURE_MPS) == (1.5, 3.0, 1.0)
  assert LEAD_GO_STAND_RELEASE_CONFIRM_NS == 0
  profile = lp.LaunchProfile(lg.LAUNCH_PROFILE[P.standard])
  assert (profile.lead_go_follow_departure.min_departure_m, profile.lead_go_same_departure.min_departure_m) == (1.5, 3.0)  # A
  assert (profile.lead_go_departure.min_departure_m, profile.lead_go_alert_departure.min_departure_m) == (3.0, 3.0)


@pytest.mark.parametrize("level", LEVELS)
def test_1_49_m_never_follows_1_5_m_follows(level):
  """1.2 m/s: a lead that goes 1.49 m and stands again never starts it (no sound either: the alert waits on 3 m); one that goes on
  starts following 0.25 s after 1.5 m (the lead then 1.80 m away from where it stood)."""
  short = lg.drive(level, lead=leaving(1.2, until=1.49), model=GO_PATH, seconds=10.0)
  assert set(states(short)) == {NONE} and all(r["stop"] for r in short)
  rows = lg.drive(level, lead=leaving(1.2), model=GO_PATH, seconds=10.0)
  k = first(rows, lambda r: r["lg"] == FOLLOWING)
  gone = rows[k]["d"] - lg.STAND_D
  assert 1.5 + 1.2 * 0.25 - 1e-6 <= gone <= 1.5 + 1.2 * (0.25 + 2 * DT_MDL)
  assert set(states(rows[:k])) == {NONE}


def test_the_path_not_going_waits_to_3_m_for_the_alert():
  rows = lg.drive(lead=leaving(1.2), model=STOP_PATH, seconds=10.0)
  k = first(rows, lambda r: r["lg"] != NONE)
  assert rows[k]["lg"] == DEPARTED and FOLLOWING not in states(rows)
  gone = rows[k]["d"] - lg.STAND_D
  assert 3.0 + 1.2 * 0.25 - 1e-6 <= gone <= 3.0 + 1.2 * (0.25 + 2 * DT_MDL)
  # as before (the alert's own evidence at 3 m): the same frame as with the follow gate at 3 m
  base = with_base(lambda: lg.drive(lead=leaving(1.2), model=STOP_PATH, seconds=10.0))
  assert first(base, lambda r: r["lg"] != NONE) == k


def with_base(fn, follow_m=3.0, confirm_ns=500_000_000):
  """The run with the numbers of before (follow gate 3 m, the standing release confirm 0.5 s while following)."""
  mp = pytest.MonkeyPatch()
  mp.setattr(lp, "LEAD_GO_FOLLOW_DEPARTURE_M", follow_m)
  mp.setattr(lp, "LEAD_GO_STAND_RELEASE_CONFIRM_NS", confirm_ns)
  try:
    return fn()
  finally:
    mp.undo()


@pytest.mark.parametrize("level", LEVELS)
def test_the_scene_starts_sooner(level):
  """log 000007ed scene (0.5 m/s rising 0.21 m/s^2): following on and the brakes going (the plan's stop off), before and now."""
  new = lg.drive(level, seconds=12.0)
  old = with_base(lambda: lg.drive(level, seconds=12.0))
  k_new, k_old = first(new, lambda r: r["lg"] == FOLLOWING), first(old, lambda r: r["lg"] == FOLLOWING)
  g_new, g_old = first(new, lambda r: not r["stop"]), first(old, lambda r: not r["stop"])
  assert (k_old - k_new) * DT_MDL == pytest.approx(1.1, abs=0.051)  # 3 m vs the former evidence's 1.5 m (1.0 m/s from 1.80 m), A
  # (나) the standing release confirm (0.5 s) is gone while following; the rise to the 0.1 m/s^2 stop line stays (levels 3, 4: 1-2 frames)
  assert ((g_old - k_old) - (g_new - k_new)) * DT_MDL == pytest.approx(0.5, abs=0.051)
  assert g_new - k_new <= 2 and (g_new - k_new == 0) == (level in (P.aggressive, P.standard))
  assert (g_old - g_new) * DT_MDL == pytest.approx(1.6, abs=0.11)
  assert first(new, plan_goes) - g_new <= 3 and first(old, plan_goes) - g_old <= 3  # aTarget over 0.1 within 0.15 s of it


def test_a_lead_going_2_m_then_standing_again_starts_and_stops_again():
  """The jam risk (log 0853 stops 6 and 8: the lead went a little and stood again): the lead leaves at 1.2 m/s, stands again
  2.0 m on; the model path goes until 1.0 s after that, then not (it ends following after 1.0 s). Closed loop: we start, stop again."""
  stop_at = lg.T_DEP + 2.0 / 1.2

  def model(t, v):
    return (True, 0.02, 6.2 if t < stop_at + 1.0 else 2.0)
  rows = lg.drive(lead=leaving(1.2, until=2.0), model=model, seconds=16.0, closed=True)
  k = first(rows, lambda r: r["lg"] == FOLLOWING)
  moved = first(rows, lambda r: r["v"] > 0.3)
  assert k is not None and moved is not None
  end = first(rows[moved:], lambda r: r["v"] < 0.01)
  assert end is not None
  stand_again = rows[moved + end]
  travel_gap = lg.STAND_D + 2.0 - stand_again["d"]  # how far we went
  v_max = max(r["v"] for r in rows)
  # numbers (the RESULT): following on 1.75 s after the lead left, we stand again having gone this far, never closer than 4 m
  assert rows[k]["t"] - lg.T_DEP == pytest.approx(1.5 / 1.2 + 0.25, abs=0.11)
  assert 0.3 < v_max < 2.0 and 1.0 < travel_gap < lg.STAND_D + 2.0 - 4.0
  assert min(r["d"] for r in rows) > 4.0
  assert set(states(rows[moved + end:])) <= {NONE, DEPARTED}


def test_renumbered_aside_never_starts():
  """12/16 19:19 scene (0.8 m/s, aside, 6340 -> 6781 at 1.8 m): A - under the former evidence's 1.0 m/s, the same number's evidence
  waits to 3 m and the new number starts it over: no following, the brakes never go (a9e3770fe: 0.1 s on at 1.5 m on one number).
  KOVA: A — 0.8 m/s 는 같은 번호 3 m 라 번호가 먼저 바뀜, 안 켬(a9e3770fe 는 0.1초 켰다 끔)."""
  from openpilot.kovapilot.tests import test_lead_go_thresholds_1216 as th
  rows = lg.drive(lead=th.renumbered, model=lg.scene_model)
  assert FOLLOWING not in states(rows) and all(r["stop"] for r in rows)


# --- ① (나) the standing release confirm while following only -----------------------------------------------------

@pytest.mark.parametrize("model", ["goes", "cruise"])
def test_other_launches_and_stops_are_as_before(model):
  """Not following: every frame's target and stop as with the numbers of before (an ordinary launch: the model goes by itself;
  cruising up and stopping behind a lead)."""
  if model == "goes":
    def m(t, v):
      return (t < 3.0, 0.02 if t < 3.0 else 0.6, 6.2)
    run = lambda: lg.drive(model=m, seconds=8.0, closed=True)  # noqa: E731
  else:
    def m(t, v):
      return (False, 0.4, 8.0)
    run = lambda: lg.drive(model=m, lead=lambda t: {"track": 9, "x": 40.0, "v": 0.0}, seconds=20.0, closed=True)  # noqa: E731
  new, old = run(), with_base(run)
  assert FOLLOWING not in states(new)
  assert [(r["a"], r["stop"]) for r in new] == [(r["a"], r["stop"]) for r in old]


# --- ② the creep: car, target, conditions --------------------------------------------------------------------------

def car_params(name="HYUNDAI_IONIQ_9", *, long=True, radar=True):
  CP = interfaces[name].get_non_essential_params(name)
  CP.openpilotLongitudinalControl = long
  CP.pcmCruise = not long
  CP.radarUnavailable = not radar
  CP.longitudinalActuatorDelay = 0.5
  return CP


def test_targets_by_gap_level():
  # KOVA kova_gapstop_1228 (janpoo 12/28 21:27:51 message 1587084666740154371 '1. A', 22:00:09 message 1587092796739948676 'A'):
  # each level 1.0 m farther - the old pin {2.0, 2.5, 3.0, 3.5} becomes {3.0, 3.5, 4.0, 4.5}. KOVA: 옛 기대 단별 2.0·2.5·3.0·3.5 →
  # 새 기대 3.0·3.5·4.0·4.5 m(고정값 핀)
  assert {k: sc.creep_target(k) for k in LEVELS} == {P.aggressive: 3.0, P.standard: 3.5, P.relaxed: 4.0, P.moreRelaxed: 4.5}
  assert set(sc.STAND_CREEP_TARGET_M) == set(GAP_SCALE)
  assert sc.RADAR_TO_CAMERA == radard.RADAR_TO_CAMERA == 1.52
  assert (sc.CREEP_SPEED, sc.CREEP_ACCEL, sc.START_MARGIN_M, sc.END_MARGIN_M, sc.MAX_PER_STOP) == (3.0 / 3.6, 0.3, 1.0, 0.3, 2)


@pytest.mark.parametrize("name,long,radar,on", [("HYUNDAI_IONIQ_9", True, True, True), ("KIA_EV6", True, True, True),
                                                ("HYUNDAI_IONIQ_9", True, False, False), ("HYUNDAI_IONIQ_9", False, True, False),
                                                ("HYUNDAI_SONATA", True, True, False), ("TOYOTA_RAV4_TSS2", True, True, False),
                                                ("TESLA_MODEL_Y", True, True, False)])
def test_which_cars(name, long, radar, on):
  CP = car_params(name, long=long, radar=radar)
  assert bool(CP.flags & HyundaiFlags.CANFD) == (name in ("HYUNDAI_IONIQ_9", "KIA_EV6")) or CP.brand != "hyundai"
  assert sc.creep_car(CP) == on
  assert LongitudinalPlanner(CP).kova_stand_creep.enabled == on


def creep_drive(level=P.standard, *, CP=None, stand=6.2, seconds=24.0, lead=None, model=STOP_PATH, model_sees=None, event=None):
  """Closed loop, 20 Hz: the planner with LaunchRuntime on a Hyundai CAN-FD car with a radar; we stand `stand` m behind a standing
  radar lead (track 7001). lead(t) -> dict(track, x from where we first stood, v[, radar]) or None; model_sees(t, d) -> the model
  lead's prob (None: none). The car: the plan 0.5 s later (a stop at least -0.5 while rolling). Rows: t, v, d, a, stop, lg, creep."""
  CP = car_params() if CP is None else CP
  planner = LongitudinalPlanner(CP)
  runtime = LaunchRuntime(CP)
  lead = (lambda t: {"track": 7001, "x": stand, "v": 0.0}) if lead is None else lead
  model_sees = (lambda t, d: 0.9) if model_sees is None else model_sees
  sm = lg.Inputs(planner_inputs(vEgo=0.0, vCruise=60.0, standstill=True, gearShifter="drive"))
  sm["carControl"].enabled = True
  sm["selfdriveState"].active = True
  sm["carState"].cruiseState.enabled = True
  sm["carControl"].cruiseControl.cancel = True
  sm.valid = dict.fromkeys(sm, True)
  sm.alive = dict.fromkeys(sm, True)
  sm.logMonoTime = {}
  v = x = 0.0
  pipe = [0.0] * 10
  rows = []
  for i in range(int(round(seconds / DT_MDL))):
    t = i * DT_MDL
    now = lg.T0 + i * lg.DT_NS
    sm.logMonoTime.update(dict.fromkeys(sm, now))
    sm["selfdriveState"].personality = level
    cs = sm["carState"]
    cs.vEgo, cs.aEgo, cs.standstill = v, pipe[-1], v < 0.01
    cs.gasPressed = cs.brakePressed = False
    cs.gearShifter = "drive"
    cs.buttonEvents = []
    ld = lead(t)
    lg.set_lead(sm, ld, x, v)
    lg.set_model(sm, *model(t, v), v=v)
    prob = model_sees(t, None if ld is None else ld["x"] - x)
    if ld is not None and prob is not None:
      model_lead(sm["modelV2"], d=ld["x"] - x + sc.RADAR_TO_CAMERA, v=ld["v"], a=0.0, prob=prob)
    else:
      no_model_leads(sm["modelV2"])
    if event is not None:
      event(t, sm)
    runtime.select(level)
    planner.update(sm, launch=runtime, now_ns=now)
    a, stop = float(planner.output_a_target), bool(planner.output_should_stop)
    creep = planner.kova_stand_creep
    rows.append({"t": round(t, 3), "v": v, "d": None if ld is None else ld["x"] - x, "a": a, "stop": stop, "lg": planner.kova_lead_go,
                 "creep": creep.active, "end": creep.ending, "why": creep.reason, "fcw": planner.fcw, "x": x})
    pipe = [(min(a, -0.5) if v > 0.0 else min(a, 0.0)) if stop else a] + pipe[:-1]
    v = max(0.0, v + pipe[-1] * DT_MDL)
    x += v * DT_MDL
  return rows


def summary(rows):
  on = [i for i, r in enumerate(rows) if r["creep"]]
  if not on:
    return None
  k0, k1 = on[0], on[-1]
  stood = next((i for i in range(k1, len(rows)) if rows[i]["v"] == 0.0 and not rows[i]["end"]), None)
  return {"start": rows[k0]["t"], "stood": None if stood is None else rows[stood]["t"], "final": rows[-1]["d"],
          "closest": min(r["d"] for r in rows if r["d"] is not None), "v_max": max(r["v"] for r in rows),
          "a_max": max(r["a"] for r in rows[k0:]), "fcw": any(r["fcw"] for r in rows)}


@pytest.mark.parametrize("level", LEVELS)
@pytest.mark.parametrize("stand", [6.2, 4.5, "mpc"])
def test_closed_loop_creep_to_the_target(level, stand):
  """Standing 6.2 m, 4.5 m or the level's MPC stop (6 m x 0.70 / 0.75 / 0.80 / 0.85) behind a standing lead the model sees:
  the target +-0.3 (never closer than the target - 0.3), at most 0.83 m/s, the plan at most +0.3, no FCW. 4.5 m on moreRelaxed is
  its target + 1.0 m: not over the start gate, it stays (the rule)."""
  d0 = 6.0 * GAP_SCALE[level] if stand == "mpc" else stand
  target = sc.creep_target(level)
  rows = creep_drive(level, stand=d0)
  s = summary(rows)
  if d0 - target <= sc.START_MARGIN_M + 1e-9:
    assert s is None and rows[-1]["d"] == pytest.approx(d0)
    return
  assert s is not None and s["stood"] is not None, s
  assert abs(s["final"] - target) <= 0.3 and s["closest"] >= target - 0.3, s
  assert s["v_max"] <= sc.CREEP_SPEED + 1e-6 and s["a_max"] <= sc.CREEP_ACCEL + 1e-6 and not s["fcw"], s
  assert s["stood"] - s["start"] < 15.0, s


def test_twice_per_stop_at_most():
  """The model lead flickers apart (2.0 m off) for 0.2 s every 2 s: each one ends a creep; two creeps in this stop, no third."""
  def event(t, sm):
    if (t % 2.0) >= 1.8 and t > 1.0:
      model_lead(sm["modelV2"], d=sm["radarState"].leadOne.dRel + sc.RADAR_TO_CAMERA + 2.0, v=0.0, a=0.0, prob=0.9)
  rows = creep_drive(stand=6.2, event=event)
  starts = [i for i in range(1, len(rows)) if rows[i]["creep"] and not rows[i - 1]["creep"]]
  assert len(starts) == 2


@pytest.mark.parametrize("why", ["cut_in", "model_apart", "lead_moves", "radar_gone", "pedal"])
def test_ends_in_that_frame(why):
  """Creeping from 6.2 m, at 3.0 s: a nearer car (4.0 m, another number) / the model lead 2 m off / the lead leaves at 1 m/s /
  the radar and the model lose the lead / the gas pedal: the creep ends in that frame; but the pedal, to the stopping side and
  never towards the set speed (the plan at most what it was, the stop on until we stand). KOVA kova_startsoftb_1228: the lead
  leaving ends it in the frame its place moved over 0.5 m (at 1 m/s 0.5 s later), not in that frame."""
  t_x = 3.0

  def lead(t):
    if why == "cut_in" and t >= t_x:
      return {"track": 7002, "x": 5.0, "v": 0.0}  # nearer than the lead (6.2 m from where we stood), another number
    if why == "lead_moves" and t >= t_x:
      return {"track": 7001, "x": 6.2 + 1.0 * (t - t_x), "v": 1.0}
    if why == "radar_gone" and t >= t_x:
      return None
    return {"track": 7001, "x": 6.2, "v": 0.0}

  def sees(t, d):
    return None if (why == "radar_gone" and t >= t_x) else 0.9

  def event(t, sm):
    if why == "model_apart" and t >= t_x:
      model_lead(sm["modelV2"], d=sm["radarState"].leadOne.dRel + sc.RADAR_TO_CAMERA + 2.0, v=0.0, a=0.0, prob=0.9)
    if why == "pedal" and t >= t_x:
      sm["carState"].gasPressed = True
  rows = creep_drive(stand=6.2, lead=lead, model_sees=sees, event=event, seconds=12.0)
  k = int(round(t_x / DT_MDL))
  if why == "lead_moves":
    # KOVA kova_startsoftb_1228 (janpoo 12/28 17:18:28 message 1587021906769481833 '추천대로진행해' = the parent's 16:51 message
    # 1587015275318878382 1. A): the creep after a stand ends 'lead moves' by the same number's place moved over
    # sc.CREEP_LEAD_MOVE_M (0.5 m: at 1 m/s 0.5 s later, a frame either way), no longer in the frame the radar read 1 m/s; from that
    # frame to the stopping side as before. KOVA: 옛 기대 '앞차가 1 m/s 로 떠나면 그 장에 끝' → 새 기대 '같은 번호 앞차 자리가 0.5 m
    # 움직인 장에 끝(약 0.5초 뒤)' — 그 장부터 서는 쪽 단언은 그대로
    k = next(i for i in range(k, len(rows)) if not rows[i]["creep"])
    assert t_x + 0.5 - DT_MDL - 1e-9 <= rows[k]["t"] <= t_x + 0.5 + DT_MDL + 1e-9, (rows[k]["t"], rows[k]["why"])
    assert rows[k]["why"] == "end: lead moves" and rows[k]["end"], (rows[k]["t"], rows[k]["why"])
  assert rows[k - 1]["creep"] and not rows[k]["creep"], [(r["t"], r["why"]) for r in rows[k - 2:k + 2]]
  if why == "pedal":
    assert rows[k]["why"] == "not allowed" and not rows[k]["end"]
    return
  stood = next(i for i in range(k, len(rows)) if rows[i]["v"] == 0.0)
  a_before = rows[k - 1]["a"]
  assert all(r["stop"] for r in rows[k:stood + 1]) and all(r["a"] <= max(a_before, 0.0) + 1e-6 for r in rows[k:stood + 1])
  if why == "radar_gone":  # no lead, the model still says stop: we stay stood (no acceleration towards 60 km/h)
    assert all(r["v"] == 0.0 for r in rows[stood:]) and all(r["stop"] for r in rows[stood:])


def test_the_lead_leaving_while_we_creep_is_followed_off():
  """The lead leaves at 1.2 m/s while we creep (at 3.0 s): the creep ends and we stop; following the lead off takes it from the
  stand (its evidence saw the lead from where we first stood) - no wait for the model."""
  def lead(t):
    return {"track": 7001, "x": 6.2 + (1.2 * (t - 3.0) if t >= 3.0 else 0.0), "v": 1.2 if t >= 3.0 else 0.0}
  rows = creep_drive(stand=6.2, lead=lead, model=GO_PATH, seconds=12.0)
  k = first(rows, lambda r: r["lg"] == FOLLOWING)
  assert k is not None and rows[k]["t"] < 3.0 + 3.0
  assert max(r["v"] for r in rows[k:]) > 1.0


@pytest.mark.parametrize("name,long,radar", [("HYUNDAI_SONATA", True, True), ("TOYOTA_RAV4_TSS2", True, True),
                                             ("TESLA_MODEL_Y", True, True), ("HYUNDAI_IONIQ_9", True, False)])
def test_other_cars_never_run_it(name, long, radar, monkeypatch):
  """Hyundai CAN, another brand, Tesla, a CAN-FD car without a radar: the creep never runs (the same frames as before)."""
  def never(*a, **k):
    raise AssertionError("the creep ran")
  monkeypatch.setattr(sc.StandCreep, "update", never)
  rows = creep_drive(CP=car_params(name, long=long, radar=radar), stand=6.2, seconds=6.0)
  assert not any(r["creep"] for r in rows) and rows[-1]["d"] == pytest.approx(6.2)


def test_the_source_names_the_numbers():
  src = (OP / "kovapilot/longitudinal/stand_creep.py").read_text()
  for text in ("20:38:21", "20:17:07", "가까움 2.0", "보통 2.5"):
    assert text in src
  assert "LEAD_GO_FOLLOW_DEPARTURE_M = 1.5" in (OP / "kovapilot/longitudinal/lead_restart.py").read_text()


# --- 10. A (the parent 12/23 21:28): the 1.5 m door is the former evidence's alone, the same number's keeps 3 m ------------------

@pytest.mark.parametrize("speed", [0.6, 0.8, 0.95])
def test_a_a_lead_under_1_m_s_on_one_number_waits_to_3_m(speed):
  """In our lane on one number, leaving under the former evidence's 1.0 m/s: following on the same number's evidence at 3 m, in the
  frame of the numbers of before (with_base). KOVA: 1.0 m/s 밑 앞차는 같은 번호 증거 3 m — 전과 같은 장."""
  rows = lg.drive(lead=leaving(speed), model=GO_PATH, seconds=12.0)
  base = with_base(lambda: lg.drive(lead=leaving(speed), model=GO_PATH, seconds=12.0))
  k = first(rows, lambda r: r["lg"] == FOLLOWING)
  assert k is not None and k == first(base, lambda r: r["lg"] == FOLLOWING)
  gone = rows[k]["d"] - lg.STAND_D
  assert 3.0 + speed * 0.25 - 1e-6 <= gone <= 3.0 + speed * (0.25 + 2 * DT_MDL)


@pytest.mark.parametrize("speed", [1.0, 1.2, 2.0])
def test_a_a_lead_at_1_m_s_or_more_follows_at_1_5_m(speed):
  """At 1.0 m/s or more (the former evidence): 0.25 s after 1.5 m, as a9e3770fe. KOVA: 1.0 m/s 이상은 1.5 m 그대로."""
  rows = lg.drive(lead=leaving(speed), model=GO_PATH, seconds=10.0)
  k = first(rows, lambda r: r["lg"] == FOLLOWING)
  gone = rows[k]["d"] - lg.STAND_D
  assert 1.5 + speed * 0.25 - 1e-6 <= gone <= 1.5 + speed * (0.25 + 2 * DT_MDL)


@pytest.mark.parametrize("gone_in, frames", [(2.0, 0), (2.1, 1), (2.2, 3)])
def test_a_the_07_58_18_car_coming_in_margin(gone_in, frames):
  """test_leadgob_1223 test_4 (a car in 6.7 m ahead at 1.4 m/s as the scene lead had gone 2.0 m): no following - the former evidence
  (1.0 m/s from 1.80 m) is confirmed one frame later (2.06 m). The same car 0.1 / 0.2 s later (2.1 / 2.2 m): following `frames`
  frames, ending at once on the new number ('2. A'), the brakes let go as long. KOVA: 끼어든 차 여유 1장 — 더 늦게 끼어들면 그만큼 켜졌다 끔."""
  t_in = next(i * DT_MDL for i in range(400) if lg.scene_lead(i * DT_MDL)["x"] - lg.STAND_D >= gone_in)

  def lead(t):
    if t < t_in - 1e-9:
      return lg.scene_lead(t)
    return {"track": 6592, "x": 6.7 + 1.4 * (t - t_in), "v": 1.4, "y": 0.4}
  rows = lg.drive(lead=lead, model=GO_PATH, seconds=12.0)
  on = [i for i, r in enumerate(rows) if r["lg"] == FOLLOWING]
  off = [i for i, r in enumerate(rows) if not r["stop"]]
  assert len(on) == frames and len(off) <= frames
  assert all(r["stop"] for r in rows[on[-1] + 1:]) if on else all(r["stop"] for r in rows)
  old = with_base(lambda: lg.drive(lead=lead, model=GO_PATH, seconds=12.0))  # 3 m: never
  assert FOLLOWING not in states(old) and all(r["stop"] for r in old)
