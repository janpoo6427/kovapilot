"""kova_creepgo_1224 (janpoo 2026-12-24 12:10:33 message 1585494869046984745 'B 로 진행해줘' = the parent's 11:24 plan B): rolling in
to stop under 3 km/h near a standing lead the creep takes over without a stand first (kovapilot/longitudinal/stand_creep.py) and we
stop once at the gap level's target. The scenes are numbers: seconds, metres, m/s, m/s^2.
KOVA: B 새 시험 — 굴러 켬 문 · 잇기(앞 계획 가속에서 계단 0) · 끝 · 닫힌 고리(시속 30 km 에서 서 있는 앞차 뒤로, 단 넷, 차 늦음
1차 0.3·0.5초) · 출발 증거(굴러 다가가 선 뒤 저절로 출발 0, creep_travel_m 은 처음 선 장부터) · 선 뒤 켬은 지금과 장마다 같음.
옛 시험 손 0."""
from itertools import pairwise
from math import exp
from types import SimpleNamespace

import pytest

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.bridges.launch_runtime import LaunchRuntime
from openpilot.kovapilot.longitudinal import stand_creep as sc
from openpilot.kovapilot.longitudinal.gap_scale import GAP_SCALE
from openpilot.kovapilot.longitudinal.launch_profile import LeadGoState
from openpilot.kovapilot.tests import test_jamfix_1223 as jf
from openpilot.kovapilot.tests import test_lead_go_1207 as lg
from openpilot.kovapilot.tests.model_leads import model_lead, no_model_leads
from openpilot.kovapilot.tests.test_camera_runtime import planner_inputs
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner

P = log.LongitudinalPersonality
LEVELS = (P.aggressive, P.standard, P.relaxed, P.moreRelaxed)
FOLLOWING = LeadGoState.following
NORMAL = {level: 6.0 * GAP_SCALE[level] for level in LEVELS}  # the frame's MPC stop distance under 60 km/h (6 m x the level's scale)
V0 = 30.0 / 3.6


# KOVA kova_creepgo4_1224: these scenes pin rolling in under CREEP_SPEED behind a standing lead; the glide (A, from GLIDE_SPEED down)
# now stops for such a lead before that, so they run with it off - the rolling-in path as it was (the glide: test_creepgo4_1224.py).
# KOVA: 장푸님 12/24 18:28:41 글 1585590026404896851 '가로 하자'(2-가) — 옛 굴러 켬 시험은 A 끈 채 그대로 돌림.
@pytest.fixture(autouse=True)
def _glide_off(monkeypatch):
  monkeypatch.setattr(sc, "GLIDE_SPEED", 0.0)


# --- the gates and the cap on StandCreep alone --------------------------------------------------------------------------------------

def fake(d=6.3, *, v_lead=0.0, track=7001, present=True, radar=True, model_off=0.0, prob=0.9, model_stop=False, buttons=0):
  lead = SimpleNamespace(present=present, radar=radar, radarTrackId=track, dRel=d, vLead=v_lead)
  leads = [] if prob is None else [SimpleNamespace(prob=prob, x=[d + sc.RADAR_TO_CAMERA + model_off])]
  return {"radarState": SimpleNamespace(leadOne=lead), "carState": SimpleNamespace(buttonEvents=[object()] * buttons),
          "modelV2": SimpleNamespace(leadsV3=leads, action=SimpleNamespace(shouldStop=model_stop))}


def gate(frames=11, *, v=2.9 / 3.6, a_prev=-1.1, level=P.standard, allowed=True, lead_go=0, restoring=False, standing=False,
         normal=None, cp=None, **kw):
  """`frames` frames (20 Hz) of the same inputs, the lead standing from the first one (0.5 s at the 11th); returns the creep."""
  creep = sc.StandCreep(jf.car_params() if cp is None else cp, DT_MDL)
  normal = NORMAL.get(level, 4.5) if normal is None else normal
  for i in range(frames):
    creep.update(fake(**kw), allowed=allowed, standing=standing, v_ego=v, personality=level, lead_go_state=lead_go,
                 restoring=restoring, a_prev=a_prev, normal_stop_distance=normal, now_ns=lg.T0 + i * lg.DT_NS)
  return creep


@pytest.mark.parametrize("a_prev", [-1.1, -0.45, -1.6])
def test_rolling_in_starts_from_the_last_plan(a_prev):
  """Slowing down (the last plan -1.1 / -0.45 / -1.6) at 2.9 km/h, 6.3 m behind a lead standing 0.5 s the model sees: the creep
  starts without a stand, its cap the last plan (under END_ACCEL too), the MPC stop at the target, no travel yet."""
  creep = gate(a_prev=a_prev)
  assert creep.active and creep.rolled and creep.reason == "start rolling"
  assert creep.cap == a_prev and creep.release
  assert creep.stop_distance == sc.creep_target(P.standard) and creep.creep_travel_m is None


def test_the_model_saying_stop_starts_it_too():
  creep = gate(a_prev=0.0, model_stop=True)
  assert creep.active and creep.rolled and creep.cap == 0.0 and not creep.release


@pytest.mark.parametrize("case,why", [("accelerating", "not standing"), ("far", "not standing"), ("lead 0.4 s", "lead not standing 0.5 s"),
                                      ("model 1.6 m off", "model lead apart"), ("lead go", "lead go"), ("restore", "restore"),
                                      ("button", "button"), ("pedal or off", "not allowed"), ("3 km/h", "speed"),
                                      ("gap level", "gap level"), ("close", "close enough"), ("no radar", "not standing"),
                                      ("lead moving", "lead not standing 0.5 s")])
def test_rolling_in_does_not_start(case, why):
  """Each one door shut: accelerating (+0.2, the model not saying stop), the lead past the MPC stop + 3.0 m (7.6 m), standing 0.4 s,
  the model lead 1.6 m off, kovaLeadGo, the restore, a button, not allowed (a pedal, disengaged), 3.0 km/h, no gap level, at the
  target + 1.0 m, a lead not from the radar, a lead at 0.3 m/s."""
  kw = {"accelerating": {"a_prev": 0.2}, "far": {"d": NORMAL[P.standard] + sc.ROLL_NEAR_M + 0.1}, "lead 0.4 s": {"frames": 9},
        "model 1.6 m off": {"model_off": 1.6}, "lead go": {"lead_go": 2}, "restore": {"restoring": True}, "button": {"buttons": 1},
        "pedal or off": {"allowed": False}, "3 km/h": {"v": 3.0 / 3.6}, "gap level": {"level": None, "normal": 4.5},
        "close": {"d": 2.5 + sc.START_MARGIN_M}, "no radar": {"radar": False}, "lead moving": {"v_lead": 0.3}}[case]
  creep = gate(**kw)
  assert not creep.active and not creep.rolled and creep.reason == why
  assert creep.stop_distance is None and creep.creep_travel_m is None


def test_the_far_door_is_the_mpc_stop_plus_3_m():
  for level in LEVELS:
    assert gate(level=level, d=NORMAL[level] + sc.ROLL_NEAR_M).active
    assert not gate(level=level, d=NORMAL[level] + sc.ROLL_NEAR_M + 0.01).active
  assert (sc.ROLL_NEAR_M, sc.CREEP_RELEASE_JERK) == (3.0, 3.0) and 1.5 <= sc.CREEP_RELEASE_JERK <= 3.0


@pytest.mark.parametrize("name,long,radar", [("HYUNDAI_SONATA", True, True), ("HYUNDAI_IONIQ_9", True, False),
                                             ("HYUNDAI_IONIQ_9", False, True), ("TOYOTA_RAV4_TSS2", True, True), ("TESLA_MODEL_Y", True, True)])
def test_other_cars_never_roll_in(name, long, radar):
  creep = gate(cp=jf.car_params(name, long=long, radar=radar))
  assert not creep.enabled and not creep.active and creep.reason == "off"


@pytest.mark.parametrize("a_prev", [-1.6, -1.1, -0.45])
# KOVA kova_gapstop_1228 (janpoo 12/28 21:27:51 message 1587084666740154371 '1. A', 22:00:09 message 1587092796739948676 'A'): the 4.0 m
# cells 1.0 m farther with the target (5.0 m - at 4.0 m it is now inside the target 3.5 + 1.0 and does not roll in); the id keeps
# the old name (the same cells), 6.3 m as it was. KOVA: 4.0 m 칸 장면 +1.0 m(5.0 m), 칸 이름 그대로
@pytest.mark.parametrize("d0", [6.3, pytest.param(5.0, id="4.0")])
@pytest.mark.parametrize("tau", [0.3, 0.5])
def test_the_cap_rises_without_a_step(a_prev, d0, tau):
  """The creep alone on a simple car (a first order lag `tau` on the cap) from the rolling start to its end: the first cap the last plan;
  under 0 up at most CREEP_RELEASE_JERK x dt a frame, over 0 at most CREEP_JERK x dt, at most CREEP_ACCEL; down at most END_JERK x
  dt and never under itself while under END_ACCEL (no step either way)."""
  creep = gate(a_prev=a_prev, d=d0)
  assert creep.active and creep.cap == a_prev
  v, d, a = 2.9 / 3.6, d0, a_prev
  caps = [creep.cap]
  alpha = 1.0 - exp(-DT_MDL / tau)
  for i in range(11, 11 + 400):
    a += alpha * (creep.cap - a)
    v = max(0.0, v + a * DT_MDL)
    d -= v * DT_MDL
    creep.update(fake(d=d), allowed=True, standing=v < 0.01, v_ego=v, personality=P.standard, lead_go_state=0, restoring=False,
                 a_prev=caps[-1], normal_stop_distance=NORMAL[P.standard], now_ns=lg.T0 + i * lg.DT_NS)
    if not creep.active or not creep.rolled:
      break  # its end (or the creep after a stand that follows 'stood again')
    caps.append(creep.cap)
  assert len(caps) > 5
  for c0, c1 in pairwise(caps):
    up = c1 - c0
    assert up <= (sc.CREEP_RELEASE_JERK if c0 < 0.0 else sc.CREEP_JERK) * DT_MDL + 1e-9, (c0, c1)
    assert c1 <= sc.CREEP_ACCEL + 1e-12
    assert up >= -sc.END_JERK * DT_MDL - 1e-9, (c0, c1)
    if c0 < sc.END_ACCEL:
      assert up >= -1e-12, (c0, c1)


# --- closed loop: from 30 km/h towards a standing lead --------------------------------------------------------------------------------

def stop_drive(level=P.standard, *, cp=None, tau=0.3, v0=V0, decel=1.1, d_model=5.7, seconds=26.0, lead=None, model_sees=None,
               model_go=None, event=None, hold_s=1.0, radar_bias_s=0.0, model_stop_v=0.3):
  """Closed loop, 20 Hz: the planner with LaunchRuntime on a Hyundai CAN-FD car with a radar (jf.car_params), from v0 towards a radar
  lead (track 7001) standing d_model + v0^2 / (2 decel) ahead. lead(t) -> dict(track, x from where we started, v[, y, radar]) or None,
  model_sees(t, d) -> the model lead's prob (None: none). The model: -v^2 / (2 (d - d_model)) to stop d_model behind the lead, its
  stop under model_stop_v within d_model + 1.5 m, its path 10 s ahead slow; model_go(t) True: (stop, 0.02, 6.2 m/s), the path going.
  The car: a first order lag `tau` on the plan (a stop at least -0.5 rolling, at most 0 standing), off a stand only `hold_s` after the
  plan asks over 0 with the stop off (the car's own: log 0000085a 10:22:17.45 -> 18.62, 1.17 s). radar_bias_s: the radar's vLead off
  by aEgo x this (log 0000085a 10:22:15: -0.22 to -0.33 m/s while slowing at -1.1). Rows per frame."""
  cp = jf.car_params() if cp is None else cp
  planner, runtime = LongitudinalPlanner(cp), LaunchRuntime(cp)
  planner.v_desired_filter.x = v0
  d0 = d_model + v0 ** 2 / (2.0 * decel)
  lead = (lambda t: {"track": 7001, "x": d0, "v": 0.0}) if lead is None else lead
  model_sees = (lambda t, d: 0.9) if model_sees is None else model_sees
  sm = lg.Inputs(planner_inputs(vEgo=v0, vCruise=40.0, standstill=False, gearShifter="drive"))
  sm["carControl"].enabled = True
  sm["selfdriveState"].active = True
  sm["carState"].cruiseState.enabled = True
  sm["carControl"].cruiseControl.cancel = True
  sm.valid = dict.fromkeys(sm, True)
  sm.alive = dict.fromkeys(sm, True)
  sm.logMonoTime = {}
  v, x, a_car, go_for = v0, 0.0, 0.0, 0.0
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
    if ld is not None and radar_bias_s:
      sm["radarState"].leadOne.vLead = sm["radarState"].leadOne.vLeadK = ld["v"] + a_car * radar_bias_s
    d = None if ld is None else ld["x"] - x
    if model_go is not None and model_go(t):
      lg.set_model(sm, True, 0.02, 6.2, v=v)
    else:
      # down to stop d_model behind the lead, at most 0.4 + 0.9 v under 3 m/s (log 0000085a 10:22:15.7-16.6: -1.09 at 0.82 m/s, -0.45
      # at 0.13 m/s; 10:22:23.3 back after the creep at 0.45 m/s: -0.64)
      a_m = -v * v / (2.0 * max(d - d_model, 0.05)) if d is not None else 0.3
      a_m = max(a_m, -(0.4 + 0.9 * v)) if v < 3.0 else a_m
      lg.set_model(sm, v < model_stop_v and d is not None and d < d_model + 1.5, max(-3.0, min(0.5, a_m)), min(2.0, v), v=v)
    prob = None if ld is None or ld.get("y", 0.0) != 0.0 else model_sees(t, d)
    if prob is not None:
      model_lead(sm["modelV2"], d=d + sc.RADAR_TO_CAMERA, v=ld["v"], a=0.0, prob=prob)
    else:
      no_model_leads(sm["modelV2"])
    if event is not None:
      event(t, sm)
    runtime.select(level)
    planner.update(sm, launch=runtime, now_ns=now)
    a, stop = float(planner.output_a_target), bool(planner.output_should_stop)
    creep, prof = planner.kova_stand_creep, runtime.profile
    dep = any(e.confirmed for e in (prof.departure, prof.lead_go_departure, prof.lead_go_follow_departure, prof.lead_go_same_departure,
                                    prof.lead_go_alert_departure))
    rows.append({"t": round(t, 3), "v": v, "acar": a_car, "d": d, "a": a, "stop": stop, "lg": planner.kova_lead_go, "creep": creep.active,
                 "end": creep.ending, "why": creep.reason, "rolled": getattr(creep, "rolled", False), "cap": creep.cap,
                 "travel": creep.creep_travel_m,
                 "fcw": planner.fcw, "dep": dep, "x": x})
    cmd = (min(a, -0.5) if v > 0.0 else min(a, 0.0)) if stop else a
    if v <= 0.0:
      go_for = go_for + DT_MDL if (cmd > 0.0 and not stop) else 0.0
      if go_for < hold_s - 1e-9:
        cmd = min(cmd, 0.0)
    a_car += alpha * (cmd - a_car)
    if v <= 0.0 and a_car < 0.0:
      a_car = 0.0
    v = max(0.0, v + a_car * DT_MDL)
    if v == 0.0:
      a_car = max(a_car, 0.0) if cmd > 0.0 else 0.0
    x += v * DT_MDL
  return rows


def summary(rows):
  """Full stops, the rolling start, the speed low after it until its end, the last distance, the closest, the largest output change
  a frame from 1 s before the start to the last stop, seconds from the start to the last stop."""
  stands = [i for i in range(1, len(rows)) if rows[i]["v"] == 0.0 and rows[i - 1]["v"] > 0.0]
  roll = next((i for i, r in enumerate(rows) if r["why"] == "start rolling"), None)
  slow = next((i for i, r in enumerate(rows) if r["v"] < sc.CREEP_SPEED), None)
  end = None if roll is None else next((i for i in range(roll, len(rows)) if not rows[i]["creep"]), len(rows))
  last = stands[-1] if stands else len(rows) - 1
  k0 = max(1, (roll if roll is not None else last) - 20)
  return {"stops": len(stands), "roll_t": None if roll is None else rows[roll]["t"], "roll_v": None if roll is None else rows[roll]["v"],
          "roll_a": None if roll is None else rows[roll]["cap"], "roll_d": None if roll is None else rows[roll]["d"],
          "v_low": None if roll is None else min(r["v"] for r in rows[roll:end]), "end_why": None if end is None or end >= len(rows) else rows[end]["why"],
          "final": rows[-1]["d"], "closest": min(r["d"] for r in rows if r["d"] is not None),
          "da": max(abs(rows[i]["a"] - rows[i - 1]["a"]) for i in range(k0, last + 1)),
          "secs": None if roll is None or not stands else rows[last]["t"] - rows[roll]["t"],
          "secs3": None if slow is None or not stands else rows[last]["t"] - rows[slow]["t"],
          "first_stop_d": rows[stands[0]]["d"] if stands else None,
          "stood_before": sum(DT_MDL for r in rows[:last] if r["v"] == 0.0), "fcw": any(r["fcw"] for r in rows),
          "stop_while_rolling": None if roll is None else sum(1 for r in rows[roll:end] if r["stop"])}


@pytest.mark.parametrize("tau", [0.3, 0.5])
@pytest.mark.parametrize("level", LEVELS)
def test_closed_loop_one_stop_at_the_target(level, tau):
  """From 30 km/h behind a lead standing all along: rolling in under 3 km/h, one full stop only, at the target +-0.3 and never closer
  than the target - 0.3, no stop request and no FCW while it rolls, at most +0.3."""
  target = sc.creep_target(level)
  s = summary(rows := stop_drive(level, tau=tau))
  assert s["roll_t"] is not None and s["roll_v"] < sc.CREEP_SPEED and s["stops"] == 1, s
  assert abs(s["final"] - target) <= 0.3 and s["closest"] >= target - 0.3, s
  assert s["stop_while_rolling"] == 0 and not s["fcw"] and s["stood_before"] == 0.0, s
  k = next(i for i, r in enumerate(rows) if r["why"] == "start rolling")
  assert max(r["a"] for r in rows[k:]) <= sc.CREEP_ACCEL + 1e-6


def rolled_start(level=P.standard, tau=0.3):
  return next(i for i, r in enumerate(stop_drive(level, tau=tau)) if r["why"] == "start rolling")


@pytest.mark.parametrize("why", ["lead_moves", "another_track", "radar_gone", "model_apart", "cut_in", "pedal", "button"])
def test_rolled_creep_ends_in_that_frame(why):
  """0.5 s into the rolled creep: the lead leaves at 1 m/s / renumbered / the radar and the model lose it / the model lead 2 m off /
  a nearer car 3.0 m ahead / the gas pedal / a button: the creep ends in that frame; but the pedal and the button, to the stopping side
  with the stop on until we stand, the plan never over what it was (and 0), never towards the set speed."""
  k = rolled_start() + 10
  t_x = k * DT_MDL - 1e-9
  d0 = 5.7 + V0 ** 2 / (2.0 * 1.1)
  x_k = stop_drive(seconds=k * DT_MDL + DT_MDL)[k]["x"]

  def lead(t):
    if t >= t_x and why == "lead_moves":
      return {"track": 7001, "x": d0 + 1.0 * (t - t_x), "v": 1.0}
    if t >= t_x and why == "another_track":
      return {"track": 7009, "x": d0, "v": 0.0}
    if t >= t_x and why == "cut_in":
      return {"track": 7010, "x": x_k + 3.0, "v": 0.0}  # a nearer car 3.0 m ahead, another number
    return {"track": 7001, "x": d0, "v": 0.0}

  def event(t, sm):
    if t < t_x:
      return
    if why == "radar_gone":  # the radar and the model lose the lead (it still stands there, the model still says stop)
      radar_gone(sm)
    elif why == "model_apart":
      model_lead(sm["modelV2"], d=sm["radarState"].leadOne.dRel + sc.RADAR_TO_CAMERA + 2.0, v=0.0, a=0.0, prob=0.9)
    elif why == "pedal":
      sm["carState"].gasPressed = True
    elif why == "button":
      sm["carState"].buttonEvents = [{"type": "decelCruise", "pressed": True}]
  rows = stop_drive(lead=lead, event=event, seconds=20.0)
  assert rows[k - 1]["creep"] and rows[k - 1]["rolled"] and not rows[k]["creep"], [(r["t"], r["why"]) for r in rows[k - 2:k + 2]]
  if why == "pedal":
    assert rows[k]["why"] == "not allowed" and not rows[k]["end"]
    return
  if why == "button":
    assert rows[k]["why"] == "end: button" and not rows[k]["end"]
    return
  stood = next(i for i in range(k, len(rows)) if rows[i]["v"] == 0.0)
  a_before = rows[k - 1]["a"]
  assert rows[k]["end"] and all(r["stop"] for r in rows[k:stood + 1]), [(r["t"], r["stop"], r["why"]) for r in rows[k:stood + 1]]
  assert all(r["a"] <= max(a_before, 0.0) + 1e-6 for r in rows[k:stood + 1])
  ramp = [r["a"] for r in rows[k:stood + 1]]
  assert min(ramp) >= -3.5


def test_the_lead_moving_on_while_we_roll_in_stops_us_short_not_closer():
  """The lead moves on 1.0 m/s for 1 s and stands again while we roll in: the creep ends, we stand (the end ramp) no closer than the
  target - 0.3 to it."""
  k = rolled_start() + 10
  t_x = k * DT_MDL - 1e-9
  d0 = 5.7 + V0 ** 2 / (2.0 * 1.1)

  def lead(t):
    gone = min(max(t - t_x, 0.0), 1.0)
    return {"track": 7001, "x": d0 + gone, "v": 1.0 if t_x <= t < t_x + 1.0 else 0.0}
  rows = stop_drive(lead=lead, seconds=26.0)
  assert any(r["why"] == "end: lead moves" for r in rows)
  assert min(r["d"] for r in rows) >= sc.creep_target(P.standard) - 0.3


def test_an_aside_lead_never_rolls_in():
  """The radar lead 4 m aside standing (the model sees none in the lane, log 0000085a 10:25:52): no creep, the model's stop as before."""
  d0 = 5.7 + V0 ** 2 / (2.0 * 1.1)
  rows = stop_drive(lead=lambda t: {"track": 7001, "x": d0, "v": 0.0, "y": -4.0})
  assert not any(r["creep"] or r["rolled"] for r in rows)
  assert rows[-1]["v"] == 0.0 and rows[-1]["d"] > 4.0


@pytest.mark.parametrize("level", LEVELS)
def test_a_lagging_radar_speed_rolls_in_late_and_stays_safe(level):
  """The radar's vLead off by aEgo x 0.25 s (log 0000085a 10:22:15: -0.22 to -0.33 m/s while slowing at -1.1): the lead counts as
  standing only once we slow less, the creep rolls in late or after the stand (as before); never closer than the target - 0.3, no FCW,
  at most +0.3 after it."""
  target = sc.creep_target(level)
  s = summary(rows := stop_drive(level, tau=0.3, radar_bias_s=0.25))
  assert s["closest"] >= target - 0.3 and abs(s["final"] - target) <= 0.3 and not s["fcw"], s
  # KOVA kova_creepgo2_1224 (janpoo 12/24 13:37:57 '1.B'): our deceleration's share out, it rolls in at 2.5-3 km/h. KOVA: 늦음 몫 빼고 2.5~3 km 에서 굴러 켬
  assert s["roll_t"] is not None and 2.5 / 3.6 <= s["roll_v"] < sc.CREEP_SPEED, s
  k = next(i for i, r in enumerate(rows) if r["creep"])
  assert max(r["a"] for r in rows[k:]) <= sc.CREEP_ACCEL + 1e-6


def radar_gone(sm):
  ld = sm["radarState"].leadOne
  ld.present, ld.radarTrackId = False, -1
  no_model_leads(sm["modelV2"])


def test_a_radar_dropout_of_0_5_s_ends_it_and_we_stand():
  """The radar and the model lose the standing lead for 0.5 s while we roll in: the creep ends in that frame, the end ramp stands us
  no closer than the target - 0.3."""
  k = rolled_start() + 10
  t_x = k * DT_MDL - 1e-9
  rows = stop_drive(event=lambda t, sm: radar_gone(sm) if t_x <= t < t_x + 0.5 else None, seconds=26.0)
  assert rows[k - 1]["creep"] and rows[k]["why"] == "end: radar lead gone" and rows[k]["end"]
  assert min(r["d"] for r in rows if r["d"] is not None) >= sc.creep_target(P.standard) - 0.3


# --- the lead-go evidences after a rolled stop ----------------------------------------------------------------------------------------

def test_after_rolling_in_a_standing_lead_never_starts_us():
  """Rolled in and standing 30 s behind the lead that never moves: no following, no alert, no evidence of a departure, we stay."""
  rows = stop_drive(seconds=48.0)
  k = next(i for i in range(1, len(rows)) if rows[i]["v"] == 0.0 and rows[i - 1]["v"] > 0.0)
  assert rows[-1]["t"] - rows[k]["t"] >= 30.0
  assert all(r["lg"] == 0 for r in rows) and not any(r["dep"] for r in rows)
  assert all(r["v"] == 0.0 for r in rows[k:])


def test_creep_travel_counts_from_the_first_stand():
  """Rolled in: no creep_travel_m before we first stand nor in that frame (a stop anew for the launch state), then our travel since."""
  rows = stop_drive(seconds=30.0)
  roll = next(i for i, r in enumerate(rows) if r["why"] == "start rolling")
  k = next(i for i in range(roll, len(rows)) if rows[i]["v"] < 0.01)  # the planner's standing (carState.standstill)
  assert all(r["travel"] is None for r in rows[:k])
  assert rows[k]["travel"] is None and rows[roll]["d"] - rows[k]["d"] > 2.0
  for r in rows[k + 1:]:
    assert r["travel"] == pytest.approx(r["x"] - rows[k]["x"], abs=0.02)


@pytest.mark.parametrize("speed", [1.2, 2.0])
def test_after_rolling_in_the_lead_leaving_is_followed_off(speed):
  """Rolled in and standing, the lead leaves at `speed` 5 s later, the model path going from then: following on 0.25 s after it went
  1.5 m from where it stood (as after a stand, test_jamfix_1223); before it, nothing."""
  first = summary(stop_drive(seconds=26.0))
  t_dep = first["roll_t"] + first["secs"] + 5.0
  d0 = 5.7 + V0 ** 2 / (2.0 * 1.1)

  def lead(t):
    return {"track": 7001, "x": d0 + max(0.0, t - t_dep) * speed, "v": speed if t >= t_dep else 0.0}
  rows = stop_drive(lead=lead, model_go=lambda t: t >= t_dep, seconds=t_dep + 6.0)
  k = next(i for i, r in enumerate(rows) if r["lg"] == FOLLOWING)
  gone = (rows[k]["t"] - t_dep) * speed
  assert 1.5 + speed * 0.25 - 1e-6 <= gone <= 1.5 + speed * (0.25 + 2 * DT_MDL), (rows[k]["t"], t_dep)
  assert all(r["lg"] == 0 for r in rows[:k]) and all(r["v"] == 0.0 for r in rows if first["roll_t"] + first["secs"] + 0.1 < r["t"] < t_dep)


# --- the creep after a stand: as before ----------------------------------------------------------------------------------------------

@pytest.mark.parametrize("level", LEVELS)
@pytest.mark.parametrize("stand", [6.2, "mpc"])
def test_the_stand_creep_is_as_before(level, stand, monkeypatch):
  """Standing 6.2 m or the level's MPC stop behind a standing lead (test_jamfix_1223 creep_drive): every frame the same with the rolling
  door shut (the code of before on this path)."""
  d0 = 6.0 * GAP_SCALE[level] if stand == "mpc" else stand
  new = jf.creep_drive(level, stand=d0)
  monkeypatch.setattr(sc.StandCreep, "_rolling_in", staticmethod(lambda *a, **k: False))
  old = jf.creep_drive(level, stand=d0)
  assert new == old
  assert not any(r["why"] == "start rolling" for r in new)
