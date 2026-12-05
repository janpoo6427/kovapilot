"""Launch from a standstill by driving personality (janpoo 2026-11-30): kovapilot/longitudinal/launch_profile.py with the
table in kovapilot/config/personality_weights.py, one state for every departure (with or without a lead; it took over
the former lead restart response), wired after the planner candidates' minimum."""
import random

import numpy as np
import pytest
from opendbc.car.interfaces import ACCEL_MAX
from opendbc.car.structs import car

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.bridges.launch_runtime import LaunchRuntime
from openpilot.kovapilot.config.personality_weights import LAUNCH_PROFILE
from openpilot.kovapilot.longitudinal.launch_profile import (GO_FORGET_NS, RELEASE_SPEED_BP, LaunchPhase, LaunchProfile, LaunchReaction,
                                                             TurnReaction)
from openpilot.kovapilot.longitudinal.lead_restart import DEPARTURE_CONFIRM_NS, LeadObservation
from openpilot.kovapilot.tests.test_camera_runtime import planner_inputs
from openpilot.kovapilot.tests.test_personality_cruise_accel import as_before
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner

P = log.LongitudinalPersonality
LEVELS = (P.aggressive, P.standard, P.relaxed, P.moreRelaxed)
DT_NS = int(DT_MDL * 1e9)


def step(profile, i, *, target=1.0, standing=True, v=0.0, should_stop=False, prev=0.0, lead=None, allowed=True):
  return profile.constrain(lead, allowed=allowed, standing=standing, v_ego=v, should_stop=should_stop,
                           target_accel=target, previous_accel=prev, now_ns=1_000_000_000 + i * DT_NS, dt=DT_MDL)


def held_frames(profile, start=0, target=1.0):
  i = start
  while step(profile, i, target=target) == (0.0, True):
    i += 1
  return i - start


def test_table_is_the_approved_one():
  # kova_launchaccel_1205 / kova_launchaccelpush_1205 (janpoo 2026-12-05 16:14 '1. A 2. A', 17:00 '1.B 2.B 3.A'): levels 2-4
  # launch faster; leaving a turn keeps the values of before (the `turn` part)
  assert LAUNCH_PROFILE == {
    P.aggressive: LaunchReaction(0, None, None, None, 2.0, TurnReaction(None, 2.0)),
    P.standard: LaunchReaction(0, None, None, 2.0, 1.8, TurnReaction(1.6, 1.6)),
    P.relaxed: LaunchReaction(200_000_000, 200_000_000, 0.5, 1.3, 1.4, TurnReaction(1.0, 1.2)),
    P.moreRelaxed: LaunchReaction(450_000_000, 500_000_000, 0.4, 0.8, 1.1, TurnReaction(0.6, 0.9)),
  }
  assert LAUNCH_PROFILE[P.aggressive].accel_cap == ACCEL_MAX
  assert RELEASE_SPEED_BP == pytest.approx((20 / 3.6, 40 / 3.6))


@pytest.mark.parametrize("level,frames", [(P.aggressive, 0), (P.standard, 0), (P.relaxed, 4), (P.moreRelaxed, 9)])
def test_start_hold_by_level(level, frames):
  profile = LaunchProfile(LAUNCH_PROFILE[level])
  step(profile, 0, target=-0.3, should_stop=True)  # stopped, planner still stops
  assert held_frames(profile, 1) == frames
  # the hold keeps the stop request and never asks for acceleration (no roll back)
  assert profile.phase == LaunchPhase.ramp


@pytest.mark.parametrize("level", (P.relaxed, P.moreRelaxed))
def test_creep_cap_until_the_car_moves(level):
  r = LAUNCH_PROFILE[level]
  profile = LaunchProfile(r)
  i, prev = held_frames(profile) + 1, 0.0
  outs = []
  stops = []
  for _ in range(40):  # still standing: rises at the jerk limit up to the creep cap only
    prev, stop = step(profile, i, target=1.5, prev=prev)
    outs.append(prev)
    stops.append(stop)
    i += 1
  assert not stop and max(outs) == pytest.approx(r.creep_accel)
  # the stop request stays until the rise reaches the creep cap: the brakes go only with the creep acceleration
  assert stops == [a < r.creep_accel for a in outs] and stops[0]
  assert np.diff([0.0] + outs).max() <= r.jerk * DT_MDL + 1e-9
  prev, _ = step(profile, i, target=1.5, standing=False, v=0.5, prev=prev)  # moving: above the creep cap
  assert prev == pytest.approx(r.creep_accel + r.jerk * DT_MDL)


@pytest.mark.parametrize("level", (P.relaxed, P.moreRelaxed))
def test_standstill_flicker_while_starting_is_not_a_new_launch(level):
  r = LAUNCH_PROFILE[level]
  profile = LaunchProfile(r)
  i, prev = held_frames(profile) + 1, 0.0
  for k in range(30):  # the wheels start to turn: standstill flickers below MOVED_SPEED
    flick = k % 3 == 1
    prev, stop = step(profile, i + k, target=1.5, standing=not flick, v=0.05 if flick else 0.0, prev=prev)
    assert prev > 0.0 and prev <= r.creep_accel + 1e-9  # never held again, still the creep cap
  assert profile.phase == LaunchPhase.ramp and not profile.moved


@pytest.mark.parametrize("level", LEVELS)
def test_jerk_and_cap_by_level(level):
  r = LAUNCH_PROFILE[level]
  profile = LaunchProfile(r)
  i = held_frames(profile)
  prev, outs, v = 0.0, [], 0.0
  for _ in range(100):
    prev, _ = step(profile, i, target=2.0, standing=v == 0.0, v=v, prev=prev)
    outs.append(prev)
    v, i = 0.5, i + 1  # moving below 20 km/h
  if r.jerk is None:
    assert outs[0] == 2.0
  else:
    assert np.diff([0.0] + outs).max() <= r.jerk * DT_MDL + 1e-9
  assert max(outs) == pytest.approx(r.accel_cap)


@pytest.mark.parametrize("level", (P.standard, P.relaxed, P.moreRelaxed))
def test_cap_opens_from_20_to_40_kph(level):
  r = LAUNCH_PROFILE[level]
  profile = LaunchProfile(r)
  i = held_frames(profile)
  step(profile, i, target=0.1, standing=False, v=0.5)
  caps = {}
  for kph in (10, 20, 30, 39.9):
    i += 1
    caps[kph] = step(profile, i, target=2.0, standing=False, v=kph / 3.6, prev=2.0)[0]
  assert caps[10] == caps[20] == pytest.approx(r.accel_cap)
  assert caps[30] == pytest.approx((r.accel_cap + ACCEL_MAX) / 2)
  assert r.accel_cap < caps[39.9] < ACCEL_MAX
  # done at 40 km/h: nothing limited any more, again only after the next standstill
  assert step(profile, i + 1, target=2.0, standing=False, v=40 / 3.6, prev=0.0) == (2.0, False)
  assert profile.phase == LaunchPhase.idle
  assert step(profile, i + 2, target=2.0, standing=False, v=30 / 3.6, prev=0.0) == (2.0, False)
  assert step(profile, i + 3, target=1.0, standing=True)[0] <= max(r.creep_accel or 1.0, 0.0)


@pytest.mark.parametrize("level", LEVELS)
def test_only_lowers_and_never_clears_a_stop(level):
  rng = random.Random(level)
  profile = LaunchProfile(LAUNCH_PROFILE[level])
  prev, v = 0.0, 0.0
  for i in range(3000):
    target = rng.uniform(-3.5, 2.5)
    should_stop = rng.random() < 0.2
    if rng.random() < 0.05:
      v = rng.choice((0.0, 0.0, 1.0, 5.0, 8.0, 12.0))
    out, stop = step(profile, i, target=target, standing=v == 0.0, v=v, should_stop=should_stop, prev=prev,
                     allowed=rng.random() > 0.02)
    assert out <= target
    assert stop or not should_stop
    if should_stop:  # stops stay stops
      assert stop and out <= target
    elif target <= 0.0:  # braking passes unchanged
      assert out == target
    prev = out


@pytest.mark.parametrize("level", (P.relaxed, P.moreRelaxed))
def test_short_dip_does_not_restart_the_hold(level):
  frames = LAUNCH_PROFILE[level].start_hold_ns // DT_NS
  profile = LaunchProfile(LAUNCH_PROFILE[level])
  assert step(profile, 0) == (0.0, True)  # wants to move: the hold starts
  for i in range(1, 4):  # radar noise: the target dips under 0 for 0.15 s
    assert step(profile, i, target=-0.05) == (-0.05, False)  # the planner's own decision passes
  assert held_frames(profile, 4) == frames - 4  # the hold still ends on time
  # a dip of GO_FORGET_NS starts it over
  profile = LaunchProfile(LAUNCH_PROFILE[level])
  step(profile, 0)
  for i in range(1, 2 + GO_FORGET_NS // DT_NS):
    step(profile, i, target=-0.05)
  start = 2 + GO_FORGET_NS // DT_NS
  assert held_frames(profile, start) == frames


@pytest.mark.parametrize("level", LEVELS)
def test_braking_and_stop_win_after_release(level):
  profile = LaunchProfile(LAUNCH_PROFILE[level])
  i = held_frames(profile)
  step(profile, i, target=0.5, standing=False, v=1.0)
  assert step(profile, i + 1, target=-1.2, standing=False, v=1.0, prev=0.3) == (-1.2, False)
  assert step(profile, i + 2, target=-0.4, standing=False, v=0.2, should_stop=True, prev=-1.2) == (-0.4, True)
  # stopped again: a new launch with its hold
  step(profile, i + 3, target=-0.4, should_stop=True)
  assert held_frames(profile, i + 4) == LAUNCH_PROFILE[level].start_hold_ns // DT_NS


@pytest.mark.parametrize("level", LEVELS)
def test_driver_and_disengage_end_it_at_once(level):
  profile = LaunchProfile(LAUNCH_PROFILE[level])
  step(profile, 0)
  assert step(profile, 1, target=1.7, allowed=False) == (1.7, False)  # gas, brake, gear, disengaged: as the planner says
  assert profile.phase == LaunchPhase.idle
  assert step(profile, 2, target=1.7, standing=False, v=2.0) == (1.7, False)  # moving off without a launch: untouched


def lead_at(t_s, d, v, track=3):
  return LeadObservation(track, d, v, 1_000_000_000 + int(round(t_s / DT_MDL)) * DT_NS)


@pytest.mark.parametrize("level", (P.relaxed, P.moreRelaxed))
def test_stopped_lead_departure_then_lead_hold(level):
  r = LAUNCH_PROFILE[level]
  profile = LaunchProfile(r)
  out = []
  for i in range(140):
    t = i * DT_MDL
    leaves = 2.0  # the lead stands 2 s, then drives away at 2 m/s
    d, v = (6.0, 0.0) if t < leaves else (6.0 + 2.0 * (t - leaves), 2.0)
    go = t >= 1.0  # the planner wants to move from 1 s (it would not with the lead standing, this checks the hold)
    out.append(step(profile, i, target=0.8 if go else -0.2, should_stop=not go, lead=lead_at(t, d, v)))
  first_moving = next(i for i in range(140) if 2.0 * (i * DT_MDL - 2.0) >= 0.8)
  confirmed = first_moving + DEPARTURE_CONFIRM_NS // DT_NS
  release = confirmed + r.lead_hold_ns // DT_NS + (r.lead_hold_ns % DT_NS > 0)
  assert all(stop and accel <= 0.0 for accel, stop in out[:release])  # stop request kept: no roll back
  assert all(o == (0.0, True) for o in out[20:release])
  assert out[release][0] == pytest.approx(r.jerk * DT_MDL) and out[release][1]  # rising, stop kept under 0.1 m/s^2


@pytest.mark.parametrize("level", LEVELS)
def test_lost_or_replaced_lead_keeps_the_hold(level):
  profile = LaunchProfile(LAUNCH_PROFILE[level])
  waits = LAUNCH_PROFILE[level].lead_hold_ns is not None
  for i in range(12):
    step(profile, i, target=-0.2, should_stop=True, lead=lead_at(i * DT_MDL, 6.0, 0.0))
  outs = [step(profile, 12 + k, target=0.8, lead=lead) for k, lead in enumerate(
    [None] * 20 + [lead_at((32 + k) * DT_MDL, 9.0 + k * 0.1, 2.0, track=4) for k in range(20)])]
  if waits:
    assert all(o == (0.0, True) for o in outs)
  else:  # aggressive and standard never waited on the lead (as before)
    assert outs[-1][0] > 0.0


# --- in the planner -------------------------------------------------------------------------------------------------

class Inputs(dict):
  def all_checks(self, services=None):
    return True


def planner_drive(level, *, launch=True, pcm=False, lead=None, seconds=12.0, model_accel=2.0, change=None):
  """Closed loop: the planner output becomes the car's acceleration after 0.2 s; returns per frame (t, v, a, stop, d)."""
  cp = car.CarParams.new_message(openpilotLongitudinalControl=True, pcmCruise=pcm, longitudinalActuatorDelay=0.2)
  planner = LongitudinalPlanner(cp)
  runtime = LaunchRuntime() if launch else None
  sm = Inputs(planner_inputs(vEgo=0.0, vCruise=60.0, standstill=True, gearShifter="drive"))
  sm["carControl"].enabled = True
  sm["selfdriveState"].active = True
  # carControl as controlsd makes it (controlsd.py: cancel = cruiseState.enabled and (not enabled or not pcmCruise)):
  # without PCM cruise the cancel flag is on while engaged (log 7b5); before 11/30 21:57 these drives left it off
  sm["carState"].cruiseState.enabled = True
  sm["carControl"].cruiseControl.cancel = not pcm
  sm.valid = dict.fromkeys(sm, True)
  sm.alive = dict.fromkeys(sm, True)
  sm.logMonoTime = {}
  v = x = 0.0
  pipe = [0.0] * 4
  rows = []
  for i in range(int(seconds / DT_MDL)):
    t = i * DT_MDL
    now = 1_000_000_000 + i * DT_NS
    sm.logMonoTime.update(dict.fromkeys(sm, now))
    personality = change[1] if change is not None and t >= change[0] else level
    sm["selfdriveState"].personality = personality
    cs = sm["carState"]
    cs.vEgo, cs.aEgo, cs.standstill = v, pipe[-1], v < 0.01
    sm["modelV2"].action.desiredAcceleration = model_accel
    d = None
    if lead is not None:
      d, vl = lead(t)
      d -= x
      ld = sm["radarState"].leadOne
      ld.present = ld.radar = True
      ld.radarTrackId, ld.modelProb, ld.yRel = 1, 0.9, 0.0
      ld.dRel, ld.vLead, ld.vLeadK, ld.vRel, ld.aLeadTau = d, vl, vl, vl - v, 1.5
    if runtime is not None:
      runtime.select(personality)
    planner.update(sm, launch=runtime, now_ns=now)
    a, stop = float(planner.output_a_target), bool(planner.output_should_stop)
    if stop:
      a = min(a, -0.5)
    pipe = [a] + pipe[:-1]
    v = max(0.0, v + pipe[-1] * DT_MDL)
    x += v * DT_MDL
    rows.append((t, v, a, stop, d))
  return rows


def first_time(rows, speed):
  return next(t for t, v, *_ in rows if v >= speed)


def test_planner_level_1_launches_exactly_as_before():
  for lead in (None, lambda t: (6.0 + max(0.0, t - 2.0) ** 2 * 0.75, max(0.0, t - 2.0) * 1.5)):
    assert planner_drive(P.aggressive, lead=lead) == planner_drive(P.aggressive, launch=False, lead=lead)


def test_planner_no_lead_launch_by_level(monkeypatch):
  runs = {level: planner_drive(level) for level in LEVELS}
  # kova_personaccel_1204: the level 4 cruise candidate itself now stops at 0.9 up to 40 km/h, so 'before' is the planner
  # without the launch and with the cruise limits of before (as_before)
  with as_before(monkeypatch):
    old = planner_drive(P.moreRelaxed, launch=False)
  for level, rows in runs.items():
    peak = max(a for t, v, a, *_ in rows if v < 20 / 3.6)
    assert peak <= LAUNCH_PROFILE[level].accel_cap + 1e-6
  times = [first_time(runs[level], 10 / 3.6) for level in LEVELS]
  assert times == sorted(times) and times[0] < times[-1]
  assert first_time(old, 10 / 3.6) == times[0]  # before: every level departed like level 1


def test_planner_lead_mpc_still_wins():
  # a lead standing ahead, creeping away or leaving: never closer than the planner without it
  leads = (lambda t: (8.0, 0.0), lambda t: (6.0 + 0.5 * t, 0.5), lambda t: (6.0 + max(0.0, t - 1.0) ** 2, max(0.0, t - 1.0) * 2.0))
  for lead in leads:
    for level in LEVELS:
      new, base = planner_drive(level, lead=lead), planner_drive(level, launch=False, lead=lead)
      assert min(d for *_, d in new) >= min(d for *_, d in base) - 1e-6
  # the stopped lead: the MPC keeps every level behind it
  for level in LEVELS:
    assert min(d for *_, d in planner_drive(level, lead=leads[0])) > 4.0


@pytest.mark.parametrize("level", LEVELS)
def test_planner_creeping_lead_does_not_stall_the_hold(level):
  # the planner barely wants to move (just around its 0.1 m/s^2 stop line): the hold still ends on time (plus the rise
  # to the creep cap under the stop request)
  creep = lambda t: (6.0 + 0.5 * t, 0.5)  # noqa: E731
  new, base = planner_drive(level, lead=creep), planner_drive(level, launch=False, lead=creep)
  r = LAUNCH_PROFILE[level]
  rise = (r.creep_accel / r.jerk) if r.creep_accel is not None else 0.0
  assert first_time(new, 0.05) <= first_time(base, 0.05) + r.start_hold_ns / 1e9 + rise + 0.5


def test_planner_stock_longitudinal_is_untouched():
  for level in LEVELS:
    assert planner_drive(level, pcm=True) == planner_drive(level, pcm=True, launch=False)


def test_planner_personality_change_follows_new_level():
  # level 4 waiting, the distance button to level 1 before the hold ends: departs like level 1 from there
  rows = planner_drive(P.moreRelaxed, change=(0.2, P.aggressive))
  assert first_time(rows, 10 / 3.6) == pytest.approx(first_time(planner_drive(P.aggressive), 10 / 3.6), abs=0.3)
  assert max(a for *_, a, _, _ in rows[:40]) > LAUNCH_PROFILE[P.moreRelaxed].accel_cap
