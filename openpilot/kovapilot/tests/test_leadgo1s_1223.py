"""kova_leadgo1s_1223 (janpoo 2026-12-23 09:26:26 '1.B', the decision of 09:23:06 ① B): following the lead off (also while the model
candidate comes back over LEAD_GO_BLEND_NS) ends on the model path 10 s ahead at or under LEAD_GO_MODEL_SPEED (or unusable) only once
that has lasted LEAD_GO_PATH_LOST_NS (1.0 s), in the frame that reaches it; a shorter dip goes on following as it was (the other
candidates and their stop, the model candidate left out) and the clock starts over once the path goes again; another car coming in
still ends it at once. The start, the alert only, the 10 km/h end and the level values are as before (test_lead_go_1207.py,
test_lead_go_thresholds_1216.py, test_stand_release_1208.py keep them).
The scene: log 0851 2026-12-23 08:00 (tmp/restart_1223 RESULT 2절 17번, 0.1 s rows of rlog 52): following from 08:00:23.70, 0.4 s later
the path 10 s ahead fell to 4.95 m/s for about 0.6 s and ended it before the brakes went (once per stop), the driver's accelerator
7.7 s after the lead left. 08:01 (18번, rlog 53): the path at 7-10 m/s all along, following went through.
KOVA: 따라 출발 중 모델 10초 뒤 속도 5 m/s 이하가 1.0초 이어진 장에서만 끝 — 짧은 흔들림은 이어 감(다른 후보 값·서라), 다른 차 번호는 곧바로."""
import pytest

from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.config.personality_weights import LAUNCH_PROFILE
from openpilot.kovapilot.longitudinal.launch_profile import (LEAD_GO_BLEND_NS, LEAD_GO_END_SPEED, LEAD_GO_MODEL_NS, LEAD_GO_MODEL_SPEED,
                                                             LEAD_GO_PATH_LOST_NS, LaunchPhase, LaunchProfile, LeadGoInputs,
                                                             LeadGoState)
from openpilot.kovapilot.longitudinal.lead_restart import LeadObservation
from openpilot.kovapilot.tests import test_lead_go_1207 as lg
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalPlanSource

P = lg.P
DT_NS = lg.DT_NS
T0 = lg.T0
LOST = LEAD_GO_PATH_LOST_NS // DT_NS  # 20 frames: the dip's first frame and 20 frames on = 1.0 s
FOLLOWING = LeadGoState.following


def frame(t):
  return int(round(t / DT_MDL))


def dip_model(first, frames, low=2.0, path=None):
  """The scene model of test_lead_go_1207 (stop, 0.02 m/s^2) with its path 10 s ahead at `low` for `frames` frames from `first`."""
  path = path or (lambda t: lg.scene_model(t)[2])
  return lambda t, v: (True, 0.02, low if first <= frame(t) < first + frames else path(t))


def motion(rows):
  return [(r["a"], r["stop"], r["src"]) for r in rows]


def test_the_values():
  assert LEAD_GO_PATH_LOST_NS == 1_000_000_000 and LOST == 20
  assert LEAD_GO_MODEL_SPEED == 3.0 and LEAD_GO_MODEL_NS == 200_000_000 and LEAD_GO_BLEND_NS == 500_000_000
  assert LEAD_GO_END_SPEED == pytest.approx(10 / 3.6)


# --- 1. a dip under 1.0 s goes on following; 1.0 s ends it in that frame ------------------------------------------------

@pytest.mark.parametrize("level", lg.LEVELS)
@pytest.mark.parametrize("frames", [1, 13, 20])  # one frame (0.05 s) · 0.6 s from its first to its last (08:00) · 0.95 s
def test_a_dip_under_a_second_goes_on_following(level, frames):
  k = lg.first_confirmed_frame()
  rows = lg.drive(level, model=dip_model(k + 8, frames))  # 0.4 s after following started, as at 08:00:24.10
  base = lg.drive(level)  # the path going all along
  assert all(r["lg"] == FOLLOWING for r in rows[k:])
  assert motion(rows) == motion(base)  # following as it was: the same target, stop and source every frame


@pytest.mark.parametrize("level", lg.LEVELS)
@pytest.mark.parametrize("frames", [LOST + 1, 400])  # 1.0 s, then the path goes again · under to the end
def test_a_second_ends_it_in_that_frame_as_before(level, frames):
  k = lg.first_confirmed_frame()
  first = k + 8
  rows = lg.drive(level, model=dip_model(first, frames))
  end = first + LOST
  assert all(r["lg"] == FOLLOWING for r in rows[k:end])
  # that frame: the model as it is (its stop, its source); then as after an end before: no second following in this stop
  assert rows[end]["lg"] != FOLLOWING and rows[end]["stop"] and rows[end]["src"] == LongitudinalPlanSource.e2e
  assert all(r["stop"] for r in rows[end:]) and FOLLOWING not in {r["lg"] for r in rows[end:]}


# --- 2. the clock starts over once the path goes again ------------------------------------------------------------------

@pytest.mark.parametrize("over", [1, 2])  # 0.05 s · 0.1 s over 5 m/s between two dips of 0.6 s (1.3-1.35 s from first to last)
def test_the_clock_starts_over_once_the_path_goes_again(over):
  k = lg.first_confirmed_frame()
  first = k + 8

  def model(t, v):
    i = frame(t) - first
    low = 0 <= i < 13 or 13 + over <= i < 26 + over
    return True, 0.02, 2.0 if low else lg.scene_model(t)[2]
  rows = lg.drive(model=model)
  assert all(r["lg"] == FOLLOWING for r in rows[k:])
  assert motion(rows) == motion(lg.drive())


# --- 3. another car ends it at once, also within a dip ------------------------------------------------------------------

def test_another_car_ends_it_at_once_also_within_a_dip():
  k = lg.first_confirmed_frame()
  cut = k + 12  # 0.2 s into a dip that alone would go on (0.95 s)

  def lead(t):
    return {"track": 4000, "x": 7.0, "v": 0.5} if frame(t) >= cut else lg.scene_lead(t)
  rows = lg.drive(lead=lead, model=dip_model(k + 8, LOST))
  assert all(r["lg"] == FOLLOWING for r in rows[k:cut])
  assert rows[cut]["lg"] == LeadGoState.none and rows[cut]["stop"]
  assert FOLLOWING not in {r["lg"] for r in rows[cut:]}


# --- 4. within the second: the other candidates and their stop (the model candidate left out) -----------------------------

def profile_rows(end_speed, others, *, level=P.standard, frames=140):
  """The profile alone, standing 10 m behind lead 1 that stands 1 s and then leaves at 1.2 m/s; the model says stop (0.02 m/s^2);
  end_speed(i) the path 10 s ahead, others(i) -> (the lowest other candidate, any of them stops). Per frame (target, stop, kovaLeadGo,
  model used)."""
  prof = LaunchProfile(LAUNCH_PROFILE[level])
  prev, rows = 0.0, []
  for i in range(frames):
    now = T0 + i * DT_NS
    d, v = (10.0, 0.0) if i < 20 else (10.0 + 1.2 * (i - 20) * DT_MDL, 1.2)
    o_accel, o_stop = others(i)
    out, stop = prof.constrain(LeadObservation(1, d, v, now), allowed=True, standing=True, v_ego=0.0, should_stop=True,
                               target_accel=min(0.02, o_accel), previous_accel=prev, now_ns=now, dt=DT_MDL,
                               lead_go=LeadGoInputs(0.02, True, o_accel, o_stop, end_speed(i)))
    rows.append((out, stop, prof.lead_go_state, prof.lead_go_model_used))
    prev = out
  return rows


GO = (0.6, False)


def test_within_the_second_the_others_and_their_stop():
  base = profile_rows(lambda i: 6.2, lambda i: GO)
  k = next(i for i, r in enumerate(base) if r[2] == FOLLOWING)
  assert k == 50  # 1.5 m beyond at 1.2 m/s (1.25 s after it left at frame 20), then 0.25 s (KOVA kova_jamfix_1223 A; 3 m: 75)
  first = k + 8
  rows = profile_rows(lambda i: 2.0 if first <= i < first + LOST else 6.2, lambda i: GO)
  assert rows == base  # the others' 0.6 m/s^2 through the stand release as without the dip
  assert all(r[2] == FOLLOWING and r[3] is False for r in rows[k:])
  # the others stop (a radar lead stops again ahead, MPC -0.8 m/s^2): their stop and deceleration within the dip
  stops = profile_rows(lambda i: 2.0 if first <= i < first + LOST else 6.2, lambda i: (-0.8, True) if i >= first else GO)
  assert all(r[:2] == (-0.8, True) and r[2] == FOLLOWING for r in stops[first:first + LOST])
  # an unusable path (nan) counts as under: 1.0 s ends it
  lost = profile_rows(lambda i: float("nan") if i >= first else 6.2, lambda i: GO)
  assert all(r[2] == FOLLOWING for r in lost[k:first + LOST]) and lost[first + LOST][2] != FOLLOWING
  assert lost[first + LOST][:2] == (0.02, True)  # the model as it is


# --- 5. coming back (blend) under the same rule --------------------------------------------------------------------------

def blend_rows(end_speed, v_ego, frames=16):
  """Following (moved, level 1 without a rise limit) at v_ego(j); from LEAD_GO_END_SPEED the model comes back over 0.5 s (the model
  0.2 with its stop, the others 1.2). Per frame (target, stop, kovaLeadGo)."""
  prof = LaunchProfile(LAUNCH_PROFILE[P.aggressive])
  prof.lead_go_following, prof.lead_go_track = True, 1
  prof.phase, prof.moved = LaunchPhase.ramp, True
  outs, prev = [], 1.0
  for j in range(frames):
    out, stop = prof.constrain(lg.obs(j, 30.0, 3.0), allowed=True, standing=False, v_ego=v_ego(j), should_stop=True,
                               target_accel=0.2, previous_accel=prev, now_ns=T0 + j * DT_NS, dt=DT_MDL,
                               lead_go=LeadGoInputs(0.2, True, 1.2, False, end_speed(j)))
    outs.append((out, stop, prof.lead_go_state))
    prev = out
  return outs


def test_coming_back_goes_on_through_a_short_dip_and_a_second_ends_it():
  at_end = lambda j: LEAD_GO_END_SPEED  # noqa: E731  the blend from frame 0
  base = blend_rows(lambda j: 7.0, at_end)
  n = LEAD_GO_BLEND_NS // DT_NS
  assert all(r[2] == FOLLOWING for r in base[:n]) and base[n][2] == LeadGoState.none
  # a dip within the blend (0.45 s): the blend as without it
  assert blend_rows(lambda j: 2.0 if 1 <= j < n else 7.0, at_end) == base
  # a dip since following (frame 0), the blend from frame 12: 1.0 s ends it at frame 20, before the blend's own end (frame 22)
  slow_then_end = lambda j: 1.0 if j < 12 else LEAD_GO_END_SPEED  # noqa: E731
  rows = blend_rows(lambda j: 2.0, slow_then_end, frames=24)
  ref = blend_rows(lambda j: 7.0, slow_then_end, frames=24)
  assert all(r[2] == FOLLOWING for r in rows[:LOST]) and rows[LOST][2] == LeadGoState.none
  assert rows[:LOST] == ref[:LOST] and ref[LOST][2] == FOLLOWING and ref[12 + n][2] == LeadGoState.none
  assert rows[LOST][:2] == (0.2, True)  # the model as it is


# --- 6. the scenes of 08:00 and 08:01 (0.1 s rows: lead distance m, lead speed m/s, model path 10 s ahead m/s) ---------------

# log 0851 rlog 52 08:00:20.99-08:00:26.91 [기록 tmp/restart_1223 out/tl_0800.txt], lead 6979, the model saying stop all along
SCENE_0800 = (
  (5.6, -0.1, 2.83), (5.7, -0.1, 2.78), (5.7, -0.1, 6.67), (5.7, -0.1, 5.72), (5.7, 0.0, 7.93), (5.7, 0.0, 7.26), (5.7, 0.1, 8.02),
  (5.8, 0.5, 7.45), (5.9, 0.6, 8.38), (6.0, 0.6, 7.89), (6.1, 0.7, 8.17), (6.2, 0.8, 8.29), (6.4, 0.9, 8.33), (6.5, 1.0, 8.59),
  (6.7, 1.1, 8.41), (6.9, 1.2, 8.70), (7.0, 1.4, 8.09), (7.2, 1.5, 7.53), (7.4, 1.6, 7.68), (7.7, 1.8, 8.12), (7.9, 1.9, 8.60),
  (8.1, 2.1, 8.45), (8.4, 2.2, 8.84), (8.6, 2.4, 8.62), (8.9, 2.5, 8.80), (9.2, 2.7, 8.24), (9.4, 2.8, 8.59), (9.8, 2.9, 8.41),
  (10.1, 2.9, 8.24), (10.4, 3.1, 8.32), (10.7, 3.1, 5.04), (11.1, 3.1, 4.95), (11.4, 3.2, 4.36), (11.7, 3.2, 3.99), (12.0, 3.2, 3.64),
  (12.4, 3.1, 3.80), (12.7, 3.1, 3.34), (13.0, 3.1, 5.93), (13.3, 3.1, 5.45), (13.6, 3.1, 6.61), (14.0, 3.1, 5.70), (14.2, 3.2, 6.21),
  (14.6, 3.2, 6.27), (14.9, 3.2, 6.33), (15.2, 3.2, 6.68), (15.6, 3.2, 7.02), (15.9, 3.2, 6.64), (16.2, 3.2, 7.31), (16.6, 3.2, 6.55),
  (16.9, 3.2, 6.98), (17.3, 3.2, 7.27), (17.6, 3.1, 7.34), (17.9, 3.1, 8.13), (18.3, 3.1, 7.60), (18.5, 3.1, 7.32), (18.9, 3.1, 7.34),
  (19.2, 3.1, 7.88), (19.5, 3.1, 7.08), (20.0, 3.1, 7.46))
# rlog 53 08:01:10.54-08:01:15.37 [기록 out/tl_0801.txt], lead 7296 (the model's stop off from 08:01:15.47: the scene ends there)
SCENE_0801 = (
  (5.7, 0.01, 9.07), (5.7, -0.09, 8.78), (5.7, -0.09, 9.52), (5.7, -0.09, 9.19), (5.7, 0.01, 9.09), (5.7, 0.01, 8.91), (5.7, 0.01, 9.11),
  (5.7, 0.21, 8.03), (5.8, 0.51, 8.06), (5.9, 0.61, 8.24), (6.0, 0.61, 8.23), (6.1, 0.61, 8.04), (6.2, 0.71, 7.77), (6.3, 0.71, 8.05),
  (6.4, 0.71, 8.08), (6.5, 0.81, 8.29), (6.6, 0.81, 8.04), (6.7, 1.01, 8.75), (6.8, 1.01, 7.23), (6.9, 1.11, 7.21), (7.1, 1.11, 7.15),
  (7.2, 1.21, 7.77), (7.4, 1.21, 8.35), (7.5, 1.31, 7.91), (7.7, 1.31, 7.83), (7.8, 1.41, 7.65), (8.0, 1.41, 8.06), (8.2, 1.40, 8.44),
  (8.4, 1.50, 8.33), (8.5, 1.50, 8.24), (8.6, 1.60, 8.23), (8.8, 1.60, 8.33), (8.9, 1.60, 8.23), (9.1, 1.60, 8.21), (9.3, 1.60, 8.45),
  (9.4, 1.60, 8.43), (9.5, 1.70, 7.98), (9.8, 1.70, 8.41), (10.0, 1.70, 8.70), (10.1, 1.70, 8.19), (10.3, 1.70, 8.38), (10.4, 1.70, 8.59),
  (10.6, 1.70, 9.20), (10.9, 1.80, 8.64), (11.1, 1.80, 9.07), (11.3, 1.90, 9.13), (11.5, 1.90, 9.49), (11.7, 2.00, 9.12), (12.0, 2.00, 9.50))
STAND_S = 1.0  # standing 1.0 s at the first row before the rows (the lead stood 32 s at 08:00, 3.4 s at 08:01)


def scene(rows, track, path=None):
  """lead(t), model(t, v) of lg.drive from 0.1 s rows (each held two 20 Hz frames) after STAND_S standing."""
  def row(t):
    return rows[min(len(rows) - 1, max(0, int((t - STAND_S) / 0.1 + 1e-9)))] if t >= STAND_S else (rows[0][0], 0.0, rows[0][2])

  def lead(t):
    d, v, _ = row(t)
    return {"track": track, "x": d, "v": v}

  def model(t, v):
    end = row(t)[2]
    return True, 0.02, end if path is None else path(end)
  seconds = STAND_S + 0.1 * len(rows)
  return lead, model, seconds


def test_0800_goes_on_and_lets_go():
  lead, model, seconds = scene(SCENE_0800, 6979)
  rows = lg.drive(P.moreRelaxed, lead=lead, model=model, seconds=seconds)
  # the same inputs with the path never under 5 m/s: what following gives without the dip
  _, no_dip, _ = scene(SCENE_0800, 6979, path=lambda end: max(end, 5.5))
  ref = lg.drive(P.moreRelaxed, lead=lead, model=no_dip, seconds=seconds)
  k = next(j for j, r in enumerate(rows) if r["lg"] == FOLLOWING)
  dip = STAND_S + 0.1 * 31  # the 4.95 m/s row (08:00:24.10)
  assert rows[k]["t"] < dip < rows[k]["t"] + 1.2  # following before the dip (08:00:23.70 in the log; KOVA kova_jamfix_1223 A: 1.15 s before it)
  assert all(r["lg"] == FOLLOWING for r in rows[k:])  # through the dip (08:00:24.10-24.6) to 08:00:26.9
  off = next(j for j, r in enumerate(rows) if j > k and not r["stop"])
  assert motion(rows) == motion(ref) and rows[off]["t"] < STAND_S + 0.1 * 59  # the stop goes off as without the dip
  assert all(not r["stop"] and r["src"] != LongitudinalPlanSource.e2e for r in rows[off:])


def test_0801_is_as_before():
  lead, model, seconds = scene(SCENE_0801, 7296)
  rows = lg.drive(P.moreRelaxed, lead=lead, model=model, seconds=seconds)
  _, flat, _ = scene(SCENE_0801, 7296, path=lambda end: 8.0)
  ref = lg.drive(P.moreRelaxed, lead=lead, model=flat, seconds=seconds)
  k = next(j for j, r in enumerate(rows) if r["lg"] == FOLLOWING)
  assert all(r["lg"] == FOLLOWING for r in rows[k:])
  assert motion(rows) == motion(ref)  # the path over 5 m/s all along: the clock never runs, the frames as before
