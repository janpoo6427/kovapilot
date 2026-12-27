"""kova_leadgob_1223 (janpoo 2026-12-23 10:42:39 '2.B', the decision ② B of 10:38; 13:34:06 '1. B 2. A'): following the lead off
starts on the former evidence or on the thresholds of the 'lead departed' alert only (kova_drive10_1216 - the lead seen up to 30 m and
1.8 m aside leaving 3 m at 0.5 m/s or more for 0.25 s) for the same radar number (13:34:06 '1. B': a new number starts it over; the
alert only keeps its evidence over a new number at or beyond the last one, as before) with the model path 10 s ahead over
LEAD_GO_MODEL_SPEED, now 3.0 m/s (11 km/h; 5.0 before), for 0.2 s; it ends once the path has stayed at or under the same 3.0 m/s for
1.0 s (kova_leadgo1s_1223) and at once on another number of the lead seen as far and wide ('2. A': as it was). Standing, the model
saying stop, once per stop, the alert only (the path at or under 3 m/s), the 10 km/h end, the blend and the level values are as before.
The reason (log 0851 12/23, kova_video_1223 RESULT 2): the stops of 07:53:07 and 07:55:59 would have gone 1.1 s and 0.8 s before the
driver's accelerator; the crawling queue of 07:54:29-07:55:01 still not; no start where a car came in (07:57:14, 07:58:18). The same
number (tests 9-12, kova_leadgob_1223 RESULT decision 1): on the alert's evidence alone the 12/16 19:19 scene let the brakes go for
1.7 s and gripped them again at the next number, and a number flickering every frame gave a following sound without going.
KOVA: 따라 출발 켜는 문 = 옛 증거 또는 알림 문턱(0.5 m/s·30 m·옆 1.8 m)을 같은 번호 앞차로(13:34:06 '1. B' — 번호가 바뀌면 처음부터,
알림만은 더 먼 새 번호 이어 봄) + 모델 10초 뒤 3 m/s 넘게 0.2초, 끄는 문 = 3 m/s 이하 1.0초 · 다른 차 = 넓힌 관찰 안 번호 바뀜
(곧바로, '2. A') · 그 밖 그대로."""
from pathlib import Path

import numpy as np
import pytest
from opendbc.car.interfaces import ACCEL_MIN

from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.config.personality_weights import LAUNCH_PROFILE
from openpilot.kovapilot.longitudinal import launch_profile as lp
from openpilot.kovapilot.longitudinal.launch_profile import (LEAD_GO_BLEND_NS, LEAD_GO_END_SPEED, LEAD_GO_MODEL_NS, LEAD_GO_MODEL_SPEED,
                                                             LEAD_GO_PATH_LOST_NS, LaunchProfile, LeadGoInputs, LeadGoState)
from openpilot.kovapilot.longitudinal.lead_restart import (DEPARTURE_CONFIRM_NS, LEAD_GO_ALERT_DEPARTURE_MPS, LEAD_GO_ALERT_MAX_DISTANCE_M,
                                                           LEAD_GO_ALERT_MAX_LATERAL_M, LEAD_GO_ALERT_SAME_LEAD_M, LEAD_GO_DEPARTURE_M,
                                                           LEAD_GO_DEPARTURE_MPS, LeadObservation)
from openpilot.kovapilot.tests import test_lead_go_1207 as lg
from openpilot.kovapilot.tests import test_lead_go_thresholds_1216 as th
from openpilot.kovapilot.tests import test_leadgo1s_1223 as l1
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalPlanSource

P = lg.P
DT_NS = lg.DT_NS
T0 = lg.T0
CONFIRM = DEPARTURE_CONFIRM_NS // DT_NS
LOST = LEAD_GO_PATH_LOST_NS // DT_NS
FOLLOWING = LeadGoState.following
DEPARTED = LeadGoState.departed
NONE = LeadGoState.none
REPO = Path(lp.__file__).resolve().parents[3]


def leaving(d, v_lead, *, y=0.0, track=3015):
  """Standing d m ahead (y aside) until lg.T_DEP, then leaving at a steady v_lead (m/s)."""
  def lead(t):
    tau = max(0.0, t - lg.T_DEP)
    return {"track": track, "x": d + v_lead * tau, "v": v_lead if t >= lg.T_DEP else 0.0, "y": y}
  return lead


def confirm_frame(lead, mps, stand, frames=400):
  """The frame a departure of `mps` is confirmed (3 m beyond `stand`, float32 as radarState carries them), None: never."""
  base = float(np.float32(stand))
  for i in range(frames):
    ld = lead(i * DT_MDL)
    if float(np.float32(ld["x"])) - base >= LEAD_GO_DEPARTURE_M and float(np.float32(ld["v"])) >= mps:
      return i + CONFIRM
  return None


def path(end):
  return lambda t, v: (True, 0.02, end)


def states(rows):
  return [r["lg"] for r in rows]


def motion(rows):
  return [(r["a"], r["stop"], r["src"]) for r in rows]


# 25 m ahead, 1.5 m aside, leaving at 0.6 m/s: inside the alert's evidence, outside the former one (20 m, 1.0 m, 1.0 m/s)
WIDE = leaving(25.0, 0.6, y=1.5)
K_WIDE = confirm_frame(WIDE, LEAD_GO_ALERT_DEPARTURE_MPS, 25.0)


# --- 1. the alert's evidence and a path over 3 m/s start following -------------------------------------------------------

@pytest.mark.parametrize("level", lg.LEVELS)
def test_1_a_slow_lead_further_and_aside_is_followed_off(level):
  rows = lg.drive(level, lead=WIDE, model=path(3.5))
  assert confirm_frame(WIDE, LEAD_GO_DEPARTURE_MPS, 25.0) is None  # the former evidence never had it (0.6 m/s)
  assert lg.first(rows, lambda r: r["lg"] == FOLLOWING) == K_WIDE
  assert all(s == NONE for s in states(rows)[:K_WIDE]) and all(s == FOLLOWING for s in states(rows)[K_WIDE:])
  assert all(r["stop"] and r["src"] == LongitudinalPlanSource.e2e for r in rows[:K_WIDE])
  # the stand release first (0 while following, KOVA kova_jamfix_1223 (나); 0.5 s before), then the brakes go on the others (the lead MPC, cruise)
  off = lg.first(rows, lambda r: not r["stop"])
  assert off is not None and off >= K_WIDE + 0
  assert all(r["src"] != LongitudinalPlanSource.e2e for r in rows[K_WIDE:])


# --- 2. outside the new doors: no following ----------------------------------------------------------------------------------

@pytest.mark.parametrize("case", ["0.4_mps", "2.0_m_aside", "32_m", "path_2.8_mps"])
def test_2_outside_the_new_thresholds_it_does_not_start(case):
  lead = {"0.4_mps": leaving(25.0, 0.4, y=1.5), "2.0_m_aside": leaving(25.0, 0.6, y=2.0), "32_m": leaving(32.0, 0.6, y=1.5),
          "path_2.8_mps": WIDE}[case]
  rows = lg.drive(lead=lead, model=path(2.8 if case == "path_2.8_mps" else 3.5), seconds=12.0)
  assert FOLLOWING not in states(rows) and all(r["stop"] for r in rows)
  if case == "path_2.8_mps":  # the lead left, the path at or under 3 m/s: the alert only
    assert lg.first(rows, lambda r: r["lg"] == DEPARTED) == K_WIDE
  else:
    assert set(states(rows)) == {NONE}


# --- 3. the end: over 3 m/s goes on, at or under it for 1.0 s ends it in that frame -----------------------------------------

@pytest.mark.parametrize("level", lg.LEVELS)
def test_3_a_path_at_3_5_mps_goes_on_following(level):
  k = lg.first_confirmed_frame()
  rows = lg.drive(level, model=l1.dip_model(k + 8, 400, low=3.5))  # 3.5 m/s from 0.4 s after following started to the end
  assert all(s == FOLLOWING for s in states(rows)[k:])
  assert motion(rows) == motion(lg.drive(level))  # as with the path at 6.2 m/s all along


@pytest.mark.parametrize("frames, ends", [(LOST, False), (LOST + 1, True)])  # 2.5 m/s for 0.95 s · for 1.0 s
def test_3_at_2_5_mps_a_second_ends_it(frames, ends):
  k = lg.first_confirmed_frame()
  first = k + 8
  rows = lg.drive(model=l1.dip_model(first, frames, low=2.5))
  if not ends:
    assert all(s == FOLLOWING for s in states(rows)[k:])
    assert motion(rows) == motion(lg.drive())
    return
  end = first + LOST
  assert all(s == FOLLOWING for s in states(rows)[k:end])
  assert rows[end]["lg"] != FOLLOWING and rows[end]["stop"] and rows[end]["src"] == LongitudinalPlanSource.e2e
  assert all(r["stop"] for r in rows[end:]) and FOLLOWING not in states(rows)[end:]


# --- 4. another number: a car coming in while standing never starts it, after the start it ends it at once ----------------------

def test_4_a_nearer_car_coming_in_while_standing_never_starts_it():
  # 07:58:18 (kova_video_1223 2.2 15번): the lead had gone 2 m when a car from the next lane came in 6.7 m ahead and crept on
  t_in = next(i * DT_MDL for i in range(400) if lg.scene_lead(i * DT_MDL)["x"] - lg.STAND_D >= 2.0)

  def lead(t):
    if t < t_in - 1e-9:
      return lg.scene_lead(t)
    return {"track": 6592, "x": 6.7 + 1.4 * (t - t_in), "v": 1.4, "y": 0.4}
  rows = lg.drive(lead=lead, model=path(6.2), seconds=12.0)
  assert set(states(rows)) == {NONE} and all(r["stop"] for r in rows)


@pytest.mark.parametrize("change", ["nearer_7_m", "aside_25_m", "renumbered_farther"])
def test_4_after_the_start_another_number_ends_it_at_once(change):
  k = lg.first_confirmed_frame()
  cut = k + 6

  def lead(t):
    ld = lg.scene_lead(t)
    if l1.frame(t) < cut:
      return ld
    if change == "nearer_7_m":
      return {"track": 4000, "x": 7.0, "v": 0.5}
    if change == "aside_25_m":  # seen only as far and wide as the alert's (outside the former 20 m, 1.0 m)
      return {"track": 4001, "x": 25.0, "v": 0.5, "y": 1.5}
    return {**ld, "track": 3016}  # the same car renumbered further on: another number, at once as before
  rows = lg.drive(lead=lead, model=path(6.2))
  assert rows[cut - 1]["lg"] == FOLLOWING
  assert rows[cut]["lg"] == NONE and rows[cut]["stop"] and rows[cut]["src"] == LongitudinalPlanSource.e2e
  assert FOLLOWING not in states(rows)[cut:]


# --- 5. the former scenes start in the frame they started before ----------------------------------------------------------

def test_5_the_former_scenes_start_in_the_same_frame():
  rows = lg.drive()
  assert lg.first(rows, lambda r: r["lg"] == FOLLOWING) == lg.first_confirmed_frame() - 22  # 000007ed: 13.3 m, 0.5 -> 1.27 m/s; KOVA kova_jamfix_1223 A: 1.5 m
  # 08:01 (log 0851 rlog 53, 18번): 5.7 m ahead, 0.2 -> 2.0 m/s, the path at 7-10 m/s
  lead, model, seconds = l1.scene(l1.SCENE_0801, 7296)
  rows = lg.drive(P.moreRelaxed, lead=lead, model=model, seconds=seconds)
  k_old = confirm_frame(lead, LEAD_GO_DEPARTURE_MPS, l1.SCENE_0801[0][0])
  assert k_old is not None and confirm_frame(lead, LEAD_GO_ALERT_DEPARTURE_MPS, l1.SCENE_0801[0][0]) == k_old
  assert lg.first(rows, lambda r: r["lg"] == FOLLOWING) == k_old - 20  # KOVA kova_jamfix_1223 A: 1.5 m at 1.21 m/s (7.2 m), 1.0 s sooner
  assert all(s == FOLLOWING for s in states(rows)[k_old - 20:])


# --- 6. the other candidates still stop the car ------------------------------------------------------------------------------

def test_6_the_others_stop_and_decelerate_as_they_are():
  def approach(planner):
    planner.update_approach = lambda *a, **kw: -1.0
  rows = lg.drive(lead=WIDE, model=path(3.5), planner_hook=approach)
  assert rows[K_WIDE]["lg"] == FOLLOWING and all(r["a"] <= -1.0 + 1e-6 for r in rows[K_WIDE:])

  def e1(planner):
    planner.stopped_lead_brake.update = lambda *a, **kw: True
  rows = lg.drive(lead=WIDE, model=path(3.5), planner_hook=e1)
  assert rows[K_WIDE]["lg"] == FOLLOWING and all(r["a"] == ACCEL_MIN for r in rows[K_WIDE:])


def profile_rows(alert, *, lead=lambda i, now: None, end_speed=lambda i: 3.5, others=lambda i: (0.6, False), frames=200):
  """The profile alone (level 2), standing; the model says stop (0.02 m/s^2). alert(i, now) the lead seen as far and wide (or None),
  lead(i, now) the former one. Per frame (target, stop, kovaLeadGo)."""
  prof = LaunchProfile(LAUNCH_PROFILE[P.standard])
  prev, rows = 0.0, []
  for i in range(frames):
    now = T0 + i * DT_NS
    o_accel, o_stop = others(i)
    out, stop = prof.constrain(lead(i, now), allowed=True, standing=True, v_ego=0.0, should_stop=True, target_accel=min(0.02, o_accel),
                               previous_accel=prev, now_ns=now, dt=DT_MDL,
                               lead_go=LeadGoInputs(0.02, True, o_accel, o_stop, end_speed(i), alert(i, now)))
    rows.append((out, stop, prof.lead_go_state))
    prev = out
  return rows


def wide_seen(i, now):
  """25 m ahead standing 1 s, then leaving at 0.6 m/s (3 m beyond at frame 120, confirmed at 125)."""
  return LeadObservation(5, 25.0 + (0.6 * (i - 20) * DT_MDL if i >= 20 else 0.0), 0.6 if i >= 20 else 0.0, now)


def test_6_the_profile_alone_on_the_alert_lead():
  rows = profile_rows(wide_seen)
  k = next(i for i, r in enumerate(rows) if r[2] == FOLLOWING)
  assert k == 125 and all(r[2] == FOLLOWING for r in rows[k:])
  assert all(r[1] for r in rows[:k + 0])  # the stand release (0 while following, KOVA kova_jamfix_1223 (나); 0.5 s before)
  # the others stop (MPC -0.8 m/s^2): their stop and deceleration
  stops = profile_rows(wide_seen, others=lambda i: (-0.8, True) if i >= 125 else (0.6, False))
  assert all(r[:2] == (-0.8, True) and r[2] == FOLLOWING for r in stops[125:])
  # without the lead seen as far and wide, nothing (the former lead alone was never seen: 25 m)
  assert {r[2] for r in profile_rows(lambda i, now: None)} == {NONE}


# --- 7. the 10 km/h end, the blend, the alert only and the levels as before ---------------------------------------------------

@pytest.mark.parametrize("level", lg.LEVELS)
def test_7_at_10_kph_the_model_comes_back_over_half_a_second(level):
  rows = lg.drive(level, model=lambda t, v: (True, 0.05, 3.5), closed=True, seconds=16.0)  # the path at 3.5 m/s: following now
  k = lg.first_confirmed_frame()
  blend = lg.first(rows, lambda r: r["v"] >= LEAD_GO_END_SPEED)
  n = LEAD_GO_BLEND_NS // DT_NS
  assert blend is not None and blend > k
  assert all(s == FOLLOWING for s in states(rows)[k:blend + n]) and all(s == NONE for s in states(rows)[blend + n:])
  assert not any(r["stop"] for r in rows[blend:blend + n]) and rows[blend + n]["stop"]
  assert abs(rows[blend]["a"] - rows[blend - 1]["a"]) <= 0.1 + 1e-6


def test_7_the_alert_only_then_the_path_goes_in_the_same_stop():
  t_go = (K_WIDE + 10) * DT_MDL
  rows = lg.drive(lead=WIDE, model=lambda t, v: (True, 0.02, 3.5 if t >= t_go - 1e-9 else 2.8), seconds=12.0)
  assert lg.first(rows, lambda r: r["lg"] == DEPARTED) == K_WIDE
  go = lg.first(rows, lambda r: r["lg"] == FOLLOWING)
  assert go == K_WIDE + 10 + LEAD_GO_MODEL_NS // DT_NS and all(s == DEPARTED for s in states(rows)[K_WIDE:go])


def test_7_the_levels_as_before():
  for level in lg.LEVELS:
    r = LAUNCH_PROFILE[level]
    assert r.start_hold_ns == 0 and r.lead_hold_ns is None and r.creep_accel is None and r.stand_release_confirm_ns == 500_000_000
  assert [LAUNCH_PROFILE[level].accel_cap for level in lg.LEVELS] == [2.0, 2.0, 1.6, 1.3]


# --- 8. the values and the words -----------------------------------------------------------------------------------------------

def test_8_the_values():
  assert LEAD_GO_MODEL_SPEED == 3.0 and LEAD_GO_MODEL_SPEED * 3.6 == pytest.approx(10.8)
  assert LEAD_GO_MODEL_NS == 200_000_000 and LEAD_GO_PATH_LOST_NS == 1_000_000_000 and LEAD_GO_BLEND_NS == 500_000_000
  assert LEAD_GO_END_SPEED == pytest.approx(10 / 3.6)
  assert (LEAD_GO_ALERT_DEPARTURE_MPS, LEAD_GO_ALERT_MAX_DISTANCE_M, LEAD_GO_ALERT_MAX_LATERAL_M, LEAD_GO_ALERT_SAME_LEAD_M) == (0.5, 30.0, 1.8, 0.5)
  assert (LEAD_GO_DEPARTURE_M, LEAD_GO_DEPARTURE_MPS) == (3.0, 1.0)
  assert K_WIDE is not None and lg.first_confirmed_frame() > 0


def test_8_the_words():
  doc = lp.__doc__
  assert "kova_leadgob_1223" in doc and "10:42:39 '2.B'" in doc and "07:53:07" in doc and "07:55:59" in doc
  lines = (REPO / "docs/kovapilot/KOVA_PARAMS.md").read_text(encoding="utf-8").splitlines()
  en = next(ln for ln in lines if ln.startswith("- Following a lead that leaves while the model says stop"))
  ko = next(ln for ln in lines if ln.startswith("- 앞차가 떠났는데 모델이 '서라'일 때"))
  assert "30 m ahead and 1.8 m to the side" in en and "at 0.5 m/s or more" in en and "over 3 m/s, 11 km/h, for 0.2 s" in en
  assert "at or under 3 m/s for 1 s" in en and "over 5 m/s for 0.2 s" not in en
  assert "30 m 안·옆 1.8 m 안" in ko and "초속 0.5 m 넘게" in ko and "3 m/s(시속 11 km, 전엔 5 m/s) 넘게 0.2초" in ko
  assert "3 m/s 이하가 1초" in ko and "5 m/s 넘게 0.2초" not in ko


# --- 9-12. the brakes go for the same number only (13:34:06 '1. B 2. A'); the alert only over a new number as before ----------------

@pytest.mark.parametrize("path_end", [6.2, 3.0])
def test_9_the_19_19_scene_renumbered_aside_never_follows(path_end):
  # 12/16 19:19 (test_lead_go_thresholds_1216 renumbered): 0.8 m/s, 0.2 -> 1.7 m aside, 6340 -> 6781 at 1.8 m, -> 6787 at 5.0 m
  model = lg.scene_model if path_end == 6.2 else th.STOP_ONLY
  rows = lg.drive(lead=th.renumbered, model=model)
  assert FOLLOWING not in states(rows) and all(r["stop"] for r in rows)
  assert motion(rows) == motion(lg.drive(lead=th.renumbered, model=model, old_call=True))
  if path_end == 6.2:  # the path goes: no following (A: 7.05 s on, the brakes off 1.7 s), no alert
    assert set(states(rows)) == {NONE}
  else:  # the path does not go: the alert only on its evidence over the new numbers, as in A and before
    k = th.first_frame(th.renumbered, LEAD_GO_ALERT_DEPARTURE_MPS)
    assert lg.first(rows, lambda r: r["lg"] == DEPARTED) == k and all(s == DEPARTED for s in states(rows)[k:])


def flicker(t):
  """test_lead_go_1207 'track': the scene lead, from 1 s after it left a new number every frame (3016, 3017)."""
  ld = lg.scene_lead(t)
  if t >= lg.T_DEP + 1.0:
    ld["track"] = 3016 + int(t * 20) % 2
  return ld


@pytest.mark.parametrize("path_end", [6.2, 2.8])
def test_10_a_number_flickering_every_frame_never_follows(path_end):
  model = lg.scene_model if path_end == 6.2 else path(2.8)
  rows = lg.drive(lead=flicker, model=model)
  assert FOLLOWING not in states(rows) and all(r["stop"] for r in rows)
  if path_end == 6.2:  # A: following for one frame at 6.75 s, a 'Departing After Lead Car' sound without going
    assert set(states(rows)) == {NONE}
  else:  # the alert only, its evidence over the numbers: the frame the scene lead's 0.5 m/s departure is confirmed
    k = confirm_frame(lg.scene_lead, LEAD_GO_ALERT_DEPARTURE_MPS, lg.STAND_D)
    assert lg.first(rows, lambda r: r["lg"] == DEPARTED) == k


def test_11_the_same_number_starts_in_the_frame_a_did():
  # 0.6 m/s, 1.5 m aside, 25 m on one number (WIDE): following in the frame of the alert's evidence (A), both evidences together
  rows = lg.drive(lead=WIDE, model=path(3.5))
  assert lg.first(rows, lambda r: r["lg"] == FOLLOWING) == K_WIDE
  prof = LaunchProfile(LAUNCH_PROFILE[P.standard])
  both = []
  for i in range(200):
    now = T0 + i * DT_NS
    prof.constrain(None, allowed=True, standing=True, v_ego=0.0, should_stop=True, target_accel=0.02, previous_accel=0.0, now_ns=now,
                   dt=DT_MDL, lead_go=LeadGoInputs(0.02, True, 0.6, False, 3.5, wide_seen(i, now)))
    both.append((prof.lead_go_same_departure.confirmed, prof.lead_go_alert_departure.confirmed, prof.lead_go_state))
  assert [b[:2] for b in both].index((True, True)) == 125 and all(a == b for a, b, _ in both)
  assert all(s == FOLLOWING for _, _, s in both[125:]) and all(s == NONE for _, _, s in both[:125])


def two_metres_then_renumbered(t):
  """25 m ahead, 1.5 m aside, leaving at 0.6 m/s on 3015; 2 m on, the radar gives it 3016 (as far, then further) and it goes on."""
  ld = WIDE(t)
  if ld["x"] - 25.0 >= 2.0:
    ld["track"] = 3016
  return ld


@pytest.mark.parametrize("path_end", [3.5, 2.8])
def test_12_two_metres_on_one_number_then_a_new_number_goes_on(path_end):
  rows = lg.drive(lead=two_metres_then_renumbered, model=path(path_end), seconds=12.0)
  assert FOLLOWING not in states(rows) and all(r["stop"] for r in rows)
  if path_end == 3.5:
    # [코드상] the same-number evidence starts over at 3016, which never stood while we stood: no following in this stop; C (14:12):
    # the alert only on the base's 5 m/s path as the base d55e01d64 had it, in the frame of its evidence (A: following at K_WIDE; B: none)
    assert lg.first(rows, lambda r: r["lg"] == DEPARTED) == K_WIDE and all(s == DEPARTED for s in states(rows)[K_WIDE:])
  else:  # the path does not go: the alert only over the new number in the frame of its evidence, as in A and before
    assert lg.first(rows, lambda r: r["lg"] == DEPARTED) == K_WIDE and all(s == DEPARTED for s in states(rows)[K_WIDE:])


# --- 13-15. C (kova_leadgob_1223 14:12, the parent's B of 13:28 'a renumbered lead: the alert sound only, as now'): the alert only of a
# lead the follow evidences cannot count has the base's 5 m/s path; while they count it, the 3 m/s path of following (no second sound)

def renumbered_as_it_leaves(t):
  """WIDE (25 m, 1.5 m aside, 0.6 m/s - never the former evidence), renumbered 3016 1 m on and 3017 4 m on, each further."""
  ld = WIDE(t)
  if ld["x"] - 25.0 >= 4.0:
    ld["track"] = 3017
  elif ld["x"] - 25.0 >= 1.0:
    ld["track"] = 3016
  return ld


@pytest.mark.parametrize("path_end", [4.5, 5.5, 2.8])
def test_13_a_lead_renumbered_as_it_leaves_has_the_alert_of_the_base(path_end):
  rows = lg.drive(lead=renumbered_as_it_leaves, model=path(path_end), seconds=12.0)
  assert FOLLOWING not in states(rows) and all(r["stop"] for r in rows)
  if path_end == 5.5:  # over the base's 5 m/s: no alert, as in the base (and B)
    assert set(states(rows)) == {NONE}
  else:  # 4.5 (B: none) and 2.8 (all the same): the alert only in the frame of its evidence, as the base
    assert lg.first(rows, lambda r: r["lg"] == DEPARTED) == K_WIDE and all(s == DEPARTED for s in states(rows)[K_WIDE:])


def test_13_the_value():
  assert lp.LEAD_GO_ALERT_MODEL_SPEED == 5.0 and LEAD_GO_MODEL_SPEED == 3.0 and LEAD_GO_MODEL_NS == 200_000_000


def test_14_the_same_number_at_4_mps_follows_without_the_alert_first():
  # one number, the path at 4.0 m/s from the start: following in the frame of A and B, kovaLeadGo never 1 (the base: the alert only)
  rows = lg.drive(lead=WIDE, model=path(4.0))
  assert lg.first(rows, lambda r: r["lg"] == FOLLOWING) == K_WIDE and DEPARTED not in states(rows)
  assert all(s == NONE for s in states(rows)[:K_WIDE]) and all(s == FOLLOWING for s in states(rows)[K_WIDE:])


@pytest.mark.parametrize("early", [1, 2, 3])
def test_14_the_alert_evidence_frames_before_a_follow_one_gives_one_sound(early):
  # The profile alone, the door only ([코드상] the planner gives both observations one radar number, so there the alert's evidence
  # never comes before the same number's): the former lead 7 counts on; the alert's lead is 8 for 0.25 s at the stand, 7 again later,
  # so the same-number evidence cannot count; leaving at 0.8 m/s, 1.2 m/s `early` frames after the alert's evidence starts: the
  # former evidence `early` frames after the alert's. While the former counts: the 3 m/s path, no alert before the following.
  prof = LaunchProfile(LAUNCH_PROFILE[P.standard])
  start, x, rows = None, 10.0, []
  for i in range(220):
    now = T0 + i * DT_NS
    v = 0.0 if i < 20 else (1.2 if start is not None and i >= start + early else 0.8)
    x += v * DT_MDL if i > 20 else 0.0
    former = LeadObservation(7, x, v, now)
    alert = LeadObservation(8 if 15 <= i < 25 else 7, x, v, now)
    prof.constrain(former, allowed=True, standing=True, v_ego=0.0, should_stop=True, target_accel=0.02, previous_accel=0.0, now_ns=now,
                   dt=DT_MDL, lead_go=LeadGoInputs(0.02, True, 0.6, False, 4.0, alert))
    if start is None and prof.lead_go_alert_departure.moving:
      start = i
    rows.append((prof.lead_go_alert_departure.confirmed, prof.lead_go_departure.confirmed, prof.lead_go_same_departure.confirmed,
                 prof.lead_go_state))
  k_alert = [r[0] for r in rows].index(True)
  k_former = [r[1] for r in rows].index(True)
  assert k_former - k_alert == early and not any(r[2] for r in rows)
  assert DEPARTED not in [r[3] for r in rows]
  assert all(r[3] == NONE for r in rows[:k_former]) and all(r[3] == FOLLOWING for r in rows[k_former:])


@pytest.mark.parametrize("late", ["4.0_then_2.9", "5.5"])
def test_15_renumbered_while_following_then_the_path_at_3_to_5_mps(late):
  # 08:00 (log 0851 17번, '2. A'): following, the lead seen as far and wide renumbered further on ends it at once; the path at 4.0 m/s
  # and 0.7 s later 2.9 m/s (B: the alert at 2.9 m/s, 0.7 s on). [코드상] C: neither follow evidence counts 3016 (the same number's
  # starts over, the former never saw WIDE), the alert's goes on: the alert only in the frame it ends (a second sound, 0.7 s before
  # B's); the path at 5.5 m/s all along: no alert (the base's 5 m/s path goes).
  cut = K_WIDE + 6

  def lead(t):
    ld = WIDE(t)
    if l1.frame(t) >= cut:
      ld["track"] = 3016
    return ld

  def model(t, v):
    if late == "5.5":
      return True, 0.02, 5.5
    return True, 0.02, 4.0 if l1.frame(t) < cut + 14 else 2.9
  rows = lg.drive(lead=lead, model=model, seconds=12.0)
  assert lg.first(rows, lambda r: r["lg"] == FOLLOWING) == K_WIDE and all(s == FOLLOWING for s in states(rows)[K_WIDE:cut])
  assert FOLLOWING not in states(rows)[cut:] and all(r["stop"] for r in rows[cut:])
  if late == "5.5":
    assert set(states(rows)[cut:]) == {NONE}
  else:
    assert all(s == DEPARTED for s in states(rows)[cut:])
