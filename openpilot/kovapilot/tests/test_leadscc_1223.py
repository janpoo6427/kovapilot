"""kova_leadscc_1223 (janpoo 2026-12-23 14:52:24 'B', the parent's decision of 14:51 'only the stock camera SCC number becoming a radar
number further on is the same lead'): following's same-number evidence (launch_profile.SameLeadDeparture) goes on over the stock camera
SCC point (opendbc hyundai radar_interface.py SCC_TRACK_ID 0x7F0001A0) becoming a radar number at most LEAD_GO_ALERT_SAME_LEAD_M nearer -
the alert's rule for a new number (lead_restart.LeadDeparture follow_farther), for that change alone. Every other change (radar numbers,
a radar number to the SCC one, a nearer new number) starts it over as before; the thresholds, the end (another number at once, '2. A'),
once per stop and the alert only are as before (the lead it goes on over counts as followed: C's 3 m/s path for its alert only); a car
without the SCC number is as 95dc9f436 in every frame (95dc9f436 = this module with lead_restart.LeadDeparture as the evidence).
The reason (kova_renumstat_1223 RESULT 4, log 084f 12/22 18:31:50): the standing lead was the SCC point 2130706848 (6.7 m, 0 m/s); at
18:32:12.46 the radar number 1220 already leaving (8.6 m, 1.0 m/s, 0.7 m aside); the alert's evidence 18:32:13.61 (10.1 m, 1.8 m/s, the
model 10 s ahead 9.09 m/s): 95dc9f436 neither followed nor sounded; following on the alert's evidence (A) let the brakes go 3.3 s before
the logged movement.
KOVA: 따라 출발 같은 번호 증거 — SCC 고정 번호 → 0.5 m 넘게 가깝지 않은 레이더 번호만 이어 봄(알림 증거의 더 먼 새 번호 규칙과 같은 거리
문), 그 밖 번호 바뀜·문턱·끝(② A)·알림만·C 그대로, SCC 번호가 없는 차는 95dc9f436 과 모든 장 같음."""
import functools
import random

import numpy as np
import pytest
from opendbc.car.hyundai.radar_interface import SCC_TRACK_ID

from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.config.personality_weights import LAUNCH_PROFILE
from openpilot.kovapilot.longitudinal import launch_profile as lp
from openpilot.kovapilot.longitudinal.launch_profile import LaunchProfile, LeadGoInputs, LeadGoState, lead_go_event
from openpilot.kovapilot.longitudinal.lead_restart import (DEPARTURE_CONFIRM_NS, LEAD_GO_ALERT_DEPARTURE_MPS, LEAD_GO_ALERT_SAME_LEAD_M,
                                                           LEAD_GO_DEPARTURE_M, LEAD_GO_DEPARTURE_MPS, MIN_DEPARTURE_M,
                                                           MIN_DEPARTURE_MPS, LeadDeparture, LeadObservation)
from openpilot.kovapilot.tests import test_lead_go_1207 as lg
from openpilot.kovapilot.tests import test_lead_go_thresholds_1216 as th
from openpilot.kovapilot.tests import test_leadgob_1223 as gob
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalPlanSource

SCC = SCC_TRACK_ID
P = lg.P
EN = lg.EN
DT_NS = lg.DT_NS
T0 = lg.T0
CONFIRM = DEPARTURE_CONFIRM_NS // DT_NS
FOLLOWING = LeadGoState.following
DEPARTED = LeadGoState.departed
NONE = LeadGoState.none
states, motion, path, confirm_frame = gob.states, gob.motion, gob.path, gob.confirm_frame
# the evidence of this change, or lead_restart.LeadDeparture where it is not there (95dc9f436: the cells of the behaviour kept pass there)
NEW = getattr(lp, "SameLeadDeparture", LeadDeparture)


def frame(t):
  return int(round(t / DT_MDL))


def drive_both(monkeypatch, level=P.standard, **kw):
  """lg.drive as it is, and with 95dc9f436's same-number evidence (lead_restart.LeadDeparture, the one change of kova_leadscc_1223)."""
  rows = lg.drive(level, **kw)
  with monkeypatch.context() as m:
    m.setattr(lp, "SameLeadDeparture", LeadDeparture, raising=False)
    base = lg.drive(level, **kw)
  return rows, base


def sounds(rows):
  """The onroad events selfdrived adds from kovaLeadGo (lead_go_event), in order."""
  lgs = [int(r["lg"]) for r in rows]
  return [e for e in (lead_go_event(a, b) for a, b in zip([0] + lgs[:-1], lgs, strict=True)) if e is not None]


# --- 1. 12/22 18:31:50: the SCC point stood, a radar number further on leaves: following in the frame of the alert's evidence ------

T_NEW = 3.0  # s: the radar number first seen (the SCC point stood 15.75 s before it in the log: 18:31:56.71 -> 18:32:12.46)
A_1831 = 0.7  # m/s^2: 1.0 -> 1.8 m/s in 1.15 s (18:32:12.46 -> 18:32:13.61)


def scc_to_radar(t, *, d_scc=6.7, d_new=8.6, new=1220, v0=1.0, accel=A_1831, aside_until=0.0):
  """Standing behind the SCC point (d_scc, 0 m/s, 0.0 m aside) until T_NEW - before `aside_until` every other frame an object 4.9 m aside
  instead (outside the alert's 1.8 m, as 18:31:50-56) - then the radar number `new` first seen already leaving at d_new, v0 rising `accel`
  (0.7 m aside, 0.6 m from 0.6 s on: 18:32:12.46 8.6 m 1.0 m/s 0.7 m, 18:32:13.61 10.1 m 1.8 m/s 0.6 m)."""
  if t < T_NEW - 1e-9:
    if t < aside_until - 1e-9 and frame(t) % 2:
      return {"track": 1100, "x": 6.0, "v": 0.0, "y": -4.9}
    return {"track": SCC, "x": d_scc, "v": 0.0, "y": 0.0}
  tau = t - T_NEW
  return {"track": new, "x": d_new + v0 * tau + accel * tau ** 2 / 2, "v": v0 + accel * tau, "y": 0.7 if tau < 0.6 else 0.6}


def evidences(lead, frames=200, end=9.09):
  """The profile alone (level 2, standing, the model saying stop at 0.02 m/s^2, its path 10 s ahead `end`): per frame (the alert's
  evidence confirmed, the same-number one confirmed, kovaLeadGo), lead(t) the lead seen as far and wide (float32 as radarState)."""
  prof = LaunchProfile(LAUNCH_PROFILE[P.standard])
  out = []
  for i in range(frames):
    now = T0 + i * DT_NS
    ld = lead(i * DT_MDL)
    seen = None
    if ld is not None and abs(ld["y"]) <= 1.8:
      seen = LeadObservation(ld["track"], float(np.float32(ld["x"])), float(np.float32(ld["v"])), now)
    prof.constrain(None, allowed=True, standing=True, v_ego=0.0, should_stop=True, target_accel=0.02, previous_accel=0.0, now_ns=now,
                   dt=DT_MDL, lead_go=LeadGoInputs(0.02, True, 0.6, False, end, seen))
    out.append((prof.lead_go_alert_departure.confirmed, prof.lead_go_same_departure.confirmed, prof.lead_go_state))
  return out


@pytest.mark.parametrize("aside", [0.0, 2.0])
def test_1_the_18_31_scene_follows_in_the_frame_of_the_alert(monkeypatch, aside):
  lead = functools.partial(scc_to_radar, aside_until=aside)
  rows, base = drive_both(monkeypatch, lead=lead, model=path(9.09))
  k = confirm_frame(lead, LEAD_GO_ALERT_DEPARTURE_MPS, 6.7)
  assert k is not None and frame(T_NEW) < k
  # 95dc9f436: neither following nor the alert (the SCC point never left, 1220 never stood; the path over 5 m/s: no alert only)
  assert set(states(base)) == {NONE} and all(r["stop"] for r in base)
  # now: following from the frame the alert's evidence is confirmed (A's frame), the brakes after the 0.5 s stand release
  assert lg.first(rows, lambda r: r["lg"] == FOLLOWING) == k
  assert all(s == NONE for s in states(rows)[:k]) and all(s == FOLLOWING for s in states(rows)[k:])
  assert rows[:k] == base[:k]
  off = lg.first(rows, lambda r: not r["stop"])
  assert off is not None and off >= k + 0  # KOVA kova_jamfix_1223 (나): no stand release confirm while following (0.5 s before)
  assert all(r["src"] != LongitudinalPlanSource.e2e for r in rows[k:])
  # one sound: 'Departing After Lead Car' once, no 'Lead Car Departed' before it
  assert sounds(rows) == [EN.kovaLeadGo] and sounds(base) == []
  # both evidences in the same frame (the profile alone): the same-number one goes on over the SCC point -> 1220 as the alert's does
  ev = evidences(lead)
  assert [e[0] for e in ev].index(True) == [e[1] for e in ev].index(True) == k


# --- 2. the SCC point -> a nearer new number: more than LEAD_GO_ALERT_SAME_LEAD_M nearer starts it over (as now) ------------------------

@pytest.mark.parametrize("nearer", [0.4, 0.6])
def test_2_a_nearer_new_number(monkeypatch, nearer):
  lead = functools.partial(scc_to_radar, d_scc=10.0, d_new=10.0 - nearer)
  rows, base = drive_both(monkeypatch, lead=lead, model=path(9.09), seconds=12.0)
  assert set(states(base)) == {NONE} and all(r["stop"] for r in base)
  if nearer < LEAD_GO_ALERT_SAME_LEAD_M:  # at most 0.5 m nearer: the alert's rule, the same lead - following on its evidence
    k = confirm_frame(lead, LEAD_GO_ALERT_DEPARTURE_MPS, 10.0)
    assert k is not None and lg.first(rows, lambda r: r["lg"] == FOLLOWING) == k and all(s == FOLLOWING for s in states(rows)[k:])
  else:  # more than that: another car, from the start (it never stood) - every frame as 95dc9f436
    assert rows == base


# --- 3. a radar number -> the SCC point (log 0851 08:00:27): from the start, standing and leaving (as now) ---------------------------

@pytest.mark.parametrize("path_end", [6.2, 2.8])
def test_3_a_radar_number_to_the_scc_point_standing_starts_over(monkeypatch, path_end):
  # 6979 stood, 0.3 s before it leaves the SCC point: that never stood 0.5 s - no following; the alert only as before
  def lead(t):
    return lg.scene_lead(t, track=SCC if t >= lg.T_DEP - 0.3 - 1e-9 else 6979)
  model = lg.scene_model if path_end == 6.2 else path(2.8)
  rows, base = drive_both(monkeypatch, lead=lead, model=model)
  assert rows == base and FOLLOWING not in states(rows) and all(r["stop"] for r in rows)
  if path_end == 2.8:  # the alert's evidence goes on over the SCC point (as before): the alert only in its frame
    assert lg.first(rows, lambda r: r["lg"] == DEPARTED) == confirm_frame(lead, LEAD_GO_ALERT_DEPARTURE_MPS, lg.STAND_D)
  else:
    assert set(states(rows)) == {NONE}


@pytest.mark.parametrize("change", ["radar_to_scc", "scc_to_radar"])
def test_3_another_number_while_following_ends_it_at_once(monkeypatch, change):
  # 08:00:27.25 (6979 -> 2130706848 while following) and the other way: the end ('2. A') as it is, every frame as 95dc9f436
  k = lg.first_confirmed_frame()
  cut = k + 6
  stood, then = (6979, SCC) if change == "radar_to_scc" else (SCC, 1220)

  def lead(t):
    return lg.scene_lead(t, track=stood if frame(t) < cut else then)
  rows, base = drive_both(monkeypatch, lead=lead)
  assert rows == base
  if change == "radar_to_scc":
    # KOVA kova_longdef2_0101: 옛 기대 '따르던 레이더 번호가 같은 자리 SCC 점이 되면 그 장 끝·서라' → 새 기대 '한 곳의 SCC 점 이어 봄 —
    # 그 자리에서 움직이면 같은 차, 따라 출발 이어 감(대상 차는 12/31 부터)' · 까닭 장푸님 16:11 글 1588454663777296435 · (라) 답 글 1588478856338079835
    assert rows[cut - 1]["lg"] == FOLLOWING and all(s == FOLLOWING for s in states(rows)[cut:cut + 40])
    return
  assert rows[cut - 1]["lg"] == FOLLOWING and rows[cut]["lg"] == NONE and rows[cut]["stop"]
  assert FOLLOWING not in states(rows)[cut:] and all(r["stop"] for r in rows[cut:])


def test_3_the_scc_point_followed_then_a_radar_number_counts_for_the_alert(monkeypatch):
  # [코드상] the one other frame this change moves: following the SCC point, it becomes 1220 further on - following ends at once as
  # before ('2. A'), and the same-number evidence goes on (1220 counts as followed, C): its alert only waits on the 3 m/s path. With
  # the path at 4.0 m/s and 0.7 s later 2.9 m/s: the alert at 2.9 m/s (95dc9f436: in the frame following ended, its 5 m/s path).
  k = lg.first_confirmed_frame()
  cut = k + 6

  def lead(t):
    return lg.scene_lead(t, track=SCC if frame(t) < cut else 1220)

  def model(t, v):
    return True, 0.02, 4.0 if frame(t) < cut + 14 else 2.9
  rows, base = drive_both(monkeypatch, lead=lead, model=model, seconds=12.0)
  assert rows[:cut] == base[:cut] and rows[cut - 1]["lg"] == FOLLOWING and FOLLOWING not in states(rows)[cut:]
  assert all(s == DEPARTED for s in states(base)[cut:])
  assert all(s == NONE for s in states(rows)[cut:cut + 14]) and all(s == DEPARTED for s in states(rows)[cut + 14:])
  assert motion(rows) == motion(base) and sounds(rows) == sounds(base) == [EN.kovaLeadGo, EN.kovaLeadDeparted]


# --- 4. radar numbers (12/16 19:19 6340 -> 6781 -> 6787, test_lead_go_1207 'track'): as now ------------------------------------------

@pytest.mark.parametrize("scene", ["1919_path", "1919_stop", "track_flicker", "scc_then_two_radar_numbers"])
def test_4_radar_number_changes_are_as_before(monkeypatch, scene):
  if scene == "scc_then_two_radar_numbers":  # the SCC point -> 1220 (goes on) -> 1221 further on (radar -> radar: from the start)
    def lead(t):
      ld = scc_to_radar(t)
      if t >= T_NEW + 0.5 - 1e-9:
        ld["track"] = 1221
      return ld
    rows, base = drive_both(monkeypatch, lead=lead, model=path(9.09))
  else:
    lead = {"1919_path": th.renumbered, "1919_stop": th.renumbered, "track_flicker": gob.flicker}[scene]
    rows, base = drive_both(monkeypatch, lead=lead, model=th.STOP_ONLY if scene == "1919_stop" else lg.scene_model)
  assert rows == base and FOLLOWING not in states(rows) and all(r["stop"] for r in rows)


# --- 5. standing, the SCC point and a radar number by turns (log 0851 17·19·20번): no following, no sound -------------------------------

def standing_by_turns(t, *, leaves=None):
  """g0851 17·19·20번 (renumstat 3, 5): the lead standing 9.4 m ahead as 7296 and by turns the SCC point at 9.3 m (1.1 s, 0.5 s, 1.1 s,
  0.3 s, then every frame for 1.5 s, then 7296), 0 m/s; leaves: from then on 7296 leaving as the scene lead (0.5 m/s rising 0.21)."""
  i = frame(t)
  scc = 22 <= i < 32 or 54 <= i < 60 or (60 <= i < 90 and i % 2 == 0)
  if leaves is not None and t >= leaves - 1e-9:
    tau = t - leaves
    return {"track": 7296, "x": 9.4 + 0.5 * tau + 0.105 * tau ** 2, "v": 0.5 + 0.21 * tau, "y": 0.1}
  return {"track": SCC if scc else 7296, "x": 9.3 if scc else 9.4, "v": 0.0, "y": 0.1}


@pytest.mark.parametrize("leaves", [None, 6.0])
def test_5_standing_by_turns_never_follows_or_sounds(monkeypatch, leaves):
  lead = functools.partial(standing_by_turns, leaves=leaves)
  rows, base = drive_both(monkeypatch, lead=lead, model=path(9.0), seconds=14.0)
  assert rows == base
  if leaves is None:
    assert set(states(rows)) == {NONE} and all(r["stop"] for r in rows) and sounds(rows) == []
  else:  # it left on 7296 after standing on it 1.5 s: following in its frame, as before
    k = confirm_frame(lead, LEAD_GO_ALERT_DEPARTURE_MPS, 9.4)
    assert lg.first(rows, lambda r: r["lg"] == FOLLOWING) == k - 22 and sounds(rows) == [EN.kovaLeadGo]  # KOVA kova_jamfix_1223 A: 1.5 m


# --- 6. a number changing every frame with the SCC point in it (test_lead_go_1207 'track'): no 0.05 s following ----------------------

@pytest.mark.parametrize("stood_on", [SCC, 3015])
@pytest.mark.parametrize("path_end", [6.2, 2.8])
def test_6_a_number_flickering_with_the_scc_point_never_follows(monkeypatch, stood_on, path_end):
  def lead(t):
    ld = lg.scene_lead(t, track=stood_on)
    if t >= lg.T_DEP + 1.0 - 1e-9:  # from 1 s after it left: the SCC point and 3016 / 3017 by turns, every frame
      i = frame(t)
      ld["track"] = SCC if i % 2 == 0 else 3016 + (i // 2) % 2
    return ld
  model = lg.scene_model if path_end == 6.2 else path(2.8)
  rows, base = drive_both(monkeypatch, lead=lead, model=model)
  assert rows == base and FOLLOWING not in states(rows) and all(r["stop"] for r in rows)
  assert EN.kovaLeadGo not in sounds(rows)


# --- 7. a car without the SCC number: every frame as 95dc9f436 -----------------------------------------------------------------------

def radar_as_1831(t):
  """The 18:31 scene with a radar number (1219) where the SCC point stood: 1219 -> 1220 further on (radar numbers)."""
  ld = scc_to_radar(t)
  if ld["track"] == SCC:
    ld["track"] = 1219
  return ld


SCENES = {
  "0749": (lg.scene_lead, lg.scene_model), "0749_stop": (lg.scene_lead, th.STOP_ONLY), "wide": (gob.WIDE, path(3.5)),
  "wide_4.0": (gob.WIDE, path(4.0)), "1919": (th.renumbered, lg.scene_model), "flicker_2.8": (gob.flicker, path(2.8)),
  "two_metres": (gob.two_metres_then_renumbered, path(3.5)), "renumbered_4.5": (gob.renumbered_as_it_leaves, path(4.5)),
  "slow_0.4": (th.steady_lead(0.4), lg.scene_model), "1831_radar_numbers": (radar_as_1831, path(9.09)),
}


@pytest.mark.parametrize("scene", sorted(SCENES))
def test_7_without_the_scc_number_every_frame_as_95dc9f436(monkeypatch, scene):
  lead, model = SCENES[scene]
  rows, base = drive_both(monkeypatch, lead=lead, model=model, seconds=12.0)
  assert rows == base
  rows_c, base_c = drive_both(monkeypatch, P.moreRelaxed, lead=lead, model=model, seconds=12.0, closed=True)
  assert rows_c == base_c


def test_7_the_evidence_without_the_scc_number_is_lead_departure():
  rnd = random.Random(1223)
  for _ in range(300):
    new, old = NEW(LEAD_GO_DEPARTURE_M, LEAD_GO_ALERT_DEPARTURE_MPS), LeadDeparture(LEAD_GO_DEPARTURE_M, LEAD_GO_ALERT_DEPARTURE_MPS)
    d, track = rnd.uniform(5.0, 25.0), 1
    for i in range(80):
      if rnd.random() < 0.1:
        track = rnd.choice((1, 2, 3, 4))
      d = max(0.5, d + rnd.choice((-0.6, -0.4, 0.0, 0.0, 0.05, 0.3, 0.6)))
      seen = None if rnd.random() < 0.05 else LeadObservation(track, d, rnd.choice((0.0, 0.0, 0.2, 0.4, 0.6, 1.2)), T0 + i * DT_NS)
      standing = rnd.random() > 0.05
      new.observe(seen, standing)
      old.observe(seen, standing)
      assert (new.track, new.stopped_since, new.moving_since, new.baseline_distance, new.armed, new.confirmed) == \
             (old.track, old.stopped_since, old.moving_since, old.baseline_distance, old.armed, old.confirmed)


# --- 8. the rule on the evidence alone, the values, the other evidences, the words ----------------------------------------------------

def obs(i, track, d, v=0.0):
  return LeadObservation(track, d, v, T0 + i * DT_NS)


def stood(dep, track, d, frames=11):
  for i in range(frames):
    dep.observe(obs(i, track, d), True)
  return frames


def test_8_the_rule_on_the_evidence():
  # the SCC point -> a radar number at most 0.5 m nearer: goes on (the stand and its time kept, still standing)
  dep = NEW(LEAD_GO_DEPARTURE_M, LEAD_GO_ALERT_DEPARTURE_MPS)
  i = stood(dep, SCC, 10.0)
  assert dep.armed and dep.baseline_distance == 10.0
  dep.observe(obs(i, 1220, 10.0 - LEAD_GO_ALERT_SAME_LEAD_M + 0.1), True)
  assert dep.baseline_distance == pytest.approx(9.6) and dep.stopped_since == T0 and not dep.follow_farther
  # then 1220 -> 1221 further on (radar numbers): from the start, as before
  dep.observe(obs(i + 1, 1221, 10.5), True)
  assert dep.baseline_distance is None and dep.stopped_since == T0 + (i + 1) * DT_NS
  # more than 0.5 m nearer, a radar number to the SCC point, the SCC point lost: from the start
  for first, second, d2 in ((SCC, 1220, 10.0 - LEAD_GO_ALERT_SAME_LEAD_M - 0.1), (1220, SCC, 10.0), (SCC, None, None)):
    dep = NEW(LEAD_GO_DEPARTURE_M, LEAD_GO_ALERT_DEPARTURE_MPS)
    i = stood(dep, first, 10.0)
    dep.observe(None if second is None else obs(i, second, d2), True)
    assert dep.baseline_distance is None
    assert dep.stopped_since == (None if second is None else T0 + i * DT_NS)
  # leaving: the SCC point stood 6.7 m, 1220 first seen leaving at 8.6 m: confirmed 3 m beyond 6.7 m at 0.5 m/s for 0.25 s on 1220
  dep = NEW(LEAD_GO_DEPARTURE_M, LEAD_GO_ALERT_DEPARTURE_MPS)
  i = stood(dep, SCC, 6.7)
  ks = [j for j in range(40) if 8.6 + 0.07 * j >= 6.7 + LEAD_GO_DEPARTURE_M]
  for j in range(40):
    dep.observe(obs(i + j, 1220, 8.6 + 0.07 * j, 1.0 + 0.035 * j), True)
    assert dep.confirmed == (j >= ks[0] + CONFIRM)
  assert dep.track.track_id == 1220


def test_8_the_values_and_the_other_evidences():
  assert SCC_TRACK_ID == 0x7F0001A0 == 2130706848 and LEAD_GO_ALERT_SAME_LEAD_M == 0.5
  prof = LaunchProfile(LAUNCH_PROFILE[P.standard])
  same = prof.lead_go_same_departure
  assert isinstance(same, LeadDeparture) and (same.min_departure_m, same.min_departure_mps, same.follow_farther) == (3.0, 0.5, False)
  alert, former, launch = prof.lead_go_alert_departure, prof.lead_go_departure, prof.departure
  assert type(alert) is LeadDeparture and (alert.min_departure_m, alert.min_departure_mps, alert.follow_farther) == (3.0, 0.5, True)
  assert type(former) is LeadDeparture and (former.min_departure_m, former.min_departure_mps, former.follow_farther) == \
         (LEAD_GO_DEPARTURE_M, LEAD_GO_DEPARTURE_MPS, False)
  assert type(launch) is LeadDeparture and (launch.min_departure_m, launch.min_departure_mps, launch.follow_farther) == \
         (MIN_DEPARTURE_M, MIN_DEPARTURE_MPS, False)


def test_8_the_same_number_evidence_is_the_new_one():
  assert type(LaunchProfile(LAUNCH_PROFILE[P.standard]).lead_go_same_departure) is lp.SameLeadDeparture
  assert lp.SCC_TRACK_ID == SCC_TRACK_ID


def test_8_the_words():
  doc = lp.__doc__
  assert "kova_leadscc_1223" in doc and "14:52:24 'B'" in doc and "18:31:50" in doc and "2130706848" in doc
  lines = (gob.REPO / "docs/kovapilot/KOVA_PARAMS.md").read_text(encoding="utf-8").splitlines()
  en = next(ln for ln in lines if ln.startswith("- Following a lead that leaves while the model says stop"))
  ko = next(ln for ln in lines if ln.startswith("- 앞차가 떠났는데 모델이 '서라'일 때"))
  assert "the stock camera SCC point becoming a radar number at most 0.5 m nearer" in en and "14:52:24 'B'" in en
  assert "순정 카메라 SCC 고정 번호에서 0.5 m 넘게 가깝지 않은 레이더 번호로 바뀜만 이어 봄" in ko and "14:52:24 'B'" in ko
  assert "over 5 m/s for 0.2 s" not in en and "5 m/s 넘게 0.2초" not in ko
