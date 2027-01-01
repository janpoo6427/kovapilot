"""KOVA kova_boostgo_1224 (janpoo 2026-12-24 09:13:50 message 1585450396409790485 '가속시 균일하지 않고 붕붕붕', 09:39:09 message
1585456767293464701 '정차 재출발에 정체 구간에 재출발을 안하는데??', 10:42:33 message 1585472719569424448 '1. A 2. A', 11:15:52 message
1585481107388768317 '1번은 붕붕붕 또는 붕끽이 없게 자연스럽게 연결되었으면해'):
① follow_boost (kovapilot/longitudinal/follow_boost.py) keeps on a margin (the model candidate -0.05, the lead -0.1 m/s^2) and goes out
three ways: at FOLLOW_BOOST_JERK when the lead no longer pulls away, at FOLLOW_BOOST_OUT_JERK on a slight slowing (the lead -0.3 to -0.1,
the model -0.3 to -0.05, the gap inside the following distance), in that frame at every other door (not enabled, a hold, the model's
stop, slow, numbers not fit, no lead, the lead or the model braking past -0.3;
③ below, kova_boostgo2_1224: the radar mark alone missing goes out at FOLLOW_BOOST_OUT_JERK). ② following the lead off (launch_profile.py
lead_go_follow_departure) also
counts a lead that rolls on without standing: from its distance in the frame we first stood, 1.5 m beyond at 1.0 m/s for 0.25 s
(lead_restart.LeadDeparture rolling_baseline). The scenes are numbers: seconds, metres, m/s, m/s^2. Every other evidence (the alert,
the launch wait, the same number's, the creep) is compared side by side with the code before (rolling_baseline off / the former class).
KOVA: ① 붕붕 A(유지 문 여유·빠짐 세 갈래 — 더는 안 멀어짐 0.5 m/s³·살짝 줄임 1.0 m/s³·그 장 0) · ② 재출발 A(우리가 선 때 거리
+ 1.5 m·1.0 m/s·0.25초) 새 시험 — 옛 시험은 손 0."""
import random
from math import nan
from types import SimpleNamespace

import pytest

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.longitudinal import follow_boost as fbm
from openpilot.kovapilot.longitudinal import launch_profile as lp
from openpilot.kovapilot.longitudinal import lead_restart as lr
from openpilot.kovapilot.longitudinal.follow_boost import FOLLOW_BOOST, FOLLOW_BOOST_JERK, FollowBoost, following_distance, follow_boost_values
from openpilot.kovapilot.longitudinal.launch_profile import LeadGoState, SameLeadDeparture
from openpilot.kovapilot.longitudinal.lead_restart import (DEPARTURE_CONFIRM_NS, LEAD_GO_DEPARTURE_MPS,
                                                           LEAD_GO_FOLLOW_DEPARTURE_M, MAX_STOPPED_LEAD_SPEED_MPS, STABLE_STOP_NS,
                                                           LeadDeparture, LeadObservation)
from openpilot.kovapilot.tests import test_lead_go_1207 as lg

P = log.LongitudinalPersonality
LEVELS = (P.aggressive, P.standard, P.relaxed, P.moreRelaxed)
DT = 0.05
FOLLOWING, DEPARTED, NONE = LeadGoState.following, LeadGoState.departed, LeadGoState.none


# ======================================= ① follow_boost =======================================================

def fb_lead(d=40.0, v=14.0, a=0.8, prob=0.99, radar=True, present=True):
  return SimpleNamespace(present=present, radar=radar, dRel=d, vLead=v, aLeadK=a, modelProb=prob)


def step(fb, **kw):
  args = {"enabled": True, "lead": fb_lead(), "v_ego": 10.0, "a_e2e": 0.0, "should_stop_e2e": False, "held": False,
          "personality": P.standard}
  args.update(kw)
  return fb.update(**args)


def boosted(level=P.standard, n=100):
  """On and settled: the model candidate 0.0, the lead 4 m/s faster speeding up 0.8 m/s^2, 40 m ahead (boost = the level's bias)."""
  fb = FollowBoost(DT)
  for _ in range(n):
    step(fb, personality=level)
  assert fb.active and fb.boost == pytest.approx(follow_boost_values(level)[0])
  return fb


def releasing(level=P.standard, frames=1):
  fb = boosted(level)
  for _ in range(frames):
    step(fb, lead=fb_lead(v=10.1), personality=level)  # the lead 0.1 m/s faster: no longer pulls away
  assert not fb.active and fb.boost > 0.0
  return fb


def test_values():
  # the hold margins, the brake thresholds and the out jerk are new, every other number as before (the start door, the table, the jerk)
  assert (fbm.HOLD_MODEL_ACCEL, fbm.HOLD_LEAD_ACCEL) == (-0.05, -0.1)
  assert (fbm.MODEL_BRAKE_ACCEL, fbm.LEAD_BRAKE_ACCEL, fbm.FOLLOW_BOOST_OUT_JERK) == (-0.3, -0.3, 1.0)
  assert (fbm.START_MODEL_ACCEL, fbm.START_REL_SPEED, fbm.START_LEAD_ACCEL, fbm.HOLD_REL_SPEED) == (0.0, 0.5, 0.2, 0.2)
  assert (FOLLOW_BOOST_JERK, fbm.MIN_SPEED, fbm.LEAD_PROB) == (0.5, 2.0, 0.5)
  assert FOLLOW_BOOST == {P.aggressive: (0.20, 0.15), P.standard: (0.15, 0.10), P.relaxed: (0.12, 0.10), P.moreRelaxed: (0.10, 0.10)}


@pytest.mark.parametrize("level", LEVELS)
def test_on_it_keeps_on_the_margin(level):
  """On: the model candidate -0.03 and the lead -0.05 m/s^2 keep it (the boost follows its target as before)."""
  bias, share = follow_boost_values(level)
  fb = boosted(level)
  for _ in range(20):
    out = step(fb, a_e2e=-0.03, lead=fb_lead(a=-0.05), personality=level)
  assert fb.active and out == pytest.approx(-0.03 + bias + share * -0.03)


def close_lead(level=P.standard):
  return fb_lead(d=following_distance(10.0, 10.6, level) - 0.5, v=10.6)  # inside the gap level's following distance


SOFT = [({"a_e2e": -0.06}, -0.06), ({"a_e2e": -0.1}, -0.1), ({"a_e2e": -0.3}, -0.3), ({"lead": fb_lead(a=-0.15)}, 0.0),
        ({"lead": fb_lead(a=-0.2)}, 0.0), ({"lead": fb_lead(a=-0.3)}, 0.0), ({"lead": "close"}, 0.0)]


@pytest.mark.parametrize("kw,a", SOFT)
@pytest.mark.parametrize("level,frames", [(P.aggressive, 4), (P.standard, 3)])
def test_a_slight_slowing_goes_out_at_the_out_jerk(kw, a, level, frames):
  """On: the model -0.06 / -0.1 / -0.3 (the edge, still slight), the lead -0.15 / -0.2 / -0.3 or the gap inside the following distance:
  FOLLOW_BOOST_OUT_JERK x dt less every frame (or the target if lower), 0 within 0.2 s (aggressive 0.20) / 0.15 s (standard 0.15)."""
  kw = {"lead": close_lead(level)} if kw.get("lead") == "close" else kw
  bias, share = follow_boost_values(level)
  fb = boosted(level)
  outs, want, b = [], [], bias
  for _ in range(frames + 2):
    outs.append(step(fb, personality=level, **kw))
    b = max(0.0, min(bias + share * a, b - fbm.FOLLOW_BOOST_OUT_JERK * DT))
    want.append(a + b)
  assert outs == pytest.approx(want, abs=1e-9) and not fb.active
  assert fb.boost <= 1e-9 and outs[frames - 1] == pytest.approx(a, abs=1e-9) and outs[frames - 2] > a + 1e-6


@pytest.mark.parametrize("kw,a", [({"a_e2e": -0.35}, -0.35), ({"a_e2e": -0.31}, -0.31), ({"lead": fb_lead(a=-0.35)}, 0.0),
                                  ({"lead": fb_lead(a=-0.5)}, 0.0)])
@pytest.mark.parametrize("state", ["on", "releasing", "slight"])
def test_past_the_brake_thresholds_it_drops_in_that_frame(kw, a, state):
  """The model or the lead braking past -0.3: the boost goes in that frame - on, going out, or already going out on a slight slowing."""
  fb = boosted() if state == "on" else releasing()
  if state == "slight":
    step(fb, a_e2e=-0.1)
    assert fb.boost > 0.0
  assert step(fb, **kw) == a and fb.boost == 0.0 and not fb.active


def test_a_slight_slowing_then_the_start_door_rises_from_where_it_is():
  fb = boosted()
  assert step(fb, lead=fb_lead(a=-0.2)) == pytest.approx(0.10)  # 0.15 - 1.0 x 0.05
  assert step(fb) == pytest.approx(0.10 + FOLLOW_BOOST_JERK * DT) and fb.active  # the start door: up from 0.10, at the jerk limit


def test_after_going_out_to_0_no_start_for_a_second():
  """2nd round (the parent 11:22 (라)): gone out to 0 (the lead no longer pulling away / a slight slowing), the start door open again
  starts it only RESTART_WAIT_S (1.0 s) later; after a drop in that frame at once (test_follow_boost_1216 as it is)."""
  assert fbm.RESTART_WAIT_S == 1.0
  n = int(round(fbm.RESTART_WAIT_S / DT))
  for kw in ({"lead": fb_lead(v=10.1)}, {"a_e2e": -0.1}, {"lead": fb_lead(a=-0.2)}):
    fb = boosted()
    while fb.boost > 0.0 or fb.active:  # out to 0
      step(fb, **kw)
    outs = [step(fb) for _ in range(n + 1)]
    assert outs[:-1] == [0.0] * n and outs[-1] == pytest.approx(FOLLOW_BOOST_JERK * DT)
  fb = boosted()
  assert step(fb, lead=fb_lead(a=-0.5)) == 0.0
  assert step(fb) == pytest.approx(FOLLOW_BOOST_JERK * DT)  # a drop in that frame: may start again at once
  fb = releasing(frames=2)
  assert step(fb) == pytest.approx(0.10 + FOLLOW_BOOST_JERK * DT)  # not yet out: up from where it is, no wait


def test_a_slight_slowing_keeps_at_most_0_02_mps():
  """[셈] the most of the boost a slight slowing keeps: aggressive 0.20 out at 1.0 m/s^3 - 0.2 s, at most 0.02 m/s less slowing."""
  fb = boosted(P.aggressive)
  kept = []
  for _ in range(10):
    step(fb, a_e2e=-0.1, personality=P.aggressive)
    kept.append(fb.boost)
  assert sum(kept) * DT <= 0.02 and next(k for k, b in enumerate(kept) if b <= 1e-9) * DT <= 0.2 - DT + 1e-9


@pytest.mark.parametrize("level,seconds", [(P.aggressive, 0.4), (P.standard, 0.3), (P.relaxed, 0.24), (P.moreRelaxed, 0.2)])
def test_the_lead_no_longer_pulling_away_goes_out_at_the_jerk(level, seconds):
  """vLead - vEgo 0.1 (under the hold 0.2): FOLLOW_BOOST_JERK x dt less every frame, 0 within 0.3 s (standard) / 0.4 s (aggressive)."""
  bias, _ = follow_boost_values(level)
  fb = boosted(level)
  outs = [step(fb, lead=fb_lead(v=10.1), personality=level) for _ in range(12)]
  want = [max(0.0, bias - FOLLOW_BOOST_JERK * DT * (k + 1)) for k in range(12)]
  assert outs == pytest.approx(want, abs=1e-9)
  gone = next(k for k, o in enumerate(outs) if o <= 1e-9)
  assert (gone + 1) * DT == pytest.approx(seconds, abs=DT / 2 + 1e-9)
  assert all(o >= 0.0 for o in outs)


def test_back_on_while_going_out_rises_from_where_it_is():
  """Going out (0.15 -> 0.10 in 2 frames), the start door opens again: from 0.10 at the jerk limit (not from 0)."""
  fb = releasing(frames=2)
  assert fb.boost == pytest.approx(0.10)
  assert step(fb) == pytest.approx(0.10 + FOLLOW_BOOST_JERK * DT) and fb.active
  assert step(fb) == pytest.approx(0.15)  # the target (bias 0.15 at a_e2e 0.0)


def test_going_out_the_hold_door_alone_does_not_bring_it_back():
  """Going out, the lead 0.3 m/s faster (the hold's 0.2 passes, the start's 0.5 does not): it goes on going out."""
  fb = releasing()
  outs = [step(fb, lead=fb_lead(v=10.3, a=0.05)) for _ in range(6)]
  assert outs == pytest.approx([0.10, 0.075, 0.05, 0.025, 0.0, 0.0], abs=1e-9) and not fb.active


SAFETY = [
  {"enabled": False},
  {"held": True},                     # a speed cap, curve or lane change
  {"should_stop_e2e": True},
  {"v_ego": 1.5},                     # slow: the launch profile's
  {"v_ego": nan},
  {"a_e2e": -0.35},                   # the model brakes (past MODEL_BRAKE_ACCEL)
  {"lead": None},
  {"lead": fb_lead(present=False)},
  {"lead": fb_lead(radar=False)},
  {"lead": fb_lead(d=nan)},
  {"lead": fb_lead(v=nan)},
  {"lead": fb_lead(a=nan)},
  {"lead": fb_lead(prob=nan)},
  {"lead": fb_lead(d=0.0)},
  {"lead": fb_lead(d=-1.0)},
  {"lead": fb_lead(prob=0.3)},
  {"lead": fb_lead(a=-0.35)},         # the lead brakes (past LEAD_BRAKE_ACCEL)
]


@pytest.mark.parametrize("kw", SAFETY)
@pytest.mark.parametrize("state", ["on", "releasing"])
def test_every_other_door_drops_it_in_that_frame(kw, state):
  fb = boosted() if state == "on" else releasing()
  a = kw.get("a_e2e", 0.0)
  if kw.get("lead") is not None and kw["lead"].present and not kw["lead"].radar:
    # KOVA kova_boostgo2_1224 (janpoo 12/24 12:12:43 '2. B'): the radar mark alone missing now goes out at FOLLOW_BOOST_OUT_JERK (was:
    # in that frame). KOVA: 레이더 표시만 빠짐 = 1.0 m/s³ 로 내림(전: 그 장 0)
    before = fb.boost
    assert step(fb, **kw) == pytest.approx(a + before - fbm.FOLLOW_BOOST_OUT_JERK * DT) and not fb.active
    return
  assert step(fb, **kw) == a and fb.boost == 0.0 and not fb.active


@pytest.mark.parametrize("kw", [{"a_e2e": -0.03}, {"lead": fb_lead(a=0.15)}, {"lead": fb_lead(v=10.4)}, {"lead": fb_lead(a=-0.05)}])
def test_the_start_door_is_as_before(kw):
  """A new instance: the model -0.03, the lead 0.15 m/s^2 or 0.4 m/s faster never start it (0.0 / 0.2 / 0.5 as before)."""
  fb = FollowBoost(DT)
  a = kw.get("a_e2e", 0.0)
  assert all(step(fb, **kw) == a for _ in range(50)) and fb.boost == 0.0
  fb2 = FollowBoost(DT)
  assert step(fb2) == pytest.approx(FOLLOW_BOOST_JERK * DT)  # the start door as before: in at the jerk limit


@pytest.mark.parametrize("level", LEVELS)
def test_never_below_the_model_nor_over_its_share(level):
  """A walk around the doors (seed 1224, 4000 frames): always a_e2e <= out <= a_e2e + bias + share x a_e2e, the rise at most the jerk."""
  rng = random.Random(1224)
  bias, share = follow_boost_values(level)
  fb = FollowBoost(DT)
  prev = 0.0
  for _ in range(4000):
    a_e2e = rng.choice([-0.1, -0.06, -0.04, -0.01, 0.0, 0.02, 0.3])
    lead = fb_lead(d=rng.choice([5.0, 40.0, 40.0, 40.0]), v=10.0 + rng.choice([0.1, 0.3, 0.6, 2.0]),
                   a=rng.choice([-0.3, -0.12, -0.05, 0.1, 0.3]))
    out = step(fb, a_e2e=a_e2e, lead=lead, personality=level, held=rng.random() < 0.02)
    assert a_e2e <= out <= a_e2e + bias + share * a_e2e + 1e-12
    assert fb.boost - prev <= FOLLOW_BOOST_JERK * DT + 1e-12
    prev = fb.boost


def test_the_gap_case_is_inside():
  assert following_distance(10.0, 10.6, P.standard) - 0.5 > 1.0


def test_the_jerk_down_is_only_for_the_lead_no_longer_pulling_away():
  """The same frames, the lead 0.1 m/s faster: down at the jerk; the lead -0.5 m/s^2 (test_follow_boost_1216's): 0 at once."""
  slow, fast = releasing(), boosted()
  assert slow.boost == pytest.approx(0.125)
  assert step(fast, lead=fb_lead(a=-0.5)) == 0.0 and fast.boost == 0.0


# ======================================= ② the rolling lead ====================================================

T0 = 1_000_000_000
DT_NS = 50_000_000
CONFIRM = DEPARTURE_CONFIRM_NS // DT_NS


def rolling(v_of_t=None, d0=4.2, seconds=8.0):
  """(distance, speed) per 20 Hz frame from the frame we stood: a lead rolling 0.4 -> 0.9 m/s over 2 s, then 0.3 m/s^2 more
  (1.0 m/s at 2.33 s) - log 0000085a 09:36~37 kind: it never stands (0.25 m/s or less)."""
  v_of_t = v_of_t or (lambda t: 0.4 + 0.25 * t if t < 2.0 else 0.9 + 0.3 * (t - 2.0))
  out, x = [], d0
  for i in range(int(round(seconds / DT))):
    v = v_of_t(i * DT)
    out.append((x, v))
    x += v * DT
  return out


def observe_all(dep, samples, track=2086):
  rows = []
  for i, s in enumerate(samples):
    if s is None:
      dep.observe(None, True)
    else:
      dep.observe(LeadObservation(s[2] if len(s) > 2 else track, s[0], s[1], T0 + i * DT_NS), True)
    rows.append((dep.confirmed, dep.armed))
  return rows


def first_both(samples, base):
  return next(i for i, s in enumerate(samples) if s is not None and s[0] - base >= LEAD_GO_FOLLOW_DEPARTURE_M and
              s[1] >= LEAD_GO_DEPARTURE_MPS)


def follow_evidence(rolling_baseline=True):
  return LeadDeparture(LEAD_GO_FOLLOW_DEPARTURE_M, LEAD_GO_DEPARTURE_MPS, rolling_baseline=rolling_baseline)


def test_the_instances():
  profile = lp.LaunchProfile(lg.LAUNCH_PROFILE[P.standard])
  assert profile.lead_go_follow_departure.rolling_baseline
  assert not any(d.rolling_baseline for d in (profile.departure, profile.lead_go_departure, profile.lead_go_alert_departure,
                                              profile.lead_go_same_departure))
  assert not LeadDeparture().rolling_baseline
  assert (LEAD_GO_FOLLOW_DEPARTURE_M, LEAD_GO_DEPARTURE_MPS, DEPARTURE_CONFIRM_NS, STABLE_STOP_NS) == (1.5, 1.0, 250_000_000, 500_000_000)


def test_a_rolling_lead_confirms_beyond_where_it_was_when_we_stood():
  """Both 1.5 m beyond its distance in the frame we stood and 1.0 m/s, then 0.25 s: confirmed (none before); armed never."""
  samples = rolling()
  rows = observe_all(follow_evidence(), samples)
  k = first_both(samples, samples[0][0]) + CONFIRM
  assert [c for c, _ in rows].index(True) == k and all(rows[i][0] for i in range(k, len(rows)))
  assert not any(armed for _, armed in rows)
  # the numbers of the scene: 1.5 m was gone at 0.9-1.0 m/s already, 1.0 m/s at frame 47 (2.35 s), confirmed 2.6 s after we stood
  assert k * DT == pytest.approx(2.6, abs=1e-9)
  # the former evidence (rolling_baseline off) never counts it
  assert not any(c for c, _ in observe_all(follow_evidence(False), samples))


def test_under_1_mps_it_never_confirms():
  samples = rolling(lambda t: min(0.95, 0.4 + 0.25 * t), seconds=20.0)
  assert not any(c for c, _ in observe_all(follow_evidence(), samples))
  # 1.0 m/s and more but not yet 1.5 m on: stands again 1.4 m on (it is the armed way from there)
  short = rolling(lambda t: 1.2, seconds=1.0) + [(4.2 + 1.4, 0.0)] * 20
  assert not any(c for c, _ in observe_all(follow_evidence(), short))


def test_a_new_number_or_a_lost_lead_starts_over():
  samples = rolling()
  renumbered = [(d, v, 2086 if i < 30 else 2087) for i, (d, v) in enumerate(samples)]
  assert not any(c for c, _ in observe_all(follow_evidence(), renumbered))
  lost = [None if i == 30 else s for i, s in enumerate(samples)]
  assert not any(c for c, _ in observe_all(follow_evidence(), lost))
  # no lead in the frame we stood: nothing to count from (the armed way alone)
  late = [None] + samples[1:]
  assert not any(c for c, _ in observe_all(follow_evidence(), late))


def test_a_lead_standing_later_counts_from_its_stand():
  """Rolling 0.6 m/s for 1 s, standing 0.6 s (armed at 0.5 s: where it stands is the baseline), then 1.2 m/s."""
  def v(t):
    return 0.6 if t < 1.0 else (0.0 if t < 1.6 else 1.2)
  samples = rolling(v, seconds=6.0)
  rows = observe_all(follow_evidence(), samples)
  stand = samples[int(round(1.0 / DT)) + 1][0]
  k = first_both(samples, stand) + CONFIRM
  assert [c for c, _ in rows].index(True) == k
  assert k > first_both(samples, samples[0][0]) + CONFIRM  # later than the baseline of the frame we stood would give
  assert [a for _, a in rows].index(True) == int(round(1.0 / DT)) + STABLE_STOP_NS // DT_NS  # stood from frame 20, armed 0.5 s on


# --- the former class verbatim (2587fa15a lead_restart.LeadDeparture / launch_profile.SameLeadDeparture) ---------------

class FormerLeadDeparture:
  def __init__(self, min_departure_m=lr.MIN_DEPARTURE_M, min_departure_mps=lr.MIN_DEPARTURE_MPS, follow_farther=False):
    self.min_departure_m = min_departure_m
    self.min_departure_mps = min_departure_mps
    self.follow_farther = follow_farther
    self.reset()

  def reset(self):
    self.track = None
    self.stopped_since = None
    self.moving_since = None
    self.baseline_distance = None
    self.armed = False

  def observe(self, lead, standing):
    if lead is None:
      self.track = None
      self.stopped_since = self.moving_since = self.baseline_distance = None
      return
    if self.track is None or lead.track_id != self.track.track_id:
      if not (self.follow_farther and self.track is not None and lead.distance_m >= self.track.distance_m - lr.LEAD_GO_ALERT_SAME_LEAD_M):
        self.stopped_since = self.moving_since = None
        self.baseline_distance = None
    elif lead.sample_ns <= self.track.sample_ns:
      return
    self.track = lead
    if standing and abs(lead.speed_mps) <= MAX_STOPPED_LEAD_SPEED_MPS:
      if self.stopped_since is None:
        self.stopped_since = lead.sample_ns
      if lead.sample_ns - self.stopped_since >= STABLE_STOP_NS:
        self.armed = True
        self.baseline_distance = lead.distance_m
      self.moving_since = None
    else:
      self.stopped_since = None
      if (self.baseline_distance is not None and lead.distance_m - self.baseline_distance >= self.min_departure_m and
          lead.speed_mps >= self.min_departure_mps):
        if self.moving_since is None:
          self.moving_since = lead.sample_ns
      else:
        self.moving_since = None

  @property
  def moving(self):
    return self.track is not None and self.moving_since is not None

  @property
  def confirmed(self):
    return self.moving and self.track.sample_ns - self.moving_since >= DEPARTURE_CONFIRM_NS


class FormerSameLeadDeparture(FormerLeadDeparture):
  def observe(self, lead, standing):
    self.follow_farther = (lead is not None and self.track is not None and self.track.track_id == lp.SCC_TRACK_ID and
                           lead.track_id != lp.SCC_TRACK_ID)
    super().observe(lead, standing)
    self.follow_farther = False


def walk(seed, n=3000):
  rng = random.Random(seed)
  d, track, out = 8.0, 100, []
  for i in range(n):
    r = rng.random()
    if r < 0.03:
      out.append(None)
      continue
    if r < 0.06:
      track = rng.choice([track + 1, lp.SCC_TRACK_ID, 100])
    v = rng.choice([0.0, 0.0, 0.1, 0.3, 0.6, 0.9, 1.1, 1.6])
    d = max(0.5, d + v * DT + rng.choice([0.0, 0.0, -0.3, 0.4]))
    if rng.random() < 0.02:
      d = 8.0
    sample = T0 + i * DT_NS - (DT_NS if rng.random() < 0.02 else 0)  # now and then an old sample
    out.append((LeadObservation(track, d, v, sample), rng.random() < 0.9))
  return out


def state(dep):
  return (dep.track, dep.stopped_since, dep.moving_since, dep.baseline_distance, dep.armed, dep.moving, dep.confirmed)


@pytest.mark.parametrize("args", [(), (lr.LEAD_GO_DEPARTURE_M, lr.LEAD_GO_DEPARTURE_MPS),
                                  (lr.LEAD_GO_DEPARTURE_M, lr.LEAD_GO_ALERT_DEPARTURE_MPS, True),
                                  (LEAD_GO_FOLLOW_DEPARTURE_M, LEAD_GO_DEPARTURE_MPS)])
@pytest.mark.parametrize("seed", [1, 2, 3])
def test_every_evidence_without_it_is_as_before(args, seed):
  """The launch wait (no arguments), the alert's, the alert-only's (follow_farther) and rolling_baseline off: every frame's state
  the same as the former class on a walk of numbers, losses, renumbers and old samples."""
  new, old = LeadDeparture(*args), FormerLeadDeparture(*args)
  for item in walk(seed):
    lead, standing = (None, True) if item is None else item
    new.observe(lead, standing)
    old.observe(lead, standing)
    assert state(new) == state(old)
    if lead is not None and lead.track_id == 100 and lead.distance_m == 8.0 and standing:
      new.reset()
      old.reset()


@pytest.mark.parametrize("seed", [4, 5])
def test_the_same_number_evidence_is_as_before(seed):
  new, old = SameLeadDeparture(lr.LEAD_GO_DEPARTURE_M, lr.LEAD_GO_ALERT_DEPARTURE_MPS), \
    FormerSameLeadDeparture(lr.LEAD_GO_DEPARTURE_M, lr.LEAD_GO_ALERT_DEPARTURE_MPS)
  assert not new.rolling_baseline
  for item in walk(seed):
    lead, standing = (None, True) if item is None else item
    new.observe(lead, standing)
    old.observe(lead, standing)
    assert state(new) == state(old)


# --- the launch profile (planner + LaunchRuntime, open loop: we stand) -------------------------------------------

def scene(samples, track=2086, y=0.0, prob=0.9):
  def lead(t):
    i = min(int(round(t / DT_MDL)), len(samples) - 1)
    s = samples[i]
    if s is None:
      return None
    return {"track": s[2] if len(s) > 2 else track, "x": s[0], "v": s[1], "y": y, "prob": prob}
  return lead


def model_path(end, since=0.0):
  def m(t, v):
    return True, 0.02, end if t >= since else 2.0  # the model says stop; its path 10 s ahead `end` m/s from `since`
  return m


def base_departure(*args, **kwargs):
  kwargs.pop("rolling_baseline", None)
  return LeadDeparture(*args, **kwargs)


def as_before(fn):
  """The run with following's former evidence (rolling_baseline off) - the code before kova_boostgo_1224."""
  mp = pytest.MonkeyPatch()
  mp.setattr(lp, "LeadDeparture", base_departure)
  try:
    return fn()
  finally:
    mp.undo()


def states(rows):
  return [r["lg"] for r in rows]


@pytest.mark.parametrize("level", LEVELS)
def test_standing_the_model_saying_stop_its_path_going_follows_a_rolling_lead(level):
  samples = rolling(seconds=8.0)
  k = first_both(samples, samples[0][0]) + CONFIRM
  rows = lg.drive(level, lead=scene(samples), model=model_path(6.2), seconds=6.0)
  assert lg.first(rows, lambda r: r["lg"] == FOLLOWING) == k
  assert set(states(rows[:k])) == {NONE}
  # before: never (the lead never stood) - log 0000085a 09:36~37
  old = as_before(lambda: lg.drive(level, lead=scene(samples), model=model_path(6.2), seconds=6.0))
  assert set(states(old)) == {NONE}


def test_the_path_has_to_go_for_0_2_s_and_over_3_mps():
  samples = rolling(seconds=8.0)
  k = first_both(samples, samples[0][0]) + CONFIRM            # 2.6 s
  late = lg.drive(lead=scene(samples), model=model_path(6.2, since=2.5), seconds=6.0)
  assert lg.first(late, lambda r: r["lg"] == FOLLOWING) == int(round((2.5 + 0.2) / DT_MDL)) > k
  slow = lg.drive(lead=scene(samples), model=model_path(2.9), seconds=6.0)
  assert set(states(slow)) == {NONE}  # 10 s ahead under 3 m/s: no following (nor the alert: the lead never stood)


@pytest.mark.parametrize("case", ["renumbered", "lost", "beyond_20_m", "aside_1_2_m", "model_prob"])
def test_outside_the_observation_or_starting_over_never_follows(case):
  samples = rolling(seconds=8.0)
  kw = {}
  if case == "renumbered":
    samples = [(d, v, 2086 if i < 30 else 2087) for i, (d, v) in enumerate(samples)]
  elif case == "lost":
    samples = [None if i == 30 else s for i, s in enumerate(samples)]
  elif case == "beyond_20_m":
    samples = [(d + 16.0, v) for d, v in samples]  # 20.2 m when we stood
  elif case == "aside_1_2_m":
    kw["y"] = 1.2
  else:
    kw["prob"] = 0.4
  rows = lg.drive(lead=scene(samples, **kw), model=model_path(6.2), seconds=7.0)
  if case in ("beyond_20_m", "aside_1_2_m"):
    # KOVA kova_longdef2_0101: 옛 기대 '20 m 밖·옆 1.2 m 구르는 앞차 안 따라감' → 새 기대 '한 곳 넓은 칸(30 m·옆 1.8 m) 1.5 m 로
    # 같은 장에 따라감 — 대상 차는 12/31 부터 이 규칙' · 까닭 장푸님 16:11 글 1588454663777296435 · (라) 답 글 1588478856338079835
    assert lg.first(rows, lambda r: r["lg"] == FOLLOWING) == first_both(samples, samples[0][0]) + CONFIRM
    return
  assert FOLLOWING not in states(rows) and all(r["stop"] for r in rows)


@pytest.mark.parametrize("name", ["scene_lead", "leaving_1_2", "renumbered_1919", "rolling_stop_path", "standing_then_rolling"])
def test_the_other_scenes_are_as_before(name):
  """Every frame's lead go state, target and stop the same as before: the lead that stood first (the armed way), the 19:19
  renumbered lead, the rolling lead with the path not going (the alert only waits on a stand)."""
  from openpilot.kovapilot.tests import test_jamfix_1223 as jf
  from openpilot.kovapilot.tests import test_lead_go_thresholds_1216 as th
  runs = {
    "scene_lead": lambda: lg.drive(seconds=12.0),
    "leaving_1_2": lambda: lg.drive(lead=jf.leaving(1.2), model=jf.GO_PATH, seconds=10.0),
    "renumbered_1919": lambda: lg.drive(lead=th.renumbered, model=lg.scene_model),
    "rolling_stop_path": lambda: lg.drive(lead=scene(rolling(seconds=8.0)), model=model_path(2.0), seconds=8.0),
    "standing_then_rolling": lambda: lg.drive(lead=scene([(6.0, 0.0)] * 30 + rolling(seconds=6.0, d0=6.0)), model=model_path(6.2),
                                              seconds=7.0),
  }
  new, old = runs[name](), as_before(runs[name])
  assert [(r["lg"], r["a"], r["stop"]) for r in new] == [(r["lg"], r["a"], r["stop"]) for r in old]


def test_the_creep_is_as_before():
  """kova_jamfix_1223 ② (stand_creep.py): a standing lead 6.2 m ahead, the creep in, the same frames before and now."""
  from openpilot.kovapilot.tests import test_jamfix_1223 as jf
  new, old = jf.creep_drive(), as_before(jf.creep_drive)
  keys = ("t", "v", "d", "a", "stop", "lg", "creep", "end", "why")
  assert [tuple(r[k] for k in keys) for r in new] == [tuple(r[k] for k in keys) for r in old]
  assert any(r["creep"] for r in new)


# ======================================= ③ kova_boostgo2_1224: the radar mark alone missing ===================================
# janpoo 12/24 12:12:43 message 1585495411886526590 '2. B': the camera still sees the lead (present) but the radar mark alone is missing
# (radar False, the numbers fit, dRel over 0, probability 0.5 or more) - on or going out, out at FOLLOW_BOOST_OUT_JERK (was: in that
# frame); another out door in that frame wins; it never starts on such a frame. KOVA: 레이더 표시만 빠짐 = ㄴ(1.0 m/s³), 다른 ㄷ 이 이김.

OUT_STEP = fbm.FOLLOW_BOOST_OUT_JERK * DT  # 0.05 m/s^2 a frame


def radar_only(**kw):
  """The lead still seen (present) with the radar mark alone missing."""
  return fb_lead(radar=False, **kw)


def test_the_radar_mark_alone_missing_a_frame_goes_down_at_the_out_jerk():
  fb = boosted()
  assert step(fb, lead=radar_only()) == pytest.approx(0.15 - OUT_STEP) and fb.boost > 0.0 and not fb.active
  assert 0.15 - fb.boost <= fbm.FOLLOW_BOOST_OUT_JERK * DT + 1e-12


@pytest.mark.parametrize("level,seconds", [(P.aggressive, 0.2), (P.standard, 0.15), (P.relaxed, 0.15), (P.moreRelaxed, 0.1)])
def test_the_radar_mark_alone_missing_on_goes_out_within_0_25_s(level, seconds):
  """On (the bias at a_e2e 0.0), the radar mark missing frame after frame: FOLLOW_BOOST_OUT_JERK x dt less every frame, 0 in 0.2 s
  (aggressive 0.20) / 0.15 s (standard 0.15, relaxed 0.12) / 0.1 s (moreRelaxed 0.10)."""
  bias, _ = follow_boost_values(level)
  fb = boosted(level)
  outs = [step(fb, lead=radar_only(), personality=level) for _ in range(8)]
  assert outs == pytest.approx([max(0.0, bias - OUT_STEP * (k + 1)) for k in range(8)], abs=1e-9)
  gone = next(k for k, o in enumerate(outs) if o <= 1e-9)
  assert (gone + 1) * DT == pytest.approx(seconds, abs=1e-9) and seconds <= 0.25 and not fb.active


def test_the_radar_back_after_a_frame_with_the_start_door_rises_from_where_it_is():
  fb = boosted()
  assert step(fb, lead=radar_only()) == pytest.approx(0.10)
  assert step(fb) == pytest.approx(0.10 + FOLLOW_BOOST_JERK * DT) and fb.active  # the start door open: up from 0.10 at the jerk limit


def test_the_radar_back_after_a_frame_with_the_hold_door_alone_goes_on_down():
  fb = boosted()
  assert step(fb, lead=radar_only()) == pytest.approx(0.10)
  outs = [step(fb, lead=fb_lead(v=10.3, a=0.05)) for _ in range(5)]  # the hold's 0.2 m/s passes, the start's 0.5 does not
  assert outs == pytest.approx([0.075, 0.05, 0.025, 0.0, 0.0], abs=1e-9) and not fb.active


def test_the_radar_mark_alone_missing_to_0_then_no_start_for_a_second():
  n = int(round(fbm.RESTART_WAIT_S / DT))
  fb = boosted()
  while fb.boost > 0.0 or fb.active:  # out to 0 with the radar mark missing
    step(fb, lead=radar_only())
  outs = [step(fb) for _ in range(n + 1)]
  assert outs[:-1] == [0.0] * n and outs[-1] == pytest.approx(FOLLOW_BOOST_JERK * DT)


RADAR_ONLY_OUT = [
  {"lead": fb_lead(radar=False, present=False)},  # no lead at all
  {"lead": radar_only(prob=0.4)},
  {"lead": radar_only(a=-0.35)},                  # the lead brakes (past LEAD_BRAKE_ACCEL)
  {"lead": radar_only(), "a_e2e": -0.35},         # the model brakes (past MODEL_BRAKE_ACCEL)
  {"lead": radar_only(), "should_stop_e2e": True},
  {"lead": radar_only(), "held": True},
  {"lead": radar_only(), "enabled": False},
  {"lead": radar_only(d=nan)},
  {"lead": radar_only(v=nan)},
  {"lead": radar_only(a=nan)},
  {"lead": radar_only(prob=nan)},
  {"lead": radar_only(d=0.0)},
  {"lead": radar_only(), "v_ego": 1.5},
]


@pytest.mark.parametrize("kw", RADAR_ONLY_OUT)
@pytest.mark.parametrize("state", ["on", "releasing"])
def test_the_radar_mark_alone_missing_with_another_out_door_drops_it_in_that_frame(kw, state):
  fb = boosted() if state == "on" else releasing()
  a = kw.get("a_e2e", 0.0)
  assert step(fb, **kw) == a and fb.boost == 0.0 and not fb.active


@pytest.mark.parametrize("kw", [{"lead": radar_only(a=-0.2)}, {"lead": radar_only(a=-0.1)}, {"lead": radar_only(), "a_e2e": -0.1},
                                {"lead": radar_only(), "a_e2e": -0.3}, {"lead": "close"}])
def test_the_radar_mark_alone_missing_with_a_slight_slowing_or_close_is_the_out_jerk(kw):
  kw = dict(kw)
  if kw["lead"] == "close":
    kw["lead"] = fb_lead(d=following_distance(10.0, 10.6, P.standard) - 0.5, v=10.6, radar=False)
  fb = boosted()
  a = kw.get("a_e2e", 0.0)
  bias, share = follow_boost_values(P.standard)
  assert step(fb, **kw) == pytest.approx(a + min(bias + share * a, 0.15 - OUT_STEP)) and not fb.active


def test_the_radar_mark_alone_missing_never_starts_it():
  fb = FollowBoost(DT)
  assert all(step(fb, lead=radar_only()) == 0.0 for _ in range(50)) and fb.boost == 0.0 and not fb.active
  fb = releasing()  # going out, the radar mark missing is not the start door open again: on down at the out jerk
  assert step(fb, lead=radar_only()) == pytest.approx(0.125 - OUT_STEP) and not fb.active


@pytest.mark.parametrize("level", LEVELS)
def test_never_below_the_model_nor_over_its_share_with_the_radar_mark_flickering(level):
  """A walk (seed 12241, 4000 frames) with the radar mark and the lead flickering: always a_e2e <= out <= a_e2e + bias + share x
  a_e2e, the rise at most the jerk; on a frame with the radar mark alone missing never up nor on (off stays off), down at the out jerk
  (or the target, or 0 at another out door)."""
  rng = random.Random(12241)
  bias, share = follow_boost_values(level)
  fb = FollowBoost(DT)
  seen = 0
  for _ in range(4000):
    prev = fb.boost
    a_e2e = rng.choice([-0.35, -0.1, -0.06, -0.04, -0.01, 0.0, 0.02, 0.3])
    lead = fb_lead(d=rng.choice([5.0, 40.0, 40.0, 40.0]), v=10.0 + rng.choice([0.1, 0.3, 0.6, 2.0]),
                   a=rng.choice([-0.35, -0.3, -0.12, -0.05, 0.1, 0.3]), radar=rng.random() > 0.15, present=rng.random() > 0.03)
    out = step(fb, a_e2e=a_e2e, lead=lead, personality=level, held=rng.random() < 0.02)
    assert a_e2e <= out <= a_e2e + bias + share * a_e2e + 1e-12
    assert fb.boost - prev <= FOLLOW_BOOST_JERK * DT + 1e-12
    if lead.present and not lead.radar:
      assert fb.boost <= prev + 1e-12 and not fb.active
      if prev > 0.0 and fb.boost > 0.0:
        seen += 1
        assert fb.boost == pytest.approx(min(bias + share * a_e2e, prev - OUT_STEP), abs=1e-12)
  assert seen > 0
