"""kova_creepgo2_1224 (janpoo 2026-12-24 13:37:57 message 1585516864484679874 '1.B' = the parent's 13:22 plan ① B): rolling in, the lead
counts as standing by its radar speed or with our deceleration's share taken out (vLead - ROLL_LEAD_LAG_S x min(aEgo, 0),
stand_creep.roll_lead_standing) - while we slow down the radar sees a standing lead late by about aEgo x 0.25 s (logs 0000085a 82,
00000853, 0000085a 36-37). The scenes are test_creepgo_1224's closed loop (stop_drive / summary); numbers: seconds, metres, m/s, m/s^2.
'Before B' (bda5a6896) is the rolling door shut, 'aa84e8f9e' the radar speed alone (ROLL_LEAD_LAG_S 0) - the code of before on
these paths. KOVA: ① B 새 시험 — 레이더 늦음 꼴(k 0.25)·늦음 없는 레이더(k 0)·앞차 뒤로 밀려옴·천천히 떠남·아직 서는 중·사건 장면.
옛 시험 손 0(test_creepgo_1224 의 '레이더 늦은 꼴' 4칸만 새 기대값)."""
from functools import cache

import pytest

from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.longitudinal import stand_creep as sc
from openpilot.kovapilot.longitudinal.launch_profile import LeadGoState
from openpilot.kovapilot.tests import test_creepgo_1224 as cg

P = cg.P
LEVELS = cg.LEVELS
D0 = 5.7 + cg.V0 ** 2 / (2.0 * 1.1)  # the lead from where we start (stop_drive's default)
K_TRUE = 0.25                         # s: the radar's vLead off by aEgo x this (logs 82 / 0853: 0.22-0.28, kova_creepgo2_1224 RESULT)
DA_MAX = 0.55                         # m/s^2 a frame at most from 1 s before the start to the last stop (aa84e8f9e: 0.50)


# KOVA kova_creepgo4_1224: these scenes pin rolling in under CREEP_SPEED behind a standing lead; the glide (A, from GLIDE_SPEED down)
# now stops for such a lead before that, so they run with it off - the rolling-in path as it was (the glide: test_creepgo4_1224.py).
# KOVA: 장푸님 12/24 18:28:41 글 1585590026404896851 '가로 하자'(2-가) — 옛 굴러 켬 시험은 A 끈 채 그대로 돌림.
@pytest.fixture(autouse=True)
def _glide_off(monkeypatch):
  monkeypatch.setattr(sc, "GLIDE_SPEED", 0.0)


def drive(*a, rolling=True, lag=None, **kw):
  """stop_drive with the rolling door shut (rolling=False: before B, bda5a6896) or the share taken out set to `lag` (0: aa84e8f9e)."""
  mp = pytest.MonkeyPatch()
  try:
    if not rolling:
      mp.setattr(sc.StandCreep, "_rolling_in", staticmethod(lambda *a_, **k_: False))
    if lag is not None:
      mp.setattr(sc, "ROLL_LEAD_LAG_S", lag)
    return cg.stop_drive(*a, **kw)
  finally:
    mp.undo()


@cache
def t_slow(tau=0.3):
  """When we pass 6 km/h towards the standing lead (the scenes start their lead's moves there)."""
  return next(r["t"] for r in cg.stop_drive(tau=tau) if r["v"] < 2.0 * sc.CREEP_SPEED)


def first(rows, pred):
  return next((i for i, r in enumerate(rows) if pred(r)), None)


def motion(rows):
  """The car's and the plan's numbers of each frame (not the creep's reason text, which names the shut door)."""
  keys = ("t", "v", "acar", "d", "a", "stop", "lg", "creep", "end", "cap", "travel", "fcw", "dep", "x")
  return [tuple(r[k] for k in keys) for r in rows]


# --- the gate on StandCreep alone --------------------------------------------------------------------------------------------------

def test_roll_lead_standing_takes_our_deceleration_share_out():
  """|vLead| or |vLead - 0.25 x min(aEgo, 0)| under 0.25: -0.275 at -1.1 stands (0 out), so does 0 (the radar alone); -0.35 at 0 and
  +0.30 at -1.1 do not; a positive aEgo takes nothing out."""
  assert sc.ROLL_LEAD_LAG_S == 0.25
  assert sc.roll_lead_standing(-0.275, -1.1) and sc.roll_lead_standing(0.0, -1.1) and sc.roll_lead_standing(-0.2, 0.0)
  assert not sc.roll_lead_standing(-0.35, 0.0) and not sc.roll_lead_standing(0.30, -1.1) and not sc.roll_lead_standing(-0.6, -1.1)
  assert not sc.roll_lead_standing(-0.3, 0.3) and not sc.roll_lead_standing(float("nan"), -1.1)


@pytest.mark.parametrize("a_ego,v_lead,rolls", [(-1.1, -0.27, True), (-1.1, 0.0, True), (-0.4, -0.45, False), (0.0, -0.27, False)])
def test_the_rolling_gate_sees_the_lead_late_by_our_share(a_ego, v_lead, rolls):
  """Rolling in at 2.9 km/h, 6.3 m, the radar's vLead -0.27 / 0 / -0.45 for 0.5 s while aEgo is -1.1 / -0.4 / 0: it starts when either
  one stands; standing at a stop (the creep after a stand) the radar speed alone as before."""
  creep = sc.StandCreep(cg.jf.car_params(), DT_MDL)
  for i in range(11):
    sm = cg.fake(v_lead=v_lead)
    sm["carState"].aEgo = a_ego
    creep.update(sm, allowed=True, standing=False, v_ego=2.9 / 3.6, personality=P.standard, lead_go_state=0, restoring=False,
                 a_prev=-1.1, normal_stop_distance=cg.NORMAL[P.standard], now_ns=cg.lg.T0 + i * cg.lg.DT_NS)
  assert creep.active == rolls and (creep.reason == "start rolling" if rolls else creep.reason == "lead not standing 0.5 s")
  stood = sc.StandCreep(cg.jf.car_params(), DT_MDL)
  for i in range(11):
    sm = cg.fake(v_lead=-0.27)
    sm["carState"].aEgo = -1.1
    stood.update(sm, allowed=True, standing=True, v_ego=0.0, personality=P.standard, lead_go_state=0, restoring=False,
                 a_prev=0.0, normal_stop_distance=cg.NORMAL[P.standard], now_ns=cg.lg.T0 + i * cg.lg.DT_NS)
  assert not stood.active and stood.reason == "lead not standing 0.5 s"


# --- closed loop: the lagging radar and the one without a lag ------------------------------------------------------------------------

@pytest.mark.parametrize("tau", [0.3, 0.5])
@pytest.mark.parametrize("level", LEVELS)
def test_a_lagging_radar_rolls_in_at_2_5_to_3_kmh_and_stops_once(level, tau):
  """The radar's vLead off by aEgo x 0.25 s (log 0000085a 10:22:15: -0.21 to -0.31 m/s at -1.1): rolling in at 2.5-3 km/h, one full stop
  only, the last gap the target +-0.3, never closer than the target - 0.3, no stop request and no FCW while it rolls, at most +0.3,
  the largest output change a frame at most DA_MAX."""
  target = sc.creep_target(level)
  s = cg.summary(rows := cg.stop_drive(level, tau=tau, radar_bias_s=K_TRUE))
  assert s["roll_t"] is not None and 2.5 / 3.6 <= s["roll_v"] < sc.CREEP_SPEED and s["stops"] == 1, s
  assert abs(s["final"] - target) <= 0.3 and s["closest"] >= target - 0.3, s
  assert s["stop_while_rolling"] == 0 and not s["fcw"] and s["stood_before"] == 0.0 and s["da"] <= DA_MAX, s
  k = first(rows, lambda r: r["why"] == "start rolling")
  assert max(r["a"] for r in rows[k:]) <= sc.CREEP_ACCEL + 1e-6


@pytest.mark.parametrize("tau", [0.3, 0.5])
@pytest.mark.parametrize("level", LEVELS)
def test_a_radar_without_a_lag_rolls_in_as_with_aa84e8f9e(level, tau):
  """The radar's vLead without a lag: every frame as with the radar speed alone (aa84e8f9e) - rolling in at 2.8-2.9 km/h, one stop."""
  new = cg.stop_drive(level, tau=tau)
  assert new == drive(level, tau=tau, lag=0.0)
  s = cg.summary(new)
  assert 2.7 / 3.6 <= s["roll_v"] < sc.CREEP_SPEED and s["stops"] == 1, s


# --- closed loop: a lead that truly moves ------------------------------------------------------------------------------------------

def back_lead(v_back, t0, secs=3.0):
  """The lead rolls back (a slope) at v_back from t0 for `secs`, then stands."""
  def lead(t):
    gone = min(max(t - t0, 0.0), secs)
    return {"track": 7001, "x": D0 + v_back * gone, "v": v_back if t0 <= t < t0 + secs else 0.0}
  return lead


def moving_rows(rows, t0, t1):
  return [r for r in rows if t0 <= r["t"] < t1]


@pytest.mark.parametrize("k_true", [0.0, K_TRUE])
@pytest.mark.parametrize("v_back", [-0.2, -0.35, -0.5])
def test_a_lead_rolling_back(v_back, k_true):
  """The lead rolls back at v_back for 3 s from when we pass 6 km/h (a radar with k_true of lag), against before B (bda5a6896) and
  aa84e8f9e in the same scene - the measured behaviour pinned (kova_creepgo2_1224 RESULT 3: the cells short of the parent's wish):
  no FCW and never closer than the target - 0.3 in any; the lagging radar sees -0.35 / -0.5 as moving (every frame as before B);
  the radar without a lag sees -0.35 / -0.5 as standing while we brake (our share out over-corrects): the rolled creep ends
  ('lead moves') within 0.65 s as the brake comes off, at most 0.1 m closer while the lead moves; -0.2 is inside the 0.25 m/s standing
  band (as the creep after a stand): the rolled creep goes on to the target as aa84e8f9e with that radar, at most 0.15 m closer than
  before B."""
  t0 = t_slow()
  kw = {"lead": back_lead(v_back, t0), "radar_bias_s": k_true, "seconds": 30.0}
  new, bda, aa8 = cg.stop_drive(**kw), drive(rolling=False, **kw), drive(lag=0.0, **kw)
  sn, sb = cg.summary(new), cg.summary(bda)
  target = sc.creep_target(P.standard)
  assert not sn["fcw"] and sn["closest"] >= target - 0.3, sn

  def closest_moving(rows):
    return min(r["d"] for r in rows if t0 <= r["t"] < t0 + 4.0)
  if v_back <= -0.35 and k_true == K_TRUE:
    assert motion(new) == motion(bda) and not any(r["rolled"] for r in new)
  elif v_back <= -0.35:
    starts = [i for i, r in enumerate(new) if r["why"] == "start rolling"]
    assert starts, "no rolled start"
    for i in starts:
      end = first(new[i:], lambda r: not r["creep"]) + i
      assert new[end]["why"] == "end: lead moves" and new[end]["t"] - new[i]["t"] <= 0.65 + 1e-6, (new[i]["t"], new[end]["t"])
    assert closest_moving(new) >= closest_moving(bda) - 0.1 and sn["closest"] >= sb["closest"] - 0.1, (sn, sb)
  else:
    if k_true == 0.0:
      assert new == aa8
    # KOVA kova_gapstop_1228 (janpoo 12/28 21:27:51 message 1587084666740154371 '1. A', 22:00:09 message 1587092796739948676 'A'):
    # with the target 1.0 m farther the -0.2 cell without a radar lag rolls in 0.17 m closer than before B (3.62 vs 3.79 m, over the
    # target 3.5 - 0.3) - this cell only at most 0.2 m, the other as it was. KOVA: 이 칸만 0.15 → 0.2 m
    near = 0.2 if (v_back, k_true) == (-0.2, 0.0) else 0.15
    assert sn["closest"] >= sb["closest"] - near, (sn, sb)


@pytest.mark.parametrize("k_true", [0.0, K_TRUE])
@pytest.mark.parametrize("v_go", [0.2, 0.35])
def test_a_lead_leaving_slowly_is_followed_as_with_aa84e8f9e(v_go, k_true):
  """The lead leaves slowly at v_go from when we pass 6 km/h (the model path going 3 s later): kovaLeadGo, the departure evidences and
  every frame as with the radar speed alone (aa84e8f9e) - our share taken out changes nothing on a lead moving away."""
  t0 = t_slow()

  def lead(t):
    return {"track": 7001, "x": D0 + v_go * max(0.0, t - t0), "v": v_go if t >= t0 else 0.0}
  kw = {"lead": lead, "radar_bias_s": k_true, "model_go": lambda t: t >= t0 + 3.0, "seconds": 24.0}
  new, old = cg.stop_drive(**kw), drive(lag=0.0, **kw)
  assert [(r["lg"], r["dep"]) for r in new] == [(r["lg"], r["dep"]) for r in old]
  assert new == old


@pytest.mark.parametrize("k_true", [0.0, K_TRUE])
def test_a_lead_still_stopping_is_not_crept_on_earlier(k_true):
  """The lead goes 1 m/s and stops at -0.5 m/s^2 as we pass 3 km/h: no creep before the lead's true speed stood under 0.25 m/s for
  0.5 s (the radar without a lag), and never earlier than with the radar speed alone (aa84e8f9e) with a lagging radar."""
  t3 = next(r["t"] for r in cg.stop_drive() if r["v"] < sc.CREEP_SPEED)
  t_stop = t3 + 0.25
  t_b = t_stop - 2.0

  def lead(t):
    if t < t_b:
      return {"track": 7001, "x": D0 - 1.0 - (t_b - t), "v": 1.0}
    if t < t_stop:
      u = t - t_b
      return {"track": 7001, "x": D0 - 1.0 + u - 0.25 * u * u, "v": 1.0 - 0.5 * u}
    return {"track": 7001, "x": D0, "v": 0.0}
  kw = {"lead": lead, "radar_bias_s": k_true, "seconds": 26.0}
  new, old = cg.stop_drive(**kw), drive(lag=0.0, **kw)
  i_new, i_old = first(new, lambda r: r["creep"]), first(old, lambda r: r["creep"])
  assert i_new is not None
  assert i_old is None or new[i_new]["t"] >= old[i_old]["t"] - 1e-6, (new[i_new]["t"], old[i_old]["t"])
  if k_true == 0.0:
    assert new[i_new]["t"] >= t_stop - 1e-6, (new[i_new]["t"], t_stop)
  s = cg.summary(new)
  assert s["closest"] >= sc.creep_target(P.standard) - 0.3 and not s["fcw"], s


# --- closed loop: the end doors of a rolled creep with the lagging radar ---------------------------------------------------------

def rolled_start_lagging(tau=0.3):
  return first(cg.stop_drive(tau=tau, radar_bias_s=K_TRUE), lambda r: r["why"] == "start rolling")


def test_releasing_the_brake_does_not_end_it_on_a_lagging_radar():
  """Rolled in with the lagging radar: the creep goes on while the brake is released (aEgo still under 0, the radar -0.2 to -0.3 m/s)
  and ends only at the target ('reached')."""
  rows = cg.stop_drive(radar_bias_s=K_TRUE)
  k = first(rows, lambda r: r["why"] == "start rolling")
  end = first(rows[k:], lambda r: not r["creep"])
  assert rows[k + end]["why"] == "end: reached", rows[k + end]["why"]
  assert any(r["acar"] < -0.3 for r in rows[k:k + 8])


@pytest.mark.parametrize("why", ["lead_moves", "another_track", "radar_gone", "model_apart", "cut_in", "pedal", "button"])
def test_the_rolled_creep_ends_in_that_frame_with_a_lagging_radar(why):
  """0.5 s into the rolled creep (the lagging radar): the lead leaves at 1 m/s / renumbered / lost by the radar and the model / the model
  lead 2 m off / a nearer car 3.0 m ahead / the gas pedal / a button: the creep ends in that frame, as test_creepgo_1224 (the stopping
  side with the stop on until we stand, the plan never over what it was and 0; the pedal and the button at once)."""
  k = rolled_start_lagging() + 10
  t_x = k * DT_MDL - 1e-9
  x_k = cg.stop_drive(seconds=k * DT_MDL + DT_MDL, radar_bias_s=K_TRUE)[k]["x"]

  def lead(t):
    if t >= t_x and why == "lead_moves":
      return {"track": 7001, "x": D0 + 1.0 * (t - t_x), "v": 1.0}
    if t >= t_x and why == "another_track":
      return {"track": 7009, "x": D0, "v": 0.0}
    if t >= t_x and why == "cut_in":
      return {"track": 7010, "x": x_k + 3.0, "v": 0.0}
    return {"track": 7001, "x": D0, "v": 0.0}

  def event(t, sm):
    if t < t_x:
      return
    if why == "radar_gone":
      cg.radar_gone(sm)
    elif why == "model_apart":
      cg.model_lead(sm["modelV2"], d=sm["radarState"].leadOne.dRel + sc.RADAR_TO_CAMERA + 2.0, v=0.0, a=0.0, prob=0.9)
    elif why == "pedal":
      sm["carState"].gasPressed = True
    elif why == "button":
      sm["carState"].buttonEvents = [{"type": "decelCruise", "pressed": True}]
  rows = cg.stop_drive(lead=lead, event=event, seconds=20.0, radar_bias_s=K_TRUE)
  assert rows[k - 1]["creep"] and rows[k - 1]["rolled"] and not rows[k]["creep"], [(r["t"], r["why"]) for r in rows[k - 2:k + 2]]
  if why == "pedal":
    assert rows[k]["why"] == "not allowed" and not rows[k]["end"]
    return
  if why == "button":
    assert rows[k]["why"] == "end: button" and not rows[k]["end"]
    return
  stood = first(rows[k:], lambda r: r["v"] == 0.0) + k
  a_before = rows[k - 1]["a"]
  assert rows[k]["end"] and all(r["stop"] for r in rows[k:stood + 1])
  assert all(r["a"] <= max(a_before, 0.0) + 1e-6 for r in rows[k:stood + 1])
  assert min(r["d"] for r in rows if r["d"] is not None) >= (2.5 if why == "cut_in" else sc.creep_target(P.standard) - 0.3)
  assert not any(r["fcw"] for r in rows)


def test_the_lead_moving_on_while_we_roll_in_on_a_lagging_radar_stops_us_short():
  """The lead moves on 1.0 m/s for 1 s and stands again while we roll in (the lagging radar): the creep ends, we stand no closer than
  the target - 0.3."""
  k = rolled_start_lagging() + 10
  t_x = k * DT_MDL - 1e-9

  def lead(t):
    gone = min(max(t - t_x, 0.0), 1.0)
    return {"track": 7001, "x": D0 + gone, "v": 1.0 if t_x <= t < t_x + 1.0 else 0.0}
  rows = cg.stop_drive(lead=lead, seconds=26.0, radar_bias_s=K_TRUE)
  assert any(r["why"] == "end: lead moves" for r in rows)
  assert min(r["d"] for r in rows) >= sc.creep_target(P.standard) - 0.3


def test_an_aside_lead_never_rolls_in_on_a_lagging_radar():
  rows = cg.stop_drive(lead=lambda t: {"track": 7001, "x": D0, "v": 0.0, "y": -4.0}, radar_bias_s=K_TRUE)
  assert not any(r["creep"] or r["rolled"] for r in rows)
  assert rows[-1]["v"] == 0.0 and rows[-1]["d"] > 4.0


def test_after_rolling_in_on_a_lagging_radar_a_standing_lead_never_starts_us():
  """Rolled in on the lagging radar and standing 30 s behind the lead that never moves: no following, no evidence of a departure."""
  rows = cg.stop_drive(seconds=48.0, radar_bias_s=K_TRUE)
  k = next(i for i in range(1, len(rows)) if rows[i]["v"] == 0.0 and rows[i - 1]["v"] > 0.0)
  assert rows[-1]["t"] - rows[k]["t"] >= 30.0
  assert all(r["lg"] == 0 for r in rows) and not any(r["dep"] for r in rows)
  assert all(r["v"] == 0.0 for r in rows[k:])


@pytest.mark.parametrize("speed", [1.2, 2.0])
def test_after_rolling_in_on_a_lagging_radar_the_lead_leaving_is_followed_off(speed):
  """Rolled in on the lagging radar, the lead leaves at `speed` 5 s after we stood: following 0.25 s after it went 1.5 m (as after a
  stand)."""
  first_s = cg.summary(cg.stop_drive(seconds=26.0, radar_bias_s=K_TRUE))
  t_dep = first_s["roll_t"] + first_s["secs"] + 5.0

  def lead(t):
    return {"track": 7001, "x": D0 + max(0.0, t - t_dep) * speed, "v": speed if t >= t_dep else 0.0}
  rows = cg.stop_drive(lead=lead, model_go=lambda t: t >= t_dep, seconds=t_dep + 6.0, radar_bias_s=K_TRUE)
  k = first(rows, lambda r: r["lg"] == LeadGoState.following)
  gone = (rows[k]["t"] - t_dep) * speed
  assert 1.5 + speed * 0.25 - 1e-6 <= gone <= 1.5 + speed * (0.25 + 2 * DT_MDL), (rows[k]["t"], t_dep)
  assert all(r["lg"] == 0 for r in rows[:k])


# --- the creep after a stand: as before ----------------------------------------------------------------------------------------------

@pytest.mark.parametrize("level", LEVELS)
@pytest.mark.parametrize("stand", [6.2, "mpc"])
def test_the_stand_creep_is_as_before(level, stand):
  """Standing 6.2 m or the level's MPC stop behind a standing lead (test_jamfix_1223 creep_drive): every frame as with the radar speed
  alone (aa84e8f9e) and as with the rolling door shut."""
  d0 = 6.0 * cg.GAP_SCALE[level] if stand == "mpc" else stand
  new = cg.jf.creep_drive(level, stand=d0)
  mp = pytest.MonkeyPatch()
  try:
    mp.setattr(sc, "ROLL_LEAD_LAG_S", 0.0)
    old = cg.jf.creep_drive(level, stand=d0)
    mp.setattr(sc.StandCreep, "_rolling_in", staticmethod(lambda *a, **k: False))
    shut = cg.jf.creep_drive(level, stand=d0)
  finally:
    mp.undo()
  assert new == old == shut
