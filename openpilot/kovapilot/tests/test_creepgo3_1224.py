"""kova_creepgo3_1224 (janpoo 2026-12-24 15:19:10 message 1585542333284487290 '3.B로 하고 로그를 다시 수집한 뒤 한번 더 수정하자' = the
parent's 15:03 ③ B): rolling in, the lead stands when on the same track since its first standing frame 0.5 s ago at least
ROLL_LEAD_STANDING_SHARE (0.9) of the frames newer than 0.5 s and the frame itself stand - the planner's 20 Hz: one frame out of the
band among those 10; two out of the band within 0.5 s (two in a row too), no radar lead or another number start it anew as before.
The scenes are test_creepgo_1224's / test_creepgo2_1224's closed loop; '7cdc455af' is ROLL_LEAD_STANDING_SHARE 1.0 (no frame out of
the band: the code of before on this path, every frame as the 7cdc455af copy - kova_creepgo3_1224 RESULT 3). Numbers: seconds,
metres, m/s, m/s^2. KOVA: ③ B 새 시험 — 문 단독·흔들림 없는 장면·레이더 흔들림 꼴·0853 꼴·이어서/많이 튐·안전 장면. 옛 시험 손 0."""
from types import SimpleNamespace

import pytest

from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.longitudinal import stand_creep as sc
from openpilot.kovapilot.tests import test_creepgo_1224 as cg
from openpilot.kovapilot.tests import test_creepgo2_1224 as cg2

P = cg.P
LEVELS = cg.LEVELS
K_TRUE = cg2.K_TRUE
D0 = cg2.D0
NS = int(round(DT_MDL * 1e9))


# KOVA kova_creepgo4_1224: these scenes pin rolling in under CREEP_SPEED behind a standing lead; the glide (A, from GLIDE_SPEED down)
# now stops for such a lead before that, so they run with it off - the rolling-in path as it was (the glide: test_creepgo4_1224.py).
# KOVA: 장푸님 12/24 18:28:41 글 1585590026404896851 '가로 하자'(2-가) — 옛 굴러 켬 시험은 A 끈 채 그대로 돌림.
@pytest.fixture(autouse=True)
def _glide_off(monkeypatch):
  monkeypatch.setattr(sc, "GLIDE_SPEED", 0.0)


def old(fn, *a, **kw):
  """7cdc455af's gate: no frame out of the band (ROLL_LEAD_STANDING_SHARE 1.0)."""
  mp = pytest.MonkeyPatch()
  try:
    mp.setattr(sc, "ROLL_LEAD_STANDING_SHARE", 1.0)
    return fn(*a, **kw)
  finally:
    mp.undo()


# --- the gate on StandCreep alone --------------------------------------------------------------------------------------------------

def frames(seq, a_ego=0.0, gate="_lead_standing_rolled"):
  """The gate over 20 Hz frames: a number = vLead on track 7001, (v, track) another number, None = no radar lead."""
  c = sc.StandCreep(None, DT_MDL)
  out = []
  for i, f in enumerate(seq):
    v, track = (f if isinstance(f, tuple) else (f, 7001)) if f is not None else (0.0, 7001)
    lead = SimpleNamespace(present=f is not None, radar=f is not None, radarTrackId=track, vLead=v, dRel=6.3)
    out.append(getattr(c, gate)(lead, a_ego, i * NS) if gate == "_lead_standing_rolled" else getattr(c, gate)(lead, i * NS))
  return out


def jumps(n, at, dv=0.3):
  return [dv if i in at else 0.0 for i in range(n)]


def firsts(out):
  return [i for i, s in enumerate(out) if s and (i == 0 or not out[i - 1])]


def test_one_frame_out_of_ten_at_20_hz():
  """The planner's 20 Hz: 0.5 s is 10 frames newer than 0.5 s, 90 % of them = 9 - one out of the band at most."""
  assert DT_MDL == 0.05 and sc.StandCreep(None, DT_MDL).roll_out_max == 1
  assert old(sc.StandCreep, None, DT_MDL).roll_out_max == 0


def test_a_clean_run_is_as_7cdc455af():
  new, was = frames([0.0] * 30), old(frames, [0.0] * 30)
  assert new == was and firsts(new) == [10]


@pytest.mark.parametrize("at", [2, 5, 9])
def test_one_frame_out_before_0_5_s_does_not_start_it_anew(at):
  """One frame out of the band before the 0.5 s: standing at 0.5 s as without it (7cdc455af: 0.5 s after it)."""
  new, was = frames(jumps(30, {at})), old(frames, jumps(30, {at}))
  assert not new[at] and firsts(new) == [10], new
  assert firsts(was) == [at + 11], was


def test_one_frame_out_while_standing_is_only_that_frame():
  new, was = frames(jumps(40, {14})), old(frames, jumps(40, {14}))
  assert [i for i, s in enumerate(new) if not s and i >= 10] == [14]
  assert firsts(was) == [10, 25]


def test_one_frame_out_every_0_5_s_stands_between():
  """One frame out of the band every 10 frames (0.5 s): standing on the other frames from 0.5 s (7cdc455af: never - 9 in a row)."""
  at = set(range(3, 60, 10))
  new, was = frames(jumps(60, at)), old(frames, jumps(60, at))
  assert firsts(new) == [10, 14, 24, 34, 44, 54] and not any(new[i] for i in at), firsts(new)
  assert not any(was)


@pytest.mark.parametrize("at", [{5, 6}, {5, 12}, {14, 15}, {14, 22}])
def test_two_out_within_0_5_s_start_it_anew_as_7cdc455af(at):
  """Two frames out of the band in a row or within 0.5 s: from the second on every frame as 7cdc455af (anew there)."""
  j2 = sorted(at)[1]
  new, was = frames(jumps(60, at)), old(frames, jumps(60, at))
  assert new[j2:] == was[j2:]


@pytest.mark.parametrize("every", [9, 5, 4])
def test_frequent_jumps_stand_only_where_90_percent_of_the_last_0_5_s_stand(every):
  """One frame out every 9 / 5 / 4 frames (11-25 %): standing only on a frame not out with at most one out among the 10 frames newer
  than 0.5 s (every 5 / 4: never, as 7cdc455af)."""
  at = set(range(3, 80, every))
  new, was = frames(jumps(80, at)), old(frames, jumps(80, at))
  assert not any(was)
  for i, s in enumerate(new):
    assert not s or (i not in at and sum(1 for j in at if i - 10 < j <= i) <= 1), i
  assert any(new) == (every == 9)


@pytest.mark.parametrize("dv", [0.3, -0.3, 0.4, float("nan")])
def test_the_frame_out_of_the_band_is_not_standing(dv):
  out = frames([0.0] * 12 + [dv] + [0.0] * 3)
  assert out[10] and out[11] and not out[12] and out[13]


@pytest.mark.parametrize("cut", ["dropout", "another_track"])
def test_no_radar_lead_or_another_number_start_it_anew(cut):
  """ⓐ the same number all the 0.5 s: a radar dropout or a new number for one frame starts it anew (as 7cdc455af)."""
  seq = [0.0] * 30
  seq[12] = None if cut == "dropout" else (0.0, 7009)
  new = frames(seq)
  assert new == old(frames, seq) and not any(new[12:13 + 10]) and new[13 + 10]


def test_our_share_out_with_a_frame_out():
  """With our deceleration's share out (aEgo -1.1: -0.275 m/s) as before, a -0.3 jump on that (-0.575) is the frame out."""
  seq = [-0.275] * 20
  seq[5] = -0.575
  new = frames(seq, a_ego=-1.1)
  assert firsts(new) == [10] and not new[5]
  assert firsts(old(frames, seq, a_ego=-1.1)) == [16]


def test_the_creep_after_a_stand_gate_is_as_before():
  """The creep after a stand (|vLead| under 0.25 m/s for 0.5 s): a frame out still starts it anew (the same bytes)."""
  seq = jumps(30, {5})
  assert firsts(frames(seq, gate="_lead_standing")) == [16] == firsts(old(frames, seq, gate="_lead_standing"))


# --- closed loop: no jump - every frame as 7cdc455af -----------------------------------------------------------------------------------

@pytest.mark.parametrize("k_true", [0.0, K_TRUE])
@pytest.mark.parametrize("tau", [0.15, 0.35])
@pytest.mark.parametrize("level", LEVELS)
def test_without_a_jump_every_frame_is_as_7cdc455af(level, tau, k_true):
  kw = {"tau": tau, "radar_bias_s": k_true}
  assert cg.stop_drive(level, **kw) == old(cg.stop_drive, level, **kw)


# --- closed loop: the radar's vLead jumping -------------------------------------------------------------------------------------------

def jump_event(dv, every=10, run=1, phase=0):
  """The radar's vLead (and vLeadK) off by dv on `run` frames in a row every `every` frames (10: 0.5 s), the lead standing."""
  def event(t, sm):
    if (int(round(t / DT_MDL)) - phase) % every < run:
      ld = sm["radarState"].leadOne
      ld.vLead = ld.vLeadK = float(ld.vLead) + dv
  return event


# KOVA kova_startsoftb_1228 (janpoo 12/28 17:18:28 message 1587021906769481833 '추천대로진행해' = the parent's 16:51 message
# 1587015275318878382 1. A): in these 12 cases (+0.3 m/s at both lags, +0.4 m/s at tau 0.15; the radar 0.25 s late) the creep after
# the stand comes (its gate as before) and, ending by the lead's place (sc.CREEP_LEAD_MOVE_M) and not its radar speed, is no longer
# ended by the next jump before the wheels roll: it goes on to the target - a second full stop. KOVA: 옛 기대 '0.5초마다 레이더 vLead
# +0.3·+0.4 한 장 튐이면 곧바로 끝나 섬 1번' → 새 기대 '다가감이 이어져 섬 2번'(이 12칸만 — 입력·다른 단언·다른 36칸 그대로)
CREEP_GOES_ON = ({(0.3, level, tau, K_TRUE) for level in LEVELS for tau in (0.15, 0.35)} |
                 {(0.4, level, 0.15, K_TRUE) for level in LEVELS})


@pytest.mark.parametrize("k_true", [0.0, K_TRUE])
@pytest.mark.parametrize("tau", [0.15, 0.35])
@pytest.mark.parametrize("level", LEVELS)
@pytest.mark.parametrize("dv", [0.3, -0.3, 0.4])
def test_a_jump_every_0_5_s_rolls_in_at_2_5_to_3_kmh(dv, level, tau, k_true):
  """A standing lead, the radar's vLead off by dv one frame every 0.5 s: rolling in at 2.5-3 km/h, one full stop, never closer than the
  target - 0.3, no FCW. The measured rest (kova_creepgo3_1224 RESULT 3 - the end gate is out of this work, as it was): a later jump
  ends the rolled creep at once ('lead moves', the stopping side) and the creep after the stand never comes (its gate sees the
  jumps as before) - we stand well short of the target, no closer than 7cdc455af - 0.35 m in the same scene, never later rolling in.
  KOVA kova_startsoftb_1228: but in CREEP_GOES_ON (12 cases) it comes and, no longer ended by the next jump, goes on to a second stop."""
  target = sc.creep_target(level)
  kw = {"tau": tau, "radar_bias_s": k_true, "event": jump_event(dv)}
  rows, was = cg.stop_drive(level, **kw), old(cg.stop_drive, level, **kw)
  s, w = cg.summary(rows), cg.summary(was)
  stops = 2 if (dv, level, tau, k_true) in CREEP_GOES_ON else 1  # KOVA kova_startsoftb_1228: 섬 2번(12칸) · 그 밖 1번 그대로
  assert s["roll_t"] is not None and 2.5 / 3.6 <= s["roll_v"] < sc.CREEP_SPEED and s["stops"] == stops, s
  assert s["closest"] >= target - 0.3 and not s["fcw"], s
  assert s["end_why"] == "end: lead moves", s
  assert s["closest"] >= w["closest"] - 0.35, (s, w)
  assert w["roll_t"] is None or w["roll_t"] >= s["roll_t"] - 1e-6, (s, w)


@pytest.mark.parametrize("level", LEVELS)
@pytest.mark.parametrize("tau", [0.15, 0.35])
@pytest.mark.parametrize("every,run", [(10, 2), (5, 1), (4, 1)])
def test_jumps_in_a_row_or_more_often_are_as_7cdc455af(every, run, tau, level):
  """+0.3 m/s on two frames in a row every 0.5 s, or on one every 5 / 4 frames (20-25 %), a radar without a lag (the jump out of the
  band on every such frame, also with our share out): every frame as 7cdc455af."""
  kw = {"tau": tau, "event": jump_event(0.3, every=every, run=run)}
  assert cg.stop_drive(level, **kw) == old(cg.stop_drive, level, **kw)


# 00000853 12/23 18:19:30.19-32.44 and 18:21:59.44-22:00.64 (kova_creepgo3_1224 RESULT 1): the record's radar vLead - 0.25 x aEgo while we
# rolled in behind the lead standing 7.4 m ahead - none out of the 0.25 m/s band; what held the start there is the near door
# (dRel <= the MPC stop distance 4.5 + ROLL_NEAR_M 3.0 = 7.5 m). KOVA: 0853 두 정차의 기록 흔들림(띠 밖 0장) — 늦게 켬은 거리 문 7.5 m
REC_0853 = {
  "18:19:32": [-0.01, 0.05, -0.01, 0.03, -0.03, 0.01, -0.04, 0.01, -0.04, 0.01, -0.04, 0.0, -0.04, -0.01, 0.06, 0.01, -0.05, 0.02, -0.02,
               0.01, -0.05, 0.01, -0.05, 0.01, -0.05, -0.01, -0.04, 0.0, -0.05, -0.0, -0.06, -0.01, -0.07, -0.02, -0.06, -0.01, 0.04,
               -0.03, 0.04, -0.02, 0.04, 0.01, 0.06, 0.03, -0.0, -0.06],
  "18:22:01": [-0.02, -0.06, -0.01, -0.03, 0.01, -0.04, 0.02, -0.03, -0.08, -0.01, -0.08, -0.01, -0.06, -0.01, -0.06, -0.01, -0.06, -0.1,
               0.04, -0.0, -0.06, -0.09, -0.05, 0.01, -0.03],
}


@pytest.mark.parametrize("stop", sorted(REC_0853))
@pytest.mark.parametrize("tau", [0.15, 0.35])
def test_the_0853_late_starts_are_as_7cdc455af(stop, tau):
  """The 0853 scene: the lead standing 7.4 m ahead of where the model stops us (d_model 7.4, the radar 0.25 s late) and the record's
  jitter on its vLead (cycled): no frame out of the band, so every frame as 7cdc455af - the late start is the near door, not the radar
  (kova_creepgo3_1224 RESULT 1: 90 % does not change these two stops - a question for janpoo)."""
  noise = REC_0853[stop]

  def event(t, sm):
    ld = sm["radarState"].leadOne
    ld.vLead = ld.vLeadK = float(ld.vLead) + noise[int(round(t / DT_MDL)) % len(noise)]
  kw = {"tau": tau, "radar_bias_s": K_TRUE, "event": event, "d_model": 7.4}
  rows = cg.stop_drive(**kw)
  assert rows == old(cg.stop_drive, **kw)
  s = cg.summary(rows)
  assert s["roll_t"] is None or s["roll_d"] <= 4.5 + sc.ROLL_NEAR_M + 1e-6, s


# --- closed loop: a lead that truly moves, the end doors - as 7cdc455af ----------------------------------------------------------------

def still_stopping(t3):
  t_stop = t3 + 0.25
  t_b = t_stop - 2.0

  def lead(t):
    if t < t_b:
      return {"track": 7001, "x": D0 - 1.0 - (t_b - t), "v": 1.0}
    if t < t_stop:
      u = t - t_b
      return {"track": 7001, "x": D0 - 1.0 + u - 0.25 * u * u, "v": 1.0 - 0.5 * u}
    return {"track": 7001, "x": D0, "v": 0.0}
  return lead


def scene(name, k_true):
  """test_creepgo2_1224's scenes (the lead's moves from when we pass 6 km/h / 0.5 s into the rolled creep)."""
  if name.startswith("back"):
    return {"lead": cg2.back_lead(float(name[4:]), cg2.t_slow()), "seconds": 26.0}
  if name.startswith("leave"):
    v_go, t0 = float(name[5:]), cg2.t_slow()
    return {"lead": lambda t: {"track": 7001, "x": D0 + max(0.0, t - t0) * v_go, "v": v_go if t >= t0 else 0.0}, "seconds": 26.0}
  if name == "still_stopping":
    return {"lead": still_stopping(next(r["t"] for r in cg.stop_drive() if r["v"] < sc.CREEP_SPEED)), "seconds": 26.0}
  if name == "aside":
    return {"lead": lambda t: {"track": 7001, "x": D0, "v": 0.0, "y": -4.0}}
  k = first_roll(k_true) + 10
  t_x = k * DT_MDL - 1e-9
  x_k = cg.stop_drive(seconds=k * DT_MDL + DT_MDL, radar_bias_s=k_true)[k]["x"]

  def lead(t):
    if t >= t_x and name == "lead_moves":
      return {"track": 7001, "x": D0 + 1.0 * min(t - t_x, 1.0), "v": 1.0 if t < t_x + 1.0 else 0.0}
    if t >= t_x and name == "another_track":
      return {"track": 7009, "x": D0, "v": 0.0}
    if t >= t_x and name == "cut_in":
      return {"track": 7010, "x": x_k + 3.0, "v": 0.0}
    return {"track": 7001, "x": D0, "v": 0.0}

  def event(t, sm):
    if t < t_x or t >= t_x + 0.5:
      return
    if name == "radar_gone":
      cg.radar_gone(sm)
    elif name == "model_apart":
      cg.model_lead(sm["modelV2"], d=sm["radarState"].leadOne.dRel + sc.RADAR_TO_CAMERA + 2.0, v=0.0, a=0.0, prob=0.9)
    elif name == "pedal":
      sm["carState"].gasPressed = True
    elif name == "button" and t < t_x + DT_MDL:
      sm["carState"].buttonEvents = [{"type": "decelCruise", "pressed": True}]
  return {"lead": lead, "event": event, "seconds": 20.0}


def first_roll(k_true):
  return next(i for i, r in enumerate(cg.stop_drive(radar_bias_s=k_true)) if r["why"] == "start rolling")


SCENES = ["back-0.2", "back-0.35", "back-0.5", "leave0.2", "leave0.35", "still_stopping", "lead_moves", "another_track", "cut_in",
          "radar_gone", "model_apart", "aside", "pedal", "button"]


@pytest.mark.parametrize("k_true", [0.0, K_TRUE])
@pytest.mark.parametrize("name", SCENES)
def test_the_lead_moving_and_the_end_doors_are_as_7cdc455af(name, k_true):
  """Rolling back -0.2 / -0.35 / -0.5, leaving +0.2 / +0.35, still stopping (1 m/s at -0.5 m/s^2), moving on 1 m/s for 1 s, a new
  number, a 3 m cut-in, the radar and the model lost 0.5 s, the model lead 2 m off, a lead 4 m aside, the gas pedal, a button: every
  frame as 7cdc455af (no frame out of the band in these; FCW 0, the target - 0.3 or the cut-in car kept)."""
  kw = {"radar_bias_s": k_true, **scene(name, k_true)}
  rows = cg.stop_drive(**kw)
  assert cg2.motion(rows) == cg2.motion(old(cg.stop_drive, **kw))
  assert not any(r["fcw"] for r in rows)
  assert min(r["d"] for r in rows if r["d"] is not None) >= (2.5 if name == "cut_in" else sc.creep_target(P.standard) - 0.3)
