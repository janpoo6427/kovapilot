"""kova_creepgo4_1224 (janpoo 2026-12-24 15:55:39 message 1585551516582809703 '근데 정차시에 자연스럽게멈췄으면 좋겠는데 속도를 줄이다가
다시 가속했다 줄이는 그런거 없이' -> the parent's 16:04:56 message 1585553850444812399 A, no answer by 16:40 -> A): slowing down behind a
standing radar lead at 3-20 km/h the plan glides to the gap level's target at once (kovapilot/longitudinal/stand_creep.py glide) - the
speed only goes down, one stand at the target, never more braking than the plan of before, no stop at the MPC's place first.
The scenes are test_creepgo_1224's closed loop (stop_drive); 'before' is the glide off (GLIDE_SPEED 0: the code of 2cac67857 on every
path, kova_creepgo4_1224 RESULT 3). Numbers: seconds, metres, m/s, m/s^2.
KOVA: A 새 시험 — 켬 문 · 고른 감속 · 닫힌 고리(시속 30·20·10·6 km x 단 넷 x 차 늦음 0.15·0.35·0.45초 x 레이더 늦음 0·0.25) · 흔들림 ·
사건 · 시속 50 km 다가감 · 따라가기·출발·다른 차 장마다 같음. 옛 시험 손 0."""
import random

import pytest

from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.longitudinal import stand_creep as sc
from openpilot.kovapilot.tests import test_creepgo_1224 as cg
from openpilot.kovapilot.tests import test_creepgo3_1224 as cg3
from openpilot.kovapilot.tests import test_jamfix_1223 as jf

P = cg.P
LEVELS = cg.LEVELS
RISE = 0.2 / 3.6  # m/s: a trough then the speed this much over it counts once (kova_creepgo3chk_1224 가8)


def before(fn, *a, **kw):
  """2cac67857's planner: no glide (GLIDE_SPEED 0 - every other path as it is)."""
  mp = pytest.MonkeyPatch()
  try:
    mp.setattr(sc, "GLIDE_SPEED", 0.0)
    return fn(*a, **kw)
  finally:
    mp.undo()


def rises(rows):
  """From the start to the last stand (the end if it moves again after it): a trough then RISE over it counts once (a stand moving
  again too). KOVA: 다시 오름 번 수."""
  n = len(rows)
  stands = [i for i in range(1, n) if rows[i]["v"] == 0.0 and rows[i - 1]["v"] > 0.0]
  last = n - 1 if (not stands or any(r["v"] > 0.0 for r in rows[stands[-1]:])) else stands[-1]
  lo, peak, count, rising = rows[0]["v"], 0.0, 0, False
  for r in rows[:last + 1]:
    v = r["v"]
    if not rising:
      if v < lo:
        lo = v
      elif v > lo + RISE:
        rising, peak, count = True, v, count + 1
    elif v > peak:
      peak = v
    elif v < peak - RISE:
      rising, lo = False, v
  return count


def stop_numbers(rows):
  stands = [i for i in range(1, len(rows)) if rows[i]["v"] == 0.0 and rows[i - 1]["v"] > 0.0]
  g = next((i for i, r in enumerate(rows) if r["why"] == "start gliding"), None)
  last = stands[-1] if stands else len(rows) - 1
  return {"stands": len(stands), "glide": g, "glide_v": None if g is None else rows[g]["v"], "final": rows[-1]["d"],
          "closest": min(r["d"] for r in rows if r["d"] is not None), "rises": rises(rows), "fcw": any(r["fcw"] for r in rows),
          "plan_max": None if g is None else max(r["a"] for r in rows[g:last + 1]),
          "car_min_before": min(r["acar"] for r in rows[:g]) if g else None,
          "car_min_after": None if g is None else min(r["acar"] for r in rows[g:last + 1]),
          "stand_acar": rows[last - 1]["acar"] if stands else None, "last": last}


# --- the doors and the deceleration on StandCreep alone ---------------------------------------------------------------------------

def test_the_glide_deceleration():
  """Even down to GLIDE_TAIL_SPEED keeping the tail's distance, at most twice the direct one; the direct one under it; at least
  GLIDE_TAIL_MIN; less with more room."""
  keep = sc.GLIDE_TAIL_SPEED ** 2 / (2.0 * sc.GLIDE_TAIL_DECEL)
  v, d = 2.78, 6.5
  assert sc.glide_accel(d, v) == pytest.approx(-(v * v - sc.GLIDE_TAIL_SPEED ** 2) / (2.0 * (d - keep)))
  assert sc.glide_accel(keep, sc.GLIDE_TAIL_SPEED) == pytest.approx(-sc.GLIDE_TAIL_DECEL)
  assert sc.glide_accel(0.6, 0.3) == pytest.approx(-0.3 * 0.3 / 1.2)
  assert sc.glide_accel(50.0, 0.3) == -sc.GLIDE_TAIL_MIN and sc.glide_accel(1.0, 0.0) == -sc.GLIDE_TAIL_MIN
  assert sc.glide_accel(0.7, 2.0) == pytest.approx(-2.0 * 4.0 / (2.0 * 0.7))
  assert all(sc.glide_accel(d + 0.5, v) >= sc.glide_accel(d, v) for d in (3.0, 5.0, 8.0) for v in (0.3, 1.5, 4.0))
  assert (sc.GLIDE_SPEED, sc.GLIDE_FAR_DECEL, sc.GLIDE_START_MARGIN_M) == (20.0 / 3.6, 0.8, 0.3)


def gate(**kw):
  kw.setdefault("v", 10.0 / 3.6)
  kw.setdefault("d", 8.0)
  return cg.gate(**kw)


def test_a_glide_starts_from_the_last_plan():
  """Slowing down (-1.1) at 10 km/h, 8 m behind a lead standing 0.5 s the model sees: the glide starts, its cap the last plan, the MPC's
  stop distance as the frame's, no travel."""
  creep = gate()
  assert creep.active and creep.glide and creep.rolled and creep.reason == "start gliding"
  assert creep.cap == -1.1 and creep.stop_distance is None and creep.creep_travel_m is None


@pytest.mark.parametrize("case", ["under 3 km/h", "20 km/h", "far", "close", "lead 0.4 s", "lead moving", "model 1.6 m off", "button",
                                  "lead go", "restore", "pedal or off", "accelerating", "gap level", "no radar"])
def test_a_glide_does_not_start(case):
  """Each one door shut: under 3 km/h (the rolled creep as before), 20 km/h, past the far door (the MPC stop + 3 m + v^2 / 1.6), at the
  target + 0.3 m, the lead standing 0.4 s or at 0.3 m/s, the model lead 1.6 m off, a button, kovaLeadGo, the restore, not allowed,
  accelerating, no gap level, a lead not from the radar. KOVA kova_stoptakeover2_1228: the restore no longer shuts it (the takeover,
  below)."""
  v = 10.0 / 3.6
  far = cg.NORMAL[P.standard] + sc.ROLL_NEAR_M + v * v / (2.0 * sc.GLIDE_FAR_DECEL)
  # KOVA kova_gapstop_1228 (janpoo 12/28 21:27:51 message 1587084666740154371 '1. A', 22:00:09 message 1587092796739948676 'A'):
  # the restore case's scene 1.0 m farther with the target (8 -> 9 m: the glide asks -0.93 as at 8 m with 2.5 m; at 8 m it now asks
  # -1.23, more than the last plan, and does not take over) - its inputs only, the other cases as they are. KOVA: 그 칸 장면 +1.0 m
  kw = {"under 3 km/h": {"v": 2.9 / 3.6, "d": 6.3}, "20 km/h": {"v": sc.GLIDE_SPEED, "d": 6.3}, "far": {"d": far + 0.05},
        "close": {"d": 2.5 + sc.GLIDE_START_MARGIN_M}, "lead 0.4 s": {"frames": 9}, "lead moving": {"v_lead": 0.3},
        "model 1.6 m off": {"model_off": 1.6}, "button": {"buttons": 1}, "lead go": {"lead_go": 2}, "restore": {"restoring": True, "d": 9.0},
        "pedal or off": {"allowed": False}, "accelerating": {"a_prev": 0.2}, "gap level": {"level": None, "normal": 4.5},
        "no radar": {"radar": False}}[case]
  creep = gate(**kw)
  if case == "restore":
    # KOVA kova_stoptakeover2_1228 (janpoo 12/28 14:52:30 message 1586985174930034771 '3번은 얘기한데로 해줘' = the parent's 14:48 message
    # 1586984257572569129 3.): the old expectation 'no glide while the restore holds' becomes the takeover (정2, kova_stopsmooth_1228 j2):
    # the lead standing 0.5 s, the model on it and the glide asking no more than the last plan (-1.1) - it takes over from the last plan.
    # Only this case's assertions; its inputs and the other cases as they are. KOVA: 옛 기대 '되돌림 중이면 A 안 켬' → '되돌림 중에도
    # 앞차 0.5초 서 있음·모델 맞음·A 감속 ≤ 앞 계획이면 이어 받음'(이 칸 단언만, 입력·다른 칸 그대로)
    assert creep.active and creep.glide and creep.glide_taken and creep.reason == "start gliding" and creep.cap == -1.1
    assert gate(d=far - 0.05).glide
    return
  assert not creep.glide
  if case == "under 3 km/h":
    assert creep.active and creep.rolled and creep.reason == "start rolling"  # the rolled creep as before
  else:
    assert not creep.active and creep.stop_distance is None
  assert gate(d=far - 0.05).glide


@pytest.mark.parametrize("name,long,radar", [("HYUNDAI_IONIQ_9", True, False), ("HYUNDAI_IONIQ_9", False, True),
                                             ("TOYOTA_RAV4_TSS2", True, True), ("TESLA_MODEL_Y", True, True)])
def test_other_cars_never_glide(name, long, radar):
  creep = gate(cp=jf.car_params(name, long=long, radar=radar))
  assert not creep.enabled and not creep.glide and creep.reason == "off"


# --- closed loop: towards a standing lead ---------------------------------------------------------------------------------------------

# KOVA kova_gapstop_1228 (janpoo 12/28 21:27:51 message 1587084666740154371 '1. A', 22:00:09 message 1587092796739948676 'A'):
# with each target 1.0 m farther these cells only: 10 km/h moreRelaxed tau 0.35 / 0.45 stands up to the target + 1.0 m (inside the
# creep's start door, it stays there - 4.82 / 5.42 m measured), at the stand -0.5 at most for tau 0.45 (-0.49 measured); 20 km/h relaxed
# tau 0.15 / moreRelaxed: the car's lowest up to 0.0005 m/s^2 under before (0.000018-0.000366 measured). Every other cell as it was.
# KOVA: 그 칸만 — 시속 10 km 더 멂 0.35·0.45 끝 목표 +1.0 m 안 · 0.45 서는 순간 -0.5 이상 · 시속 20 km 멂 0.15·더 멂 차 감속 최저
# 0.0005 m/s² 안(k 0·0.25 둘 다), 다른 칸 그대로
# KOVA kova_gapstop3_1228 (janpoo 12/28 23:16:07 message 1587111913332940954 '그냥 바로 하면 안되? 아침에 쓸수있게'): with the glide's early
# adjustment (stand_creep.py glide_late) the tau 0.45 cells stand at -0.05 (4.601 m) - their stand limit back to the old -0.35 (the
# -0.5 above undone; the far band and the other cells as they are). KOVA: 일찍 조절 뒤 0.45 칸 서는 순간 -0.05 — 한도 옛 -0.35 로 되돌림
GAPSTOP_FAR = {(10.0, P.moreRelaxed, 0.35), (10.0, P.moreRelaxed, 0.45)}
GAPSTOP_CAR_MIN = {(20.0, P.relaxed, 0.15), (20.0, P.moreRelaxed, 0.15), (20.0, P.moreRelaxed, 0.35), (20.0, P.moreRelaxed, 0.45)}


@pytest.mark.parametrize("k_true", [0.0, 0.25])
@pytest.mark.parametrize("tau", [0.15, 0.35, 0.45])
@pytest.mark.parametrize("level", LEVELS)
@pytest.mark.parametrize("v0k", [30.0, 20.0, 10.0])
def test_one_even_stop_at_the_target(v0k, level, tau, k_true):
  """From 30 / 20 / 10 km/h behind a lead standing all along (the car's lag 0.15 / 0.35 / 0.45 s, the radar's 0 / 0.25 s): it glides
  in under 20 km/h, the speed never up again (0 rises), one stand at the target +0 to +0.3, never over 0 from the glide to the stand,
  the car never braking harder than before (2cac67857), at the stand -0.35 at most (2cac67857: -0.51 to -0.55), no FCW."""
  target = sc.creep_target(level)
  kw = {"tau": tau, "v0": v0k / 3.6, "radar_bias_s": k_true, "seconds": 30.0}
  rows, old = cg.stop_drive(level, **kw), before(cg.stop_drive, level, **kw)
  s = stop_numbers(rows)
  assert s["glide"] is not None and s["glide_v"] < sc.GLIDE_SPEED, s
  assert s["rises"] == 0 and s["stands"] == 1, s
  cell = (v0k, level, tau)
  far = target + (1.0 if cell in GAPSTOP_FAR else 0.3)  # KOVA kova_gapstop_1228: those cells only
  assert target - 1e-6 <= s["final"] <= far and s["closest"] >= target - 0.3, s
  assert s["plan_max"] <= 1e-9 and not s["fcw"], s
  tol, stand = (0.0005 if cell in GAPSTOP_CAR_MIN else 1e-6), -0.35  # KOVA kova_gapstop_1228 · kova_gapstop3_1228: 서는 순간 옛 -0.35 그대로
  assert min(r["acar"] for r in rows) >= min(r["acar"] for r in old) - tol and s["stand_acar"] >= stand, s


@pytest.mark.parametrize("k_true", [0.0, 0.25])
@pytest.mark.parametrize("tau", [0.15, 0.35, 0.45])
@pytest.mark.parametrize("level", LEVELS)
def test_a_late_glide_from_6_kmh_stops_safe(level, tau, k_true):
  """From 6 km/h the lead is standing 0.5 s only at 4.3-5 km/h (the scene's start): the glide starts late from the plan of -1.1 to -1.3.
  Measured (kova_creepgo4_1224 RESULT 3): never closer than the target - 0.3, no FCW, never under 0 while gliding; it may stand short
  (the stand +0 to +0.9 m) and, more than 1 m short, the creep after a stand of before takes it to the target (one rise)."""
  target = sc.creep_target(level)
  rows = cg.stop_drive(level, tau=tau, v0=6.0 / 3.6, radar_bias_s=k_true, seconds=30.0)
  s = stop_numbers(rows)
  assert s["glide"] is not None and s["closest"] >= target - 0.3 and not s["fcw"], s
  g_end = next(i for i in range(s["glide"] + 1, len(rows)) if rows[i]["why"] != "gliding")
  assert max(r["a"] for r in rows[s["glide"]:g_end]) <= 1e-9
  assert s["rises"] <= 1 and target - 1e-6 <= s["final"] <= target + 1.0, s


@pytest.mark.parametrize("k_true", [0.0, 0.25])
@pytest.mark.parametrize("tau", [0.15, 0.35])
@pytest.mark.parametrize("jit", ["p03", "m03", "p04", "two", "rnd10"])
@pytest.mark.parametrize("v0k", [20.0, 10.0])
def test_a_jumping_radar_ends_it_to_the_stopping_side(v0k, jit, tau, k_true):
  """The radar's vLead off one frame every 0.5 s (+0.3 / -0.3 / +0.4), two in a row every 1 s, or +-0.3 on a tenth of the frames:
  the speed never up again while it glides, an end is to the stopping side in that frame (the plan never over 0 until we stand),
  never closer than before (2cac67857) - 0.05 m or the target - 0.3, no FCW."""
  ev = {"p03": cg3.jump_event(0.3, phase=5), "m03": cg3.jump_event(-0.3, phase=5), "p04": cg3.jump_event(0.4, phase=5),
        "two": cg3.jump_event(0.3, every=20, run=2, phase=5), "rnd10": random_jumps()}[jit]
  kw = {"tau": tau, "v0": v0k / 3.6, "radar_bias_s": k_true, "event": ev, "seconds": 30.0}
  rows, old = cg.stop_drive(P.standard, **kw), before(cg.stop_drive, P.standard, **kw)
  s, o = stop_numbers(rows), stop_numbers(old)
  assert not s["fcw"] and s["closest"] >= min(o["closest"] - 0.05, sc.creep_target(P.standard) - 0.3), (s, o)
  if s["glide"] is not None:
    first_stand = next(i for i in range(1, len(rows)) if rows[i]["v"] == 0.0 and rows[i - 1]["v"] > 0.0)
    assert max(r["a"] for r in rows[s["glide"]:first_stand]) <= 1e-9
    assert rises(rows[:first_stand + 1]) == 0


def random_jumps(seed=7, share=0.1, dv=0.3):
  """+-dv on about `share` of the frames (a fixed draw)."""
  rng = random.Random(seed)
  marks = [(rng.choice((dv, -dv)) if rng.random() < share else 0.0) for _ in range(2000)]

  def event(t, sm):
    jump = marks[int(round(t / DT_MDL)) % len(marks)]
    if jump:
      ld = sm["radarState"].leadOne
      ld.vLead = ld.vLeadK = float(ld.vLead) + jump
  return event


def first_glide(k_true):
  return next(i for i, r in enumerate(cg.stop_drive(radar_bias_s=k_true)) if r["why"] == "start gliding")


def scene(name, k_true):
  """The lead's moves 0.5 s into the glide (or from when we pass 6 km/h - test_creepgo2_1224's scenes via test_creepgo3_1224)."""
  if name.startswith(("back", "leave")) or name in ("still_stopping", "aside"):
    return cg3.scene(name, k_true)
  k = first_glide(k_true) + 10
  t_x = k * DT_MDL - 1e-9
  x_k = cg.stop_drive(seconds=k * DT_MDL + DT_MDL, radar_bias_s=k_true)[k]["x"]
  D0 = cg3.D0

  def lead(t):
    if t >= t_x and name == "lead_moves":
      return {"track": 7001, "x": D0 + 1.0 * min(t - t_x, 1.0), "v": 1.0 if t < t_x + 1.0 else 0.0}
    if t >= t_x and name == "another_track":
      return {"track": 7009, "x": D0, "v": 0.0}
    if t >= t_x and name == "cut_in":
      return {"track": 7010, "x": x_k + 3.0 + 6.0, "v": 0.0}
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
  return {"lead": lead, "event": event, "seconds": 26.0}


@pytest.mark.parametrize("k_true", [0.0, 0.25])
@pytest.mark.parametrize("name", cg3.SCENES)
def test_the_lead_moving_and_the_end_doors_while_gliding(name, k_true):
  """Rolling back -0.2 / -0.35 / -0.5, leaving +0.2 / +0.35, still stopping (1 m/s at -0.5 m/s^2), moving on 1 m/s for 1 s, a new
  number, a cut-in (9 m ahead of us there), the radar and the model lost 0.5 s, the model lead 2 m off, a lead 4 m aside, the gas
  pedal, a button: no FCW (the cut-in: as before), the closest never under before's (2cac67857) - 0.05 m or the target - 0.3,
  a glide end (but the pedal and the button) to the stopping side in that frame - the plan never over min(the last plan, 0)."""
  kw = {"radar_bias_s": k_true, **scene(name, k_true)}
  rows, old = cg.stop_drive(**kw), before(cg.stop_drive, **kw)
  s, o = stop_numbers(rows), stop_numbers(old)
  assert s["fcw"] == o["fcw"] if name == "cut_in" else not s["fcw"]
  floor = o["closest"] - 0.05 if name == "cut_in" else min(o["closest"] - 0.05, sc.creep_target(P.standard) - 0.3)
  assert s["closest"] >= floor, (s, o)
  for i in range(1, len(rows)):
    if (rows[i - 1]["why"] == "gliding" and rows[i]["why"] != "gliding" and rows[i]["v"] >= 0.01 and
        name not in ("pedal", "button")):  # an end door moving (standing - carState.standstill: the stop of before holds us)
      assert rows[i]["a"] <= min(rows[i - 1]["a"], 0.0) + 1e-9, (name, rows[i])


@pytest.mark.parametrize("tau", [0.15, 0.35])
def test_from_50_kmh_to_a_standing_queue_is_as_before_until_the_glide(tau):
  """From 50 km/h to the end of a standing queue: every frame as before (2cac67857) until the glide starts under 20 km/h, then the car
  never braking harder than before's hardest, one stand, no FCW."""
  kw = {"tau": tau, "v0": 50.0 / 3.6, "seconds": 40.0}
  rows, old = cg.stop_drive(**kw), before(cg.stop_drive, **kw)
  s = stop_numbers(rows)
  assert s["glide"] is not None and s["glide_v"] < sc.GLIDE_SPEED
  assert [(r["a"], r["stop"]) for r in rows[:s["glide"]]] == [(r["a"], r["stop"]) for r in old[:s["glide"]]]
  assert min(r["acar"] for r in rows) >= min(r["acar"] for r in old) - 1e-6 and s["stands"] == 1 and not s["fcw"]


def follow_lead(t):
  return {"track": 7002, "x": 25.0 + 8.0 * t, "v": 8.0}


def leave_lead(t):
  return {"track": 7003, "x": 8.0 + max(0.0, t - 2.0) ** 2 * 0.5, "v": max(0.0, t - 2.0)}


@pytest.mark.parametrize("case", ["following", "launch", "TOYOTA_RAV4_TSS2", "HYUNDAI_IONIQ_9 no radar"])
def test_other_scenes_are_as_before(case):
  """Following a moving lead at 29 km/h, launching after a lead that leaves, another car, a Hyundai without a radar: every frame as
  before (2cac67857)."""
  kw = {"following": {"v0": 8.0, "lead": follow_lead, "seconds": 12.0}, "launch": {"v0": 0.0, "lead": leave_lead, "seconds": 12.0},
        "TOYOTA_RAV4_TSS2": {"cp": jf.car_params("TOYOTA_RAV4_TSS2")},
        "HYUNDAI_IONIQ_9 no radar": {"cp": jf.car_params("HYUNDAI_IONIQ_9", radar=False)}}[case]
  rows = cg.stop_drive(**kw)
  assert rows == before(cg.stop_drive, **kw)
  assert not any(r["why"] == "start gliding" for r in rows)
