"""KOVA kova_revgear_1221: the hand-over to the big (eGPU) model waits while the car moves in reverse or neutral (janpoo 12/21 07:12:09
'2. A로해줘', the plan 07:16:35 approved 08:53:07).

The car 12/21 05:54:47 (e151517a9, janpoo's comma): the big model was handed over with nothing engaged while backing at 0.79 m/s (the
B rule: 'not_engaged', also while moving); its pre-runs held modeld's frame loop 0.26 s, the pose after them was not valid (moving: the
stock rule), locationdTemporaryError turned the always-on steering resting in reverse off - 'TAKE CONTROL / Always-on Steering Off'
2 s. Now small_first.handover_reason waits ('gear') while the car moves in reverse or neutral (MOVING_BLOCKED_GEARS), after the
driver's steering and before the rest; at a full standstill there (standstill(), park included) the rules go on as before. Drive, the
other gears and a gear not known (None, no field) as before.
a the rule alone: every gear x engaged or not x speeds x the car's standstill flag x the driver steering - reverse and neutral moving
  'gear', the rest as the 12/17 B rule; the call without the gear (the old form) as before; MOVING_BLOCKED_GEARS pinned; the 0.3 m/s
  standstill with STRICT_STANDSTILL off;
b pick() with modeld's carState as SubMaster reads it (capnp, its gearShifter): R backing 0.79 m/s with nothing engaged waits
  ('gear' in the waiting line), N moving waits, R and N standing hand over, P hands over, D as before (not_engaged, steering, driving,
  standstill), unknown, the other gears and a carState without the field as before; R backing then stopping: the first standing
  frame; R backing then P (12/21 05:54:57.5); the driver steering in R first ('steering'); the inputs' 0.25 s in R standing as before;
c with the child's pre-runs at the hand-over (kova_prerunrt_1218): backing - no pre-run; stopped in R - the pre-runs that frame, the
  frame after them sends a valid pose (pose_still_after_pause) and the big model takes over; a gear not known - as before (the
  pre-runs while backing, the pose after them not valid: what the car did on 12/21).
KOVA: 후진·중립 움직임 = 넘김 기다림('gear') — a 규칙 표(기어 모두·옛 꼴 부름 같음·상수) · b pick(진짜 carState) R·N 기다림·섬 넘김·P·D·
그 밖 기어·모름 그대로·서는 장 넘김·R 뒤 P 넘김·핸들 누름 먼저·0.25 s 신선도 그대로 · c 자식 가짜 입력: 후진 움직임 0번 → 선 장에서 가짜
입력 → 다음 장 자세값 참·넘김 / 기어 모름 = 앞 꼴(움직이며 가짜 입력·자세값 거짓).
"""
import itertools
from types import SimpleNamespace

import pytest

import openpilot.cereal.messaging as messaging
from opendbc.car.structs import car
from openpilot.kovapilot.models import small_first as sf
from openpilot.kovapilot.tests import test_prerun_handover_1218 as tph
from openpilot.kovapilot.tests import test_prerun_pause_1218 as tpp
from openpilot.kovapilot.tests import test_small_model_first_1217 as tsm

GearShifter = car.CarState.GearShifter
GEAR_NAMES = [name for name, _ in GearShifter.schema.enumerants.items()]
BLOCKED = ("reverse", "neutral")
R, N, P, D = "reverse", "neutral", "park", "drive"
SPEEDS = [0., 0.005, 0.009, 0.011, 0.28, 0.79, 2., 20.]  # m/s: standing, under and over the strict 0.01, rolling, backing, driving
STRICT = 0.01


def _b_rule(lat: bool, long: bool, v: float, still: bool, steering: bool):
  """The 12/17 B rule as it was (b855ce6f0 handover_reason, STRICT_STANDSTILL on): the expectation for every gear but R and N."""
  if steering:
    return None, ["steering"]
  if not (lat or long):
    return "not_engaged", []
  if still and abs(v) < STRICT:
    return "standstill", []
  return None, ["driving"]


# ---- a the rule alone ----------------------------------------------------------------------------------------------------------
def test_a_the_blocked_gears_are_reverse_and_neutral_only():
  assert sf.MOVING_BLOCKED_GEARS == (GearShifter.reverse, GearShifter.neutral)
  assert sorted(n for n in GEAR_NAMES if getattr(GearShifter, n) in sf.MOVING_BLOCKED_GEARS) == sorted(BLOCKED)
  assert None not in sf.MOVING_BLOCKED_GEARS and "unknown" in GEAR_NAMES and "park" in GEAR_NAMES  # not known, P: as before


@pytest.mark.parametrize("gear", [None, *GEAR_NAMES])
def test_a_the_rule_for_every_gear(gear):
  value = None if gear is None else getattr(GearShifter, gear)
  n_gear = 0
  for lat, long, v, still, steering in itertools.product([False, True], [False, True], SPEEDS, [False, True], [False, True]):
    kw = {"lat_active": lat, "long_active": long, "v_ego": v, "car_standstill": still, "steering_pressed": steering}
    old = _b_rule(lat, long, v, still, steering)
    got = sf.handover_reason(**kw, gear_shifter=value)
    # kova_revgear2_1221 (janpoo 12/21 '1. A'): nothing engaged in the last of a stop (<= 0.3 m/s or the flag, not yet standing) waits
    rolling = not (lat or long) and not steering and (abs(v) <= 0.3 or still) and not (still and abs(v) < STRICT)
    if gear in BLOCKED and not steering and not (still and abs(v) < STRICT):
      assert got == (None, ["gear"]), (kw, gear)
      n_gear += 1
    else:
      assert got == ((None, ["rolling"]) if rolling else old), (kw, gear)  # the steering first; standing there (P too), the rest: B
    assert sf.handover_reason(**kw) == ((None, ["rolling"]) if rolling else old)  # the call without the gear (the old form)
  assert n_gear == (2 * 2 * (len(SPEEDS) * 2 - 3) if gear in BLOCKED else 0)  # moving: all but the three strict standstills


def test_a_the_capnp_gear_as_modeld_reads_it():
  # the carState gearShifter of a SubMaster message (capnp enum): R and N moving wait, the rest as before; standing, all go on
  for name in GEAR_NAMES:
    gear = _cs(name).gearShifter
    moving = sf.handover_reason(lat_active=False, long_active=False, v_ego=0.79, car_standstill=False, steering_pressed=False,
                                gear_shifter=gear)
    standing = sf.handover_reason(lat_active=False, long_active=False, v_ego=0., car_standstill=True, steering_pressed=False,
                                  gear_shifter=gear)
    assert moving == ((None, ["gear"]) if name in BLOCKED else ("not_engaged", [])), name
    assert standing == ("not_engaged", []), name


def test_a_strict_standstill_off_reverse_stands_under_the_old_speed(monkeypatch):
  # carrot (b) off: standstill() is vEgo < 0.3 m/s (no new limit of our own - the rule's standstill() as it is)
  monkeypatch.setattr(sf, "STRICT_STANDSTILL", False)
  kw = {"lat_active": False, "long_active": False, "car_standstill": False, "steering_pressed": False, "gear_shifter": GearShifter.reverse}
  assert sf.handover_reason(v_ego=0.29, **kw) == ("not_engaged", [])
  assert sf.handover_reason(v_ego=0.3, **kw) == (None, ["gear"])


# ---- b pick() with modeld's carState ---------------------------------------------------------------------------------------------
def _cs(gear, v: float = 0., standstill: bool = False, steering: bool = False):
  """carState as modeld's SubMaster reads it (a capnp reader); gear None: the field never set (an older input - unknown)."""
  msg = messaging.new_message("carState")
  if gear is not None:
    msg.carState.gearShifter = gear
  msg.carState.vEgo, msg.carState.standstill, msg.carState.steeringPressed = v, standstill, steering
  return messaging.log_from_bytes(msg.to_bytes()).carState


def _sm(gear, *, v=0., standstill=False, steering=False, lat=False, long=False, stale=(), fake=False):
  cs = SimpleNamespace(standstill=standstill, steeringPressed=steering) if fake else _cs(gear, v, standstill, steering)
  return tsm.FrameSM(stale, (), carControl=SimpleNamespace(latActive=lat, longActive=long), carState=cs)


ENGAGED = {"lat": True, "long": True}
PICK_TABLE = [  # (case, gear, sm, vEgo, hand over now (its reason) or the waits)
  ("R backing 0.79 m/s, nothing engaged (12/21 05:54:47)", R, {"v": 0.79}, ["gear"]),
  ("R backing, steering only", R, {"v": 0.79, "lat": True}, ["gear"]),
  ("R rolling 1 km/h with the car's standstill flag", R, {"v": 0.28, "standstill": True}, ["gear"]),
  ("R at 0.011 m/s with the car's standstill flag", R, {"v": 0.011, "standstill": True}, ["gear"]),
  ("R the car says it moves at 0 m/s", R, {"v": 0.}, ["gear"]),
  ("N rolling 2 m/s, nothing engaged", N, {"v": 2.}, ["gear"]),
  ("N coasting 20 m/s, steering only (always-on)", N, {"v": 20., "lat": True}, ["gear"]),
  ("R full standstill, nothing engaged", R, {"standstill": True}, "not_engaged"),
  ("R under the strict 0.01 m/s, standing", R, {"v": 0.009, "standstill": True}, "not_engaged"),
  ("R full standstill, engaged", R, {"standstill": True, **ENGAGED}, "standstill"),
  ("N full standstill", N, {"standstill": True}, "not_engaged"),
  ("P standing", P, {"standstill": True}, "not_engaged"),
  ("P at 0.02 m/s (12/21 05:54:57.5)", P, {"v": 0.02, "standstill": True}, ["rolling"]),  # kova_revgear2_1221: the last of a stop
  ("D driving, nothing engaged", D, {"v": 20.}, "not_engaged"),
  # kova_egpu3ga_1224 (janpoo 12/24 08:25:40·08:31:58 '3.가', small_first.MOVING_PRESS_HANDOVER - the pin moved on purpose): engaged and
  # moving the driver's force is the hand-over now
  ("D the driver steers", D, {"v": 20., "steering": True, "lat": True}, "steering"),
  ("D engaged, driving", D, {"v": 20., **ENGAGED}, ["driving"]),
  ("D engaged, full standstill", D, {"standstill": True, **ENGAGED}, "standstill"),
  ("unknown backing, nothing engaged", "unknown", {"v": 0.79}, "not_engaged"),
  ("no gear field (an older input) backing, nothing engaged", None, {"v": 0.79}, "not_engaged"),
  ("a fake carState without gearShifter, moving, nothing engaged", None, {"v": 0.79, "fake": True}, "not_engaged"),
  ("sport moving, nothing engaged", "sport", {"v": 2.}, "not_engaged"),
  ("low moving, nothing engaged", "low", {"v": 2.}, "not_engaged"),
  ("manumatic moving, engaged", "manumatic", {"v": 20., **ENGAGED}, ["driving"]),
  ("R the driver steers, backing", R, {"v": 0.79, "steering": True}, ["steering"]),
  ("R the driver steers, standing", R, {"standstill": True, "steering": True}, ["steering"]),
  ("R stale carState, standing", R, {"standstill": True, "stale": ("carState",)}, ["stale_carState"]),
  ("R stale carControl, standing", R, {"standstill": True, "stale": ("carControl",)}, ["stale_carControl"]),
  ("R stale carState, backing (the gear first)", R, {"v": 0.79, "stale": ("carState",)}, ["gear"]),
]


@pytest.mark.parametrize("case,gear,kw,expect", PICK_TABLE, ids=[c[0] for c in PICK_TABLE])
def test_b_pick_with_the_gear(case, gear, kw, expect):
  first, small, big, rec, lines = tsm._ready()
  tsm._small_frame(first)
  sm, v = _sm(gear, **kw), max(kw.get("v", 0.), 0.)  # modeld: v_ego = max(carState.vEgo, 0.)
  got = first.pick(small, sm, tsm.DH, v)
  if isinstance(expect, str):
    assert got is big and first.state == sf.BIG and first.handover["reason"] == expect
    assert ("put", "ChestnutActive", True) in rec and ("handed_over",) in rec
  else:
    for _ in range(100):  # 5 s more: no limit, as before
      assert first.pick(small, sm, tsm.DH, v) is small
    assert first.state == sf.READY and ("put", "ChestnutActive", True) not in rec
    assert [phase for phase, _ in lines] == ["big_loaded", "deferred"] and lines[1][1]["waits"] == expect


@pytest.mark.parametrize("age_ns,expect", [(250_000_000, "not_engaged"), (250_000_001, ["stale_carState"])], ids=["0.25s", "over"])
def test_b_the_inputs_quarter_second_in_reverse_standing(age_ns, expect):
  # carrot (a) as before: carState 0.25 s old is still new, a nanosecond more is not (R standing, the gear rule lets it through)
  first, small, big, _, lines = tsm._ready()
  sm = _sm(R, standstill=True)
  sm.logMonoTime["carState"] = tsm.NOW_NS - age_ns
  got = first.pick(small, sm, tsm.DH, 0.)
  if isinstance(expect, str):
    assert got is big and first.handover["reason"] == expect
  else:
    assert got is small and lines[-1][1]["waits"] == expect


@pytest.mark.parametrize("end", ["stops", "park"])
def test_b_backing_then_stopping_hands_over_at_the_first_standing_frame(end):
  # 12/21 05:54:39.6 D -> R, backing 0.6-0.8 m/s (the driver steering now and then), 05:54:57.5 P: no hand-over while backing
  clock = tsm.Clock()
  first, small, big, _, lines = tsm._ready(clock)
  tsm._small_frame(first)
  frames = [(R, 0.58, False, False), (R, 0.79, False, True), (R, 0.79, False, False), (R, 0.8, False, False), (R, 0.3, False, False),
            (R, 0.05, False, False), (R, 0.03, True, False)]  # the last: the car's standstill flag, still 0.03 m/s
  for i, (gear, v, still, steering) in enumerate(frames):
    clock.t = 100. + i * 1.5  # a waiting line each frame (DEFER_LOG_S 1 s apart)
    assert first.pick(small, _sm(gear, v=v, standstill=still, steering=steering), tsm.DH, v) is small, i
  clock.t += 1.5
  last = _sm(R, standstill=True) if end == "stops" else _sm(P, v=0.02, standstill=True)
  got = first.pick(small, last, tsm.DH, 0. if end == "stops" else 0.02)
  if end == "park":  # kova_revgear2_1221 (janpoo 12/21 '1. A'): P at 0.02 m/s with the flag is the last of a stop - it waits
    assert got is small and first.state == sf.READY
    assert [fields["waits"] for phase, fields in lines if phase == "deferred"] == [["gear"], ["steering"], ["gear"], ["rolling"]]
    return
  assert got is big
  assert first.state == sf.BIG and first.handover["reason"] == "not_engaged"
  assert first.handover["v"] == (0. if end == "stops" else 0.02) and first.handover["waited_s"] == round(len(frames) * 1.5, 2)
  waits = [fields["waits"] for phase, fields in lines if phase == "deferred"]
  assert waits == [["gear"], ["steering"], ["gear"]]  # the waiting lines only when the reasons change


def test_b_the_same_drive_as_before_frame_by_frame():
  # a drive in D (engaged, the driver steering, steering only, then standing): the same picks and lines with D, unknown, the field
  # never set and a fake carState without it (the old input)
  seq = [{"v": 20., **ENGAGED}, {"v": 20., "steering": True, "lat": True}, {"v": 15., "lat": True}, {"standstill": True, **ENGAGED}]
  runs = {}
  for gear, fake in ((D, False), ("unknown", False), (None, False), (None, True)):
    clock = tsm.Clock()
    first, small, big, _, lines = tsm._ready(clock)
    tsm._small_frame(first)
    for i, kw in enumerate(seq[:-1] * 3):
      clock.t = 100. + i * 1.5
      got = first.pick(small, _sm(gear, fake=fake, **kw), tsm.DH, kw.get("v", 0.))
      # kova_egpu3ga_1224 (janpoo 12/24 08:25:40·08:31:58 '3.가', small_first.MOVING_PRESS_HANDOVER - the pin moved on purpose): the
      # driver steering engaged at 20 m/s (the second frame) is the hand-over now ('steering') - the standing frame no longer comes
      if i == 1:
        assert got is big
        break
      assert got is small
    runs[(gear, fake)] = ([f["waits"] for p, f in lines if p == "deferred"], first.handover["reason"], first.handover["waited_s"])
  assert runs[(D, False)] == ([["driving"]], "steering", 1.5)
  assert all(run == runs[(D, False)] for run in runs.values()), runs


# ---- c with the child's pre-runs at the hand-over -------------------------------------------------------------------------------
def _sm_child(gear, *, v=0., standstill=False, fake=False):
  cs = SimpleNamespace(standstill=standstill, steeringPressed=False) if fake else _cs(gear, v, standstill)
  return tph._SM(carControl=SimpleNamespace(latActive=False, longActive=False), carState=cs)


def _frame(first, model, sm, v):
  """One frame in modeld's order: pick, (the model's run,) the 3부 pose note, then the 2부 one (test_prerun_posevalid_1218's)."""
  model = first.pick(model, sm, None, v)
  return model, first.pose_still_after_pause(v, sm["carState"].standstill), first.pre_run_paused()


def test_c_backing_no_pre_run_then_stopped_the_pre_runs_a_valid_pose_and_the_hand_over():
  first, child = tpp._child_first(tpp.PASSED)
  model = "small"
  for _ in range(20):  # backing 0.79 m/s with nothing engaged: the gear wait - no pre-run, the frame loop never held
    model, pose, paused = _frame(first, model, _sm_child(R, v=0.79), 0.79)
    assert (model, pose, paused) == ("small", False, False) and not child.warmups()
  model, pose, paused = _frame(first, model, _sm_child(R, standstill=True), 0.)  # stopped in R: the pre-runs this frame
  assert model == "small" and child.warmups() and (pose, paused) == (False, True)
  model, pose, paused = _frame(first, model, _sm_child(R, standstill=True), 0.)  # the frame after: still standing
  assert model is child and first.state == sf.BIG and first.handover["reason"] == "not_engaged" and first.handover["v"] == 0.
  assert (pose, paused) == (True, False)  # its pose valid: standing, the 0.25 s missed moved nothing (no locationdTemporaryError)


@pytest.mark.parametrize("fake", [False, True], ids=["unknown", "no_field"])
def test_c_a_gear_not_known_as_before_the_pre_runs_while_backing(fake):
  # what the car did on 12/21 (e151517a9 had no gear rule): the pre-runs while backing, the pose after them not valid (stock)
  first, child = tpp._child_first(tpp.PASSED)
  model, pose, paused = _frame(first, "small", _sm_child("unknown", v=0.79, fake=fake), 0.79)
  assert model == "small" and child.warmups() and (pose, paused) == (False, True)
  model, pose, paused = _frame(first, model, _sm_child("unknown", v=0.79, fake=fake), 0.79)
  assert model is child and first.state == sf.BIG and first.handover["reason"] == "not_engaged" and (pose, paused) == (False, False)
