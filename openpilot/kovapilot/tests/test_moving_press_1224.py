"""KOVA kova_egpu3ga_1224: carrot's way of the hand-over while driving - janpoo 12/24 08:25:40 글 1585438273130467440 '3.가 까지 적용',
08:31:58 글 1585439859038752821 'carrot 방식의 빅 모델 전환까지 적용하고 차량에서 실제 테스트' (the parent's 06:38:46 3(가)).
small_first.MOVING_PRESS_HANDOVER (moving_press_reason), PRESS_WAIT_BLINKER, PRE_RUN_AHEAD (READY_S, ROUND_DELAYS_S, ROUNDS) and
QUIET_FIRST (MOVING_FIRST_WAIT_S, big_model_proc.BigModelProxy.run). Fakes with fake clocks - nothing sleeps - then a real child:
1 the rule's table: engaged and moving with the driver's force = the moment, a turn signal waits, R/N moving, standing and nothing
engaged still wait, stale inputs wait, everything else handover_reason's (287ea6e9e) - off: its answers everywhere; 2 the rounds
ahead: right after the load behind the frame loop (nothing waited for), a passed one used READY_S at the first frame the rule allows,
unused it expires and a new round starts behind, meanwhile the small model; 3 failed rounds: slow / disturbed again 10 s and 30 s
later and the third the small model this start, a NaN, an error, no answer or the clearing at once, an expiry no failure; 4 modeld's
frame loop at 20 Hz (31 ms / 45 ms) engaged at 100 km/h, the hand-over at the frame of the force: no frame dropped, every pose valid,
the 2 s join; the first frame late: the quiet way back - no output that frame, the frames it drops at each wait; 5 a real child: the
first frame of a hand-over while moving late, a NaN or the child gone through modeld's OutputHold: no raise (no stock fallback, no
ChestnutActive, no bigModelFailed), the small model from the next frame, the child ended; the second frame late: the stock fallback;
6 the switches off.
KOVA: 1 규칙 표(바뀐 칸 하나) · 2 미리 가짜 입력(불러온 직후·30초 유효·만료면 새 판) · 3 실패 셈(10·30초, 3판·곧바로) · 4 장 루프 모의
20 Hz 시속 100 km(핸들 힘 장에 넘김, 첫 장 늦음 = 조용한 되돌림의 떨어진 장) · 5 진짜 자식 첫 장 늦음·NaN·죽음 = 조용한 되돌림 · 6 끔.
"""
import itertools
import math
import os
import threading
from types import SimpleNamespace

import pytest

import openpilot.cereal.messaging as messaging
from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.common.swaglog import cloudlog
from openpilot.kovapilot.models import big_model_proc as bmp
from openpilot.kovapilot.models import small_first as sf
from openpilot.kovapilot.models.output_hold import OutputHold
from openpilot.kovapilot.tests import test_prerun_behind_1224 as tpb
from openpilot.kovapilot.tests import test_prerun_handover_1218 as tph
from openpilot.kovapilot.tests import test_small_model_first_1217 as tsm

GearShifter = car.CarState.GearShifter
MAIN, BEHIND, BACK, STEP = tpb.MAIN, tpb.BEHIND, tpb.BACK, tpb.STEP
DT, SMALL_S, BIG_S = tpb.DT, tpb.SMALL_S, tpb.BIG_S
V30, V100 = 30 / 3.6, 100 / 3.6  # m/s
ENGAGED = {"lat": True, "long": True, "standstill": False}
DRIVE = dict(ENGAGED)  # engaged and moving, no force: waits ('driving')
PRESS = {**ENGAGED, "steering": True}  # ... the driver's force on the wheel: the moment
SLOW = (0.0606, 0.0602, 0.0)  # a judged probe 60.2 ms alone: slow
K_SMALL, K_BIG, A_SMALL, A_BIG = 0.0010, 0.0030, 0.20, -0.10  # the two models' curvature and acceleration in the frame loop sim


@pytest.fixture
def catch():
  h = tpb.Catch()
  cloudlog.addHandler(h)
  try:
    yield h
  finally:
    cloudlog.removeHandler(h)


def _sm(*, steering=False, lat=False, long=False, standstill=True, gear=None, left=False, right=False, old=False):
  """modeld's SubMaster as pick() reads it, the turn signals too (carState leftBlinker / rightBlinker)."""
  sm = tph._SM(carControl=SimpleNamespace(latActive=lat, longActive=long),
               carState=SimpleNamespace(standstill=standstill, steeringPressed=steering, gearShifter=gear, leftBlinker=left,
                                        rightBlinker=right))
  if old:  # car inputs older than FRESH_S
    sm = type("Old", (tph._SM,), {"logMonoTime": dict.fromkeys(sf.FRESH_INPUTS, -10 ** 9)})(sm)
  return sm


def _fsm(*, steering=False, lat=False, long=False, standstill=True, gear=None, left=False, right=False, old=False):
  """The same for test_small_model_first_1217's SmallFirst (its logMonoTime clock: tsm.FrameSM, fresh unless old)."""
  return tsm.FrameSM(sf.FRESH_INPUTS if old else (), (), carControl=SimpleNamespace(latActive=lat, longActive=long),
                     carState=SimpleNamespace(standstill=standstill, steeringPressed=steering, gearShifter=gear, leftBlinker=left,
                                              rightBlinker=right))


def _capnp_cs(gear, v: float, standstill: bool, steering: bool, left: bool, right: bool):
  """carState as modeld's SubMaster reads it (a capnp reader)."""
  msg = messaging.new_message("carState")
  msg.carState.gearShifter = gear
  msg.carState.vEgo, msg.carState.standstill, msg.carState.steeringPressed = v, standstill, steering
  msg.carState.leftBlinker, msg.carState.rightBlinker = left, right
  return messaging.log_from_bytes(msg.to_bytes()).carState


def _rule(**kw):
  """pick's rule (_rule) on these inputs: the one new cell first, else handover_reason."""
  got = sf.moving_press_reason(**kw)
  return got if got is not None else sf.handover_reason(**{k: v for k, v in kw.items() if k != "blinker"})


class _Ahead(tpb._Behind):
  """tpb._Behind as the real proxy is now: kova_place and kova_go_back once per round (a place after a move back sends PLACE again),
  the quiet way back's hooks (kova_first_wait_s, kova_quiet) and modeld's frames through the real BigModelProxy.run around a fake child
  on the frame loop's clock (runs: each real frame's seconds, 'nan' or 'dead'; else BIG_S; over its wait: late)."""

  def __init__(self, timer, script=(), *, reset=None, order=None, clock=None, runs=()):
    super().__init__(timer, script, reset=reset, order=order)
    self.kova_placed = False
    self.kova_first_wait_s = None
    self.kova_quiet = None
    self.kova_frames = 0
    self.last_wait_s = None
    self.kova_nonfinite = None
    self.kova_hold_backup = None
    self.clock = clock
    self.runs = list(runs)
    self.waits: list = []

  def kova_place(self):
    if self.kova_placed:
      return
    self.kova_placed = True
    self.kova_back = None
    self._note("PLACE")

  def kova_go_back(self):
    if self.kova_back is None:
      self._note("BACK")
      self.kova_back = dict(BACK)
      self.kova_placed = False
    return self.kova_back

  run = bmp.BigModelProxy.run  # the real one: the quiet way back on the first frame given kova_quiet

  def _run(self, bufs, transforms, inputs, after_enqueue=None):
    wait = bmp.FIRST_FRAME_WAIT_S if self.kova_frames == 0 else bmp.FRAME_WAIT_S
    if self.kova_frames == 0 and self.kova_first_wait_s is not None:
      wait = self.kova_first_wait_s
    self.waits.append(wait)
    self.kova_frames += 1
    step = self.runs.pop(0) if self.runs else BIG_S
    if step == "dead":
      self.clock.t += 0.002
      raise RuntimeError("the big model process ended (code 9)")
    if step == "nan":
      self.clock.t += BIG_S
      self.kova_nonfinite = [math.nan]
      raise RuntimeError("model output not finite")
    if step > wait:
      self.clock.t += wait
      self.last_wait_s = wait
      raise RuntimeError(f"the big model process late: no answer in {wait:.3f} s")
    self.clock.t += step
    self.last_wait_s = step
    return {"out": 1}


def _ready(child, clock, timer=None, order=None):
  first, params = tpb._ready(child, clock=clock, timer=timer or tph._Tick(), order=order)
  return first, params


def _p(first, kw=None, v=V100, model="small"):
  return first.pick(model, _sm(**(kw or {})), None, v)


def _passed(first, clock, kw=None, v=V100) -> None:
  """The load seen (the first round starts behind), its end, taken at the next frame."""
  assert _p(first, kw or DRIVE, v) == "small" and first._behind_started and first._round_no == 1
  assert tpb._round(first)["ok"] is True
  clock.t += DT
  assert _p(first, DRIVE, v) == "small" and first._ready_at == clock.t


# ---- 1 the rule's table ---------------------------------------------------------------------------------------------------------
SPEEDS = [0., 0.005, 0.2, 2., V30, V100]  # m/s: standing, under the strict 0.01, the last of a stop, rolling, 30 and 100 km/h
GEARS = [None, GearShifter.drive, GearShifter.park, GearShifter.sport, GearShifter.reverse, GearShifter.neutral]


def test_1_one_cell_changed_everything_else_handover_reasons():
  assert (sf.MOVING_PRESS_HANDOVER, sf.PRESS_WAIT_BLINKER) == (True, True)
  n = {"steering": 0, "blinker": 0, "same": 0}
  for lat, long, v, still, press, gear, blinker in itertools.product([False, True], [False, True], SPEEDS, [False, True],
                                                                     [False, True], GEARS, [False, True]):
    kw = {"lat_active": lat, "long_active": long, "v_ego": v, "car_standstill": still, "steering_pressed": press, "gear_shifter": gear}
    old = sf.handover_reason(**kw)  # 287ea6e9e's answers (its source e0dfacd41's to the byte: test_prerun_behind_1224 test_7)
    got = _rule(**kw, blinker=blinker)
    if press and (lat or long) and not (still and abs(v) < 0.01) and gear not in (GearShifter.reverse, GearShifter.neutral):
      assert old == (None, ["steering"]), kw  # the cell that changed: it waited for the force to end
      assert got == ((None, ["blinker"]) if blinker else ("steering", [])), (kw, blinker)
      n["blinker" if blinker else "steering"] += 1
    else:
      assert got == old, (kw, blinker)  # R / N moving, standing, nothing engaged with the force: still 'steering'; the rest as before
      n["same"] += 1
  assert n["steering"] == n["blinker"] == 3 * 10 * 4  # engaged 3 x not standing 10 x the gears but R and N 4
  assert sum(n.values()) == 4 * 12 * 2 * 6 * 2


NAMED = [
  ("30 km/h engaged, the force", {**PRESS}, V30, None, "steering"),
  ("100 km/h engaged, the force", {**PRESS}, V100, None, "steering"),
  ("100 km/h steering only (always-on), the force", {"lat": True, "standstill": False, "steering": True}, V100, None, "steering"),
  ("100 km/h acceleration only, the force", {"long": True, "standstill": False, "steering": True}, V100, None, "steering"),
  ("100 km/h engaged, the force, left signal", {**PRESS, "left": True}, V100, None, ["blinker"]),
  ("100 km/h engaged, the force, right signal", {**PRESS, "right": True}, V100, None, ["blinker"]),
  ("100 km/h engaged, a signal, no force", {**DRIVE, "left": True}, V100, None, ["driving"]),
  ("100 km/h engaged, no force", {**DRIVE}, V100, None, ["driving"]),
  ("R backing engaged, the force", {**PRESS}, 0.8, GearShifter.reverse, ["steering"]),
  ("R backing engaged, the force let go", {**DRIVE}, 0.8, GearShifter.reverse, ["gear"]),
  ("N rolling engaged, the force", {**PRESS}, 2., GearShifter.neutral, ["steering"]),
  ("engaged at a full standstill, the force", {"lat": True, "long": True, "steering": True}, 0., None, ["steering"]),
  ("engaged at a full standstill, let go", {"lat": True, "long": True}, 0., None, "standstill"),
  ("nothing engaged at 30 km/h, the force", {"standstill": False, "steering": True}, V30, None, ["steering"]),
  ("nothing engaged at 30 km/h, let go", {"standstill": False}, V30, None, "not_engaged"),
  ("nothing engaged, the last of a stop, let go", {"standstill": False}, 0.2, None, ["rolling"]),
  ("100 km/h engaged, the force, inputs not fresh", {**PRESS, "old": True}, V100, None, ["stale_carState", "stale_selfdriveState",
                                                                                         "stale_carControl"]),
]


@pytest.mark.parametrize("case,kw,v,gear,expect", NAMED, ids=[c[0] for c in NAMED])
def test_1_pick_on_the_named_cells(case, kw, v, gear, expect):
  first, small, big, _rec, lines = tsm._ready()
  tsm._small_frame(first)
  got = first.pick(small, _fsm(**kw, gear=gear), tsm.DH, v)
  if isinstance(expect, str):
    assert got is big and first.state == sf.BIG and first.handover["reason"] == expect
    assert first.handover["press"] is kw.get("steering", False) and first.handover["blinker"] is False
  else:
    assert got is small and first.state == sf.READY and lines[-1] == ("deferred", {"waits": expect, "waited_s": 0.})


def test_1_the_capnp_carstate_as_modeld_reads_it():
  for left, right, expect in ((False, False, "steering"), (True, False, None), (False, True, None)):
    first, small, big, _rec, lines = tsm._ready()
    sm = tsm.FrameSM(carControl=SimpleNamespace(latActive=True, longActive=True),
                     carState=_capnp_cs(GearShifter.drive, V100, False, True, left, right))
    got = first.pick(small, sm, tsm.DH, V100)
    assert (got is big and first.handover["reason"] == expect) if expect else (got is small and lines[-1][1]["waits"] == ["blinker"])


def test_1_a_signal_on_the_way_waits_its_lines_on_a_change():
  """100 km/h engaged, a lane change (the signal, the push) then the force alone: the waits' lines on a change, then the hand-over."""
  clock = tsm.Clock()
  first, small, big, _, lines = tsm._ready(clock)
  tsm._small_frame(first)
  seq = [(DRIVE, 20), ({**DRIVE, "left": True}, 20), ({**PRESS, "left": True}, 30), ({**DRIVE, "left": True}, 10), (DRIVE, 10),
         (PRESS, 1)]
  got, i = None, 0
  for kw, frames in seq:
    for _ in range(frames):
      clock.t = 100. + i * sf.DT_MDL
      got = first.pick(small, _fsm(**kw), tsm.DH, V100)
      i += 1
  assert got is big and first.handover["reason"] == "steering" and first.handover["waited_s"] == round((i - 1) * sf.DT_MDL, 2) == 4.5
  assert first.handover["press"] is True and first.handover["blinker"] is False
  waits = [(f["waits"], f["waited_s"]) for p, f in lines if p == "deferred"]
  assert waits == [(["driving"], 0.), (["blinker"], 2.), (["driving"], 3.5)]  # the signal alone: driving; with the push: blinker


# ---- 2 the rounds ahead ---------------------------------------------------------------------------------------------------------
def test_2_right_after_the_load_behind_then_the_hand_over_at_the_frame_of_the_force(catch):
  assert (sf.PRE_RUN_AHEAD, sf.READY_S, sf.ROUND_DELAYS_S, sf.ROUNDS) == (True, 30., (10., 30., 60.), 3)
  clock, timer = tph._Tick(), tph._Tick()
  child = _Ahead(timer, clock=clock)
  child.gate = threading.Event()
  first, params = _ready(child, clock, timer)
  assert child.calls == [] and first._behind_on()  # the watcher made the round's thread, nothing called yet
  assert _p(first, DRIVE) == "small" and first._behind_started and first._round_no == 1  # the frame that saw the load: started
  assert child.at_gate.wait(10)  # it runs - the frame loop waited for nothing
  clock.t += DT
  assert _p(first, PRESS) == "small" and first.state == sf.READY  # the force meanwhile: the small model (no passed round yet)
  child.gate.set()
  assert tpb._round(first)["ok"] is True
  for _ in range(60):  # 3 s driving engaged, no force: the small model
    clock.t += DT
    assert _p(first, DRIVE) == "small"
  clock.t += DT
  assert _p(first, PRESS) is child and first.state == sf.BIG  # the force: that frame
  assert child.ops(MAIN) == ["RT"] and child.ops(BEHIND) == ["PLACE"] + ["PROBE"] * 5 + ["RESET"] and child.measured == [True] * 5
  ho = first.handover
  assert ho["reason"] == "steering" and ho["press"] is True and ho["blinker"] is False and ho["lat"] and ho["long"]
  assert ho["v"] == round(V100, 3) and ho["round"] == 1 and ho["fails"] == 0 and ho["ahead_age_s"] == round(60 * DT, 2)
  assert ho["first_wait_ms"] == 80.0 and child.kova_first_wait_s == sf.MOVING_FIRST_WAIT_S == 0.080 and bmp.FRAME_WAIT_S == 0.100
  assert ("ChestnutActive", True) not in params.put  # not before its first good frame (QUIET_FIRST)
  pre = catch.last("pre_run")
  assert pre["at"] == "ahead" and pre["round"] == 1 and pre["why"] == "load" and pre["fails"] == 0 and pre["ok"] is True
  assert pre["handover_reason"] is None and "waited_ms" not in pre and "sched" not in pre  # the watcher's thread: no scheduling move
  assert catch.last("big_loaded")["pre_run_at"] == "ahead"
  assert first.pre_run_paused() is False and first.pose_still_after_pause(V100, False) is False  # no frame held
  tpb._first_big(first)
  assert ("ChestnutActive", True) in params.put and catch.last("handover")["reason"] == "steering"


def test_2_a_standstill_frame_within_ready_s_hands_over_at_once_too(catch):
  clock = tph._Tick()
  child = _Ahead(tph._Tick(), clock=clock)
  first, params = _ready(child, clock)
  _passed(first, clock)
  clock.t += 12.
  assert _p(first, {"lat": True, "long": True}, 0.) is child and first.handover["reason"] == "standstill"
  assert first.handover["first_wait_ms"] == 500.0 and child.kova_first_wait_s is None and ("ChestnutActive", True) in params.put


def test_2_unused_it_expires_a_new_round_starts_behind_meanwhile_the_small_model(catch):
  clock = tph._Tick()
  child = _Ahead(tph._Tick(), clock=clock)
  first, _ = _ready(child, clock)
  _passed(first, clock)
  t_ready = clock.t
  clock.t = t_ready + sf.READY_S - 0.05
  assert _p(first, DRIVE) == "small" and first._ready_at == t_ready and first._round_no == 1  # 29.95 s: still good
  child.gate, child.gate_at = threading.Event(), 6  # the second round's first probe holds it
  clock.t = t_ready + sf.READY_S
  assert _p(first, PRESS) == "small" and first._ready_at is None and first._round_no == 2  # 30 s: expired, a new one - that frame waits
  exp = catch.last("deferred")
  assert exp["waits"] == ["ahead_expired"] and exp["age_s"] == 30.0 and exp["round"] == 2
  assert child.at_gate.wait(10)
  for _ in range(10):
    clock.t += DT
    assert _p(first, PRESS) == "small"  # the force while it runs: the small model
  child.gate.set()
  assert tpb._round(first)["ok"] is True
  clock.t += DT
  assert _p(first, PRESS) is child and first.handover["round"] == 2 and first.handover["fails"] == 0  # the expiry: no failure
  pre = catch.last("pre_run")
  assert pre["round"] == 2 and pre["why"] == "expired" and pre["fails"] == 0 and pre["sched"]["policy"] == os.SCHED_OTHER
  assert pre["sched"]["cores"] == sorted(os.sched_getaffinity(0))  # the frame loop's thread took the watcher's scheduling first
  assert child.ops(BEHIND) == ["PLACE"] + (["PROBE"] * 5 + ["RESET"]) * 2  # placed once: nothing moved it back
  assert child.ops(MAIN) == ["RT"] and catch.phases().count("pre_run") == 2


def test_2_the_expiry_line_once_a_minute_the_rest_counted(catch):
  clock = tph._Tick()
  child = _Ahead(tph._Tick(), clock=clock)
  first, _ = _ready(child, clock)
  _passed(first, clock)
  for k in range(3):  # three expiries 30 s apart, each round passing behind
    clock.t += sf.READY_S
    assert _p(first, DRIVE) == "small" and first._round_no == 2 + k
    assert tpb._round(first)["ok"] is True
    clock.t += DT
    assert _p(first, DRIVE) == "small" and first._ready_at == clock.t
  lines = [ln for ln in catch.lines() if ln["phase"] == "deferred" and ln["waits"] == ["ahead_expired"]]
  assert [ln["round"] for ln in lines] == [2, 4] and lines[1]["unlogged"] == 1  # 60 s apart, the one between counted


# ---- 3 failed rounds ------------------------------------------------------------------------------------------------------------
def test_3_slow_again_10_s_then_30_s_later_the_third_the_small_model_this_start(catch):
  order: list = []
  clock, timer = tph._Tick(), tph._Tick()
  child = _Ahead(timer, [STEP, STEP, SLOW] * 3, order=order, clock=clock)
  first, params = _ready(child, clock, timer, order)
  assert _p(first, DRIVE) == "small"
  ends = []
  for k, delay in enumerate((10., 30.)):
    assert tpb._round(first)["ok"] is False
    clock.t += DT
    assert _p(first, PRESS) == "small" and first.state == sf.READY and first._fails == k + 1  # taken: that round alone failed
    ends.append(clock.t)
    clock.t = ends[-1] + delay - 0.05
    assert _p(first, PRESS) == "small" and first._round_no == k + 1  # not yet
    clock.t = ends[-1] + delay
    assert _p(first, PRESS) == "small" and first._round_no == k + 2  # again, behind - that frame the small model
  agains = [ln for ln in catch.lines() if ln["phase"] == "deferred" and ln["waits"] == ["ahead_again"]]
  assert [ln["fails"] for ln in agains] == [1]  # the second 40 s after the first: within the minute, not written (counted)
  assert tpb._round(first)["ok"] is False
  clock.t += DT
  assert _p(first, PRESS) == "small" and first.state == sf.DONE and first.proc.stops == ["pre_run_slow"]
  failed = catch.last("big_failed")
  assert failed["reason"] == "pre_run_slow" and failed["stop"] == "slow" and failed["round"] == 3 and failed["fails"] == 3
  pres = [ln for ln in catch.lines() if ln["phase"] == "pre_run"]
  assert [(p["round"], p["why"], p["fails"], p["stop"]) for p in pres] == [(1, "load", 0, "slow"), (2, "again", 1, "slow"),
                                                                           (3, "again", 2, "slow")]
  assert child.ops(BEHIND).count("PLACE") == 3 and order.count("BACK") == 3 and order.index("STOP") > max(
    i for i, op in enumerate(order) if op == "BACK")  # each round placed and moved back, the STOP after the last
  assert ("ChestnutLoading", False) in params.put and child.ops(MAIN) == []
  for _ in range(100):
    clock.t += 1.
    assert _p(first, PRESS) == "small"
  assert first._round_no == 3 and catch.phases().count("pre_run") == 3 and "handover" not in catch.phases()


def test_3_disturbed_counts_too_the_next_round_passes_the_hand_over(catch):
  order: list = []
  clock = tph._Tick()
  child = _Ahead(tph._Tick(), order=order, clock=clock)
  child.gate, child.gate_at = threading.Event(), 2
  first, _ = _ready(child, clock, order=order)
  frames = tpb._Frames(first, clock)
  frames.small()
  assert _p(first, DRIVE) == "small" and first._behind_started
  assert child.at_gate.wait(10)
  frames.small(exec_s=0.0612)  # a small model frame late meanwhile: stopped, the child off modeld's core at once
  assert child.calls[-1] == ("BACK", MAIN)
  child.gate.set()
  done = tpb._round(first)
  assert done["ok"] is False and done["reason"] == "pre_run_disturbed"
  clock.t += DT
  assert _p(first, PRESS) == "small" and first.state == sf.READY and first._fails == 1 and first.proc.stops == []
  child.gate = None
  clock.t += 10.
  assert _p(first, PRESS) == "small" and first._round_no == 2
  assert tpb._round(first)["ok"] is True
  clock.t += DT
  assert _p(first, PRESS) is child and first.handover["round"] == 2 and first.handover["fails"] == 1
  assert child.ops(BEHIND).count("PLACE") == 2 and order.count("BACK") == 1  # placed again after the move back
  assert "big_failed" not in catch.phases()


IMMEDIATE = [row for row, i in zip(tpb.FAILED, tpb.FAILED_IDS, strict=True) if i != "slow"]


@pytest.mark.parametrize("script,reset,stop,reason,probes", IMMEDIATE, ids=[i for i in tpb.FAILED_IDS if i != "slow"])
def test_3_a_nan_an_error_no_answer_or_the_clearing_the_small_model_at_once(catch, script, reset, stop, reason, probes):
  order: list = []
  clock = tph._Tick()
  child = _Ahead(tph._Tick(), script, reset=reset, order=order, clock=clock)
  first, _params = _ready(child, clock, order=order)
  assert _p(first, DRIVE) == "small"
  assert tpb._round(first)["ok"] is False
  clock.t += DT
  assert _p(first, PRESS) == "small" and first.state == sf.DONE and first.proc.stops == [reason]
  assert order.count("BACK") == 1 and order.index("BACK") < order.index("STOP")
  failed = catch.last("big_failed")
  assert failed["reason"] == reason and failed["stop"] == stop and failed["round"] == 1 and failed["fails"] == 0
  for _ in range(100):
    clock.t += 1.
    assert _p(first, PRESS) == "small"
  assert first._round_no == 1 and child.ops(MAIN) == []


# ---- 4 modeld's frame loop at 20 Hz -----------------------------------------------------------------------------------------
class _Loop:
  """modeld's frame loop on a fake clock (tpb._Sim's, the big model through _Ahead.run): camera frames every DT (conflate: the
  newest), delta from the camera frame to the run (pick in it), the run, pose_still_after_pause / pre_run_paused as modeld reads them,
  then only with an output join and a modelV2; per frame its camera frame, modelV2 time (None: no output), camera frames dropped before
  it, its pose valid (fill_model_msg.fill_pose_msg: no dropped frame), the model and the action sent."""

  def __init__(self, first, big, now, *, v: float, delta: float = 0.):
    self.first, self.big, self.now, self.v, self.delta = first, big, now, v, delta
    self.model = "small"
    self.last_fid: int | None = None
    self.rows: list[dict] = []

  def frame(self, kw: dict) -> dict:
    now = self.now
    newest = int(math.floor(now.t / DT + 1e-9))
    fid = newest if self.last_fid is None or newest > self.last_fid else self.last_fid + 1
    now.t = max(now.t, fid * DT)
    cam = now.t
    now.t += self.delta
    m = self.first.pick(self.model, _sm(**kw), None, self.v)
    self.model = m
    big = m is self.big
    t0 = now.t
    if big:
      out = OutputHold().run(m, None, None, None)  # modeld's call (kova_bigmodelnan_1213)
    else:
      out, now.t = {"small": 1}, now.t + SMALL_S
    run = now.t - t0
    dropped = 0 if self.last_fid is None else fid - self.last_fid - 1
    pose_dropped = 0 if self.first.pose_still_after_pause(self.v, kw.get("standstill", True)) else dropped
    paused = self.first.pre_run_paused()
    row = {"fid": fid, "cam": cam, "end": now.t, "out": None, "dropped": dropped, "pose_valid": None, "big": big, "paused": paused}
    if out is not None:
      action = log.ModelDataV2.Action(desiredCurvature=K_BIG if big else K_SMALL, desiredAcceleration=A_BIG if big else A_SMALL,
                                      shouldStop=False)
      sent = self.first.join(action, big and m.chestnut, self.v, fid, run, 0.)
      row.update({"out": now.t, "pose_valid": pose_dropped == 0, "k": float(sent.desiredCurvature), "a": float(sent.desiredAcceleration)})
    self.rows.append(row)
    self.last_fid = fid
    return row


def _loop(catch, *, runs=(), delta=0., first_wait=None, monkeypatch=None):
  now = tpb._Time()
  child = _Ahead(tph._Tick(), clock=now, runs=runs)
  first, params = tpb._ready(child, clock=lambda: now.t)
  if first_wait is not None:
    monkeypatch.setattr(sf, "MOVING_FIRST_WAIT_S", first_wait)
  loop = _Loop(first, child, now, v=V100, delta=delta)
  for _ in range(5):
    loop.frame(DRIVE)  # the load seen at the first: the round starts behind
  tpb._round(first)
  for _ in range(20):
    loop.frame(DRIVE)  # a second engaged at 100 km/h, no force: the small model
  k = len(loop.rows)
  for _ in range(60):
    loop.frame(PRESS)  # the driver's force from here (3 s)
  return loop, child, first, params, k


def _gaps(rows) -> list[float]:
  outs = [r["out"] for r in rows if r["out"] is not None]
  return [round((b - a) * 1e3, 1) for a, b in itertools.pairwise(outs)]


def test_4_at_100_kmh_the_hand_over_at_the_frame_of_the_force_no_frame_dropped(catch):
  loop, child, _first, params, k = _loop(catch)
  rows = loop.rows
  assert not any(r["big"] for r in rows[:k]) and all(r["big"] for r in rows[k:])  # [잰 것 모의] the frame of the force: the big model
  assert all(r["dropped"] == 0 for r in rows) and all(r["pose_valid"] for r in rows)  # no frame dropped, every pose valid
  gaps = _gaps(rows)
  assert gaps[k - 1] == round((DT + BIG_S - SMALL_S) * 1e3, 1) == 64.0 and all(g == 50. for i, g in enumerate(gaps) if i != k - 1)
  assert round((rows[k]["end"] - rows[k]["cam"]) * 1e3, 1) == 45.0  # the hand-over frame held the loop one big frame
  assert child.waits[0] == 0.080 and child.waits[1:] == [bmp.FRAME_WAIT_S] * (len(child.waits) - 1)
  assert ("ChestnutActive", True) in params.put and catch.last("handover")["reason"] == "steering"
  # the 2 s join as before: the curvature from the small model's to the big model's in JOIN_SECONDS, the acceleration's target joined
  ks = [r["k"] for r in rows[k:]]
  assert ks[0] == pytest.approx(K_SMALL) and ks[sf.join_frames()] == pytest.approx(K_BIG) and ks[-1] == pytest.approx(K_BIG)
  assert all(a <= b + 1e-12 for a, b in itertools.pairwise(ks[:sf.join_frames() + 1]))  # in a straight line, no step
  acc = [r["a"] for r in rows[k:]]
  assert acc[0] == pytest.approx(A_SMALL) and acc[-1] == pytest.approx(A_BIG, abs=0.02)  # from the small model's to the big one's
  ff = catch.last("joined")["first"]
  assert ff["n"] == 10 and ff["dropped_sum"] == 0 and ff["pose_ok"] is True and ff["gap_ms"][0] == 64.0
  assert "big_failed" not in catch.phases() and "fell_back" not in catch.phases()


@pytest.mark.parametrize("runs,delta,first_wait,why,dropped,gap_max", [
  ((0.15,), 0., None, "late", 0, 130.),  # late: the loop waited 80 ms (① B) - only the next camera frame is there: none dropped
  ((0.15,), 0.005, None, "late", 0, 135.),
  ((0.15,), 0.005, 0.080, "late", 0, 135.),  # a shorter wait (8절): none dropped, that frame's camera frame 35 ms late
  (("nan",), 0.005, None, "nonfinite", 0, 100.),  # a NaN in its 45 ms: none dropped, one modelV2 missing
  (("dead",), 0.005, None, "error", 0, 100.),
], ids=["late_100ms", "late_100ms_5ms_before", "late_80ms_5ms_before", "nan", "dead"])
def test_4_the_first_frame_late_or_failed_the_quiet_way_back(catch, monkeypatch, runs, delta, first_wait, why, dropped, gap_max):
  loop, child, first, params, k = _loop(catch, runs=runs, delta=delta, first_wait=first_wait, monkeypatch=monkeypatch)
  rows = loop.rows
  assert rows[k]["big"] and rows[k]["out"] is None and rows[k]["paused"] is True  # [잰 것 모의] that frame: no output, drops from 0
  assert not any(r["big"] for r in rows[k + 1:])  # the small model from the next frame
  nxt = rows[k + 1]
  assert nxt["dropped"] == dropped and nxt["pose_valid"] is (dropped == 0)
  assert max(_gaps(rows)) == gap_max  # one modelV2 missing (100 ms), a dropped frame on top (150 ms)
  assert all(r["dropped"] == 0 for i, r in enumerate(rows) if i != k + 1)
  assert ("ChestnutActive", True) not in params.put and ("ChestnutActive", False) not in params.put  # no bigModelFailed
  failed = catch.last("big_failed")
  assert failed["reason"] == ("first_frame_late" if why == "late" else "first_frame_failed") and failed["why"] == why
  assert failed["limit_ms"] == (first_wait or 0.080) * 1e3 and failed["child_back"] == BACK and failed["handover"]["reason"] == "steering"
  assert first.state == sf.DONE and first.proc.stops == [failed["reason"]] and "fell_back" not in catch.phases()
  assert child.chestnut is False and child.kova_frames == 1 and "handover" not in catch.phases()


# ---- 5 a real child --------------------------------------------------------------------------------------------------------------
@pytest.fixture
def real_env(tmp_path, monkeypatch):
  """test_prerun_behind_1224's: two cores of this test for the child (loading, frames), its pid file in tmp_path."""
  cores = sorted(os.sched_getaffinity(0))
  if len(cores) < 2:
    pytest.skip("two cores needed (the loading one and the frame one)")
  monkeypatch.setattr(bmp, "PIDFILE", str(tmp_path / "child.json"))
  monkeypatch.setattr(bmp, "LOAD_CORES", (cores[0],))
  monkeypatch.setattr(bmp, "RUN_CORE", cores[-1])
  monkeypatch.setattr(sf, "PRE_RUN_MAX_S", 2.0)  # the worker: a fresh child on this CPU under other tests, not a comma frame
  started: list = []
  yield SimpleNamespace(load=cores[0], run=cores[-1], started=started)
  for bp in started:
    if bp.proc is not None and not bp.exited.is_set():
      bp.stop("test_end")
      if not bp.exited.wait(10):
        bp.proc.kill()
        bp.exited.wait(5)


def _real(env):
  bp = bmp.BigProcess(tpb.FAKE, tpb.W, tpb.H)
  env.started.append(bp)
  bp.start()
  proxy = bp.wait_loaded(60)
  proxy.warmup()
  params = tph._Params()
  first = sf.SmallFirst(True, params=params, clock_ns=lambda: 0)
  loader = threading.Thread(target=lambda: None)
  loader.start()
  assert first.begin(loader, lambda: proxy, None)
  first.watcher.join(10)
  first.proc = bp
  assert _p(first, DRIVE) == "small" and first._round_no == 1  # the load seen: the round behind
  assert tpb._round(first)["ok"] is True
  assert _p(first, PRESS) is proxy and first.state == sf.BIG  # the force at 100 km/h engaged
  return bp, proxy, first, params


@pytest.mark.parametrize("env,why,reason", [
  ({"KOVA_FAKEBIG_RUN_S": "0.15", "KOVA_FAKEBIG_SLOW_FROM": "6"}, "late", "first_frame_late"),
  ({"KOVA_FAKEBIG_NAN_AT": "6"}, "nonfinite", "first_frame_failed"),
  ({"KOVA_FAKEBIG_DIE_AT": "6"}, "error", "first_frame_failed"),
], ids=["late_0.15s", "nan", "child_died"])
def test_5_real_child_its_first_frame_while_moving_late_or_failed_the_quiet_way_back(catch, real_env, monkeypatch, env, why, reason):
  for key, value in env.items():
    monkeypatch.setenv(key, value)  # the probes are runs 1-5, the first real frame its 6th
  bp, proxy, first, params = _real(real_env)
  assert proxy.kova_first_wait_s == 0.080 and first.handover["first_wait_ms"] == 80.0
  hold = OutputHold()
  out = hold.run(proxy, *tpb._frame_inputs(proxy.frame_copy_size))  # modeld's call: no raise - its stock fallback never runs
  assert out is None and proxy.chestnut is False
  assert first.pre_run_paused() is True and first.pre_run_paused() is False  # modeld's frame drops from zero after it, once
  assert _p(first, PRESS, model=proxy) == "small" and first.state == sf.DONE  # modeld still holds the proxy: the small model
  assert ("ChestnutActive", True) not in params.put and ("ChestnutLoading", False) in params.put
  failed = catch.last("big_failed")
  assert failed["reason"] == reason and failed["why"] == why and failed["limit_ms"] == 80.0 and failed["handover"]["reason"] == "steering"
  assert isinstance(failed["child_back"], dict)
  if why == "late":
    late = [ln for ln in catch.lines(tpb.BP) if ln["phase"] == "late"][-1]
    assert late["frame"] == 1 and late["limit_ms"] == 80.0 and failed["waited_ms"] >= 80.0
  assert bp.exited.wait(10) and bp.stop_reason == reason and not os.path.exists(bmp.PIDFILE)
  assert "fell_back" not in catch.phases() and "handover" not in catch.phases()


def test_5_real_child_its_second_frame_late_the_stock_fallback_as_before(catch, real_env, monkeypatch):
  monkeypatch.setenv("KOVA_FAKEBIG_RUN_S", "0.15")
  monkeypatch.setenv("KOVA_FAKEBIG_SLOW_FROM", "7")  # the first real frame on time, the second late
  _bp, proxy, first, params = _real(real_env)
  hold = OutputHold()
  out = hold.run(proxy, *tpb._frame_inputs(proxy.frame_copy_size))
  assert set(out) == {"a", "b"} and proxy.kova_quiet is None  # the first frame: the quiet way given up from here
  first.join(tpb._action(), proxy.chestnut, V100, 4000, BIG_S, 0.)
  assert ("ChestnutActive", True) in params.put and catch.last("handover")["reason"] == "steering"
  with pytest.raises(RuntimeError, match="late"):
    hold.run(proxy, *tpb._frame_inputs(proxy.frame_copy_size))  # modeld's stock fallback from here ('Big Model Failed')
  late = [ln for ln in catch.lines(tpb.BP) if ln["phase"] == "late"][-1]
  assert late["frame"] == 2 and late["limit_ms"] == bmp.FRAME_WAIT_S * 1e3 == 100.
  assert "big_failed" not in catch.phases()


# ---- 6 the switches off ---------------------------------------------------------------------------------------------------------
def test_6_moving_press_handover_off_handover_reasons_answers(monkeypatch):
  monkeypatch.setattr(sf, "MOVING_PRESS_HANDOVER", False)
  for lat, long, v, still, press, gear, blinker in itertools.product([False, True], [False, True], SPEEDS, [False, True],
                                                                     [False, True], GEARS, [False, True]):
    kw = {"lat_active": lat, "long_active": long, "v_ego": v, "car_standstill": still, "steering_pressed": press, "gear_shifter": gear}
    assert sf.moving_press_reason(**kw, blinker=blinker) is None and _rule(**kw, blinker=blinker) == sf.handover_reason(**kw)
  first, small, _big, _, lines = tsm._ready()
  assert first.pick(small, _fsm(**PRESS), tsm.DH, V100) is small and lines[-1][1]["waits"] == ["steering"]  # 287ea6e9e


def test_6_press_wait_blinker_off_the_force_alone(monkeypatch):
  monkeypatch.setattr(sf, "PRESS_WAIT_BLINKER", False)
  first, small, big, _, _ = tsm._ready()
  assert first.pick(small, _fsm(**PRESS, left=True), tsm.DH, V100) is big and first.handover["reason"] == "steering"
  assert first.handover["blinker"] is True


def test_6_pre_run_ahead_off_183792dbes_way(catch, monkeypatch):
  monkeypatch.setattr(sf, "PRE_RUN_AHEAD", False)
  clock = tph._Tick()
  child = _Ahead(tph._Tick(), clock=clock)
  first, _ = _ready(child, clock)
  assert _p(first, DRIVE) == "small" and not first._behind_started  # the rule waits: nothing started
  assert _p(first, {}, 0.) == "small" and first._behind_started  # the first frame the rule allows starts them
  tpb._round(first)
  assert _p(first, {}, 0.) is child and catch.last("pre_run")["at"] == "behind" and "round" not in catch.last("pre_run")
  assert catch.last("big_loaded")["pre_run_at"] == "behind" and "round" not in first.handover


def test_6_quiet_first_off_the_first_frame_waits_first_frame_wait_s(catch, monkeypatch):
  monkeypatch.setattr(sf, "QUIET_FIRST", False)
  clock = tph._Tick()
  child = _Ahead(tph._Tick(), clock=clock, runs=(0.15,))
  first, params = _ready(child, clock)
  _passed(first, clock)
  assert _p(first, PRESS) is child and ("ChestnutActive", True) in params.put  # at the hand-over, as 183792dbe
  assert child.kova_first_wait_s is None and child.kova_quiet is None and first.handover["first_wait_ms"] == 500.0
  assert OutputHold().run(child, None, None, None) == {"out": 1}  # 150 ms: under FIRST_FRAME_WAIT_S


def test_6_pre_run_behind_off_the_frame_loops_pre_runs_as_e0dfacd41(catch, monkeypatch):
  monkeypatch.setattr(sf, "PRE_RUN_BEHIND", False)
  child = tpb._Behind(tph._Tick())
  first, _ = tpb._ready(child)
  assert first._behind_thread is None and not first._ahead
  tpb._old_way_checks(catch, first, child, main_ops=["RT"] + ["PROBE"] * 5 + ["RESET"])
  assert catch.last("big_loaded")["pre_run_at"] == "handover"
