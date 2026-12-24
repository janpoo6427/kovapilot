"""KOVA kova_egpub1_1224: the big model's pre-runs behind the frame loop (small_first.PRE_RUN_BEHIND) - the hand-over without its pause.

The car 12/23 0850 (e0dfacd41, janpoo's comma): at the first frame the hand-over may happen the frame loop itself ran the five probes and
the clearing (the child moved to core 7, SCHED_FIFO 54 first) - modeld's frame loop held 297 ms, the camera frames meanwhile dropped; the
hand-over was at 21.9 km/h with nothing engaged and that frame's pose was not valid - locationdTemporaryError (engaged it would have been
'TAKE CONTROL IMMEDIATELY' for 2 s). janpoo 12/24 06:42:55 '1과 2를 먼저하자' (the parent's 1번: carrot's way, the probes off the frame
loop, the hand-over rule unchanged). Now that frame only starts them: a thread the watcher made runs them, the child at the frame core at
SCHED_OTHER (under modeld's realtime frame loop there), each probe judged as if alone (the child's run less its wait for a CPU); the frame
loop goes on with the small model and hands over at the first frame its rule allows after them.
Fakes (no process) with a fake clock and timer - nothing sleeps: 1 the frame that may only starts them, the frame loop waits for nothing,
calls nothing but the hand-over's one-way RT; 2 modeld's frame loop at 20 Hz (a small model frame 31 ms, a big one 45 ms): no frame
dropped, every pose valid moving with nothing engaged, the hand-over frame held the loop 45 ms - the old way (False) 0.32 s and five
frames dropped; 3 a failure behind (slow, a NaN, an error, no answer, the clearing): the small model, the child back before its STOP, the
line; a run the frame loop cut into judged without that wait; 4 a small model frame late meanwhile (work, the gap, a dropped frame): stop,
the child off modeld's core at once, the small model; late frames outside them nothing; 5 False, a proxy without kova_place or no such
thread: the frame loop's pre-runs as e0dfacd41; 6 the first big frame late: the stock fallback as before (its line); 7 the hand-over rule
(when) as e0dfacd41 to the byte; then the worker's PLACE in a thread of its own, its run_delay, alone(); then a real child process
(FakeBig): the round behind the frame loop at the frame core (SCHED_OTHER), the hand-over, a frame answered; its first real frame still
waits FIRST_FRAME_WAIT_S and a late one is the stock fallback.
KOVA: 장 루프 밖 가짜 입력 — 1 그 장은 시작만(막는 부름 0, 장 루프는 RT 한 방향만) · 2 장 루프 모의 20 Hz(떨어진 장 0·움직이며 자세값 참,
옛 길은 0.32초·5장) · 3 배경 실패 여섯(작은 모델·STOP 전 되돌림·줄) · 4 도는 동안 작은 모델 늦음 = 멈춤 · 5 끔·kova_place 없음·실 없음 =
e0dfacd41 · 6 첫 장 늦음 = 순정 되돌림 · 7 넘김 '때' 바이트 같음 · 일꾼 PLACE·run_delay·alone · 진짜 자식.
"""
import ast
import hashlib
import itertools
import json
import logging
import math
import os
import threading
from types import SimpleNamespace

import pytest

from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.common.swaglog import cloudlog
from openpilot.kovapilot.models import big_model_proc as bmp
from openpilot.kovapilot.models import big_model_worker as bmw
from openpilot.kovapilot.models import small_first as sf
from openpilot.kovapilot.tests import test_prerun_handover_1218 as tph

SF, BP = "kova_smallfirst", "kova_bigproc"
BEHIND = "kova-smallfirst-behind"
MAIN = threading.main_thread().name
W, H = 1344, 760  # the comma mici cameras
FAKE = "openpilot.kovapilot.tests.big_model_fakes_1217:FakeBig"
HANG = "hang"
STEP = (0.0452, 0.0448, 0.0021)  # one probe: (the round trip, the child's run, its wait for a CPU) - 42.7 ms alone
BACK = {"tid": 4321, "policy": 0, "cores": [0, 1, 2, 3], "nice": 10, "ms": 0.02}
DT = 0.05
SMALL_S, BIG_S = 0.031, 0.045  # the car: the small model 30.9 ms a frame (82a), the big one 42.6-45.7 ms (0850)
GearShifter = car.CarState.GearShifter


class Catch(logging.Handler):
  """On the real cloudlog: every record handed on to it (kova_smallfirst and kova_bigproc lines)."""

  def __init__(self):
    super().__init__(logging.DEBUG)
    self.records: list = []

  def emit(self, record):
    self.records.append(record)

  def lines(self, event: str = SF) -> list[dict]:
    return [dict(r.msg) for r in list(self.records) if isinstance(r.msg, dict) and r.msg.get("event") == event]

  def phases(self, event: str = SF) -> list[str]:
    return [ln["phase"] for ln in self.lines(event)]

  def last(self, phase: str, event: str = SF) -> dict:
    return [ln for ln in self.lines(event) if ln["phase"] == phase][-1]


@pytest.fixture
def catch():
  h = Catch()
  cloudlog.addHandler(h)
  try:
    yield h
  finally:
    cloudlog.removeHandler(h)


class _Proc:
  def __init__(self, order=None):
    self.stops: list = []
    self.order = order

  def stop(self, reason):
    self.stops.append(reason)
    if self.order is not None:
      self.order.append("STOP")


class _Proxy:
  """The child's proxy as SmallFirst sees it, no process: each call noted with the thread that made it; each probe takes the next scripted
  (round trip, the child's run, its wait for a CPU) on the fake timer (HANG: no answer in its timeout, an Exception: raised); the
  clearing likewise (reset: None ok). gate / gate_at: that probe waits for the gate (a test holds the pre-runs in the middle)."""
  chestnut = True

  def __init__(self, timer: tph._Tick, script=(), *, reset=None, order=None):
    self.kova_child = SimpleNamespace()
    self.timer, self.script, self.reset = timer, list(script), reset
    self.order = order if order is not None else []
    self.calls: list = []
    self.kova_rt = False
    self.kova_gpu = None
    self.kova_back = None
    self.last_child_s = self.last_answer_s = self.last_reset_s = None
    self.last_rq_s = self.last_cpu_s = self.last_where = None
    self.gate: threading.Event | None = None
    self.gate_at = 1
    self.at_gate = threading.Event()
    self.measured: list = []  # each probe: asked for its wait for a CPU (the pre-runs behind the frame loop)

  def _note(self, op: str) -> None:
    self.calls.append((op, threading.current_thread().name))
    self.order.append(op)

  def ops(self, thread: str | None = None) -> list[str]:
    return [op for op, t in self.calls if thread is None or t == thread]

  def kova_go_realtime(self):
    if self.kova_rt:
      return
    self.kova_rt = True
    self._note("RT")

  def kova_probe(self, timeout, measure=False):
    self._note("PROBE")
    self.measured.append(measure)
    if self.gate is not None and self.ops().count("PROBE") == self.gate_at:
      self.at_gate.set()
      assert self.gate.wait(10)
    step = self.script.pop(0) if self.script else STEP
    if isinstance(step, Exception):
      raise step
    if step == HANG:
      self.timer.t += timeout
      raise TimeoutError(f"the big model process did not answer PROBE in {timeout:.3f} s")
    rt, run, rq = step
    self.timer.t += rt
    self.last_child_s, self.last_answer_s, self.last_rq_s = run, run + 0.0003, rq
    self.last_cpu_s, self.last_where = run / 2, {"cores": [7], "policy": 0, "nice": 10}

  def kova_reset(self, timeout):
    self._note("RESET")
    self.last_reset_s = None
    if isinstance(self.reset, Exception):
      raise self.reset
    if self.reset == HANG:
      self.timer.t += timeout
      raise TimeoutError(f"the big model process did not answer RESET in {timeout:.3f} s")
    self.timer.t += 0.0602
    self.last_reset_s = 0.0598

  def kova_go_back(self):  # as the real one: once, later calls what it did then
    if self.kova_back is None:
      self._note("BACK")
      self.kova_back = dict(BACK)
    return self.kova_back

  def warmup(self, timeout=None):
    self._note("WARMUP")


class _Behind(_Proxy):
  """_Proxy that can ask its child's place (kova_place): the pre-runs behind the frame loop."""

  def kova_place(self):
    self._note("PLACE")


class _LoopCpu:
  """The frame loop's CPU seconds as the pre-runs' thread reads them (before and after each probe): per more over each probe."""

  def __init__(self, per: float):
    self.per, self.t, self.n = per, 0., 0

  def __call__(self) -> float:
    v = self.t
    self.n += 1
    if self.n % 2:
      self.t += self.per
    return v


def _sm(*, steering=False, lat=False, long=False, standstill=True, gear=None, old=False):
  sm = tph._SM(carControl=SimpleNamespace(latActive=lat, longActive=long),
               carState=SimpleNamespace(standstill=standstill, steeringPressed=steering, gearShifter=gear))
  if old:  # car inputs older than FRESH_S
    sm = type("Old", (tph._SM,), {"logMonoTime": dict.fromkeys(sf.FRESH_INPUTS, -10 ** 9)})(sm)
  return sm


def _action(k: float = 0.001, a: float = 0.2):
  return log.ModelDataV2.Action(desiredCurvature=k, desiredAcceleration=a, shouldStop=False)


def _ready(model, *, clock=None, timer=None, ns=0, loop_cpu=None, order=None):
  """SmallFirst on, its watcher through begin() as modeld does (the loader already done): the big model loaded, the pre-runs' thread
  made by the watcher (when the way is on)."""
  clock, timer = clock or tph._Tick(), timer or tph._Tick()
  params = tph._Params()
  first = sf.SmallFirst(True, params=params, clock=clock, clock_ns=lambda: ns, timer=timer,
                        loop_cpu=loop_cpu if loop_cpu is not None else (lambda: 0.))
  loader = threading.Thread(target=lambda: None)
  loader.start()
  assert first.begin(loader, lambda: model, None)
  first.watcher.join(10)
  assert not first.watcher.is_alive() and first.result is not None and first.result[0] is model
  first.proc = _Proc(order)
  return first, params


def _pick(first, sm_kw: dict | None = None, v: float = 0., model="small"):
  return first.pick(model, _sm(**(sm_kw or {})), None, v)


def _round(first) -> dict:
  """Their end: the pre-runs' thread joined (no sleep)."""
  first._behind_thread.join(10)
  assert not first._behind_thread.is_alive() and first._behind_done is not None
  return first._behind_done


def _first_big(first, fid: int = 3000) -> None:
  """modeld's join for the first big model frame (its hand-over line)."""
  first.join(_action(), True, 0., fid, BIG_S, 0.)


# ---- 1 the frame that may only starts them --------------------------------------------------------------------------------------
def test_1_the_frame_that_may_only_starts_them_and_waits_for_nothing(catch):
  assert sf.PRE_RUN_BEHIND is True and sf.PRE_RUN_AT_HANDOVER and sf.PRE_RUN_PROBE and sf.BIG_PROCESS
  assert (sf.PRE_RUNS, sf.PRE_RUN_CHECKED, sf.PRE_RUN_MAX_S) == (5, 3, 0.050)  # the judgement's numbers as before
  timer = tph._Tick()
  child = _Behind(timer)
  child.gate = threading.Event()  # the first probe holds them
  first, _ = _ready(child, timer=timer)
  assert first._behind_on() and child.calls == []  # the watcher made the thread, called nothing
  # kova_egpu3ga_1224 (janpoo 12/24 08:25:40·08:31:58 '3.가', small_first.PRE_RUN_AHEAD - the pin moved on purpose): the first frame that
  # sees the load starts them whatever its rule says (was: the first frame the hand-over may happen); their line at 'ahead', no reason
  assert _pick(first, {"steering": True}) == "small" and first.state == sf.READY and first._behind_started  # waiting: started anyway
  assert _pick(first) == "small" and first._behind_started  # the frame that may: the small model while the probe is held
  assert child.at_gate.wait(10)  # they run now - the frame loop did not wait for them
  assert _pick(first) == "small" and first.state == sf.READY  # a frame later: the small model, nothing started again
  child.gate.set()
  done = _round(first)
  assert done["ok"] is True
  assert _pick(first) is child and first.state == sf.BIG  # the next frame its rule allows: the hand-over
  _first_big(first)
  assert child.ops(MAIN) == ["RT"]  # the frame loop: only the one-way realtime request
  assert child.ops(BEHIND) == ["PLACE"] + ["PROBE"] * 5 + ["RESET"] and child.measured == [True] * 5
  assert first.pre_run_paused() is False and first.pose_still_after_pause(0., True) is False  # no frame held
  pre = catch.last("pre_run")
  assert pre["at"] == "ahead" and pre["ok"] is True and pre["stop"] is None and pre["judged"] == "alone" and pre["call"] == "probe"
  assert pre["handover_reason"] is None and pre["alone_by"] == ["rq"] * 5 and pre["child_ms"] == [44.8] * 5
  assert pre["alone_ms"] == [42.7] * 5 and pre["rq_ms"] == [2.1] * 5 and pre["reset_ms"] == 59.8 and pre["where"]["cores"] == [7]
  assert pre["ms"] == [45.2] * 5 and pre["reset_rt_ms"] == 60.2 and pre["round_ms"] == 286.2  # timed behind, on its own thread
  assert "waited_ms" not in pre and "budget_ms" not in pre and "child_back" not in pre
  assert catch.last("big_loaded")["pre_run_at"] == "ahead" and "after_pre_run_s" in catch.last("handover")
  assert "log_failed" not in catch.phases() and "big_failed" not in catch.phases()


# ---- 2 modeld's frame loop at 20 Hz -----------------------------------------------------------------------------------------
class _Time:
  t = 100.


class _Sim:
  """modeld's frame loop on a fake clock: camera frames every DT (conflate: the newest), pick, the model's run (SMALL_S / BIG_S),
  pose_still_after_pause / pre_run_paused as modeld reads them, join; per frame its camera time, its modelV2 time, the camera frames
  dropped before it (fill_pose_msg's - 0 after a paused frame at a standstill) and which model ran. timer: the old way's pre-runs
  (in pick) advance the fake timer - the frame loop waited that long."""

  def __init__(self, first, big, now: _Time, *, v: float, sm_kw: dict, timer=None):
    self.first, self.big, self.now, self.v, self.sm_kw, self.timer = first, big, now, v, sm_kw, timer
    self.model = "small"  # modeld's model: the small one, then what pick hands back
    self.last_fid: int | None = None
    self.rows: list[dict] = []

  def frame(self, sm_kw: dict | None = None) -> dict:
    now = self.now
    kw = self.sm_kw if sm_kw is None else sm_kw
    newest = int(math.floor(now.t / DT + 1e-9))
    fid = newest if self.last_fid is None or newest > self.last_fid else self.last_fid + 1
    now.t = max(now.t, fid * DT)
    cam = now.t
    t0 = self.timer.t if self.timer is not None else 0.
    m = self.first.pick(self.model, _sm(**kw), None, self.v)
    self.model = m
    if self.timer is not None:
      now.t += self.timer.t - t0
    big = m is self.big
    run = BIG_S if big else SMALL_S
    now.t += run
    dropped = 0 if self.last_fid is None else fid - self.last_fid - 1
    pose_dropped = 0 if self.first.pose_still_after_pause(self.v, kw.get("standstill", True)) else dropped
    self.first.pre_run_paused()
    self.first.join(_action(), big, self.v, fid, run, 0.)
    row = {"fid": fid, "cam": cam, "out": now.t, "dropped": dropped, "pose_valid": pose_dropped == 0, "big": big}
    self.rows.append(row)
    self.last_fid = fid
    return row


def _gaps(rows) -> list[float]:
  return [round((b["out"] - a["out"]) * 1e3, 1) for a, b in itertools.pairwise(rows)]


MOVING = {"standstill": False}  # nothing engaged, 10 m/s: the 0850 hand-over (21.9 km/h)
STEERS = {"standstill": False, "steering": True}  # the frames before: the driver steers (the hand-over waits)


def test_2_the_frame_loop_drops_no_frame_and_the_pose_stays_valid_moving(catch):
  now = _Time()
  child = _Behind(tph._Tick())
  child.gate = threading.Event()
  first, _ = _ready(child, clock=lambda: now.t)
  sim = _Sim(first, child, now, v=10., sm_kw=MOVING)
  for _ in range(3):
    sim.frame(STEERS)
  started, released = None, False
  for _ in range(60):
    sim.frame()
    if first._behind_started and started is None:
      started = now.t
    if started is not None and not released and now.t - started >= 0.30:  # 5 probes of 45 ms and the clearing: about 0.3 s behind
      child.gate.set()
      _round(first)
      released = True
  rows = sim.rows
  k = next(i for i, r in enumerate(rows) if r["big"])
  assert all(r["big"] for r in rows[k:]) and not any(r["big"] for r in rows[:k])
  assert all(r["dropped"] == 0 for r in rows) and all(r["pose_valid"] for r in rows)  # [잰 것 모의] 떨어진 장 0·자세값 참
  gaps = _gaps(rows)
  assert gaps[k - 1] == round((DT + BIG_S - SMALL_S) * 1e3, 1)  # the switch: one frame, the slower model's 14 ms on top (64 ms)
  assert all(g == 50. for i, g in enumerate(gaps) if i != k - 1)
  assert round((rows[k]["out"] - rows[k]["cam"]) * 1e3, 1) == 45.0 <= 55.  # the hand-over frame held the loop one big frame
  ff = catch.last("joined")["first"]  # the first frames' record in the line that ends the join
  assert ff["n"] == sf.FIRST_FRAMES == 10 and ff["gap_ms"][0] == 64.0 and ff["gap_ms_max"] == 64.0 and ff["dropped_sum"] == 0
  assert ff["pose_ok"] is True and ff["rt_ms"] == [45.0] * 10 and ff["dropped"] == [0] * 10
  assert catch.last("handover")["reason"] == "not_engaged" and "first" not in catch.last("handover")


def test_2_the_old_way_held_the_loop_and_dropped_frames(catch, monkeypatch):
  """The same scene with PRE_RUN_BEHIND False (e0dfacd41): what the new way takes away [잰 것 모의]."""
  monkeypatch.setattr(sf, "PRE_RUN_BEHIND", False)
  now, timer = _Time(), tph._Tick()
  child = _Behind(timer)
  first, _ = _ready(child, clock=lambda: now.t, timer=timer)
  assert first._behind_thread is None
  sim = _Sim(first, child, now, v=10., sm_kw=MOVING, timer=timer)
  for _ in range(3):
    sim.frame(STEERS)
  for _ in range(50):
    sim.frame()
  rows = sim.rows
  paused = max(range(len(rows)), key=lambda i: rows[i]["out"] - rows[i]["cam"])
  assert round((rows[paused]["out"] - rows[paused]["cam"]) * 1e3, 1) >= 300.  # 5 x 45.2 + 60.2 ms in pick, then the small model
  after = rows[paused + 1]
  assert after["dropped"] >= 5 and after["pose_valid"] is False and after["big"]  # moving: the stock rule - not valid
  assert max(_gaps(rows)) >= 300.
  assert catch.last("pre_run")["at"] == "handover" and "first" not in catch.last("joined")


# ---- 3 a failure behind the frame loop ----------------------------------------------------------------------------------------
FAILED = [
  ([STEP, STEP, (0.0606, 0.0602, 0.0)], None, "slow", "pre_run_slow", 3),
  ([STEP, RuntimeError("big model process probe: RuntimeError: model output not finite")], None, "error", "pre_run_failed", 2),
  ([STEP, STEP, STEP, RuntimeError("the big model process ended (code 9)")], None, "error", "pre_run_failed", 4),
  ([STEP, HANG], None, "timeout", "pre_run_slow", 2),
  ([], RuntimeError("big model process reset: boom"), "reset_error", "pre_run_failed", 5),
  ([], HANG, "reset_budget", "pre_run_slow", 5),
]
FAILED_IDS = ["slow", "nan", "error", "no_answer", "reset_error", "reset_no_answer"]


@pytest.mark.parametrize("script,reset,stop,reason,probes", FAILED, ids=FAILED_IDS)
def test_3_failed_behind_the_small_model_goes_on_the_child_back_then_stopped(catch, script, reset, stop, reason, probes):
  order: list = []
  child = _Behind(tph._Tick(), script, reset=reset, order=order)
  first, params = _ready(child, order=order)
  assert _pick(first) == "small" and first._behind_started
  done = _round(first)
  assert done["ok"] is False and done["reason"] == reason
  assert child.ops().count("PROBE") == probes and child.ops(MAIN) == []
  assert _pick(first, {"lat": True, "long": True, "standstill": False}, 20.) == "small"  # the end taken at the next frame, any
  # kova_egpu3ga_1224 (janpoo 12/24 08:25:40·08:31:58 '3.가', small_first.PRE_RUN_AHEAD - the pin moved on purpose): a slow round fails
  # alone (another ROUND_DELAYS_S later: test_moving_press_1224) - the child moved back all the same, no STOP yet; their line at 'ahead'
  retry = stop == "slow"
  assert first.state == (sf.READY if retry else sf.DONE) and first.proc.stops == ([] if retry else [reason])
  assert (("ChestnutLoading", False) in params.put) is not retry
  assert order.count("BACK") == 1 and (retry or order.index("BACK") < order.index("STOP"))  # back to its loading place before the STOP
  pre = catch.last("pre_run")
  assert pre["at"] == "ahead" and pre["ok"] is False and pre["stop"] == stop and pre["child_back"] == BACK
  if not retry:
    failed = catch.last("big_failed")
    assert failed["reason"] == reason and failed["stop"] == stop and failed["child_back"] == BACK
  if stop == "reset_error":
    assert pre["reset_error"] == "RuntimeError"
  for _ in range(30):
    assert _pick(first) == "small"
  assert first.proc.stops == ([] if retry else [reason]) and order.count("BACK") == 1 and child.ops(MAIN) == []
  assert catch.phases().count("pre_run") == 1 and "handover" not in catch.phases()


def test_3_a_run_the_frame_loop_cut_into_is_judged_without_that_wait(catch):
  """64.8 ms in the child, 20.1 ms of it waiting for a CPU (modeld's frame loop ran on that core): 44.7 ms alone - passed."""
  child = _Behind(tph._Tick(), [STEP, STEP] + [(0.0652, 0.0648, 0.0201)] * 3)
  first, _ = _ready(child)
  _pick(first)
  assert _round(first)["ok"] is True and _pick(first) is child
  pre = catch.last("pre_run")
  assert pre["child_ms"][2:] == [64.8] * 3 and pre["alone_ms"][2:] == [44.7] * 3 and pre["ok"] is True


@pytest.mark.parametrize("loop,ok,by", [(0.009, True, "loop"), (None, False, "run")], ids=["frame_loop_cpu", "nothing"])
def test_3_no_run_delay_counted_the_frame_loops_cpu_then_the_run_itself(catch, loop, ok, by):
  """A child kernel that does not count run_delay (rq None): less the frame loop's CPU time meanwhile; not known either: the run."""
  child = _Behind(tph._Tick(), [(0.0524, 0.0520, None)] * 5)
  first, _ = _ready(child, loop_cpu=_LoopCpu(loop) if loop is not None else (lambda: None))
  _pick(first)
  assert _round(first)["ok"] is ok
  pre = catch.last("pre_run")
  assert pre["alone_by"][0] == by and pre["rq_ms"][0] is None
  if ok:
    assert pre["alone_ms"] == [43.0] * 5 and pre["loop_ms"] == [9.0] * 5 and _pick(first) is child
  else:
    # kova_egpu3ga_1224 (janpoo 12/24 '3.가', small_first.PRE_RUN_AHEAD - the pin moved on purpose): a slow round fails alone (again later)
    assert pre["stop"] == "slow" and _pick(first) == "small" and first.state == sf.READY and first._fails == 1


# ---- 4 a small model frame late meanwhile -------------------------------------------------------------------------------------
LATE = [({"exec_s": 0.0612}, "work"), ({"dt": 0.1205}, "gap"), ({"skip": 1}, "dropped")]


class _Frames:
  """modeld's join() for small model frames on the fake clock: DT apart, its work, camera frames skipped."""

  def __init__(self, first, clock: tph._Tick):
    self.first, self.clock, self.fid = first, clock, 1000

  def small(self, exec_s: float = SMALL_S, dt: float = DT, skip: int = 0) -> None:
    self.clock.t += dt
    self.fid += 1 + skip
    self.first.join(_action(), False, 0., self.fid, exec_s, 0.)


@pytest.mark.parametrize("late,kind", LATE, ids=[k for _, k in LATE])
def test_4_a_small_model_frame_late_meanwhile_stops_them_the_child_off_at_once(catch, late, kind):
  order: list = []
  clock = tph._Tick()
  child = _Behind(tph._Tick(), order=order)
  child.gate, child.gate_at = threading.Event(), 2
  first, _ = _ready(child, clock=clock, order=order)
  frames = _Frames(first, clock)
  frames.small()
  assert _pick(first) == "small" and first._behind_started
  frames.small()
  assert child.at_gate.wait(10)  # in their second probe
  frames.small(**late)  # the late frame
  assert order[-1] == "BACK" and child.calls[-1] == ("BACK", MAIN)  # off modeld's core at once, by the frame loop
  child.gate.set()
  done = _round(first)
  assert done == {"ok": False, "reason": "pre_run_disturbed", "extra": {"stop": "disturbed", "child_back": BACK}}
  assert child.ops().count("PROBE") == 2 and "RESET" not in child.ops()  # stopped at the next call
  # kova_egpu3ga_1224 (janpoo 12/24 08:25:40·08:31:58 '3.가', small_first.PRE_RUN_AHEAD - the pin moved on purpose): a disturbed round
  # fails alone (another ROUND_DELAYS_S later: test_moving_press_1224) - no STOP, no big_failed line; the child back at once as before
  assert _pick(first) == "small" and first.state == sf.READY and first.proc.stops == [] and first._fails == 1
  assert order.count("BACK") == 1 and "STOP" not in order
  pre = catch.last("pre_run")
  assert pre["stop"] == "disturbed" and pre["small"]["frames"] == 2 and pre["small"]["late"]["frame"] == frames.fid
  assert {"work": pre["small"]["late"]["work_ms"] == 61.2, "gap": pre["small"]["late"]["gap_ms"] == 120.5,
          "dropped": pre["small"]["late"]["dropped"] == 1}[kind]
  assert "big_failed" not in catch.phases()


def test_4_at_the_limits_and_outside_them_nothing(catch):
  """Work at LATE_WORK_S and a gap at LATE_GAP_S are not late; late frames before they start and after their end change nothing."""
  assert (sf.LATE_WORK_S, sf.LATE_GAP_S) == (0.050, 0.100)  # carrot's _watch: MAX_INTERNAL_WORK .05, MAX_PUBLICATION_GAP .1
  clock = tph._Tick()
  child = _Behind(tph._Tick())
  child.gate = threading.Event()
  first, _ = _ready(child, clock=clock)
  frames = _Frames(first, clock)
  frames.small(exec_s=0.09, dt=0.3, skip=4)  # before: loading
  assert _pick(first) == "small"
  frames.small(exec_s=0.050)  # at LATE_WORK_S: not late
  frames.small(dt=0.09375)  # just under LATE_GAP_S
  assert child.at_gate.wait(10)
  child.gate.set()
  assert _round(first)["ok"] is True
  frames.small(exec_s=0.09, dt=0.3, skip=4)  # after their end, before the hand-over
  assert _pick(first) is child and "BACK" not in child.ops()
  small = catch.last("pre_run")["small"]
  assert small["late"] is None and small["work_ms_max"] == 50.0 and small["gap_ms_max"] < 100. and small["dropped"] == 0


# ---- 5 off, no kova_place, no thread: the frame loop's pre-runs as e0dfacd41 ----------------------------------------------------
def _old_way_checks(catch, first, child, *, main_ops):
  assert _pick(first) == "small" and first.state == sf.READY  # the frame loop ran them itself
  assert child.ops(MAIN) == main_ops and child.ops(BEHIND) == []
  pre = catch.last("pre_run")
  assert pre["at"] == "handover" and pre["budget_ms"] == 350.0 and "waited_ms" in pre and "alone_ms" not in pre
  assert first.pre_run_paused() is True and first.pose_still_after_pause(0., True) is True  # the paused frame's two as before
  assert child.measured == [False] * 5  # the probes as before: no wait for a CPU asked
  assert _pick(first) is child and first.state == sf.BIG
  for n in range(first.frames):
    first.join(_action(), True, 0., 2000 + n, BIG_S, 0.)
  assert "first" not in catch.last("joined")  # the joined line as before


def test_5_off_the_frame_loop_runs_them_as_e0dfacd41(catch, monkeypatch):
  monkeypatch.setattr(sf, "PRE_RUN_BEHIND", False)
  child = _Behind(tph._Tick())
  first, _ = _ready(child)
  assert first._behind_thread is None and not sf.SmallFirst.pre_run_behind(child)
  _old_way_checks(catch, first, child, main_ops=["RT"] + ["PROBE"] * 5 + ["RESET"])
  assert catch.last("big_loaded")["pre_run_at"] == "handover"


def test_5_a_proxy_without_kova_place_the_frame_loop_runs_them(catch):
  child = _Proxy(tph._Tick())
  first, _ = _ready(child)
  assert first._behind_thread is None
  _old_way_checks(catch, first, child, main_ops=["RT"] + ["PROBE"] * 5 + ["RESET"])


def test_5_no_thread_to_run_them_the_frame_loop_runs_them(catch):
  """The big model handed on without the watcher (no such thread): the frame loop's pre-runs - at worst e0dfacd41."""
  child = _Behind(tph._Tick())
  first = sf.SmallFirst(True, params=tph._Params(), clock=tph._Tick(), clock_ns=lambda: 0, timer=tph._Tick())
  first.result, first.proc = (child, 1.5, None), _Proc()
  _old_way_checks(catch, first, child, main_ops=["RT"] + ["PROBE"] * 5 + ["RESET"])


# ---- 6 the first big frame late: the stock fallback as before ---------------------------------------------------------------------
def test_6_the_first_frame_late_the_stock_fallback_as_before(catch):
  assert (bmp.FIRST_FRAME_WAIT_S, bmp.FRAME_WAIT_S) == (0.5, 0.100)  # the first frame's wait and the frames' as before
  child = _Behind(tph._Tick())
  first, params = _ready(child)
  _pick(first)
  assert _round(first)["ok"] is True and _pick(first) is child
  # modeld: the first frame not answered in FIRST_FRAME_WAIT_S - its stock fallback, the small model this frame
  assert _pick(first, model="small") == "small" and first.state == sf.DONE and first.proc.stops == ["fell_back"]
  ff = catch.last("fell_back")["first"]  # no big frame came: the record with none in the fallback's line
  assert ff["n"] == 0 and ff["gap_ms_max"] is None and catch.phases()[-1] == "fell_back"
  assert ("ChestnutLoading", False) in params.put


# ---- 7 the hand-over rule (when) as e0dfacd41 -------------------------------------------------------------------------------------
E0DFACD41 = {"standstill": "519824bda3b87096", "handover_reason": "042f4792dc1026e0", "stale_inputs": "4e6b765a150ac74b",
             "pre_run_ok": "c2f4d7f7bb23e3fa", "join_frames": "3667853844c55fe4", "joined": "a3f82d639199e34e"}


def test_7_the_rules_source_is_e0dfacd41s_to_the_byte():
  src = open(sf.__file__).read()
  got = {node.name: hashlib.sha256(ast.get_source_segment(src, node).encode()).hexdigest()[:16]
         for node in ast.parse(src).body if isinstance(node, ast.FunctionDef) and node.name in E0DFACD41}
  assert got == E0DFACD41
  assert (sf.STRICT_STANDSTILL, sf.STRICT_STANDSTILL_SPEED, sf.STANDSTILL_SPEED, sf.FRESH_S, sf.CHECK_FRESH_INPUTS) == (True, 0.01, 0.3, 0.25, True)
  assert sf.MOVING_BLOCKED_GEARS == (GearShifter.reverse, GearShifter.neutral) and sf.FRESH_INPUTS == ("carState", "selfdriveState", "carControl")
  assert (sf.JOIN_SECONDS, sf.JOIN_ACCEL, sf.LOADING_CLEAR_FRAMES) == (2.0, True, 20)


WHEN = [
  ({}, 0., "not_engaged"),  # P, nothing engaged
  ({"lat": True, "long": True}, 0., "standstill"),  # engaged at a full standstill
  ({"standstill": False}, 10., "not_engaged"),  # nothing engaged rolling at 10 m/s
  ({"steering": True}, 0., None),  # the driver steers
  ({"lat": True, "long": True, "standstill": False}, 10., None),  # engaged and moving: driving
  ({"standstill": False}, 0.2, None),  # nothing engaged, the last of a stop: rolling
  ({"standstill": False, "gear": GearShifter.reverse}, 0.8, None),  # backing: gear
  ({"standstill": False, "gear": GearShifter.neutral}, 2.0, None),  # neutral moving: gear
  ({"gear": GearShifter.reverse}, 0., "not_engaged"),  # reverse at a full standstill
  ({"old": True}, 0., None),  # car inputs not fresh
]


@pytest.mark.parametrize("kw,v,reason", WHEN, ids=["p", "engaged_stand", "rolling10", "steering", "driving", "rolling02", "reverse",
                                                   "neutral", "reverse_stand", "stale"])
def test_7_they_start_and_the_hand_over_comes_only_where_the_rule_allows(catch, kw, v, reason):
  child = _Behind(tph._Tick())
  first, _ = _ready(child)
  for _ in range(3):
    assert _pick(first, kw, v) == "small"
  # kova_egpu3ga_1224 (janpoo 12/24 08:25:40·08:31:58 '3.가', small_first.PRE_RUN_AHEAD - the pin moved on purpose): they start right
  # after the load whatever the rule says (their line without a hand-over reason); the hand-over still only where the rule allows
  assert first._behind_started is True
  _round(first)
  if reason is None:
    for _ in range(3):
      assert _pick(first, kw, v) == "small" and first.state == sf.READY
    assert "handover" not in catch.phases()
    return
  assert _pick(first, kw, v) is child and first.state == sf.BIG
  _first_big(first)
  assert catch.last("pre_run")["handover_reason"] is None and catch.last("handover")["reason"] == reason


def test_7_started_then_the_rule_waits_the_hand_over_waits_too(catch):
  """They started at a standstill; the car drives off engaged before their end: no hand-over until the rule allows it again."""
  child = _Behind(tph._Tick())
  first, _ = _ready(child)
  assert _pick(first) == "small"
  _round(first)
  driving = {"lat": True, "long": True, "standstill": False}
  for _ in range(5):
    assert _pick(first, driving, 15.) == "small" and first.state == sf.READY
  assert catch.last("deferred")["waits"] == ["driving"]
  assert _pick(first, {"lat": True, "long": True}, 0.) is child
  _first_big(first)
  assert catch.last("handover")["reason"] == "standstill"
  assert child.ops(BEHIND).count("PROBE") == 5  # once


# ---- the worker's side ----------------------------------------------------------------------------------------------------------
def test_place_in_a_thread_of_its_own_other_at_the_core_its_nice_kept(monkeypatch):
  cores = sorted(os.sched_getaffinity(0))
  if len(cores) < 2:
    pytest.skip("two cores needed")
  lines: list = []
  monkeypatch.setattr(bmw, "_log", lambda phase, **f: lines.append((phase, f)))
  got: dict = {}

  def run():
    got["nice"] = os.getpriority(os.PRIO_PROCESS, 0)
    bmw.Worker.on_place(SimpleNamespace(), {"core": cores[-1]})
    got["where"] = bmw._where()
  t = threading.Thread(target=run)
  t.start()
  t.join(10)
  assert got["where"] == {"cores": [cores[-1]], "policy": os.SCHED_OTHER, "nice": got["nice"]}
  assert lines == [("place", {"asked": {"core": cores[-1]}, "policy": os.SCHED_OTHER, "cores": [cores[-1]], "nice": got["nice"]})]
  assert sorted(os.sched_getaffinity(0)) == cores  # this thread untouched


def test_run_delay_counted_only_where_the_kernel_counts_it():
  assert bmw.run_delay_s(None, (5, 7)) is None and bmw.run_delay_s((5, 7), None) is None
  assert bmw.run_delay_s((10, 3), (10, 9)) is None  # its run time did not move: schedstat '0 0 0', not counted
  assert bmw.run_delay_s((10, 3_000_000), (20, 5_000_000)) == pytest.approx(0.002)
  got = bmw._sched_ns()
  assert got is None or (len(got) == 2 and all(isinstance(x, int) and x >= 0 for x in got))


def test_alone_takes_the_wait_for_a_cpu_off_the_run():
  assert sf.alone(0.0448, 0.0021, 0.009) == (pytest.approx(0.0427), "rq")
  assert sf.alone(0.0520, None, 0.009) == (pytest.approx(0.0430), "loop")
  assert sf.alone(0.0520, None, None) == (0.0520, "run")
  assert sf.alone(None, 0.001, 0.001) == (9., "none")
  assert sf.alone(0.010, 0.020, None) == (0., "rq")  # never under 0


# ---- a real child process --------------------------------------------------------------------------------------------------------
@pytest.fixture
def real_env(tmp_path, monkeypatch):
  """Two cores of this test for the child (loading, frames), its pid file in tmp_path, its calls and one-way requests noted with the
  thread that made them."""
  cores = sorted(os.sched_getaffinity(0))
  if len(cores) < 2:
    pytest.skip("two cores needed (the loading one and the frame one)")
  monkeypatch.setattr(bmp, "PIDFILE", str(tmp_path / "child.json"))
  monkeypatch.setattr(bmp, "LOAD_CORES", (cores[0],))
  monkeypatch.setattr(bmp, "RUN_CORE", cores[-1])
  noted: list = []
  call, send = bmp.BigProcess.call, bmp.BigProcess.send

  def noted_call(self, op, args=None, timeout=bmp.CALL_WAIT_S):
    noted.append((op, threading.current_thread().name))
    return call(self, op, args, timeout)

  def noted_send(self, op, args=None):
    if op in ("PLACE", "RT"):
      noted.append((op, threading.current_thread().name))
    return send(self, op, args)
  monkeypatch.setattr(bmp.BigProcess, "call", noted_call)
  monkeypatch.setattr(bmp.BigProcess, "send", noted_send)
  started: list = []
  yield SimpleNamespace(load=cores[0], run=cores[-1], noted=noted, started=started)
  for bp in started:
    if bp.proc is not None and not bp.exited.is_set():
      bp.stop("test_end")
      if not bp.exited.wait(10):
        bp.proc.kill()
        bp.exited.wait(5)


def _real_ready(env):
  bp = bmp.BigProcess(FAKE, W, H)
  env.started.append(bp)
  bp.start()
  proxy = bp.wait_loaded(60)
  proxy.warmup()  # load_big's stock warmup (the loader thread)
  first = sf.SmallFirst(True, clock_ns=lambda: 0)
  loader = threading.Thread(target=lambda: None)
  loader.start()
  assert first.begin(loader, lambda: proxy, None)  # the watcher as modeld's, the frame loop's CPU clock from this thread
  first.watcher.join(10)
  first.proc = bp
  assert first.loop_cpu is not None and first._behind_on()
  return bp, proxy, first


def _frame_inputs(fsz: int):
  import numpy as np
  frames = {k: SimpleNamespace(data=np.full(fsz, i + 1, dtype=np.uint8)) for i, k in enumerate(("img", "big_img"))}
  tf = {k: np.eye(3, dtype=np.float32) for k in frames}
  inputs = {"desire_pulse": np.zeros(8, dtype=np.float32), "traffic_convention": np.array([1., 0.]),
            "action_t": np.array([0.3, 0.6], dtype=np.float32)}
  return frames, tf, inputs


def test_real_child_behind_the_frame_loop_at_the_frame_core_then_the_hand_over(catch, real_env, monkeypatch):
  monkeypatch.setattr(sf, "PRE_RUN_MAX_S", 2.0)  # the worker: a fresh child on this CPU under other tests, not a comma frame
  bp, proxy, first = _real_ready(real_env)
  n0 = len(real_env.noted)
  assert _pick(first) == "small" and first._behind_started
  _round(first)
  pre = catch.last("pre_run")
  assert pre["ok"] is True and pre["at"] == "ahead" and pre["stop"] is None and len(pre["child_ms"]) == 5  # kova_egpu3ga_1224: 'ahead'
  assert pre["where"]["cores"] == [real_env.run] and pre["where"]["policy"] == os.SCHED_OTHER  # placed before its probes
  assert set(pre["alone_by"]) <= {"rq", "loop"} and all(c is not None and c >= 0 for c in pre["cpu_ms"])
  assert real_env.noted[n0:] == [("PLACE", BEHIND)] + [("PROBE", BEHIND)] * 5 + [("RESET", BEHIND)]
  assert proxy.kova_frames == 0 and not proxy.kova_rt  # the probes are not frames; no realtime request yet
  assert _pick(first) is proxy and first.state == sf.BIG
  out = proxy.run(*_frame_inputs(proxy.frame_copy_size))  # the first real frame, the child at modeld's place
  assert set(out) == {"a", "b"}
  assert real_env.noted[n0 + 7:] == [("RT", MAIN), ("RUN", MAIN)]
  assert os.sched_getaffinity(proxy.kova_pid) == {real_env.run}  # its main thread (pid = tid) at the frame core
  pid, start = proxy.kova_pid, bmp.proc_start_time(proxy.kova_pid)
  bp.stop("test_end")
  from openpilot.kovapilot.tests.test_big_model_proc_1217 import _gone
  assert bp.exited.wait(10) and _gone(pid, start, 5.) and not os.path.exists(bmp.PIDFILE)


def test_real_child_its_first_frame_still_waits_first_frame_wait_s_then_the_stock_fallback(catch, real_env, monkeypatch):
  monkeypatch.setenv("KOVA_FAKEBIG_RUN_S", "0.6")  # the first real frame (its 6th run: the probes are runs 1-5) 0.6 s
  monkeypatch.setenv("KOVA_FAKEBIG_SLOW_FROM", "6")
  monkeypatch.setattr(sf, "PRE_RUN_MAX_S", 2.0)
  bp, proxy, first = _real_ready(real_env)
  _pick(first)
  _round(first)
  assert catch.last("pre_run")["ok"] is True and _pick(first) is proxy
  with pytest.raises(RuntimeError, match="late"):
    proxy.run(*_frame_inputs(proxy.frame_copy_size))
  late = [ln for ln in catch.lines(BP) if ln["phase"] == "late"][-1]
  assert late["frame"] == 1 and late["limit_ms"] == bmp.FIRST_FRAME_WAIT_S * 1e3 == 500.
  assert _pick(first, model="small") == "small" and first.state == sf.DONE  # modeld's stock fallback took the small model back
  assert catch.last("fell_back")["first"]["n"] == 0
  assert bp.exited.wait(10) and bp.stop_reason == "fell_back" and not os.path.exists(bmp.PIDFILE)
  assert json.dumps(catch.last("pre_run"))  # the line as cloudlog writes it
