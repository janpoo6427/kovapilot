"""KOVA kova_prerunrt_1218: the big model's pre-runs at the hand-over, at the child's frame place (janpoo 12/18 18:32:10 'B').

The car 12/18 18:05:22 (4d28fd9be, janpoo's comma, the switch on): the child's own pre-runs took 150.0, 149.9, 145.9, 134.7, 135.2 ms
at its loading place (cores 0-3, nice +10) against PRE_RUN_MAX_S (50 ms, measured at modeld's place: core 7, realtime) - pre_run_slow,
the small model that start. Now (small_first.PRE_RUN_AT_HANDOVER) with the big model in its child process the watcher runs no pre-run;
the frame loop runs them at the first frame the hand-over may happen, after the child's realtime request, at most PRE_RUN_BUDGET_S in
all (each warmup waits at most the rest of it); passed - that frame stays the small model's, the hand-over at the next frame the rule
allows; failed - the failure way as before. A fake clock and timer, a fake child (no process) and the real cloudlog with a catching
handler (kova_logfix_1218's way): a the watcher, b the frames that wait, c the frame that may, d passed then waiting again, e a slow
judged run, f the budget (slow, no answer), g an exception, h off / PRE_RUN_AT_HANDOVER False / no child as before, i no field of a
fixed name; then a real child process (FakeBig that notes its cores): the realtime request applied before its pre-runs, each wait the
rest of the budget, a slow child stopped at the budget.
KOVA: 넘길 때 가짜 입력 — a 지켜보는 실 0 · b 기다리는 장 0 · c 넘길 장(RT 먼저·5번·그 장 작은 모델·다음 장 넘김) · d 통과 뒤 기다림 ·
e 판정 몫 느림 그 자리 멈춤 · f 상한(느림·답 없음) · g 예외 · h 끔·False·자식 아님 = 앞 꼴 · i 고정 칸 겹침 0 · 진짜 자식(RT 뒤 데우기·상한).
"""
import json
import logging
import os
import threading
from types import SimpleNamespace

import pytest

from openpilot.common.swaglog import cloudlog
from openpilot.kovapilot.models import big_model_proc as bmp
from openpilot.kovapilot.models import log_lines
from openpilot.kovapilot.models import small_first as sf
from openpilot.kovapilot.tests import big_model_fakes_1217 as fakes

SF = "kova_smallfirst"
W, H = 1344, 760  # the comma mici cameras
PROBE = "openpilot.kovapilot.tests.test_prerun_handover_1218:CoreProbe"
AFTER_LOAD_CHILD = {"ms", "run_error", "ok", "max_ms", "checked", "child_ms", "answer_ms", "judged"}  # 4d28fd9be's pre-run line
AFTER_LOAD_HERE = {"ms", "run_error", "ok", "max_ms", "checked"}
NEW = {"at", "handover_reason", "waited_ms", "budget_ms", "stop"}


class CoreProbe(fakes.FakeBig):
  """FakeBig (built by name in the child) noting, at each warmup, the cores and the policy of the thread that runs it."""

  def warmup(self):
    path = os.environ.get("KOVA_PRERUN_PROBE")
    if path:
      with open(path, "a") as f:
        f.write(json.dumps({"cores": sorted(os.sched_getaffinity(0)), "policy": os.sched_getscheduler(0)}) + "\n")
    super().warmup()

  def run(self, *a, **k):  # kova_prerunone_1219 (장푸님 A): the pre-runs at the hand-over are runs now (PROBE) - noted the same way
    path = os.environ.get("KOVA_PRERUN_PROBE")
    if path:
      with open(path, "a") as f:
        f.write(json.dumps({"cores": sorted(os.sched_getaffinity(0)), "policy": os.sched_getscheduler(0)}) + "\n")
    return super().run(*a, **k)


class Catch(logging.Handler):
  """On the real cloudlog: every kova_smallfirst record handed on to it."""

  def __init__(self):
    super().__init__(logging.DEBUG)
    self.records: list = []

  def emit(self, record):
    self.records.append(record)

  def lines(self) -> list[dict]:
    return [dict(r.msg) for r in list(self.records) if isinstance(r.msg, dict) and r.msg.get("event") == SF]

  def phases(self) -> list[str]:
    return [ln["phase"] for ln in self.lines()]

  def last(self, phase: str) -> dict:
    return [ln for ln in self.lines() if ln["phase"] == phase][-1]


@pytest.fixture
def catch():
  h = Catch()
  cloudlog.addHandler(h)
  try:
    yield h
  finally:
    cloudlog.removeHandler(h)


class _Tick:
  def __init__(self, t: float = 100.):
    self.t = t

  def __call__(self) -> float:
    return self.t


class _Params:
  def __init__(self):
    self.put: list = []

  def put_bool(self, key, value):
    self.put.append((key, value))


class _Proc:
  def __init__(self):
    self.stops: list = []

  def stop(self, reason):
    self.stops.append(reason)


HANG = "hang"


class _Child:
  """The child's proxy as SmallFirst sees it, no process: each warmup(timeout) takes the next scripted (wall s, child s) on the fake
  timer - longer than its timeout (or HANG) raises TimeoutError at the timeout, as BigProcess.wait; an Exception is raised."""
  chestnut = True

  def __init__(self, timer: _Tick, script):
    self.kova_child = SimpleNamespace()
    self.timer, self.script = timer, list(script)
    self.calls: list = []
    self.kova_rt = False
    self.kova_gpu = None
    self.last_child_s = self.last_answer_s = None

  def kova_go_realtime(self):
    if self.kova_rt:
      return
    self.kova_rt = True
    self.calls.append(("RT",))

  def warmup(self, timeout=None):
    self.calls.append(("WARMUP", timeout))
    step = self.script.pop(0) if self.script else (0.042, 0.041)
    if isinstance(step, Exception):
      raise step
    wall = None if step == HANG else step[0]
    if timeout is not None and (wall is None or wall > timeout):
      self.timer.t += timeout
      raise TimeoutError(f"the big model process did not answer WARMUP in {timeout:.3f} s")
    self.timer.t += wall
    self.last_child_s, self.last_answer_s = step[1], step[1] + 0.0004

  def warmups(self) -> list:
    return [c for c in self.calls if c[0] == "WARMUP"]


class _Here:
  """A big model in the loader thread (BIG_PROCESS off, or a stand-in): no child."""
  chestnut = True

  def __init__(self, timer: _Tick):
    self.timer, self.calls = timer, []

  def warmup(self):
    self.calls.append(("WARMUP",))
    self.timer.t += 0.042


class _SM(dict):
  valid = dict.fromkeys(sf.FRESH_INPUTS, True)
  logMonoTime = dict.fromkeys(sf.FRESH_INPUTS, 0)


def _sm(*, steering=False, lat=False, long=False, standstill=True) -> _SM:
  return _SM(carControl=SimpleNamespace(latActive=lat, longActive=long),
             carState=SimpleNamespace(standstill=standstill, steeringPressed=steering))


P: dict = {}  # P, nothing engaged, fresh inputs: the hand-over may happen
DRIVING = {"lat": True, "long": True, "standstill": False}
STEERING = {"steering": True}


def _first(model, *, timer=None, clock=None, ns=0):
  timer, clock = timer or _Tick(), clock or _Tick()
  params = _Params()
  first = sf.SmallFirst(True, params=params, clock=clock, clock_ns=lambda: ns, timer=timer)
  assert first.log_line is sf._cloudlog_line  # the real line writer
  first.result = (model, 1.5, None)  # what the watcher handed on (as after a load)
  first.proc = _Proc()
  return first, params


def _pick(first, sm_kw: dict, v: float = 0.):
  return first.pick("small", _sm(**sm_kw), None, v)


# ---- a the watcher ---------------------------------------------------------------------------------------------------------------
def test_a_the_watcher_runs_no_pre_run_for_a_child(catch):
  assert sf.PRE_RUN_AT_HANDOVER is True and sf.PRE_RUN_BUDGET_S == 0.35 and sf.PRE_RUN and sf.BIG_PROCESS
  timer = _Tick()
  child = _Child(timer, [])
  first = sf.SmallFirst(True, clock=_Tick(), clock_ns=lambda: 0, timer=timer)
  loader = threading.Thread(target=lambda: None)
  loader.start()
  assert first.begin(loader, lambda: child, None)
  first.watcher.join(10)
  assert first.result is not None and first.result[0] is child and first.result[2] is None
  assert child.calls == [] and "pre_run" not in catch.phases()  # no warmup, no realtime request in the watcher
  assert _pick(first, STEERING) == "small" and first.state == sf.READY and first.pre_pending
  assert catch.last("big_loaded")["pre_run_at"] == "handover"


# ---- b the frames that wait --------------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("sm_kw, v, ns, want", [
  (DRIVING, 10., 0, ["driving"]),  # engaged and moving
  ({"lat": True, "long": True, "standstill": True}, 0.2, 0, ["driving"]),  # engaged, rolling (not a full standstill)
  (STEERING, 0., 0, ["steering"]),  # the driver holds the wheel
  (P, 0., int(1e12), [f"stale_{s}" for s in sf.FRESH_INPUTS]),  # old car inputs
], ids=["driving", "rolling", "steering", "stale"])
def test_b_no_pre_run_while_it_waits(catch, sm_kw, v, ns, want):
  timer = _Tick()
  child = _Child(timer, [])
  first, _ = _first(child, timer=timer, ns=ns)
  for _ in range(30):
    assert _pick(first, sm_kw, v) == "small"
  assert child.calls == [] and first.state == sf.READY and first.pre_pending and "pre_run" not in catch.phases()
  assert catch.last("deferred")["waits"] == want


# ---- c the frame that may hand over ----------------------------------------------------------------------------------------------
@pytest.mark.parametrize("sm_kw, v, reason", [(P, 0., "not_engaged"), ({"long": True}, 0., "standstill")], ids=["P", "stopped_engaged"])
def test_c_the_first_frame_that_may_runs_them_then_the_next_hands_over(catch, sm_kw, v, reason):
  timer, clock = _Tick(), _Tick()
  child = _Child(timer, [(0.0425, 0.0418)] * 5)
  first, params = _first(child, timer=timer, clock=clock)
  assert _pick(first, sm_kw, v) == "small"  # this frame: the small model (modeld's), after the pre-runs
  assert child.calls[0] == ("RT",) and [c[0] for c in child.calls] == ["RT"] + ["WARMUP"] * sf.PRE_RUNS  # the request first
  left = sf.PRE_RUN_BUDGET_S
  for _, timeout in child.warmups():
    assert timeout is not None and timeout <= min(bmp.CALL_WAIT_S, left) + 1e-9  # each wait the rest of the budget, never 60 s
    left -= 0.0425
  assert first.state == sf.READY and not first.pre_pending
  pre = catch.last("pre_run")
  assert pre["ok"] is True and pre["run_error"] is None and pre["judged"] == "child" and pre["child_ms"] == [41.8] * 5
  assert (pre["at"], pre["handover_reason"], pre["stop"], pre["budget_ms"]) == ("handover", reason, None, 350.)
  assert pre["waited_ms"] == pytest.approx(5 * 42.5, abs=0.2)
  clock.t += 0.05
  assert _pick(first, sm_kw, v) is child and first.state == sf.BIG  # the next frame: the hand-over
  assert len(child.warmups()) == sf.PRE_RUNS and ("ChestnutActive", True) in params.put  # no second pre-run
  first.join(sf.log.ModelDataV2.Action(desiredCurvature=0.001, desiredAcceleration=0., shouldStop=False), True, v)
  ho = catch.last("handover")
  assert ho["reason"] == reason and ho["after_pre_run_s"] == pytest.approx(0.05, abs=0.01)
  assert catch.phases().count("pre_run") == 1 and "big_failed" not in catch.phases()


# ---- d passed, then the rule says wait, then a later frame hands over -----------------------------------------------------------
def test_d_passed_then_waiting_then_a_later_frame_hands_over(catch):
  timer, clock = _Tick(), _Tick()
  child = _Child(timer, [(0.043, 0.042)] * 5)
  first, _ = _first(child, timer=timer, clock=clock)
  assert _pick(first, P) == "small" and not first.pre_pending and catch.last("pre_run")["ok"]
  for sm_kw, v in [(STEERING, 0.), (DRIVING, 8.), (DRIVING, 12.)]:
    clock.t += 0.05
    assert _pick(first, sm_kw, v) == "small" and first.state == sf.READY
  assert catch.last("deferred")["waits"] == ["steering"]  # (the reasons changed within DEFER_LOG_S: one line)
  clock.t += 5.
  assert _pick(first, {"lat": True, "long": True}, 0.) is child and first.state == sf.BIG  # stopped again: the hand-over
  assert len(child.warmups()) == sf.PRE_RUNS and catch.phases().count("pre_run") == 1  # no new pre-run after the wait


# ---- e a judged run over the limit: stopped there ----------------------------------------------------------------------------------
@pytest.mark.parametrize("child_s, calls", [([0.040, 0.040, 0.060], 3), ([0.040, 0.040, 0.045, 0.051], 4)])
def test_e_a_slow_judged_run_stops_there_and_keeps_the_small_model(catch, child_s, calls):
  timer = _Tick()
  child = _Child(timer, [(c + 0.0005, c) for c in child_s])
  first, params = _first(child, timer=timer)
  assert _pick(first, P) == "small"
  assert len(child.warmups()) == calls  # stopped at the first judged run over PRE_RUN_MAX_S
  pre = catch.last("pre_run")
  assert pre["ok"] is False and pre["stop"] == "slow" and pre["run_error"] is None and len(pre["child_ms"]) == calls
  assert first.state == sf.DONE and ("ChestnutLoading", False) in params.put and ("ChestnutActive", True) not in params.put
  assert catch.last("big_failed")["reason"] == "pre_run_slow" and first.proc.stops == ["pre_run_slow"]  # the child ended
  for _ in range(40):
    assert _pick(first, P) == "small"  # the small model this start, no new try
  assert len(child.warmups()) == calls and catch.phases().count("pre_run") == 1 and catch.phases().count("big_failed") == 1


def test_e_slow_runs_before_the_judged_ones_do_not_stop_them(catch):
  timer = _Tick()
  child = _Child(timer, [(0.121, 0.120), (0.061, 0.060), (0.046, 0.045), (0.046, 0.045), (0.046, 0.045)])  # 320 ms in all
  first, _ = _first(child, timer=timer)
  assert _pick(first, P) == "small" and len(child.warmups()) == 5
  assert catch.last("pre_run")["ok"] is True and first.state == sf.READY


# ---- f the budget -------------------------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("script, calls", [([(0.150, 0.149)] * 5, 3), ([HANG] * 5, 1)], ids=["slow_150ms", "no_answer"])
def test_f_the_budget_stops_them(catch, script, calls):
  timer = _Tick()
  child = _Child(timer, script)
  first, params = _first(child, timer=timer)
  t0 = timer.t
  assert _pick(first, P) == "small"
  waited = timer.t - t0
  assert waited <= sf.PRE_RUN_BUDGET_S + 1e-9 and waited == pytest.approx(sf.PRE_RUN_BUDGET_S)  # modeld's whole wait
  timeouts = [t for _, t in child.warmups()]
  assert len(timeouts) == calls and all(t <= sf.PRE_RUN_BUDGET_S + 1e-9 for t in timeouts) and max(timeouts) < bmp.LOAD_WAIT_S
  pre = catch.last("pre_run")
  assert pre["stop"] == "budget" and pre["ok"] is False and pre["run_error"] is None and pre["waited_ms"] == pytest.approx(350., abs=0.2)
  assert catch.last("big_failed")["reason"] == "pre_run_slow" and first.state == sf.DONE and first.proc.stops == ["pre_run_slow"]
  assert ("ChestnutLoading", False) in params.put


def test_f_the_budget_spent_before_a_run_stops_without_a_call(catch, monkeypatch):
  monkeypatch.setattr(sf, "PRE_RUN_BUDGET_S", 0.125)  # (binary fractions: the fake timer adds up exactly)
  timer = _Tick()
  child = _Child(timer, [(0.0625, 0.040), (0.0625, 0.040)] + [(0.0078125, 0.0078125)] * 3)
  first, _ = _first(child, timer=timer)
  assert _pick(first, P) == "small"
  assert len(child.warmups()) == 2 and catch.last("pre_run")["stop"] == "budget" and first.state == sf.DONE


# ---- g an exception ------------------------------------------------------------------------------------------------------------------
def test_g_an_exception_is_pre_run_failed(catch):
  timer = _Tick()
  child = _Child(timer, [(0.042, 0.041), RuntimeError("big model process warmup: boom")])
  first, params = _first(child, timer=timer)
  assert _pick(first, P) == "small"
  pre = catch.last("pre_run")
  assert (pre["run_error"], pre["stop"], pre["ok"]) == ("RuntimeError", "error", False) and len(child.warmups()) == 2
  assert catch.last("big_failed")["reason"] == "pre_run_failed" and first.state == sf.DONE and ("ChestnutLoading", False) in params.put


def test_g_a_request_that_raises_is_pre_run_failed_and_never_reaches_the_frame_loop(catch):
  timer = _Tick()
  child = _Child(timer, [])
  child.kova_go_realtime = lambda: (_ for _ in ()).throw(OSError("socket gone"))
  first, _ = _first(child, timer=timer)
  assert _pick(first, P) == "small"  # no exception out of pick (modeld's frame loop)
  assert catch.last("big_failed")["reason"] == "pre_run_failed" and first.state == sf.DONE


# ---- h off, PRE_RUN_AT_HANDOVER False, no child: as before ---------------------------------------------------------------------------
def _watch(first, model):
  loader = threading.Thread(target=lambda: None)
  loader.start()
  assert first.begin(loader, lambda: model, None)
  first.watcher.join(10)


def test_h_false_the_watcher_as_before(catch, monkeypatch):
  monkeypatch.setattr(sf, "PRE_RUN_AT_HANDOVER", False)
  timer = _Tick()
  child = _Child(timer, [(0.0425, 0.0418)] * 5)
  first = sf.SmallFirst(True, clock=_Tick(), clock_ns=lambda: 0, timer=timer)
  _watch(first, child)
  assert [c[0] for c in child.calls] == ["WARMUP"] * 5 and all(t is None for _, t in child.warmups())  # in the watcher, no timeout
  pre = catch.last("pre_run")
  assert set(pre) - {"event", "phase", "error"} == AFTER_LOAD_CHILD and pre["ok"] is True  # 4d28fd9be's line
  assert _pick(first, P) is child and first.state == sf.BIG and child.kova_rt  # at once, the request at the hand-over
  assert set(catch.last("big_loaded")) - {"event", "phase", "error"} == {"load_s", "t_s"}
  assert "after_pre_run_s" not in first.handover and not first.pre_pending


def test_h_no_child_the_watcher_as_before(catch):
  timer = _Tick()
  here = _Here(timer)
  first = sf.SmallFirst(True, clock=_Tick(), clock_ns=lambda: 0, timer=timer)
  _watch(first, here)
  assert here.calls == [("WARMUP",)] * 5
  assert set(catch.last("pre_run")) - {"event", "phase", "error"} == AFTER_LOAD_HERE
  assert _pick(first, P) is here and first.state == sf.BIG and not first.pre_pending
  assert set(catch.last("big_loaded")) - {"event", "phase", "error"} == {"load_s", "t_s"}


def test_h_off_nothing(catch):
  first = sf.SmallFirst(False, clock=_Tick(), clock_ns=lambda: 0, timer=_Tick())
  loader = threading.Thread(target=lambda: None)
  assert first.begin(loader, lambda: None, None) is False and first.watcher is None
  for sm_kw in (P, DRIVING):
    assert first.pick("small", _sm(**sm_kw), None, 0.) == "small"
  assert catch.lines() == [] and first.state == sf.DONE and not first.pre_pending


# ---- i no field of a fixed name ------------------------------------------------------------------------------------------------------
def test_i_no_field_of_a_fixed_name(catch):
  for script in ([(0.0425, 0.0418)] * 5, [(0.04, 0.04), (0.04, 0.04), (0.06, 0.06)], [HANG], [RuntimeError("x")]):
    timer = _Tick()
    child = _Child(timer, script)
    first, _ = _first(child, timer=timer)
    _pick(first, P)
    _pick(first, P)
    if first.state == sf.BIG:
      first.join(sf.log.ModelDataV2.Action(desiredCurvature=0.001, desiredAcceleration=0., shouldStop=False), True, 0.)
  lines = catch.lines()
  assert {ln["phase"] for ln in lines} >= {"big_loaded", "pre_run", "handover", "big_failed"}
  for ln in lines:
    assert not any(k.endswith("_field") for k in ln) and "log_failed" not in ln, ln  # written whole, every field its own name
    assert ln["error"] is True and set(ln) & set(log_lines.FIXED) <= {"event", "phase", "error"}
  pres = [ln for ln in lines if ln["phase"] == "pre_run"]
  assert [p["stop"] for p in pres] == [None, "slow", "budget", "error"] and all(NEW <= set(p) for p in pres)


# ---- a real child process -------------------------------------------------------------------------------------------------------------
def test_c_through_modeld_loading_block_with_a_real_child(catch, monkeypatch, tmp_path):
  """modeld's loading block as it is in modeld.py (kova_logfix_1218's runner, the real line writer), the big model a real child: the
  watcher runs no pre-run, the first frame that may hand over runs them (the request first), the next frame hands over.
  kova_egpub1_1224 (janpoo 12/24 06:42:55 '1과 2를 먼저하자', small_first.PRE_RUN_BEHIND - the default changed on purpose): that frame
  only starts them behind the frame loop (no realtime request yet), the next frame after their end hands over (the request then)."""
  from openpilot.kovapilot.tests import test_kova_log_lines_1218 as tll
  from openpilot.kovapilot.tests.test_big_model_proc_1217 import _frame_inputs
  monkeypatch.setattr(bmp, "PIDFILE", str(tmp_path / "child.json"))
  monkeypatch.setattr(sf, "PRE_RUN_MAX_S", 2.0)  # the worker: a fresh child, not a comma frame
  out, _ = tll._loading(monkeypatch, fakes.FakeBig)
  first = out["small_first"]
  try:
    first.watcher.join(60)
    assert first.result is not None and first.result[2] is None, first.result
    big = first.result[0]
    assert hasattr(big, "kova_child") and "pre_run" not in catch.phases() and not big.kova_rt  # nothing in the watcher
    first.clock_ns = lambda: 0
    small = out["small_model"]
    assert first.pick(small, _sm(), None, 0.) is small and not big.kova_rt and first.state == sf.READY  # kova_egpub1_1224: started
    first._behind_thread.join(10)  # kova_egpub1_1224: their end, behind the frame loop
    pre = catch.last("pre_run")
    # kova_egpu3ga_1224 (janpoo 12/24 08:25:40·08:31:58 '3.가', small_first.PRE_RUN_AHEAD - the pin moved on purpose): that frame, the
    # first to see the load, starts the first round ahead - its line at 'ahead', no hand-over frame behind it (handover_reason None)
    assert pre["ok"] is True and pre["at"] == "ahead" and pre["handover_reason"] is None and len(pre["child_ms"]) == 5
    assert "waited_ms" not in pre and pre["stop"] is None  # kova_egpub1_1224: the frame loop waited for nothing
    assert first.pick(small, _sm(), None, 0.) is big and big.kova_rt and first.state == sf.BIG
    assert set(big.run(*_frame_inputs(0, big.frame_copy_size))) == {"a", "b"}  # the child answers a frame after the hand-over
    assert catch.phases().count("pre_run") == 1 and "big_failed" not in catch.phases()
  finally:
    if first.proc is not None:
      first.proc.stop("test_end")
      first.proc.exited.wait(10)


@pytest.fixture
def child_env(tmp_path, monkeypatch):
  """Two cores of this test for the child (loading, frames), the child's pid file and probe file in tmp_path, its calls' waits noted."""
  cores = sorted(os.sched_getaffinity(0))
  if len(cores) < 2:
    pytest.skip("two cores needed (the loading one and the frame one)")
  monkeypatch.setattr(bmp, "PIDFILE", str(tmp_path / "child.json"))
  monkeypatch.setattr(bmp, "LOAD_CORES", (cores[0],))
  monkeypatch.setattr(bmp, "RUN_CORE", cores[-1])
  probe = tmp_path / "probe.jsonl"
  monkeypatch.setenv("KOVA_PRERUN_PROBE", str(probe))
  waits: list = []
  call = bmp.BigProcess.call

  def noted(self, op, args=None, timeout=bmp.CALL_WAIT_S):
    waits.append((op, timeout))
    return call(self, op, args, timeout)
  monkeypatch.setattr(bmp.BigProcess, "call", noted)
  started: list = []
  yield SimpleNamespace(load=cores[0], run=cores[-1], probe=probe, waits=waits, started=started)
  for bp in started:
    if bp.proc is not None and not bp.exited.is_set():
      bp.stop("test_end")
      if not bp.exited.wait(10):
        bp.proc.kill()
        bp.exited.wait(5)


def _real(env, first):
  bp = bmp.BigProcess(PROBE, W, H)
  env.started.append(bp)
  bp.start()
  proxy = bp.wait_loaded(60)
  proxy.warmup()  # load_big's stock warmup (the loader thread), before modeld turns realtime
  first.result, first.proc = (proxy, 1.0, None), bp
  return bp, proxy


def _probe(env) -> list[dict]:
  return [json.loads(ln) for ln in env.probe.read_text().splitlines()] if env.probe.exists() else []


def test_real_child_moves_to_its_frame_place_before_its_pre_runs(catch, child_env):
  first = sf.SmallFirst(True, clock_ns=lambda: 0)
  bp, proxy = _real(child_env, first)
  n0 = len(child_env.waits)
  assert _pick(first, P) == "small" and first.state == sf.READY  # the pre-runs, this frame the small model
  probe = _probe(child_env)
  assert len(probe) == 1 + sf.PRE_RUNS
  assert probe[0]["cores"] == [child_env.load] and all(p["cores"] == [child_env.run] for p in probe[1:])  # moved before them
  pre = catch.last("pre_run")
  assert pre["ok"] is True and pre["at"] == "handover" and pre["stop"] is None and pre["judged"] == "round_trip"  # kova_prerunone_1219 A
  waits = child_env.waits[n0:]
  # kova_prerunone_1219 (장푸님 A): five PROBE (one run each), then RESET once - not five WARMUP
  assert [op for op, _ in waits] == ["PROBE"] * sf.PRE_RUNS + ["RESET"] and all(t <= sf.PRE_RUN_BUDGET_S + 1e-9 for _, t in waits)
  assert all(waits[i][1] >= waits[i + 1][1] for i in range(len(waits) - 1))  # the rest of the budget, going down
  assert _pick(first, P) is proxy and first.state == sf.BIG  # the next frame hands over
  from openpilot.kovapilot.tests.test_big_model_proc_1217 import _frame_inputs, _gone
  assert set(proxy.run(*_frame_inputs(0, proxy.frame_copy_size))) == {"a", "b"}
  pid, start = proxy.kova_pid, bmp.proc_start_time(proxy.kova_pid)
  bp.stop("test_end")
  assert bp.exited.wait(10) and _gone(pid, start, 5.) and not os.path.exists(bmp.PIDFILE)


def test_real_child_slow_stopped_at_the_budget(catch, child_env, monkeypatch):
  monkeypatch.setenv("KOVA_FAKEBIG_RUN_S", "0.15")  # kova_prerunone_1219 (장푸님 A): the pre-runs are runs now (was KOVA_FAKEBIG_WARMUP_S)
  first = sf.SmallFirst(True, clock_ns=lambda: 0)
  bp, _proxy = _real(child_env, first)
  pid, start = bp.proc.pid, bmp.proc_start_time(bp.proc.pid)
  n0 = len(child_env.waits)
  assert _pick(first, P) == "small" and first.state == sf.DONE
  pre = catch.last("pre_run")
  assert pre["stop"] == "budget" and pre["ok"] is False and pre["waited_ms"] <= 350. + 60.  # the budget, a little for the clock
  waits = child_env.waits[n0:]
  assert len(waits) == 3 and all(t <= sf.PRE_RUN_BUDGET_S + 1e-9 for _, t in waits) and max(t for _, t in waits) < 1.
  assert catch.last("big_failed")["reason"] == "pre_run_slow"
  from openpilot.kovapilot.tests.test_big_model_proc_1217 import _gone
  assert bp.exited.wait(10) and bp.stop_reason == "pre_run_slow" and _gone(pid, start, 5.)
  assert not os.path.exists(bmp.PIDFILE)
