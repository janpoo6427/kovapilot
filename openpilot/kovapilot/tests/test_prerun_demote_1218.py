"""KOVA kova_prerunrt_1218 4부 (the parent's ⑨ B): failed pre-runs at the hand-over - the child's main thread back to its loading place
the moment modeld stops waiting, before its STOP.

The 3부 sim (4259bfae2 on the worker, M2 - a slow child, 150 ms a warmup, stopped at the budget) and its 4부 rerun with a scheduler
sampler (22:08, 1 ms, /proc schedstat): modeld stopped waiting at the budget and ran on at once (the child slept in its GPU wait), sent
the STOP 0.4 ms later; the child, still at modeld's place (core 7, SCHED_FIFO 54), ended its warmup, read the STOP and exited - 119 ms
of CPU on core 7 - while modeld's frame loop, a thread of the same priority on the same core, waited for it in the run queue (32.5 +
66.0 ms): two modelV2 68 / 98 ms apart, a camera frame dropped, its cameraOdometry not valid - engaged at a standstill, 'TAKE CONTROL
IMMEDIATELY' for 2 s. Now (small_first._child_back -> big_model_proc.BigModelProxy.kova_go_back) the child's main thread goes back to
SCHED_OTHER, LOAD_CORES and at least LOAD_NICE right where the waiting stops, before the pre-run line and the STOP.
a failed (slow, the budget slow / no answer, an error): the move back once, right after the last warmup's end, before the pre-run line,
  the failure line and the STOP; its result in the pre-run line (child_back); nothing more after;
b passed: no move back, no field (the hand-over at the next frame as before); c a move back that raises or answers no dict: swallowed;
d off, PRE_RUN_AT_HANDOVER False (the watcher's pre-runs), no child: never; no field of a fixed name;
e kova_go_back on a real process: SCHED_OTHER, LOAD_CORES, nice only ever lowered, once; a step that raises named, the others done;
  a reaped child nothing; f a real child stopped at the budget: moved back (its pid, the loading core) before its STOP, then ended.
KOVA: 넘길 때 가짜 입력 실패면 기다림을 그만둔 곧바로·STOP 전에 자식 주 실을 불러오기 자리로 — a 느림·상한·예외 셋 한 번·순서 ·
b 통과 0 · c 내림 예외 삼킴 · d 끔·False·자식 아님 0·고정 칸 겹침 0 · e 진짜 프로세스로 내림 · f 진짜 자식 상한 실패.
"""
import os
import subprocess
import sys
import threading
from types import SimpleNamespace

import pytest

from openpilot.common.swaglog import cloudlog
from openpilot.kovapilot.models import big_model_proc as bmp
from openpilot.kovapilot.models import log_lines
from openpilot.kovapilot.models import small_first as sf
from openpilot.kovapilot.tests import test_prerun_handover_1218 as tph

BACK = {"tid": 4321, "policy": 0, "cores": [0, 1, 2, 3], "nice": 10, "ms": 0.02}
FAILED = [
  ([(0.0405, 0.040)] * 2 + [(0.0605, 0.060)], "slow", "pre_run_slow"),
  ([(0.150, 0.149)] * 5, "budget", "pre_run_slow"),
  ([tph.HANG], "budget", "pre_run_slow"),
  ([(0.042, 0.041), RuntimeError("big model process warmup: boom")], "error", "pre_run_failed"),
]
FAILED_IDS = ["slow", "budget_slow", "budget_no_answer", "error"]


class _BackChild(tph._Child):
  """tph._Child (a fake child, no process) with kova_go_back; each warmup's end and the move back noted in order (fake timer)."""

  def __init__(self, timer, script, order: list, back=None):
    super().__init__(timer, script)
    self.order, self.back = order, back

  def warmup(self, timeout=None):
    try:
      return super().warmup(timeout)
    finally:
      self.order.append(("WARMUP_END", self.timer.t))

  def kova_go_back(self):
    self.order.append(("BACK", self.timer.t))
    if isinstance(self.back, Exception):
      raise self.back
    return dict(BACK) if self.back is None else self.back


class _OrderProc(tph._Proc):
  def __init__(self, order: list):
    super().__init__()
    self.order = order

  def stop(self, reason):
    self.order.append(("STOP", reason))
    super().stop(reason)


class _OrderCatch(tph.Catch):
  """tph.Catch noting each kova_smallfirst line in the same order list."""

  def __init__(self, order: list):
    super().__init__()
    self.order = order

  def emit(self, record):
    super().emit(record)
    if isinstance(record.msg, dict) and record.msg.get("event") == tph.SF:
      self.order.append(("LINE", record.msg.get("phase")))


@pytest.fixture
def order():
  out: list = []
  h = _OrderCatch(out)
  cloudlog.addHandler(h)
  try:
    yield SimpleNamespace(list=out, catch=h)
  finally:
    cloudlog.removeHandler(h)


def _kinds(order_list) -> list[str]:
  return [o[0] if o[0] != "LINE" else f"LINE:{o[1]}" for o in order_list]


def _failed_first(script, order_list, back=None):
  timer = tph._Tick()
  child = _BackChild(timer, script, order_list, back)
  first, params = tph._first(child, timer=timer)
  first.proc = _OrderProc(order_list)
  return first, child, params


# ---- a failed: once, right where the waiting stops, before the line and the STOP --------------------------------------------------
@pytest.mark.parametrize("script, stop, reason", FAILED, ids=FAILED_IDS)
def test_a_failed_the_child_goes_back_where_the_wait_stops_before_its_stop(order, script, stop, reason):
  first, child, params = _failed_first(script, order.list)
  assert tph._pick(first, tph.P) == "small" and first.state == sf.DONE and ("ChestnutLoading", False) in params.put
  kinds = _kinds(order.list)
  i = kinds.index("BACK")
  assert kinds.count("BACK") == 1 and kinds[i - 1] == "WARMUP_END"  # right after the last warmup's end (its answer or its timeout)
  assert order.list[i][1] == order.list[i - 1][1]  # nothing ran in between (the fake timer)
  assert kinds[i:] == ["BACK", "LINE:pre_run", "LINE:big_failed", "STOP"]  # before the pre-run line, the failure line and the STOP
  assert first.proc.stops == [reason]
  pre = order.catch.last("pre_run")
  assert pre["stop"] == stop and pre["ok"] is False and pre["child_back"] == BACK
  assert order.catch.last("big_failed")["reason"] == reason and "child_back" not in order.catch.last("big_failed")
  for _ in range(30):
    assert tph._pick(first, tph.P) == "small"  # the small model this start
  assert _kinds(order.list).count("BACK") == 1 and len(child.warmups()) == len([k for k in kinds if k == "WARMUP_END"])


def test_a_a_raising_pre_run_way_moves_it_back_too(order, monkeypatch):
  """The pre-runs themselves raising (never in the real code: each warmup's error is caught there) - the same move back, its result
  in the failure line."""
  first, _, _ = _failed_first([(0.042, 0.041)] * 5, order.list)

  def boom(*a, **k):
    raise ValueError("boom")
  monkeypatch.setattr(first, "_pre_run", boom)
  assert tph._pick(first, tph.P) == "small" and first.state == sf.DONE
  assert _kinds(order.list)[-3:] == ["BACK", "LINE:big_failed", "STOP"]
  assert order.catch.last("big_failed")["reason"] == "pre_run_failed" and order.catch.last("big_failed")["child_back"] == BACK


# ---- b passed: none ------------------------------------------------------------------------------------------------------------------
def test_b_passed_no_move_back_no_field(order):
  first, child, params = _failed_first([(0.0425, 0.0418)] * 5, order.list)
  assert tph._pick(first, tph.P) == "small" and first.state == sf.READY
  pre = order.catch.last("pre_run")
  assert pre["ok"] is True and pre["stop"] is None and "child_back" not in pre
  assert set(pre) - {"event", "phase", "error"} == tph.AFTER_LOAD_CHILD | tph.NEW  # the line as before
  assert tph._pick(first, tph.P) is child and first.state == sf.BIG  # the next frame hands over
  model = child
  for _ in range(30):
    model = first.pick(model, tph._sm(), None, 0.)  # the big model's frames (modeld hands back what it got)
  assert model is child and first.state == sf.BIG
  assert "BACK" not in _kinds(order.list) and first.proc.stops == [] and ("ChestnutActive", True) in params.put


# ---- c a move back that raises or answers no dict -------------------------------------------------------------------------------------
@pytest.mark.parametrize("back, want", [(PermissionError("no"), {"error_type": "PermissionError"}), (object(), None)],
                         ids=["raises", "no_dict"])
def test_c_a_move_back_that_raises_is_swallowed(order, back, want):
  first, _, params = _failed_first([(0.150, 0.149)] * 5, order.list, back=back)
  assert tph._pick(first, tph.P) == "small" and first.state == sf.DONE and ("ChestnutLoading", False) in params.put
  pre = order.catch.last("pre_run")
  assert pre["stop"] == "budget" and pre.get("child_back") == want and (want is not None or "child_back" not in pre)
  assert first.proc.stops == ["pre_run_slow"] and _kinds(order.list)[-1] == "STOP"  # stopped as before


# ---- d off / False / no child: never; no field of a fixed name ------------------------------------------------------------------------
def test_d_off_never(order):
  first = sf.SmallFirst(False, clock=tph._Tick(), clock_ns=lambda: 0, timer=tph._Tick())
  for sm_kw in (tph.P, tph.DRIVING):
    assert first.pick("small", tph._sm(**sm_kw), None, 0.) == "small"
  assert order.list == [] and first.state == sf.DONE


def test_d_the_watchers_failed_pre_runs_never_move_it_back(order, monkeypatch):
  """PRE_RUN_AT_HANDOVER False: the watcher's pre-runs right after the load (4d28fd9be's way), slow - no move back there."""
  monkeypatch.setattr(sf, "PRE_RUN_AT_HANDOVER", False)
  timer = tph._Tick()
  child = _BackChild(timer, [(0.0605, 0.060)] * 5, order.list)
  first = sf.SmallFirst(True, clock=tph._Tick(), clock_ns=lambda: 0, timer=timer)
  loader = threading.Thread(target=lambda: None)
  loader.start()
  assert first.begin(loader, lambda: child, None)
  first.watcher.join(10)
  assert first.result is not None and first.result[2] == "pre_run_slow"
  assert "BACK" not in _kinds(order.list) and "child_back" not in order.catch.last("pre_run")


def test_d_no_child_never(order):
  """A big model in the loader thread (no kova_child) with a kova_go_back: its pre-runs are the watcher's - never called."""
  timer = tph._Tick()

  class _HereBack(tph._Here):
    def kova_go_back(self):
      order.list.append(("BACK", 0))
      return dict(BACK)

    def warmup(self):
      self.calls.append(("WARMUP",))
      self.timer.t += 0.090  # slow

  here = _HereBack(timer)
  first = sf.SmallFirst(True, clock=tph._Tick(), clock_ns=lambda: 0, timer=timer)
  loader = threading.Thread(target=lambda: None)
  loader.start()
  assert first.begin(loader, lambda: here, None)
  first.watcher.join(10)
  assert first.result[2] == "pre_run_slow" and "BACK" not in _kinds(order.list)


def test_d_no_field_of_a_fixed_name(order):
  for script, _, _ in FAILED:
    first, _, _ = _failed_first(script, order.list)
    tph._pick(first, tph.P)
  pres = [ln for ln in order.catch.lines() if ln["phase"] == "pre_run"]
  assert len(pres) == len(FAILED) and all(p["child_back"] == BACK for p in pres)
  for ln in order.catch.lines():
    assert not any(k.endswith("_field") for k in ln) and "log_failed" not in ln, ln  # written whole
    assert set(ln) & set(log_lines.FIXED) <= {"event", "phase", "error"}
  assert "child_back" not in log_lines.FIXED


# ---- e kova_go_back on a real process -------------------------------------------------------------------------------------------------
@pytest.fixture
def proc():
  p = subprocess.Popen([sys.executable, "-c", "import sys; sys.stdin.read()"], stdin=subprocess.PIPE)
  try:
    yield p
  finally:
    p.stdin.close()
    p.wait(10)


def _holder(p, exited=False):
  ev = threading.Event()
  if exited:
    ev.set()
  return SimpleNamespace(kova_child=SimpleNamespace(proc=p, exited=ev), kova_back=None)


def test_e_a_real_thread_goes_back_once(proc, monkeypatch):
  cores = sorted(os.sched_getaffinity(0))
  if len(cores) < 2:
    pytest.skip("two cores needed (the frame one, the loading ones)")
  os.sched_setaffinity(proc.pid, {cores[-1]})  # where the RT request left it: its frame core
  nice0 = os.getpriority(os.PRIO_PROCESS, proc.pid)
  monkeypatch.setattr(bmp, "LOAD_CORES", tuple(cores[:-1]))
  monkeypatch.setattr(bmp, "LOAD_NICE", min(19, nice0 + 2))
  h = _holder(proc)
  got = bmp.BigModelProxy.kova_go_back(h)
  assert got["tid"] == proc.pid and got["policy"] == os.SCHED_OTHER and got["cores"] == cores[:-1] and got["nice"] == min(19, nice0 + 2)
  assert not any(k.endswith("_error") for k in got) and got["ms"] >= 0
  assert sorted(os.sched_getaffinity(proc.pid)) == cores[:-1] and os.sched_getscheduler(proc.pid) == os.SCHED_OTHER
  assert os.getpriority(os.PRIO_PROCESS, proc.pid) == min(19, nice0 + 2)
  assert bmp.BigModelProxy.kova_go_back(h) is got  # once


def test_e_nice_only_ever_lowered(proc, monkeypatch):
  nice0 = os.getpriority(os.PRIO_PROCESS, proc.pid)
  monkeypatch.setattr(bmp, "LOAD_CORES", tuple(sorted(os.sched_getaffinity(0))))
  monkeypatch.setattr(bmp, "LOAD_NICE", nice0 - 1)  # a higher priority than it has: left as it is (no error)
  got = bmp.BigModelProxy.kova_go_back(_holder(proc))
  assert got["nice"] == nice0 and "nice_error" not in got


def test_e_a_fifo_thread_goes_back_to_other(proc, monkeypatch):
  try:
    os.sched_setscheduler(proc.pid, os.SCHED_FIFO, os.sched_param(1))
  except PermissionError:
    pytest.skip("no realtime here (RLIMIT_RTPRIO 0): the SCHED_OTHER way is test_e_a_real_thread_goes_back_once")
  monkeypatch.setattr(bmp, "LOAD_CORES", tuple(sorted(os.sched_getaffinity(0))))
  got = bmp.BigModelProxy.kova_go_back(_holder(proc))
  assert got["policy"] == os.SCHED_OTHER and os.sched_getscheduler(proc.pid) == os.SCHED_OTHER


def test_e_a_step_that_raises_is_named_the_others_done(proc, monkeypatch):
  monkeypatch.setattr(bmp, "LOAD_CORES", tuple(sorted(os.sched_getaffinity(0))))

  def no(*a, **k):
    raise PermissionError("no")
  monkeypatch.setattr(bmp.os, "sched_setscheduler", no)
  got = bmp.BigModelProxy.kova_go_back(_holder(proc))
  assert got["policy_error"] == "PermissionError" and got["cores"] == sorted(os.sched_getaffinity(0)) and "nice" in got
  monkeypatch.undo()
  monkeypatch.setattr(bmp.os, "sched_setaffinity", no)
  got = bmp.BigModelProxy.kova_go_back(_holder(proc))
  assert got["cores_error"] == "PermissionError" and got["policy"] == os.SCHED_OTHER and "nice" in got


def test_e_a_reaped_child_or_none_nothing(monkeypatch):
  def never(*a, **k):
    raise AssertionError("no scheduling call for a reaped child")
  monkeypatch.setattr(bmp.os, "sched_setscheduler", never)
  monkeypatch.setattr(bmp.os, "sched_setaffinity", never)
  got = bmp.BigModelProxy.kova_go_back(_holder(SimpleNamespace(pid=999999), exited=True))
  assert got == {"tid": 999999, "gone": True}
  got = bmp.BigModelProxy.kova_go_back(_holder(None))
  assert got == {"tid_error": "AttributeError"}


# ---- f a real child stopped at the budget ------------------------------------------------------------------------------------------
@pytest.fixture
def real_env(tmp_path, monkeypatch):
  """tph.child_env's way: two cores of this test (the loading one, the frame one), the pid file in tmp_path; the move back and the STOP
  noted in order with the child's main thread scheduling right after the move back."""
  cores = sorted(os.sched_getaffinity(0))
  if len(cores) < 2:
    pytest.skip("two cores needed (the loading one and the frame one)")
  monkeypatch.setattr(bmp, "PIDFILE", str(tmp_path / "child.json"))
  monkeypatch.setattr(bmp, "LOAD_CORES", (cores[0],))
  monkeypatch.setattr(bmp, "RUN_CORE", cores[-1])
  noted: list = []
  go_back, stop = bmp.BigModelProxy.kova_go_back, bmp.BigProcess.stop

  def back(self):
    got = go_back(self)
    try:
      now = {"cores": sorted(os.sched_getaffinity(self.kova_pid)), "policy": os.sched_getscheduler(self.kova_pid)}
    except Exception as e:
      now = {"error": type(e).__name__}
    noted.append(("BACK", got, now))
    return got

  def stopped(self, reason):
    noted.append(("STOP", reason))
    return stop(self, reason)
  monkeypatch.setattr(bmp.BigModelProxy, "kova_go_back", back)
  monkeypatch.setattr(bmp.BigProcess, "stop", stopped)
  started: list = []
  yield SimpleNamespace(load=cores[0], run=cores[-1], noted=noted, started=started, probe=tmp_path / "probe.jsonl", waits=[])
  for bp in started:
    if bp.proc is not None and not bp.exited.is_set():
      bp.proc.kill()
      bp.exited.wait(5)


def test_f_a_real_child_stopped_at_the_budget_goes_back_before_its_stop(order, real_env, monkeypatch):
  monkeypatch.setenv("KOVA_FAKEBIG_RUN_S", "0.15")  # kova_prerunone_1219 (장푸님 A): the pre-runs are runs now (was KOVA_FAKEBIG_WARMUP_S)
  first = sf.SmallFirst(True, clock_ns=lambda: 0)
  bp, _proxy = tph._real(real_env, first)
  pid, start = bp.proc.pid, bmp.proc_start_time(bp.proc.pid)
  assert tph._pick(first, tph.P) == "small" and first.state == sf.DONE
  pre = order.catch.last("pre_run")
  assert pre["stop"] == "budget" and pre["ok"] is False
  back = pre["child_back"]
  assert back["tid"] == pid and back["policy"] == os.SCHED_OTHER and back["cores"] == [real_env.load] and "nice" in back
  assert [n[0] for n in real_env.noted] == ["BACK", "STOP"] and real_env.noted[1][1] == "pre_run_slow"  # back first, then the STOP
  now = real_env.noted[0][2]
  assert now.get("error") or (now["cores"] == [real_env.load] and now["policy"] == os.SCHED_OTHER)  # its main thread, right then
  from openpilot.kovapilot.tests.test_big_model_proc_1217 import _gone
  assert bp.exited.wait(10) and bp.stop_reason == "pre_run_slow" and _gone(pid, start, 5.)
  assert not os.path.exists(bmp.PIDFILE)
