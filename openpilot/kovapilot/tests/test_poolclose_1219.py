"""KOVA kova_poolclose_1219: the big model's child closes tinygrad's compile pool after the memory backup (janpoo 12/19 19:32:03 '1. B').

The car 12/19 18:59 (d9d3d310a, janpoo's comma, the switch on; tmp/drivecheck_1219 RESULT 8절): under the big model's child
(big_model_worker, pid 1859) a multiprocessing resource tracker and four spawn workers - tinygrad's pool of compile worker processes
(engine/worker.py get_worker_pool: PARALLEL = the child's four loading cores) - about 178 MiB PSS, CPU 0 in the 13 minutes after the
hand-over: tinygrad makes it at the first compile of two or more kernels not in its cache and ends it only at the exit. Now
(big_model_worker.close_compile_pool, in BACKUP right after output_hold.StateBackup and before its answer - the move to modeld's place,
RT, only comes after that answer): PARALLEL 0, the pool only looked at, closed by tinygrad's own terminate_worker_pool() waited for at
most POOL_CLOSE_S; past it or on an exception the pool is left and the big model goes on.
Fake pools (no process, no sleep) on the real tinygrad worker module (the test kit's tinygrad ec91b74b: its engine/worker.py is the
car's 9ae5c0bd3 byte for byte) and the real cloudlog:
1 a pool: closed once - after the backup, before its answer and the RT (the worker's own loop), a PROBE after it answered;
2 no pool (the worker module not imported, its global None, no tinygrad at all): nothing made, nothing closed, nothing imported;
3 a close that raises: its why in the backup line, the backup answered as before, PROBE and RUN as before;
4 a close past the limit: the same, the pool left as it was (its close thread ends by itself later);
5 after the close three kernels not in the cache compile in this process: no pool made, the closed one never used again (before the
  close the same compile took the pool) - tinygrad's own rule (lower_and_compile) on the CPU device;
6 the backup line through the real cloudlog has the pool fields, none of a fixed name;
7 real child processes (FakeBig making a fake pool on the real worker module there): BACKUP closes it (or answers with why), RUN after.
KOVA: 기억칸 여분 뒤 tinygrad 컴파일 일꾼 풀 닫기 — 1 있으면 backup 뒤·답(=실시간) 전 한 번 · 2 없으면 안 만들고 지나감 · 3 닫기 예외 =
줄에 까닭, 큰 모델 그대로 · 4 상한 넘김 = 같음(풀 그대로) · 5 닫은 뒤 커널 3개 컴파일해도 풀 안 생김 · 6 backup 줄 칸 · 7 진짜 자식.
"""
import json
import os
import pickle
import sys
import threading
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.kovapilot.models import big_model_proc as bmp
from openpilot.kovapilot.models import big_model_worker as bmw
from openpilot.kovapilot.models import log_lines
from openpilot.kovapilot.models import output_hold as oh
from openpilot.kovapilot.tests import big_model_fakes_1217 as fakes
from openpilot.kovapilot.tests import test_kova_log_lines_1218 as tll

W, H = 1344, 760  # the comma mici cameras
BP = "kova_bigproc"
POOLBIG = "openpilot.kovapilot.tests.test_poolclose_1219:PoolBig"
FIELDS = ("made", "pool_workers", "pool_pids", "pool_closed", "pool_ms", "pool_why", "parallel_was")
catch = tll.catch  # the real cloudlog with a catching handler


class FakeProc:
  """A worker process of the pool as the close reads it: its pid and its exit code (None while it runs)."""

  def __init__(self, pid: int):
    self.pid, self.exitcode = pid, None


class FakePool:
  """multiprocessing.pool.Pool as tinygrad's worker module uses it, no process: its workers (_pool), terminate, close and
  imap_unordered (in this process, as a compile on the pool; counted). fail: terminate raises it; hold: terminate waits for it."""

  def __init__(self, n: int, events: list | None = None):
    self._pool = [FakeProc(4_000_000 + i) for i in range(n)]
    self.events = events if events is not None else []
    self.fail: Exception | None = None
    self.hold: threading.Event | None = None
    self.terminated = self.closed = self.used = 0

  def terminate(self):
    self.events.append("pool_terminate")
    if self.hold is not None:
      assert self.hold.wait(30)  # set by the test (no sleep: it returns the moment it is set)
    if self.fail is not None:
      raise self.fail
    for p in self._pool:
      p.exitcode = -15
    self.terminated += 1

  def close(self):  # tinygrad's atexit close_pool (multiprocessing: nothing on a terminated pool)
    self.closed += 1

  def imap_unordered(self, fn, it):
    self.used += 1
    return map(fn, it)


def _fake_maker(made: list, events: list, fail: Exception | None = None):
  class Ctx:
    """tinygrad's _WorkerContext for its get_worker_pool(): Pool(PARALLEL, _init_worker, (), BEAM_MAX_TASKS_PER_CHILD)."""

    def Pool(self, n, initializer, initargs, maxtasksperchild):
      pool = FakePool(n, events)
      pool.fail = fail
      made.append(pool)
      return pool
  return Ctx


@pytest.fixture
def tg(monkeypatch):
  """The real tinygrad worker module and PARALLEL with a fake pool maker; the module's pool, its maker and PARALLEL (4: the child's
  loading cores on the car) put back after the test."""
  import tinygrad.engine.worker as wk
  from tinygrad import helpers
  made: list[FakePool] = []
  events: list[str] = []
  monkeypatch.setattr(wk, "_WorkerContext", _fake_maker(made, events))
  monkeypatch.setattr(wk, "worker_pool", None)
  monkeypatch.setattr(helpers.PARALLEL, "value", 4)
  return SimpleNamespace(wk=wk, helpers=helpers, parallel=helpers.PARALLEL, made=made, events=events)


def _worker(monkeypatch):
  """big_model_worker.Worker in this process as the child makes it (tll._worker), built (FakeBig, no eGPU)."""
  monkeypatch.setitem(sys.modules, "tinygrad.runtime.ops_amd", SimpleNamespace(AMDDevice=SimpleNamespace()))
  w, here = tll._worker()
  assert w.build()
  return w, here


def _made_backup(model):
  return SimpleNamespace(names=("feat",), float_names=("feat",), nbytes=64, save=lambda: None)


def _answers(here, n: int) -> list:
  return [pickle.loads(here.recv(1 << 16)) for _ in range(n)]


def _backup_line(lines: list[dict]) -> dict:
  got = [ln for ln in lines if ln.get("phase") == "backup"]
  assert len(got) == 1, lines
  return got[0]


def test_1_a_pool_closed_once_after_the_backup_before_its_answer_and_the_rt(tg, monkeypatch):
  pool = tg.wk.get_worker_pool()  # tinygrad's own maker (a fake pool here): as the backup's compile makes it in the child
  assert isinstance(pool, FakePool) and tg.made == [pool] and tg.wk.worker_pool is pool and len(pool._pool) == 4
  ev = tg.events
  w, here = _worker(monkeypatch)

  def build(model):
    ev.append("backup_built")
    return _made_backup(model)
  monkeypatch.setattr(oh.StateBackup, "build", staticmethod(build))
  real_log, real_reply = bmw._log, w.reply

  def log(phase, **fields):
    ev.append(f"line:{phase}")
    real_log(phase, **fields)

  def reply(op, *a, **k):
    ev.append(f"reply:{op}")
    real_reply(op, *a, **k)
  monkeypatch.setattr(bmw, "_log", log)
  w.reply = reply
  monkeypatch.setattr(bmw.Worker, "on_rt", lambda self, a: ev.append("rt"))  # this test's own cores and priority stay as they are
  _, tf, inputs = tll._frame(w.args.fsz)
  try:
    for msg in (("BACKUP", 1, None), ("RT", 0, {"core": bmp.RUN_CORE, "prio": bmp.RUN_PRIO}), ("PROBE", 2, {"tf": tf, "in": inputs}),
                ("STOP", 0, None)):
      here.send(pickle.dumps(msg, protocol=pickle.HIGHEST_PROTOCOL))
    w.loop()
    answers = _answers(here, 3)
  finally:
    here.close()
    w.sock.close()
  assert ev == ["backup_built", "pool_terminate", "line:backup", "reply:BACKUP", "rt", "reply:PROBE", "line:stop"]
  assert [a[:3] for a in answers] == [("LOADED", 0, "OK"), ("BACKUP", 1, "OK"), ("PROBE", 2, "OK")]
  extra = answers[1][5]
  assert extra["names"] == ["feat"] and w.backup is not None  # the backup made and answered as before
  assert extra["pool"]["pool_workers"] == 4 and extra["pool"]["pool_closed"] == 4 and extra["pool"]["pool_why"] is None
  assert extra["pool"]["pool_pids"] == [p.pid for p in pool._pool] and extra["pool"]["parallel_was"] == 4
  assert pool.terminated == 1 and pool.closed == 0 and tg.wk.worker_pool is None and tg.parallel.value == 0
  again = bmw.close_compile_pool()  # a second time: nothing there to close
  assert (again["pool_workers"], again["pool_why"], again["parallel_was"]) == (0, None, 0) and pool.terminated == 1
  assert tg.made == [pool]  # no pool made to close one


@pytest.mark.parametrize("case", ["not_imported", "no_pool", "no_tinygrad"])
def test_2_no_pool_nothing_made_nothing_closed(tg, monkeypatch, case):
  asked: list[str] = []
  monkeypatch.setattr(tg.wk, "get_worker_pool", lambda: asked.append("get"))  # never asked for: it would make one
  monkeypatch.setattr(tg.wk, "terminate_worker_pool", lambda: asked.append("terminate"))
  if case != "no_pool":
    monkeypatch.delitem(sys.modules, "tinygrad.engine.worker")
  if case == "no_tinygrad":
    monkeypatch.delitem(sys.modules, "tinygrad.helpers")
  got = bmw.close_compile_pool()
  assert (got["pool_workers"], got["pool_pids"], got["pool_closed"], got["pool_why"]) == (0, [], 0, None)
  assert isinstance(got["pool_ms"], float) and got["pool_ms"] >= 0
  assert asked == [] and tg.made == [] and tg.wk.worker_pool is None
  assert ("tinygrad.engine.worker" in sys.modules) == (case == "no_pool")  # not imported to look
  if case == "no_tinygrad":
    assert got["parallel_was"] is None and tg.parallel.value == 4  # no tinygrad here: nothing touched
  else:
    assert got["parallel_was"] == 4 and tg.parallel.value == 0  # none made later either


def test_3_a_close_that_raises_its_why_in_the_line_the_big_model_goes_on(tg, monkeypatch, catch):
  monkeypatch.setattr(tg.wk, "_WorkerContext", _fake_maker(tg.made, tg.events, RuntimeError("terminate failed")))
  pool = tg.wk.get_worker_pool()
  w, here = _worker(monkeypatch)
  monkeypatch.setattr(oh.StateBackup, "build", staticmethod(_made_backup))
  _, tf, inputs = tll._frame(w.args.fsz)
  try:
    lines = tll._new(catch, BP, w.on_call, "BACKUP", 1, None)
    w.on_probe(2, {"tf": tf, "in": inputs})
    w.on_run(3, {"tf": tf, "in": inputs, "smu": False})
    answers = _answers(here, 4)
  finally:
    here.close()
    w.sock.close()
  assert [a[:3] for a in answers] == [("LOADED", 0, "OK"), ("BACKUP", 1, "OK"), ("PROBE", 2, "OK"), ("RUN", 3, "OK")]
  assert answers[1][5]["names"] == ["feat"] and answers[1][5]["pool"]["pool_why"] == "RuntimeError: terminate failed"
  line = _backup_line(lines)
  assert line["made"] is True and line["pool_why"] == "RuntimeError: terminate failed"
  assert (line["pool_workers"], line["pool_closed"]) == (4, 0)
  assert tg.wk.worker_pool is pool and pool.terminated == 0  # left as it was
  assert tg.parallel.value == 0 and tg.wk.get_worker_pool() is None and tg.made == [pool]  # and no other pool from here
  assert w.frames_run == 1 and w.saves == 1  # the frame after it as before (counted, its memory saved)


def test_4_a_close_past_the_limit_the_pool_left_the_big_model_goes_on(tg, monkeypatch, catch):
  pool = tg.wk.get_worker_pool()
  pool.hold = threading.Event()
  monkeypatch.setattr(bmw, "POOL_CLOSE_S", 0.0)  # past the limit at once: no real wait in the test
  w, here = _worker(monkeypatch)
  monkeypatch.setattr(oh.StateBackup, "build", staticmethod(lambda model: None))  # no backup: the close is the same
  _, tf, inputs = tll._frame(w.args.fsz)
  try:
    lines = tll._new(catch, BP, w.on_call, "BACKUP", 1, None)
    left = tg.wk.worker_pool
    w.on_probe(2, {"tf": tf, "in": inputs})
    answers = _answers(here, 3)
  finally:
    pool.hold.set()
    for t in threading.enumerate():
      if t.name == "kova-poolclose":
        t.join(30)
    here.close()
    w.sock.close()
  assert [a[:3] for a in answers] == [("LOADED", 0, "OK"), ("BACKUP", 1, "OK"), ("PROBE", 2, "OK")]
  assert answers[1][5]["none"] is True and answers[1][5]["pool"]["pool_why"] == "timeout_0.000s"
  line = _backup_line(lines)
  assert line["made"] is False and line["pool_why"] == "timeout_0.000s" and line["pool_closed"] is None and line["pool_workers"] == 4
  assert left is pool  # left as it was while its close had not finished
  assert pool.terminated == 1 and tg.wk.worker_pool is None  # its close thread ended by itself once it could
  assert tg.parallel.value == 0 and tg.wk.get_worker_pool() is None and tg.made == [pool]
  direct = bmw.close_compile_pool(limit_s=0.0)  # nothing left to close: no wait at all
  assert direct["pool_workers"] == 0 and direct["pool_why"] is None


def test_5_after_the_close_three_kernels_compile_here_no_pool_made(tg, monkeypatch):
  """tinygrad's own compile on the CPU device (the test kit's: engine/realize.py lower_and_compile; the car's codegen/compile.py:65 -
  the pool when two or more kernels not in the cache compile at once), the disk caches off for the test."""
  from tinygrad import Tensor
  monkeypatch.setattr(tg.helpers.CACHELEVEL, "value", 0)

  def three(base: int) -> list[float]:
    # three reduce kernels of their own sizes on data from the host (nothing folded away)
    xs = [(Tensor(np.arange(base + 7 * k, dtype=np.float32), device="CPU") * (k + 2)).sum() for k in range(3)]
    Tensor.realize(*xs)
    return [float(x.item()) for x in xs]

  def want(base: int) -> list[float]:
    return [float((base + 7 * k) * (base + 7 * k - 1) // 2 * (k + 2)) for k in range(3)]  # exact in float32 (under 2**24)
  assert three(1219) == want(1219)
  pool = tg.wk.worker_pool
  assert tg.made == [pool] and pool.used == 1  # before the close: three new kernels took the pool
  got = bmw.close_compile_pool()
  assert got["pool_workers"] == 4 and got["pool_closed"] == 4 and got["pool_why"] is None and tg.wk.worker_pool is None
  assert three(1240) == want(1240)  # three other new kernels after it
  assert tg.made == [pool] and pool.used == 1 and tg.wk.worker_pool is None  # compiled here: no pool made, the closed one not used


@pytest.mark.parametrize("pool_there", [True, False], ids=["pool", "no_pool"])
def test_6_the_backup_line_has_the_pool_fields_none_of_a_fixed_name(tg, monkeypatch, catch, pool_there):
  if pool_there:
    tg.wk.get_worker_pool()
  w, here = _worker(monkeypatch)
  monkeypatch.setattr(oh.StateBackup, "build", staticmethod(_made_backup))
  try:
    lines = tll._new(catch, BP, w.on_call, "BACKUP", 1, None)
  finally:
    here.close()
    w.sock.close()
  line = _backup_line(lines)
  assert line["event"] == BP and line["side"] == "child" and line["error"] is True and "log_failed" not in line
  assert set(FIELDS) <= set(line) and not any(k.endswith(log_lines.RENAMED) for k in line)  # each under its own name
  assert set(log_lines.fields_of(dict.fromkeys(FIELDS))) == set(FIELDS)
  json.dumps(line)  # as the swaglog writes it
  if pool_there:
    assert (line["pool_workers"], line["pool_closed"], line["pool_why"], line["parallel_was"]) == (4, 4, None, 4)
    assert len(line["pool_pids"]) == 4 and 0 <= line["pool_ms"] < 1000
  else:
    assert (line["pool_workers"], line["pool_pids"], line["pool_closed"], line["pool_why"], line["parallel_was"]) == (0, [], 0, None, 4)


class PoolBig(fakes.FakeBig):
  """FakeBig built by name in the child, making tinygrad's pool there as the backup's compile does on the car: the real worker module
  (the test kit's tinygrad), PARALLEL 2, a fake pool maker (KOVA_POOLCLOSE_MODE: ok, or raise - its close raises)."""

  def __init__(self, cam_w, cam_h, chestnut):
    super().__init__(cam_w, cam_h, chestnut)
    import tinygrad.engine.worker as wk
    from tinygrad import helpers
    fail = RuntimeError("terminate failed") if os.environ.get("KOVA_POOLCLOSE_MODE") == "raise" else None
    wk._WorkerContext = _fake_maker([], [], fail)
    helpers.PARALLEL.value = 2
    wk.worker_pool = None
    self.kova_pool = wk.get_worker_pool()


@pytest.fixture
def child_env(tmp_path, monkeypatch):
  """The child's loading core one of this test's, its pid file in tmp_path; children ended after the test."""
  cores = sorted(os.sched_getaffinity(0))
  monkeypatch.setattr(bmp, "LOAD_CORES", (cores[0],))
  monkeypatch.setattr(bmp, "RUN_CORE", cores[-1])
  started: list = []
  yield SimpleNamespace(pidfile=str(tmp_path / "child.json"), started=started)
  for bp in started:
    if bp.proc is not None and not bp.exited.is_set():
      bp.stop("test_end")
      if not bp.exited.wait(10):
        bp.proc.kill()
        bp.exited.wait(5)


@pytest.mark.parametrize("mode", ["ok", "raise"])
def test_7_a_real_child_closes_its_pool_at_backup_then_runs_frames(child_env, monkeypatch, mode):
  monkeypatch.setenv("KOVA_POOLCLOSE_MODE", mode)
  bp = bmp.BigProcess(POOLBIG, W, H, pidfile=child_env.pidfile)
  child_env.started.append(bp)
  bp.start()
  proxy = bp.wait_loaded(60)
  proxy.warmup()  # load_big's stock warmup, as modeld does right after the load
  _, _, status, _, _, extra = bp.call("BACKUP", None, 30.)  # kova_remote_backup's call, its answer read here
  assert status == "OK" and extra["none"] is True  # FakeBig keeps no memory: no copy (a NaN frame switches as before)
  pool = extra["pool"]
  assert pool["pool_workers"] == 2 and pool["pool_pids"] == [4_000_000, 4_000_001] and pool["parallel_was"] == 2
  if mode == "ok":
    assert pool["pool_closed"] == 2 and pool["pool_why"] is None
  else:
    assert pool["pool_closed"] == 0 and pool["pool_why"] == "RuntimeError: terminate failed"
  assert 0 <= pool["pool_ms"] < 1000
  frames, tf, inputs = tll._frame(bp.fsz)
  got = proxy.run(frames, tf, inputs)  # the big model goes on
  assert set(got) == {"a", "b"} and got["b"][0] == 3.0 and got["b"][4] == 1.0  # its transforms (eye) read, its first run there
  bp.stop("test_end")
  assert bp.exited.wait(10)
