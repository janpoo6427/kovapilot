"""KOVA kova_carrotproc_1217: the big (eGPU) model's own process - started by modeld (kovapilot/models/big_model_proc.py), never alone.

`python -m openpilot.kovapilot.models.big_model_worker --fd-mem M --fd-sock S ...`: a new interpreter that
1. checks its parent is the modeld that started it, takes the loading scheduling (cores --load-cores, nice --load-nice, SCHED_OTHER;
   every thread and process it makes from here gets the same) and a guard thread that ends it the moment modeld is gone;
2. builds the big model with the stock class modeld names (--factory, e.g. openpilot.selfdrive.modeld.modeld:ModelState) - its
   tinygrad, its eGPU, its flags are this process's only - and says LOADED (or why not);
3. then does what modeld asks, one call at a time, in order: WARMUP (the stock warmup), BACKUP (output_hold.StateBackup of its memory,
   then tinygrad's compile pool closed - kova_poolclose_1219), RUN (the two frames from the shared memory through the stock
   ModelState.run; the answer pickled into the answer room; the memory saved after a good frame), CHECK / RESTORE_DESIRE (the NaN
   frame, StateBackup.check / restore_desire), RT (the frame core and priority, its main thread only), STOP.
Its lines: cloudlog 'kova_bigproc' (side 'child'): start, loaded, backup, rt, late (a frame over LATE_S: the first, then once a
minute with the counts), stop, failed (step, why) / died with the reason - kova_logfix_1218: through log_lines.write (never raising;
the failure's text is why: 'error' is the line's own, so cloudlog.event raised on it and the line was lost).
kova_egpuretry_1219: a failed build also says its kind (egpu_retry.kind: not_ready / usb / memory / None) in the failed line (retry)
and in its LOADED answer, so modeld can wait for the eGPU and start a new child (small_first.RETRY).
kova_prerunone_1219 (janpoo 12/19 12:08:15 'A'): two calls more for the pre-runs at the hand-over (small_first.PRE_RUN_PROBE):
PROBE - one run of the big model on the frames modeld put in the shared memory (zeros) and the inputs it sent, through the stock
ModelState.run only (carrot's probe is its model.run), the answer into the answer room as a frame's; no memory save, no SMU read, not
counted as a frame; its time is the run's. RESET - what the stock ModelState.warmup does after its run (reset_memory: the packed inputs,
each recurrent state input, the desire edge to 0), once after the probes; its time is the clearing's. The stock warmup is not changed.
kova_poolclose_1219 (janpoo 12/19 19:32:03 '1. B'): right after BACKUP made the memory copy and before its answer (so before any RT),
tinygrad's pool of compile worker processes is closed (close_compile_pool). tinygrad makes it at the first compile of two or more
kernels not in its cache - here the backup's programs - and ends it only at the exit, so from there it held memory and nothing else
(the car 12/19 18:59, d9d3d310a: 4 processes and the resource tracker, about 178 MiB PSS, CPU 0). PARALLEL 0 first (no pool again),
the pool only looked at (never made), its close waited for at most POOL_CLOSE_S; past it or on an exception the pool is left as it is
and the big model goes on. The backup line has the pool fields (pool_workers, pool_pids, pool_closed, pool_ms, pool_why, parallel_was).
kova_bigtiming_1221 (janpoo 12/21 20:36:39 'A 로 해보자'): with --timing 1 (big_model_proc: big_timing.ON) each RUN marks its steps -
the stock ModelState.run's calls (copy_inputs, run_warp, run_model, copy_outputs, slice_outputs) wrapped once after the build with a
clock read before and after each (big_timing.ChildTiming), after_enqueue, the answer - into its answer ('tm'), and its work after the
answer (the send, the memory save from / to, all of it) into the next answer ('tp'). Clock reads only: the run, its output, the
answer room and the save as they are.
kova_egpub1_1224 (janpoo 12/24 06:42:55 글 1585412416089366813 '1과 2를 먼저하자' = the parent's 1번, small_first.PRE_RUN_BEHIND): one
call more and two numbers in PROBE's answer for modeld's pre-runs behind its frame loop. PLACE (one way, no answer) - this thread (the
one that runs the calls) to the frame core at SCHED_OTHER, its nice kept: the probes run where the frames will after the hand-over, under
modeld's SCHED_FIFO frame loop there (a realtime thread always runs first, so they never hold a frame). Each PROBE asked so (its sched)
also answers rq_s - the time this thread waited for a CPU during the run (its /proc/thread-self/schedstat run_delay; None when that is
not counted), cpu_s (its CPU time) and where (its cores, policy, nice): modeld judges the run less rq_s, the run as if alone at its place;
a PROBE not asked so (the frame loop's pre-runs) answers as before.
KOVA: 큰 모델 자식 프로세스 몸 — modeld 가 띄움. 불러오기·데우기·장마다 실행·NaN 기억칸·SMU 읽기, 부모가 사라지면 곧바로 끝.
kova_prerunone_1219: 넘길 때 가짜 입력용 PROBE(순정 run 한 번만, 답은 한 장처럼 답 칸에 — 기억칸 여분 저장·SMU·늦음 셈 0) ·
RESET(순정 warmup 의 run 뒤 지우기만, 가짜 입력 뒤 한 번). 순정 warmup 은 손 0.
kova_poolclose_1219: BACKUP 뒤(답 전 = 7번·실시간 전) tinygrad 컴파일 일꾼 풀을 닫음 — PARALLEL 0(다시 안 생김)·있는지만 봄(새로 안 만듦)·
상한 POOL_CLOSE_S, 넘거나 예외면 풀은 그대로·큰 모델은 하던 대로. backup 줄에 찾은 수·닫은 수·ms·까닭.
kova_bigtiming_1221: 장마다 단계 시간(베끼기·USB 올리기·걸기·끝 기다림+받기·풀기·답)은 그 답에, 답 뒤 일(보내기·저장 시작·끝·다음 기다림까지)은
다음 답에 실어 보냄 — 재기만(출력·답 칸·저장 그대로).
kova_egpub1_1224: PLACE(한 방향) = 이 실을 7번 코어·SCHED_OTHER(nice 그대로)로 — 장 루프 밖 가짜 입력용 자리(modeld FIFO 54 밑). PROBE 가 sched 를
 물으면 답에 rq_s(도는 동안 CPU 차례를 기다린 시간, schedstat)·cpu_s·where(코어·정책·nice) 더함 — modeld 가 run - rq_s 로 판정(안 물으면 지금 답 그대로).
kova_turnjit_1231 (janpoo 12/31 14:05:31 '1.A'; Sunny #2217): BACKUP also warms Lane Turn's clear of the turn places on the eGPU
(lateral/lane_turn.py prepare_turn_clear: one TinyJit, called twice - after the memory copy, which it clears too, before the compile pool
closes) and answers whether it is ready (its time, why not); a RUN that asks for the clear clears through it before the run (nothing
cleared when it is not prepared - never through the host, whose read over USB made the 334 ms of 12/31 13:06) and writes one turn_clear
line after its answer (seq, ms, buffers, ready / skipped, why).
kova_turnjit_1231: BACKUP 에서 회전 칸 GPU 비우기(TinyJit)를 두 번 데움(사본 뒤·컴파일 풀 닫기 전) — 답에 준비 여부·ms·까닭. 비우기를 실은 RUN 은
 그 jit 로 비운 뒤 돌리고(준비 안 됐으면 안 비움, 호스트 길 0) 답 뒤에 turn_clear 한 줄(seq·ms·버퍼 수·준비·까닭).
"""
import argparse
import gc
import importlib
import mmap
import os
import pickle
import select
import socket
import sys
import threading
import time
import traceback

import numpy as np

LATE_S = 0.050  # a frame's run in here over this counts late (one frame at 20 Hz)
LATE_LOG_S = 60.  # the late line at most this often after the first
# kova_poolclose_1219: the compile pool's close waited for at most this (in BACKUP: modeld's loader thread waits, not its frame loop)
POOL_CLOSE_S = 0.5


def _log(phase: str, **fields) -> None:
  try:
    from openpilot.common.swaglog import cloudlog
    from openpilot.kovapilot.models import log_lines
    log_lines.write(cloudlog, "kova_bigproc", phase, fields, side="child", error=True)
  except Exception:
    pass


def _retry_kind(exc: BaseException) -> str | None:
  """kova_egpuretry_1219: egpu_retry.kind (NOT_READY / USB / MEMORY / None); never raises."""
  try:
    from openpilot.kovapilot.models import egpu_retry
    return egpu_retry.kind(exc)
  except Exception:
    return None


def _rss_mb() -> float | None:
  try:
    with open("/proc/self/status") as f:
      for line in f:
        if line.startswith("VmRSS:"):
          return round(int(line.split()[1]) / 1024, 1)
  except Exception:
    pass
  return None


def reset_memory(model) -> None:
  """kova_prerunone_1219: what the stock ModelState.warmup does after its run (selfdrive/modeld/modeld.py, warmup: the packed host
  inputs, each recurrent state input on the device and the desire edge to 0) - not its run. A model without them (a stand-in): what it
  has of them. KOVA: 순정 warmup 의 run 뒤 세 줄과 같은 일(올려 보내는 입력·기억칸·desire 앞 값을 0) — run 은 안 함.
  kova_chestnut_1222: comma #39715 clears a state input by copying zeros into its buffer (assign(0) would compile a kernel); a
  tinygrad Tensor here is cleared the same way, a stand-in without a buffer as before (assign(0).realize()).
  KOVA: 순정 #39715 처럼 버퍼에 0 을 복사(커널 새 컴파일 0) — 버퍼 없는 흉내 모델만 옛 꼴."""
  packed = getattr(model, "packed_input", None)
  if packed is not None:
    packed[:] = 0
  queues = getattr(model, "input_queues", None)
  for key in getattr(model, "state_pairs", ()):
    queue = queues[key]
    if hasattr(queue, "_buffer"):
      from tinygrad.tensor import Tensor
      buf = queue._buffer()
      buf.copy_from(Tensor(np.zeros(buf.nbytes, dtype=np.uint8), device='NPY')._buffer())
    else:
      queue.assign(0).realize()
  prev = getattr(model, "prev_desire", None)
  if prev is not None:
    prev[:] = 0


def _sched_ns() -> tuple[int, int] | None:
  """kova_egpub1_1224: this thread's (time on a CPU, time waiting on a run queue) in ns - the first two fields of
  /proc/thread-self/schedstat (se.sum_exec_runtime, sched_info.run_delay); None when it cannot be read. KOVA: 이 실의 돈 시간·기다린 시간."""
  try:
    with open("/proc/thread-self/schedstat") as f:
      run, wait = f.read().split()[:2]
    return int(run), int(wait)
  except Exception:
    return None


def run_delay_s(before: tuple[int, int] | None, after: tuple[int, int] | None) -> float | None:
  """kova_egpub1_1224: the run queue wait between two _sched_ns() reads in seconds; None when either is missing or the kernel does not
  count (its run time did not move: schedstat reads '0 0 0' without CONFIG_SCHEDSTATS or delay accounting). KOVA: CPU 차례 기다림(초)."""
  if before is None or after is None or after[0] <= before[0]:
    return None
  return max(0, after[1] - before[1]) / 1e9


def _where() -> dict:
  """kova_egpub1_1224: where this thread runs - its cores, its policy, its nice (an empty dict when they cannot be read)."""
  try:
    return {"cores": sorted(os.sched_getaffinity(0)), "policy": os.sched_getscheduler(0), "nice": os.getpriority(os.PRIO_PROCESS, 0)}
  except Exception:
    return {}


def _ended(procs) -> int | None:
  """kova_poolclose_1219: how many of the pool's worker processes ended (None when that cannot be read)."""
  try:
    return sum(1 for p in procs if p.exitcode is not None)
  except Exception:
    return None


def close_compile_pool(limit_s: float | None = None) -> dict:
  """kova_poolclose_1219 (janpoo 12/19 19:32:03 '1. B'): tinygrad's pool of compile worker processes closed after the memory backup.

  tinygrad (9ae5c0bd3 engine/worker.py - the same file in the test kit's ec91b74b) makes it at the first compile of two or more kernels
  not in its cache (codegen/compile.py lower_and_compile -> get_worker_pool(): PARALLEL processes, PARALLEL = the cores of the process
  when tinygrad was imported - here the loading ones, 4) and ends it only at the exit (atexit). Here the backup's programs
  (output_hold.StateBackup) are that compile; nothing compiles after it (the frames, PROBE, RESET and the NaN check run what was
  compiled), so from there it only holds memory. In order, never raising and never making a pool:
  1. PARALLEL to 0 (tinygrad.helpers; get_worker_pool() reads it at each call and gives None at 0): no pool again in this process - a
     compile goes one kernel after another here; a pool made later would be made at modeld's place (its processes on modeld's core
     at its priority, as the thread that makes it);
  2. the pool only looked at - the worker module's global worker_pool (a tinygrad not imported here, or no pool: nothing more);
  3. tinygrad's own terminate_worker_pool() in a thread of its own (made here: the loading place), waited for at most limit_s
     (POOL_CLOSE_S): past it or on an exception the pool is left as it is (its why) and the big model goes on.
  The backup line's fields: pool_workers (found), pool_pids, pool_closed (ended after the close; None when the close did not finish),
  pool_ms, pool_why (None, 'timeout_<s>' or the exception), parallel_was (PARALLEL before).
  KOVA: 기억칸 여분을 만든 뒤 tinygrad 컴파일 일꾼 풀을 닫음 — ① PARALLEL 0(다시 안 생김) ② 있는지만 봄(새로 안 만듦) ③ tinygrad 의
  terminate_worker_pool 을 따로 실에서 상한까지만 기다림, 넘거나 예외면 풀은 그대로·큰 모델은 하던 대로. 예외를 밖으로 안 던짐."""
  limit = POOL_CLOSE_S if limit_s is None else limit_s
  t0 = time.perf_counter()
  got: dict = {"pool_workers": 0, "pool_pids": [], "pool_closed": 0, "pool_ms": None, "pool_why": None, "parallel_was": None}
  try:
    parallel = getattr(sys.modules.get("tinygrad.helpers"), "PARALLEL", None)
    if parallel is not None:
      got["parallel_was"] = parallel.value
      parallel.value = 0
    worker = sys.modules.get("tinygrad.engine.worker")
    pool = getattr(worker, "worker_pool", None)
    if pool is not None:
      procs = list(getattr(pool, "_pool", None) or ())
      got["pool_workers"], got["pool_pids"] = len(procs), [getattr(p, "pid", None) for p in procs]
      done, failed = threading.Event(), []

      def close() -> None:
        try:
          worker.terminate_worker_pool()
        except Exception as e:  # its why in the line, never the big model's failure
          failed.append(e)
        finally:
          done.set()
      threading.Thread(target=close, name="kova-poolclose", daemon=True).start()
      if not done.wait(limit):
        got["pool_why"], got["pool_closed"] = f"timeout_{limit:.3f}s", None
      else:
        got["pool_closed"] = _ended(procs)
        if failed:
          got["pool_why"] = f"{type(failed[0]).__name__}: {failed[0]}"
  except Exception as e:
    got["pool_why"] = f"{type(e).__name__}: {e}"
  got["pool_ms"] = round((time.perf_counter() - t0) * 1e3, 1)
  return got


def _resolve(spec: str):
  mod, name = spec.split(":", 1)
  obj = importlib.import_module(mod)
  for part in name.split("."):
    obj = getattr(obj, part)
  return obj


def _guard(sock: socket.socket, parent: int) -> None:
  """Ends this process when modeld is gone: its end of the socket closed (POLLHUP/POLLRDHUP, nothing read here) or a new parent."""
  p = select.poll()
  p.register(sock.fileno(), select.POLLRDHUP | select.POLLHUP | select.POLLERR)
  while True:
    events = p.poll(1000)
    if events or os.getppid() != parent:
      _log("died", reason="parent_gone", ppid=os.getppid())
      os._exit(0)


class _NullPM:
  def send(self, *a, **k):
    pass


class Worker:
  def __init__(self, args):
    self.args = args
    self.sock = socket.socket(fileno=args.fd_sock)
    self.mm = mmap.mmap(args.fd_mem, args.size)
    os.close(args.fd_mem)
    self.frames = np.ndarray((2, args.fsz), dtype=np.uint8, buffer=self.mm, offset=0)
    self.model = None
    self.backup = None
    self.saves = 0
    self.save_failed: str | None = None
    self.gpu = None
    self.frames_run = self.late = 0
    self.exec_max = 0.
    self.late_t: float | None = None
    # kova_bigtiming_1221: --timing (1 on, 0 off; none given: big_timing.ON) - the marks are made after the build (ChildTiming)
    self.timing_on = getattr(args, "timing", -1)
    self.timing = None

  def reply(self, op, seq, status, child_s=0., nbytes=0, extra=None) -> float:
    extra = dict(extra or {})
    extra["t"] = time.monotonic()  # when the answer went (CLOCK_MONOTONIC: the same clock in modeld)
    self.sock.send(pickle.dumps((op, seq, status, float(child_s), int(nbytes), extra), protocol=pickle.HIGHEST_PROTOCOL))
    return extra["t"]  # kova_bigtiming_1221: the answer's time (the work after it is counted from it)

  def put_answer(self, obj) -> int:
    data = pickle.dumps(obj, protocol=pickle.HIGHEST_PROTOCOL)
    room = len(self.mm) - self.args.answer_at
    if len(data) > room:
      raise RuntimeError(f"the answer ({len(data)} B) is bigger than its room ({room} B)")
    self.mm[self.args.answer_at:self.args.answer_at + len(data)] = data
    return len(data)

  # ---- 2. build -------------------------------------------------------------------------------------------------------------
  def build(self) -> bool:
    t0 = time.monotonic()
    try:
      factory = _resolve(self.args.factory)
      try:
        from tinygrad.runtime.ops_amd import AMDDevice
        AMDDevice.wait_timeout_ms = 3000  # as modeld main() with an eGPU
      except Exception:
        pass
      cam_w, cam_h = (int(x) for x in self.args.cam.split("x"))
      self.model = factory(cam_w, cam_h, True)
      if getattr(self.model, "frame_copy_size", self.args.fsz) != self.args.fsz:
        raise RuntimeError(f"frame size {self.model.frame_copy_size} != {self.args.fsz}")
    except Exception as e:
      text = f"{type(e).__name__}: {e}"
      # kova_egpuretry_1219: the kind of the error with all it carries (its causes: the PCIe link under 'no target for AMD', the USB
      # read under the MemoryError of 12/19) - only this process has the exception itself. KOVA: 실패 종류(아직 준비 안 됨 등)도 부모에게
      retry = _retry_kind(e)
      _log("failed", step="build", why=text, retry=retry, tb=traceback.format_exc(limit=8))
      self.reply("LOADED", 0, "ERROR", time.monotonic() - t0, 0, {"error": text, "retry": retry})
      return False
    info = {"vision_input_names": list(getattr(self.model, "vision_input_names", ("img", "big_img"))),
            "output_slices": getattr(self.model, "output_slices", None), "rss_mb": _rss_mb()}
    # KOVA kova_laneturn_1231: the form of the desire inputs for Lane Turn (kovapilot/lateral/lane_turn.py memory_length) / 의도 입력 꼴
    info["desire_shapes"] = {name: list(spec[0]) for name, spec in (getattr(self.model, "input_shapes", None) or {}).items()
                             if name in ("desire", "state_desire_q")}
    try:  # kova_bigtiming_1221: the marks of each RUN (never raises: None, the frames untimed)
      from openpilot.kovapilot.models import big_timing
      on = big_timing.ON if self.timing_on is None or int(self.timing_on) < 0 else bool(int(self.timing_on))
      self.timing = big_timing.ChildTiming.attach(self.model, on)
    except Exception:
      self.timing = None
    load_s = time.monotonic() - t0
    _log("loaded", load_s=round(load_s, 2), rss_mb=info["rss_mb"])
    self.reply("LOADED", 0, "OK", load_s, 0, info)
    return True

  # ---- 3. calls -------------------------------------------------------------------------------------------------------------
  def smu_read(self) -> dict:
    if self.gpu is None:
      from openpilot.selfdrive.modeld.modeld import ChestnutGpuState
      self.gpu = ChestnutGpuState(_NullPM(), True)
    self.gpu.sends = 0  # its next send reads (sends % 100 == 1)
    self.gpu.send()
    return {"metrics": dict(self.gpu.metrics), "valid": bool(self.gpu.valid)}

  def on_run(self, seq, a) -> None:
    m = self.model
    tm = self.timing  # kova_bigtiming_1221: this frame's marks (None: off)
    bufs = {name: self.frames[i] for i, name in enumerate(m.vision_input_names)}
    state = {"enq": False, "smu": None}

    def after_enqueue():
      if tm is not None:
        tm.mark("e0")
      state["enq"] = True
      if a.get("smu"):
        try:
          state["smu"] = self.smu_read()
        except Exception as e:
          state["smu"] = {"metrics": {}, "valid": False, "error": type(e).__name__}
      if tm is not None:
        tm.mark("e1")
    status, payload, error = "OK", None, None
    turn = None  # KOVA kova_turnjit_1231: this RUN's turn clear, for its line after the answer / 이 런의 비우기(답 뒤 줄)
    if tm is not None:
      tm.begin()
    t0 = time.perf_counter()
    try:
      if a.get("kova_turn_clear"):
        # KOVA kova_laneturn_1231: Lane Turn ended - the turn places 1 and 2 of this model's desire memory, of its NaN hold copy and its
        # desire record to 0 before this run (kovapilot/lateral/lane_turn.py clear_turn_memory). KOVA: 이 런 앞에서 1·2칸 비움
        # KOVA kova_turnjit_1231: on the eGPU through the TurnClear warmed at BACKUP (nothing cleared when it is not prepared); its time is
        # the queueing on the device (the run behind waits on the same queue) / GPU 안에서(준비 안 됐으면 안 비움), 걸린 시간은 줄에
        from openpilot.kovapilot.lateral.lane_turn import clear_turn_memory
        turn = {"seq": seq}
        c0 = time.perf_counter()
        try:
          turn["buffers"] = clear_turn_memory(m)
        finally:
          turn["ms"] = round((time.perf_counter() - c0) * 1e3, 2)
      payload = m.run(bufs, a["tf"], a["in"], after_enqueue)
    except RuntimeError as e:
      bad = getattr(m, "kova_nonfinite", None)
      if bad is not None and str(e) == "model output not finite":
        status, payload = "NONFINITE", bad
        m.kova_nonfinite = None
      else:
        status, error = "ERROR", f"{type(e).__name__}: {e}"
    except Exception as e:
      status, error = "ERROR", f"{type(e).__name__}: {e}"
    dt = time.perf_counter() - t0
    if tm is not None:
      tm.mark("r1")
    nbytes = 0
    if status != "ERROR":
      try:
        nbytes = self.put_answer(payload)
      except Exception as e:
        status, error = "ERROR", f"{type(e).__name__}: {e}"
    extra = {"enq": state["enq"], "smu": state["smu"], "saves": self.saves, "save_failed": self.save_failed}
    if error is not None:
      extra["error"] = error
      _log("failed", step="run", seq=seq, why=error)
    if tm is not None:
      tm.mark("a1")
      tm.take(extra)  # 'tm' this frame's steps, 'tp' the frame before's work after its answer
    sent = self.reply("RUN", seq, status, dt, nbytes, extra)
    if tm is not None:
      tm.sent(sent)
    self._count(dt)
    if status == "OK" and self.backup is not None and self.save_failed is None:
      if tm is not None:
        tm.mark("v0")
      try:
        self.backup.save()  # as OutputHold does after each good frame, here after the answer went
        self.saves += 1
      except Exception as e:
        self.save_failed = type(e).__name__
        _log("failed", step="save", why=f"{type(e).__name__}: {e}")
      if tm is not None:
        tm.mark("v1")
    if tm is not None:
      tm.end()
    if turn is not None:  # KOVA kova_turnjit_1231: one line for each clear, after the answer and the save / 비울 때마다 한 줄(답 뒤)
      self._turn_line(turn, error)

  def _turn_line(self, turn: dict, error: str | None) -> None:
    """KOVA kova_turnjit_1231: the turn_clear line of a RUN that asked for the clear - its seq, the clear's time (ms), the buffers it
    cleared, whether the device clear was prepared (skipped and why not: nothing cleared then), the frame's error when the clear raised.
    Never raises. / 비우기 한 줄: seq·ms·버퍼 수·준비(안 됐으면 skipped·까닭)·예외면 그 장 오류."""
    try:
      tc = getattr(self.model, "kova_turn_jit", None)
      ready = bool(getattr(tc, "ready", False))
      fields = dict(turn, ready=ready, skipped=not ready)
      if not ready:
        fields["why"] = getattr(tc, "why", None) if tc is not None else "not_prepared"
      elif "buffers" not in turn:
        fields["why"] = error  # the clear raised: the frame's error (modeld's stock fallback)
      _log("turn_clear", **fields)
    except Exception:
      pass

  def on_probe(self, seq, a) -> None:
    """kova_prerunone_1219: one run of the big model on the frames in the shared memory (modeld put zeros there) and the inputs it
    sent, the stock ModelState.run only - its answer in the answer room as a frame's (the parent reads it back), its time (child_s)
    the run's. Nothing else a frame does here: no memory save, no SMU read, not counted. KOVA: 큰 모델 한 번 돌리기만(가짜 입력)."""
    m = self.model
    bufs = {name: self.frames[i] for i, name in enumerate(m.vision_input_names)}
    status, payload, error = "OK", None, None
    sched = bool(a.get("sched"))  # kova_egpub1_1224: the pre-runs behind modeld's frame loop ask for the run queue wait and the CPU time
    if sched:
      s0, c0 = _sched_ns(), time.thread_time()
    t0 = time.perf_counter()
    try:
      payload = m.run(bufs, a["tf"], a["in"])
    except Exception as e:
      status, error = "ERROR", f"{type(e).__name__}: {e}"
    dt = time.perf_counter() - t0
    if sched:
      c1, s1 = time.thread_time(), _sched_ns()
    if getattr(m, "kova_nonfinite", None) is not None:
      m.kova_nonfinite = None  # a NaN probe is an error here (not a frame for OutputHold)
    nbytes = 0
    if status == "OK":
      try:
        nbytes = self.put_answer(payload)
      except Exception as e:
        status, error = "ERROR", f"{type(e).__name__}: {e}"
    # kova_egpub1_1224 (asked: sched): what the run waited for a CPU (None: not counted here), its CPU time and its place - modeld judges
    # the run less rq_s; not asked (the frame loop's pre-runs): the answer as before
    extra = {"rq_s": run_delay_s(s0, s1), "cpu_s": c1 - c0, "where": _where()} if sched else {}
    if error is not None:
      extra["error"] = error
      _log("failed", step="probe", seq=seq, why=error)
    self.reply("PROBE", seq, status, dt, nbytes, extra)

  def _count(self, dt: float) -> None:
    self.frames_run += 1
    self.exec_max = max(self.exec_max, dt)
    if dt > LATE_S:
      self.late += 1
      now = time.monotonic()
      if self.late_t is None or now - self.late_t >= LATE_LOG_S:
        self.late_t = now
        _log("late", frames=self.frames_run, late=self.late, ms=round(dt * 1e3, 1), max_ms=round(self.exec_max * 1e3, 1))

  def on_call(self, op, seq, a) -> None:
    t0 = time.perf_counter()
    try:
      if op == "WARMUP":
        self.model.warmup()
        extra = {}
      elif op == "RESET":  # kova_prerunone_1219: the stock warmup's clearing only, once after the probes
        reset_memory(self.model)
        extra = {}
      elif op == "BACKUP":
        from openpilot.kovapilot.models.output_hold import StateBackup
        self.backup = StateBackup.build(self.model)
        self.model.kova_hold_backup = self.backup
        if self.backup is None:
          extra = {"none": True}
        else:
          extra = {"names": list(self.backup.names), "float_names": list(self.backup.float_names), "nbytes": self.backup.nbytes}
        # KOVA kova_turnjit_1231 (janpoo 12/31 14:05:31 '1.A'): Lane Turn's clear of the turn places on the eGPU warmed twice here - after
        # the memory copy (it is cleared too), before the pool closes (its compile is the last); the answer tells modeld whether Lane Turn
        # may run on this model (BigModelProxy.kova_turn_ready). KOVA: 회전 칸 GPU 비우기를 여기서 두 번 데움(사본 뒤·풀 닫기 전)
        try:
          from openpilot.kovapilot.lateral.lane_turn import prepare_turn_clear
          turn = prepare_turn_clear(self.model)
        except Exception as e:
          turn = {"ready": False, "ms": None, "why": f"{type(e).__name__}: {e}"[:200], "buffers": 0}
        extra["turn_clear"] = turn
        # kova_poolclose_1219: the backup was the last compile; the move to modeld's place (RT) comes only after this answer
        # 기억칸 여분 = 마지막 컴파일, 7번·실시간(RT)은 이 답 뒤에만 옴 — 그 사이에 풀을 닫음
        # (kova_turnjit_1231: with Lane Turn's clear warmed right above / 바로 위 회전 칸 비우기 데우기까지)
        pool = close_compile_pool()
        extra["pool"] = pool
        _log("backup", made=self.backup is not None, pool_workers=pool["pool_workers"], pool_pids=pool["pool_pids"],
             pool_closed=pool["pool_closed"], pool_ms=pool["pool_ms"], pool_why=pool["pool_why"], parallel_was=pool["parallel_was"],
             turn_ready=turn["ready"], turn_ms=turn["ms"], turn_why=turn["why"], turn_buffers=turn["buffers"])
      elif op == "CHECK":
        t_ms: dict = {}
        res = self.backup.check(bool(a["rollback"]), t_ms)
        extra = {"res": list(res), "t_ms": t_ms}
      elif op == "RESTORE_DESIRE":
        self.backup.restore_desire()
        extra = {}
      else:
        raise RuntimeError(f"unknown call {op}")
    except Exception as e:
      _log("failed", step=op.lower(), why=f"{type(e).__name__}: {e}")
      self.reply(op, seq, "ERROR", time.perf_counter() - t0, 0, {"error": f"{type(e).__name__}: {e}", "error_type": type(e).__name__})
      return
    self.reply(op, seq, "OK", time.perf_counter() - t0, 0, extra)

  def on_rt(self, a) -> None:
    got = {}
    try:
      os.sched_setaffinity(0, {int(a["core"])})
      got["core"] = sorted(os.sched_getaffinity(0))
    except Exception as e:
      got["core_error"] = type(e).__name__
    try:
      os.sched_setscheduler(0, os.SCHED_FIFO, os.sched_param(int(a["prio"])))
      got["policy"], got["prio"] = os.sched_getscheduler(0), os.sched_getparam(0).sched_priority
    except Exception as e:
      got["prio_error"] = type(e).__name__
    _log("rt", asked=a, **got)

  def on_place(self, a) -> None:
    """kova_egpub1_1224 (small_first.PRE_RUN_BEHIND): this thread - the one that runs the calls - to the frame core a['core'] at
    SCHED_OTHER, its nice kept, for modeld's pre-runs behind its frame loop: they run where the frames will after the hand-over, under
    modeld's SCHED_FIFO there (never holding its frames). One way (no answer), applied before the next call; the hand-over's RT then
    makes it SCHED_FIFO there, a failure's kova_go_back takes it back to the loading place. KOVA: 7번 코어·SCHED_OTHER(nice 그대로)."""
    got = {}
    try:
      if os.sched_getscheduler(0) != os.SCHED_OTHER:
        os.sched_setscheduler(0, os.SCHED_OTHER, os.sched_param(0))
      got["policy"] = os.sched_getscheduler(0)
    except Exception as e:
      got["policy_error"] = type(e).__name__
    try:
      os.sched_setaffinity(0, {int(a["core"])})
      got["cores"] = sorted(os.sched_getaffinity(0))
    except Exception as e:
      got["cores_error"] = type(e).__name__
    try:
      got["nice"] = os.getpriority(os.PRIO_PROCESS, 0)
    except Exception as e:
      got["nice_error"] = type(e).__name__
    _log("place", asked=a, **got)

  def loop(self) -> None:
    while True:
      data = self.sock.recv(1 << 16)
      if not data:
        _log("died", reason="socket_closed")
        return
      op, seq, a = pickle.loads(data)
      if op == "RUN":
        self.on_run(seq, a)
      elif op == "PROBE":  # kova_prerunone_1219
        self.on_probe(seq, a)
      elif op == "RT":
        self.on_rt(a)
      elif op == "PLACE":  # kova_egpub1_1224
        self.on_place(a)
      elif op == "STOP":
        _log("stop", frames=self.frames_run, late=self.late, max_ms=round(self.exec_max * 1e3, 1))
        return
      else:
        self.on_call(op, seq, a)


def main(argv=None) -> int:
  ap = argparse.ArgumentParser()
  for name in ("--fd-mem", "--fd-sock", "--size", "--fsz", "--answer-at", "--parent"):
    ap.add_argument(name, type=int, required=True)
  ap.add_argument("--cam", required=True)
  ap.add_argument("--factory", required=True)
  ap.add_argument("--load-cores", default="")
  ap.add_argument("--load-nice", type=int, default=0)
  ap.add_argument("--timing", type=int, default=-1)  # kova_bigtiming_1221: 1 on, 0 off, -1 big_timing.ON
  args = ap.parse_args(argv)
  # 1. the parent, then the loading scheduling (before any thread of this process: they all take it)
  if os.getppid() != args.parent:
    return 3
  try:
    from openpilot.common.swaglog import cloudlog
    cloudlog.bind(daemon="kova_bigmodel")  # its lines apart from modeld's in the logs
  except Exception:
    pass
  got = {}
  if args.load_cores:
    try:
      os.sched_setaffinity(0, {int(c) for c in args.load_cores.split(",")})
    except Exception as e:
      got["cores_error"] = type(e).__name__
  if args.load_nice:
    try:
      os.nice(args.load_nice)
    except Exception as e:
      got["nice_error"] = type(e).__name__
  gc.disable()  # as modeld
  w = Worker(args)
  threading.Thread(target=_guard, args=(w.sock, args.parent), name="kova-bigproc-guard", daemon=True).start()
  _log("start", pid=os.getpid(), ppid=args.parent, cores=sorted(os.sched_getaffinity(0)), nice=os.nice(0), factory=args.factory,
       python=sys.version.split()[0], **got)
  if not w.build():
    return 1
  try:
    w.loop()
  except KeyboardInterrupt:
    pass
  except Exception as e:
    _log("died", reason=f"{type(e).__name__}: {e}", tb=traceback.format_exc(limit=8))
    return 2
  return 0


if __name__ == "__main__":
  sys.exit(main())
