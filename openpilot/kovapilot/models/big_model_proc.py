"""KOVA kova_carrotproc_1217: the big (eGPU) model built and run in a process of its own that modeld starts (the switch on).

janpoo 12/17 22:14:31 (글 1583110145473253529) 'carrot의 방식대로 적용해보자' and 22:31:57 (글 1583114530928464084) 'A' (the plan
1583112964335214613): only the big model in a child process; the small model first and the B hand-over as they are; back to the
small model when the child dies or is late. 23:26:53 (글 1583128358059905125) '추천대로': the frame wait 0.100 s (D2 A), no new
child after a failure in this start (D3 A), the same switch (D4 A); no free core on the comma (core 6 has plannerd and radard), so the
child takes modeld's own place from the hand-over (D1 B). carrot (ajouatom/openpilot carrot-wip d5727364) is the reference only
(ADR-0003): its eGPU model runs in a worker process modeld starts, two camera frames copied into shared memory, one signal, the answer
within a time limit. None of its code is here; this is ours.

modeld's big model loader thread (as before; made before modeld turns realtime) builds the stock ModelState through
SmallFirst.big_model(): with the switch on that starts `python -m openpilot.kovapilot.models.big_model_worker` - a new interpreter,
not a fork, so modeld's tinygrad, devices and threads are not copied - which builds the same class (named by its module and name)
and runs it. modeld then never opens the eGPU and never runs tinygrad for the big model:
- shared memory: one memfd (no name: nothing in /dev/shm, the kernel frees it with the last mapping) - the two camera frames, then
  the room for the answer (the stock ModelState.run output dict, pickled);
- the signal: one AF_UNIX SOCK_SEQPACKET socket pair, (op, seq, args) each way; an answer of another seq is dropped;
- BigModelProxy stands in for the ModelState (chestnut True): run() copies the frames, sends RUN and waits at most FRAME_WAIT_S,
  raising as ModelState.run does ('model output not finite' with kova_nonfinite set; any other error, a late answer or a child that
  ended as RuntimeError: modeld's stock fallback to the small model);
- RemoteBackup stands in for output_hold.StateBackup: the copy of the model memory lives in the child (saved there after each good
  frame); OutputHold asks it to check and roll back as before;
- the eGPU metrics of chestnutGpuState are read by the child (the stock ChestnutGpuState there) when modeld's send would read them;
- the child is ended (its Popen PID only: STOP, then terminate, then kill, STOP_WAIT_S apart) when modeld leaves the big model;
  a reaper thread (made with the child, before realtime) waits for it, so no zombie;
- the child ends itself when modeld is gone (its socket closes or its parent pid changes);
- a child that is still alive from a modeld before (PIDFILE: its pid and start time) means no new one: the small model this start.
kova_logfix_1218: its lines (and the child's) go through log_lines.write - never raising, no field of a fixed name.
kova_prerunrt_1218 (janpoo 12/18 18:32:10 'B'): with small_first.PRE_RUN_AT_HANDOVER the pre-runs come at the hand-over, the child moved
to modeld's place just before them (kova_go_realtime) and each warmup waiting at most what the frame loop has left (warmup(timeout)).
kova_prerunrt_1218 4부 (the parent's ⑨ B): when they fail (slow, the budget or an error) modeld moves the child's main thread back to
the loading place the moment it stops waiting, before the STOP (kova_go_back): what the child still does - the rest of a warmup, its
STOP, its exit (in the sim 119 ms of CPU) - no longer holds modeld's core at modeld's priority.
kova_egpuretry_1219: a failed load's exception carries the child's kind of the error (kova_retry: egpu_retry.kind) and its text
(kova_why); small_first.SmallFirst.big_model then may start a new child after a wait (RETRY), never two at a time.
kova_prerunone_1219 (janpoo 12/19 12:08:15 'A'; small_first.PRE_RUN_PROBE): the pre-runs at the hand-over are the proxy's kova_probe -
one run of the big model in the child as carrot's probe (its egpu_recovery prepare_candidate times model.run from the caller): the
zero frames copied into the shared memory as run() copies a frame, the stock warmup's inputs, the child's PROBE (the stock run only),
its answer read back - then kova_reset once (the child's RESET: the stock warmup's clearing, not its run). Each waits at most what the
frame loop has left; last_child_s / last_answer_s / last_reset_s carry the child's own times for the pre-run line.
KOVA: 켜면 큰 모델은 modeld 가 띄운 자식(새 파이썬)에서 만들고 돌림 — 부모는 eGPU 를 안 열고, 장마다 카메라 두 장을 이름 없는 공유 메모리에
베끼고 신호 → 0.100초 안 답, 늦거나 죽으면 지금 '큰 모델 실패' 길로 작은 모델. 기억칸 여분도 자식 안. 자식은 부모가 죽으면 스스로 끝남.
kova_prerunone_1219: 넘길 때 가짜 입력 = kova_probe(자식 PROBE 한 번 돌리기, 0 장을 한 장처럼 베끼고 답까지 받음 — carrot 의
model.run 과 같은 범위) → kova_reset 한 번(자식 RESET = 순정 warmup 의 지우기만). 각 부름은 남은 상한까지만 기다림.
kova_bigtiming_1221 (janpoo 12/21 20:36:39 'A 로 해보자'): the proxy's run marks its steps (big_timing.FrameTiming: the frames copied, the
request sent, the answer read - and its wake against the child's answer time on the same clock -, read back) and the child its own
(--timing, big_timing.ChildTiming): one line a second from modeld's loop end. Clock reads only; with big_timing.ON off nothing.
KOVA: 장마다 단계 시간(베끼기·보내기·기다림·깨어남 늦음·풀기)을 재어 1초 줄로 — 재기만, 끄면 아무것도 안 함.
kova_egpub1_1224 (janpoo 12/24 06:42:55 '1과 2를 먼저하자'; small_first.PRE_RUN_BEHIND): the pre-runs behind modeld's frame loop -
kova_place asks the child (one way, never waits) to run its calls at the frame core (RUN_CORE) at SCHED_OTHER, under modeld's SCHED_FIFO
frame loop there; kova_probe(measure=True) asks for and keeps what the child's answer adds then (last_rq_s: the run's wait for a CPU,
None when not counted; last_cpu_s; last_where). The hand-over's kova_go_realtime and a failure's kova_go_back as before.
KOVA: 장 루프 밖 가짜 입력 — kova_place(자식을 7번·SCHED_OTHER 로, 한 방향) · kova_probe 가 자식 답의 CPU 차례 기다림·CPU 시간·자리를 남김.
kova_egpu3ga_1224 (janpoo 12/24 08:25:40 '3.가 까지 적용', 08:31:58 'carrot 방식의 빅 모델 전환까지'; small_first.PRE_RUN_AHEAD, QUIET_FIRST): the rounds
of pre-runs may come again (a passed one expired, a slow one tried again) - kova_place and kova_go_back each once per round now (a place
after a move back sends PLACE again); the first frame of a hand-over while moving waits kova_first_wait_s (small_first.MOVING_FIRST_WAIT_S,
not FIRST_FRAME_WAIT_S) and, late or failed, calls kova_quiet (small_first's quiet way back) instead of raising - no output that frame.
KOVA: 판을 다시 돌릴 수 있게 kova_place·kova_go_back 을 판마다 한 번 · 움직이며 넘긴 첫 장은 0.08초 상한, 늦거나 실패면 조용한 되돌림(그 장 출력 없음).
"""
import importlib
import json
import mmap
import os
import pickle
import select
import socket
import subprocess
import sys
import threading
import time
from collections.abc import Callable

import numpy as np

from openpilot.common.swaglog import cloudlog
from openpilot.kovapilot.models import big_timing, log_lines

WORKER_MODULE = "openpilot.kovapilot.models.big_model_worker"
FRAME_WAIT_S = 0.100  # janpoo D2 A: a frame's answer at most this late, else the big model failed (the stock fallback)
FIRST_FRAME_WAIT_S = 0.5  # the first frame after the hand-over (the child has just moved to its frame core; carrot 20 s)
CALL_WAIT_S = 1.0  # a pre-run (warmup), the NaN frame's check, the desire rollback
LOAD_WAIT_S = 60.  # the build, its first warmup and the memory copy (modeld's BIG_MODEL_TIMEOUT; the watcher ends the child at it)
STOP_WAIT_S = 0.5  # STOP, then SIGTERM, then SIGKILL this far apart
# where the child runs. D1 (janpoo 23:26:53 '추천대로', the parent 23:27: no free core -> B): loading (and the pre-runs with
# small_first.PRE_RUN_AT_HANDOVER off) as carrot's background recovery (SCHED_OTHER, nice +10, cores 0-3 - the silver ones on a comma 3X),
# from the hand-over (with PRE_RUN_AT_HANDOVER from the pre-runs just before it, kova_prerunrt_1218) modeld's own place (core 7,
# SCHED_FIFO 54: modeld waits for the answer, so the two take turns). RT_AT_HANDOVER False: that place already once loaded.
LOAD_CORES = (0, 1, 2, 3)
LOAD_NICE = 10
RUN_CORE = 7
RUN_PRIO = 54
RT_AT_HANDOVER = True
OUT_MAX = 4 << 20  # the answer room (bytes)
PIDFILE = "/tmp/kova_bigmodel_child.json"
SMU_EVERY = 100  # ChestnutGpuState.send reads the eGPU metrics at the sends % 100 == 1

_DEAD = "the big model process ended"


def _log(phase: str, **fields) -> None:
  # error: logmessaged keeps it in the qlog too (errorLogMessage), as small_first's lines; kova_logfix_1218: never raises (log_lines)
  log_lines.write(cloudlog, "kova_bigproc", phase, fields, side="modeld", error=True)


def factory_spec(factory) -> str | None:
  """'module:qualname' when a fresh process can import factory by that name and gets the same object (the stock ModelState);
  None (build it here, as before) for anything else, e.g. a test's stand-in object."""
  mod, name = getattr(factory, "__module__", None), getattr(factory, "__qualname__", None)
  if not isinstance(mod, str) or not isinstance(name, str) or "<" in name:
    return None
  if mod == "__main__":
    spec = getattr(sys.modules.get("__main__"), "__spec__", None)
    mod = getattr(spec, "name", None)
    if not mod:
      return None
  try:
    obj = importlib.import_module(mod)
    for part in name.split("."):
      obj = getattr(obj, part)
  except Exception:
    return None
  return f"{mod}:{name}" if obj is factory else None


def frame_size(cam_w: int, cam_h: int) -> int:
  from openpilot.system.camerad.cameras.nv12_info import get_nv12_info
  stride, y_height, uv_height, _ = get_nv12_info(cam_w, cam_h)
  return stride * (y_height + uv_height)  # ModelState.frame_copy_size


def proc_start_time(pid: int) -> int | None:
  """Field 22 of /proc/<pid>/stat (the start time in clock ticks since boot), None when there is no such process."""
  try:
    with open(f"/proc/{pid}/stat", "rb") as f:
      data = f.read()
    return int(data[data.rindex(b")") + 2:].split()[19])
  except Exception:
    return None


def previous_child_alive(path: str | None = None) -> dict | None:
  """The child a modeld before left (PIDFILE) when that very process (the same start time) is still alive, else None (and the
  stale file goes)."""
  path = path or PIDFILE
  try:
    with open(path) as f:
      rec = json.load(f)
    pid, start = int(rec["pid"]), int(rec["start"])
  except FileNotFoundError:
    return None
  except Exception:
    rec, pid, start = None, None, None
  if pid is not None and proc_start_time(pid) == start:
    return rec
  try:
    os.unlink(path)
  except OSError:
    pass
  return None


class BigProcess:
  """One child: started by start() from the thread that loads the big model, then wait_loaded() gives its proxy."""

  def __init__(self, spec: str, cam_w: int, cam_h: int, *, pidfile: str | None = None, log: Callable | None = None,
               python: str | None = None, extra_env: dict | None = None):
    self.spec, self.cam_w, self.cam_h = spec, cam_w, cam_h
    self.pidfile, self.log = pidfile or PIDFILE, log or _log  # read when made (not when this module was imported)
    self.python = python or sys.executable
    self.extra_env = dict(extra_env or {})
    self.fsz = frame_size(cam_w, cam_h)
    self.answer_at = -(-2 * self.fsz // mmap.PAGESIZE) * mmap.PAGESIZE
    self.size = self.answer_at + OUT_MAX
    self.proc: subprocess.Popen | None = None
    self.sock: socket.socket | None = None
    self.mm: mmap.mmap | None = None
    self.exited = threading.Event()
    self.stop_asked = threading.Event()
    self.stop_reason: str | None = None
    self.returncode: int | None = None
    self.seq = 0
    self.t_sent: float | None = None  # kova_bigtiming_1221: the last request sent (time.monotonic)
    self.t_got: float | None = None  # kova_bigtiming_1221: the last answer read (time.monotonic) - its wake
    self.t_start: float | None = None
    self.proxy: BigModelProxy | None = None
    self.lock = threading.Lock()  # one call on the socket at a time (the loader, the watcher, the frame loop never overlap; a guard)

  # ---- start ---------------------------------------------------------------------------------------------------------------
  def start(self) -> None:
    if (old := previous_child_alive(self.pidfile)) is not None:
      self.log("previous_child_alive", pid=old.get("pid"), ppid=old.get("ppid"))
      raise RuntimeError(f"previous_child_alive: the big model process {old.get('pid')} of a modeld before is still alive")
    fd = os.memfd_create("kova_bigmodel", os.MFD_CLOEXEC)
    try:
      os.ftruncate(fd, self.size)
      self.mm = mmap.mmap(fd, self.size)
      parent_sock, child_sock = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
      env = dict(os.environ)
      paths = []
      for p in sys.path:
        p = p or os.getcwd()
        if p not in paths and os.path.isdir(p):
          paths.append(p)
      env["PYTHONPATH"] = os.pathsep.join(paths)
      env.update(self.extra_env)
      args = [self.python, "-m", WORKER_MODULE, "--fd-mem", str(fd), "--fd-sock", str(child_sock.fileno()), "--size", str(self.size),
              "--fsz", str(self.fsz), "--answer-at", str(self.answer_at), "--cam", f"{self.cam_w}x{self.cam_h}",
              "--factory", self.spec, "--parent", str(os.getpid()), "--load-cores", ",".join(str(c) for c in LOAD_CORES),
              "--load-nice", str(LOAD_NICE), "--timing", "1" if big_timing.ON else "0"]  # kova_bigtiming_1221: the child's marks
      self.t_start = time.monotonic()
      try:
        self.proc = subprocess.Popen(args, pass_fds=(fd, child_sock.fileno()), close_fds=True, env=env, stdin=subprocess.DEVNULL)
      finally:
        child_sock.close()
      self.sock = parent_sock
    finally:
      os.close(fd)  # the mapping stays
    pid = self.proc.pid
    try:
      with open(self.pidfile, "w") as f:
        json.dump({"pid": pid, "start": proc_start_time(pid), "ppid": os.getpid()}, f)
    except Exception:
      cloudlog.exception("kova_bigproc: pid file write failed")
    # both made here, in the loader thread (normal scheduling, before modeld turns realtime): they only wait
    threading.Thread(target=self._reap, name="kova-bigproc-reap", daemon=True).start()
    threading.Thread(target=self._stopper, name="kova-bigproc-stop", daemon=True).start()
    self.log("spawned", pid=pid, factory=self.spec, cam=f"{self.cam_w}x{self.cam_h}", shm_mb=round(self.size / 1e6, 1))

  def _reap(self) -> None:
    code = self.proc.wait()
    self.returncode = code
    try:
      with open(self.pidfile) as f:
        if int(json.load(f)["pid"]) == self.proc.pid:
          os.unlink(self.pidfile)
    except Exception:
      pass
    try:
      self.log("ended", pid=self.proc.pid, code=code, reason=self.stop_reason,
               t_s=round(time.monotonic() - self.t_start, 2) if self.t_start is not None else None)
    finally:
      self.exited.set()

  def _stopper(self) -> None:
    self.stop_asked.wait()
    if self.exited.wait(STOP_WAIT_S):
      return
    if not self.exited.is_set():
      self.proc.terminate()
    if self.exited.wait(STOP_WAIT_S):
      return
    if not self.exited.is_set():
      self.proc.kill()

  def stop(self, reason: str) -> None:
    """Never waits (the frame loop may call it): STOP to the child, the stopper thread follows up with SIGTERM/SIGKILL."""
    if self.proc is None or self.stop_asked.is_set():
      return
    self.stop_reason = reason
    try:
      self.sock.send(pickle.dumps(("STOP", 0, None)), socket.MSG_DONTWAIT)
    except Exception:
      pass
    self.stop_asked.set()

  # ---- calls -----------------------------------------------------------------------------------------------------------------
  def send(self, op: str, args=None) -> int:
    self.seq += 1
    self.sock.send(pickle.dumps((op, self.seq, args), protocol=pickle.HIGHEST_PROTOCOL))
    self.t_sent = time.monotonic()  # kova_bigtiming_1221
    return self.seq

  def wait(self, op: str, seq: int, timeout: float) -> tuple:
    """The answer (op, seq, status, child_s, nbytes, extra) to (op, seq) within timeout; others are dropped."""
    end = time.monotonic() + timeout
    while True:
      left = end - time.monotonic()
      if left <= 0:
        raise TimeoutError(f"the big model process did not answer {op} {seq} in {timeout:.3f} s")
      r, _, _ = select.select([self.sock], [], [], left)
      if not r:
        continue
      data = self.sock.recv(1 << 16)
      self.t_got = time.monotonic()  # kova_bigtiming_1221: the answer read (the wake against the child's answer time)
      if not data:
        raise RuntimeError(f"{_DEAD} (code {self.returncode})")
      answer = pickle.loads(data)
      if answer[0] == op and answer[1] == seq:
        return answer

  def call(self, op: str, args=None, timeout: float = CALL_WAIT_S) -> tuple:
    with self.lock:
      if self.exited.is_set() or self.stop_asked.is_set():
        raise RuntimeError(f"{_DEAD} (code {self.returncode})")
      return self.wait(op, self.send(op, args), timeout)

  def answer(self, nbytes: int):
    return pickle.loads(self.mm[self.answer_at:self.answer_at + nbytes]) if nbytes else None

  def wait_loaded(self, timeout: float = LOAD_WAIT_S) -> "BigModelProxy":
    try:
      answer = self.wait("LOADED", 0, timeout)
    except Exception:
      self.stop("load_failed")
      raise
    _, _, status, child_s, _, extra = answer
    if status != "OK":
      self.stop("load_failed")
      # kova_egpuretry_1219: the child's kind of the error (egpu_retry, None: no other try) and its text go with the exception
      err = RuntimeError(f"the big model process failed to load: {extra.get('error')}")
      err.kova_retry = extra.get("retry")
      err.kova_why = extra.get("error")
      raise err
    self.log("loaded", pid=self.proc.pid, load_s=round(child_s, 2), rss_mb=extra.get("rss_mb"))
    self.proxy = BigModelProxy(self, extra)
    return self.proxy


class BigModelProxy:
  """The ModelState of the big model as modeld uses it (chestnut True), run in the child."""

  chestnut = True

  def __init__(self, bp: BigProcess, info: dict):
    self.kova_child = bp
    self.vision_input_names = tuple(info["vision_input_names"])
    self.output_slices = info.get("output_slices")
    self.frame_copy_size = bp.fsz
    self.frames = np.ndarray((2, bp.fsz), dtype=np.uint8, buffer=bp.mm, offset=0)
    self.kova_nonfinite = None
    self.kova_gpu = None  # modeld's ChestnutGpuState (SmallFirst.gpu_state): the eGPU metrics asked of the child for its sends
    self.kova_smu = None  # the child's last read {"metrics": {...}, "valid": bool}
    self.kova_rt = False
    self.kova_back: dict | None = None  # kova_prerunrt_1218 4부: what kova_go_back did (once)
    self.kova_frames = 0  # frames run since the hand-over (the first gets FIRST_FRAME_WAIT_S)
    self.last_child_s: float | None = None
    self.last_wait_s: float | None = None
    self.last_answer_s: float | None = None  # from the start of the call (the frame copy) to when the child sent its answer
    self.last_reset_s: float | None = None  # kova_prerunone_1219: the child's own time of its last RESET
    self._probe_zeros: np.ndarray | None = None  # kova_prerunone_1219: the zero frame a probe copies in (made once)
    # kova_egpub1_1224: the pre-runs behind the frame loop - the place asked once (kova_place); the last probe's run queue wait (None: the
    # child's kernel does not count it), its CPU time and its place, from the child's answer
    self.kova_placed = False
    self.last_rq_s: float | None = None
    self.last_cpu_s: float | None = None
    self.last_where: dict | None = None
    # kova_egpu3ga_1224 (small_first.QUIET_FIRST): a hand-over while moving - its first frame's wait (None: FIRST_FRAME_WAIT_S) and the
    # quiet way back small_first gives it, called instead of raising when that first frame is late or fails (then None comes back)
    self.kova_first_wait_s: float | None = None
    self.kova_quiet: Callable | None = None
    self.backup: RemoteBackup | None = None
    # kova_bigtiming_1221: the 1 s timing line of this big model (None: big_timing.ON off) / 1초 단계 시간 줄
    self.kova_timing = big_timing.FrameTiming() if big_timing.ON else None
    # KOVA kova_laneturn_1231 (janpoo 12/30 12:41:01 '2. 승인'): Lane Turn (kovapilot/lateral/lane_turn.py) - the form of the child model's
    # desire inputs from its LOADED answer (None: an answer without them, Lane Turn unsupported on it) and the request to clear the turn
    # places of its desire memory before the next RUN (the child clears, its NaN hold copy too: big_model_worker.Worker.on_run)
    # KOVA kova_laneturn_1231: 자식 모델 의도 입력 꼴(LOADED 답) · 다음 RUN 에 실을 회전 칸 비우기 요청
    self.kova_desire_shapes = info.get("desire_shapes")
    self.kova_turn_clear = False
    # KOVA kova_turnjit_1231 (janpoo 12/31 14:05:31 '1.A'): whether the child warmed its clear of the turn places on the eGPU (its BACKUP
    # answer, kova_remote_backup) - False until then and when it could not: Lane Turn does not run on this model (lane_turn.memory_length)
    # KOVA: 자식이 회전 칸 GPU 비우기를 데웠는지(BACKUP 답) — 아니면 이 모델로 Lane Turn 안 켬
    self.kova_turn_ready = False
    self.kova_turn_prep: dict | None = None  # the child's answer (ready, ms, why, buffers)

  @property
  def kova_pid(self) -> int:
    return self.kova_child.proc.pid

  def run(self, bufs, transforms, inputs, after_enqueue=None):
    """modeld's frame (the stock ModelState.run's way, in the child). kova_egpu3ga_1224: the first frame of a hand-over while moving
    (kova_quiet given) - late, a NaN, an error or the child gone - goes the quiet way back (kova_quiet(why, error, waited, limit) -> None:
    no output this frame) instead of raising into modeld's stock fallback; any later frame raises as before. KOVA: 움직이며 넘긴 첫 장만
    실패를 조용한 되돌림으로(그 장 출력 없음), 둘째 장부터는 지금처럼 오류."""
    quiet, self.kova_quiet = (self.kova_quiet if self.kova_frames == 0 else None), None
    if quiet is None:
      return self._run(bufs, transforms, inputs, after_enqueue)
    limit = FIRST_FRAME_WAIT_S if self.kova_first_wait_s is None else self.kova_first_wait_s
    self.last_wait_s = None
    try:
      return self._run(bufs, transforms, inputs, after_enqueue)
    except Exception as e:
      text = str(e)
      why = "late" if text.startswith("the big model process late") else "nonfinite" if text == "model output not finite" else "error"
      self.kova_nonfinite = None  # nothing for OutputHold: this frame is not raised
      return quiet(why, f"{type(e).__name__}: {text}"[:200], self.last_wait_s, limit)

  def _run(self, bufs, transforms, inputs, after_enqueue=None):
    bp = self.kova_child
    c0 = time.monotonic()  # kova_bigtiming_1221: the steps' marks (clock reads only)
    for i, key in enumerate(self.vision_input_names):
      np.copyto(self.frames[i], np.frombuffer(bufs[key].data, dtype=np.uint8, count=self.frame_copy_size))
    c1 = time.monotonic()
    gpu = self.kova_gpu
    smu = after_enqueue is not None and gpu is not None and bool(getattr(gpu, "big", False)) and \
      (getattr(gpu, "sends", 0) + 1) % SMU_EVERY == 1
    args = {"tf": {k: np.asarray(transforms[k], dtype=np.float32) for k in self.vision_input_names},
            "in": {k: np.array(v) for k, v in inputs.items()}, "smu": smu}
    if self.kova_turn_clear:  # KOVA kova_laneturn_1231: the child clears the turn places before this run / 자식이 이 런 앞에서 비움
      args["kova_turn_clear"] = True
      self.kova_turn_clear = False
    wait = FIRST_FRAME_WAIT_S if self.kova_frames == 0 else FRAME_WAIT_S
    if self.kova_frames == 0 and self.kova_first_wait_s is not None:
      wait = self.kova_first_wait_s  # kova_egpu3ga_1224: a hand-over while moving (small_first.MOVING_FIRST_WAIT_S)
    self.kova_frames += 1
    t0 = time.perf_counter()
    m0 = time.monotonic()
    try:
      _, _, status, child_s, nbytes, extra = bp.call("RUN", args, wait)
    except TimeoutError as e:
      self.last_wait_s = time.perf_counter() - t0
      bp.log("late", pid=bp.proc.pid, frame=self.kova_frames, waited_ms=round(self.last_wait_s * 1e3, 1), limit_ms=wait * 1e3)
      raise RuntimeError(f"the big model process late: {e}") from None
    c3 = time.monotonic()
    self.last_wait_s, self.last_child_s = time.perf_counter() - t0, child_s
    self.last_answer_s = extra["t"] - m0 if "t" in extra else None
    if extra.get("smu") is not None:
      self.kova_smu = extra["smu"]
    if extra.get("save_failed") and self.backup is not None:
      self.backup.save_failed = extra["save_failed"]
    if self.backup is not None and extra.get("saves") is not None:
      self.backup.saves = extra["saves"]
    gpu_s = None
    if after_enqueue is not None and extra.get("enq"):
      g0 = time.monotonic()
      after_enqueue()  # the stock run calls it between the enqueue and the output read: here once the child got there
      gpu_s = time.monotonic() - g0
    if status == "OK":
      out = bp.answer(nbytes)
      if self.kova_timing is not None:  # kova_bigtiming_1221: never raises
        self.kova_timing.run_done(c0, c1, bp.t_sent, bp.t_got, c3, extra, gpu_s, time.monotonic(), child_s, bp.seq)
      return out
    if status == "NONFINITE":
      self.kova_nonfinite = bp.answer(nbytes)
      raise RuntimeError("model output not finite")
    raise RuntimeError(f"big model process: {extra.get('error')}")

  def warmup(self, timeout: float | None = None) -> None:
    """The stock warmup in the child (zeros in, the memory cleared after); the zero frames copied here too, as a frame is.
    timeout (kova_prerunrt_1218: the pre-runs at the hand-over - the rest of the frame loop's budget): the wait for the answer;
    None: LOAD_WAIT_S for the very first, then CALL_WAIT_S."""
    m0 = time.monotonic()
    self.frames[:] = 0
    wait = timeout if timeout is not None else (LOAD_WAIT_S if self.last_child_s is None else CALL_WAIT_S)
    _, _, status, child_s, _, extra = self.kova_child.call("WARMUP", None, wait)
    self.last_child_s = child_s
    self.last_answer_s = extra["t"] - m0 if "t" in extra else None
    if status != "OK":
      raise RuntimeError(f"big model process warmup: {extra.get('error')}")

  def kova_probe(self, timeout: float, measure: bool = False) -> None:
    """kova_prerunone_1219 (janpoo 12/19 12:08:15 'A'): one run of the big model in the child, as carrot's probe (model.run on zeros,
    timed by its caller): the zero frames copied into the shared memory as run() copies a frame, the stock warmup's inputs (eye
    transforms, zeros), the child's PROBE (the stock run only), its answer read back as a frame's. Nothing cleared (kova_reset, after
    the probes). last_child_s: the child's own run; last_answer_s: until its answer went. Raises as a call does (TimeoutError past
    timeout, RuntimeError for the child's error or an empty answer). KOVA: 자식에서 큰 모델 한 번 돌리기만(답까지 받음).
    kova_egpub1_1224: measure (the pre-runs behind the frame loop) asks the child for its run's wait for a CPU, its CPU time and its
    place too (last_rq_s / last_cpu_s / last_where; None when it does not answer them). KOVA: measure 면 자식의 CPU 차례 기다림도."""
    from openpilot.selfdrive.modeld.constants import ModelConstants
    m0 = time.monotonic()
    if self._probe_zeros is None:
      self._probe_zeros = np.zeros(self.frame_copy_size, dtype=np.uint8)
    for i in range(len(self.vision_input_names)):
      np.copyto(self.frames[i], self._probe_zeros)
    dims = {"desire_pulse": ModelConstants.DESIRE_LEN, "traffic_convention": 2, "action_t": 2}  # the stock warmup's inputs
    args = {"tf": {k: np.eye(3, dtype=np.float32) for k in self.vision_input_names},
            "in": {k: np.zeros(n, dtype=np.float32) for k, n in dims.items()}}
    if measure:
      args["sched"] = True  # kova_egpub1_1224
    _, _, status, child_s, nbytes, extra = self.kova_child.call("PROBE", args, timeout)
    self.last_child_s = child_s
    self.last_answer_s = extra["t"] - m0 if "t" in extra else None
    # kova_egpub1_1224: what the child adds to its answer when asked (else none of them)
    self.last_rq_s, self.last_cpu_s, self.last_where = extra.get("rq_s"), extra.get("cpu_s"), extra.get("where")
    if status != "OK":
      raise RuntimeError(f"big model process probe: {extra.get('error')}")
    if not self.kova_child.answer(nbytes):
      raise RuntimeError("big model process probe: no answer")

  def kova_reset(self, timeout: float) -> None:
    """kova_prerunone_1219: once after the probes - the child clears the memory they moved on (RESET: the stock warmup's clearing,
    not its run; big_model_worker.reset_memory). last_reset_s: the child's own time. Raises as a call does.
    KOVA: 가짜 입력 뒤 한 번 — 자식이 기억칸을 0 으로(순정 warmup 의 지우기만)."""
    self.last_reset_s = None
    _, _, status, child_s, _, extra = self.kova_child.call("RESET", None, timeout)
    self.last_reset_s = child_s
    if status != "OK":
      raise RuntimeError(f"big model process reset: {extra.get('error')}")

  def kova_remote_backup(self) -> "RemoteBackup | None":
    """output_hold.StateBackup.build for this proxy: the copy of the memory made in the child; None when it cannot be made
    (a NaN frame then switches to the small model, as before). KOVA kova_turnjit_1231: the same answer says whether the child warmed
    Lane Turn's clear on the eGPU (kova_turn_ready, kova_turn_prep). / 같은 답에 회전 칸 GPU 비우기 준비 여부."""
    _, _, status, _, _, extra = self.kova_child.call("BACKUP", None, LOAD_WAIT_S)
    # KOVA kova_turnjit_1231: Lane Turn's clear on the eGPU, warmed in the same call (ready only when the child says so)
    turn = extra.get("turn_clear") if status == "OK" else None
    self.kova_turn_prep = dict(turn) if isinstance(turn, dict) else None
    self.kova_turn_ready = bool(self.kova_turn_prep and self.kova_turn_prep.get("ready") is True)
    if status != "OK" or extra.get("none"):
      return None
    self.backup = RemoteBackup(self, extra)
    return self.backup

  def kova_go_realtime(self) -> None:
    """The frame core and priority for the child (one way, never waits: the child applies it before the next call)."""
    if self.kova_rt:
      return
    self.kova_rt = True
    try:
      self.kova_child.send("RT", {"core": RUN_CORE, "prio": RUN_PRIO})
    except Exception:
      cloudlog.exception("kova_bigproc: realtime request failed")

  def kova_place(self) -> None:
    """kova_egpub1_1224 (small_first.PRE_RUN_BEHIND): the child's calls to the frame core (RUN_CORE) at SCHED_OTHER for the pre-runs
    behind modeld's frame loop - one way, never waits (the child applies it before the next call, big_model_worker.on_place). Once
    (kova_egpu3ga_1224: once per round - after a kova_go_back it is sent again).
    KOVA: 장 루프 밖 가짜 입력용 자리 요청(7번·SCHED_OTHER, 한 방향·판마다 한 번)."""
    if self.kova_placed:
      return
    self.kova_placed = True
    self.kova_back = None  # kova_egpu3ga_1224: placed again (another round) - a failure then moves it back again
    try:
      self.kova_child.send("PLACE", {"core": RUN_CORE})
    except Exception:
      cloudlog.exception("kova_bigproc: place request failed")

  def kova_go_back(self) -> dict:
    """kova_prerunrt_1218 4부 (the parent's ⑨ B): modeld, the moment it stops waiting for failed pre-runs at the hand-over (slow, the
    budget or an error) and before the child's STOP - the child's main thread back to the loading place: SCHED_OTHER, LOAD_CORES and at
    least LOAD_NICE. That thread is the one the RT request moved (the child's loop runs in its main thread; on_rt changes the calling
    thread, sched_*(0)), and a main thread's id is its process id: the Popen pid. What the child still does then - the rest of a warmup,
    its STOP, its exit - no longer holds modeld's core: SCHED_FIFO never takes the core from a thread of the same priority, so at
    RUN_CORE and RUN_PRIO modeld's frame loop waited for it (the sim: 119 ms of CPU at the child's exit, two modelV2 late, a camera frame
    dropped). Once (later calls: what it did then; kova_egpu3ga_1224: once per kova_place - another round's failure moves it back again);
    a child already ended (reaped): nothing. Never raises: each step's result or the
    name of its error. KOVA: 넘길 때 가짜 입력이 실패하면 끝내기 전에 자식 주 실을 불러오기 자리로(OTHER·0~3번·nice 10 이상) — 7번을 안 뺏게."""
    if self.kova_back is not None:
      return self.kova_back
    t0 = time.perf_counter()
    got: dict = {}
    self.kova_back = got
    self.kova_placed = False  # kova_egpu3ga_1224: another round (small_first.PRE_RUN_AHEAD) places it again
    try:
      bp = self.kova_child
      tid = bp.proc.pid
      got["tid"] = tid
      if bp.exited.is_set():
        got["gone"] = True  # reaped: its pid may be another's by now
        return got
    except Exception as e:
      got["tid_error"] = type(e).__name__
      return got
    try:
      os.sched_setscheduler(tid, os.SCHED_OTHER, os.sched_param(0))  # first: from here modeld's frame loop takes the core back
      got["policy"] = os.sched_getscheduler(tid)
    except Exception as e:
      got["policy_error"] = type(e).__name__
    try:
      os.sched_setaffinity(tid, set(LOAD_CORES))
      got["cores"] = sorted(os.sched_getaffinity(tid))
    except Exception as e:
      got["cores_error"] = type(e).__name__
    try:
      if os.getpriority(os.PRIO_PROCESS, tid) < LOAD_NICE:  # only ever lower (its nice from the load is kept by SCHED_OTHER)
        os.setpriority(os.PRIO_PROCESS, tid, LOAD_NICE)
      got["nice"] = os.getpriority(os.PRIO_PROCESS, tid)
    except Exception as e:
      got["nice_error"] = type(e).__name__
    got["ms"] = round((time.perf_counter() - t0) * 1e3, 3)
    return got


class RemoteBackup:
  """output_hold.StateBackup as OutputHold uses it, its buffers in the child (saved there after each good frame)."""

  def __init__(self, proxy: BigModelProxy, info: dict):
    self.proxy = proxy
    self.names = tuple(info.get("names", ()))
    self.float_names = tuple(info.get("float_names", ()))
    self.nbytes = info.get("nbytes")
    self.saves = 0
    self.save_failed: str | None = None

  def save(self) -> None:
    # done by the child right after each good frame; a failure there comes back with the next answer
    if self.save_failed:
      raise RuntimeError(f"memory backup failed in the big model process: {self.save_failed}")

  def check(self, rollback: bool, t_ms: dict) -> tuple:
    _, _, status, _, _, extra = self.proxy.kova_child.call("CHECK", {"rollback": bool(rollback)}, CALL_WAIT_S)
    t_ms.update(extra.get("t_ms") or {})
    if status != "OK":
      return None, None, None, f"c_count_failed_{extra.get('error_type', 'RemoteError')}"
    return tuple(extra["res"])

  def restore_desire(self) -> None:
    _, _, status, _, _, extra = self.proxy.kova_child.call("RESTORE_DESIRE", None, CALL_WAIT_S)
    if status != "OK":
      raise RuntimeError(f"desire rollback failed in the big model process: {extra.get('error')}")


def install_gpu_send(chestnut_state, get_proxy: Callable) -> None:
  """chestnutGpuState with the big model in the child: where the stock send would read the eGPU metrics (it cannot here: modeld
  does not open the eGPU) it takes the ones the child read for this frame, then the stock send fills and sends the message."""
  stock_send = chestnut_state.send

  def send() -> None:
    proxy = get_proxy()
    if proxy is not None and chestnut_state.big and (chestnut_state.sends + 1) % SMU_EVERY == 1:
      smu, proxy.kova_smu = proxy.kova_smu, None
      if smu is not None and smu.get("valid") and smu.get("metrics"):
        chestnut_state.metrics = dict(smu["metrics"])
        chestnut_state.valid = True
      elif smu is not None and not smu.get("valid"):
        if chestnut_state.valid:
          cloudlog.error("chestnut state read failed (the big model process)")
        chestnut_state.valid = False
        chestnut_state.metrics.clear()
    stock_send()
  chestnut_state.send = send
