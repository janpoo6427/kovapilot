"""KOVA kova_bigtiming_1221: one line a second (FRAMES big model frames) with the time of each step of a big (eGPU) model frame - in
modeld (the parent) and in the big model's child process - so a drive's qlog shows where the 44 ms of a frame go.

janpoo 12/21 20:36:39 (글 1584535067076853811) 'A 로 해보자' (the parent's 20:31 plan, ① A: the steps' times in the child and in the
parent each second, the car as it is). Only clock reads: no output, message, decision, priority, core, shared memory or answer room
changes, no new wait for the GPU (each mark is a clock read right before or after a call the frame makes anyway).
- the child (big_model_worker.Worker.on_run around the stock ModelState.run; ChildTiming): copy (the run's start to copy_inputs: its
  frames from the shared memory into the upload buffer, the small inputs), upload (copy_inputs: the USB upload), enq (run_warp and
  run_model: queued on the eGPU), err (the eGPU's error word read), smu (after_enqueue: the eGPU metrics read, every 100th send),
  out (copy_outputs and its .numpy(): the wait for the end and the read back, to the slice), parse (the outputs sliced and parsed),
  answer (pickled into the answer room) - with the answer ('tm'); after the answer went, with the next answer ('tp', the frame
  before): reply (the answer pickled and sent), save_from / save_to (the memory save's start / end, counted from when the answer
  went: the answer's own time 't'), after (all the child did after its answer, to its next wait);
- the parent (big_model_proc.BigModelProxy.run; FrameTiming.run_done): copy (the camera VisionBufs into the shared memory), send
  (the request made and sent), wait (to the answer read), wake (the parent read the answer - the child sent it: the same
  CLOCK_MONOTONIC in both), unpack (the answer read back), gpu (modeld's chestnutGpuState send, when called), proxy (the whole run),
  child (the child's own run, as the answer says);
- modeld's frame loop (two KOVA lines in modeld.py; FrameTiming.loop_end): cam (the camera frames waited for), pre (sm, desire, the
  hand-over pick, the inputs), exec (modelExecutionTime as modelV2 sends it), hold (OutputHold around the run: exec - proxy), post
  (the messages filled, our lane parts, the sends), lap (from one frame's sends to the next's) with the laps over LAP_LATE_S
  (lap_over) and the camera frames skipped (drops);
- wake_in_after: per frame, the part of the parent's wake (past the child's own send, c_reply) that lies in the child's work after
  its answer (c_after): near c_after when that work held the parent (the same core 7 at the same FIFO 54: the parent runs only once
  the child waits), near 0 when the parent woke at once.
Each step [mean ms, max ms, frames] (2 decimals). A timing that raises is counted (errors) and the frame goes on as it would.
The line: cloudlog 'kova_bigtiming' phase 'frames' side 'modeld' through log_lines.write (error=True: logmessaged keeps it in the
qlog too, errorLogMessage; never raising). line_ms: the line before's own time (made and written, after that frame's sends).
ON (here, the one switch, on): off, the child gets --timing 0 and nothing is measured or written.
KOVA: 큰 모델 한 장을 단계별로 재는 1초(20장) 요약 줄 — 자식(USB 올리기·걸기·끝 기다림+받기·풀기·답·답 뒤 저장)·부모(베끼기·보내기·
기다림·깨어남 늦음·풀기)·modeld 루프(카메라·앞 일·뒤 일·바퀴). 재기만 — 출력·메시지·판단·우선순위·코어·공유 메모리 꼴 바뀜 0,
GPU 기다림 새로 0. 기록 코드가 예외를 내도 장은 그대로(셈만). 끄기 = 이 파일 ON 하나.
"""
import time

from openpilot.common.swaglog import cloudlog
from openpilot.kovapilot.models import log_lines

ON = True  # the one switch (no KovaParams key): off, nothing measured or written / 끄기 = False
FRAMES = 20  # one line per this many big model frames (1 s at 20 Hz)
LAP_LATE_S = 0.050  # a loop longer than this (one frame at 20 Hz) is counted (lap_over)
EVENT, PHASE = "kova_bigtiming", "frames"
CHILD_STEPS = ("copy", "upload", "enq", "err", "smu", "out", "parse", "answer")  # an answer's 'tm', in this order
CHILD_AFTER = ("reply", "save_from", "save_to", "after")  # an answer's 'tp' (the frame before), in this order
# the model's calls the child times (name, mark before, mark after) - the stock ModelState.run calls each once a frame
WRAPPED = (("copy_inputs", "ci0", "ci1"), ("run_warp", "w0", "w1"), ("run_model", "m0", "m1"), ("copy_outputs", "co0", "co1"),
           ("slice_outputs", "s0", "s1"))

_now = time.monotonic  # CLOCK_MONOTONIC: the child's answer time 't' is on the same clock


def _line(fields: dict) -> None:
  log_lines.write(cloudlog, EVENT, PHASE, fields, side="modeld", error=True)


def _d(marks: dict, a: str, b: str) -> float | None:
  if a in marks and b in marks:
    v = marks[b] - marks[a]
    return v if v >= 0. else None
  return None


class Stats:
  """[sum ms, max ms, frames] per step."""
  __slots__ = ("s",)

  def __init__(self):
    self.s: dict = {}

  def add(self, name: str, seconds) -> None:
    if seconds is None or not seconds >= 0.:  # None, NaN or below 0: not a time
      return
    ms = seconds * 1e3
    v = self.s.get(name)
    if v is None:
      self.s[name] = [ms, ms, 1]
    else:
      v[0] += ms
      v[2] += 1
      if ms > v[1]:
        v[1] = ms

  def fields(self) -> dict:
    return {k: [round(v[0] / v[2], 2), round(v[1], 2), v[2]] for k, v in self.s.items()}


# ---- the child ---------------------------------------------------------------------------------------------------------------------
class _Timed:
  """One of the model's calls with a clock read right before and after it into the marks; the call itself, its arguments, its result
  and its exception as they are; any other attribute is the call's own (e.g. a CapturedJit's captured)."""
  __slots__ = ("kova_a", "kova_b", "kova_fn", "kova_marks")

  def __init__(self, fn, marks: dict, a: str, b: str):
    self.kova_fn, self.kova_marks, self.kova_a, self.kova_b = fn, marks, a, b

  def __call__(self, *args, **kwargs):
    try:
      self.kova_marks[self.kova_a] = _now()
    except Exception:  # a mark that fails is left out: the call goes on as it would
      pass
    try:
      return self.kova_fn(*args, **kwargs)
    finally:
      try:
        self.kova_marks[self.kova_b] = _now()
      except Exception:
        pass

  def __getattr__(self, name):
    if name.startswith("kova_"):
      raise AttributeError(name)
    return getattr(self.kova_fn, name)


class ChildTiming:
  """The child's marks of a RUN (big_model_worker.Worker.on_run): its steps go with its answer ('tm'), its work after the answer with
  the next answer ('tp'). Each method never raises (a failure is counted in errors)."""

  def __init__(self, model):
    self.marks: dict = {}
    self.wrapped: list[str] = []
    self.prev: tuple | None = None  # the 'tp' of the next answer
    self.errors = 0
    for name, a, b in WRAPPED:
      try:
        fn = getattr(model, name, None)
        if fn is None or isinstance(fn, _Timed):
          continue
        setattr(model, name, _Timed(fn, self.marks, a, b))
        self.wrapped.append(name)
      except Exception:
        self.errors += 1

  @classmethod
  def attach(cls, model, on: bool) -> "ChildTiming | None":
    """The marks for this model (its calls wrapped); None when off or when they cannot be made (the frames go on untimed)."""
    if not on:
      return None
    try:
      return cls(model)
    except Exception:
      return None

  def begin(self) -> None:
    try:
      self.marks.clear()
      self.marks["t0"] = _now()
    except Exception:
      self.errors += 1

  def mark(self, key: str) -> None:
    try:
      self.marks[key] = _now()
    except Exception:
      self.errors += 1

  def steps(self) -> tuple:
    m = self.marks
    return (_d(m, "t0", "ci0"), _d(m, "ci0", "ci1"), _d(m, "w0", "m1"), _d(m, "m1", "e0"), _d(m, "e0", "e1"), _d(m, "co0", "s0"),
            _d(m, "s0", "r1"), _d(m, "r1", "a1"))

  def take(self, extra: dict) -> None:
    """This frame's steps and the frame before's work after its answer into the answer (extra 'tm', 'tp')."""
    try:
      extra["tm"], extra["tp"], self.prev = self.steps(), self.prev, None
    except Exception:
      self.errors += 1

  def sent(self, t_answer) -> None:
    """Right after the answer went: t_answer is its own time ('t')."""
    try:
      self.marks["sent"] = float(t_answer)
      self.marks["sent1"] = _now()
    except Exception:
      self.errors += 1

  def end(self) -> None:
    """The end of the RUN (its next wait follows): the work after the answer, for the next answer."""
    try:
      m = self.marks
      m["end"] = _now()
      self.prev = (_d(m, "sent", "sent1"), _d(m, "sent", "v0"), _d(m, "sent", "v1"), _d(m, "sent1", "end"))
    except Exception:
      self.errors += 1


# ---- the parent --------------------------------------------------------------------------------------------------------------------
class FrameTiming:
  """modeld's side: run_done (BigModelProxy.run, a good frame), loop_end (modeld's loop end through SmallFirst.timing) - one line each
  FRAMES frames. Never raises (a failure is counted in errors)."""

  def __init__(self, line=None, clock=time.perf_counter):
    self.line = line if line is not None else _line
    self.clock = clock  # modeld's mt1/mt2 clock (time.perf_counter)
    self.stats = Stats()
    self.run: tuple | None = None  # this frame's record from run_done, taken by loop_end
    self.prev_end: float | None = None  # the loop end before (clock)
    self.prev_fid: int | None = None
    self.prev_wake: float | None = None  # the frame before's wake (pairs with the next answer's 'tp': that frame's work after it)
    self.line_ms: float | None = None
    self.errors = 0  # timing failures since the start (never reset: a later line still shows them)
    self._reset()

  def _reset(self) -> None:
    self.stats = Stats()
    self.n = self.skipped = self.over = self.drops = 0
    self.seq: list = [None, None]
    self.fid: list = [None, None]

  def run_done(self, c0, c1, t_sent, t_got, c3, extra, gpu_s, end, child_s, seq) -> None:
    """BigModelProxy.run, a good frame: its marks (time.monotonic) and the answer's extra (its 't', 'tm', 'tp')."""
    try:
      wake = t_got - extra["t"]
      self.run = (c1 - c0, t_sent - c1, t_got - t_sent, (c3 - t_got) + (end - c3 - (gpu_s or 0.)), wake, gpu_s, end - c0, child_s, seq,
                  extra.get("tm"), extra.get("tp"))
    except Exception:
      self.run = None
      self.errors += 1

  def loop_end(self, t_cam, mt1, mt2, frame_id) -> None:
    """modeld's loop end (after its sends), a frame of the big model in its child: the loop's steps; the line each FRAMES frames."""
    now = self.clock()
    try:
      st, r = self.stats, self.run
      self.run = None
      st.add("exec", mt2 - mt1)
      if t_cam is not None:
        st.add("pre", mt1 - t_cam)
      st.add("post", now - mt2)
      if self.prev_end is not None:
        if t_cam is not None:
          st.add("cam", t_cam - self.prev_end)
        lap = now - self.prev_end
        st.add("lap", lap)
        self.over += lap > LAP_LATE_S
      if frame_id is not None and self.prev_fid is not None and frame_id > self.prev_fid + 1:
        self.drops += int(frame_id - self.prev_fid - 1)
      self.prev_end, self.prev_fid = now, frame_id
      if frame_id is not None:
        self.fid = [frame_id if self.fid[0] is None else self.fid[0], frame_id]
      if r is None:
        self.skipped += 1  # no good answer this frame (a held NaN frame): the loop's steps only
        self.prev_wake = None
      else:
        copy, send, wait, unpack, wake, gpu, proxy, child, seq, tm, tp = r
        for name, v in (("copy", copy), ("send", send), ("wait", wait), ("wake", wake), ("unpack", unpack), ("gpu", gpu),
                        ("proxy", proxy), ("child", child), ("hold", (mt2 - mt1) - proxy)):
          st.add(name, v)
        if tm:
          for name, v in zip(CHILD_STEPS, tm, strict=False):
            st.add("c_" + name, v)
        if tp:
          for name, v in zip(CHILD_AFTER, tp, strict=False):
            st.add("c_" + name, v)
          reply, after = tp[0], tp[3]
          if self.prev_wake is not None and reply is not None and after is not None:
            st.add("wake_in_after", max(0., min(self.prev_wake - reply, after)))
        self.prev_wake = wake
        self.seq = [seq if self.seq[0] is None else self.seq[0], seq]
      self.n += 1
      if self.n >= FRAMES:
        self._emit()
    except Exception:
      self.errors += 1

  def _emit(self) -> None:
    t0 = self.clock()
    fields = {"n": self.n, "seq": self.seq, "frame": self.fid, **self.stats.fields(), "lap_over": self.over, "drops": self.drops,
              "skipped": self.skipped, "errors": self.errors, "line_ms": self.line_ms}
    self._reset()
    try:
      self.line(fields)
    finally:
      self.line_ms = round((self.clock() - t0) * 1e3, 3)
