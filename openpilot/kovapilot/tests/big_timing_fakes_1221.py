"""KOVA kova_bigtiming_1221: a big model the child process builds by name in the timing tests (test_big_timing_1221.py), and the
same-core run those tests start in a process of its own. Not a test file.
FakeStaged: big_model_fakes_1217.FakeBig (its answers, the same bytes) whose run() makes the stock ModelState.run's calls in their
order - copy_inputs, run_warp, run_model, after_enqueue, copy_outputs, slice_outputs - each busy (CPU, not a sleep) for its
KOVA_FAKESTAGED_<COPY|UPLOAD|WARP|MODEL|OUT|PARSE>_MS; kova_remote_backup(): a memory backup whose save is busy KOVA_FAKESTAGED_SAVE_MS
(the child's work after its answer).
`python -m openpilot.kovapilot.tests.big_timing_fakes_1221 same|apart <frames> <save_ms> <pidfile>`: the parent here, a real child
with FakeStaged; 'same': both on one core and this process SCHED_IDLE - it cannot take the core from the child, as two SCHED_FIFO 54
threads on core 7 cannot (no realtime in the test container); 'apart': two cores. Prints the timing lines (JSON).
KOVA: 시간 시험용 가짜 큰 모델(순정 run 의 부름 차례 그대로, 단계마다 바쁜 시간) · 같은 코어/다른 코어 흉내(이 프로세스 SCHED_IDLE).
"""
import json
import os
import sys
import time
from types import SimpleNamespace

import numpy as np

from openpilot.kovapilot.tests.big_model_fakes_1217 import FakeBig, _env_f

SPEC = "openpilot.kovapilot.tests.big_timing_fakes_1221:FakeStaged"
STEPS = ("COPY", "UPLOAD", "WARP", "MODEL", "OUT", "PARSE", "SAVE")


def busy(ms: float) -> None:
  if ms > 0:
    end = time.perf_counter() + ms / 1e3
    while time.perf_counter() < end:
      pass


class Jit:
  """A call with an attribute of its own (as a CapturedJit's captured)."""

  def __init__(self, ms: float):
    self.ms, self.captured = ms, SimpleNamespace(_linear="kept")

  def __call__(self, *args, **kwargs):
    busy(self.ms)


class FakeSave:
  """output_hold.StateBackup's shape for the child (BACKUP): its save busy for ms."""
  names = float_names = ("features",)
  nbytes = 1024

  def __init__(self, ms: float):
    self.ms, self.saves = ms, 0

  def save(self):
    busy(self.ms)
    self.saves += 1

  def check(self, rollback, t_ms):
    return {"features": 0}, {"features": 0}, ({"features": 0} if rollback else None), None

  def restore_desire(self):
    pass


class FakeStaged(FakeBig):
  def __init__(self, cam_w, cam_h, chestnut):
    super().__init__(cam_w, cam_h, chestnut)
    self.ms = {k: _env_f(f"KOVA_FAKESTAGED_{k}_MS") for k in STEPS}
    self.copy_inputs = lambda: busy(self.ms["UPLOAD"])
    self.run_warp = Jit(self.ms["WARP"])
    self.run_model = Jit(self.ms["MODEL"])
    self.copy_outputs = lambda: busy(self.ms["OUT"])

  def slice_outputs(self, out, slices):
    busy(self.ms["PARSE"])
    return out

  def kova_remote_backup(self):
    return FakeSave(self.ms["SAVE"])

  def run(self, bufs, transforms, inputs, after_enqueue=None):
    busy(self.ms["COPY"])
    self.copy_inputs()
    self.run_warp(input_frame=None, M_inv=None)
    self.run_model(output_buffers=None)

    def enqueued():  # the stock order: after_enqueue, then the output read
      if after_enqueue is not None:
        after_enqueue()
      self.copy_outputs()
    out = FakeBig.run(self, bufs, transforms, inputs, enqueued)
    return self.slice_outputs(out, self.output_slices)


def frame(i: int, fsz: int):
  rng = np.random.default_rng(1221 + i)
  frames = {k: SimpleNamespace(data=rng.integers(0, 256, fsz, dtype=np.uint8)) for k in ("img", "big_img")}
  tf = {"img": np.eye(3, dtype=np.float32) * (1 + i), "big_img": np.eye(3, dtype=np.float32) * (2 + i)}
  desire = np.zeros(8, dtype=np.float32)
  if i % 7 == 3:
    desire[1 + i % 5] = 1
  inputs = {"desire_pulse": desire, "traffic_convention": np.array([1., 0.]), "action_t": np.array([0.3, 0.6], dtype=np.float32)}
  return frames, tf, inputs


def main(argv) -> int:
  from openpilot.kovapilot.models import big_model_proc as bmp
  mode, n, save_ms, pidfile = argv[0], int(argv[1]), float(argv[2]), argv[3]
  bmp.FRAME_WAIT_S = bmp.FIRST_FRAME_WAIT_S = 10.  # this process may wait for the core (SCHED_IDLE): no 'late' here
  bmp.LOAD_NICE = 0  # the child at this process's nice (not +10): SCHED_IDLE here then gets next to nothing of its core while it works
  cores = sorted(os.sched_getaffinity(0))
  child_core, my_core = cores[-1], (cores[-1] if mode == "same" else cores[-2])
  bp = bmp.BigProcess(SPEC, 1344, 760, pidfile=pidfile, log=lambda *a, **k: None,
                      extra_env={"KOVA_FAKESTAGED_SAVE_MS": str(save_ms), "KOVA_FAKESTAGED_MODEL_MS": "1"})
  bp.start()
  lines: list = []
  try:
    proxy = bp.wait_loaded(30)
    proxy.kova_remote_backup()  # the child's memory save (busy save_ms) after each good frame
    os.sched_setaffinity(bp.proc.pid, {child_core})  # the child's main thread (its pid): where its calls run
    os.sched_setaffinity(0, {my_core})
    if mode == "same":
      os.sched_setscheduler(0, os.SCHED_IDLE, os.sched_param(0))
    proxy.kova_timing.line = lines.append
    pre = [frame(i, bp.fsz) for i in range(4)]
    for i in range(n):
      frames, tf, inputs = pre[i % 4]
      inputs = {k: v.copy() for k, v in inputs.items()}
      t_cam = time.perf_counter()
      mt1 = time.perf_counter()
      proxy.run(frames, tf, inputs)
      mt2 = time.perf_counter()
      proxy.kova_timing.loop_end(t_cam, mt1, mt2, i)
  finally:
    bp.stop("test")
    bp.exited.wait(5)
  print(json.dumps({"mode": mode, "lines": lines, "child_core": child_core, "my_core": my_core, "policy": os.sched_getscheduler(0)}))
  return 0


if __name__ == "__main__":
  sys.exit(main(sys.argv[1:]))
