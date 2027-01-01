"""KOVA kova_turnjit_1231 (janpoo 2026-12-31 14:05:31 글 1588060514469150861 '1.A'; Sunny #2205, #2213, #2217): Lane Turn's clear of
the turn places of the big (eGPU) model on its device - lateral/lane_turn.py TurnClear / prepare_turn_clear, models/big_model_worker.py
BACKUP and RUN, models/big_model_proc.py BigModelProxy.kova_turn_ready - on the worker CPU with real tinygrad tensors of the stock forms:
two warm calls, then no compile and no host read (patches that fail), places 1 and 2 only, the other places byte for byte, the other
queues untouched, the swapped queue and a fresh one of the same form, the NaN hold copy, the BACKUP order, a warm that fails (Lane Turn
unsupported on that model, nothing cleared through the host), the RUN's clear once before its run and its line, a clear that raises (the
frame's error); the small model byte for byte as before, with its line. The eGPU's time is not measured here: not on a car yet.
KOVA: 큰 모델 회전 칸 GPU 비우기 시험(워커 CPU 실제 tinygrad 텐서) — 데운 뒤 컴파일·호스트 읽기 0, 1·2칸만, 차례·실패·줄, 작은 모델 그대로.
"""
import contextlib
from types import SimpleNamespace
from unittest import mock

import numpy as np
from tinygrad.device import Buffer
from tinygrad.renderer import Compiler
from tinygrad.tensor import Tensor

from openpilot.kovapilot.lateral import lane_turn
from openpilot.kovapilot.lateral.lane_turn import clear_turn_memory, memory_length, prepare_turn_clear, turn_memory
from openpilot.kovapilot.models import big_model_proc as bmp
from openpilot.kovapilot.models import big_model_worker as bmw
from openpilot.kovapilot.models.output_hold import StateBackup
from openpilot.kovapilot.navigation.nav_blinker import LEFT
from openpilot.kovapilot.tests.test_laneturn_state_1231 import Turn

N = 132
OTHERS = [0, 3, 4, 5, 6, 7]


def _q(shape, seed):
  """The stock ModelState's form of a queue and an output: Tensor(numpy, device).realize()."""
  return Tensor(np.random.default_rng(seed).random(shape, dtype=np.float32) + 0.5, device="CPU").realize()


def _write(t, host):
  t._buffer().copy_from(Tensor(np.ascontiguousarray(host, dtype=np.float32).reshape(-1).view(np.uint8), device="NPY")._buffer())


def _turns_on(t):
  host = t.numpy().copy()
  host[..., 1:3] = 1.0
  _write(t, host)
  return host


class Model:
  """The stock ModelState's memory: state_desire_q / state_feat_q input queues (state_pairs), the outputs they swap with at each run
  (ModelState.run: input_queues[name], outputs[next_name] = outputs[next_name], input_queues[name]), prev_desire, chestnut."""

  def __init__(self, chestnut=True, seed=1, backup=True):
    self.chestnut = chestnut
    self.state_pairs = {"state_desire_q": "next_state_desire_q", "state_feat_q": "next_state_feat_q"}
    self.input_queues = {"state_desire_q": _q((N, 1, 8), seed), "state_feat_q": _q((N, 1, 16), seed + 1)}
    self.outputs = {"next_state_desire_q": _q((N, 1, 8), seed + 2), "next_state_feat_q": _q((N, 1, 16), seed + 3)}
    self.prev_desire = np.ones(8, np.float32)
    self.vision_input_names = ("img", "big_img")
    self.runs = []
    if backup:
      self.kova_hold_backup = StateBackup(self)
      self.kova_hold_backup.prev_desire[:] = 1.0

  def swap(self):
    for name, nxt in self.state_pairs.items():
      self.input_queues[name], self.outputs[nxt] = self.outputs[nxt], self.input_queues[name]

  def run(self, bufs, tf, inputs, after_enqueue=None):  # the worker's call; the memory is looked at after it
    self.runs.append(dict(inputs))
    return {"a": np.zeros(4)}


@contextlib.contextmanager
def no_compile_no_host():
  """Every compile (Compiler.compile_cached / compile, compile_linear where tinygrad calls it, lower_and_compile, an export of new work)
  and the host read of a buffer (Buffer.as_memoryview) fail inside."""
  import tinygrad.tensor as tmod
  from tinygrad.codegen import compile as cg
  from tinygrad.engine import jit as jitmod
  boom = mock.Mock(side_effect=AssertionError("compiled or read through the host after the warmup"))
  with contextlib.ExitStack() as stack:
    for target, name in ((Compiler, "compile_cached"), (Compiler, "compile"), (jitmod, "compile_linear"), (cg, "compile_linear"),
                         (tmod, "compile_linear"), (cg, "lower_and_compile"), (Tensor, "export"), (Buffer, "as_memoryview")):
      stack.enter_context(mock.patch.object(target, name, boom))
    yield boom
  assert boom.call_count == 0


def _snap(m):
  return {"in": {k: t.numpy().copy() for k, t in m.input_queues.items()}, "out": {k: t.numpy().copy() for k, t in m.outputs.items()},
          "copy": {k: t.numpy().copy() for k, t in m.kova_hold_backup.backup.items()} if getattr(m, "kova_hold_backup", None) else {}}


def test_after_two_warm_calls_a_clear_compiles_nothing_reads_nothing_and_zeroes_places_1_and_2_only():
  m = Model()
  got = prepare_turn_clear(m)  # at BACKUP: two calls (TinyJit compiles on its first two)
  assert got["ready"] is True and got["why"] is None and got["buffers"] == 2 and got["ms"] >= 0
  assert m.kova_turn_jit.jit.captured is not None and m.kova_turn_jit.jit.cnt == 2
  fresh = _q((N, 1, 8), 9)
  for step in range(4):  # the stock run swaps the queue each frame (the other buffer, then back), then a fresh one of the same form
    if step < 3:
      m.swap()
    else:
      m.input_queues["state_desire_q"] = fresh
    live, copy = m.input_queues["state_desire_q"], m.kova_hold_backup.backup["state_desire_q"]
    want_live, want_copy = _turns_on(live), _turns_on(copy)
    m.prev_desire[:] = m.kova_hold_backup.prev_desire[:] = 1.0
    before = _snap(m)
    with no_compile_no_host():
      assert clear_turn_memory(m) == 2  # the memory and its NaN hold copy
    after = _snap(m)
    for host, want in ((after["in"]["state_desire_q"], want_live), (after["copy"]["state_desire_q"], want_copy)):
      assert not host[..., 1:3].any() and host[..., OTHERS].tobytes() == want[..., OTHERS].tobytes()
    for part in ("in", "out", "copy"):  # everything else byte for byte: the other buffer, state_feat_q and its copy
      for name, host in before[part].items():
        if not (part in ("in", "copy") and name == "state_desire_q"):
          assert host.tobytes() == after[part][name].tobytes(), (step, part, name)
    assert m.prev_desire[1:3].tolist() == [0, 0] and m.prev_desire[OTHERS].tolist() == [1.0] * 6
    assert m.kova_hold_backup.prev_desire[1:3].tolist() == [0, 0]
  assert m.kova_turn_jit.jit.cnt == 6  # four clears through the captured jit


def test_the_pick_is_the_one_of_the_host_clear_and_a_model_without_a_copy_warms_one_buffer():
  m = Model(backup=False)
  assert turn_memory(m) == [m.input_queues["state_desire_q"]]
  assert prepare_turn_clear(m) == {"ready": True, "ms": m.kova_turn_jit.ms, "why": None, "buffers": 1}
  live = m.input_queues["state_desire_q"]
  want = _turns_on(live)
  with no_compile_no_host():
    assert clear_turn_memory(m) == 1
  host = live.numpy()
  assert not host[..., 1:3].any() and host[..., OTHERS].tobytes() == want[..., OTHERS].tobytes()
  odd = Model(backup=False)
  odd.input_queues = {"state_desire_q": _q((N, 1, 7), 3), "state_feat_q": _q((N, 1, 16), 4)}  # another form: nothing to warm
  assert turn_memory(odd) == [] and prepare_turn_clear(odd)["why"] == "no_desire_memory" and odd.kova_turn_jit.ready is False


def test_a_warm_that_fails_clears_nothing_never_through_the_host_and_lane_turn_does_not_run_on_that_model(monkeypatch):
  def broken(tensors):
    raise RuntimeError("no target for AMD")
  monkeypatch.setattr(lane_turn, "_clear_turn_places", broken)
  m = Model()
  got = prepare_turn_clear(m)
  assert got["ready"] is False and got["why"] == "RuntimeError: no target for AMD" and got["buffers"] == 0
  _turns_on(m.input_queues["state_desire_q"])
  before = _snap(m)
  monkeypatch.setattr(lane_turn, "zero_turn_places", mock.Mock(side_effect=AssertionError("the host path")))
  with no_compile_no_host():
    assert clear_turn_memory(m) == 0
  assert _snap(m)["in"]["state_desire_q"].tobytes() == before["in"]["state_desire_q"].tobytes() and m.prev_desire[1] == 1.0
  here = Model()  # a big model built in modeld itself (no child, no device clear): never through the host, unsupported
  assert memory_length(here) is None and clear_turn_memory(here) == 0


def _proxy(ready=None, answer=None):
  proxy = object.__new__(bmp.BigModelProxy)
  proxy.kova_desire_shapes = {"desire": [1, 8], "state_desire_q": [N, 1, 8]}
  proxy.kova_turn_clear, proxy.kova_turn_ready, proxy.kova_turn_prep, proxy.backup = False, False, None, None
  if answer is not None:
    proxy.kova_child = SimpleNamespace(call=lambda op, a, timeout: ("BACKUP", 1, answer[0], 0.1, 0, answer[1]))
  if ready is not None:
    proxy.kova_turn_ready = ready
  return proxy


def test_the_backup_answer_says_whether_lane_turn_may_run_on_the_big_model():
  turn = {"ready": True, "ms": 3.0, "why": None, "buffers": 2}
  for status, extra, ready in (("OK", {"none": True, "turn_clear": turn}, True), ("OK", {"names": [], "float_names": [], "turn_clear": turn}, True),
                               ("OK", {"none": True, "turn_clear": {**turn, "ready": False, "why": "not_captured"}}, False),
                               ("OK", {"none": True}, False), ("ERROR", {"error": "x", "turn_clear": turn}, False)):
    proxy = _proxy(answer=(status, extra))
    got = StateBackup.build(proxy)  # kova_remote_backup's call
    assert (got is None) == (status != "OK" or bool(extra.get("none")))
    assert proxy.kova_turn_ready is ready and (memory_length(proxy) == N) is ready
  assert memory_length(_proxy()) is None  # before its BACKUP answer
  for ready in (False, True):  # Lane Turn on the proxy's attributes as they stand after its BACKUP answer (no run here)
    proxy = _proxy(ready=ready)
    seen = SimpleNamespace(chestnut=proxy.chestnut, kova_turn_clear=False, kova_desire_shapes=proxy.kova_desire_shapes,
                           kova_turn_ready=proxy.kova_turn_ready)
    w = Turn(model=seen)
    w.cs.leftBlinker = True
    assert (w.step(3) == LEFT) is ready and (w.lt.repulse == N - 2 if ready else w.lt.repulse is None)


def _worker(m):
  w = object.__new__(bmw.Worker)
  w.model, w.timing, w.backup, w.saves, w.save_failed = m, None, None, 0, None
  w.frames, w.frames_run, w.late, w.exec_max, w.late_t = np.zeros((2, 16), np.uint8), 0, 0, 0.0, None
  w.replies = []
  w.reply = lambda op, seq, status, child_s=0., nbytes=0, extra=None: w.replies.append((op, seq, status, dict(extra or {}))) or 0.0
  w.put_answer = lambda obj: 1
  return w


def test_backup_builds_the_copy_then_warms_twice_then_closes_the_pool_and_answers(monkeypatch):
  m, ev, lines = Model(backup=False), [], []
  real_build, real_body = StateBackup.build, lane_turn._clear_turn_places
  monkeypatch.setattr(StateBackup, "build", staticmethod(lambda model: ev.append("build") or real_build(model)))
  monkeypatch.setattr(lane_turn, "_clear_turn_places", lambda ts: ev.append("warm") or real_body(ts))
  monkeypatch.setattr(bmw, "close_compile_pool", lambda: ev.append("pool") or {"pool_workers": 0, "pool_pids": [], "pool_closed": 0,
                                                                              "pool_ms": 0.0, "pool_why": None, "parallel_was": 4})
  monkeypatch.setattr(bmw, "_log", lambda phase, **f: ev.append("line:" + phase) or lines.append((phase, f)))
  w = _worker(m)
  w.on_call("BACKUP", 1, None)
  assert ev == ["build", "warm", "warm", "pool", "line:backup"]  # the copy, the two warm calls (TinyJit runs its body), the pool
  op, seq, status, extra = w.replies[-1]
  assert (op, seq, status) == ("BACKUP", 1, "OK") and extra["turn_clear"]["ready"] is True and extra["turn_clear"]["buffers"] == 2
  line = lines[-1][1]
  assert line["turn_ready"] is True and line["turn_buffers"] == 2 and line["turn_why"] is None and line["turn_ms"] >= 0
  assert m.kova_hold_backup is w.backup and m.kova_turn_jit.ready


def test_the_run_that_asks_clears_once_before_its_run_and_writes_its_line(monkeypatch):
  m, lines = Model(), []
  prepare_turn_clear(m)
  monkeypatch.setattr(bmw, "_log", lambda phase, **f: lines.append((phase, f)))
  monkeypatch.setattr(lane_turn, "zero_turn_places", mock.Mock(side_effect=AssertionError("the host path")))
  w = _worker(m)
  seen = []
  m.run = lambda bufs, tf, inputs, after_enqueue=None: seen.append(m.kova_turn_jit.jit.cnt) or {"a": np.zeros(4)}
  _turns_on(m.input_queues["state_desire_q"])
  with no_compile_no_host():
    w.on_run(7, {"tf": {}, "in": {}, "kova_turn_clear": True})
    w.on_run(8, {"tf": {}, "in": {}})
  assert seen == [3, 3]  # cleared once (the jit's third call), before the first run; the second run clears nothing
  assert not m.input_queues["state_desire_q"].numpy()[..., 1:3].any()
  assert [r[:3] for r in w.replies] == [("RUN", 7, "OK"), ("RUN", 8, "OK")]
  turn = [f for phase, f in lines if phase == "turn_clear"]
  assert len(turn) == 1 and turn[0]["seq"] == 7 and turn[0]["buffers"] == 2 and turn[0]["ready"] is True
  assert turn[0]["skipped"] is False and 0 <= turn[0]["ms"] < 1000 and "why" not in turn[0]
  m.kova_turn_jit.ready, m.kova_turn_jit.why = False, "not_captured"  # not prepared: nothing cleared, the line says so
  host = _turns_on(m.input_queues["state_desire_q"])
  w.on_run(9, {"tf": {}, "in": {}, "kova_turn_clear": True})
  assert m.input_queues["state_desire_q"].numpy().tobytes() == host.tobytes() and w.replies[-1][2] == "OK"
  assert lines[-1][1] == {"seq": 9, "buffers": 0, "ms": lines[-1][1]["ms"], "ready": False, "skipped": True, "why": "not_captured"}


def test_a_clear_that_raises_is_that_frames_error(monkeypatch):
  m, lines = Model(), []
  prepare_turn_clear(m)  # warmed with the memory and its copy
  m.kova_hold_backup = None  # a pick of another form at the clear: the jit raises (its args do not match)
  monkeypatch.setattr(bmw, "_log", lambda phase, **f: lines.append((phase, f)))
  w = _worker(m)
  w.on_run(4, {"tf": {}, "in": {}, "kova_turn_clear": True})
  op, seq, status, extra = w.replies[-1]
  assert (op, seq, status) == ("RUN", 4, "ERROR") and "JitError" in extra["error"] and m.runs == []
  turn = [f for phase, f in lines if phase == "turn_clear"][-1]
  assert turn["ready"] is True and "buffers" not in turn and "JitError" in turn["why"] and turn["ms"] >= 0


def test_the_small_model_is_cleared_through_its_host_mapping_as_before_with_its_line(monkeypatch):
  m, events = Model(chestnut=False, seed=5), []
  monkeypatch.setattr(lane_turn, "cloudlog", SimpleNamespace(event=lambda event, **f: events.append((event, f))))
  live = {k: t.numpy().copy() for k, t in m.input_queues.items()}
  copy = {k: t.numpy().copy() for k, t in m.kova_hold_backup.backup.items()}
  live["state_desire_q"][..., 1:3] = 0  # the 12/31 host clear: places 1 and 2 of the memory and of the copy, nothing else
  copy["state_desire_q"][..., 1:3] = 0
  assert clear_turn_memory(m) == 2 and not hasattr(m, "kova_turn_jit")
  for name in ("state_desire_q", "state_feat_q"):
    assert m.input_queues[name].numpy().tobytes() == live[name].tobytes()
    assert m.kova_hold_backup.backup[name].numpy().tobytes() == copy[name].tobytes()
  assert m.prev_desire[1:3].tolist() == [0, 0] and m.kova_hold_backup.prev_desire[1:3].tolist() == [0, 0]
  assert events[-1][0] == "kova_laneturn" and events[-1][1]["phase"] == "turn_clear" and events[-1][1]["model"] == "small"
  assert events[-1][1]["buffers"] == 2 and events[-1][1]["ms"] >= 0 and events[-1][1]["error"] is True
