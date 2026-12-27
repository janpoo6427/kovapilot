"""KOVA kova_prerunone_1219: the pre-runs at the hand-over are one run of the big model each (janpoo 12/19 12:08:15 'A').

The car 12/19 11:25:46 (ca5e96d7e, janpoo's comma, the switch on; swaglog 0000093137:178-179): the big model loaded in 21.8 s, its
pre-runs at the hand-over took 93.0, 89.5, 90.5 ms (the child's own 89.4, 89.1, 90.1) at modeld's place - pre_run_slow, as in every
start since 12/18 18:04 that loaded it. Each pre-run was the stock ModelState.warmup: a run and then the memory cleared (each recurrent
state assign(0).realize()), judged against PRE_RUN_MAX_S - one frame (a frame of the big model ran 41.6 ms on 12/17 07:31). carrot's
probe (egpu_recovery prepare_candidate) times only model.run on zeros, five times, the last three each within 50 ms, then clears once.
Now (small_first.PRE_RUN_PROBE): five PROBE calls (the child runs the stock run once and its answer comes back), judged on the round
trip modeld waited for (PRE_RUN_PROBE_TIMING, carrot times model.run from its caller), then one RESET (the warmup's clearing) outside
the judgement within the same PRE_RUN_BUDGET_S; a clearing that fails or does not fit keeps the big model out.
A fake clock and timer with a fake child (no process, no sleep) and the real cloudlog with a catching handler (kova_logfix_1218's way):
1 a 40 ms run and a 50 / 80 ms clearing pass (the clearing not judged); 2 a 60 ms run is pre_run_slow, a 55 ms round trip too (the
child's 45 ms; one constant judges the child's instead); 3 two slow runs first, three fast: passed; 4 a clearing that raises, gives no
answer or finds no time left: the big model kept out; 5 a probe with no answer, a NaN or one that hangs: failed; 6 the line's split
times, no field of a fixed name; 7 off (PRE_RUN_PROBE False): the warmup as 7987dcc9f - the car's 11:26 numbers fail there, pass here;
then real child processes (FakeBig noting each call): 8 five runs at modeld's place, the memory cleared once before the first real
frame, no warmup at the hand-over; 9 the child's PROBE is only a run (no frame counted, no memory save); 10 reset_memory is the stock
warmup's clearing (read from modeld.py); 11 a real child's NaN probe and a probe that hangs.
KOVA: 넘길 때 가짜 입력 = 한 번 돌리기만 — 1 40 ms + 지우기 50·80 ms 통과(지우기 판정 밖) · 2 60 ms 느림·왕복 55 ms 느림 · 3 앞 2번 느림 통과 ·
4 지우기 예외·답 없음·시간 없음 = 안 넘김 · 5 PROBE 답 없음·NaN·멈춤 = 실패 · 6 나눈 시간 줄 · 7 끔 = warmup(차 11:26 숫자 실패) ·
8 진짜 자식(7번 자리 5번 run, 첫 장 전 지우기 한 번) · 9 PROBE 는 run 만 · 10 지우기 = 순정 warmup 뒤 세 줄 · 11 진짜 자식 NaN·멈춤.
"""
import ast
import json
import os
import pickle
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.common.swaglog import cloudlog
from openpilot.kovapilot.models import big_model_proc as bmp
from openpilot.kovapilot.models import big_model_worker as bmw
from openpilot.kovapilot.models import log_lines
from openpilot.kovapilot.models import small_first as sf
from openpilot.kovapilot.tests import big_model_fakes_1217 as fakes
from openpilot.kovapilot.tests import test_prerun_handover_1218 as tph

W, H = 1344, 760  # the comma mici cameras
NOTES = "openpilot.kovapilot.tests.test_prerun_one_1219:Notes"
HANG = tph.HANG
SPLIT = {"call", "judged", "ms", "child_ms", "answer_ms", "reset_ms", "reset_rt_ms", "reset_error", "waited_ms", "budget_ms", "stop",
         "at", "handover_reason", "ok", "run_error", "max_ms", "checked"}


@pytest.fixture
def catch():
  h = tph.Catch()
  cloudlog.addHandler(h)
  try:
    yield h
  finally:
    cloudlog.removeHandler(h)


class _ProbeChild:
  """The child's proxy as SmallFirst sees it, no process, on the fake timer: kova_probe(timeout) takes the next scripted (wall s,
  child s) - longer than its timeout (or HANG) raises TimeoutError at the timeout, as BigProcess.wait; an Exception is raised -;
  kova_reset(timeout) the same with its own step; warmup(timeout) (7987dcc9f's pre-run) takes 'warm' (wall s, child s)."""
  chestnut = True

  def __init__(self, timer, probes, reset=(0.010, 0.009), warm=(0.093, 0.0894)):
    self.kova_child = SimpleNamespace()
    self.timer, self.probes, self.reset, self.warm = timer, list(probes), reset, warm
    self.calls: list = []
    self.kova_rt = False
    self.kova_gpu = None
    self.last_child_s = self.last_answer_s = self.last_reset_s = None

  def kova_go_realtime(self):
    if not self.kova_rt:
      self.kova_rt = True
      self.calls.append(("RT", None))

  def kova_go_back(self):
    self.calls.append(("BACK", None))
    return {"tid": 4321, "policy": 0, "cores": [0, 1, 2, 3], "nice": 10, "ms": 0.02}

  def _step(self, name, step, timeout):
    self.calls.append((name, timeout))
    if isinstance(step, Exception):
      raise step
    wall = None if step == HANG else step[0]
    if timeout is not None and (wall is None or wall > timeout):
      self.timer.t += timeout
      raise TimeoutError(f"the big model process did not answer {name} in {timeout:.3f} s")
    self.timer.t += wall
    return step[1]

  def kova_probe(self, timeout):
    child = self._step("PROBE", self.probes.pop(0) if self.probes else (0.040, 0.039), timeout)
    self.last_child_s, self.last_answer_s = child, child + 0.0004

  def kova_reset(self, timeout):
    self.last_reset_s = None
    self.last_reset_s = self._step("RESET", self.reset, timeout)

  def warmup(self, timeout=None):
    child = self._step("WARMUP", self.warm, timeout)
    self.last_child_s, self.last_answer_s = child, child + 0.0004

  def ops(self) -> list[str]:
    return [c[0] for c in self.calls]


def _first(child, timer=None, clock=None):
  timer = timer or tph._Tick()
  first, params = tph._first(child, timer=timer, clock=clock)
  return first, params, timer


# ---- 1 a 40 ms run, then the clearing: passed, the clearing not judged ------------------------------------------------------------
@pytest.mark.parametrize("reset", [(0.050, 0.049), (0.080, 0.079)], ids=["reset_50ms", "reset_80ms"])
def test_1_a_40ms_run_then_a_clearing_passes_the_clearing_not_judged(catch, reset):
  assert sf.PRE_RUN_PROBE is True and sf.PRE_RUN_PROBE_TIMING == "round_trip"
  assert (sf.PRE_RUN_MAX_S, sf.PRE_RUNS, sf.PRE_RUN_CHECKED, sf.PRE_RUN_BUDGET_S) == (0.050, 5, 3, 0.35)  # as they were
  assert sf.PRE_RUN_AT_HANDOVER and (bmp.RUN_CORE, bmp.RUN_PRIO) == (7, 54)  # the place as it was
  clock = tph._Tick()
  child = _ProbeChild(None, [(0.040, 0.039)] * 5, reset)
  first, params, timer = _first(child, clock=clock)
  child.timer = timer
  assert tph._pick(first, tph.P) == "small"  # this frame: the small model's, after the probes and the clearing
  assert child.ops() == ["RT"] + ["PROBE"] * 5 + ["RESET"]  # one run each, the clearing once after them, no warmup
  left = sf.PRE_RUN_BUDGET_S
  for name, timeout in child.calls[1:]:
    assert timeout is not None and timeout <= min(bmp.CALL_WAIT_S, left) + 1e-9, (name, timeout)  # the rest of the budget
    left -= 0.040 if name == "PROBE" else reset[0]
  assert first.state == sf.READY and not first.pre_pending and first._reset_stop is None
  pre = catch.last("pre_run")
  assert (pre["call"], pre["judged"], pre["ok"], pre["stop"], pre["run_error"]) == ("probe", "round_trip", True, None, None)
  assert pre["ms"] == [40.0] * 5 and pre["child_ms"] == [39.0] * 5 and pre["answer_ms"] == [39.4] * 5
  assert pre["reset_ms"] == pytest.approx(reset[1] * 1e3) and pre["reset_rt_ms"] == pytest.approx(reset[0] * 1e3, abs=0.1)
  assert pre["waited_ms"] == pytest.approx(5 * 40. + reset[0] * 1e3, abs=0.2) and pre["reset_error"] is None
  clock.t += 0.05
  assert tph._pick(first, tph.P) is child and first.state == sf.BIG  # the next frame hands over
  assert child.ops().count("PROBE") == 5 and child.ops().count("RESET") == 1 and ("ChestnutActive", True) in params.put
  assert "big_failed" not in catch.phases() and catch.phases().count("pre_run") == 1


# ---- 2 a 60 ms run, a 55 ms round trip: pre_run_slow ------------------------------------------------------------------------------
def test_2_a_60ms_run_is_pre_run_slow(catch):
  child = _ProbeChild(None, [(0.060, 0.059)] * 5)
  first, params, timer = _first(child)
  child.timer = timer
  assert tph._pick(first, tph.P) == "small"
  assert child.ops() == ["RT"] + ["PROBE"] * 3 + ["BACK"]  # stopped at the first judged run over 50 ms; no clearing
  pre = catch.last("pre_run")
  assert (pre["ok"], pre["stop"], pre["run_error"], pre["reset_ms"], pre["reset_rt_ms"]) == (False, "slow", None, None, None)
  assert catch.last("big_failed")["reason"] == "pre_run_slow" and first.state == sf.DONE and first.proc.stops == ["pre_run_slow"]
  assert ("ChestnutLoading", False) in params.put and ("ChestnutActive", True) not in params.put


def test_2_judged_on_the_round_trip_as_carrot_one_constant_for_the_childs(catch, monkeypatch):
  child = _ProbeChild(None, [(0.055, 0.045)] * 5)  # the child's own run 45 ms, what modeld waited 55 ms
  first, _, timer = _first(child)
  child.timer = timer
  assert tph._pick(first, tph.P) == "small" and first.state == sf.DONE and catch.last("pre_run")["stop"] == "slow"
  monkeypatch.setattr(sf, "PRE_RUN_PROBE_TIMING", "child")
  child = _ProbeChild(None, [(0.055, 0.045)] * 5)
  first, _, timer = _first(child)
  child.timer = timer
  assert tph._pick(first, tph.P) == "small" and first.state == sf.READY
  pre = catch.last("pre_run")
  assert (pre["judged"], pre["ok"], pre["call"]) == ("child", True, "probe") and pre["ms"] == [55.0] * 5


# ---- 3 the first two slow, the last three fast: passed --------------------------------------------------------------------------
def test_3_two_slow_runs_first_do_not_count(catch):
  child = _ProbeChild(None, [(0.100, 0.099), (0.070, 0.069)] + [(0.040, 0.039)] * 3, (0.030, 0.029))
  first, _, timer = _first(child)
  child.timer = timer
  assert tph._pick(first, tph.P) == "small" and first.state == sf.READY
  pre = catch.last("pre_run")
  assert pre["ok"] is True and pre["ms"] == [100.0, 70.0, 40.0, 40.0, 40.0] and pre["stop"] is None and pre["reset_ms"] == 29.0
  assert child.ops() == ["RT"] + ["PROBE"] * 5 + ["RESET"]


# ---- 4 a clearing that fails: the big model kept out -------------------------------------------------------------------------------
@pytest.mark.parametrize("probes, reset, budget, stop, reason, resets", [
  ([(0.040, 0.039)] * 5, RuntimeError("big model process reset: boom"), None, "reset_error", "pre_run_failed", 1),
  ([(0.040, 0.039)] * 5, HANG, None, "reset_budget", "pre_run_slow", 1),
  ([(0.0625, 0.06), (0.0703125, 0.07)] + [(0.0390625, 0.039)] * 3, (0.010, 0.009), 0.25, "reset_budget", "pre_run_slow", 0),
], ids=["reset_raises", "reset_no_answer", "no_time_left"])
def test_4_a_clearing_that_fails_keeps_the_big_model_out(catch, monkeypatch, probes, reset, budget, stop, reason, resets):
  if budget is not None:
    monkeypatch.setattr(sf, "PRE_RUN_BUDGET_S", budget)  # (binary fractions: the fake timer adds up to it exactly)
  child = _ProbeChild(None, probes, reset)
  first, params, timer = _first(child)
  child.timer = timer
  t0 = timer.t
  assert tph._pick(first, tph.P) == "small"
  assert child.ops().count("PROBE") == 5 and child.ops().count("RESET") == resets and child.ops()[-1] == "BACK"  # back, then the STOP
  pre = catch.last("pre_run")
  assert (pre["ok"], pre["stop"], pre["run_error"]) == (False, stop, None)
  assert pre["reset_error"] == ("RuntimeError" if stop == "reset_error" else None)
  assert timer.t - t0 <= sf.PRE_RUN_BUDGET_S + 1e-9  # never past the budget
  assert catch.last("big_failed")["reason"] == reason and first.state == sf.DONE and first.proc.stops == [reason]
  assert ("ChestnutLoading", False) in params.put and ("ChestnutActive", True) not in params.put
  for _ in range(40):
    assert tph._pick(first, tph.P) == "small"  # the small model this start, no new try
  assert child.ops().count("PROBE") == 5 and catch.phases().count("pre_run") == 1


# ---- 5 a probe with no answer, a NaN, one that hangs: failed -------------------------------------------------------------------------
@pytest.mark.parametrize("probes, stop, reason, n", [
  ([(0.040, 0.039), RuntimeError("big model process probe: no answer")], "error", "pre_run_failed", 2),
  ([(0.040, 0.039), RuntimeError("big model process probe: RuntimeError: model output not finite")], "error", "pre_run_failed", 2),
  ([HANG], "budget", "pre_run_slow", 1),
], ids=["no_answer", "nan", "hangs"])
def test_5_a_probe_with_no_answer_or_an_error_fails(catch, probes, stop, reason, n):
  child = _ProbeChild(None, probes)
  first, _, timer = _first(child)
  child.timer = timer
  assert tph._pick(first, tph.P) == "small"
  assert child.ops().count("PROBE") == n and "RESET" not in child.ops() and "WARMUP" not in child.ops()
  pre = catch.last("pre_run")
  assert pre["ok"] is False and pre["stop"] == stop and pre["reset_ms"] is None
  assert pre["run_error"] == ("RuntimeError" if stop == "error" else None)
  assert catch.last("big_failed")["reason"] == reason and first.state == sf.DONE and first.proc.stops == [reason]


# ---- 6 the split times in the line, no field of a fixed name -------------------------------------------------------------------------
def test_6_the_line_has_the_split_times_and_no_field_of_a_fixed_name(catch):
  for probes, reset in (([(0.040, 0.039)] * 5, (0.020, 0.019)), ([(0.060, 0.059)] * 3, (0.01, 0.01)), ([HANG], (0.01, 0.01)),
                        ([(0.040, 0.039)] * 5, RuntimeError("x"))):
    child = _ProbeChild(None, probes, reset)
    first, _, timer = _first(child)
    child.timer = timer
    tph._pick(first, tph.P)
    tph._pick(first, tph.P)
    if first.state == sf.BIG:
      first.join(sf.log.ModelDataV2.Action(desiredCurvature=0.001, desiredAcceleration=0., shouldStop=False), True, 0.)
  lines = catch.lines()
  for ln in lines:
    assert not any(k.endswith("_field") for k in ln) and "log_failed" not in ln, ln  # written whole, every field its own name
    assert ln["error"] is True and set(ln) & set(log_lines.FIXED) <= {"event", "phase", "error"}
  pres = [ln for ln in lines if ln["phase"] == "pre_run"]
  assert [p["stop"] for p in pres] == [None, "slow", "budget", "reset_error"] and all(SPLIT <= set(p) for p in pres)
  ok = pres[0]
  assert ok["waited_ms"] == pytest.approx(sum(ok["ms"]) + ok["reset_rt_ms"], abs=0.2)  # the whole wait = the probes + the clearing


# ---- 7 off: the warmup as 7987dcc9f (the car's 11:26) - and the same car with one run ----------------------------------------------
def test_7_off_is_the_warmup_as_before_the_cars_1126_fails_there(catch, monkeypatch):
  monkeypatch.setattr(sf, "PRE_RUN_PROBE", False)
  child = _ProbeChild(None, [], warm=(0.0930, 0.0894))  # 93.0 ms round trip, 89.4 ms in the child (swaglog 93137:178)
  first, _, timer = _first(child)
  child.timer = timer
  assert tph._pick(first, tph.P) == "small" and first.state == sf.DONE
  assert child.ops() == ["RT"] + ["WARMUP"] * 3 + ["BACK"]
  pre = catch.last("pre_run")
  assert "call" not in pre and "reset_ms" not in pre and pre["judged"] == sf.PRE_RUN_TIMING == "child" and pre["stop"] == "slow"
  assert catch.last("big_failed")["reason"] == "pre_run_slow"
  monkeypatch.setattr(sf, "PRE_RUN_PROBE", True)  # on: one run each (12/17 07:31: 41.6 ms a frame), the clearing 48 ms after
  child = _ProbeChild(None, [(0.0432, 0.0416)] * 5, (0.049, 0.048))
  first, _, timer = _first(child)
  child.timer = timer
  assert tph._pick(first, tph.P) == "small" and first.state == sf.READY and catch.last("pre_run")["ok"] is True
  assert catch.last("pre_run")["waited_ms"] == pytest.approx(5 * 43.2 + 49., abs=0.2)  # 265 ms of the 350 ms budget


# ---- real child processes ------------------------------------------------------------------------------------------------------------
class _State:
  """A recurrent state input on the device as reset_memory touches it (assign(0).realize())."""

  def __init__(self, value=0.):
    self.value, self.realized = float(value), 0

  def assign(self, v):
    self.value = float(v)
    return self

  def realize(self):
    self.realized += 1
    return self


class Notes(fakes.FakeBig):
  """FakeBig built by name in the child, with a memory of the stock shape (packed_input, state_pairs, input_queues) that each run
  moves on; each run and warmup noted (KOVA_PRERUNONE_NOTES): which, its thread's cores, the frame's bytes, the memory before it."""

  def __init__(self, cam_w, cam_h, chestnut):
    super().__init__(cam_w, cam_h, chestnut)
    self.packed_input = np.zeros(64, dtype=np.uint8)
    self.state_pairs = {"feat": "next_feat", "des": "next_des"}
    self.input_queues = {"feat": _State(), "des": _State(), "tfm": _State(5.)}

  def _note(self, what, bufs=None):
    path = os.environ.get("KOVA_PRERUNONE_NOTES")
    if path:
      img = None if bufs is None else int(np.frombuffer(bufs["img"].data, dtype=np.uint8, count=self.frame_copy_size).sum())
      with open(path, "a") as f:
        f.write(json.dumps({"what": what, "cores": sorted(os.sched_getaffinity(0)), "img": img, "packed": int(self.packed_input.sum()),
                            "queues": {k: q.value for k, q in self.input_queues.items()},
                            "realized": {k: q.realized for k, q in self.input_queues.items()}}) + "\n")

  def run(self, bufs, transforms, inputs, after_enqueue=None):
    self._note("run", bufs)
    out = super().run(bufs, transforms, inputs, after_enqueue)
    self.packed_input[:] = 7
    for k in self.state_pairs:
      self.input_queues[k].value += 1.
    return out

  def warmup(self):
    super().warmup()
    self._note("warmup")


@pytest.fixture
def notes_env(tmp_path, monkeypatch):
  """Two cores of this test for the child (loading, frames), its pid file and notes in tmp_path, its calls' ops and waits noted."""
  cores = sorted(os.sched_getaffinity(0))
  if len(cores) < 2:
    pytest.skip("two cores needed (the loading one and the frame one)")
  monkeypatch.setattr(bmp, "PIDFILE", str(tmp_path / "child.json"))
  monkeypatch.setattr(bmp, "LOAD_CORES", (cores[0],))
  monkeypatch.setattr(bmp, "RUN_CORE", cores[-1])
  monkeypatch.setattr(sf, "PRE_RUN_MAX_S", 2.0)  # the worker: a fresh child under other tests, not a comma frame
  notes = tmp_path / "notes.jsonl"
  monkeypatch.setenv("KOVA_PRERUNONE_NOTES", str(notes))
  waits: list = []
  call = bmp.BigProcess.call

  def noted(self, op, args=None, timeout=bmp.CALL_WAIT_S):
    waits.append((op, timeout))
    return call(self, op, args, timeout)
  monkeypatch.setattr(bmp.BigProcess, "call", noted)
  started: list = []
  yield SimpleNamespace(load=cores[0], run=cores[-1], notes=notes, waits=waits, started=started)
  for bp in started:
    if bp.proc is not None and not bp.exited.is_set():
      bp.stop("test_end")
      if not bp.exited.wait(10):
        bp.proc.kill()
        bp.exited.wait(5)


def _real(env, first):
  bp = bmp.BigProcess(NOTES, W, H)
  env.started.append(bp)
  bp.start()
  proxy = bp.wait_loaded(60)
  proxy.warmup()  # load_big's stock warmup (the loader thread), as modeld does it right after the load
  first.result, first.proc = (proxy, 1.0, None), bp
  return bp, proxy


def _notes(env) -> list[dict]:
  return [json.loads(ln) for ln in env.notes.read_text().splitlines()] if env.notes.exists() else []


def test_8_a_real_child_five_runs_at_modeld_place_then_the_memory_cleared_once(catch, notes_env):
  first = sf.SmallFirst(True, clock_ns=lambda: 0)
  bp, proxy = _real(notes_env, first)
  n0 = len(notes_env.waits)
  assert tph._pick(first, tph.P) == "small" and first.state == sf.READY
  assert [op for op, _ in notes_env.waits[n0:]] == ["PROBE"] * sf.PRE_RUNS + ["RESET"]
  assert all(t <= sf.PRE_RUN_BUDGET_S + 1e-9 for _, t in notes_env.waits[n0:])  # each the rest of the budget
  pre = catch.last("pre_run")
  assert (pre["call"], pre["judged"], pre["ok"], pre["stop"]) == ("probe", "round_trip", True, None) and len(pre["child_ms"]) == 5
  assert all(c <= m for c, m in zip(pre["child_ms"], pre["ms"], strict=True))  # the child's run inside the round trip
  assert pre["reset_ms"] is not None and pre["reset_rt_ms"] >= pre["reset_ms"] and pre["reset_error"] is None
  assert tph._pick(first, tph.P) is proxy and first.state == sf.BIG  # the next frame hands over
  frames, tf, inputs = _frame()
  got = proxy.run(frames, tf, inputs)  # the first real frame
  assert set(got) == {"a", "b"} and got["b"][4] == 6.0  # the child's sixth run: five probes and this one
  notes = _notes(notes_env)
  assert [n["what"] for n in notes] == ["warmup"] + ["run"] * 6  # the load's warmup, five probes, the frame: no warmup at the hand-over
  runs = notes[1:]
  assert all(n["cores"] == [notes_env.run] for n in runs) and notes[0]["cores"] == [notes_env.load]  # at modeld's place
  assert all(n["img"] == 0 for n in runs[:5]) and runs[5]["img"] > 0  # the probes ran on zero frames
  assert runs[1]["packed"] > 0 and runs[4]["queues"]["feat"] == 4.  # the probes moved the memory on
  assert runs[5]["packed"] == 0 and runs[5]["queues"] == {"feat": 0., "des": 0., "tfm": 5.}  # cleared once before the first frame
  assert runs[5]["realized"] == {"feat": 1, "des": 1, "tfm": 0}
  bp.stop("test_end")
  assert bp.exited.wait(10)


def _frame():
  rng = np.random.default_rng(1219)
  fsz = bmp.frame_size(W, H)
  frames = {k: SimpleNamespace(data=rng.integers(1, 256, fsz, dtype=np.uint8)) for k in ("img", "big_img")}
  tf = {k: np.eye(3, dtype=np.float32) for k in ("img", "big_img")}
  inputs = {"desire_pulse": np.zeros(8, dtype=np.float32), "traffic_convention": np.array([1., 0.]),
            "action_t": np.array([0.3, 0.6], dtype=np.float32)}
  return frames, tf, inputs


def test_9_the_childs_probe_is_only_a_run(monkeypatch):
  """The worker's own steps in this process (the child runs the same code): PROBE answers into the answer room like a frame but
  counts no frame and saves no memory; RESET clears; a RUN after it does both, as before."""
  from openpilot.kovapilot.tests import test_kova_log_lines_1218 as tll
  monkeypatch.setitem(sys.modules, "tinygrad.runtime.ops_amd", SimpleNamespace(AMDDevice=SimpleNamespace()))  # no eGPU here
  w, here = tll._worker()
  try:
    assert w.build()
    saved: list = []
    w.backup = SimpleNamespace(save=lambda: saved.append(1))
    w.frames[:] = 0
    _, tf, inputs = tll._frame(w.args.fsz)
    w.on_probe(1, {"tf": tf, "in": inputs})
    w.on_call("RESET", 2, None)
    w.on_run(3, {"tf": tf, "in": inputs, "smu": False})
    answers = [pickle.loads(here.recv(1 << 16)) for _ in range(4)]
  finally:
    here.close()
    w.sock.close()
  assert [a[:3] for a in answers] == [("LOADED", 0, "OK"), ("PROBE", 1, "OK"), ("RESET", 2, "OK"), ("RUN", 3, "OK")]
  assert answers[1][4] > 0 and set(answers[1][5]) == {"t"}  # its answer in the answer room; no frame fields
  assert w.frames_run == 1 and saved == [1] and w.saves == 1 and w.model.runs == 2  # the probe: no frame counted, no save


def test_10_reset_memory_is_the_stock_warmups_clearing():
  m = SimpleNamespace(packed_input=np.full(16, 9, np.uint8), state_pairs={"a": "next_a", "b": "next_b"},
                      input_queues={"a": _State(3.), "b": _State(4.), "c": _State(5.)}, prev_desire=np.ones(8, np.float32))
  bmw.reset_memory(m)
  assert not m.packed_input.any() and not m.prev_desire.any()
  assert [m.input_queues[k].value for k in "abc"] == [0., 0., 5.] and [m.input_queues[k].realized for k in "abc"] == [1, 1, 0]
  bmw.reset_memory(SimpleNamespace())  # a stand-in without them: nothing to do
  # the stock warmup (selfdrive/modeld/modeld.py, not changed): its run, then exactly these three - what reset_memory does
  tree = ast.parse((Path(bmp.__file__).parents[2] / "selfdrive/modeld/modeld.py").read_text(encoding="utf-8"))
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "ModelState")
  body = [ast.unparse(s) for s in next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == "warmup").body]
  i = next(i for i, s in enumerate(body) if s.startswith("self.run("))
  # kova_chestnut_1222: comma #39715 (b6a49426a) clears each state input by copying zeros into its buffer
  clear = "\n".join(("for key in self.state_pairs:", "    buf = self.input_queues[key]._buffer()",
                     "    buf.copy_from(Tensor(np.zeros(buf.nbytes, dtype=np.uint8), device='NPY')._buffer())"))
  assert body[i + 1:] == ["self.packed_input[:] = 0", clear, "self.prev_desire[:] = 0"]


@pytest.mark.parametrize("env, stop, reason", [({"KOVA_FAKEBIG_NAN_AT": "2"}, "error", "pre_run_failed"),
                                               ({"KOVA_FAKEBIG_RUN_S": "0.5"}, "budget", "pre_run_slow")], ids=["nan", "hangs"])
def test_11_a_real_childs_nan_probe_or_one_that_hangs_fails(catch, notes_env, monkeypatch, env, stop, reason):
  for k, v in env.items():
    monkeypatch.setenv(k, v)
  first = sf.SmallFirst(True, clock_ns=lambda: 0)
  bp, _proxy = _real(notes_env, first)
  pid, start = bp.proc.pid, bmp.proc_start_time(bp.proc.pid)
  assert tph._pick(first, tph.P) == "small" and first.state == sf.DONE
  pre = catch.last("pre_run")
  assert pre["stop"] == stop and pre["ok"] is False and pre["call"] == "probe" and pre["reset_ms"] is None
  assert pre["waited_ms"] <= 350. + 60.
  assert "RESET" not in [op for op, _ in notes_env.waits]
  assert catch.last("big_failed")["reason"] == reason
  from openpilot.kovapilot.tests.test_big_model_proc_1217 import _gone
  assert bp.exited.wait(10) and bp.stop_reason == reason and _gone(pid, start, 5.)
