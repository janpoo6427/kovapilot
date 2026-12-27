"""KOVA kova_bigtiming_1221: the big model's 1 s timing line (kovapilot/models/big_timing.py) - janpoo 12/21 20:36:39 'A 로 해보자'.

1 a line each 20 frames, every field there, every number at or over 0 (a real child with FakeStaged, the stock run's calls in their
  order) - and the line through the real cloudlog (kova_bigtiming, phase frames, side modeld, error True: the qlog keeps it)
2 the timing on or off: the same outputs, the same answer room bytes, the same answer fields but its own two (tm, tp); modeld.py's
  two KOVA lines only read (a clock read into kova_t_cam, one call at the loop end)
3 the timing code raising (its sums, its line, its marks): the frame as it is, the failures counted
4 the wake catches the child's work after its answer: the parent on the child's core unable to take it (SCHED_IDLE here, as two FIFO 54
  threads on core 7) wakes a busy 3 ms save later (wake_in_after ~ c_after); on another core at once (wake_in_after ~ 0)
5 what a frame pays for it (this worker; the comma is not this worker)
6 a late child, a child that dies, a NaN frame, the small model back: no exception, the lines whole
KOVA: 1초 단계 시간 줄 — 1 20장마다 한 줄·칸 다·숫자 ≥ 0·진짜 cloudlog 2 켬/끔 출력·답 칸 바이트 같음, modeld 두 줄은 읽기만 3 기록 코드
예외에도 장 그대로 4 깨어남 늦음이 답 뒤 3 ms 바쁜 일을 잡음(같은 코어)/안 잡음(다른 코어) 5 장마다 비용(워커) 6 늦음·죽음·NaN·작은 모델로.
"""
import ast
import json
import logging
import os
import pickle
import subprocess
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.common.swaglog import cloudlog
from openpilot.kovapilot.models import big_model_proc as bmp
from openpilot.kovapilot.models import big_timing as bt
from openpilot.kovapilot.models import small_first as sf
from openpilot.kovapilot.tests import big_model_fakes_1217 as fakes
from openpilot.kovapilot.tests import big_timing_fakes_1221 as tfk

W, H = 1344, 760
PARENT = ("exec", "copy", "send", "wait", "wake", "unpack", "proxy", "child", "hold", "pre", "post", "cam", "lap")
CHILD = tuple("c_" + s for s in bt.CHILD_STEPS)
AFTER = tuple("c_" + s for s in bt.CHILD_AFTER) + ("wake_in_after",)
STAGED = {"KOVA_FAKESTAGED_COPY_MS": "0.1", "KOVA_FAKESTAGED_UPLOAD_MS": "0.3", "KOVA_FAKESTAGED_WARP_MS": "0.1",
          "KOVA_FAKESTAGED_MODEL_MS": "0.5", "KOVA_FAKESTAGED_OUT_MS": "0.4", "KOVA_FAKESTAGED_PARSE_MS": "0.1",
          "KOVA_FAKESTAGED_SAVE_MS": "0.3"}


@pytest.fixture
def pidfile(tmp_path, monkeypatch):
  path = str(tmp_path / "child.json")
  monkeypatch.setattr(bmp, "PIDFILE", path)
  return path


def _child(pidfile, env=None):
  bp = bmp.BigProcess(tfk.SPEC, W, H, pidfile=pidfile, log=lambda *a, **k: None, extra_env=dict(STAGED, **(env or {})))
  bp.start()
  proxy = bp.wait_loaded(30)
  proxy.kova_remote_backup()  # the child's save after each good frame (modeld's StateBackup.build)
  return bp, proxy


def _stop(bp):
  bp.stop("test")
  assert bp.exited.wait(5)


def _frames(fsz, n=4):
  return [tfk.frame(i, fsz) for i in range(n)]


def _drive(proxy, pre, n, lines=None, start=0, first=None, line=None):
  """modeld's loop as far as the timing goes: t_cam, mt1, the run, mt2, the loop end (through SmallFirst.timing when first)."""
  ft = proxy.kova_timing
  if ft is not None:
    ft.line = line if line is not None else (lines.append if lines is not None else (lambda f: None))
  outs = []
  for i in range(start, start + n):
    frames, tf, inputs = pre[i % len(pre)]
    t_cam = time.perf_counter()
    mt1 = time.perf_counter()
    outs.append(proxy.run(frames, tf, {k: v.copy() for k, v in inputs.items()}))
    mt2 = time.perf_counter()
    if first is not None:
      first.timing(proxy, t_cam, mt1, mt2, i)
    elif ft is not None:
      ft.loop_end(t_cam, mt1, mt2, i)
  return outs


def _check_line(ln, n=bt.FRAMES):
  assert ln["n"] == n
  for k in PARENT + CHILD + AFTER:
    assert k in ln, (k, sorted(ln))
  for k, v in ln.items():
    if isinstance(v, list) and len(v) == 3 and k not in ("seq", "frame"):
      mean, mx, cnt = v
      assert 0 <= mean <= mx + 1e-9 and 0 < cnt <= n, (k, v)
  for k in ("lap_over", "drops", "skipped", "errors"):
    assert isinstance(ln[k], int) and ln[k] >= 0, (k, ln[k])


# ---- 1 ------------------------------------------------------------------------------------------------------------------------
def test_1_a_line_each_20_frames_every_field_at_or_over_0(pidfile):
  bp, proxy = _child(pidfile)
  try:
    lines = []
    _drive(proxy, _frames(bp.fsz), 2 * bt.FRAMES + 5, lines)
  finally:
    _stop(bp)
  assert len(lines) == 2  # frames 20 and 40; the 5 after wait for the next line
  for ln in lines:
    _check_line(ln)
    assert ln["errors"] == 0 and ln["skipped"] == 0 and ln["drops"] == 0
    for k in PARENT[:9] + CHILD:  # a step of each good frame
      assert ln[k][2] == bt.FRAMES or (k in ("cam", "lap") and ln[k][2] >= bt.FRAMES - 1), (k, ln[k])
    # the fake's busy steps are in their own fields (each at least its busy time)
    for k, ms in (("c_upload", .3), ("c_enq", .6), ("c_out", .4), ("c_parse", .1), ("c_save_to", .3), ("c_after", .3)):
      assert ln[k][0] >= ms, (k, ln[k])
    assert ln["c_save_from"][0] <= ln["c_save_to"][0] and ln["c_reply"][0] <= ln["c_save_from"][0] + 1e-6
    assert ln["child"][0] <= ln["proxy"][0] <= ln["exec"][0] + 1e-6
  assert lines[0]["seq"][1] - lines[0]["seq"][0] == bt.FRAMES - 1 and lines[1]["seq"][0] == lines[0]["seq"][1] + 1
  assert lines[0]["frame"] == [0, 19] and lines[1]["frame"] == [20, 39]
  assert lines[0]["c_after"][2] == bt.FRAMES - 1 and lines[1]["c_after"][2] == bt.FRAMES  # the frame before's, with the next answer
  assert lines[0]["line_ms"] is None and lines[1]["line_ms"] >= 0
  assert len(json.dumps(lines[1])) < 2500  # the line's size (its fields only)


class _Catch(logging.Handler):
  def __init__(self):
    super().__init__(logging.DEBUG)
    self.records = []

  def emit(self, record):
    self.records.append(record)


def _synthetic(ft, n, t=100.):
  """n frames of known marks (a 0.5 ms wake, a 25 ms output wait, ...) on a clock of their own."""
  now = [t]
  ft.clock = lambda: now[0]
  for i in range(n):
    now[0] = t + 0.0112
    ex = {"t": t + 0.0100, "tm": (1e-4, 3e-3, 1e-3, 1e-6, 0., 2.5e-2, 1e-3, 2e-4), "tp": (5e-5, 1e-4, 4e-4, 5e-4) if i else None}
    ft.run_done(t, t + 1e-3, t + 1.1e-3, t + 0.0105, t + 0.0106, ex, None, t + 0.0108, 0.0098, i + 1)
    ft.loop_end(t - 0.005, t, t + 0.0109, i)
    t += 0.05
  now[0] = t


def test_1_the_line_through_the_real_cloudlog():
  h = _Catch()
  cloudlog.addHandler(h)
  try:
    _synthetic(bt.FrameTiming(), bt.FRAMES)
  finally:
    cloudlog.removeHandler(h)
  got = [r.msg for r in h.records if isinstance(r.msg, dict) and r.msg.get("event") == bt.EVENT]
  assert len(got) == 1
  msg = got[0]
  assert msg["phase"] == "frames" and msg["side"] == "modeld" and msg["error"] is True and "log_failed" not in msg
  assert h.records[-1].levelno == logging.ERROR  # logmessaged: errorLogMessage, kept in the qlog
  _check_line(msg)
  assert msg["wake"][:2] == [0.5, 0.5] and msg["c_out"][:2] == [25.0, 25.0] and msg["wake_in_after"][2] == bt.FRAMES - 1


# ---- 2 ------------------------------------------------------------------------------------------------------------------------
def _answers(bp, proxy, pre, n):
  got = []
  call = bp.call

  def rec(op, args=None, timeout=bmp.CALL_WAIT_S):
    a = call(op, args, timeout)
    got.append((a, bytes(bp.mm[bp.answer_at:bp.answer_at + a[4]])))
    return a
  bp.call = rec
  outs = _drive(proxy, pre, n, [])
  return outs, got


def test_2_on_or_off_the_same_outputs_and_answer_bytes(pidfile, monkeypatch, tmp_path):
  pre = _frames(bmp.frame_size(W, H))
  bp, proxy = _child(pidfile)
  try:
    on_outs, on_ans = _answers(bp, proxy, pre, 30)
  finally:
    _stop(bp)
  monkeypatch.setattr(bt, "ON", False)
  bp2, proxy2 = _child(str(tmp_path / "child2.json"))
  try:
    assert proxy2.kova_timing is None
    off_outs, off_ans = _answers(bp2, proxy2, pre, 30)
  finally:
    _stop(bp2)
  ref = fakes.FakeBig(W, H, True)
  for i, (a, b) in enumerate(zip(on_outs, off_outs, strict=True)):
    frames, tf, inputs = pre[i % len(pre)]
    want = ref.run(frames, tf, {k: v.copy() for k, v in inputs.items()})
    for out in (a, b):
      assert out.keys() == want.keys() and all(np.array_equal(out[k], want[k]) and out[k].dtype == want[k].dtype for k in want)
  for (a_on, room_on), (a_off, room_off) in zip(on_ans, off_ans, strict=True):
    assert a_on[0] == a_off[0] and a_on[1] == a_off[1] and a_on[2] == a_off[2] and a_on[4] == a_off[4]  # [3]: the child's time
    assert room_on == room_off  # the answer room: the same bytes
    assert set(a_on[5]) - set(a_off[5]) == {"tm", "tp"} and set(a_off[5]) <= set(a_on[5])
    assert {k: v for k, v in a_on[5].items() if k not in ("tm", "tp", "t")} == {k: v for k, v in a_off[5].items() if k != "t"}


def test_2_modeld_two_kova_lines_only_read():
  src = Path(sys.modules["openpilot.kovapilot.models.small_first"].__file__).parents[2] / "selfdrive/modeld/modeld.py"
  text = src.read_text(encoding="utf-8")
  assert text.count("kova_bigtiming_1221") == 2 and text.count("kova_t_cam") == 2
  main = next(n for n in ast.parse(text).body if isinstance(n, ast.FunctionDef) and n.name == "main")
  loop = next(n for n in ast.walk(main) if isinstance(n, ast.While) and isinstance(n.test, ast.Constant) and n.test.value is True
              and any(isinstance(s, ast.Expr) and "sm.update" in ast.unparse(s) for s in n.body))
  body = [ast.unparse(s) for s in loop.body]
  i = body.index("sm.update(0)")
  assert body[i - 1] == "kova_t_cam = time.perf_counter()"
  assert body[-1] == "small_first.timing(model, kova_t_cam, mt1, mt2, meta_main.frame_id)"
  assert body[-2] == "last_vipc_frame_id = meta_main.frame_id"  # after everything the frame sends


# ---- 3 ------------------------------------------------------------------------------------------------------------------------
def test_3_the_timing_raising_leaves_the_frame_as_it_is(pidfile, monkeypatch):
  pre = _frames(bmp.frame_size(W, H))
  bp, proxy = _child(pidfile)
  try:
    ref = fakes.FakeBig(W, H, True)

    def boom(*a, **k):
      raise ValueError("timing")
    add = bt.Stats.add
    monkeypatch.setattr(bt.Stats, "add", boom)  # its sums raising
    lines = []
    outs = _drive(proxy, pre, 25, lines, first=sf.SmallFirst(True))
    monkeypatch.setattr(bt.Stats, "add", add)
    errors = proxy.kova_timing.errors
    outs += _drive(proxy, pre, 25, start=25, line=boom)  # its line writer raising
  finally:
    _stop(bp)
  for i, out in enumerate(outs):
    frames, tf, inputs = pre[i % len(pre)]
    want = ref.run(frames, tf, {k: v.copy() for k, v in inputs.items()})
    assert all(np.array_equal(out[k], want[k]) for k in want)
  assert errors == 25 and lines == []  # each frame counted, no line (its sums failed)
  assert proxy.kova_timing.errors == errors + 1 and proxy.kova_timing.line_ms is not None  # the line that raised: counted


def test_3_the_childs_marks_raising_leave_its_calls_as_they_are():
  m = tfk.FakeStaged(W, H, True)
  tm = bt.ChildTiming.attach(m, True)
  assert set(tm.wrapped) == {"copy_inputs", "run_warp", "run_model", "copy_outputs", "slice_outputs"}
  assert m.run_warp.captured._linear == "kept"  # the call's own attributes

  class Bad(dict):
    def __setitem__(self, k, v):
      raise ValueError("mark")

    def clear(self):
      raise ValueError("clear")
  for name in tm.wrapped:
    getattr(m, name).kova_marks = Bad()
  tm.marks = Bad()
  frames, tf, inputs = tfk.frame(0, m.frame_copy_size)
  want = fakes.FakeBig(W, H, True).run(frames, tf, {k: v.copy() for k, v in inputs.items()})
  tm.begin()
  out = m.run(frames, tf, {k: v.copy() for k, v in inputs.items()}, lambda: tm.mark("e0"))
  extra = {}
  tm.mark("a1")
  tm.take(extra)
  tm.sent(1.0)
  tm.end()
  assert all(np.array_equal(out[k], want[k]) for k in want) and tm.errors >= 4
  # the model's own exception goes through the wrapper as it is
  m2 = tfk.FakeStaged(W, H, True)
  bt.ChildTiming.attach(m2, True)

  def fail():
    raise RuntimeError("usb")
  m2.copy_inputs.kova_fn = fail
  with pytest.raises(RuntimeError, match="usb"):
    m2.run(frames, tf, dict(inputs))
  assert bt.ChildTiming.attach(m2, False) is None  # off: nothing made


# ---- 4 ------------------------------------------------------------------------------------------------------------------------
def _scenario(mode, tmp_path):
  r = subprocess.run([sys.executable, "-m", "openpilot.kovapilot.tests.big_timing_fakes_1221", mode, "60", "3",
                      str(tmp_path / f"{mode}.json")], capture_output=True, text=True, timeout=120)
  assert r.returncode == 0, r.stderr[-3000:]
  return json.loads(r.stdout.strip().splitlines()[-1])


@pytest.mark.skipif(len(os.sched_getaffinity(0)) < 2, reason="needs two cores")
def test_4_the_wake_catches_the_childs_work_after_its_answer(tmp_path):
  same, apart = _scenario("same", tmp_path), _scenario("apart", tmp_path)
  assert same["policy"] == os.SCHED_IDLE and same["child_core"] == same["my_core"] and apart["child_core"] != apart["my_core"]
  for got in (same, apart):
    assert len(got["lines"]) == 3
    for ln in got["lines"][1:]:  # the first second warms up
      _check_line(ln)
      assert ln["c_save_to"][0] >= 3.0 and ln["c_after"][0] >= 3.0  # the busy 3 ms save after the answer, in the child's fields
  for ln in same["lines"][1:]:
    assert ln["wake"][0] >= 2.5 and ln["wake_in_after"][0] >= 2.5, ln  # the parent woke only once the child was done
  # another core: woken at once, the save not in its wake (the better second: another test's process may share that core)
  assert min(ln["wake_in_after"][0] for ln in apart["lines"][1:]) < 1.5, apart["lines"]
  assert min(ln["wake"][0] for ln in apart["lines"][1:]) < 1.5, apart["lines"]


# ---- 5 ------------------------------------------------------------------------------------------------------------------------
class _Zero:
  """The stock run's calls, each doing nothing (what the marks cost, nothing else)."""
  vision_input_names = ("img", "big_img")

  def __init__(self):
    self.copy_inputs = self.copy_outputs = lambda: None
    self.run_warp = self.run_model = lambda **kw: None

  def slice_outputs(self, out, slices):
    return out

  def run(self, bufs, transforms, inputs, after_enqueue=None):
    self.copy_inputs()
    self.run_warp(a=1)
    self.run_model(output_buffers=None)
    after_enqueue()
    self.copy_outputs()
    return self.slice_outputs({}, None)


def _child_frame(m, tm):
  if tm is not None:
    tm.begin()
  m.run(None, None, None, (lambda: (tm.mark("e0"), tm.mark("e1"))) if tm is not None else (lambda: None))
  extra = {}
  if tm is not None:
    tm.mark("r1")
    tm.mark("a1")
    tm.take(extra)
    tm.sent(time.monotonic())
    tm.mark("v0")
    tm.mark("v1")
    tm.end()
  return pickle.dumps(("RUN", 1, "OK", 0., 0, extra), protocol=pickle.HIGHEST_PROTOCOL)


def _per(fn, n):
  best = None
  for _ in range(5):
    t0 = time.perf_counter()
    for _ in range(n):
      fn()
    dt = (time.perf_counter() - t0) / n
    best = dt if best is None else min(best, dt)
  return best


def test_5_what_a_frame_pays_for_it():
  n = 3000
  plain, timed = _Zero(), _Zero()
  tm = bt.ChildTiming.attach(timed, True)
  child = _per(lambda: _child_frame(timed, tm), n) - _per(lambda: _child_frame(plain, None), n)
  ft = bt.FrameTiming(line=lambda f: None)
  ex = {"t": 1.0, "tm": (1e-4,) * 8, "tp": (1e-4,) * 4}
  parent = _per(lambda: (ft.run_done(1., 1.001, 1.002, 1.03, 1.031, ex, None, 1.032, 0.028, 1), ft.loop_end(0.99, 1., 1.033, 1)), n)
  full: list = []
  _synthetic(bt.FrameTiming(line=full.append), bt.FRAMES)  # a whole line's fields
  h = _Catch()
  cloudlog.addHandler(h)
  try:
    line = _per(lambda: bt._line(full[0]), 50)  # through the real cloudlog (its handlers here)
    sizes = [len(json.dumps(r.msg)) for r in h.records if isinstance(r.msg, dict) and r.msg.get("event") == bt.EVENT]
  finally:
    cloudlog.removeHandler(h)
  got = {"child_us_per_frame": round(child * 1e6, 2), "parent_us_per_frame": round(parent * 1e6, 2),
         "line_us": round(line * 1e6, 1), "line_bytes": max(sizes)}
  out = os.environ.get("TMPDIR")
  if out:
    Path(out, "bigtiming_cost.json").write_text(json.dumps(got))
  assert child < 50e-6 and parent < 50e-6 and line < 2e-3, got  # this worker (the comma: not measured)


# ---- 6 ------------------------------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("knob, at", [("KOVA_FAKEBIG_SLOW_FROM", 26), ("KOVA_FAKEBIG_DIE_AT", 26)], ids=["late", "dies"])
def test_6_a_late_or_dead_child_leaves_the_lines_whole(pidfile, knob, at):
  env = {knob: str(at)} | ({"KOVA_FAKEBIG_RUN_S": "0.15"} if knob == "KOVA_FAKEBIG_SLOW_FROM" else {})
  bp, proxy = _child(pidfile, env)
  pre = _frames(bp.fsz)
  first = sf.SmallFirst(True)
  lines: list = []
  try:
    _drive(proxy, pre, at - 1, lines, first=first)
    with pytest.raises(RuntimeError):
      _drive(proxy, pre, 1, lines, start=at - 1, first=first)
    small = SimpleNamespace(chestnut=False)  # modeld's fallback: the small model from here
    for i in range(30):
      first.timing(small, time.perf_counter(), time.perf_counter(), time.perf_counter(), at + i)
  finally:
    _stop(bp)
  assert len(lines) == 1 and proxy.kova_timing.errors == 0
  _check_line(lines[0])


def test_6_a_held_nan_frame_is_skipped_and_off_does_nothing(pidfile):
  bp, proxy = _child(pidfile, {"KOVA_FAKEBIG_NAN_AT": "5"})
  pre = _frames(bp.fsz)
  lines: list = []
  proxy.kova_timing.line = lines.append
  try:
    for i in range(bt.FRAMES):
      frames, tf, inputs = pre[i % len(pre)]
      mt1 = time.perf_counter()
      try:
        proxy.run(frames, tf, {k: v.copy() for k, v in inputs.items()})
      except RuntimeError as e:  # OutputHold holds it: modeld's loop goes on to its end with no output
        assert str(e) == "model output not finite" and i == 4
      sf.SmallFirst(True).timing(proxy, mt1, mt1, time.perf_counter(), i)
    n = proxy.kova_timing.n
    sf.SmallFirst(False).timing(proxy, mt1, mt1, time.perf_counter(), 99)  # off: nothing
    sf.SmallFirst(True).timing(SimpleNamespace(), mt1, mt1, time.perf_counter(), 99)  # not the child's proxy: nothing
    assert proxy.kova_timing.n == n
  finally:
    _stop(bp)
  assert len(lines) == 1 and lines[0]["skipped"] == 1 and lines[0]["errors"] == 0
  _check_line(lines[0])
  assert lines[0]["c_upload"][2] == bt.FRAMES - 1
