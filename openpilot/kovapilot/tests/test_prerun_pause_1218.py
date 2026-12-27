"""KOVA kova_prerunrt_1218 2부 (the parent's ⑦ A): the camera frames that came while the pre-runs at the hand-over held modeld's
frame loop are not dropped frames.

The 1부 sim (8956fa624 on the worker, 12/18 19:18-19:23): the pre-runs at the hand-over held modeld's frame loop 0.22-0.35 s, the
next frame came 4-7 camera frames later and modeld counted those as dropped (vipc_dropped_frames -> frame_dropped_filter, 10 s):
frameDropPerc 1.95 % (passed) / 2.9-3.3 % (failed), over selfdrived's 1 % - modeldLagging ('Driving Model Lagging') 6.8 s /
10.9-12.5 s, a soft disable when engaged at a standstill. Now SmallFirst notes that frame once (pre_run_paused, reading clears it)
and modeld counts its next frames' drops from zero (run_count = 0, its own way after the fallback to the small model).
a the note: once after the pre-runs at the hand-over whatever their end (passed, slow, the budget, an error, a raising request),
  never on the frames before or after them, off, with PRE_RUN_AT_HANDOVER False or without a child;
b modeld's own lines as they are in modeld.py (the drop count and small_first.pick, then the KOVA block after the model's run), frame
  by frame with the real SmallFirst and modeld's own FirstOrderFilter: nothing counted for the 10 frames after the paused one (the
  stock lines alone count the same frames: over 1 %), a late frame after those counted again (over 1 %), off and False as before;
c where the block is: after send_chestnut, hold.run and the fallback (their lines as before), before the output.
KOVA: 넘기기 직전 가짜 입력으로 쉰 장 — a 표시 한 번(통과·느림·상한·예외), 그 밖엔 늘 거짓 · b modeld 덩이 그대로: 쉰 뒤 10장 셈 0,
그 뒤 진짜 늦음은 다시 셈, 끄면·False 면 그대로 · c 놓은 자리(send_chestnut·hold.run·fallback 뒤, 출력 앞).
"""
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.kovapilot.models import small_first as sf
from openpilot.kovapilot.tests import test_prerun_handover_1218 as tph
from openpilot.selfdrive.modeld.constants import ModelConstants

MODELD = Path(__file__).resolve().parents[2] / "selfdrive/modeld/modeld.py"
PASSED = [(0.0425, 0.0418)] * 5
BLOCK = "    if small_first.pre_run_paused():\n      run_count = 0\n"


def _child_first(script):
  timer = tph._Tick()
  child = tph._Child(timer, script)
  first, _ = tph._first(child, timer=timer)
  return first, child


def _frames(first, sm_kw: dict, n: int, model="small"):
  """n frames as modeld runs them (the model it gets back goes into the next pick), the note read after each: never set."""
  for _ in range(n):
    model = first.pick(model, tph._sm(**sm_kw), None, 0.)
    assert first.pre_run_paused() is False
  return model


# ---- a the note ------------------------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("script, stop", [
  (PASSED, None),
  ([(0.0405, 0.040)] * 2 + [(0.0605, 0.060)], "slow"),
  ([(0.150, 0.149)] * 5, "budget"),
  ([tph.HANG], "budget"),
  ([(0.042, 0.041), RuntimeError("big model process warmup: boom")], "error"),
], ids=["passed", "slow", "budget_slow", "budget_no_answer", "error"])
def test_a_once_after_the_pre_runs_at_the_hand_over_whatever_their_end(script, stop):
  first, child = _child_first(script)
  _frames(first, tph.STEERING, 5)  # the rule says wait: no pre-run, no note
  assert first.pick("small", tph._sm(), None, 0.) == "small" and child.warmups()  # the pre-runs at the hand-over, this frame
  assert first.pre_run_paused() is True and first.pre_run_paused() is False  # once: reading clears it
  _frames(first, tph.P, 30)  # passed: the hand-over at the next frame, then big frames; failed: the small model this start
  assert first.state == (sf.BIG if stop is None else sf.DONE)
  assert len(child.warmups()) <= sf.PRE_RUNS and first.pre_run_paused() is False  # no second pre-run, no second note


def test_a_a_raising_realtime_request_too():
  first, child = _child_first([])
  child.kova_go_realtime = lambda: (_ for _ in ()).throw(OSError("socket gone"))
  assert first.pick("small", tph._sm(), None, 0.) == "small" and first.state == sf.DONE  # pre_run_failed, never out of pick
  assert first.pre_run_paused() is True and first.pre_run_paused() is False


def test_a_never_while_loading_off_false_or_without_a_child(monkeypatch):
  loading = sf.SmallFirst(True, clock=tph._Tick(), clock_ns=lambda: 0, timer=tph._Tick())  # the big model still loading
  _frames(loading, tph.P, 5)
  off = sf.SmallFirst(False, clock=tph._Tick(), clock_ns=lambda: 0, timer=tph._Tick())
  _frames(off, tph.P, 5)
  _frames(off, tph.DRIVING, 5)
  timer = tph._Tick()
  here = tph._Here(timer)  # no child (the loader thread's big model): the watcher's pre-runs as before
  first = sf.SmallFirst(True, clock=tph._Tick(), clock_ns=lambda: 0, timer=timer)
  tph._watch(first, here)
  assert _frames(first, tph.P, 5) is here and first.state == sf.BIG
  monkeypatch.setattr(sf, "PRE_RUN_AT_HANDOVER", False)  # False: a child's pre-runs in the watcher too (4d28fd9be)
  child = tph._Child(timer, PASSED)
  first = sf.SmallFirst(True, clock=tph._Tick(), clock_ns=lambda: 0, timer=timer)
  tph._watch(first, child)
  assert _frames(first, tph.P, 5) is child and first.state == sf.BIG and len(child.warmups()) == sf.PRE_RUNS


# ---- b modeld's own lines -----------------------------------------------------------------------------------------------------------
def _modeld_frame(with_block: bool = True):
  """modeld's frame loop lines as they are in modeld.py, one frame a call: from '# tracked dropped frames' to small_first.pick, then
  (with_block) ours after the model's run (from model_execution_time to the output); without it the stock lines alone."""
  src = MODELD.read_text(encoding="utf-8")
  a = src.index("    # tracked dropped frames\n")
  p = src.index("\n", src.index("    model = small_first.pick(model, sm, DH, v_ego, chestnut_state)", a)) + 1
  c = src.index("\n", src.index("    model_execution_time = mt2 - mt1\n", p)) + 1
  d = src.index("    if model_output is not None:\n", c)
  assert BLOCK in src[c:d]
  ns: dict = {}
  exec("def frame(meta_main, last_vipc_frame_id, run_count, frame_dropped_filter, small_first, model, sm, DH, v_ego, chestnut_state):\n"
       + src[a:p] + (src[c:d] if with_block else "") + "    return frame_drop_ratio, run_count, model\n", ns)
  line = next(ln.strip() for ln in src.splitlines() if ln.strip().startswith("frame_dropped_filter = "))
  exec(line, {"FirstOrderFilter": FirstOrderFilter, "ModelConstants": ModelConstants}, ns)  # modeld's own filter (10 s, 20 Hz)
  return ns["frame"], ns["frame_dropped_filter"]


def _run(first, jumps: dict, n: int, *, with_block: bool = True, paused_at: int = 40) -> list[float]:
  """n frames: the rule says wait (the driver steers) before paused_at, then P (the pre-runs at paused_at, the hand-over at the next);
  jumps: frame index -> camera frames since the frame before (1 = none dropped). frameDropPerc = 100 * the ratio sent."""
  frame, filt = _modeld_frame(with_block)
  run_count, last, model, fid, out = 0, 0, "small", 0, []
  for i in range(n):
    fid += jumps.get(i, 1)
    sm = tph._sm(**(tph.STEERING if i < paused_at else tph.P))
    ratio, run_count, model = frame(SimpleNamespace(frame_id=fid), last, run_count, filt, first, model, sm, None, 0., None)
    out.append(ratio * 100.)
    last = fid
  return out


N = 40  # the paused frame (after modeld's first 10 frames)
JUMPS = {N + 1: 6, N + 10: 3, N + 11: 6}  # the frame after the pause 5 camera frames on (0.25 s); late ones on the 10th, the 11th


def test_b_nothing_counted_for_10_frames_after_the_paused_one_a_late_frame_after_them_counted():
  first, child = _child_first(PASSED)
  perc = _run(first, JUMPS, 80)
  assert child.warmups() and first.state == sf.BIG and perc[N + 1] == 0.  # the pre-runs at N, the hand-over at N + 1
  assert max(perc[:N + 11]) == 0.  # the frame after the pause and the late one on the 10th: not counted
  assert perc[N + 11] > 1. and perc[N + 11] == pytest.approx(2.427, abs=0.001)  # 5 dropped, counted again (modeld's 10 s filter)
  first, _ = _child_first(PASSED)
  stock = _run(first, JUMPS, 80, with_block=False)
  assert stock[N + 1] > 1.  # the stock lines alone: the pause counted as 5 dropped frames (modeldLagging)


@pytest.mark.parametrize("script", [[(0.150, 0.149)] * 5, [tph.HANG]], ids=["slow", "no_answer"])
def test_b_failed_pre_runs_too(script):
  first, _ = _child_first(script)
  perc = _run(first, {N + 1: 8, N + 11: 6}, 60)  # 0.35 s: 7 camera frames on
  assert first.state == sf.DONE and max(perc[:N + 11]) == 0. and perc[N + 11] > 1.


def test_b_off_and_false_count_as_before(monkeypatch):
  off = sf.SmallFirst(False, clock=tph._Tick(), clock_ns=lambda: 0, timer=tph._Tick())
  first, _ = _child_first(PASSED)
  stock = _run(first, JUMPS, 80, with_block=False)
  assert _run(off, JUMPS, 80) == stock  # off: the same frames counted
  monkeypatch.setattr(sf, "PRE_RUN_AT_HANDOVER", False)
  timer = tph._Tick()
  child = tph._Child(timer, PASSED)
  first = sf.SmallFirst(True, clock=tph._Tick(), clock_ns=lambda: 0, timer=timer)
  tph._watch(first, child)
  assert _run(first, JUMPS, 80) == stock and first.state == sf.BIG  # False: no pause at the hand-over, counted as before


# ---- c where the block is ------------------------------------------------------------------------------------------------------------
def test_c_after_send_chestnut_the_run_and_the_fallback_before_the_output():
  src = MODELD.read_text(encoding="utf-8")
  assert src.count("small_first.pre_run_paused()") == 1 and src.count(BLOCK) == 1
  at = src.index(BLOCK)
  for stock in ("      send_chestnut = (chestnut_state is not None and\n",
                "                       run_count % round(ModelConstants.MODEL_RUN_FREQ / SERVICE_LIST['chestnutGpuState'].frequency) == 0)\n",
                "      model_output = hold.run(model, bufs, transforms, inputs, chestnut_state.send if send_chestnut else None)\n",
                "      run_count = 0\n      model_output = None\n", "    model_execution_time = mt2 - mt1\n"):
    assert src.count(stock) == 1 and src.index(stock) < at, stock
  assert at < src.index("    if model_output is not None:\n") < src.index("    last_vipc_frame_id = meta_main.frame_id\n")
