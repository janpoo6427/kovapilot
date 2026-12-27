"""KOVA kova_prerunrt_1218 3부 (the parent's ⑧ B): the frame right after the pre-runs at the hand-over sends a valid pose when the car
stands still there.

2부 (2664c2528): the pre-runs at the hand-over hold modeld's frame loop 0.22-0.35 s, the next frame comes 3-7 camera frames later and
the stock rule sends its cameraOdometry not valid (fill_model_msg.fill_pose_msg: vipc_dropped_frames < 1) - locationd's deviceMotion
inputsOK false once (sm.all_valid), selfdrived's locationdTemporaryError (engaged at a standstill: SOFT_DISABLE, 'TAKE CONTROL
IMMEDIATELY' 2 s). Now at a full standstill there (small_first.standstill, the hand-over rule's) that one frame's pose goes to
fill_pose_msg with no dropped frames: standing, the frames missed moved nothing.
a the note (pose_still_after_pause): the frame right after the paused one only (passed, slow, the budget, no answer, an error), read
  once, True only at a full standstill there (moving: False, and gone); never before or after, off, with PRE_RUN_AT_HANDOVER False or
  without a child;
b modeld's own lines as they are in modeld.py (the drop count, small_first.pick, the two KOVA blocks after the model's run, the
  fill_pose_msg line with the real fill_pose_msg) frame by frame: engaged at a standstill and P - the frame after the pause valid;
  moving with nothing engaged - not valid (stock); a frame dropped on the second frame after the pause - not valid (stock); the drop
  count and run_count as without the block; not calibrated - never valid (the stock rule's other part); off and False as stock;
c where the block is: after the model's run, before the 2부 block (that block sets the note for the next frame), the stock lines
  as they were, vipc_dropped_frames read after it by fill_pose_msg only.
KOVA: 쉰 다음 장 — a 한 번·완전 정차만 참·그 밖엔 거짓 · b modeld 줄 그대로: 정차면 그 장 자세값 참, 움직이면 순정대로 거짓, 둘째 장부터·
보정 전·끄면·False 그대로, 떨어진 장 셈·run_count 손 0 · c 놓은 자리(2부 덩이 앞, 뒤로는 fill_pose_msg 만 읽음).
"""
from types import SimpleNamespace

import numpy as np
import pytest

import openpilot.cereal.messaging as messaging
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.kovapilot.models import small_first as sf
from openpilot.kovapilot.tests import test_prerun_handover_1218 as tph
from openpilot.kovapilot.tests import test_prerun_pause_1218 as tpp
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.modeld.fill_model_msg import fill_pose_msg

MODELD = tpp.MODELD
FILL = MODELD.parent / "fill_model_msg.py"
BLOCK = "    if small_first.pose_still_after_pause(v_ego, sm['carState'].standstill):\n      vipc_dropped_frames = 0\n"
POSE_ARGS = "posenet_send, model_output, meta_main.frame_id, vipc_dropped_frames, meta_main.timestamp_eof, extrinsics_calibration_seen"
POSE_LINE = f"      fill_pose_msg({POSE_ARGS})\n"
FRAME_ARGS = ", ".join(["meta_main", "last_vipc_frame_id", "run_count", "frame_dropped_filter", "small_first", "model", "sm", "DH", "v_ego",
                        "chestnut_state", "posenet_send", "model_output", "extrinsics_calibration_seen"])
PASSED = tpp.PASSED
STILL_ENGAGED = {"lat": True, "long": True, "standstill": True}  # engaged at a full standstill: the hand-over 'standstill'
MOVING_OFF = {"standstill": False}  # nothing engaged, moving: the hand-over 'not_engaged'
ENDS = [PASSED, [(0.0405, 0.040)] * 2 + [(0.0605, 0.060)], [(0.150, 0.149)] * 5, [tph.HANG],
        [(0.042, 0.041), RuntimeError("big model process warmup: boom")]]
END_IDS = ["passed", "slow", "budget_slow", "budget_no_answer", "error"]
OUT = {k: np.zeros((1, 6), dtype=np.float32) for k in ("pose", "pose_stds", "wide_from_device_euler", "wide_from_device_euler_stds",
                                                        "road_transform", "road_transform_stds")}


def _modeld_order(first, kw: dict, v: float, model):
  """One frame in modeld's order: pick, (the model's run,) the 3부 note, then the 2부 one. Returns (model, pose note, pause note)."""
  model = first.pick(model, tph._sm(**kw), None, v)
  return model, first.pose_still_after_pause(v, tph._sm(**kw)['carState'].standstill), first.pre_run_paused()


# ---- a the note ------------------------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("script", ENDS, ids=END_IDS)
@pytest.mark.parametrize("kw", [tph.P, STILL_ENGAGED], ids=["P", "engaged_standstill"])
def test_a_once_the_frame_after_the_pause_at_a_standstill(script, kw):
  first, child = tpp._child_first(script)
  model = "small"
  for _ in range(5):  # the driver steers: no pre-run, no note
    model, pose, paused = _modeld_order(first, tph.STEERING, 0., model)
    assert (pose, paused) == (False, False)
  model, pose, paused = _modeld_order(first, kw, 0., model)  # the pre-runs at the hand-over, this frame
  assert child.warmups() and (pose, paused) == (False, True)  # the paused frame itself: its own pose as stock (no drop yet)
  model, pose, paused = _modeld_order(first, kw, 0., model)  # the frame after it
  assert (pose, paused) == (True, False)
  assert first.pose_still_after_pause(0., True) is False  # read once
  for _ in range(30):
    model, pose, paused = _modeld_order(first, kw, 0., model)
    assert (pose, paused) == (False, False)
  assert first.state == (sf.BIG if script is PASSED else sf.DONE)


@pytest.mark.parametrize("v, still, expected", [(0., True, True), (0.009, True, True), (0.011, True, False), (0., False, False),
                                                (10., False, False)], ids=["stands", "under_strict", "over_strict", "car_says_no",
                                                                           "moving"])
def test_a_the_hand_over_rule_standstill_there_moving_false_and_gone(v, still, expected):
  first, child = tpp._child_first(PASSED)
  model, pose, paused = _modeld_order(first, MOVING_OFF, 10., "small")  # nothing engaged, moving: the pre-runs at the hand-over
  assert child.warmups() and (pose, paused) == (False, True)
  model = first.pick(model, tph._sm(standstill=still), None, v)
  assert first.pose_still_after_pause(v, still) is expected and first.pre_run_paused() is False
  model, pose, paused = _modeld_order(first, tph.P, 0., model)  # standing on the next frame: gone, one frame only
  assert (pose, paused) == (False, False)


def test_a_never_while_loading_off_false_or_without_a_child(monkeypatch):
  def frames(first, kw, n):
    model = "small"
    for _ in range(n):
      model, pose, paused = _modeld_order(first, kw, 0., model)
      assert (pose, paused) == (False, False)
    return model
  frames(sf.SmallFirst(True, clock=tph._Tick(), clock_ns=lambda: 0, timer=tph._Tick()), tph.P, 5)  # the big model still loading
  off = sf.SmallFirst(False, clock=tph._Tick(), clock_ns=lambda: 0, timer=tph._Tick())
  frames(off, tph.P, 5)
  frames(off, STILL_ENGAGED, 5)
  timer = tph._Tick()
  here = tph._Here(timer)  # no child: the watcher's pre-runs as before, no pause here
  first = sf.SmallFirst(True, clock=tph._Tick(), clock_ns=lambda: 0, timer=timer)
  tph._watch(first, here)
  assert frames(first, tph.P, 5) is here and first.state == sf.BIG
  monkeypatch.setattr(sf, "PRE_RUN_AT_HANDOVER", False)  # False: a child's pre-runs in the watcher (4d28fd9be)
  child = tph._Child(timer, PASSED)
  first = sf.SmallFirst(True, clock=tph._Tick(), clock_ns=lambda: 0, timer=timer)
  tph._watch(first, child)
  assert frames(first, STILL_ENGAGED, 5) is child and first.state == sf.BIG and len(child.warmups()) == sf.PRE_RUNS


# ---- b modeld's own lines -----------------------------------------------------------------------------------------------------------
def _modeld_frame(with_block: bool = True):
  """modeld's frame loop lines as they are in modeld.py, one frame a call: from '# tracked dropped frames' to small_first.pick, the
  KOVA blocks after the model's run (to the output; without_block: the 3부 block left out), then its fill_pose_msg line."""
  src = MODELD.read_text(encoding="utf-8")
  a = src.index("    # tracked dropped frames\n")
  p = src.index("\n", src.index("    model = small_first.pick(model, sm, DH, v_ego, chestnut_state)", a)) + 1
  c = src.index("\n", src.index("    model_execution_time = mt2 - mt1\n", p)) + 1
  d = src.index("    if model_output is not None:\n", c)
  after = src[c:d]
  assert BLOCK in after and tpp.BLOCK in after and src.count(POSE_LINE) == 1
  if not with_block:
    after = after.replace(BLOCK, "")
  ns: dict = {"fill_pose_msg": fill_pose_msg}
  exec(f"def frame({FRAME_ARGS}):\n"
       + src[a:p] + after + POSE_LINE[2:] + "    return frame_drop_ratio, run_count, model, bool(posenet_send.valid)\n", ns)
  line = next(ln.strip() for ln in src.splitlines() if ln.strip().startswith("frame_dropped_filter = "))
  exec(line, {"FirstOrderFilter": FirstOrderFilter, "ModelConstants": ModelConstants}, ns)  # modeld's own filter (10 s, 20 Hz)
  return ns["frame"], ns["frame_dropped_filter"]


def _run(first, jumps: dict, n: int, kw: dict, v: float, *, with_block: bool = True, calib: bool = True, paused_at: int = 40):
  """n frames: the driver steers before paused_at (no pre-run), then kw at v (the pre-runs at paused_at); jumps: frame index -> camera
  frames since the frame before (1 = none dropped). Each frame: (frameDropPerc, run_count, cameraOdometry valid)."""
  frame, filt = _modeld_frame(with_block)
  run_count, last, model, fid, out = 0, 0, "small", 0, []
  for i in range(n):
    fid += jumps.get(i, 1)
    sm, vi = (tph._sm(**tph.STEERING), 0.) if i < paused_at else (tph._sm(**kw), v)
    ratio, run_count, model, valid = frame(SimpleNamespace(frame_id=fid, timestamp_eof=0), last, run_count, filt, first, model, sm,
                                           None, vi, None, messaging.new_message('cameraOdometry'), OUT, calib)
    out.append((round(ratio * 100., 4), run_count, valid))
    last = fid
  return out


N = 40  # the paused frame
JUMPS = {N + 1: 6, N + 2: 1, N + 15: 3}  # the frame after the pause 5 camera frames on (0.25 s); a late one later


def _valid(rows):
  return [r[2] for r in rows]


@pytest.mark.parametrize("kw", [tph.P, STILL_ENGAGED], ids=["P", "engaged_standstill"])
def test_b_at_a_standstill_the_frame_after_the_pause_valid_the_rest_as_stock(kw):
  first, child = tpp._child_first(PASSED)
  rows = _run(first, JUMPS, 80, kw, 0.)
  stock = _run(tpp._child_first(PASSED)[0], JUMPS, 80, kw, 0., with_block=False)
  assert child.warmups() and first.state == sf.BIG
  assert _valid(stock)[N + 1] is False and _valid(rows)[N + 1] is True  # stock: not valid after the pause; now valid, standing
  assert _valid(rows)[:N + 1] == _valid(stock)[:N + 1] and _valid(rows)[N + 2:] == _valid(stock)[N + 2:]  # every other frame as stock
  assert _valid(rows)[N + 15] is False  # a late frame later: the stock rule
  assert [r[:2] for r in rows] == [r[:2] for r in stock]  # the drop count and run_count untouched


def test_b_moving_with_nothing_engaged_as_stock():
  first, child = tpp._child_first(PASSED)
  rows = _run(first, JUMPS, 80, MOVING_OFF, 10.)
  stock = _run(tpp._child_first(PASSED)[0], JUMPS, 80, MOVING_OFF, 10., with_block=False)
  assert child.warmups() and first.state == sf.BIG
  assert rows == stock and _valid(rows)[N + 1] is False  # moving: the pose after 0.25 s is not a 50 ms one - not valid, as stock


@pytest.mark.parametrize("script", ENDS[1:], ids=END_IDS[1:])
def test_b_failed_pre_runs_too_and_a_second_frame_dropped_as_stock(script):
  first, _ = tpp._child_first(script)
  jumps = {N + 1: 8, N + 2: 3}  # 0.35 s: 7 camera frames on; then 2 more dropped on the second frame after it
  rows = _run(first, jumps, 60, STILL_ENGAGED, 0.)
  stock = _run(tpp._child_first(script)[0], jumps, 60, STILL_ENGAGED, 0., with_block=False)
  assert first.state == sf.DONE and _valid(rows)[N + 1] is True and _valid(rows)[N + 2] is False  # one frame only
  assert _valid(rows)[N + 2:] == _valid(stock)[N + 2:] and [r[:2] for r in rows] == [r[:2] for r in stock]


def test_b_not_calibrated_never_valid_off_and_false_as_stock(monkeypatch):
  first, _ = tpp._child_first(PASSED)
  assert not any(_valid(_run(first, JUMPS, 60, STILL_ENGAGED, 0., calib=False)))  # the stock rule's other part stays
  stock = _run(tpp._child_first(PASSED)[0], JUMPS, 80, STILL_ENGAGED, 0., with_block=False)
  off = sf.SmallFirst(False, clock=tph._Tick(), clock_ns=lambda: 0, timer=tph._Tick())
  assert _run(off, JUMPS, 80, STILL_ENGAGED, 0.) == _run(sf.SmallFirst(False, clock=tph._Tick(), clock_ns=lambda: 0, timer=tph._Tick()),
                                                          JUMPS, 80, STILL_ENGAGED, 0., with_block=False)
  monkeypatch.setattr(sf, "PRE_RUN_AT_HANDOVER", False)
  timer = tph._Tick()
  child = tph._Child(timer, PASSED)
  first = sf.SmallFirst(True, clock=tph._Tick(), clock_ns=lambda: 0, timer=timer)
  tph._watch(first, child)
  rows = _run(first, JUMPS, 80, STILL_ENGAGED, 0.)
  assert first.state == sf.BIG and _valid(rows)[N + 1] is False  # False: no pause at the hand-over, the stock rule
  assert _valid(stock)[N + 1] is False


# ---- c where the block is ------------------------------------------------------------------------------------------------------------
def test_c_after_the_run_before_the_2bu_block_read_by_fill_pose_msg_only():
  src = MODELD.read_text(encoding="utf-8")
  assert src.count("small_first.pose_still_after_pause(") == 1 and src.count(BLOCK) == 1
  at = src.index(BLOCK)
  assert src.index("    model_execution_time = mt2 - mt1\n") < at < src.index(tpp.BLOCK) < src.index("    if model_output is not None:\n")
  end = src.index("    last_vipc_frame_id = meta_main.frame_id\n")
  uses = [ln.strip() for ln in src[at + len(BLOCK):end].splitlines() if "vipc_dropped_frames" in ln and not ln.strip().startswith("#")]
  assert uses == [POSE_LINE.strip()]  # from the block on only fill_pose_msg reads it
  for stock in ("    vipc_dropped_frames = max(0, meta_main.frame_id - last_vipc_frame_id - 1)\n",
                "    frames_dropped = frame_dropped_filter.update(min(vipc_dropped_frames, 10))\n", POSE_LINE,
                "    last_vipc_frame_id = meta_main.frame_id\n"):
    assert src.count(stock) == 1, stock
  assert FILL.read_text(encoding="utf-8").count("  msg.valid = extrinsics_calibration_seen & (vipc_dropped_frames < 1)\n") == 1
