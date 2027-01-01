"""KOVA kova_revgear2_1221: the hand-over to the big (eGPU) model waits in the last of a stop with nothing engaged (janpoo 12/21 10:23:47
'1. A', the plan 10:30:19 approved 10:47:25).

The replay of 12/21 05:54:57.5 with 814cc1bb2 (janpoo's comma, drive 00000849): after the reverse wait the big model would be handed
over in park right after the shift, at 0.017-0.024 m/s with the car's standstill flag and nothing engaged - the pose after the pause
not valid there either (moving: the stock rule), so the same locationdTemporaryError and 'TAKE CONTROL / Always-on Steering Off' 2 s
could come in park, or in drive in the last 0.3 m/s of a stop while the steering rests (controlsd: |vEgo| <= 0.3 or the flag). Now
small_first.handover_reason waits ('rolling') with nothing engaged at or under STANDSTILL_SPEED or with the car's standstill flag while
not yet standstill() (the full standstill as it is), after the driver's steering and the reverse/neutral wait, before 'not_engaged';
any gear. Faster with nothing engaged, the reverse and neutral wait and engaged as before; no standstill flag (None) as before.
a the rule alone against 814cc1bb2's own file (git show, loaded under another name): every gear and none x engaged or not x speeds x
  the car's standstill flag (on, off, None) x the driver steering - only the rolling cells differ (not_engaged -> rolling), 19 a gear,
  none in reverse or neutral; no new constant; STRICT_STANDSTILL off: the new waits only at the flag from 0.3 m/s and at 0.3 itself;
b pick() with modeld's carState as SubMaster reads it (capnp): park and drive in the last of a stop wait ('rolling' in the waiting
  line), the full standstill hands over, faster as before, the gear and the steering first, engaged as before, the inputs' freshness
  after the rule; today's reverse then park and a drive's stop at a light: the hand-over at the first full standstill frame;
c with the child's pre-runs at the hand-over (kova_prerunrt_1218): rolling - no pre-run; at the full standstill the pre-runs, the
  frame after them sends a valid pose (pose_still_after_pause) and the big model takes over.
KOVA: 덜 선 순간 기다림('rolling') — a 규칙 표(814cc1bb2 파일 그대로와 칸마다 대조, 다른 칸 = 덜 섬 칸뿐, 새 상수 0, STRICT 끔 꼴) · b pick(진짜
carState) P·D 덜 섬 기다림·완전 정차 넘김·빠르면 그대로·기어·핸들 먼저·맞물림 그대로·신선도 뒤 · 오늘 차례(R → P 0.024 → 0.008)·D 신호 정차 ·
c 자식 가짜 입력: 덜 섬 동안 0번 → 완전 정차 장에서 가짜 입력 → 다음 장 자세값 참·넘김.
"""
import importlib.util
import itertools
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

from opendbc.car.structs import car
from openpilot.kovapilot.models import small_first as sf
from openpilot.kovapilot.tests import test_prerun_pause_1218 as tpp
from openpilot.kovapilot.tests import test_small_first_gear_1221 as tg
from openpilot.kovapilot.tests import test_small_model_first_1217 as tsm

OLD = "814cc1bb2f8e9cd990f41837e43f345eb34d3acf"  # master-jh before this change (the reverse/neutral wait, 12/21 09:28)
REL = "openpilot/kovapilot/models/small_first.py"
GearShifter = car.CarState.GearShifter
GEAR_NAMES = tg.GEAR_NAMES
BLOCKED = ("reverse", "neutral")
R, N, P, D = "reverse", "neutral", "park", "drive"
SPEEDS = [0., 0.005, 0.009, 0.011, 0.017, 0.024, 0.1, 0.29, 0.3, 0.31, 0.79, 5., 20.]  # m/s
FLAGS = [True, False, None]  # the car's standstill flag: on, off, no such flag


@pytest.fixture(scope="module")
def old_sf():
  """814cc1bb2's small_first.py, its bytes as git gives them, loaded under another name (no copy in the tests folder)."""
  root = Path(sf.__file__).resolve().parents[3]
  src = subprocess.run(["git", "-C", str(root), "show", f"{OLD}:{REL}"], check=True, capture_output=True).stdout
  spec = importlib.util.spec_from_loader("small_first_814cc1bb2", loader=None)
  mod = importlib.util.module_from_spec(spec)
  sys.modules[spec.name] = mod
  try:
    exec(compile(src, f"{OLD[:9]}:{REL}", "exec"), mod.__dict__)
  finally:
    sys.modules.pop(spec.name, None)
  assert hasattr(mod, "MOVING_BLOCKED_GEARS") and b'["rolling"]' not in src  # 814cc1bb2 never waits 'rolling'
  mod._git_src = src
  return mod


def _full(v: float, still, strict: bool = True) -> bool:
  return (bool(still) and abs(v) < 0.01) if strict else v < 0.3


def _rolling(lat: bool, long: bool, v: float, still, steering: bool, gear_value, strict: bool = True) -> bool:
  """The planned wait: nothing engaged, at or under 0.3 m/s or the flag, not yet the full standstill (after steering and gear)."""
  if steering or (gear_value in sf.MOVING_BLOCKED_GEARS and not _full(v, still, strict)):
    return False
  return not (lat or long) and still is not None and (abs(v) <= 0.3 or bool(still)) and not _full(v, still, strict)


def _cells():
  return itertools.product([False, True], [False, True], SPEEDS, FLAGS, [False, True])


# ---- a the rule alone ----------------------------------------------------------------------------------------------------------
def test_a_no_new_constant_and_the_same_thresholds(old_sf):
  names = {n for n in dir(sf) if n.isupper()}
  # kova_egpub1_1224 (janpoo 12/24 06:42:55 '1과 2를 먼저하자'): its switch and its first frames' count, the only ones since 814cc1bb2
  # kova_egpu3ga_1224 (janpoo 12/24 08:25:40·08:31:58 '3.가' - the pin moved on purpose): its switches and numbers (the force while
  # moving, the rounds ahead, the quiet first frame) - any other still fails, the threshold lines as they were
  # KOVA kova_longdef1b_0101: 옛 기대 옛 상수 그대로 → 새 기대 지운 은퇴 상수(SMALL_MODEL_FIRST_KEY)만 빠짐 · 까닭 장푸님 16:03 글 1588452651727855728
  assert names == ({n for n in dir(old_sf) if n.isupper()} - {"SMALL_MODEL_FIRST_KEY"}) | {"PRE_RUN_BEHIND", "FIRST_FRAMES"} | {
    "MOVING_PRESS_HANDOVER", "PRESS_WAIT_BLINKER", "PRE_RUN_AHEAD", "READY_S", "ROUND_DELAYS_S", "ROUNDS", "QUIET_FIRST",
    "MOVING_FIRST_WAIT_S"}  # no new constant
  assert (sf.STRICT_STANDSTILL, sf.STRICT_STANDSTILL_SPEED, sf.STANDSTILL_SPEED) == (True, 0.01, 0.3)
  assert (old_sf.STRICT_STANDSTILL, old_sf.STRICT_STANDSTILL_SPEED, old_sf.STANDSTILL_SPEED) == (True, 0.01, 0.3)


@pytest.mark.parametrize("gear", [None, *GEAR_NAMES])
def test_a_only_the_rolling_cells_differ_from_814cc1bb2(gear, old_sf):
  value = None if gear is None else getattr(GearShifter, gear)
  n = 0
  for lat, long, v, still, steering in _cells():
    kw = {"lat_active": lat, "long_active": long, "v_ego": v, "car_standstill": still, "steering_pressed": steering}
    old, got = old_sf.handover_reason(**kw, gear_shifter=value), sf.handover_reason(**kw, gear_shifter=value)
    if _rolling(lat, long, v, still, steering, value):
      assert old == ("not_engaged", []) and got == (None, ["rolling"]), (kw, gear)
      n += 1
    else:
      assert got == old, (kw, gear)
    old_nogear, nogear = old_sf.handover_reason(**kw), sf.handover_reason(**kw)  # the call without the gear (the old form)
    assert nogear == ((None, ["rolling"]) if _rolling(lat, long, v, still, steering, None) else old_nogear), kw
  assert n == (0 if gear in BLOCKED else 19)  # 10 speeds with the flag from 0.011 m/s + 9 without it up to 0.3 m/s


def test_a_strict_standstill_off_the_new_waits_only_from_0_3_with_the_flag(monkeypatch, old_sf):
  # carrot (b) off: standstill() is vEgo < 0.3 m/s - the wait ends there, so it only holds at 0.3 itself and with the flag from it
  monkeypatch.setattr(sf, "STRICT_STANDSTILL", False)
  monkeypatch.setattr(old_sf, "STRICT_STANDSTILL", False)
  for gear in [None, *GEAR_NAMES]:
    value = None if gear is None else getattr(GearShifter, gear)
    differ = set()
    for lat, long, v, still, steering in _cells():
      kw = {"lat_active": lat, "long_active": long, "v_ego": v, "car_standstill": still, "steering_pressed": steering}
      old, got = old_sf.handover_reason(**kw, gear_shifter=value), sf.handover_reason(**kw, gear_shifter=value)
      if _rolling(lat, long, v, still, steering, value, strict=False):
        assert old == ("not_engaged", []) and got == (None, ["rolling"]), (kw, gear)
        differ.add((v, still))
      else:
        assert got == old, (kw, gear)
    expect = set() if gear in BLOCKED else {(0.3, False), (0.3, True), (0.31, True), (0.79, True), (5., True), (20., True)}
    assert differ == expect, gear


# ---- b pick() with modeld's carState ---------------------------------------------------------------------------------------------
PICK_TABLE = [  # (case, gear, sm, hand over now (its reason) or the waits)
  ("P 0.024 m/s with the flag (12/21 05:54:57.53)", P, {"v": 0.024, "standstill": True}, ["rolling"]),
  ("P 0.017 m/s with the flag (05:54:57.83)", P, {"v": 0.017, "standstill": True}, ["rolling"]),
  ("P 0.008 m/s with the flag (05:54:58.62, the first full standstill)", P, {"v": 0.008, "standstill": True}, "not_engaged"),
  ("D 0.25 m/s, both off (the steering resting)", D, {"v": 0.25}, ["rolling"]),
  ("D 0.02 m/s with the flag, both off", D, {"v": 0.02, "standstill": True}, ["rolling"]),
  ("D the car says it moves at 0 m/s (no flag), both off", D, {"v": 0.}, ["rolling"]),
  ("D full standstill, both off", D, {"standstill": True}, "not_engaged"),
  ("D 0.31 m/s, both off", D, {"v": 0.31}, "not_engaged"),
  ("D 5 m/s, both off", D, {"v": 5.}, "not_engaged"),
  ("D 20 m/s, both off", D, {"v": 20.}, "not_engaged"),
  ("unknown 0.1 m/s, both off", "unknown", {"v": 0.1}, ["rolling"]),
  ("no gear field 0.1 m/s, both off", None, {"v": 0.1}, ["rolling"]),
  ("unknown 0.79 m/s, both off", "unknown", {"v": 0.79}, "not_engaged"),
  ("no gear field 0.79 m/s, both off", None, {"v": 0.79}, "not_engaged"),
  ("R 0.2 m/s (the gear first)", R, {"v": 0.2}, ["gear"]),
  ("N 0.02 m/s with the flag (the gear first)", N, {"v": 0.02, "standstill": True}, ["gear"]),
  ("D 0.1 m/s, the driver steers (the steering first)", D, {"v": 0.1, "steering": True}, ["steering"]),
  ("D 0.1 m/s, steering only", D, {"v": 0.1, "lat": True}, ["driving"]),
  ("D 0.02 m/s with the flag, acceleration only", D, {"v": 0.02, "standstill": True, "long": True}, ["driving"]),
  ("D full standstill, engaged", D, {"standstill": True, **tg.ENGAGED}, "standstill"),
  ("D 0.1 m/s, stale carState (the rule first)", D, {"v": 0.1, "stale": ("carState",)}, ["rolling"]),
  ("D full standstill, stale carState", D, {"standstill": True, "stale": ("carState",)}, ["stale_carState"]),
  ("P 0.017 m/s with the flag, stale carControl (the rule first)", P, {"v": 0.017, "standstill": True, "stale": ("carControl",)},
   ["rolling"]),
]


@pytest.mark.parametrize("case,gear,kw,expect", PICK_TABLE, ids=[c[0] for c in PICK_TABLE])
def test_b_pick_in_the_last_of_a_stop(case, gear, kw, expect):
  first, small, big, rec, lines = tsm._ready()
  tsm._small_frame(first)
  sm, v = tg._sm(gear, **kw), max(kw.get("v", 0.), 0.)  # modeld: v_ego = max(carState.vEgo, 0.)
  got = first.pick(small, sm, tsm.DH, v)
  if isinstance(expect, str):
    assert got is big and first.state == sf.BIG and first.handover["reason"] == expect
    assert ("put", "ChestnutActive", True) in rec and ("handed_over",) in rec
  else:
    for _ in range(100):  # 5 s more: no limit, as the other waits
      assert first.pick(small, sm, tsm.DH, v) is small
    assert first.state == sf.READY and ("put", "ChestnutActive", True) not in rec
    assert [phase for phase, _ in lines] == ["big_loaded", "deferred"] and lines[1][1]["waits"] == expect
    assert set(lines[1][1]) == {"waits", "waited_s"}  # the waiting line: the word only, no new field


@pytest.mark.parametrize("v", [0.1, 0.79])
def test_b_no_standstill_flag_none_as_before(v, old_sf):
  # a fake carState whose standstill is None (no such flag): as 814cc1bb2 read it (bool(None) - not standing): not_engaged at once
  first, small, big, _, _ = tsm._ready()
  tsm._small_frame(first)
  cs = SimpleNamespace(standstill=None, steeringPressed=False)
  sm = tsm.FrameSM((), (), carControl=SimpleNamespace(latActive=False, longActive=False), carState=cs)
  assert first.pick(small, sm, tsm.DH, v) is big and first.handover["reason"] == "not_engaged"
  assert old_sf.handover_reason(lat_active=False, long_active=False, v_ego=v, car_standstill=False, steering_pressed=False) == \
    ("not_engaged", [])


def test_b_no_standstill_attribute_raises_as_before(old_sf):
  # a carState without the attribute: 814cc1bb2's pick read bool(cs.standstill) - an AttributeError, so does this one
  assert b"car_standstill=bool(cs.standstill)" in old_sf._git_src
  first, small, _, _, _ = tsm._ready()
  tsm._small_frame(first)
  sm = tsm.FrameSM((), (), carControl=SimpleNamespace(latActive=False, longActive=False), carState=SimpleNamespace(steeringPressed=False))
  with pytest.raises(AttributeError):
    first.pick(small, sm, tsm.DH, 0.1)


def test_b_todays_reverse_then_park_hands_over_at_the_first_full_standstill():
  # 12/21 05:54:41.6 D -> R backing, 05:54:57.5 P at 0.024 m/s, 0.017, 0.012, 05:54:58.62 0.008 m/s with the flag
  clock = tsm.Clock()
  first, small, big, _, lines = tsm._ready(clock)
  tsm._small_frame(first)
  frames = [(R, 0.79, False), (R, 0.6, False), (R, 0.037, True), (R, 0.024, True), (P, 0.024, True), (P, 0.017, True), (P, 0.012, True)]
  for i, (gear, v, still) in enumerate(frames):
    clock.t = 100. + i * 1.5  # a waiting line each frame the reasons change (DEFER_LOG_S 1 s apart)
    assert first.pick(small, tg._sm(gear, v=v, standstill=still), tsm.DH, v) is small, i
  clock.t += 1.5
  assert first.pick(small, tg._sm(P, v=0.008, standstill=True), tsm.DH, 0.008) is big
  assert first.state == sf.BIG and first.handover["reason"] == "not_engaged" and first.handover["v"] == 0.008
  assert first.handover["waited_s"] == round(len(frames) * 1.5, 2)
  assert [f["waits"] for p, f in lines if p == "deferred"] == [["gear"], ["rolling"]]


def test_b_a_stop_at_a_light_in_drive_hands_over_at_the_full_standstill():
  # steering on (driving) 0.5 m/s -> 0.29 (controlsd rests the steering: both off) -> 0.1 -> 0.02 with the flag -> 0.005 with the flag
  clock = tsm.Clock()
  first, small, big, _, lines = tsm._ready(clock)
  tsm._small_frame(first)
  frames = [({"v": 0.5, "lat": True}, 0.5), ({"v": 0.29}, 0.29), ({"v": 0.1}, 0.1), ({"v": 0.02, "standstill": True}, 0.02)]
  for i, (kw, v) in enumerate(frames):
    clock.t = 100. + i * 1.5
    assert first.pick(small, tg._sm(D, **kw), tsm.DH, v) is small, i
  clock.t += 1.5
  assert first.pick(small, tg._sm(D, v=0.005, standstill=True), tsm.DH, 0.005) is big
  assert first.state == sf.BIG and first.handover["reason"] == "not_engaged" and first.handover["v"] == 0.005
  assert [f["waits"] for p, f in lines if p == "deferred"] == [["driving"], ["rolling"]]


# ---- c with the child's pre-runs at the hand-over -------------------------------------------------------------------------------
@pytest.mark.parametrize("gear", [P, D])
def test_c_rolling_no_pre_run_then_the_full_standstill_the_pre_runs_a_valid_pose_and_the_hand_over(gear):
  first, child = tpp._child_first(tpp.PASSED)
  model = "small"
  for v, still in ((0.29, False), (0.1, False), (0.024, True), (0.017, True), (0.012, True)):  # the last of a stop: no pre-run
    model, pose, paused = tg._frame(first, model, tg._sm_child(gear, v=v, standstill=still), v)
    assert (model, pose, paused) == ("small", False, False) and not child.warmups(), v
  model, pose, paused = tg._frame(first, model, tg._sm_child(gear, v=0.008, standstill=True), 0.008)  # the full standstill
  assert model == "small" and child.warmups() and (pose, paused) == (False, True)
  model, pose, paused = tg._frame(first, model, tg._sm_child(gear, v=0.008, standstill=True), 0.008)  # the frame after
  assert model is child and first.state == sf.BIG and first.handover["reason"] == "not_engaged" and first.handover["v"] == 0.008
  assert (pose, paused) == (True, False)  # its pose valid: standing (no locationdTemporaryError)
