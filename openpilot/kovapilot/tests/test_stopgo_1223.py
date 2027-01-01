"""KOVA kova_stopgo2_1223 (janpoo 12/23 16:11:02 message 1585192997786484787, 16:42:17 message 1585200864056975502 '추천대로 진행해줘'):
Hyundai / Kia CAN-FD stop and go with openpilot longitudinal — 1 the end of a stop (longcontrol + kovapilot/longitudinal/stop_go.py),
2 the start (launch_profile.py go cap), 3 the hill hold like the car's own (standstill_hold.py); Hyundai CAN and other brands as before.
KOVA: ① 서라 상태 = min(계획, 0)·선 뒤 0.2초 0(StopReq 1)·0 중 구르면 -2.0·오르막 2° 지금과 같음 ② StopReq 끈 뒤 0.11 m/s 전 +0.3 안·
구른 뒤 +0.3 에서 오름·1.5초·뒤로 밀림 곧바로·오르막 안 걺·감속 안 묶음 ③ 크루즈 꺼짐·대기 안 잡음·크루즈 중 잡음·출발 그 장에 놓음 ·
현대 CAN 차·다른 브랜드 바탕과 같은 값."""
import math
from itertools import pairwise

import numpy as np
import pytest

from opendbc.car.car_helpers import interfaces
from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.car.structs import CarControl, car
from openpilot.cereal import log
from openpilot.common.realtime import DT_CTRL
from openpilot.kovapilot.config.personality_weights import LAUNCH_PROFILE
from openpilot.kovapilot.longitudinal.launch_profile import LaunchProfile
from openpilot.kovapilot.longitudinal.standstill_hold import StandstillHold, StandstillHoldInputs
from openpilot.selfdrive.controls.lib import longcontrol
from openpilot.selfdrive.controls.lib.longcontrol import LongControl, LongCtrlState

P = log.LongitudinalPersonality
CANFD = ["HYUNDAI_IONIQ_9", "KIA_EV6"]        # CAN-FD angle steering (janpoo's Ioniq 9), CAN-FD torque steering (EV6)
OTHERS = ["HYUNDAI_SONATA", "TOYOTA_RAV4_TSS2"]  # Hyundai CAN (SCC12), another brand
LIMITS = (-3.5, 2.0)
# the plan's numbers (message 1585201890533314652) — KOVA: 계획 글 숫자
ZERO_S, CAP, ROLL, CAP_S = 0.2, 0.3, 0.4 / 3.6, 1.5


def car_params(name, long=True):
  CP = interfaces[name].get_non_essential_params(name)
  CP.openpilotLongitudinalControl = long
  return CP


def car_state(v, standstill=False, back=False, brake=False):
  CS = car.CarState(vEgo=float(v), aEgo=0.0, standstill=bool(standstill), brakePressed=bool(brake))
  CS.kovaRollingBackward = bool(back)
  return CS


def same(a, b):
  return np.asarray(a, dtype=float).tobytes() == np.asarray(b, dtype=float).tobytes()


def stop_scene(roll_after=None, back_after=None, pitch=math.nan, pitch_after=None):
  """pid 0.5 s braking -0.6 at 1.0 m/s, then the planner stops (target -0.3) at 0.25 m/s for 0.3 s, then the car stands 2 s
  (frames: (CS, a_target, should_stop, active, pitch)). roll_after / back_after: frames after the car stood."""
  steps = [(car_state(1.0), -0.6, False, True, pitch) for _ in range(50)]
  steps += [(car_state(0.25), -0.3, True, True, pitch) for _ in range(30)]
  for k in range(200):
    rolled = roll_after is not None and k >= roll_after
    back = back_after is not None and k >= back_after
    p = pitch_after if pitch_after is not None and k >= 60 else pitch
    steps.append((car_state(0.12 if rolled else (0.08 if back else 0.0), standstill=not rolled, back=back), -0.2, True, True, p))
  return steps


def run(CP, steps, stock=False, monkeypatch=None):
  """LongControl outputs and states; stock: the KOVA stop hook made the identity (as before kova_stopgo2_1223)."""
  if stock:
    monkeypatch.setattr(longcontrol, "apply_stop_go", lambda loc, CS, a, out: out, raising=False)
  loc = LongControl(CP)
  outs, states = [], []
  for CS, a, stop, active, pitch in steps:
    loc.kova_pitch_deg = pitch
    outs.append(float(loc.update(active, CS, a, stop, LIMITS)))
    states.append(loc.long_control_state)
  if stock:
    monkeypatch.undo()
  return outs, states


# --- 1 the end of a stop ---------------------------------------------------------------------------------------------

@pytest.mark.parametrize("name", CANFD)
def test_stopping_follows_the_plan(name):
  CP = car_params(name)
  assert CP.flags & HyundaiFlags.CANFD
  for target in (-0.3, -3.0, 0.4):
    steps = [(car_state(1.0), -0.6, False, True, math.nan) for _ in range(20)]
    steps += [(car_state(0.25), target, True, True, math.nan) for _ in range(60)]
    outs, states = run(CP, steps)
    assert all(s == LongCtrlState.stopping for s in states[20:])
    assert all(o == pytest.approx(min(target, 0.0)) for o in outs[20:]), target  # -0.3 -> -0.3, -3.0 -> -3.0, never above 0


@pytest.mark.parametrize("name", CANFD)
def test_standing_0_2_s_then_zero_with_stop_req(name):
  CP = car_params(name)
  outs, states = run(CP, stop_scene())
  stood = 80
  zero_at = stood + round(ZERO_S / DT_CTRL)
  assert all(o == pytest.approx(-0.2) for o in outs[stood:zero_at])
  assert all(o == 0.0 for o in outs[zero_at:])
  assert all(s == LongCtrlState.stopping for s in states[50:])   # StopReq stays on


@pytest.mark.parametrize("name", CANFD)
@pytest.mark.parametrize("kind", ["roll", "back"])
def test_rolling_while_held_at_zero_goes_to_stop_accel(name, kind):
  CP = car_params(name)
  k = 50   # 0.5 s after the car stood: held at 0 by then
  outs, _ = run(CP, stop_scene(roll_after=k) if kind == "roll" else stop_scene(back_after=k))
  i = 80 + k
  assert outs[i - 1] == 0.0
  assert all(o == CP.stopAccel for o in outs[i:])   # at once, until this stop ends (standing again too)


@pytest.mark.parametrize("name", CANFD)
def test_uphill_2_deg_as_before(name, monkeypatch):
  CP = car_params(name)
  outs, states = run(CP, stop_scene(pitch=2.0))
  base, base_states = run(CP, stop_scene(pitch=2.0), stock=True, monkeypatch=monkeypatch)
  assert same(outs, base) and states == base_states
  assert base[-1] == pytest.approx(CP.stopAccel)
  # an uphill seen while held at 0: stopAccel at once (KOVA: 0 으로 잡는 중 오르막 → 곧바로 -2.0)
  outs, _ = run(CP, stop_scene(pitch=0.0, pitch_after=2.0))
  assert outs[80 + 59] == 0.0 and all(o == CP.stopAccel for o in outs[80 + 60:])


@pytest.mark.parametrize("name", CANFD)
def test_not_stopping_as_before(name, monkeypatch):
  # pid, off (not active: the driver's brake, accelerator, gear) and the launch frames are as before
  CP = car_params(name)
  steps = [(car_state(1.0 + 0.01 * i), 0.5 - 0.01 * i, False, True, math.nan) for i in range(100)]
  steps += [(car_state(0.0, standstill=True, brake=True), -0.5, True, False, math.nan) for _ in range(50)]
  steps += [(car_state(0.0, standstill=True), 0.4, False, True, math.nan) for _ in range(50)]
  outs, states = run(CP, steps)
  base, base_states = run(CP, steps, stock=True, monkeypatch=monkeypatch)
  assert same(outs, base) and states == base_states


@pytest.mark.parametrize("name", OTHERS)
def test_hyundai_can_and_other_brands_as_before(name, monkeypatch):
  CP = car_params(name)
  for steps in (stop_scene(), stop_scene(roll_after=50), stop_scene(pitch=2.0)):
    outs, states = run(CP, steps)
    # KOVA kova_sorstopfix_1229 (janpoo 12/29 14:06:19 message 1587335941247467652 '1. B'): the HYUNDAI_SONATA (Hyundai CAN) line now
    # expects the CAN-FD car's values of the same input (was: the stock ramp as before); TOYOTA_RAV4_TSS2 as before.
    # KOVA: 현대 CAN(쏘나타) 줄 옛 기대 '순정 그대로' → 새 기대 '같은 입력의 CAN-FD(아이오닉 9) 값' · 토요타 줄 그대로.
    if name == "HYUNDAI_SONATA":
      base, base_states = run(car_params(CANFD[0]), steps)
    else:
      base, base_states = run(CP, steps, stock=True, monkeypatch=monkeypatch)
    assert same(outs, base) and states == base_states


def test_ioniq9_sent_frames():
  """The chain to the car: longcontrol 0 after 0.2 s standing -> SCC_CONTROL aReqRaw 0, aReqValue 0.1 a frame towards 0, StopReq 1,
  ACCMode 1 (the car controller as before). KOVA: 보낸 CAN — aReqRaw 0·aReqValue 장마다 0.1·StopReq 1·ACCMode 그대로."""
  from opendbc.car.hyundai.interface import CarInterface
  from opendbc.car.hyundai.tests.test_hyundai import TestHyundaiFingerprint
  from opendbc.car.hyundai.tests.test_hyundai_blindspot import STEP_NS
  from opendbc.car.hyundai.tests.test_standstill_hold import decode_scc
  from opendbc.car.hyundai.values import CAR
  CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, TestHyundaiFingerprint._ioniq9_fingerprint(), TestHyundaiFingerprint._ioniq9_fw(),
                               True, False, False)
  assert CP.openpilotLongitudinalControl
  CI = CarInterface(CP)
  CI.update([(STEP_NS, [])])
  loc = LongControl(CP)
  frames = []
  for i, (CS, a, stop, active, pitch) in enumerate(stop_scene()):
    loc.kova_pitch_deg = pitch
    cc = CarControl.new_message()
    cc.enabled = cc.longActive = True
    cc.actuators.accel = float(loc.update(active, CS, a, stop, LIMITS))
    cc.actuators.longControlState = loc.long_control_state
    _, sends = CI.apply(cc.as_reader(), (i + 2) * STEP_NS)
    frames += [(i, decode_scc(m)) for m in sends if m[0] == 0x1A0]
  stood = [v for i, v in frames if i >= 80 + round(ZERO_S / DT_CTRL)]
  assert all(v["StopReq"] == 1 and v["ACCMode"] == 1 and v["aReqRaw"] == 0.0 for v in stood)
  values = [v["aReqValue"] for i, v in frames if i >= 80]
  assert all(abs(b - a) <= 0.1 + 1e-6 for a, b in pairwise(values))
  assert stood[-1]["aReqValue"] == pytest.approx(0.0, abs=1e-6)
  assert min(values) >= -0.2 - 1e-6   # never towards -2.0 (KOVA: -2.0 쪽으로 안 감)


# --- 2 the start -----------------------------------------------------------------------------------------------------
NS, DT = 50_000_000, 0.05


def launch(personality, go_cap=True, roll_s=None, back_s=None, pitch=math.nan, target=1.3, dip_s=None):
  """Stopped 1 s (target -0.3, stop), then the planner wants to go (target `target`, no stop): the wheels roll roll_s after the stop
  request ends (0.15 m/s, then +0.5 m/s a second), back_s: rolling back from then. Rows (t after the stop went off or None, out, stop)."""
  profile = LaunchProfile(LAUNCH_PROFILE[personality])
  profile.go_cap = go_cap
  extra = {"pitch": pitch} if go_cap and not math.isnan(pitch) else {}
  prev, now, rows, off_at = 0.0, 0, [], None
  for _ in range(20):
    now += NS
    prev, _ = profile.constrain(None, allowed=True, standing=True, v_ego=0.0, should_stop=True, target_accel=-0.3,
                                previous_accel=prev, now_ns=now, dt=DT, **extra)
  for _ in range(120):
    now += NS
    t = None if off_at is None else (now - off_at) / 1e9
    v = 0.0
    if roll_s is not None and t is not None and t >= roll_s - 1e-9:
      v = 0.15 + 0.5 * (t - roll_s)
    back = back_s is not None and t is not None and t >= back_s - 1e-9
    if back:
      v = 0.08
    a_target = -0.5 if dip_s is not None and t is not None and abs(t - dip_s) < 1e-9 else target
    kw = dict(extra, rolling_backward=True) if go_cap and back else dict(extra)
    out, stop = profile.constrain(None, allowed=True, standing=v < 0.1, v_ego=v, should_stop=False, target_accel=a_target,
                                  previous_accel=prev, now_ns=now, dt=DT, **kw)
    if off_at is None and not stop:
      off_at, t = now, 0.0
    rows.append((t, out, stop))
    prev = float(np.clip(out, -3.5, 2.0))
  return rows


LEVELS = [P.aggressive, P.standard, P.relaxed, P.moreRelaxed]


@pytest.mark.parametrize("personality", LEVELS)
def test_capped_until_the_wheels_roll_then_rise_from_0_3(personality):
  rows = launch(personality, roll_s=0.95)
  base = launch(personality, go_cap=False, roll_s=0.95)
  before = [o for t, o, s in rows if t is not None and t < 0.95 - 1e-9]
  assert before and max(before) <= CAP + 1e-9
  assert max(o for t, o, s in base if t is not None and t < 0.95 - 1e-9) > CAP + 0.2   # without it: +0.7 or more by then
  after = [o for t, o, s in rows if t is not None and t >= 0.95 - 1e-9]
  r = LAUNCH_PROFILE[personality]
  rise = r.jerk if r.jerk is not None else r.stand_release_jerk
  assert after[0] <= CAP + rise * DT + 1e-9
  assert all(b - a <= rise * DT + 1e-9 for a, b in pairwise(after))   # no step (KOVA: 한꺼번에 안 뜀)
  assert after[-1] == pytest.approx(min(r.accel_cap, 1.3), abs=1e-6)


@pytest.mark.parametrize("personality", LEVELS)
def test_1_5_s_or_rolling_back_lets_go_at_once(personality):
  base = launch(personality, go_cap=False)
  rows = launch(personality)
  for (t, o, _), (_, ob, _) in zip(rows, base, strict=True):
    if t is not None and t < CAP_S - 1e-9:
      assert o <= CAP + 1e-9
    elif t is not None:
      assert o == pytest.approx(ob)   # from 1.5 s on the value without the cap (KOVA: 1.5초 뒤 곧바로 지금 값)
  rows = launch(personality, back_s=0.6)
  base = launch(personality, go_cap=False, back_s=0.6)
  for (t, o, _), (_, ob, _) in zip(rows, base, strict=True):
    if t is not None and t >= 0.6 - 1e-9:
      assert o == pytest.approx(ob)


@pytest.mark.parametrize("personality", LEVELS)
def test_no_cap_on_an_uphill_and_decelerations_as_they_are(personality):
  rows = launch(personality, pitch=2.0, roll_s=0.95)
  base = launch(personality, go_cap=False, roll_s=0.95)
  assert [o for _, o, _ in rows] == pytest.approx([o for _, o, _ in base])
  rows = launch(personality, roll_s=1.2, dip_s=0.5)
  dip = [o for t, o, s in rows if t is not None and abs(t - 0.5) < 1e-9]
  assert dip == [pytest.approx(-0.5)]


# KOVA kova_sorstopfix_1229 (janpoo 12/29 14:06:19 '1. B'): was test_go_cap_only_on_hyundai_kia_canfd - the go cap is on Hyundai / Kia CAN too,
# so the HYUNDAI_SONATA line expects it on (was: off) and the name follows; TOYOTA_RAV4_TSS2, KIA_EV6 without openpilot longitudinal
# and no CarParams as before. KOVA: 이름 바꿈(옛 'CAN-FD 만') · 쏘나타 줄 옛 기대 끔 → 새 기대 켬 · 토요타·종방향 아님·CP 없음 그대로.
def test_go_cap_on_hyundai_kia_can_and_canfd():
  from openpilot.kovapilot.bridges.launch_runtime import LaunchRuntime
  for name in CANFD:
    assert LaunchRuntime(car_params(name)).go_cap
  for name in OTHERS:
    assert LaunchRuntime(car_params(name)).go_cap == (name == "HYUNDAI_SONATA")
  assert not LaunchRuntime(car_params("KIA_EV6", long=False)).go_cap
  assert not LaunchRuntime().go_cap


# --- 3 the hill hold like the car's own --------------------------------------------------------------------------------
FRAME_NS = 10_000_000


class Car:
  def __init__(self, **kwargs):
    self.hold, self.now = StandstillHold(), 0
    self.values = {"drive": True, "pitch_deg": 3.0, "v_ego": 0.0, "a_ego": 0.0, "standstill": True, "rolling_backward": False,
                   "brake_pressed": False, "gas_pressed": False, "oem_hold": False, "parking_brake": False, "enabled": False,
                   "long_active": False, "stopping": False, "accel": 0.0, "has_lead": False, "gas": 0.0}
    self.values.update(kwargs)

  def frames(self, n, **kwargs):
    self.values.update(kwargs)
    out = []
    for _ in range(n):
      self.now += FRAME_NS
      out.append(self.hold.update(StandstillHoldInputs(now_ns=self.now, **self.values)))
    return out


def test_cruise_off_and_standby_do_not_hold():
  # cruise off or standby (not engaged, openpilot longitudinal not active) on a 3 degree uphill: stopping, standing, rolling back
  car = Car(enabled=False, long_active=False, standstill=False, v_ego=0.4, a_ego=-0.5)
  assert not any(car.frames(5))
  assert not any(car.frames(300, standstill=True, v_ego=0.0, a_ego=0.0))
  assert not any(car.frames(50, standstill=False, v_ego=0.1, rolling_backward=True))


def test_cruising_uphill_stop_holds_as_before():
  car = Car(enabled=True, long_active=True, stopping=True)
  assert all(car.frames(300))
  assert not car.frames(1, brake_pressed=True)[-1]


def test_start_lets_go_in_the_frame_stopping_ends():
  car = Car(enabled=True, long_active=True, stopping=True)
  assert all(car.frames(100))
  assert car.frames(1, stopping=False, accel=0.2) == [False]   # no 0.2 s confirm (KOVA: 그 장에 놓음)


def test_releases_as_before():
  car = Car(enabled=True, long_active=True, stopping=True)
  assert all(car.frames(50))
  held = car.frames(101, gas_pressed=True)
  assert all(held[:-1]) and not held[-1]   # the accelerator 1 s
  for handoff in ({"brake_pressed": True}, {"drive": False}, {"oem_hold": True}, {"parking_brake": True}):
    car = Car(enabled=True, long_active=True, stopping=True)
    assert all(car.frames(20))
    assert car.frames(1, **handoff) == [False], handoff
