"""KOVA kova_sorstopfix_1229 (janpoo 2026-12-29 13:06:37 message 1587320917917179936: the Sorento stops too far behind the lead, brakes
hard the moment it stops and slows to a stop after SET; 13:18:25 message 1587323885022351382 'CAN and CAN FD differ only in how they
send, the calculation and the target are the same logic'; 14:06:19 message 1587335941247467652 '1. B 2. B 3. A'; 15:09:40 'B' in c):
a Hyundai / Kia CAN with openpilot longitudinal (KIA_SORENTO as the 12/19 car - CAN, its flags, no radar; HYUNDAI_SONATA): the stopping
  state gives the CAN-FD cars' (HYUNDAI_IONIQ_9, KIA_EV6) values for the same input - the plan followed, 0 after 0.2 s standing (the stop
  request on), stopAccel when it rolls, a 2 degree uphill as before, not stopping as before; the go cap (+0.3 until the wheels roll,
  1.5 s at most) the CAN-FD one.
b not opened on CAN (radar or not): stop_go_available, the stand creep, the go cap's first step behind a radar lead (+0.15) and the
  model switch time plannerd hands the launch - as before.
c the speed feedback: Hyundai / Kia CAN with openpilot longitudinal both sides (kova_velfb_1218 A, byte for byte); Hyundai / Kia CAN-FD
  (15:09:40 message 1587351882966376512 'B') and every other car the braking side only (byte for byte as before), also with openpilot
  longitudinal; Hyundai / Kia without it as before.
d the frames to the car: the KIA_SORENTO CAN car controller - standing 0.2 s: SCC12 StopReq 1, aReqRaw 0, aReqValue 0, which panda's
  hyundai safety (the CAN mode, unchanged) takes; before the stop the frames as before.
KOVA: 쏘렌토·쏘나타(CAN) 서라 끝·출발 상한 = 같은 입력의 CAN-FD 값(a) · 레이더 앞차 기능·모델 바뀐 시각은 CAN 에서 그대로(b) · 되먹임
현대·기아 CAN 만 양쪽(CAN-FD 는 장푸님 15:09:40 'B' 로 감속 쪽만 그대로), 다른 차·콤마 종방향 아닌 현대 그대로(c) · 보낸 SCC12 StopReq 1·
요구 0 을 판다가 받음(d) — 옛 시험 손 0.
"""
import math

import numpy as np
import pytest

from opendbc.car.car_helpers import interfaces
from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.car.structs import CarControl, car
from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.common.realtime import DT_CTRL, DT_MDL
from openpilot.kovapilot.addon import plannerd as kova_plannerd
from openpilot.kovapilot.bridges.launch_runtime import LaunchRuntime
from openpilot.kovapilot.longitudinal import launch_profile as lp
from openpilot.kovapilot.longitudinal import stand_creep as sc
from openpilot.kovapilot.longitudinal import velocity_feedback as vf
from openpilot.kovapilot.longitudinal.stop_go import stop_go_available
from openpilot.kovapilot.tests import test_startsoft_1228 as ss
from openpilot.kovapilot.tests import test_stopgo_1223 as sg
from openpilot.kovapilot.tests import test_velocity_feedback_1219 as vt
from openpilot.kovapilot.tests.test_camera_runtime import planner_inputs
from openpilot.selfdrive.controls.lib import longcontrol
from openpilot.selfdrive.controls.lib.longcontrol import LongControl, LongCtrlState

P = log.LongitudinalPersonality
LEVELS = [P.aggressive, P.standard, P.relaxed, P.moreRelaxed]
SORENTO_FLAGS = 134906240  # the 12/19 car's CarParams.flags (kova_setstop_1219 RESULT 1). KOVA: 12/19 쏘렌토 flags
CAN = ["KIA_SORENTO", "HYUNDAI_SONATA"]
CANFD = ["HYUNDAI_IONIQ_9", "KIA_EV6"]
OTHERS = ["TOYOTA_RAV4_TSS2", "HONDA_CIVIC", "HONDA_CIVIC_BOSCH", "CHEVROLET_BOLT_EUV", "CHEVROLET_VOLT", "FORD_ESCAPE_MK4",
          "FORD_F_150_MK14", "TESLA_MODEL_3", "VOLKSWAGEN_GOLF_MK7", "SUBARU_OUTBACK", "NISSAN_LEAF"]
LIMITS = (-3.5, 2.0)
ZERO_S, CAP, ROLL, CAP_S = 0.2, 0.3, 0.4 / 3.6, 1.5  # the numbers of kova_stopgo2_1223, unchanged. KOVA: 숫자 그대로


def car_params(name, long=True, radar=False):
  """The platform with openpilot longitudinal (radar: not radarUnavailable); KIA_SORENTO with the 12/19 car's flags."""
  CP = interfaces[name].get_non_essential_params(name)
  CP.openpilotLongitudinalControl = long
  CP.pcmCruise = not long
  CP.radarUnavailable = not radar
  CP.longitudinalActuatorDelay = 0.5
  if name == "KIA_SORENTO":
    CP.flags = SORENTO_FLAGS
  return CP


def car_state(v, standstill=False, a_ego=0.0):
  return car.CarState(vEgo=float(v), aEgo=float(a_ego), standstill=bool(standstill))


def stop_scene(plan=-0.3, roll_after=None, pitch=math.nan, pitch_after=None, go_after=None):
  """pid 0.5 s braking -0.6 at 1.0 m/s, the planner stops (`plan`) at 0.25 m/s for 0.3 s, the car stands 2 s (target -0.2 or `plan`
  if stronger). roll_after: frames after it stood, the wheels roll (0.12 m/s, standstill off; CAN has no rolling back bit);
  pitch_after: that pitch from 0.6 s standing; go_after: the stop ends then (target +0.4). Frames (CS, a_target, should_stop, pitch)."""
  steps = [(car_state(1.0), -0.6, False, pitch) for _ in range(50)]
  steps += [(car_state(0.25), plan, True, pitch) for _ in range(30)]
  for k in range(200):
    rolled = roll_after is not None and k >= roll_after
    p = pitch_after if pitch_after is not None and k >= 60 else pitch
    if go_after is not None and k >= go_after:
      steps.append((car_state(0.0, standstill=True), 0.4, False, p))
    else:
      steps.append((car_state(0.12 if rolled else 0.0, standstill=not rolled), plan if plan < -0.3 else -0.2, True, p))
  return steps


SCENES = {
  "plain": {}, "strong_plan": {"plan": -1.2}, "rolls": {"roll_after": 50}, "uphill_2deg": {"pitch": 2.0},
  "uphill_while_zero": {"pitch": 0.0, "pitch_after": 2.0}, "goes": {"go_after": 100},
}


def run(CP, steps, stock=False, monkeypatch=None, v_plan=None):
  """LongControl outputs and states; stock: the KOVA stop hook made the identity (the stock stopping ramp)."""
  if stock:
    monkeypatch.setattr(longcontrol, "apply_stop_go", lambda loc, CS, a, out: out, raising=False)
  loc = LongControl(CP)
  outs, states = [], []
  for CS, a, stop, pitch in steps:
    loc.kova_pitch_deg = pitch
    loc.kova_v_plan_now = v_plan
    outs.append(float(loc.update(True, CS, a, stop, LIMITS)))
    states.append(loc.long_control_state)
  if stock:
    monkeypatch.undo()
  return outs, states


def same(a, b):
  return np.asarray(a, dtype=float).tobytes() == np.asarray(b, dtype=float).tobytes()


# --- a: the end of a stop and the go cap, CAN = CAN-FD ------------------------------------------------------------------------

@pytest.mark.parametrize("scene", SCENES)
@pytest.mark.parametrize("ref", CANFD)
@pytest.mark.parametrize("name", CAN)
def test_a_can_stopping_is_the_canfd_value(name, ref, scene):
  """The same input, the same outputs and states as the CAN-FD car (kiV the same: 0). KOVA: 같은 입력이면 CAN-FD 와 같은 값."""
  CP, CPr = car_params(name), car_params(ref)
  assert list(CP.longitudinalTuning.kiV) == list(CPr.longitudinalTuning.kiV) and CP.stopAccel == CPr.stopAccel == -2.0
  steps = stop_scene(**SCENES[scene])
  assert run(CP, steps) == run(CPr, steps)


@pytest.mark.parametrize("name", CAN)
def test_a_can_stopping_values(name, monkeypatch):
  """The plan followed (never above 0), 0 from 0.2 s standing with the stop request (state stopping), stopAccel once it rolls, an
  uphill (2 degrees) as before, the pid frames as before. KOVA: 계획 따름·선 뒤 0.2초 0(StopReq)·구르면 -2.0·오르막·pid 그대로."""
  CP = car_params(name)
  outs, states = run(CP, stop_scene())
  assert outs[50:80] == [-0.3] * 30  # stopping at 0.25 m/s: min(plan, 0), not the ramp
  n0 = 80 + round(ZERO_S / DT_CTRL)
  assert all(o == 0.0 for o in outs[n0:]) and all(s == LongCtrlState.stopping for s in states[50:])
  assert all(o == -0.2 for o in outs[80:n0])  # standing under 0.2 s: still the plan
  stock = run(CP, stop_scene(), stock=True, monkeypatch=monkeypatch)
  assert same(outs[:50], stock[0][:50])  # not stopping: as before
  rolled, _ = run(CP, stop_scene(roll_after=50))
  assert all(o == CP.stopAccel for o in rolled[130:])  # rolled while held at 0: -2.0 to the end of the stop
  up, up_states = run(CP, stop_scene(pitch=2.0))
  assert (up, up_states) == run(CP, stop_scene(pitch=2.0), stock=True, monkeypatch=monkeypatch)  # the uphill: the stock ramp
  zero_up, _ = run(CP, stop_scene(pitch=0.0, pitch_after=2.0))
  assert all(o == CP.stopAccel for o in zero_up[140:])  # an uphill seen while held at 0: -2.0 at once


@pytest.mark.parametrize("personality", LEVELS)
@pytest.mark.parametrize("name", CAN)
def test_a_go_cap_on_can_as_on_canfd(name, personality):
  """test_stopgo_1223's launch (no lead) with the go cap LaunchRuntime gives the car: the CAN-FD rows, capped at +0.3 until the wheels
  roll. KOVA: 출발 +0.3 묶음 = CAN-FD 와 같은 장."""
  rt = LaunchRuntime(car_params(name))
  assert rt.go_cap
  rt.select(personality)
  assert rt.profile.go_cap
  ref = LaunchRuntime(car_params(CANFD[0]))
  for kw in ({"roll_s": 0.95}, {"roll_s": None}, {"roll_s": 1.2, "dip_s": 0.5}):
    rows = sg.launch(personality, go_cap=rt.go_cap, **kw)
    assert rows == sg.launch(personality, go_cap=ref.go_cap, **kw)
    before = [o for t, o, s in rows if t is not None and t < (kw["roll_s"] or CAP_S) - 1e-9]
    assert before and max(before) <= CAP + 1e-9


def plannerd_launch(CP, monkeypatch):
  params = Params()
  monkeypatch.setattr(kova_plannerd, "param_stamp", lambda *a: None)
  monkeypatch.setattr(kova_plannerd, "read_profiles", lambda p: {})
  clock = [10_000_000_000]
  monkeypatch.setattr(kova_plannerd.time, "monotonic_ns", lambda: clock[0])

  class SM(dict):
    logMonoTime = {"modelV2": 0}
  params.remove("ChestnutActive")
  loop = kova_plannerd.plannerd_addon(CP, params, SM(planner_inputs(vEgo=0.0, vCruise=60.0)))
  launch = next(loop)["launch"]
  params.put_bool("ChestnutActive", True, block=True)  # the big model takes over
  clock[0] += 200_000_000
  next(loop)
  switched = next(loop)["launch"].model_switched_ns
  params.remove("ChestnutActive")
  return launch, switched


@pytest.mark.parametrize("name", CAN)
def test_a_plannerd_gives_can_the_go_cap(name, monkeypatch):
  launch, _ = plannerd_launch(car_params(name), monkeypatch)
  assert launch is not None and launch.go_cap


# --- b: not opened on CAN -------------------------------------------------------------------------------------------------

@pytest.mark.parametrize("radar", [False, True])
@pytest.mark.parametrize("name", CAN)
def test_b_radar_features_stay_canfd(name, radar, monkeypatch):
  """stop_go_available (the CAN-FD gate) and the stand creep off, the go cap's first step off (as before); the model switch time
  from plannerd as on CAN-FD. KOVA: CAN 은 stop_go_available·다가감·+0.15 첫 단 지금처럼 없음 · 모델 바뀐 시각은 CAN-FD 처럼 받음."""
  CP = car_params(name, radar=radar)
  assert not stop_go_available(CP)
  assert not sc.creep_car(CP) and not sc.StandCreep(CP, DT_MDL).enabled
  rt = LaunchRuntime(CP)
  rt.select(P.standard)
  assert not getattr(rt.profile, "go_soft_on", False) or not rt.profile.go_cap  # no +0.15 first step armed on CAN
  launch, switched = plannerd_launch(CP, monkeypatch)
  # KOVA kova_sorstopfix_1229 (janpoo 12/29 16:29:26 message 1587371959094743123 'C', parent 16:41 C'): plannerd gives CAN the model
  # switch time as on CAN-FD (plannerd_launch's switch at 10.2 s). KOVA: CAN 도 CAN-FD 처럼 모델 바뀐 시각을 받음(16:29:26 'C' · 부모 16:41 C').
  assert switched == 10_200_000_000
  assert launch is None or not getattr(launch, "go_soft_on", False) or not launch.go_cap


@pytest.mark.parametrize("level", LEVELS)
def test_b_can_radar_lead_no_first_step(level, monkeypatch):
  """test_startsoft_1228's closed loop on a Hyundai CAN car with a radar, standing behind a lead that leaves (the model path going):
  the same frames as with the first step made the one step - no +0.15 on CAN, no creep. KOVA: CAN 레이더 차 +0.15 첫 단 없음·다가감 없음."""
  CP = car_params("HYUNDAI_SONATA", radar=True)

  def lead(t):
    return {"track": 7001, "x": 9.0 + max(0.0, t - 3.0), "v": 1.0 if t >= 3.0 else 0.0, "radar": True}

  def go(t, v):
    return (True, 0.02, 6.2 if t >= 2.5 else 2.0)
  new = ss.drive(level, CP=CP, lead=lead, jump_kmh=1.9, seconds=12.0, model=go)
  monkeypatch.setattr(lp, "GO_SOFT_ACCEL", lp.GO_CAP_ACCEL)
  monkeypatch.setattr(sc, "GO_SOFT_ACCEL", sc.CREEP_ACCEL)
  monkeypatch.setattr(sc, "CREEP_SAFE_SPEED", sc.CREEP_SPEED)
  one_step = ss.drive(level, CP=CP, lead=lead, jump_kmh=1.9, seconds=12.0, model=go)
  assert [(r["a"], r["stop"], r["v"]) for r in new] == [(r["a"], r["stop"], r["v"]) for r in one_step]
  assert not any(r["creep"] or r["fcw"] for r in new)


# --- c: the speed feedback ------------------------------------------------------------------------------------------------

@pytest.mark.parametrize("name", CAN)
def test_c_hyundai_kia_both_sides(name, monkeypatch):
  """kova_velfb_1218 A (the old output plus KP x (plan speed now - vEgo), both sides) byte for byte on 1000 random frames - the stop hook
  made the identity so only the feedback is compared. KOVA: 현대·기아 CAN 콤마 종방향 = 양쪽(A 와 바이트 같음)."""
  monkeypatch.setattr(longcontrol, "apply_stop_go", lambda loc, CS, a, out: out, raising=False)
  CP = car_params(name)
  vt.assert_same_run(LongControl(CP), vt.ALongControl(CP), vt.random_frames(np.random.default_rng(1229), 1000))


@pytest.mark.parametrize("name", CANFD)
def test_c_hyundai_kia_canfd_braking_side_only(name, monkeypatch):
  """janpoo 15:09:40 'B': Hyundai / Kia CAN-FD with openpilot longitudinal keeps the braking side only - the old value (min(feedback, 0),
  kova_velfbc_1219 C) byte for byte on the same 1000 random frames, the stop hook made the identity.
  KOVA: (장푸님 15:09:40 'B') 현대·기아 CAN-FD 콤마 종방향 = 감속 쪽만 지금 그대로(C 와 바이트 같음)."""
  monkeypatch.setattr(longcontrol, "apply_stop_go", lambda loc, CS, a, out: out, raising=False)
  CP = car_params(name)
  vt.assert_same_run(LongControl(CP), vt.CLongControl(CP), vt.random_frames(np.random.default_rng(1229), 1000))


@pytest.mark.parametrize("name", CAN)
def test_c_slower_than_the_plan_asks_more(name):
  """At 3.0 m/s on a plan 0.5 m/s faster: the plan's acceleration + 0.5 (upAccelCmd +0.5, kp 1.0). KOVA: 계획보다 0.5 m/s 느리면 +0.5 더 요구."""
  LoC = vt.engaged(LongControl, car_params(name), 3.0)
  LoC.kova_v_plan_now = 3.5
  out = LoC.update(True, vt.car_state(3.0, -0.2), -0.2, False, LIMITS)
  assert LoC.pid.p == pytest.approx(0.5, abs=1e-12) and float(out) == pytest.approx(0.3, abs=1e-12)


@pytest.mark.parametrize("name", CANFD)
def test_c_b_canfd_slower_than_the_plan_asks_nothing_more(name):
  """janpoo 15:09:40 'B': the same frame on CAN-FD - nothing more (upAccelCmd 0, the plan's -0.2 as it is), as before.
  KOVA: (장푸님 15:09:40 'B') CAN-FD 는 계획보다 0.5 m/s 느려도 더 요구 0(지금 그대로)."""
  LoC = vt.engaged(LongControl, car_params(name), 3.0)
  LoC.kova_v_plan_now = 3.5
  out = LoC.update(True, vt.car_state(3.0, -0.2), -0.2, False, LIMITS)
  assert LoC.pid.p == 0.0 and float(out) == pytest.approx(-0.2, abs=1e-12)


@pytest.mark.parametrize("name", CAN + CANFD)
def test_c_b_both_sides_gate(name):
  """janpoo 15:09:40 'B': both_sides is CAN only - KIA_SORENTO (the 12/19 flags) and HYUNDAI_SONATA yes, HYUNDAI_IONIQ_9 and KIA_EV6 no,
  and a CAN car with HyundaiFlags.CANFD set no. KOVA: (장푸님 15:09:40 'B') 양쪽 문 = CAN 만, CAN-FD 표시가 켜지면 아님."""
  CP = car_params(name)
  assert vf.both_sides(CP) is (name in CAN)
  CP.flags = int(CP.flags) | int(HyundaiFlags.CANFD)
  assert vf.both_sides(CP) is False
  assert vf.both_sides(None) is False


@pytest.mark.parametrize("long", [None, True])
@pytest.mark.parametrize("name", OTHERS)
def test_c_other_cars_braking_side_only(name, long):
  """Every other brand (their CarParams, and with openpilot longitudinal): the braking side only, byte for byte as before.
  KOVA: 다른 차는 감속 쪽만 그대로(바이트 같음)."""
  CP = vt.car_params(name)
  if long is not None:
    CP.openpilotLongitudinalControl = long
  vt.assert_same_run(LongControl(CP), vt.CLongControl(CP), vt.random_frames(np.random.default_rng(19), 1000))


@pytest.mark.parametrize("name", CAN + CANFD)
def test_c_hyundai_without_openpilot_longitudinal_as_before(name):
  CP = car_params(name, long=False)
  vt.assert_same_run(LongControl(CP), vt.CLongControl(CP), vt.random_frames(np.random.default_rng(19), 1000))


# --- d: the frames to the car ---------------------------------------------------------------------------------------------

def sorento_chain(stock=False, monkeypatch=None):
  """The stop scene through LongControl and the KIA_SORENTO CAN car controller (moved radar, openpilot longitudinal): per frame
  i the sent SCC frames (addr, dat, bus). KOVA: 쏘렌토 CAN 차 제어기로 보낸 SCC 장."""
  from opendbc.car.hyundai.interface import CarInterface
  from opendbc.car.hyundai.tests.test_radar_scc_moved_1207 import FINGERPRINTS, params
  from opendbc.car.hyundai.values import CAR, HyundaiFlags
  CP = params(CAR.KIA_SORENTO, FINGERPRINTS["fca_bus2"], True, False, kova_radar_scc_moved=True)
  assert CP.openpilotLongitudinalControl and not CP.pcmCruise and not CP.flags & HyundaiFlags.CANFD
  if stock:
    monkeypatch.setattr(longcontrol, "apply_stop_go", lambda loc, CS, a, out: out, raising=False)
  CI = CarInterface(CP)
  CI.update([(10_000_000, [])])
  loc = LongControl(CP)
  frames = []
  for i, (CS, a, stop, pitch) in enumerate(stop_scene()):
    loc.kova_pitch_deg = pitch
    cc = CarControl.new_message()
    cc.enabled = cc.longActive = True
    cc.actuators.accel = float(loc.update(True, CS, a, stop, LIMITS))
    cc.actuators.longControlState = loc.long_control_state
    _, sends = CI.apply(cc.as_reader(), (i + 2) * 10_000_000)
    frames += [(i, (m[0], bytes(m[1]), m[2])) for m in sends if m[0] in (0x420, 0x421, 0x50A)]
  if stock:
    monkeypatch.undo()
  return CP, frames


def scc12(msg):
  from opendbc.can import CANParser
  from opendbc.car import Bus
  from opendbc.car.can_definitions import CanData
  from opendbc.car.hyundai.values import CAR, DBC
  addr, dat, bus = msg
  parser = CANParser(DBC[CAR.KIA_SORENTO][Bus.pt], [("SCC12", math.nan)], bus)
  parser.update([(10_000_000, [CanData(addr, dat, bus)])])
  return parser.vl["SCC12"]


def test_d_sorento_sends_stop_req_and_zero(monkeypatch):
  """Standing 0.2 s: SCC12 StopReq 1, aReqRaw 0, aReqValue 0 (the CAN car controller as it is); panda's hyundai safety takes every
  SCC frame; before the stop the frames are the ones of before. KOVA: 선 뒤 0.2초 SCC12 StopReq 1·aReqRaw 0·aReqValue 0, 판다 통과,
  서기 전 장 그대로."""
  from opendbc.car import structs
  from opendbc.safety.tests.libsafety import libsafety_py
  CP, frames = sorento_chain()
  n0 = 80 + round(ZERO_S / DT_CTRL)
  stood = [scc12(m) for i, m in frames if m[0] == 0x421 and i >= n0 + 1]
  assert stood and all(v["StopReq"] == 1 and v["aReqRaw"] == 0.0 and v["aReqValue"] == 0.0 for v in stood)
  _, old = sorento_chain(stock=True, monkeypatch=monkeypatch)
  assert [f for f in frames if f[0] < 50] == [f for f in old if f[0] < 50]
  safety = libsafety_py.libsafety
  assert safety.set_safety_hooks(structs.CarParams.SafetyModel.hyundai, CP.safetyConfigs[0].safetyParam) == 0
  safety.init_tests()
  safety.set_controls_allowed(True)
  for _, (addr, dat, bus) in frames:
    assert safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)), hex(addr)
