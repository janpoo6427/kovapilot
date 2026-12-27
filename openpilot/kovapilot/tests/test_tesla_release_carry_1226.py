"""KOVA kova_teslasyncfix_1226 (janpoo 12/26 09:13:36 message 1586175113232130169 '… 악셀을 밟았다 뗄때 속도 감속 없이 자연스럽게 이어지게',
10:30:24 message 1586194440807252052 '추천대로 적용해줘' = decision 1 A): the carry after the accelerator release (release_carry.py). New tests.
- the floor: min(max(mean aEgo of the 0.3 s before, 0) + 0.3, 1.0) held 0.8 s, then straight to 0 in 0.4 s, gone at 1.2 s
- on only with: the sync on, engaged 1 s, TACC on, pressed over 0.3 s of the last 1 s, over 30 km/h, target >= release speed - 0.5,
  no brake, no kova cap, no FCW / stop; each one alone keeps it off
- ends for good (until the next release) on: brake, the pedal, openpilot off, target under release - 0.5, sync off, a kova cap, under
  30 km/h, FCW / stop / forced deceleration
- never over the lead / model / cap candidates (only the cruise candidate lifted), rises at most 4.9 m/s^3, a frame with no floor is the
  output itself; other cars, a Tesla without the tick flag and the setting off: nothing
- the planner itself (Tesla CP with the tick flag): the same bytes as with the sync off on every frame but the carry's, more on those
KOVA kova_teslasyncfix_1226: 뗄 때 가속 이어주기 새 시험 — 바닥 꼴·0.8 s·0.4 s · 켬/끔 조건 하나씩 · 불변(후보 밑·jerk) · 바닥 0 = 출력 그대로 ·
다른 차·비트 없음·설정 끔 = 바뀜 0 · 계획기 통째(테슬라) 동기화 끔과 견줌."""
from types import SimpleNamespace

import pytest

from opendbc.car.interfaces import ACCEL_MAX, ACCEL_MIN
from opendbc.car.structs import car
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.longitudinal import release_carry as rc
from openpilot.kovapilot.longitudinal.release_carry import ReleaseCarry, release_carry_car
from openpilot.kovapilot.tests.test_camera_runtime import planner_inputs
from openpilot.kovapilot.tests.test_tesla_set_speed_tick_1219 import hw45
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner

FRAMES_S = round(1 / DT_MDL)  # 20 planner frames a second
HOLD, RAMP = round(rc.HOLD_S / DT_MDL), round(rc.RAMP_S / DT_MDL)


def test_the_numbers():
  assert (rc.CARRY_BOOST, rc.CARRY_MAX, rc.HOLD_S, rc.RAMP_S, rc.PRE_S) == (0.3, 1.0, 0.8, 0.4, 0.3)
  assert (rc.PRESS_WINDOW_S, rc.PRESS_MIN_S, rc.TARGET_MARGIN_KPH, rc.MIN_SPEED_KPH, rc.ENGAGED_MIN_S) == (1.0, 0.3, 0.5, 30.0, 1.0)
  assert rc.JERK_UP == 4.9 and rc.CRUISE_INDEX == 1


class Drive:
  """ReleaseCarry.apply frame by frame at the planner's 20 Hz: candidates [lead MPC, cruise, model] (+ more), the output = their min."""

  def __init__(self, CP=None, sync=True):
    self.sync = sync
    self.carry = ReleaseCarry(hw45() if CP is None else CP, DT_MDL, sync_on=lambda _now: self.sync)
    self.output = 0.0
    self.frame = 0

  def step(self, *, gas=False, brake=False, v_kph=55.0, target_kph=56.0, a_ego=0.0, engaged=True, tacc=True, cruise=0.0, lead=5.0,
           model=5.0, extra=(), reset=False, fcw=False, stop=False, force_decel=False, limit_reason=0, cap_followed=False,
           radar_lead=False):
    sm = {"carState": SimpleNamespace(gasPressed=gas, brakePressed=brake, vEgo=v_kph * CV.KPH_TO_MS, aEgo=a_ego, vCruise=target_kph,
                                      cruiseState=SimpleNamespace(enabled=tacc)),
          "selfdriveState": SimpleNamespace(enabled=engaged), "controlsState": SimpleNamespace(forceDecel=force_decel),
          "radarState": SimpleNamespace(leadOne=SimpleNamespace(present=radar_lead), leadTwo=SimpleNamespace(present=False))}
    candidates = [(lead, "lead0", False), (cruise, "cruise", False), (model, "e2e", False)] + [(a, "cruise", False) for a in extra]
    base = min(c[0] for c in candidates)
    a_prev = self.output
    out = self.carry.apply(sm, candidates, base, a_prev, now_ns=self.frame * 50_000_000, reset_state=reset, fcw=fcw, should_stop=stop,
                           limit_reason=limit_reason, cap_followed=cap_followed)
    self.output = float(min(max(out, ACCEL_MIN), ACCEL_MAX))
    self.frame += 1
    return out, base

  def run(self, frames, **kw):
    return [self.step(**kw) for _ in range(frames)]

  def press_and_release(self, *, press_s=1.0, a_press=0.4, v_kph=55.0, target_kph=None, **release):
    target = v_kph + 1.0 if target_kph is None else target_kph
    self.run(2 * FRAMES_S, v_kph=v_kph, target_kph=target)  # engaged 2 s
    # pressed: the planner resets to aEgo (its cruise candidate starts there), so the last output is about aEgo
    self.run(round(press_s * FRAMES_S), gas=True, v_kph=v_kph, a_ego=a_press, reset=True, cruise=a_press, target_kph=target)
    return self.step(**({"v_kph": v_kph, "target_kph": target} | release))


def floors(drive, frames=HOLD + RAMP + 4, **kw):
  out = []
  for _ in range(frames):
    a, base = drive.step(**({"v_kph": 55.0, "target_kph": 56.0} | kw))
    out.append(round(a - base, 6) if a != base else 0.0)
  return out


# ---- the floor --------------------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("a_press,expected", [(0.4, 0.7), (0.42, 0.72), (-0.4, 0.3), (0.0, 0.3), (0.89, 1.0), (1.5, 1.0)])
def test_floor_value(a_press, expected):
  drive = Drive()
  a, _base = drive.press_and_release(a_press=a_press)
  assert drive.carry.last["reason"] == "on" and drive.carry.floor_max == pytest.approx(expected)
  # from the last output (aEgo while pressed: the planner's reset) at most 4.9 m/s^3 a frame
  assert a <= max(a_press, 0.0) + rc.JERK_UP * DT_MDL + 1e-9


def test_floor_shape_hold_then_ramp():
  drive = Drive()
  first, base = drive.press_and_release(a_press=0.4)
  rest = floors(drive)
  shape = [first - base] + rest
  # rises at 0.245 a frame from the pressed 0.4 (the last output), held at 0.7 until 0.8 s
  assert shape[0] == pytest.approx(min(0.7, 0.4 + 0.245))
  assert all(s == pytest.approx(0.7) for s in shape[1:HOLD])
  # 0.8 s -> 1.2 s straight to 0
  for i in range(RAMP):
    assert shape[HOLD + i] == pytest.approx(0.7 * (RAMP - i) / RAMP), i
  assert shape[HOLD + RAMP:] == [0.0] * (len(shape) - HOLD - RAMP)
  assert drive.carry.ended == "time" and not drive.carry.active


def test_floor_rise_and_fall_within_the_jerk():
  drive = Drive()
  prev = drive.output
  drive.press_and_release(a_press=0.0)
  outs = [drive.output]
  for _ in range(HOLD + RAMP):
    drive.step()
    outs.append(drive.output)
  steps = [b - a for a, b in zip([prev] + outs[:-1], outs, strict=True)]
  assert max(steps) <= rc.JERK_UP * DT_MDL + 1e-9
  assert min(steps[1:]) >= -(rc.CARRY_MAX / rc.RAMP_S) * DT_MDL - 1e-9  # the ramp: at most 2.5 m/s^3 down


# ---- on: each condition alone keeps it off -------------------------------------------------------------------------------------
@pytest.mark.parametrize("name,kw", [
  ("sync", {"sync": False}),
  ("tacc", {"tacc": False}),
  ("speed", {"v_kph": 29.9}),
  ("target", {"target_kph": 54.4}),
  ("brake", {"brake": True}),
  ("cap", {"limit_reason": 5}),
  ("cap", {"cap_followed": True}),
  ("fcw", {"fcw": True}),
  ("fcw", {"stop": True}),
  ("fcw", {"force_decel": True}),
])
def test_on_conditions(name, kw):
  drive = Drive()
  if "sync" in kw:
    drive.sync = kw.pop("sync")
  v = kw.pop("v_kph", 55.0)
  a, base = drive.press_and_release(v_kph=v, target_kph=kw.pop("target_kph", None), **kw)
  assert a == base and drive.carry.last["reason"] == f"not:{name}"
  assert floors(drive, v_kph=max(v, 31.0)) == [0.0] * (HOLD + RAMP + 4)


def test_on_needs_the_press_and_the_engagement():
  drive = Drive()
  drive.run(2 * FRAMES_S)
  drive.run(6, gas=True, a_ego=0.4, reset=True)  # 0.30 s: not over 0.3 s
  a, base = drive.step()
  assert a == base and drive.carry.last["reason"] == "not:press"
  drive = Drive()
  drive.run(7, gas=True, a_ego=0.4, reset=True)  # 0.35 s
  a, base = drive.step()
  assert a == base and drive.carry.last["reason"] == "not:engaged"  # engaged only 0.35 s
  drive = Drive()
  drive.run(14)  # engaged 0.7 s, then 0.35 s pressed: 1.05 s engaged
  drive.run(7, gas=True, a_ego=0.4, reset=True)
  a, base = drive.step()
  assert a > base and drive.carry.last["reason"] == "on"
  drive = Drive()
  drive.run(2 * FRAMES_S, engaged=False)
  drive.run(10, engaged=True)
  drive.run(9, gas=True, a_ego=0.4, reset=True)  # engaged 0.95 s at the release
  a, base = drive.step()
  assert a == base and drive.carry.last["reason"] == "not:engaged"
  # the target at the release speed - 0.4 starts (- 0.5 is the edge)
  drive = Drive()
  a, base = drive.press_and_release(target_kph=54.6)
  assert a > base


# ---- off: each condition ends it for good (until the next release) -------------------------------------------------------------
@pytest.mark.parametrize("name,kw", [
  ("brake", {"brake": True}),
  ("gas", {"gas": True}),
  ("off", {"engaged": False}),
  ("target", {"target_kph": 54.4}),
  ("sync", {"sync": False}),
  ("cap", {"limit_reason": 1}),
  ("cap", {"cap_followed": True}),
  ("speed", {"v_kph": 29.9}),
  ("fcw", {"fcw": True}),
  ("fcw", {"stop": True}),
  ("fcw", {"force_decel": True}),
])
def test_off_conditions(name, kw):
  drive = Drive()
  a, base = drive.press_and_release()
  assert a > base
  floors(drive, frames=3)
  if "sync" in kw:
    drive.sync = kw.pop("sync")
  a, base = drive.step(**({"v_kph": 55.0, "target_kph": 56.0} | kw))
  assert a == base and drive.carry.ended == name and not drive.carry.active
  drive.sync = True
  if name == "gas":
    # the pedal again is a new press: its release decides anew - within 1 s of the first press it counts that press too (pressed more
    # than 0.3 s of the last 1 s), so it starts again from the mean aEgo of the last 0.3 s (here 0.4 once and 0 five frames)
    a, base = drive.step()
    assert drive.carry.last["reason"] == "on" and drive.carry.floor_max == pytest.approx(0.3 + 0.4 / 6)
    return
  assert floors(drive) == [0.0] * (HOLD + RAMP + 4)  # not again by itself
  a, base = drive.press_and_release()  # the next release starts anew
  assert a > base and drive.carry.last["reason"] == "on"


def test_reset_frame_after_the_release_keeps_it():
  # the frame of the release may still read longitudinal control off (the planner's reset): nothing that frame, the floor the next
  drive = Drive()
  a, base = drive.press_and_release(reset=True)
  assert a == base and drive.carry.active and drive.carry.last["floor"] == pytest.approx(0.7)
  a, base = drive.step()
  assert a > base


# ---- the invariants ---------------------------------------------------------------------------------------------------------
def test_never_over_the_lead_model_or_caps():
  # the model lower than the floor: the model (08:57:29 of 12/26), the lead lower than the cruise: the lead as it is (09:23:08)
  for kw, expected in (({"model": 0.2}, 0.2), ({"lead": -0.3, "radar_lead": True}, -0.3), ({"extra": (0.1,)}, 0.1),
                       ({"lead": 0.5, "model": 0.6, "radar_lead": True}, 0.5)):
    drive = Drive()
    drive.press_and_release(**kw)
    drive.step(**kw)
    a, base = drive.step(**kw)
    assert a == pytest.approx(max(base, min(0.7, expected))), kw
    others = [kw.get("lead", 5.0)] * kw.get("radar_lead", False) + [kw.get("model", 5.0), *kw.get("extra", ())]
    assert a <= min(others) + 1e-9 or a == base


def test_without_a_radar_lead_the_mpc_is_no_bound():
  # no radard lead: the MPC has its fast fake lead and yref 0 only, its value just fades the acceleration - the floor goes over it
  drive = Drive()
  drive.press_and_release(lead=0.1)
  drive.step(lead=0.1)
  a, base = drive.step(lead=0.1)
  assert base == 0.0 and a == pytest.approx(0.7)
  drive = Drive()
  drive.press_and_release(lead=0.1, radar_lead=True)
  drive.step(lead=0.1, radar_lead=True)
  a, base = drive.step(lead=0.1, radar_lead=True)
  assert a == pytest.approx(0.1)


def test_no_floor_frame_is_the_output_itself():
  drive = Drive()
  marker = object()
  # the output object is returned as it is whenever there is no floor (also with the floor under it)
  drive.run(2 * FRAMES_S)
  sm = {"carState": SimpleNamespace(gasPressed=False, brakePressed=False, vEgo=15.0, aEgo=0.0, vCruise=56.0,
                                    cruiseState=SimpleNamespace(enabled=True)),
        "selfdriveState": SimpleNamespace(enabled=True), "controlsState": SimpleNamespace(forceDecel=False)}
  assert drive.carry.apply(sm, [], marker, 0.0, now_ns=0, reset_state=False, fcw=False, should_stop=False, limit_reason=0,
                           cap_followed=False) is marker
  drive = Drive()
  drive.press_and_release(cruise=0.9)  # the cruise candidate over the floor: the output (0.9 here is the min of 0.9 / 5 / 5)
  a, base = drive.step(cruise=0.9)
  assert a == base == 0.9


@pytest.mark.parametrize("CP", [
  car.CarParams(brand="hyundai", openpilotLongitudinalControl=True, pcmCruise=False),
  car.CarParams(brand="toyota", openpilotLongitudinalControl=True, pcmCruise=True),
  hw45(alt_exp=0),  # a Tesla without the tick flag (the sync was off at the start, or DisengageOnAccelerator)
  hw45(alpha=False),  # stock TACC
])
def test_other_cars_and_no_flag_nothing(CP):
  assert not release_carry_car(CP)
  drive = Drive(CP)
  assert not drive.carry.enabled and drive.carry.sync_on is not None  # (the test's stand-in; a real start makes none)
  assert ReleaseCarry(CP, DT_MDL).sync_on is None
  a, base = drive.press_and_release()
  assert a == base and floors(drive) == [0.0] * (HOLD + RAMP + 4)


def test_the_tick_flag_tesla_is_the_car():
  assert release_carry_car(hw45())


# ---- the planner itself ------------------------------------------------------------------------------------------------------
def _planner(sync: bool) -> LongitudinalPlanner:
  planner = LongitudinalPlanner(hw45())
  planner.kova_release_carry = ReleaseCarry(planner.CP, DT_MDL, sync_on=lambda _now: sync)
  return planner


def _frames():
  """3 s at 55 km/h, then 1 s pressed (+0.4, longitudinal control off), the release (still off that frame), 3 s after (-0.5: the regen
  as the car did it, open loop), then a new press (reset) and 1 s more."""
  rows = [{"v": 55.0, "a": 0.0, "gas": False, "long": "pid"}] * (3 * FRAMES_S)
  rows += [{"v": 55.0 + 0.4 * 3.6 * DT_MDL * i, "a": 0.4, "gas": True, "long": "off"} for i in range(FRAMES_S)]
  v_rel = rows[-1]["v"]
  rows += [{"v": v_rel, "a": 0.0, "gas": False, "long": "off"}]
  rows += [{"v": v_rel - 0.5 * 3.6 * DT_MDL * i, "a": -0.5, "gas": False, "long": "pid"} for i in range(3 * FRAMES_S)]
  rows += [{"v": rows[-1]["v"], "a": 0.2, "gas": True, "long": "off"}] * 5
  rows += [{"v": rows[-1]["v"], "a": 0.0, "gas": False, "long": "pid"}] * FRAMES_S
  return rows, v_rel


def test_the_planner_same_bytes_but_the_carry():
  rows, v_rel = _frames()
  outs = {}
  for sync in (False, True):
    planner = _planner(sync)
    sm = planner_inputs(vEgo=55.0 * CV.KPH_TO_MS, vCruise=56.0)
    sm.logMonoTime = {"modelV2": 0}
    out, applied = [], []
    for i, r in enumerate(rows):
      state = sm["carState"]
      state.vEgo, state.aEgo, state.gasPressed = r["v"] * CV.KPH_TO_MS, r["a"], r["gas"]
      state.vCruise = round(max(56.0, v_rel), 0) if i >= 3 * FRAMES_S else 56.0
      state.cruiseState.enabled = True
      sm["controlsState"].longControlState = r["long"]
      sm["carControl"].longActive = r["long"] != "off"
      sm.logMonoTime = {"modelV2": i * 50_000_000}
      planner.update(sm, now_ns=i * 50_000_000)
      out.append(planner.output_a_target)
      applied.append(planner.kova_release_carry.last["applied"])
    outs[sync] = (out, applied)
  off, on = outs[False][0], outs[True][0]
  rel = 4 * FRAMES_S  # the release frame
  assert off[:rel + 1] == on[:rel + 1]  # every frame before (and the release frame: control still off) the same bytes
  floored = [i for i, x in enumerate(outs[True][1]) if x]
  assert floored and floored[0] == rel + 1 and floored[-1] < rel + 1 + HOLD + RAMP
  # the floored frames: over the sync-off run, never over the model candidate (planner_inputs: desiredAcceleration 1.0)
  assert all(on[i] >= off[i] for i in floored) and all(on[i] <= 1.0 + 1e-6 for i in floored)
  assert any(on[i] > off[i] + 0.1 for i in floored)
  # after it the planner comes back to its target from the higher speed it planned (v_desired): a little lower than the sync-off run
  # for a while (the 'back to the target' of the plan, -0.1 to -0.3 m/s^2 expected) - open loop here, the car speed as recorded
  again = 4 * FRAMES_S + 1 + 3 * FRAMES_S  # the new press resets the planner (filter, cruise, output; the MPC keeps its own warm start)
  assert max(abs(a - b) for a, b in zip(off[again:], on[again:], strict=True)) < 1e-3
  assert all(a == 0.0 for a in outs[False][1])
