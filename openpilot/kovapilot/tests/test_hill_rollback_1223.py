"""KOVA kova_stopgo3_1223 (janpoo 2026-12-23 17:46:06 message 1585216924869206111, 18:01:21 message 1585220762468487201 'A로하자'):
the setting engagement.hill_rollback_hold 'Hill rollback brake (cruise off)' - off by default; on, with cruise off or in standby a
Hyundai/Kia CAN FD angle steering car with openpilot longitudinal (hold_available) is held in Drive on an uphill only once it rolls
back (faster than REGRAB_BACK_SPEED, slower than REGRAB_MAX_SPEED); every release as before; cruise on and other cars as before.
KOVA: 새 설정 '오르막 밀림 잡기 (크루즈 꺼짐)' — 기본 꺼짐 · 켜면 크루즈 꺼짐·대기 때 D·오르막 1.5° 이상에서 뒤로 0.05 m/s 넘게 구를 때만 잡음
(선 채로·서는 중 안 잡음) · 놓는 조건 그대로 · 크루즈 중·다른 차는 설정과 상관없이 그대로."""
import math
from itertools import pairwise
from types import SimpleNamespace

import pytest

from opendbc.car.car_helpers import interfaces
from opendbc.car.structs import car
from openpilot.kovapilot.config import setting_conditions as sc
from openpilot.kovapilot.config.kova_params import KOVA_PARAMS_KEY, load_bundled_catalog
from openpilot.kovapilot.longitudinal.standstill_hold import (GAS_DEPTH_NS, GAS_RELEASE_NS, HILL_ROLLBACK_KEY, HOLD_MIN_PITCH_DEG,
                                                              REGRAB_BACK_SPEED, REGRAB_MAX_SPEED, SETTING_READ_EVERY,
                                                              HillRollbackSetting, StandstillHold, StandstillHoldInputs,
                                                              gas_depth_needed, hold_available, hold_inputs, read_hill_rollback)

FRAME_NS = 10_000_000
UPHILL = 3.0
CATALOG = load_bundled_catalog()
SETTING = next(s for s in CATALOG["settings"] if s["key"] == HILL_ROLLBACK_KEY)
OTHERS = ["HYUNDAI_SONATA", "KIA_EV6", "TOYOTA_RAV4_TSS2"]   # Hyundai CAN, Hyundai CAN FD torque steering, another brand
BACK = {"standstill": False, "rolling_backward": True, "v_ego": 0.1}   # rolling back 0.1 m/s (0.36 km/h)


def ioniq9_cp(long=True):
  from opendbc.car.hyundai.interface import CarInterface
  from opendbc.car.hyundai.tests.test_hyundai import TestHyundaiFingerprint
  from opendbc.car.hyundai.values import CAR
  CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, TestHyundaiFingerprint._ioniq9_fingerprint(), TestHyundaiFingerprint._ioniq9_fw(),
                               True, False, False)
  CP.openpilotLongitudinalControl = long
  return CP


def car_params(name, long=True):
  CP = interfaces[name].get_non_essential_params(name)
  CP.openpilotLongitudinalControl = long
  return CP


class Car:
  """controlsd's StandstillHold alone, cruise off by default: Drive, a 3 degree uphill, standing, the setting off."""

  def __init__(self, **kwargs):
    self.hold, self.now = StandstillHold(), 0
    self.values = {"drive": True, "pitch_deg": UPHILL, "v_ego": 0.0, "a_ego": 0.0, "standstill": True, "rolling_backward": False,
                   "brake_pressed": False, "gas_pressed": False, "oem_hold": False, "parking_brake": False, "enabled": False,
                   "long_active": False, "stopping": False, "accel": 0.0, "has_lead": False, "gas": 0.0, "rollback_hold": False}
    self.values.update(kwargs)

  def frames(self, n, **kwargs):
    self.values.update(kwargs)
    out = []
    for _ in range(n):
      self.now += FRAME_NS
      out.append(self.hold.update(StandstillHoldInputs(now_ns=self.now, **self.values)))
    return out

  def step(self, **kwargs):
    return self.frames(1, **kwargs)[0]


def stop_and_roll(car):
  """Stopping (0.4 m/s, slowing) 0.05 s, standing 3 s, then rolling back 0.1 m/s 0.5 s: the hold of each frame."""
  out = car.frames(5, standstill=False, v_ego=0.4, a_ego=-0.5)
  out += car.frames(300, standstill=True, v_ego=0.0, a_ego=0.0)
  out += car.frames(50, **BACK)
  return out


def held_by_the_setting(**kwargs):
  car = Car(rollback_hold=True, **kwargs)
  assert car.step(**BACK)
  assert all(car.frames(20, standstill=True, rolling_backward=False, v_ego=0.0))   # the brake built up: it stands
  return car


# --- the definition ---------------------------------------------------------------------------------------------------

def test_the_setting_is_off_by_default_with_its_texts():
  assert SETTING["defaultValue"] == SETTING["offValue"] == SETTING["errorValue"] == 0
  assert SETTING["type"] == "enum" and SETTING["control"] == "switch" and SETTING["options"] == [0, 1]
  assert SETTING["groupId"] == "engagement" and SETTING["risk"] == "control" and SETTING["applyPolicy"] == "immediate"
  assert SETTING["title"] == {"ko": "오르막 밀림 잡기 (크루즈 꺼짐)", "en": "Hill rollback brake (cruise off)"}
  assert SETTING["description"]["ko"].startswith("D 기어 오르막에서 크루즈가 꺼졌거나 대기일 때 차가 뒤로 구르기 시작하면 콤마가 브레이크를")
  assert SETTING["description"]["ko"].endswith("끄면 차 순정 AUTO HOLD·HAC 에 맡깁니다.")
  assert "starts to roll back" in SETTING["description"]["en"] and "AUTO HOLD and HAC" in SETTING["description"]["en"]
  assert SETTING["readers"] == ["openpilot.kovapilot.longitudinal.standstill_hold"]
  assert [d.get("condition") for d in SETTING["dependencies"]] == ["hillRollbackHold"]
  assert [c["id"] for c in CATALOG["conditions"]].count("hillRollbackHold") == 1


def visibility(CP):
  conditions = sc.condition_states(sc.car_facts(CP), release_branch=False, longitudinal_saved=False, disengage_on_accelerator=False)
  return sc.evaluate([SETTING], {HILL_ROLLBACK_KEY: 1}, conditions, CATALOG["conditions"])[HILL_ROLLBACK_KEY]


def test_shown_only_on_the_hold_cars():
  CP = ioniq9_cp()
  assert hold_available(CP) and sc.hill_rollback_hold_capable(CP)
  item = visibility(CP)
  assert item["visibility"] == sc.SHOWN and item["effective"] == 1
  for other in [ioniq9_cp(long=False)] + [car_params(name) for name in OTHERS]:
    assert not hold_available(other)
    item = visibility(other)
    assert item["visibility"] == sc.UNSUPPORTED and item["effective"] == 0, other.carFingerprint


def test_the_switch_is_read_every_second_and_off_without_a_read(monkeypatch):
  from openpilot.kovapilot.config import kova_params_cache
  from openpilot.kovapilot.tests.test_settings_structure import FakeParams
  monkeypatch.setattr(kova_params_cache, "_shared", None)
  CP = ioniq9_cp()
  params = FakeParams({HILL_ROLLBACK_KEY: 1})
  setting = HillRollbackSetting(CP, params)
  assert setting.update() and setting.reads == 1
  params.put(KOVA_PARAMS_KEY, {"schemaVersion": 1, "revision": 2, "values": {HILL_ROLLBACK_KEY: 0}})
  assert all(setting.update() for _ in range(SETTING_READ_EVERY - 1))   # read again only after 1 s
  assert not setting.update() and setting.reads == 2
  assert read_hill_rollback(FakeParams({HILL_ROLLBACK_KEY: 1})) == 1 and read_hill_rollback(FakeParams({})) == 0
  assert not HillRollbackSetting(CP, FakeParams({})).update()                 # the default: off
  assert not HillRollbackSetting(CP, FakeParams(broken=True)).update()        # a failed read: off
  for other in [ioniq9_cp(long=False)] + [car_params(name) for name in OTHERS]:
    assert not HillRollbackSetting(other, FakeParams({HILL_ROLLBACK_KEY: 1})).update()


# --- off (the default) -------------------------------------------------------------------------------------------------

@pytest.mark.parametrize("enabled", [False, True])
def test_off_no_hold_with_cruise_off_or_standby(enabled):
  # a 3 degree uphill with cruise off or in standby (longitudinal not active): stopping, standing, rolling back
  assert not any(stop_and_roll(Car(enabled=enabled)))
  assert not any(stop_and_roll(Car(enabled=enabled, pitch_deg=7.5)))


# --- on --------------------------------------------------------------------------------------------------------------

@pytest.mark.parametrize("enabled", [False, True])
def test_on_holds_in_the_frame_it_rolls_back_never_before(enabled):
  out = stop_and_roll(Car(enabled=enabled, rollback_hold=True))
  assert not any(out[:305])                 # stopping and standing 3 s: no hold before it rolls (KOVA: 미리 안 잡음)
  assert out[305] and all(out[305:])        # the frame it rolls back (KOVA: 구르는 그 장에 잡음)


def test_on_its_limits():
  assert not Car(rollback_hold=True).step(**{**BACK, "v_ego": REGRAB_BACK_SPEED})          # 0.05 m/s: not more than the limit
  assert Car(rollback_hold=True).step(**{**BACK, "v_ego": REGRAB_BACK_SPEED + 0.001})
  assert not Car(rollback_hold=True).step(standstill=False, v_ego=0.1)                      # rolling forwards
  assert Car(rollback_hold=True).step(**{**BACK, "v_ego": REGRAB_MAX_SPEED - 0.01})
  assert not Car(rollback_hold=True).step(**{**BACK, "v_ego": REGRAB_MAX_SPEED})            # panda's hold limit with a margin
  assert not any(Car(rollback_hold=True, pitch_deg=HOLD_MIN_PITCH_DEG - 0.01).frames(50, **BACK))
  assert Car(rollback_hold=True, pitch_deg=HOLD_MIN_PITCH_DEG).step(**BACK)
  for blocked in ({"drive": False}, {"brake_pressed": True}, {"gas_pressed": True, "gas": 0.3}, {"oem_hold": True},
                  {"parking_brake": True}, {"pitch_deg": math.nan}, {"pitch_deg": -3.0}):
    assert not any(Car(rollback_hold=True).frames(50, **BACK, **blocked)), blocked


def test_on_the_hold_inputs_and_the_gears():
  CS = car.CarState.new_message(gearShifter="drive", vEgo=0.1, aEgo=0.0, standstill=False, kovaRollingBackward=True)
  CC = car.CarControl.new_message(enabled=False, longActive=False)
  CC.orientationNED = [0.0, math.radians(UPHILL), 0.0]
  assert not StandstillHold().update(hold_inputs(1, CS, CC, stopping=False, has_lead=False))
  assert StandstillHold().update(hold_inputs(1, CS, CC, stopping=False, has_lead=False, rollback_hold=True))
  for gear in ("reverse", "neutral", "park"):   # R is left out (KOVA: R 뺌)
    cs = car.CarState.new_message(gearShifter=gear, vEgo=0.1, aEgo=0.0, standstill=False, kovaRollingBackward=True)
    assert not StandstillHold().update(hold_inputs(1, cs, CC, stopping=False, has_lead=False, rollback_hold=True)), gear


def test_on_releases_as_every_hold():
  for handoff in ({"brake_pressed": True}, {"drive": False}, {"oem_hold": True}, {"parking_brake": True}):
    assert not held_by_the_setting().step(**handoff), handoff                    # at once
  held = held_by_the_setting().frames(GAS_RELEASE_NS // FRAME_NS + 1, gas_pressed=True, gas=0.02)
  assert all(held[:-1]) and not held[-1]                                         # a light accelerator: 1 s
  deep = held_by_the_setting().frames(GAS_DEPTH_NS // FRAME_NS + 1, gas_pressed=True, gas=gas_depth_needed(UPHILL))
  assert all(deep[:-1]) and not deep[-1]                                         # as deep as the slope needs: 0.1 s
  assert not held_by_the_setting().step(pitch_deg=HOLD_MIN_PITCH_DEG - 0.5)      # off the uphill


def test_on_rolling_back_again_holds_again():
  car = held_by_the_setting()
  assert not car.step(brake_pressed=True)
  assert not any(car.frames(50))                      # the driver's brake
  assert not car.step(brake_pressed=False)            # released, standing: no hold before it rolls
  assert car.step(**BACK)                             # rolls back again: holds again (KOVA: 다시 구르면 다시 잡음)


# --- cruise on and other cars: as before ---------------------------------------------------------------------------------

@pytest.mark.parametrize("pitch", [0.0, UPHILL, 7.5])
def test_cruise_on_the_same_with_the_setting_on_and_off(pitch):
  def run(rollback_hold):
    car = Car(pitch_deg=pitch, enabled=True, long_active=True, stopping=True, rollback_hold=rollback_hold)
    out = car.frames(5, standstill=False, v_ego=0.4, a_ego=-0.5)
    out += car.frames(200, standstill=True, v_ego=0.0, a_ego=0.0)
    out += car.frames(50, stopping=False, accel=0.5)                       # the planner starts
    out += car.frames(30, **BACK, accel=0.0)                               # rolls back while cruising
    out += car.frames(120, standstill=True, rolling_backward=False, v_ego=0.0, gas_pressed=True, gas=0.3)
    return out
  off, on = run(False), run(True)
  assert off == on
  assert any(off) == (pitch >= HOLD_MIN_PITCH_DEG)


class FakeSM:
  def __init__(self, now):
    self.logMonoTime = {"carState": now, "radarState": 0}
    self.valid = {"radarState": False}
    self.alive = {"radarState": False}

  def __getitem__(self, key):
    return {"longitudinalPlan": SimpleNamespace(hasLead=False)}[key]


def test_controlsd_takes_the_setting_and_other_cars_have_none():
  from openpilot.kovapilot.addon.controlsd import ControlsAddon
  from openpilot.kovapilot.tests.test_settings_structure import FakeParams
  CS = car.CarState.new_message(gearShifter="drive", vEgo=0.1, aEgo=0.0, standstill=False, kovaRollingBackward=True)
  for on in (False, True):
    obj = SimpleNamespace(standstill_hold=StandstillHold(), hill_rollback=SimpleNamespace(update=lambda on=on: on), sm=FakeSM(10),
                          LoC=SimpleNamespace(long_control_state=car.CarControl.Actuators.LongControlState.off))
    CC = car.CarControl.new_message(enabled=False, longActive=False)
    CC.orientationNED = [0.0, math.radians(UPHILL), 0.0]
    ControlsAddon._kova_standstill_hold(obj, CS, CC)
    assert CC.kovaStandstillHold == on
  for CP, made in [(ioniq9_cp(), True), (ioniq9_cp(long=False), False)] + [(car_params(name), False) for name in OTHERS]:
    obj = SimpleNamespace(CP=CP, params=FakeParams({HILL_ROLLBACK_KEY: 1}))
    ControlsAddon._kova_init(obj)
    assert (obj.standstill_hold is not None) == made and (obj.hill_rollback is not None) == made, CP.carFingerprint
    if not made:   # no hold at all: carControl as before (KOVA: 다른 차 = 바탕과 같음)
      CC = car.CarControl.new_message(enabled=False, longActive=False)
      ControlsAddon._kova_standstill_hold(obj, CS, CC)
      assert not CC.kovaStandstillHold


def test_the_hold_frame_with_cruise_off():
  """CarControl.kovaStandstillHold with cruise off -> SCC_CONTROL StopReq 1 and aReqRaw stopAccel (-2.0), aReqValue 0.1 a frame
  (opendbc's hold frame as before). KOVA: 크루즈 꺼짐 잡기 프레임 — StopReq 1·aReqRaw -2.0·aReqValue 장마다 0.1."""
  from opendbc.car.hyundai.interface import CarInterface
  from opendbc.car.hyundai.tests.test_hyundai_blindspot import STEP_NS
  from opendbc.car.hyundai.tests.test_standstill_hold import decode_scc
  from opendbc.car.structs import CarControl
  CP = ioniq9_cp()
  CI = CarInterface(CP)
  CI.update([(STEP_NS, [])])
  frames = []
  for i in range(60):
    cc = CarControl.new_message()
    cc.kovaStandstillHold = i >= 10
    cc.orientationNED = [0.0, math.radians(UPHILL), 0.0]
    _, sends = CI.apply(cc.as_reader(), (i + 2) * STEP_NS)
    frames += [(i, decode_scc(m)) for m in sends if m[0] == 0x1A0]
  before = [v for i, v in frames if i < 10]
  held = [v for i, v in frames if i >= 10]
  assert before and all(v["StopReq"] == 0 for v in before)
  assert held and all(v["StopReq"] == 1 and v["aReqRaw"] == pytest.approx(CP.stopAccel, abs=1e-6) for v in held)
  values = [v["aReqValue"] for v in held]
  assert all(-0.1 - 1e-6 <= b - a <= 1e-6 for a, b in pairwise([before[-1]["aReqValue"]] + values))
  assert values[-1] < values[0] and min(values) >= CP.stopAccel - 1e-6
