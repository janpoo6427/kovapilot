"""KOVA kova_minspeed_1227 (janpoo 2026-12-27 14:43:18 글 1586620470906589246 '상시조향과 자동크루즈의 최저 활성 속도를 사용자 설정으로',
14:47:03 글 1586621414859870249 '1. A 2. A'):
1. '항시 조향 최저 속도' (steering.always_on_min_speed, 0/10/.../60 km/h, default 0 = as before): always-on lateral alone (cruise off) pauses
   quietly below it and steers again from the setting + 3 km/h (vEgo), with the short engage sound; cruise engaged it is not looked at;
   mixed with the gear and standstill pauses; a fault still ends it as before; 0 gives the same steps as no setting at all.
2. '앞차 있어도 최저 속도 지킴' (engagement.auto_cruise_min_speed_lead, default 0 = as before) on the openpilot longitudinal path (pedal
   resume, the first start), the reader, card handing it to the stock controllers; the soft hold and the standing brake release next to a
   close lead stay as they are. The definitions of both and the wider choices of '앞차 없이 켜는 속도' (0..60).
KOVA kova_minspeed_1227: 항시 조향 최저 속도(쉼·다시 잡음·크루즈 켜짐 안 봄·기어·정차 섞임·0 = 같음) + 앞차 있어도 최저 속도 지킴 새 시험.
"""
import random
from types import SimpleNamespace

import pytest

from opendbc.car.kova_auto_cruise_speed import CHOICES_KPH
from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.kovapilot.bridges import always_lateral_runtime as alr
from openpilot.kovapilot.bridges import auto_engage_runtime
from openpilot.kovapilot.bridges.always_lateral_runtime import AlwaysLateralRuntime
from openpilot.kovapilot.config import setting_conditions as sc
from openpilot.kovapilot.config.auto_engage_settings import (AUTO_CRUISE_MIN_SPEED_LEAD_KEY, AUTO_CRUISE_NO_LEAD_SPEED_KEY,
                                                             read_auto_cruise_min_speed_lead)
from openpilot.kovapilot.config.kova_params import AUTO_CRUISE_KEY, KovaParamsError, load_bundled_catalog
from openpilot.kovapilot.engagement.pedal_resume import PedalResumeInputs
from openpilot.kovapilot.tests.test_always_lateral_runtime import SM, _cp
from openpilot.kovapilot.tests.test_auto_engage import _runtime
from openpilot.kovapilot.tests.test_pedal_resume import Driver
from openpilot.kovapilot.vehicle.always_lateral import (ALWAYS_ON_MIN_SPEED_CHOICES, ALWAYS_ON_MIN_SPEED_KEY, ALWAYS_ON_STEERING_KEY,
                                                        read_always_on_min_speed)
from openpilot.selfdrive.car import card
from openpilot.selfdrive.selfdrived.events import Events

EventName = log.OnroadEvent.EventName
KPH = 1 / 3.6
LEAD_M = 30.0
GAS = EventName.gasPressedOverride
OFF_EVENTS = (EventName.alwaysLateralDisengaged, EventName.alwaysLateralUnavailable)


class Store:
  def __init__(self, values=None, error=None):
    self._values, self._error = values, error

  def values(self):
    if self._error is not None:
      raise self._error
    return dict(self._values)


class Drive:
  """test_always_lateral_runtime Drive with every event of the step kept, and the setting given."""

  def __init__(self, min_speed=0, cp=None, kph=40.0):
    self.rt = AlwaysLateralRuntime(_cp() if cp is None else cp)
    self.rt.min_speed_kph = min_speed
    self.sm = SM()
    self.cs = car.CarState.new_message(gearShifter="drive", vEgo=kph * KPH)
    self.enabled = False

  def step(self, *event_names, kph=None, lfa=False, n=1):
    added = []
    for _ in range(n):
      if kph is not None:
        self.cs.vEgo = kph * KPH
      self.cs.standstill = self.cs.vEgo == 0.0
      self.cs.buttonEvents = [{"type": "lkas", "pressed": True}] if lfa else []
      events = Events()
      for name in event_names:
        events.add(name)
      self.rt.update(self.cs, self.sm, events, self.enabled)
      added += list(events.names)
    return [name for name in added if name not in event_names]

  def engaged_alone(self):
    self.enabled = True
    self.step()
    self.enabled = False
    assert self.step() == [EventName.alwaysLateralEngaged]
    assert self.rt.engaged and self.rt.active


def state(rt):
  return rt.engaged, rt.active, rt.paused, rt.driver_off


# ---- 1. 항시 조향 최저 속도 ---------------------------------------------------------------------------------------------------
def test_30_pauses_below_and_steers_again_from_33():
  d = Drive(30)
  d.engaged_alone()
  assert d.step(kph=29.0) == []  # quiet: no alert, no take control
  assert d.rt.engaged and not d.rt.active and d.rt.paused
  assert d.step(kph=31.0, n=20) == [] and d.rt.paused and not d.rt.active  # the band: still pausing at 31
  assert d.step(kph=32.9) == [] and d.rt.paused
  assert d.step(kph=33.01) == [EventName.kovaSteeringResumed]  # one short engage sound (33 in vEgo m/s, a float hair above)
  assert d.rt.active and not d.rt.paused
  assert d.step(kph=31.0, n=20) == [] and d.rt.active  # at or above 30 it keeps steering
  assert d.step(kph=30.01) == [] and d.rt.active
  assert d.step(kph=29.9) == [] and d.rt.paused  # below 30 again: pauses again
  assert d.step(kph=40.0) == [EventName.kovaSteeringResumed] and d.rt.active
  assert d.rt.engaged and not d.rt.driver_off


@pytest.mark.parametrize("setting", ALWAYS_ON_MIN_SPEED_CHOICES[1:])
def test_every_choice_edge(setting):
  d = Drive(setting, kph=setting + 10)
  d.engaged_alone()
  assert d.step(kph=setting - 0.1) == [] and d.rt.paused
  assert d.step(kph=setting + 2.9) == [] and d.rt.paused
  assert d.step(kph=setting + 3.01) == [EventName.kovaSteeringResumed] and d.rt.active


def test_cruise_engaged_does_not_look_at_it():
  d = Drive(60, kph=10.0)
  d.enabled = True
  assert d.step(n=50) == []
  assert d.rt.engaged and d.rt.active and not d.rt.paused  # steering with cruise below 60: as it is
  d.enabled = False
  # KOVA kova_minspeed2_1227 (janpoo 12/27 16:20:38 '2. B'): cruise ended below 60 - it steers on until the car stops, with the usual
  # notice of always-on lateral taking over (was '1. A': quiet and paused at once). KOVA: 설 때까지 이어 감(옛 1. A: 곧바로 쉼)
  assert d.step() == [EventName.alwaysLateralEngaged]
  assert d.rt.engaged and not d.rt.paused and d.rt.active and d.rt.min_speed_carry
  d.enabled = True
  assert d.step() == [] and d.rt.active and not d.rt.paused  # cruise again: steers, the setting not looked at
  d.enabled = False
  d.step(kph=70.0)
  assert d.rt.active  # cruise ended at 70: steers on
  assert EventName.alwaysLateralEngaged not in d.step(kph=70.0, n=5)


def test_cruise_ending_between_the_setting_and_the_band_steers_on():
  d = Drive(30, kph=31.0)
  d.enabled = True
  d.step()
  d.enabled = False
  assert d.step() == [EventName.alwaysLateralEngaged]
  assert d.rt.active and not d.rt.paused  # 31: at or above the setting, nothing to resume from


def test_standstill_and_gear_pauses_mix():
  d = Drive(30)
  d.engaged_alone()
  assert d.step(kph=0.0, n=10) == [] and d.rt.paused  # standing: the speed pause too
  d.cs.gearShifter = "neutral"
  assert d.step(kph=40.0, n=10) == [] and d.rt.paused  # N at 40: the gear pause
  d.cs.gearShifter = "drive"
  assert d.step(kph=40.0) == []  # back in D above the band: the gear pause ends quietly as before (no sound)
  assert d.rt.active
  d.cs.gearShifter = "neutral"
  d.step(kph=40.0, n=5)
  d.cs.gearShifter = "drive"
  assert d.step(kph=20.0) == [] and d.rt.paused  # D at 20: the speed pause now
  assert d.step(kph=33.01) == [EventName.kovaSteeringResumed] and d.rt.active
  d.cs.gearShifter = "park"
  assert d.step(kph=0.0, n=5) == [] and d.rt.paused  # P pauses (as before; P at a standstill)
  assert d.rt.engaged


def test_no_take_control_and_no_off_in_a_long_pause():
  d = Drive(50, kph=70.0)
  d.engaged_alone()
  rng = random.Random(1227)
  added = []
  for _ in range(3000):
    added += d.step(kph=rng.uniform(0.0, 52.9))
  assert not any(name in OFF_EVENTS for name in added)
  assert d.rt.engaged and not d.rt.driver_off


def test_a_fault_while_pausing_still_ends_it():
  d = Drive(30)
  d.engaged_alone()
  d.step(kph=20.0)
  assert d.rt.paused
  assert d.step(EventName.steerUnavailable, kph=20.0) == [EventName.alwaysLateralUnavailable]  # IMMEDIATE_DISABLE: as before
  assert not d.rt.engaged


def test_lfa_while_pausing_turns_it_off_with_the_small_alert():
  d = Drive(30)
  d.engaged_alone()
  d.step(kph=20.0)
  assert d.step(kph=20.0, lfa=True) == [EventName.alwaysLateralDisengaged]
  assert not d.rt.engaged and d.rt.driver_off


def test_setting_0_is_the_same_as_no_setting_step_by_step():
  rng = random.Random(27)
  a, b = Drive(0), Drive(0)
  b.rt.min_speed_kph = 0
  gears = ["drive"] * 8 + ["neutral", "park", "reverse"]
  for i in range(4000):
    kph = rng.choice((0.0, rng.uniform(0.0, 80.0)))
    gear = rng.choice(gears)
    enabled = rng.random() < 0.3
    lfa = rng.random() < 0.01
    events = (EventName.steerTempUnavailable,) if rng.random() < 0.01 else ()
    out = []
    for d in (a, b):
      d.cs.gearShifter = gear
      d.enabled = enabled
      out.append((d.step(*events, kph=kph, lfa=lfa), state(d.rt)))
    assert out[0] == out[1], i
  # and against the runtime made without the setting attribute at all (the old constructor call)
  c = AlwaysLateralRuntime(_cp())
  assert c.min_speed_kph == 0 and c.params is None


def test_reads_the_setting_once_a_second(monkeypatch):
  from openpilot.kovapilot.config import kova_params_cache
  saved = {"value": 30}
  monkeypatch.setattr(kova_params_cache, "cached_values", lambda params: Store({ALWAYS_ON_MIN_SPEED_KEY: saved["value"]}))
  rt = AlwaysLateralRuntime(_cp(), params=object())
  cs = car.CarState.new_message(gearShifter="drive", vEgo=40 * KPH)
  rt.update(cs, SM(), Events(), False, now_ns=1_000)
  assert rt.min_speed_kph == 30
  saved["value"] = 60
  rt.update(cs, SM(), Events(), False, now_ns=1_000 + alr.MIN_SPEED_POLL_NS - 1)
  assert rt.min_speed_kph == 30
  rt.update(cs, SM(), Events(), False, now_ns=1_000 + alr.MIN_SPEED_POLL_NS)
  assert rt.min_speed_kph == 60
  monkeypatch.setattr(kova_params_cache, "cached_values", lambda params: (_ for _ in ()).throw(KovaParamsError("x")))
  rt.update(cs, SM(), Events(), False, now_ns=1_000 + 2 * alr.MIN_SPEED_POLL_NS)
  assert rt.min_speed_kph == 0  # unreadable: as before, no pause


@pytest.mark.parametrize("value,got", [(0, 0), (10, 10), (30, 30), (60, 60), (5, 0), (70, 0), (-10, 0), ("30", 0), (30.0, 0),
                                       (True, 0), (None, 0)])
def test_reader_odd_values_run_0(value, got):
  assert read_always_on_min_speed(Store({ALWAYS_ON_MIN_SPEED_KEY: value})) == got


def test_reader_missing_and_unreadable_run_0():
  assert read_always_on_min_speed(Store({ALWAYS_ON_STEERING_KEY: 1})) == 0
  for error in (KovaParamsError("x"), RuntimeError("x"), OSError("x")):
    assert read_always_on_min_speed(Store(error=error)) == 0


def test_tesla_takes_the_same_pause():
  from openpilot.kovapilot.tests.test_tesla_always_lateral_1210 import _tesla_cp
  d = Drive(30, cp=_tesla_cp())
  assert d.rt.available and d.rt.tesla
  d.engaged_alone()
  assert d.step(kph=20.0) == [] and d.rt.paused and d.rt.engaged
  assert d.step(kph=33.01) == [EventName.kovaSteeringResumed] and d.rt.active


# ---- 2. 앞차 있어도 최저 속도 지킴 ---------------------------------------------------------------------------------------------
def _driver(kph, lead, setting, keep, **kw):
  return Driver(v_ego=kph * KPH, v_ego_cluster=kph * KPH, lead_distance=LEAD_M if lead else 0.0, no_lead_min_kph=setting,
                min_speed_lead=keep, **kw)


@pytest.mark.parametrize("setting", (0, 25, 60))
@pytest.mark.parametrize("kph", (5, 15, 30, 59, 61))
@pytest.mark.parametrize("lead", [False, True])
@pytest.mark.parametrize("keep", [False, True])
def test_pedal_resume_accelerator_and_moving_brake_release(setting, kph, lead, keep):
  want = setting == 0 or (kph * KPH) * 3.6 >= setting or (lead and not keep)
  assert _driver(kph, lead, setting, keep).gas_press() == want
  assert _driver(kph, lead, setting, keep).brake_tap() == want


def test_soft_hold_and_the_close_lead_release_unchanged_with_the_switch():
  for setting in (25, 60):
    d = Driver(v_ego=0.0, v_ego_cluster=0.0, lead_distance=0.0, no_lead_min_kph=setting, min_speed_lead=True)
    assert not any(d.hold(70, brake_pressed=True))
    assert d.step()  # the hill hold: as before
    d = Driver(v_ego=0.0, v_ego_cluster=0.0, lead_distance=15.0, steering_angle_deg=10.0, no_lead_min_kph=setting, min_speed_lead=True)
    assert d.brake_tap()  # standing, the short release next to a close lead: as before
  # but the accelerator standing behind a lead now waits for the speed
  assert not _driver(0, True, 25, True).gas_press()
  assert _driver(0, True, 25, False).gas_press()


def test_not_given_is_off():
  assert PedalResumeInputs(now_ns=0, enabled=False, driving=True, cruise_available=True, brake_pressed=False, gas_pressed=False,
                           v_ego=0.0, v_ego_cluster=0.0, a_ego=0.0, steering_angle_deg=0.0, blinker=False, hold=False,
                           cancel_pressed=False, set_resume_released=False, lead_distance=0.0, disengage_on_accelerator=False,
                           authority=True, entry_ok=True).min_speed_lead is False


@pytest.mark.parametrize("keep,lead,starts", [(False, 15.0, True), (True, 15.0, False), (True, None, False), (False, None, False)])
def test_first_start(monkeypatch, tmp_path, keep, lead, starts):
  monkeypatch.setattr(auto_engage_runtime, "read_auto_cruise_min_speed_lead", lambda params, store=None: keep)
  if lead is not None:
    monkeypatch.setattr(auto_engage_runtime, "lead_distance", lambda sm, now_ns: lead)
  runtime = _runtime(monkeypatch, tmp_path)
  runtime.depart(speed=3.0)  # 10.8 km/h, below the default 25
  runtime.cs.gasPressed = True
  assert runtime.step(GAS) == starts
  assert runtime.sd.auto_engage.min_speed_lead is keep


def test_first_start_above_the_setting_with_the_switch(monkeypatch, tmp_path):
  monkeypatch.setattr(auto_engage_runtime, "read_auto_cruise_min_speed_lead", lambda params, store=None: True)
  runtime = _runtime(monkeypatch, tmp_path)
  runtime.depart(speed=15.0)  # 54 km/h
  runtime.cs.gasPressed = True
  assert runtime.step(GAS)


@pytest.mark.parametrize("value,got", [(1, True), (0, False), (True, False), ("1", False), (2, False), (1.0, False), (None, False)])
def test_reader(value, got):
  assert read_auto_cruise_min_speed_lead(None, Store({AUTO_CRUISE_MIN_SPEED_LEAD_KEY: value})) is got


def test_reader_missing_and_unreadable_off():
  assert read_auto_cruise_min_speed_lead(None, Store({AUTO_CRUISE_KEY: 1})) is False
  for error in (KovaParamsError("x"), RuntimeError("x"), OSError("x")):
    assert read_auto_cruise_min_speed_lead(None, Store(error=error)) is False


def test_card_sets_the_controller_that_has_it():
  c = object.__new__(card.Car)
  c.params = None
  c.cruise_sync_settings = (False, False, False)
  for value, got in ((1, True), (0, False), (7, False)):
    controller = SimpleNamespace(stock_auto_cruise_allowed=True, auto_cruise_no_lead_min_kph=25.0, auto_cruise_min_speed_lead=None)
    c.CI = SimpleNamespace(CC=controller)
    c._update_stock_auto_cruise(Store({AUTO_CRUISE_KEY: 1, AUTO_CRUISE_NO_LEAD_SPEED_KEY: 25, AUTO_CRUISE_MIN_SPEED_LEAD_KEY: value}))
    assert controller.auto_cruise_min_speed_lead is got
  controller = SimpleNamespace(stock_auto_cruise_allowed=True, auto_cruise_no_lead_min_kph=25.0)  # without it: untouched
  c.CI = SimpleNamespace(CC=controller)
  c._update_stock_auto_cruise(Store({AUTO_CRUISE_KEY: 1, AUTO_CRUISE_NO_LEAD_SPEED_KEY: 25, AUTO_CRUISE_MIN_SPEED_LEAD_KEY: 1}))
  assert not hasattr(controller, "auto_cruise_min_speed_lead")


# ---- 3. the definitions ----------------------------------------------------------------------------------------------------
def test_definitions():
  catalog = load_bundled_catalog()
  by = {x["key"]: x for x in catalog["settings"]}
  keys = [x["key"] for x in catalog["settings"]]
  s = by[ALWAYS_ON_MIN_SPEED_KEY]
  assert keys.index(ALWAYS_ON_MIN_SPEED_KEY) == keys.index(ALWAYS_ON_STEERING_KEY) + 1
  assert (s["groupId"], s["order"], s["type"], s["options"], s["defaultValue"], s["offValue"]) == (
    "engagement", 111, "enum", list(ALWAYS_ON_MIN_SPEED_CHOICES), 0, 0)
  assert s["title"] == s["statusTitle"] == {"ko": "항시 조향 최저 속도", "en": "Always-on steering minimum speed"}
  assert s["dependencies"] == by[ALWAYS_ON_STEERING_KEY]["dependencies"]
  assert s["requiredCapabilities"] == by[ALWAYS_ON_STEERING_KEY]["requiredCapabilities"]
  assert (s["applyPolicy"], s["applyTiming"], s["savePolicy"]) == ("immediate", "immediate", "anytime")
  assert "TAKE CONTROL" not in s["description"]["en"] and "시속 33부터 다시 잡습니다" in s["description"]["ko"]
  lead = by[AUTO_CRUISE_MIN_SPEED_LEAD_KEY]
  assert keys.index(AUTO_CRUISE_MIN_SPEED_LEAD_KEY) == keys.index(AUTO_CRUISE_NO_LEAD_SPEED_KEY) + 1
  assert (lead["groupId"], lead["order"], lead["options"], lead["defaultValue"], lead["offValue"], lead["control"]) == (
    "engagement", 122, [0, 1], 0, 0, "switch")
  assert lead["title"] == {"ko": "앞차 있어도 최저 속도 지킴", "en": "Keep the minimum speed with a lead"}
  assert sc.parent_of(lead) == AUTO_CRUISE_KEY
  assert by[AUTO_CRUISE_NO_LEAD_SPEED_KEY]["options"] == list(CHOICES_KPH) == list(range(0, 65, 5))
  assert by[AUTO_CRUISE_NO_LEAD_SPEED_KEY]["defaultValue"] == 25
  met = dict.fromkeys((c["id"] for c in catalog["conditions"]), sc.MET)
  off = sc.evaluate(catalog["settings"], {AUTO_CRUISE_KEY: 0, AUTO_CRUISE_MIN_SPEED_LEAD_KEY: 1}, met, catalog["conditions"])
  assert off[AUTO_CRUISE_MIN_SPEED_LEAD_KEY]["effective"] == 0  # the automatic cruise off: off


def test_kovaweb_has_an_example_line_for_both():
  from pathlib import Path
  js = (Path(__file__).parents[1] / "gateway/kovaweb/static/kovaweb.js").read_text(encoding="utf-8")
  assert f'"{ALWAYS_ON_MIN_SPEED_KEY}": "30:' in js and f'"{AUTO_CRUISE_MIN_SPEED_LEAD_KEY}": "켬' in js
