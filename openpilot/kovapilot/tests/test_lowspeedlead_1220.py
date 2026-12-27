"""KOVA kova_lowspeedlead_1220 (janpoo 2026-12-20 16:48:27 글 1584115250754617357 'B로 하고 이부분은 현대기아에도 동일하게 적용해줘',
17:00:02 글 1584118165875458091 '시속 몇 이상부터 켤지는 사용자 설정으로 빼자', 17:16:39 글 1584122348532011172 'B 가 좋을것 같은데?', 17:26:50
글 1584124912447127553 '승인'): '앞차 없이 켜는 속도' (engagement.auto_cruise_no_lead_speed, default 25, 0-40 by 5) on the openpilot
longitudinal path (pedal resume: the accelerator and the brake release while moving = B; the first start), the setting reader, card
handing it to the stock controllers, the definition, a seeded random walk old/new, and the old tests whose expected value changed by
the rule run again with the setting 0 (as before) with their old expected value.
KOVA kova_lowspeedlead_1220: 콤마 종방향 길·설정 읽기·card·정의·무작위 걸음·바뀐 옛 시험을 설정 0 에서 옛 기대값으로 다시.
"""
import copy
import importlib
import random
from types import SimpleNamespace

import pytest

from opendbc.car.kova_auto_cruise_speed import DEFAULT_KPH
from openpilot.kovapilot.bridges import auto_engage_runtime
from openpilot.kovapilot.config import setting_conditions as sc
from openpilot.kovapilot.config.auto_engage_settings import AUTO_CRUISE_NO_LEAD_SPEED_KEY, read_auto_cruise_no_lead_speed
from openpilot.kovapilot.config.kova_params import AUTO_CRUISE_KEY, KovaParamsError, load_bundled_catalog
from openpilot.kovapilot.engagement import pedal_resume
from openpilot.kovapilot.engagement.pedal_resume import PedalResume, PedalResumeInputs
from openpilot.kovapilot.tests.test_auto_engage import _runtime
from openpilot.kovapilot.tests.test_pedal_resume import FRAME_NS, SETTLE_NS, Driver
from openpilot.cereal import log
from openpilot.selfdrive.car import card

KPH = 1 / 3.6
SETTINGS = (0, 25, 40)
SPEEDS = (0, 5, 15, 24, 25, 30)
LEAD_M = 30.0  # far enough for the close lead check of the accelerator at these speeds (0.8 s at 30 km/h is 6.7 m)
GAS = log.OnroadEvent.EventName.gasPressedOverride


def expected(kph, lead, setting):
  # the rule as approved (17:26:50): setting 0, a lead, or at or above the setting
  return setting == 0 or lead or kph >= setting


def _driver(kph, lead, setting, **kw):
  return Driver(v_ego=kph * KPH, v_ego_cluster=kph * KPH, lead_distance=LEAD_M if lead else 0.0, no_lead_min_kph=setting, **kw)


# ---- 1) the openpilot longitudinal path: settings x speeds x lead ---------------------------------------------------------------
@pytest.mark.parametrize("setting", SETTINGS)
@pytest.mark.parametrize("kph", SPEEDS)
@pytest.mark.parametrize("lead", [False, True])
def test_accelerator_press_and_release(setting, kph, lead):
  want = expected((kph * KPH) * 3.6, lead, setting)
  assert _driver(kph, lead, setting).gas_press() == want
  # the release (the press could not start: no panda authority while it was held)
  d = _driver(kph, lead, setting, authority=False)
  assert not d.gas_press()
  assert not any(d.hold(100, gas_pressed=True))
  assert d.step(authority=True) == want


@pytest.mark.parametrize("setting", SETTINGS)
@pytest.mark.parametrize("kph", [5, 15, 30])
@pytest.mark.parametrize("lead", [False, True])
def test_brake_release_while_moving_b(setting, kph, lead):
  # decision B (janpoo 17:16:39, 17:26:50): moving, the brake release takes the setting too
  assert _driver(kph, lead, setting).brake_tap() == expected((kph * KPH) * 3.6, lead, setting)


def test_brake_release_while_moving_cases_written_out():
  assert not _driver(5, False, 25).brake_tap()
  assert not _driver(15, False, 25).brake_tap()
  assert _driver(30, False, 25).brake_tap()
  assert _driver(5, True, 25).brake_tap() and _driver(15, True, 25).brake_tap()
  assert _driver(15, False, 0).brake_tap()     # setting 0: as before
  assert not _driver(30, False, 40).brake_tap()


def test_soft_hold_unchanged():
  # standing in Drive, the brake held 0.7 s (> 0.6 s) then released: starts without a lead also with the setting 40 (the hill hold)
  for setting in (0, 25, 40):
    d = Driver(v_ego=0.0, v_ego_cluster=0.0, lead_distance=0.0, no_lead_min_kph=setting)
    assert not any(d.hold(70, brake_pressed=True))
    assert d.step()
    d = Driver(v_ego=0.0, v_ego_cluster=0.0, lead_distance=0.0, no_lead_min_kph=setting)
    assert not any(d.hold(50, brake_pressed=True))  # 0.5 s: no soft hold, no close lead
    assert not d.step()


def test_standing_short_release_next_to_a_close_lead_unchanged():
  for setting in (0, 25, 40):
    d = Driver(v_ego=0.0, v_ego_cluster=0.0, lead_distance=15.0, steering_angle_deg=10.0, no_lead_min_kph=setting)
    assert d.brake_tap()
    d = Driver(v_ego=0.0, v_ego_cluster=0.0, lead_distance=15.0, steering_angle_deg=25.0, no_lead_min_kph=setting)
    assert not d.brake_tap()  # the 20 degree rule as before


def test_not_given_is_as_before_and_the_runtime_default_is_25():
  # the inputs without the field: 0 = as before; the runtime starts with 25 and passes what it reads
  assert PedalResumeInputs(now_ns=0, enabled=False, driving=True, cruise_available=True, brake_pressed=False, gas_pressed=False,
                           v_ego=0.0, v_ego_cluster=0.0, a_ego=0.0, steering_angle_deg=0.0, blinker=False, hold=False,
                           cancel_pressed=False, set_resume_released=False, lead_distance=0.0, disengage_on_accelerator=False,
                           authority=True, entry_ok=True).no_lead_min_kph == 0.0
  assert Driver(v_ego=10 * KPH, v_ego_cluster=10 * KPH).gas_press()
  assert DEFAULT_KPH == 25.0


def _moving(monkeypatch, tmp_path, speed, setting=None, lead=None):
  if setting is not None:
    monkeypatch.setattr(auto_engage_runtime, "read_auto_cruise_no_lead_speed", lambda params, store=None: float(setting))
  if lead is not None:
    monkeypatch.setattr(auto_engage_runtime, "lead_distance", lambda sm, now_ns: lead)
  runtime = _runtime(monkeypatch, tmp_path)
  runtime.depart(speed=speed)
  runtime.cs.gasPressed = True
  return runtime


@pytest.mark.parametrize("speed,setting,lead,starts", [
  (15.0, None, None, True),    # 54 km/h, the default 25
  (3.0, None, None, False),    # 10.8 km/h, no lead: below 25
  (3.0, None, 15.0, True),     # a lead
  (3.0, 0, None, True),        # setting 0
  (8.0, 40, None, False),      # 28.8 km/h below 40
  (12.0, 40, None, True),      # 43.2 km/h
])
def test_first_start(monkeypatch, tmp_path, speed, setting, lead, starts):
  runtime = _moving(monkeypatch, tmp_path, speed, setting, lead)
  assert runtime.step(GAS) == starts
  assert runtime.sd.auto_engage.no_lead_min_kph == (DEFAULT_KPH if setting is None else float(setting))


def test_runtime_passes_the_setting_to_pedal_resume(monkeypatch, tmp_path):
  # pedal resume on a CAN FD car after the brake ended cruise (test_blinker_pedal_resume_1204 form), the accelerator at 15 km/h
  from openpilot.kovapilot.tests.test_blinker_pedal_resume_1204 import _canfd_runtime, _disengaged_by_brake_without_start, _gas_override_events
  for setting, lead, starts in ((35.0, None, False), (25.0, None, False), (0.0, None, True), (35.0, 30.0, True)):
    sub = tmp_path / f"{setting}_{lead}"
    sub.mkdir()
    monkeypatch.setattr(auto_engage_runtime, "read_auto_cruise_no_lead_speed", lambda params, store=None, s=setting: s)
    if lead is not None:
      monkeypatch.setattr(auto_engage_runtime, "lead_distance", lambda sm, now_ns, d=lead: d)
    runtime = _canfd_runtime(monkeypatch, sub)
    _gas_override_events(runtime)
    _disengaged_by_brake_without_start(runtime)
    runtime.cs.vEgo = runtime.cs.vEgoCluster = 15 * KPH
    runtime.cs.gasPressed = True
    assert runtime.step() == starts, (setting, lead)
    assert runtime.sd.auto_engage.no_lead_min_kph == setting


def test_automatic_cruise_off_no_start_whatever_the_setting(monkeypatch, tmp_path):
  monkeypatch.setattr(auto_engage_runtime, "read_auto_cruise_no_lead_speed", lambda params, store=None: 0.0)
  monkeypatch.setattr(auto_engage_runtime, "lead_distance", lambda sm, now_ns: 15.0)
  runtime = _runtime(monkeypatch, tmp_path, requested=False)
  runtime.depart(speed=15.0)
  runtime.cs.gasPressed = True
  for _ in range(20):
    assert not runtime.step(GAS)


@pytest.mark.parametrize("name,kw", [
  ("hold", {"hold": True}), ("wheel", {"steering_angle_deg": 75.0}), ("drive_wait", {"drive_wait": True}),
  ("not_ready", {"comma_ready": False}), ("not_driving", {"driving": False}), ("no_cruise", {"cruise_available": False}),
  ("no_authority", {"authority": False}), ("entry", {"entry_ok": False}),
])
def test_other_conditions_still_block_with_a_lead_and_setting_0(name, kw):
  d = Driver(v_ego=10 * KPH, v_ego_cluster=10 * KPH, lead_distance=LEAD_M, no_lead_min_kph=0, **kw)
  assert not d.gas_press(), name
  assert not any(d.hold(60, gas_pressed=True)), name
  assert not d.step(), name
  d = Driver(v_ego=10 * KPH, v_ego_cluster=10 * KPH, lead_distance=LEAD_M, no_lead_min_kph=0, **kw)
  assert not d.brake_tap(), name


def test_cancel_and_disengage_on_accelerator_still_block_with_a_lead():
  d = Driver(v_ego=10 * KPH, v_ego_cluster=10 * KPH, lead_distance=LEAD_M, no_lead_min_kph=0)
  assert not d.step(cancel_pressed=True)
  assert not d.gas_press()
  d = Driver(v_ego=10 * KPH, v_ego_cluster=10 * KPH, lead_distance=LEAD_M, no_lead_min_kph=0, disengage_on_accelerator=True)
  assert not d.gas_press()


# ---- 2) the setting reader and card --------------------------------------------------------------------------------------------
class Store:
  def __init__(self, values=None, error=None):
    self._values, self._error = values, error

  def values(self):
    if self._error is not None:
      raise self._error
    return dict(self._values)


# KOVA kova_minspeed_1227 (janpoo 12/27 14:47:03 '1. A 2. A'): 45 is a choice now - the out of range example is 65. KOVA: 45 는 이제 고를 값 → 범위 밖 예 65
@pytest.mark.parametrize("value,got", [(0, 0.0), (5, 5.0), (25, 25.0), (40, 40.0), (-5, 25.0), (65, 25.0), ("abc", 25.0), (12, 25.0),
                                       (None, 25.0), (True, 25.0), (2.5, 25.0)])
def test_reader_odd_values_run_25(value, got):
  assert read_auto_cruise_no_lead_speed(None, Store({AUTO_CRUISE_NO_LEAD_SPEED_KEY: value})) == got


def test_reader_missing_and_unreadable_run_25():
  assert read_auto_cruise_no_lead_speed(None, Store({AUTO_CRUISE_KEY: 1})) == 25.0
  for error in (KovaParamsError("x"), RuntimeError("x"), OSError("x")):
    assert read_auto_cruise_no_lead_speed(None, Store(error=error)) == 25.0


def test_card_sets_the_controller_that_has_it():
  c = object.__new__(card.Car)
  c.params = None
  c.cruise_sync_settings = (False, False, False)
  for value, got in ((40, 40.0), (0, 0.0), (-5, 25.0)):
    controller = SimpleNamespace(stock_auto_cruise_allowed=True, auto_cruise_no_lead_min_kph=25.0)
    c.CI = SimpleNamespace(CC=controller)
    c._update_stock_auto_cruise(Store({AUTO_CRUISE_KEY: 1, AUTO_CRUISE_NO_LEAD_SPEED_KEY: value}))
    assert controller.auto_cruise_no_lead_min_kph == got
    assert controller.stock_auto_cruise_allowed is True
  c.CI = SimpleNamespace(CC=SimpleNamespace())  # other brands' controllers have no such attribute: untouched
  c._update_stock_auto_cruise(Store({AUTO_CRUISE_KEY: 1, AUTO_CRUISE_NO_LEAD_SPEED_KEY: 0}))
  assert not hasattr(c.CI.CC, "auto_cruise_no_lead_min_kph")
  controller = SimpleNamespace(stock_auto_cruise_allowed=True)  # a controller without it (before card sets it: its default 25)
  c.CI = SimpleNamespace(CC=controller)
  c._update_stock_auto_cruise(Store({AUTO_CRUISE_KEY: 0, AUTO_CRUISE_NO_LEAD_SPEED_KEY: 0}))
  assert controller.stock_auto_cruise_allowed is False and not hasattr(controller, "auto_cruise_no_lead_min_kph")


# ---- 3) the definition ---------------------------------------------------------------------------------------------------------
def test_definition():
  catalog = load_bundled_catalog()
  s = {x["key"]: x for x in catalog["settings"]}[AUTO_CRUISE_NO_LEAD_SPEED_KEY]
  assert (s["groupId"], s["order"], s["type"], s["options"], s["defaultValue"], s["offValue"]) == (
    "engagement", 121, "enum", [0, 5, 10, 15, 20, 25, 30, 35, 40, 45, 50, 55, 60], 25, 0)  # KOVA kova_minspeed_1227 (janpoo 12/27 14:47:03 '1. A 2. A'): up to 60 (was 40)
  assert s["title"]["ko"] == s["statusTitle"]["ko"] == "앞차 없이 켜는 속도"
  assert s["description"]["ko"].startswith("이 속도 밑에서는 콤마가 앞차를 볼 때만 자동 크루즈를 켭니다. 0이면 속도·앞차와 상관없이 켭니다.")
  assert "언덕 멈춤은 그대로" in s["description"]["ko"]
  assert s["readers"] == ["openpilot.kovapilot.config.auto_engage_settings"]
  assert [d.get("condition") or (d["setting"], d["equals"]) for d in s["dependencies"]] == ["autoCruiseCapable", (AUTO_CRUISE_KEY, 1)]
  assert (s["applyPolicy"], s["applyTiming"]) == ("immediate", "immediate")
  assert sc.parent_of(s) == AUTO_CRUISE_KEY
  met = dict.fromkeys((c["id"] for c in catalog["conditions"]), sc.MET)
  values = {AUTO_CRUISE_KEY: 1, AUTO_CRUISE_NO_LEAD_SPEED_KEY: 40}
  assert sc.effective_values(catalog, values, met)[AUTO_CRUISE_NO_LEAD_SPEED_KEY] == 40
  # the automatic cruise off: hidden, off (0) - nothing starts by itself then
  off = sc.evaluate(catalog["settings"], {**values, AUTO_CRUISE_KEY: 0}, met, catalog["conditions"])[AUTO_CRUISE_NO_LEAD_SPEED_KEY]
  assert off["visibility"] == sc.CONDITION_HIDDEN and off["effective"] == 0
  unsupported = sc.evaluate(catalog["settings"], values, {**met, "autoCruiseCapable": sc.UNSUPPORTED}, catalog["conditions"])
  assert unsupported[AUTO_CRUISE_NO_LEAD_SPEED_KEY]["visibility"] == sc.UNSUPPORTED


def test_kovalink_row_off_at_0_active_otherwise():
  from openpilot.kovapilot.gateway import runtime_states
  catalog = load_bundled_catalog()
  s = {x["key"]: x for x in catalog["settings"]}[AUTO_CRUISE_NO_LEAD_SPEED_KEY]
  row = {**s, "availability": "available", "applyStatus": "available", "applyState": "applied",
         "dependencies": [{**d, "state": "met"} for d in s["dependencies"]]}
  assert runtime_states.row_state({**row, "value": 0, "appliedValue": 0}) == "off"
  for value in (5, 25, 40):
    assert runtime_states.row_state({**row, "value": value, "appliedValue": value}) == "active"


# ---- 4) random walk: old (no speed condition, a3f6ed762) / new (default 25) -----------------------------------------------------
def _rows(seed, n=2000):
  rng = random.Random(seed)
  values = {"enabled": False, "driving": True, "cruise_available": True, "brake_pressed": False, "gas_pressed": False,
            "v_ego": 10.0, "v_ego_cluster": 10.0, "a_ego": 0.0, "steering_angle_deg": 0.0, "blinker": False, "hold": False,
            "cancel_pressed": False, "set_resume_released": False, "lead_distance": 0.0,
            "disengage_on_accelerator": False, "authority": True, "entry_ok": True, "comma_ready": True}
  rows = []
  for f in range(n):
    if rng.random() < 0.04:
      values["brake_pressed"] = not values["brake_pressed"]
    if rng.random() < 0.04:
      values["gas_pressed"] = not values["gas_pressed"]
    if rng.random() < 0.005:
      values["enabled"] = not values["enabled"]
    if rng.random() < 0.02:
      v = rng.choice((0.0, 0.0, 2.0, 5.0, 6.9, 8.0, 15.0, 30.0))
      values["v_ego"] = values["v_ego_cluster"] = v
    if rng.random() < 0.02:
      values["lead_distance"] = rng.choice((0.0, 0.0, 5.0, 12.0, 25.0))
    if rng.random() < 0.005:
      values["steering_angle_deg"] = rng.choice((0.0, 10.0, 30.0, 80.0))
    values["a_ego"] = -1.0 if values["brake_pressed"] else 0.0
    values["authority"] = rng.random() > 0.05
    values["cancel_pressed"] = rng.random() < 0.002
    values["set_resume_released"] = rng.random() < 0.002
    rows.append(dict(values, now_ns=SETTLE_NS + f * FRAME_NS))
  return rows


def test_random_walk_differs_only_below_25_without_a_lead(monkeypatch):
  differ = same_start = 0
  for seed in range(5):
    policy = PedalResume()
    for row in _rows(seed):
      i = PedalResumeInputs(**row, no_lead_min_kph=25)
      twin = copy.deepcopy(policy)
      with monkeypatch.context() as m:
        m.setattr(pedal_resume, "no_lead_start_allowed", lambda kph, lead, setting: True)  # a3f6ed762: no speed condition
        old = twin.update(i)
      new = policy.update(i)
      if old != new:
        differ += 1
        assert old and not new, row
        assert row["v_ego"] * 3.6 < 25.0 and row["lead_distance"] == 0.0, row
      elif new:
        same_start += 1
  assert same_start > 0 and differ > 0, (same_start, differ)


def test_random_walk_setting_0_is_the_old_at_every_step(monkeypatch):
  for seed in range(5):
    new, old = PedalResume(), PedalResume()
    for row in _rows(seed + 100):
      n = new.update(PedalResumeInputs(**row, no_lead_min_kph=0))
      with monkeypatch.context() as m:
        m.setattr(pedal_resume, "no_lead_start_allowed", lambda kph, lead, setting: True)
        o = old.update(PedalResumeInputs(**row, no_lead_min_kph=25))
      assert n == o, row


# ---- 5) the old tests whose expected value changed: again with the setting 0 and their old expected value --------------------------
CHANGED = [
  ("test_blinker_pedal_resume_1204", "test_runtime_accelerator_press_engages_with_the_turn_signal_on", {"kph": 0, "side": "left"}),
  ("test_blinker_pedal_resume_1204", "test_runtime_accelerator_press_engages_with_the_turn_signal_on", {"kph": 0, "side": "right"}),
  ("test_blinker_pedal_resume_1204", "test_runtime_accelerator_press_engages_with_the_turn_signal_on", {"kph": 15, "side": "left"}),
  ("test_blinker_pedal_resume_1204", "test_runtime_accelerator_press_engages_with_the_turn_signal_on", {"kph": 15, "side": "right"}),
  ("test_blinker_pedal_resume_1204", "test_first_start_with_the_turn_signal_on", {"speed": 3.0, "side": "left"}),
  ("test_blinker_pedal_resume_1204", "test_first_start_with_the_turn_signal_on", {"speed": 3.0, "side": "right"}),
  ("test_brake_release_blinker_1204", "test_runtime_brake_release_moving_engages_with_the_turn_signal_on", {"kph": 15, "side": "left"}),
  ("test_brake_release_blinker_1204", "test_runtime_brake_release_moving_engages_with_the_turn_signal_on", {"kph": 15, "side": "right"}),
  ("test_brake_release_blinker_1204", "test_first_start_with_the_turn_signal_on_as_before", {"speed": 3.0, "side": "left"}),
  ("test_brake_release_blinker_1204", "test_first_start_with_the_turn_signal_on_as_before", {"speed": 3.0, "side": "right"}),
  ("test_auto_engage", "test_start_up_mismatch_in_drive_does_not_lock_the_departure", {}),
  ("test_auto_engage_ready_hold", "test_held_pedal_starts_the_moment_comma_is_ready", {}),
  ("test_auto_engage_ready_hold", "test_held_pedal_without_authority_starts_at_the_release", {}),
  ("test_auto_engage_ready_hold", "test_release_start_soon_after_drive_needs_no_twenty_seconds", {}),
  ("test_launch_engage", "test_pulling_away_from_a_stop_engages_at_the_press", {}),
  ("test_launch_engage", "test_press_at_standstill_engages_when_nothing_stops", {}),
  ("test_launch_engage", "test_brake_before_and_in_drive_does_not_lock", {}),
  ("test_launch_engage", "test_reverse_and_neutral_before_drive_keep_waiting", {}),
  ("test_launch_engage", "test_lfa_turning_always_on_lateral_on_keeps_waiting_and_off_locks", {}),
  ("test_drive_start_wait_1207", "test_runtime_p_to_d_nothing_in_19_9_s_then_the_next_press", {}),
  ("test_drive_start_wait_1207", "test_runtime_press_at_19_9_s_and_the_first_press_after_20_1_s", {}),
  ("test_drive_start_wait_1207", "test_runtime_press_held_over_20_s_starts_at_the_release", {}),
  ("test_drive_start_wait_1207", "test_runtime_reverse_and_neutral_fill_the_wait_again", {}),
  ("test_drive_start_wait_1207", "test_runtime_ignition_p_to_d_waits_from_the_shift", {}),
] + [
  ("test_launch_engage_dm_steer", "test_driver_monitoring_state_does_not_block_the_first_start", {"fields": fields})
  for fields in ({"disableReason": "session"}, {"disableReason": "buildConfig"}, {"alertLevel": "one"}, {"alertLevel": "three"},
                 {"lockout": True}, {"alwaysOnLockout": True})
] + [
  ("test_launch_engage_dm_steer", "test_missing_driver_monitoring_messages_do_not_block_the_first_start", {}),
  ("test_launch_engage_dm_steer", "test_driver_monitoring_after_the_start_does_not_change_the_status", {}),
  ("test_launch_engage_dm_steer", "test_starts_while_the_driver_steers", {"angle": 0.0}),
  ("test_launch_engage_dm_steer", "test_starts_while_the_driver_steers", {"angle": -69.0}),
  ("test_launch_engage_dm_steer", "test_starts_while_the_driver_steers", {"angle": 45.0}),
  ("test_launch_engage_dm_steer", "test_press_right_after_shifting_into_drive_starts", {}),
  ("test_launch_engage_dm_steer", "test_system_conditions_still_need_one_second_before_the_start", {}),
]


@pytest.mark.parametrize("module,name,kw", CHANGED, ids=[f"{m}::{n}{kw}" for m, n, kw in CHANGED])
def test_changed_old_tests_with_the_setting_0_as_before(monkeypatch, tmp_path, module, name, kw):
  mod = importlib.import_module(f"openpilot.kovapilot.tests.{module}")
  assert mod.SLOW_NO_LEAD_STARTS is False  # the new expected value there
  monkeypatch.setattr(mod, "SLOW_NO_LEAD_STARTS", True)  # the old expected value
  monkeypatch.setattr(auto_engage_runtime, "read_auto_cruise_no_lead_speed", lambda params, store=None: 0.0)  # the setting 0
  getattr(mod, name)(monkeypatch=monkeypatch, tmp_path=tmp_path, **kw)


def test_changed_old_tests_fail_with_the_setting_0_and_the_new_expected_value(monkeypatch, tmp_path):
  # the changed lines are the ones the rule changes: with the setting 0 their new expected value (no start) is wrong
  mod = importlib.import_module("openpilot.kovapilot.tests.test_launch_engage")
  monkeypatch.setattr(auto_engage_runtime, "read_auto_cruise_no_lead_speed", lambda params, store=None: 0.0)
  with pytest.raises(AssertionError):
    mod.test_press_at_standstill_engages_when_nothing_stops(monkeypatch=monkeypatch, tmp_path=tmp_path)
