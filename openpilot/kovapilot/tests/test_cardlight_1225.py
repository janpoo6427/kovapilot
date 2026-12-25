"""KOVA kova_cardlight_1225 (janpoo 12/25 21:31:11 'A'): card's 0.1 s pass asks read_cruise_sync_settings again only when the saved
values (each of the same type) or the catalog file changed - the same pass results as before.

- every pass gives what the pass before this change gave (old_pass below = 66cbebb97 card._kova_params_pass), through a run of
  passes with saved changes of every setting the pass reads, DisengageOnAccelerator, the accelerator press hold, a broken file,
  no file, another schemaVersion and a value out of range, then a good file again;
- while nothing changed the reader is asked once (before: every pass); a saved change, another catalog stamp, a catalog that
  cannot be seen and an error ask it again; DisengageOnAccelerator applies at the pass after it changed.
On the code before this change the same-result tests pass and the asked-once tests fail.
KOVA: 0.1초 바퀴 — 저장 값·카탈로그가 같으면 지난 답(같은 값), 바뀌면 그 바퀴에 반영, 오류·페달 미룸·DisengageOnAccelerator 는 그대로.
"""
import copy
import json
import random
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.common.params import Params
from openpilot.kovapilot.addon import card as kova_card
from openpilot.kovapilot.bridges.road_limit_sync import read_road_limit_sync
from openpilot.kovapilot.config import kova_params_cache
from openpilot.kovapilot.config.auto_engage_settings import (AUTO_CRUISE_NO_LEAD_SPEED_KEY, read_auto_cruise,
                                                              read_auto_cruise_no_lead_speed)
from openpilot.kovapilot.config.cruise_sync_settings import read_cruise_sync_settings
from openpilot.kovapilot.config.kova_params import (AUTO_CRUISE_KEY, CRUISE_SYNC_KEY, CRUISE_SYNC_SHADOW_KEY, KOVA_PARAMS_KEY,
                                                    LABS_ENABLED_KEY, ROAD_LIMIT_SYNC_KEY, KovaParamsStore, ParamsKovaParamsBackend,
                                                    bundled_setting)
from openpilot.selfdrive.car import card

KEYS = (CRUISE_SYNC_KEY, CRUISE_SYNC_SHADOW_KEY, LABS_ENABLED_KEY, ROAD_LIMIT_SYNC_KEY, AUTO_CRUISE_KEY, AUTO_CRUISE_NO_LEAD_SPEED_KEY)


class Once:
  def __init__(self):
    self.n = 0

  def is_set(self):
    self.n += 1
    return self.n > 1


def make_params(tmp_path, values, name):
  p = Params((tmp_path / name).as_posix())
  KovaParamsStore(ParamsKovaParamsBackend(p)).initialize_storage()
  state = p.get(KOVA_PARAMS_KEY)
  state["values"].update(values)
  state["revision"] += 1
  p.put(KOVA_PARAMS_KEY, state, block=True)
  return p


def car_for(p, gas=False, sync0=False, road=True, tick=True):
  c = object.__new__(card.Car)
  c.params = p
  c.kova_params = kova_params_cache.CachedKovaValues(p)
  c.cruise_sync_settings = (sync0, False, False)
  c.CS_prev = SimpleNamespace(gasPressed=gas)
  c.road_limit_sync = object() if road else None
  cc = SimpleNamespace(stock_auto_cruise_allowed=None, auto_cruise_no_lead_min_kph=None)
  if tick:
    cc.stock_set_speed_tick_allowed = None
  c.CI = SimpleNamespace(CC=cc)
  return c


def old_pass(c):
  """card params_thread one pass at 66cbebb97 (before kova_cardlight_1225): stock two lines + _kova_params_pass (REPLAY: no file)."""
  c.is_metric = c.params.get_bool("IsMetric")
  c.initial_cruise_speed = c.params.get("InitialCruiseSpeedKph", return_default=True)
  store = kova_params_cache.OnceValues(c.kova_params)
  enabled, stock_shadow = read_cruise_sync_settings(store)
  if enabled != c.cruise_sync_settings[0] and c._accelerator_pressed():
    enabled = c.cruise_sync_settings[0]
  c.cruise_sync_settings = enabled, stock_shadow, c.params.get_bool("DisengageOnAccelerator")
  c.road_limit_sync_mode = read_road_limit_sync(store) if c.road_limit_sync is not None else 0
  controller = c.CI.CC
  if hasattr(controller, "stock_auto_cruise_allowed"):
    controller.stock_auto_cruise_allowed = read_auto_cruise(c.params, store) and not c.cruise_sync_settings[2]
  if hasattr(controller, "auto_cruise_no_lead_min_kph"):
    controller.auto_cruise_no_lead_min_kph = read_auto_cruise_no_lead_speed(c.params, store)
  if hasattr(controller, "stock_set_speed_tick_allowed"):
    controller.stock_set_speed_tick_allowed = c.cruise_sync_settings[0] and not c.cruise_sync_settings[2]


def state(c):
  return (c.cruise_sync_settings, c.road_limit_sync_mode, vars(c.CI.CC).copy(), c.is_metric, c.initial_cruise_speed)


def write_value(p, key, value, schema=None):
  st = p.get(KOVA_PARAMS_KEY)
  st = copy.deepcopy(st) if isinstance(st, dict) else {"schemaVersion": 1, "revision": 0, "values": {}}
  st["values"][key] = value
  st["revision"] = int(st.get("revision", 0)) + 1
  if schema is not None:
    st["schemaVersion"] = schema
  p.put(KOVA_PARAMS_KEY, st, block=True)


@pytest.fixture(autouse=True)
def _replay(monkeypatch):
  monkeypatch.setattr(kova_card, "REPLAY", True)  # no applied-setting file
  monkeypatch.setattr(card.time, "sleep", lambda s: None)


def test_every_pass_the_same_as_before(tmp_path):
  options = {key: bundled_setting(key)["options"] for key in KEYS}
  rng = random.Random(1225)
  for road, tick in ((True, True), (False, False)):
    p = make_params(tmp_path, {CRUISE_SYNC_KEY: 1, LABS_ENABLED_KEY: 1, CRUISE_SYNC_SHADOW_KEY: 1}, f"p_{road}")
    old, new = car_for(p, road=road, tick=tick), car_for(p, road=road, tick=tick)
    events = []
    for n in range(400):
      r = rng.random()
      if r < 0.25:
        key = rng.choice(KEYS)
        write_value(p, key, rng.choice(options[key]))
        events.append(("value", key))
      elif r < 0.30:
        p.put_bool("DisengageOnAccelerator", rng.random() < 0.5, block=True)
        events.append(("doa",))
      elif r < 0.40:
        gas = rng.random() < 0.6
        old.CS_prev = new.CS_prev = SimpleNamespace(gasPressed=gas)
        events.append(("gas", gas))
      elif r < 0.42:
        Path(p.get_param_path(KOVA_PARAMS_KEY)).write_bytes(b"\xff\x00{")
        events.append(("broken",))
      elif r < 0.44:
        p.remove(KOVA_PARAMS_KEY)
        events.append(("no file",))
      elif r < 0.46:
        write_value(p, CRUISE_SYNC_KEY, 1, schema=999)
        events.append(("schema 999",))
      elif r < 0.48:
        write_value(p, CRUISE_SYNC_KEY, 2)  # out of range: the store raises
        events.append(("value 2",))
      elif r < 0.52:
        write_value(p, CRUISE_SYNC_KEY, rng.choice((0, 1)), schema=1)
        events.append(("good again",))
      old_pass(old)
      new.params_thread(Once())
      assert state(new) == state(old), (n, events[-3:])
    kinds = {e[0] for e in events}
    assert kinds >= {"value", "doa", "gas", "broken", "no file", "schema 999", "value 2", "good again"}


def test_accelerator_press_holds_a_change_until_released(tmp_path):
  p = make_params(tmp_path, {CRUISE_SYNC_KEY: 1}, "gas")
  old, new = car_for(p, sync0=True), car_for(p, sync0=True)
  for c in (old, new):
    c.cruise_sync_settings = (True, False, False)
  seen = []
  for n, (gas, change) in enumerate([(False, None), (True, 0), (True, None), (True, None), (False, None), (False, None),
                                     (True, 1), (False, None), (True, None), (False, None)]):
    if change is not None:
      write_value(p, CRUISE_SYNC_KEY, change)
    old.CS_prev = new.CS_prev = SimpleNamespace(gasPressed=gas)
    old_pass(old)
    new.params_thread(Once())
    assert state(new) == state(old), n
    seen.append(new.cruise_sync_settings[0])
  # the change waits for the release: on at the press, off at the first pass after it, on again at the next press only when released
  assert seen == [True, True, True, True, False, False, False, True, True, True]


def counting(monkeypatch):
  calls = []
  real = kova_card.read_cruise_sync_settings

  def counted(store):
    calls.append(1)
    return real(store)
  monkeypatch.setattr(kova_card, "read_cruise_sync_settings", counted)
  return calls


def test_asked_once_while_nothing_changed(tmp_path, monkeypatch):
  p = make_params(tmp_path, {CRUISE_SYNC_KEY: 1, LABS_ENABLED_KEY: 1, CRUISE_SYNC_SHADOW_KEY: 1}, "once")
  calls = counting(monkeypatch)
  c = car_for(p)
  for _ in range(10):
    c.params_thread(Once())
  assert len(calls) == 1 and c.cruise_sync_settings == (True, True, False)  # before: 10
  p.put_bool("DisengageOnAccelerator", True, block=True)
  c.params_thread(Once())
  assert len(calls) == 1 and c.cruise_sync_settings == (True, True, True)  # read every pass, applied at once
  assert c.CI.CC.stock_auto_cruise_allowed is False and c.CI.CC.stock_set_speed_tick_allowed is False
  write_value(p, CRUISE_SYNC_SHADOW_KEY, 0)
  c.params_thread(Once())
  assert len(calls) == 2 and c.cruise_sync_settings == (True, False, True)  # a saved change: this pass
  write_value(p, CRUISE_SYNC_SHADOW_KEY, 0)  # rewritten, the same values: not asked
  c.params_thread(Once())
  assert len(calls) == 2
  real_stamp = kova_card.file_stamp(kova_card.CATALOG_PATH)
  monkeypatch.setattr(kova_card, "file_stamp", lambda path: (real_stamp[0], real_stamp[1] + 1, real_stamp[2]))  # another catalog
  c.params_thread(Once())
  assert len(calls) == 3
  c.params_thread(Once())
  assert len(calls) == 3
  monkeypatch.setattr(kova_card, "file_stamp", lambda path: None)  # a catalog that cannot be seen: every pass
  for k in range(3):
    c.params_thread(Once())
    assert len(calls) == 4 + k


def test_errors_asked_every_pass_and_a_good_file_at_once(tmp_path, monkeypatch):
  p = make_params(tmp_path, {CRUISE_SYNC_KEY: 1}, "errors")
  calls = counting(monkeypatch)
  old, new = car_for(p), car_for(p)
  for bad in ({"schema": 999}, {"value": 2}):
    write_value(p, CRUISE_SYNC_KEY, bad.get("value", 1), schema=bad.get("schema"))
    for _ in range(3):
      n0 = len(calls)
      old_pass(old)
      new.params_thread(Once())
      assert len(calls) == n0 + 1 and state(new) == state(old) and new.cruise_sync_settings[:2] == (False, False)
    write_value(p, CRUISE_SYNC_KEY, 1, schema=1)
    old_pass(old)
    new.params_thread(Once())
    assert state(new) == state(old) and new.cruise_sync_settings[0] is True
  for broken in (b"\xff\x00{", b"", b"[1, 2]"):
    Path(p.get_param_path(KOVA_PARAMS_KEY)).write_bytes(broken)
    for _ in range(2):
      old_pass(old)
      new.params_thread(Once())
      assert state(new) == state(old)
  p.remove(KOVA_PARAMS_KEY)
  for _ in range(2):
    old_pass(old)
    new.params_thread(Once())
    assert state(new) == state(old)
  write_value(p, CRUISE_SYNC_KEY, 1, schema=1)
  old_pass(old)
  new.params_thread(Once())
  assert state(new) == state(old) and new.cruise_sync_settings[0] is True


def test_same_values_type_strict():
  same = getattr(kova_card, "_same_values", None)
  assert same is not None, "the code before kova_cardlight_1225 has no _same_values"
  assert same({"a": 1, "b": 2.5, "c": "x", "d": None, "e": True}, {"a": 1, "b": 2.5, "c": "x", "d": None, "e": True})
  for other in ({"a": 1.0}, {"a": True}, {"a": 2}, {"b": 1}, {"a": 1, "b": 1}, {}):
    assert not same({"a": 1}, other), other
  assert not same({"a": [1]}, {"a": [1]})  # not a plain value: counted as changed
  assert not same({"a": float("nan")}, {"a": float("nan")})
  assert json.loads(json.dumps({"a": 1})) == {"a": 1}
