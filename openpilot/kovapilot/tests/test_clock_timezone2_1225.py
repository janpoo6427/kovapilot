"""시계 시간대는 주행 중 화면이 '시계'일 때만 보임. kova_clocktz2_1225, 장푸님 12/25 17:41:59 글 1585940661658587240
('화면을 시계로 선택하면 그 아래에 보이게 하는 게 좋겠어').

The clock time zone (display.clock_timezone) shows only while the onroad screen (display.onroad_screen_mode) is 1 (Clock): a setting
dependency like the other child settings, so it is drawn under the onroad screen; KovaLink hides it on Driving with the guide to pick
Clock and shows it on Clock (whatever the car and its CarParams), kovaweb lists it as it lists every setting hidden by another setting
(kova_latdelay_1219), and the saved value is kept on Driving (the clock reads it; nothing is drawn there).
"""
import pytest

from openpilot.kovapilot.config import setting_conditions as sc
from openpilot.kovapilot.config.kova_params import KovaParamsStore, load_bundled_catalog
from openpilot.kovapilot.display.screen_mode import (CLOCK_TIMEZONE_KEY, CLOCK_TIMEZONE_KOREA, CLOCK_TIMEZONE_SYSTEM, SCREEN_MODE_CLOCK,
                                                     SCREEN_MODE_KEY, load_clock_timezone, load_screen_mode)
from openpilot.kovapilot.tests.test_kovaweb_unsupported_1219 import CARS, _link, _world

CATALOG = load_bundled_catalog()
SETTINGS = CATALOG["settings"]
BY_KEY = {setting["key"]: setting for setting in SETTINGS}
DRIVING = 0
GUIDE = {"ko": "'시계 시간대' 설정이 보이려면: ① '주행 중 화면' 설정을 '시계' 값으로 하기",
         "en": "To show 'Clock time zone': 1. set 'Onroad screen' to 'Clock'"}


class MemoryBackend:
  def __init__(self, value=None):
    self.value = value

  def get(self, key):
    return self.value

  def put(self, key, value, block=False):
    self.value = value


class FakeParams:
  def __init__(self, value):
    self.value = value

  def get(self, key):
    return self.value


def _values(screen, zone):
  return {s["key"]: s["defaultValue"] for s in SETTINGS} | {SCREEN_MODE_KEY: screen, CLOCK_TIMEZONE_KEY: zone}


# ---- 정의 / the definition -----------------------------------------------------------------------------------------------------
def test_1_the_dependency_is_the_onroad_screen_clock():
  item = BY_KEY[CLOCK_TIMEZONE_KEY]
  assert SCREEN_MODE_CLOCK == 1
  assert item["dependencies"] == [{"setting": SCREEN_MODE_KEY, "equals": SCREEN_MODE_CLOCK,
                                   "title": {"ko": "주행 중 화면 '시계'", "en": "Onroad screen 'Clock'"}}]
  assert BY_KEY[SCREEN_MODE_KEY]["optionTitles"]["1"] == {"ko": "시계", "en": "Clock"}
  # drawn under the onroad screen, right after it (the place stays order 95)
  assert sc.parent_of(item) == SCREEN_MODE_KEY
  display = [s["key"] for s in sorted((s for s in SETTINGS if s["groupId"] == "display"), key=lambda s: s["order"])]
  assert display.index(CLOCK_TIMEZONE_KEY) == display.index(SCREEN_MODE_KEY) + 1 and item["order"] == 95
  # a setting with a dependency needs an off value: 1, the comma system time zone (what the clock showed before)
  assert item["offValue"] == CLOCK_TIMEZONE_SYSTEM
  assert "dependencies" not in BY_KEY[SCREEN_MODE_KEY]
  assert "'시계'일 때만 보이고" in item["description"]["ko"] and "고른 값은 그대로 저장됩니다" in item["description"]["ko"]
  assert "only while the onroad screen is Clock" in item["description"]["en"] and "stays saved" in item["description"]["en"]


# ---- 판단 / the one judgement -------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("zone", [CLOCK_TIMEZONE_KOREA, CLOCK_TIMEZONE_SYSTEM])
@pytest.mark.parametrize("car", [sc.MET, sc.UNMET, sc.UNSUPPORTED, sc.UNKNOWN])
def test_2_hidden_on_driving_shown_on_clock(zone, car):
  conditions = {condition["id"]: car for condition in CATALOG["conditions"]}  # no car condition: the car never matters
  driving = sc.evaluate(SETTINGS, _values(DRIVING, zone), conditions, CATALOG["conditions"])
  item = driving[CLOCK_TIMEZONE_KEY]
  assert item["visibility"] == sc.CONDITION_HIDDEN
  assert item["hiddenBy"] == [{**BY_KEY[CLOCK_TIMEZONE_KEY]["dependencies"][0], "state": sc.UNMET}]
  assert item["guide"] == GUIDE
  assert item["parent"] == SCREEN_MODE_KEY and item["hiddenOptions"] == []
  assert driving[SCREEN_MODE_KEY]["dependents"] == [CLOCK_TIMEZONE_KEY]
  clock = sc.evaluate(SETTINGS, _values(SCREEN_MODE_CLOCK, zone), conditions, CATALOG["conditions"])[CLOCK_TIMEZONE_KEY]
  assert clock["visibility"] == sc.SHOWN and clock["guide"] is None and clock["hiddenBy"] == []
  assert clock["parent"] == SCREEN_MODE_KEY
  # what the car runs: the chosen value on Clock; on Driving the off value (no clock is drawn there)
  assert clock["effective"] == zone and item["effective"] == CLOCK_TIMEZONE_SYSTEM


def test_2_only_the_clock_time_zone_moves():
  conditions = {condition["id"]: sc.MET for condition in CATALOG["conditions"]}
  driving = sc.evaluate(SETTINGS, _values(DRIVING, 0), conditions, CATALOG["conditions"])
  clock = sc.evaluate(SETTINGS, _values(SCREEN_MODE_CLOCK, 0), conditions, CATALOG["conditions"])
  # the onroad screen itself differs only by its own value (effective 0 / 1); no other setting is hidden or shown by it
  assert {**driving[SCREEN_MODE_KEY], "effective": None} == {**clock[SCREEN_MODE_KEY], "effective": None}
  moved = {key for key in driving if key != SCREEN_MODE_KEY and driving[key] != clock[key]}
  assert moved == {CLOCK_TIMEZONE_KEY}, moved


# ---- 코바링크·코바웹 / KovaLink and kovaweb ----------------------------------------------------------------------------------------
@pytest.mark.parametrize("name", list(CARS))
@pytest.mark.parametrize("zone", [CLOCK_TIMEZONE_KOREA, CLOCK_TIMEZONE_SYSTEM])
def test_3_kovalink_hides_it_on_driving_and_kovaweb_lists_it_as_before(name, zone):
  raw = CARS[name]()
  for screen, visibility in ((DRIVING, sc.CONDITION_HIDDEN), (SCREEN_MODE_CLOCK, sc.SHOWN)):
    store, native, vehicle, web = _world(raw, {SCREEN_MODE_KEY: screen, CLOCK_TIMEZONE_KEY: zone})
    link = _link(store, native, vehicle, raw)
    row = link[CLOCK_TIMEZONE_KEY]
    assert (row["value"], row["visibility"], row["parent"]) == (zone, visibility, SCREEN_MODE_KEY), (name, screen)
    assert row["guide"] == (GUIDE if screen == DRIVING else None)
    assert link[SCREEN_MODE_KEY]["visibility"] == sc.SHOWN and link[SCREEN_MODE_KEY]["dependents"] == [CLOCK_TIMEZONE_KEY]
    # kovaweb leaves out only what the car cannot take; a setting hidden by another setting stays listed (kova_latdelay_1219)
    listed = {item["key"]: item for item in web.document()["settings"]}
    assert listed[CLOCK_TIMEZONE_KEY]["current"] == zone


# ---- 저장값 그대로 / the saved value stays ----------------------------------------------------------------------------------------
def test_4_the_saved_value_stays_on_driving():
  backend = MemoryBackend()
  store = KovaParamsStore(backend)
  store.initialize_storage()
  steps = [(CLOCK_TIMEZONE_KEY, CLOCK_TIMEZONE_SYSTEM), (SCREEN_MODE_KEY, SCREEN_MODE_CLOCK), (SCREEN_MODE_KEY, DRIVING),
           (SCREEN_MODE_KEY, SCREEN_MODE_CLOCK), (SCREEN_MODE_KEY, DRIVING), (CLOCK_TIMEZONE_KEY, CLOCK_TIMEZONE_KOREA),
           (SCREEN_MODE_KEY, SCREEN_MODE_CLOCK)]
  zone = 0
  for revision, (key, value) in enumerate(steps):
    store.update(key, value, revision, is_offroad=False)
    zone = value if key == CLOCK_TIMEZONE_KEY else zone
    assert backend.value["values"][CLOCK_TIMEZONE_KEY] == zone, (revision, key, value)
    # the UI reads the saved value, on Driving too (the clock is not drawn there)
    assert load_clock_timezone(FakeParams(backend.value)) == zone
    assert load_screen_mode(FakeParams(backend.value)) == backend.value["values"][SCREEN_MODE_KEY]
  # changing it while it is hidden (an older KovaLink, kovaweb) is still saved, as for the other child settings
  store.update(SCREEN_MODE_KEY, DRIVING, len(steps), is_offroad=False)
  store.update(CLOCK_TIMEZONE_KEY, CLOCK_TIMEZONE_SYSTEM, len(steps) + 1, is_offroad=False)
  assert load_clock_timezone(FakeParams(backend.value)) == CLOCK_TIMEZONE_SYSTEM
