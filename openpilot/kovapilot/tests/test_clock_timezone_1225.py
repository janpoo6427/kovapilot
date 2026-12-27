"""시계 시간대(display.clock_timezone): 0 한국(UTC+9, 기본)·1 콤마 시스템 시간대. kova_clocktz_1225,
장푸님 12/25 16:55:16 글 1585928904932069489('화면 시계 시간 기준? 한국인데 안 맞음'), 17:03:49 글 1585931059319676939 'A'.

The clock time zone: the catalog entry, the tolerant reader and the store round trip; Korea = UTC+9 from the wall clock whatever the
OS time zone and tzdata (UTC 08:00 -> 17:00, UTC 15:30 -> 00:30 the next day with the next weekday); 1 = the OS local time as before
(a process started with TZ=UTC); a switch shows within a second (the UI reads it 5 times a second, the clock asks it every frame);
while the wall clock isn't set neither shows a time; the onroad clock page follows ui_state.clock_timezone (drawn headless).
"""
import calendar
import os
import subprocess
import sys
import textwrap
import time
from pathlib import Path

import pytest

from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.kovapilot.config.kova_params import KOVA_PARAMS_KEY, KovaParamsStore, KovaParamsValidationError, load_bundled_catalog
from openpilot.kovapilot.display import screen_mode
from openpilot.kovapilot.display.screen_mode import (CLOCK_TIMEZONE_KEY, CLOCK_TIMEZONE_KOREA, CLOCK_TIMEZONE_SYSTEM, CLOCK_TIMEZONES,
                                                     DEFAULT_CLOCK_TIMEZONE, INVALID_DATE_TEXT, INVALID_TIME_TEXT, KOREA_UTC_OFFSET,
                                                     SCREEN_MODE_KEY, TZSET_INTERVAL, LocalClock, clock_text, clock_timezone_from_values,
                                                     load_clock_timezone)

from openpilot.kovapilot.tests.test_clock_view import app as clock_app, sm as clock_sm  # noqa: F401 (the shared fixtures)

REPO = Path(__file__).parents[3]


def _utc(y, mo, d, h, mi, s):
  return float(calendar.timegm((y, mo, d, h, mi, s, 0, 0, 0)))


# 2026-12-25 (a Friday) 08:00:00 UTC: 17:00 in Korea
UTC_0800 = _utc(2026, 12, 25, 8, 0, 0)
# 2026-12-25 15:30:00 UTC: 00:30 on Saturday 12-26 in Korea
UTC_1530 = _utc(2026, 12, 25, 15, 30, 0)


class MemoryBackend:
  def __init__(self, value=None):
    self.value = value

  def get(self, key):
    return self.value

  def put(self, key, value, block=False):
    self.value = value


class FakeParams:
  def __init__(self, value=None, exc=None):
    self.value = value
    self.exc = exc

  def get(self, key):
    if self.exc is not None:
      raise self.exc
    return self.value


class Fake:
  """the clock's inputs: a monotonic clock, the wall clock, tzset/localtime counters and the setting"""
  def __init__(self, wall=UTC_0800, zone=CLOCK_TIMEZONE_KOREA):
    self.t = 1000.0
    self.wall = wall
    self.zone = zone
    self.valid = True
    self.tzsets = 0
    self.localtimes = 0
    self.valid_checks = 0
    self.zone_asks = 0

  def monotonic(self):
    return self.t

  def wall_time(self):
    return self.wall

  def tzset(self):
    self.tzsets += 1
    time.tzset()

  def localtime(self):
    self.localtimes += 1
    return time.localtime(self.wall)

  def time_valid(self):
    self.valid_checks += 1
    return self.valid

  def timezone(self):
    self.zone_asks += 1
    return self.zone

  def clock(self, **kwargs):
    return LocalClock(monotonic=self.monotonic, tzset=self.tzset, localtime=self.localtime, time_valid=self.time_valid,
                      timezone=self.timezone, wall_time=self.wall_time, **kwargs)


@pytest.fixture
def tz():
  """set the process time zone like the comma's /etc/localtime would, and put it back afterwards"""
  old = os.environ.get("TZ")

  def set_tz(name):
    os.environ["TZ"] = name
    time.tzset()

  yield set_tz
  if old is None:
    os.environ.pop("TZ", None)
  else:
    os.environ["TZ"] = old
  time.tzset()


# ---- 설정 정의 / the catalog entry ----------------------------------------------------------------------------------------------
def test_1_catalog_entry():
  settings = {item["key"]: item for item in load_bundled_catalog()["settings"]}
  item = settings[CLOCK_TIMEZONE_KEY]
  assert CLOCK_TIMEZONE_KEY == "display.clock_timezone"
  assert item["groupId"] == "display" and item["type"] == "enum"
  assert tuple(item["options"]) == CLOCK_TIMEZONES == (0, 1) and item["defaultValue"] == DEFAULT_CLOCK_TIMEZONE == CLOCK_TIMEZONE_KOREA == 0
  assert CLOCK_TIMEZONE_SYSTEM == 1
  assert item["optionTitles"] == {"0": {"ko": "한국 (UTC+9)", "en": "Korea (UTC+9)"},
                                  "1": {"ko": "comma 시스템 시간대", "en": "comma system time zone"}}
  assert item["title"] == item["statusTitle"] == {"ko": "시계 시간대", "en": "Clock time zone"}
  ko, en = item["description"]["ko"], item["description"]["en"]
  assert "UTC+9" in ko and "UTC+9" in en and "1초" in ko and "within a second" in en
  assert "시스템 시간과 기록 시각은 바뀌지 않습니다" in ko and "the times in its logs do not" in en
  assert "GPS" in ko and "GPS" in en
  # the same grade as the other display settings: changes while driving, at once
  for key in ("display.onroad_screen_mode", "display.onroad_brightness_mode"):
    other = settings[key]
    for field in ("access", "risk", "applyPolicy", "applyTiming", "savePolicy", "availability"):
      assert item[field] == other[field], field
  assert (item["risk"], item["applyPolicy"]) == ("display", "immediate")
  assert item["readers"] == ["openpilot.kovapilot.display.screen_mode"]
  # kova_clocktz2_1225 (janpoo 12/25 17:41:59): shown only on the clock screen - the dependency and its off value in
  # test_clock_timezone2_1225.py
  assert [d["setting"] for d in item["dependencies"]] == [SCREEN_MODE_KEY] and "bundleId" not in item
  # right after the onroad screen, before the brightness
  assert settings[SCREEN_MODE_KEY]["order"] < item["order"] < settings["display.onroad_brightness_mode"]["order"]
  # the onroad screen's description now points to the setting
  assert "'시계 시간대' 설정을 따릅니다" in settings[SCREEN_MODE_KEY]["description"]["ko"]
  assert "Clock time zone setting" in settings[SCREEN_MODE_KEY]["description"]["en"]


@pytest.mark.parametrize("values, expected", [
  (None, 0), ([], 0), ({}, 0), ({CLOCK_TIMEZONE_KEY: 0}, 0), ({CLOCK_TIMEZONE_KEY: 1}, 1),
  ({CLOCK_TIMEZONE_KEY: 2}, 0), ({CLOCK_TIMEZONE_KEY: -1}, 0), ({CLOCK_TIMEZONE_KEY: True}, 0), ({CLOCK_TIMEZONE_KEY: 1.0}, 0),
  ({CLOCK_TIMEZONE_KEY: "1"}, 0), ({CLOCK_TIMEZONE_KEY: None}, 0), ({SCREEN_MODE_KEY: 1}, 0),
])
def test_2_reader_is_tolerant(values, expected):
  assert clock_timezone_from_values(values) == expected


def test_2_load_never_raises():
  assert load_clock_timezone(FakeParams(exc=RuntimeError("boom"))) == 0
  assert load_clock_timezone(FakeParams(None)) == 0
  assert load_clock_timezone(FakeParams("not json")) == 0
  assert load_clock_timezone(FakeParams({"schemaVersion": 1, "revision": 3})) == 0
  assert load_clock_timezone(FakeParams({"schemaVersion": 1, "revision": 3, "values": {CLOCK_TIMEZONE_KEY: 1}})) == 1


def test_3_store_default_and_change_while_driving():
  backend = MemoryBackend()
  store = KovaParamsStore(backend)
  store.initialize_storage()
  assert backend.value["values"][CLOCK_TIMEZONE_KEY] == 0
  assert load_clock_timezone(FakeParams(backend.value)) == CLOCK_TIMEZONE_KOREA
  for revision, zone in enumerate((1, 0, 1)):
    document = store.update(CLOCK_TIMEZONE_KEY, zone, revision, is_offroad=False)
    assert document["revision"] == revision + 1
    assert load_clock_timezone(FakeParams(backend.value)) == zone
  item = next(s for s in store.document()["settings"] if s["key"] == CLOCK_TIMEZONE_KEY)
  assert type(item["value"]) is int and item["value"] == 1
  assert backend.value["values"][SCREEN_MODE_KEY] == 0  # nothing else moved


@pytest.mark.parametrize("value", [2, -1, True, 1.0, "1", None])
def test_3_store_rejects_invalid_values(value):
  with pytest.raises(KovaParamsValidationError):
    KovaParamsStore(MemoryBackend()).update(CLOCK_TIMEZONE_KEY, value, 0, is_offroad=False)


# ---- 한국 / Korea -----------------------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("zone_name", ["UTC", "America/New_York", "Europe/London", "Asia/Seoul", "Nowhere/No_Tzdata"])
@pytest.mark.parametrize("wall, expected", [
  (UTC_0800, ("17:00:00", "2026.12.25 FRI")),
  (UTC_1530, ("00:30:00", "2026.12.26 SAT")),  # past midnight in Korea: the next day and weekday
  (_utc(2026, 12, 25, 14, 59, 59), ("23:59:59", "2026.12.25 FRI")),
  (_utc(2026, 12, 25, 15, 0, 0), ("00:00:00", "2026.12.26 SAT")),
  (_utc(2026, 12, 31, 15, 0, 0), ("00:00:00", "2027.01.01 FRI")),  # the year ends 9 hours earlier in Korea
  (_utc(2026, 7, 1, 3, 0, 0), ("12:00:00", "2026.07.01 WED")),  # summer: still +9 (no daylight saving)
])
def test_4_korea_is_utc_plus_9_whatever_the_os_time_zone(tz, zone_name, wall, expected):
  tz(zone_name)
  fake = Fake(wall=wall, zone=CLOCK_TIMEZONE_KOREA)
  clock = fake.clock(gmtime=time.gmtime)
  assert clock.zone() == CLOCK_TIMEZONE_KOREA
  assert clock_text(clock.now()) == expected
  # the OS time zone is neither read again nor used
  assert (fake.tzsets, fake.localtimes) == (0, 0)


def test_4_korea_is_the_default_for_a_bad_setting():
  for bad in (2, -1, True, "1", None, 1.0):
    fake = Fake(zone=bad)
    assert fake.clock().zone() == CLOCK_TIMEZONE_KOREA
    assert clock_text(fake.clock().now()) == ("17:00:00", "2026.12.25 FRI")

  def broken():
    raise RuntimeError("boom")

  clock = LocalClock(time_valid=lambda: True, timezone=broken, wall_time=lambda: UTC_0800)
  assert clock.zone() == CLOCK_TIMEZONE_KOREA and clock_text(clock.now()) == ("17:00:00", "2026.12.25 FRI")
  assert KOREA_UTC_OFFSET == 9 * 3600


# ---- 콤마 시스템 시간대 / the comma's time zone -----------------------------------------------------------------------------------
@pytest.mark.parametrize("zone_name, expected", [
  ("UTC", ("08:00:00", "2026.12.25 FRI")),
  ("Asia/Seoul", ("17:00:00", "2026.12.25 FRI")),
  ("America/New_York", ("03:00:00", "2026.12.25 FRI")),
])
def test_5_system_follows_the_os_local_time(tz, zone_name, expected):
  tz(zone_name)
  fake = Fake(zone=CLOCK_TIMEZONE_SYSTEM)
  clock = fake.clock()
  assert clock_text(clock.now()) == expected
  assert (fake.tzsets, fake.localtimes) == (1, 1)
  # the zone is read again about once a minute, as before
  for _ in range(20):
    fake.t += 0.5
    clock.now()
  assert fake.tzsets == 1
  fake.t += TZSET_INTERVAL
  clock.now()
  assert fake.tzsets == 2


def test_5_without_a_setting_the_clock_is_the_os_local_time_as_before(tz):
  tz("UTC")
  clock = LocalClock(time_valid=lambda: True, localtime=lambda: time.localtime(UTC_0800))
  assert clock.zone() == CLOCK_TIMEZONE_SYSTEM
  assert clock_text(clock.now()) == ("08:00:00", "2026.12.25 FRI")


def test_5_a_process_started_with_tz_utc():
  """a UI started with TZ=UTC (a comma whose /etc/localtime is UTC): 1 shows the OS local time (UTC), 0 Korea time"""
  code = textwrap.dedent(f"""
    import calendar
    import time
    from openpilot.kovapilot.display.screen_mode import LocalClock, clock_text
    T = {UTC_0800!r}
    now = time.time()
    for zone in (0, 1):
      fixed = LocalClock(time_valid=lambda: True, timezone=lambda zone=zone: zone, wall_time=lambda: T,
                         localtime=lambda: time.localtime(T))
      real = LocalClock(time_valid=lambda: True, timezone=lambda zone=zone: zone)
      got = real.now()
      want = time.localtime() if zone == 1 else time.gmtime(time.time() + 9 * 3600)
      print(zone, *clock_text(fixed.now()), abs(calendar.timegm(got) - calendar.timegm(want)) <= 2, time.localtime().tm_gmtoff)
  """)
  env = {**os.environ, "TZ": "UTC"}
  out = subprocess.run([sys.executable, "-c", code], env=env, capture_output=True, text=True, check=True, timeout=60).stdout.split("\n")
  assert out[0] == "0 17:00:00 2026.12.25 FRI True 0"
  assert out[1] == "1 08:00:00 2026.12.25 FRI True 0"


# ---- 바꿈은 1초 안 / a switch shows within a second ---------------------------------------------------------------------------------
def test_6_a_switch_shows_on_the_next_frame(tz):
  tz("UTC")
  fake = Fake(zone=CLOCK_TIMEZONE_KOREA)
  clock = fake.clock()
  assert clock_text(clock.now())[0] == "17:00:00"
  fake.t += 0.05  # the next frame
  fake.zone = CLOCK_TIMEZONE_SYSTEM
  assert clock_text(clock.now())[0] == "08:00:00"
  assert fake.tzsets == 1  # the OS zone read when it is first needed
  fake.t += 0.05
  fake.zone = CLOCK_TIMEZONE_KOREA
  assert clock_text(clock.now())[0] == "17:00:00"
  assert fake.zone_asks == 3  # asked on every call, nothing cached


def test_6_the_ui_reads_it_with_the_other_display_settings_within_a_second():
  """ui_state.update_params (the params thread, every PARAM_UPDATE_TIME) puts the saved setting in ui_state.clock_timezone"""
  from openpilot.selfdrive.ui import ui_state as ui_state_module
  from openpilot.selfdrive.ui.ui_state import UIState
  assert ui_state_module.PARAM_UPDATE_TIME <= 1.0
  with OpenpilotPrefix():
    params = Params()
    state = object.__new__(UIState)
    state._initialize()
    assert state.clock_timezone == DEFAULT_CLOCK_TIMEZONE == 0  # nothing saved yet
    for zone in (1, 0, 1):
      params.put(KOVA_PARAMS_KEY, {"schemaVersion": 1, "revision": 1, "values": {CLOCK_TIMEZONE_KEY: zone}}, block=True)
      state.update_params()
      assert state.clock_timezone == zone
    params.put(KOVA_PARAMS_KEY, {"schemaVersion": 1, "revision": 1, "values": {CLOCK_TIMEZONE_KEY: 7}}, block=True)
    state.update_params()
    assert state.clock_timezone == 0


# ---- 시각 무효 / the wall clock not set -----------------------------------------------------------------------------------------------
@pytest.mark.parametrize("zone", [CLOCK_TIMEZONE_KOREA, CLOCK_TIMEZONE_SYSTEM])
def test_7_no_time_until_the_wall_clock_is_set(zone):
  fake = Fake(zone=zone)
  fake.valid = False
  clock = fake.clock()
  assert clock.now() is None
  assert clock_text(clock.now()) == (INVALID_TIME_TEXT, INVALID_DATE_TEXT) == ("--:--:--", "")
  fake.valid = True
  fake.t += 1.0
  assert clock.now() is not None
  assert fake.localtimes == (1 if zone == CLOCK_TIMEZONE_SYSTEM else 0)


# ---- 배선 / wiring -------------------------------------------------------------------------------------------------------------------
def test_8_every_clock_on_screen_is_the_one_local_clock():
  """the clock page makes its ClockView with the setting; nothing else on the UI draws the time with localtime"""
  addon = (REPO / "openpilot/kovapilot/addon/mici_augmented_road_view.py").read_text(encoding="utf-8")
  assert "ClockView(clock=LocalClock(timezone=lambda: ui_state.clock_timezone))" in addon
  for name in ("clock_view.py", "clock_route_view.py"):
    source = (REPO / "openpilot/selfdrive/ui/mici/onroad" / name).read_text(encoding="utf-8")
    assert "localtime" not in source and "gmtime" not in source and "tzset" not in source, name
  ui = (REPO / "openpilot/selfdrive/ui/ui_state.py").read_text(encoding="utf-8")
  assert "self.clock_timezone = load_clock_timezone(self.params)" in ui
  # the OS time zone is not touched
  source = Path(screen_mode.__file__).read_text(encoding="utf-8")
  assert "os.environ" not in source and "timedatectl" not in source and "import os" not in source


# ---- 화면 / the onroad clock page drawn headless ---------------------------------------------------------------------------------------
@pytest.mark.skipif(os.environ.get("RAYLIB_BACKEND") != "headless", reason="draws with the headless raylib backend")
def test_9_the_clock_page_follows_the_setting(tz, request, monkeypatch):
  app, sm = request.getfixturevalue("clock_app"), request.getfixturevalue("clock_sm")  # test_clock_view's fixtures
  import raylib_nb as rl
  from openpilot.kovapilot.display.screen_mode import SCREEN_MODE_CLOCK
  from openpilot.kovapilot.tests.test_clock_view import CountingClient, Drive
  from openpilot.selfdrive.ui.mici.onroad.augmented_road_view import AugmentedRoadView
  from openpilot.selfdrive.ui.ui_state import ui_state
  tz("UTC")
  sm.frame = 1
  for name, value in (("sm", sm), ("started", True), ("ignition", True), ("started_time", time.monotonic()), ("_started_frame", 0),
                      ("screen_mode", SCREEN_MODE_CLOCK), ("navigation_enabled", False), ("nav_destination_set", False),
                      ("clock_timezone", DEFAULT_CLOCK_TIMEZONE)):
    monkeypatch.setattr(ui_state, name, value)
  rect = rl.Rectangle(0, 0, 536, 240)
  view = AugmentedRoadView()
  try:
    view.set_rect(rect)
    cameras = {stream: CountingClient() for stream in view._clients}
    view._clients = cameras
    view.client = cameras[view.stream_type]
    clock = view._clock_view._clock
    assert isinstance(clock, LocalClock)
    monkeypatch.setattr(clock, "_wall_time", lambda: UTC_0800)
    monkeypatch.setattr(clock, "_localtime", lambda: time.localtime(UTC_0800))
    monkeypatch.setattr(clock, "_time_valid", lambda: True)
    drive = Drive(sm)

    def frame(zone):
      ui_state.clock_timezone = zone
      next(app)
      drive.feed()
      view.render(rect)
      return view._clock_view.text

    assert frame(DEFAULT_CLOCK_TIMEZONE) == ("17:00:00", "2026.12.25 FRI")
    assert frame(CLOCK_TIMEZONE_SYSTEM) == ("08:00:00", "2026.12.25 FRI")  # the next frame
    assert frame(CLOCK_TIMEZONE_KOREA) == ("17:00:00", "2026.12.25 FRI")
    monkeypatch.setattr(clock, "_wall_time", lambda: UTC_1530)
    assert frame(CLOCK_TIMEZONE_KOREA) == ("00:30:00", "2026.12.26 SAT")
    assert sum(c.recv_calls for c in cameras.values()) == 0  # still the clock page: no camera frame asked for
  finally:
    view.close()
