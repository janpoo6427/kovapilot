"""KOVA kova_codeclean_1225 (janpoo 2026-12-25 18:01:19 message 1585945529643302924 '1안 진행해줘'): two settings read while driving
without the repeated work, the same values.
- plannerd lane change speed (cruise.lane_change_speed): read_lane_change_speed through the one cache of its Params
  (kova_params_cache.kova_values) - before: a new KovaParamsStore every second (a deepcopy of the 100 KB catalog).
- controlsd hill rollback (engagement.hill_rollback_hold): HillRollbackSetting still looks every second, and judges again only when
  the saved KovaParams file or kova_params.json changed (saved_stamp / file_stamp, as LiveProfiles and CurveSlowdownPreference).
a) the values are those of the old read for many saved values and cars, b) a saved change is taken at the next read (1 s), as
before, c) an unchanged file makes no new store and no new judgement (fails on the old code: one every second), d) a missing or
broken file gives the old default and the old handling.
KOVA: 차로 변경 속도·오르막 밀림 설정 읽기 가볍게 — ⓐ 값 같음 ⓑ 바꾸면 다음 읽기(1초 안) ⓒ 파일 그대로면 다시 안 만듦(옛 코드는 실패)
ⓓ 없음·깨짐 때 같은 기본값·처리."""
import json
import random

import pytest

from openpilot.kovapilot.config import kova_params_cache
from openpilot.kovapilot.config.kova_params import (KOVA_PARAMS_KEY, KovaParamsStore, ParamsKovaParamsBackend, kova_params_settings,
                                                   load_bundled_catalog)
from openpilot.kovapilot.longitudinal import lane_change_speed as lcs
from openpilot.kovapilot.longitudinal import standstill_hold as sh
from openpilot.kovapilot.longitudinal.standstill_hold import HILL_ROLLBACK_KEY, SETTING_READ_EVERY, HillRollbackSetting
from openpilot.kovapilot.tests.test_hill_rollback_1223 import OTHERS, car_params, ioniq9_cp
from openpilot.kovapilot.tests.test_lane_change_speed import make_cp

CATALOG = load_bundled_catalog()
SCHEMA = CATALOG["schemaVersion"]
STORED = kova_params_settings(CATALOG)
HILL = next(s for s in CATALOG["settings"] if s["key"] == HILL_ROLLBACK_KEY)
FACT_KEYS = ("IsReleaseBranch", "AlphaLongitudinalEnabled", "DisengageOnAccelerator")  # the Params setting_conditions.facts reads
MODEL_NS = 50_000_000  # plannerd: one model frame
SECOND_NS = 1_000_000_000
CARS = {"ioniq9": ioniq9_cp, "ioniq9_no_long": lambda: ioniq9_cp(long=False), **{name: (lambda name=name: car_params(name)) for name in OTHERS}}


class FileParams:
  """Like Params: one file per key, each write a new file put in place by rename; KovaParams decoded (JSON) on every get()."""

  def __init__(self, root):
    self.root = root
    root.mkdir(parents=True, exist_ok=True)

  def get_param_path(self, key=""):
    return str(self.root / key)

  def get(self, key, block=False, return_default=False):
    path = self.root / key
    if not path.exists():
      return None
    raw = path.read_bytes()
    return json.loads(raw) if key == KOVA_PARAMS_KEY else raw

  def get_bool(self, key, block=False):
    path = self.root / key
    return path.exists() and path.read_bytes() == b"1"

  def put_raw(self, key, raw: bytes):
    temporary = self.root / (key + ".tmp")
    temporary.write_bytes(raw)
    temporary.replace(self.root / key)

  def put_bool(self, key, value, block=False):
    self.put_raw(key, b"1" if value else b"0")

  def save(self, values, revision=1):
    self.put_raw(KOVA_PARAMS_KEY, json.dumps({"schemaVersion": SCHEMA, "revision": revision, "values": values}).encode())


def old_lane_change_speed(params) -> bool:
  """read_lane_change_speed before kova_codeclean_1225, as it was: a new store every read."""
  try:
    value = KovaParamsStore(ParamsKovaParamsBackend(params)).values()[lcs.LANE_CHANGE_SPEED_KEY]
    return value == 1 if type(value) is int and value in (0, 1) else lcs.SPEED_DEFAULT
  except Exception:
    return lcs.SPEED_DEFAULT


def old_hill(params, CP) -> bool:
  """What HillRollbackSetting ran every second before kova_codeclean_1225: the whole judgement, a failed read off."""
  try:
    return bool(sh.running_hill_rollback(params, CP))
  except Exception:
    return False


def random_values(rng) -> dict:
  """Some saved settings of the definition with one of their values (the others missing = defaults)."""
  values = {}
  for setting in STORED:
    if rng.random() < 0.6:
      options = setting.get("options")
      values[setting["key"]] = rng.choice(options) if options else setting["defaultValue"]
  return values


def count_stores(monkeypatch) -> list:
  made = [0]
  init = KovaParamsStore.__init__

  def counted(self, *args, **kwargs):
    made[0] += 1
    init(self, *args, **kwargs)
  monkeypatch.setattr(KovaParamsStore, "__init__", counted)
  return made


def count_judgements(monkeypatch) -> list:
  judged = [0]
  judge = sh.running_hill_rollback

  def counted(params, CP):
    judged[0] += 1
    return judge(params, CP)
  monkeypatch.setattr(sh, "running_hill_rollback", counted)
  return judged


@pytest.fixture(autouse=True)
def fresh_cache(monkeypatch):
  monkeypatch.setattr(kova_params_cache, "_shared", None)


# ---- a) the values of the old read -------------------------------------------------------------------------------------
def test_a_lane_change_speed_same_values_as_the_old_read(tmp_path):
  rng = random.Random(1225)
  params = FileParams(tmp_path / "params")
  assert lcs.read_lane_change_speed(params) is old_lane_change_speed(params) is lcs.SPEED_DEFAULT  # nothing saved
  states = [{}, {lcs.LANE_CHANGE_SPEED_KEY: 0}, {lcs.LANE_CHANGE_SPEED_KEY: 1}, {lcs.LANE_CHANGE_SPEED_KEY: 0}]
  states += [random_values(rng) for _ in range(40)]
  seen = set()
  for revision, values in enumerate(states, start=1):
    params.save(values, revision)
    new = lcs.read_lane_change_speed(params)
    assert new is old_lane_change_speed(params), values
    seen.add(new)
  assert seen == {True, False}


def test_a_lane_change_speed_plannerd_reads_the_same_every_second(tmp_path):
  rng = random.Random(25)
  params = FileParams(tmp_path / "params")
  params.save({lcs.LANE_CHANGE_SPEED_KEY: 0})
  feature = lcs.LaneChangeSpeed(make_cp(), params)
  assert feature.enabled is False is old_lane_change_speed(params)
  for second in range(1, 30):
    if rng.random() < 0.5:
      params.save(random_values(rng), second)
    feature.poll_setting(second * SECOND_NS)
    assert feature.enabled is old_lane_change_speed(params)


def test_a_hill_rollback_judges_only_the_car_and_the_saved_values():
  # what lets a stamp of the saved file stand for the whole judgement: its one condition is this start's CarParams only
  assert [dependency.get("condition") for dependency in HILL["dependencies"]] == ["hillRollbackHold"]
  assert all("setting" not in dependency for dependency in HILL["dependencies"]) and not HILL.get("optionRequires")


@pytest.mark.parametrize("name", list(CARS))
def test_a_hill_rollback_same_as_the_old_judgement_every_second(tmp_path, name):
  CP = CARS[name]()
  rng = random.Random(name)
  params = FileParams(tmp_path / "params")
  setting = HillRollbackSetting(CP, params)
  states = [None, {}, None, {HILL_ROLLBACK_KEY: 1}, None, None, {HILL_ROLLBACK_KEY: 0}, None, {HILL_ROLLBACK_KEY: 1}, None]
  for _ in range(10):
    states += [random_values(rng), None, {**random_values(rng), HILL_ROLLBACK_KEY: rng.choice([0, 1])}, None]
  seen = set()
  for revision, values in enumerate(states, start=1):
    if values is not None:
      params.save(values, revision)
    for key in FACT_KEYS:  # the other Params of the condition judgement, changed without the saved settings
      params.put_bool(key, rng.random() < 0.5)
    expected = old_hill(params, CP)  # the old code read on this (first) frame and kept it for the second
    got = [setting.update() for _ in range(SETTING_READ_EVERY)]
    assert got == [expected] * SETTING_READ_EVERY, (name, revision, values)
    seen.add(expected)
  assert seen == ({True, False} if name == "ioniq9" else {False})


# ---- b) a saved change at the next read, as before ---------------------------------------------------------------------
def test_b_lane_change_speed_change_taken_at_the_next_poll(tmp_path):
  params = FileParams(tmp_path / "params")
  params.save({lcs.LANE_CHANGE_SPEED_KEY: 1})
  feature = lcs.LaneChangeSpeed(make_cp(), params)
  feature.poll_setting(0)
  writes = {37: 0, 75: 0, 76: 1, 141: 0}  # model frames (50 ms); 75 and 76: two writes before the next read
  value, written_at, flips = 1, None, []
  for frame in range(1, 200):
    now = frame * MODEL_NS
    if frame in writes:
      params.save({lcs.LANE_CHANGE_SPEED_KEY: writes[frame]}, frame)
      value, written_at = writes[frame], now
    polls = now >= feature.next_poll_ns
    before = feature.enabled
    feature.poll_setting(now)
    if polls:
      assert feature.enabled is old_lane_change_speed(params) is (value == 1)
    else:
      assert feature.enabled is before  # between two reads nothing is read, as before
    if feature.enabled is not before:
      flips.append(frame)
      assert now - written_at <= SECOND_NS  # within the poll of 1 s
  assert flips == [40, 80, 160]


def test_b_hill_rollback_change_taken_at_the_next_read(tmp_path):
  CP = ioniq9_cp()
  params = FileParams(tmp_path / "params")
  params.save({HILL_ROLLBACK_KEY: 0})
  setting = HillRollbackSetting(CP, params)
  on = []
  for frame in range(600):
    if frame == 150:
      params.save({HILL_ROLLBACK_KEY: 1}, 2)
    if frame == 399:
      params.save({HILL_ROLLBACK_KEY: 0}, 3)
    on.append(setting.update())
  assert on == [False] * 200 + [True] * 200 + [False] * 200  # read on the frames 0, 100, 200 ... as before


# ---- c) an unchanged file: no new store, no new judgement (the old code: one every second) ------------------------------
def test_c_lane_change_speed_no_new_store_while_the_file_is_unchanged(tmp_path, monkeypatch):
  params = FileParams(tmp_path / "params")
  params.save({lcs.LANE_CHANGE_SPEED_KEY: 0})
  made = count_stores(monkeypatch)
  feature = lcs.LaneChangeSpeed(make_cp(), params)
  for second in range(10):
    feature.poll_setting(second * SECOND_NS)
  assert feature.enabled is False
  assert made[0] == 1, made  # one store for this Params (before: one at the start and one every second, 11)
  params.save({lcs.LANE_CHANGE_SPEED_KEY: 1}, 2)
  feature.poll_setting(10 * SECOND_NS)
  assert feature.enabled is True and made[0] == 1  # the new bytes decoded by the same store (the catalog did not change)


def test_c_hill_rollback_no_new_judgement_while_the_files_are_unchanged(tmp_path, monkeypatch):
  CP = ioniq9_cp()
  params = FileParams(tmp_path / "params")
  params.save({HILL_ROLLBACK_KEY: 1})
  judged = count_judgements(monkeypatch)
  setting = HillRollbackSetting(CP, params)
  assert all(setting.update() for _ in range(10 * SETTING_READ_EVERY))  # 10 s
  assert setting.reads == 10 and judged[0] == 1, (setting.reads, judged)  # looked every second, judged once (before: 10)
  params.save({HILL_ROLLBACK_KEY: 0}, 2)
  assert not any(setting.update() for _ in range(SETTING_READ_EVERY))
  assert setting.reads == 11 and judged[0] == 2


# ---- d) a missing or broken file: the old default and handling ---------------------------------------------------------
def test_d_lane_change_speed_missing_or_broken(tmp_path):
  params = FileParams(tmp_path / "params")
  feature = lcs.LaneChangeSpeed(make_cp(), params)
  assert feature.enabled is lcs.SPEED_DEFAULT is old_lane_change_speed(params) is True  # nothing saved: the default
  broken = [b"{not json", json.dumps({"schemaVersion": 999}).encode(),
            json.dumps({"schemaVersion": SCHEMA, "revision": 1, "values": {lcs.LANE_CHANGE_SPEED_KEY: 2}}).encode(),
            json.dumps({"schemaVersion": SCHEMA, "revision": 1, "values": {lcs.LANE_CHANGE_SPEED_KEY: "1"}}).encode(),
            json.dumps({"schemaVersion": SCHEMA, "revision": -1, "values": {}}).encode(), b""]
  for second, raw in enumerate(broken, start=1):
    params.save({lcs.LANE_CHANGE_SPEED_KEY: 0}, second)  # a good one between (read)
    feature.poll_setting((2 * second - 1) * SECOND_NS)
    assert feature.enabled is False is old_lane_change_speed(params)
    params.put_raw(KOVA_PARAMS_KEY, raw)
    feature.poll_setting(2 * second * SECOND_NS)
    assert feature.enabled is lcs.SPEED_DEFAULT is old_lane_change_speed(params), raw
  (tmp_path / "params" / KOVA_PARAMS_KEY).unlink()
  assert lcs.read_lane_change_speed(params) is lcs.SPEED_DEFAULT is old_lane_change_speed(params)


def test_d_hill_rollback_missing_or_broken(tmp_path, monkeypatch):
  CP = ioniq9_cp()
  params = FileParams(tmp_path / "params")
  judged = count_judgements(monkeypatch)
  logged = []
  from openpilot.common.swaglog import cloudlog
  monkeypatch.setattr(cloudlog, "exception", lambda *args, **kwargs: logged.append(args))
  setting = HillRollbackSetting(CP, params)
  assert not any(setting.update() for _ in range(3 * SETTING_READ_EVERY))  # nothing saved: the default (off), judged every second
  assert judged[0] == 3 and setting.reads == 3 and not logged
  params.put_raw(KOVA_PARAMS_KEY, json.dumps({"schemaVersion": 999}).encode())
  assert not any(setting.update() for _ in range(3 * SETTING_READ_EVERY))  # broken: off, read again every second, logged once
  assert judged[0] == 6 and setting.read_failed and len(logged) == 1
  params.put_raw(KOVA_PARAMS_KEY, b"{not json")
  assert not any(setting.update() for _ in range(SETTING_READ_EVERY))
  assert judged[0] == 7 and len(logged) == 1
  params.save({HILL_ROLLBACK_KEY: 1}, 5)  # good again: on at the next read
  assert all(setting.update() for _ in range(2 * SETTING_READ_EVERY))
  assert len(logged) == 1
