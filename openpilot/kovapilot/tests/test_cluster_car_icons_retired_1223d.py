"""KOVA kova_caricons_1223d (janpoo 2026-12-23 21:43:07, message 1585276571076268043 '사용자 설정에서 다시 빼자'): the two cluster
car shape settings of kova_caricons_1223c (engagement.cluster_white_box_icon, engagement.cluster_gray_box_icon) are out of the
catalog again and retired (the out-of-catalog rule) - the panda shows a white box as a white car and a gray box as a gray car on every
supported car, with no setting. A comma that saved them (a save or a start writes every value) reads its KovaParams as before:
the two saved values are not read, the other values stay, the next start or save drops the two; a store without them is as
before. Memory store only (no file, no comma).
KOVA kova_caricons_1223d: 계기판 차량 표시 모양 (앞차)/(주변 차) 설정 둘 은퇴 — 두 값이 저장된 콤마도 설정을 그대로 읽음(두 값은 안 읽음),
다른 설정 값은 그대로, 다음 시작·저장 때 두 값을 지움. 메모리 저장소만(파일·콤마 쓰기 0).
"""
from copy import deepcopy

import pytest

from openpilot.kovapilot.config.kova_params import (KOVA_PARAMS_KEY, KovaParamsStore, kova_params_settings,
                                                   load_bundled_catalog)
from tools.kovapilot import kova_params_import as imp

from openpilot.kovapilot.tests.test_longdef_rule_0101 import dropped  # KOVA kova_longdef1b_0101: 은퇴 목록 대신 규칙
CATALOG = load_bundled_catalog()
BY_KEY = {setting["key"]: setting for setting in CATALOG["settings"]}
WHITE, GRAY = "engagement.cluster_white_box_icon", "engagement.cluster_gray_box_icon"
OLD = (WHITE, GRAY)
# other settings saved away from their defaults: a reboot switch, an immediate choice, an immediate number
OTHER = {"steering.always_on": 1, "steering.lane_change_mode": 2, "display.onroad_brightness_fixed": 40}
DEFAULTS = {setting["key"]: setting["defaultValue"] for setting in kova_params_settings(CATALOG)}
SAVED = {**DEFAULTS, **OTHER}  # every value written, as a save or a start writes them
REVISION = 3
# the 1223c values (4 = white car); a comma may have both, or one
CASES = {"both": {WHITE: 4, GRAY: 4}, "white_only": {WHITE: 4}, "gray_only": {GRAY: 4}}


class Backend:
  """KovaParams kept in memory (no file, no comma)."""

  def __init__(self, values=None):
    self.value = None if values is None else {"schemaVersion": CATALOG["schemaVersion"], "revision": REVISION, "values": dict(values)}
    self.puts = 0

  def get(self, key):
    assert key == KOVA_PARAMS_KEY
    return deepcopy(self.value)

  def put(self, key, value, block=False):
    assert key == KOVA_PARAMS_KEY
    self.value, self.puts = deepcopy(value), self.puts + 1


def _stored(values):
  return {"schemaVersion": CATALOG["schemaVersion"], "revision": REVISION, "values": values}


def test_the_two_settings_are_out_of_the_catalog_and_retired():
  for key in OLD:
    # KOVA kova_longdef1b_0101: 옛 기대 RETIRED_KEYS 안 → 새 기대 저장값이 남아도 읽힘·버려짐 · 까닭 장푸님 16:03 글 1588452651727855728
    assert key not in BY_KEY and key not in DEFAULTS and dropped(key), key
  assert all(DEFAULTS[key] != value for key, value in OTHER.items())


@pytest.mark.parametrize("old", CASES.values(), ids=CASES.keys())
def test_a_store_with_the_old_values_reads_as_one_without_them(old):
  backend = Backend({**SAVED, **old})
  store, clean = KovaParamsStore(backend), KovaParamsStore(Backend(SAVED))
  values, web = store.values(), store.web_state()  # no KovaParamsValidationError (the 1223d catalog alone raised it)
  assert not set(OLD) & set(values) and not set(OLD) & set(web["values"]) and not set(OLD) & set(web["pending"])
  assert values == clean.values() == SAVED
  assert web == clean.web_state() and web["revision"] == REVISION
  assert backend.puts == 0 and set(old) <= set(backend.value["values"])  # reading writes nothing


@pytest.mark.parametrize("old", CASES.values(), ids=CASES.keys())
def test_the_start_drops_the_old_values_in_one_write(old):
  backend = Backend({**SAVED, **old})
  KovaParamsStore(backend).initialize_storage()
  assert backend.puts == 1 and backend.value == _stored(SAVED)  # the others as saved, the revision as it was
  assert KovaParamsStore(backend).values() == SAVED


@pytest.mark.parametrize("old", CASES.values(), ids=CASES.keys())
def test_a_save_drops_the_old_values_and_keeps_the_others(old):
  # the car / app path (update)
  backend = Backend({**SAVED, **old})
  KovaParamsStore(backend).update("steering.always_on", 0, REVISION, is_offroad=True)
  assert backend.value["values"] == {**SAVED, "steering.always_on": 0} and backend.value["revision"] == REVISION + 1
  # the kovaweb path (save_now)
  backend = Backend({**SAVED, **old})
  web = KovaParamsStore(backend).save_now("display.onroad_brightness_fixed", 50, REVISION)
  assert backend.value["values"] == {**SAVED, "display.onroad_brightness_fixed": 50} and web["revision"] == REVISION + 1
  assert not set(OLD) & set(web["values"])


def test_the_settings_import_skips_them_as_retired():
  data = {"format": "kova-settings", "formatVersion": 1, "schemaVersion": CATALOG["schemaVersion"],
          "values": {WHITE: 4, GRAY: 4, "steering.always_on": 1}}
  plan = imp.plan_import(KovaParamsStore(Backend({})), data)
  # KOVA kova_longdef1b_0101: 옛 기대 'retired setting' → 새 기대 'unknown setting'(은퇴 목록 없음) · 까닭 장푸님 16:03 글 1588452651727855728
  assert (WHITE, 4, "unknown setting") in plan.skipped and (GRAY, 4, "unknown setting") in plan.skipped
  assert plan.changes == {"steering.always_on": 1}


def test_a_store_without_them_is_as_before():
  backend = Backend(SAVED)
  store = KovaParamsStore(backend)
  assert store.values() == SAVED and store.web_state() == {"revision": REVISION, "values": SAVED, "pending": {}}
  store.initialize_storage()
  assert backend.puts == 0 and backend.value == _stored(SAVED)  # nothing to write
  # nothing saved yet: the defaults (the two are not among them), written once at the start
  backend = Backend()
  assert KovaParamsStore(backend).values() == DEFAULTS
  KovaParamsStore(backend).initialize_storage()
  assert backend.puts == 1 and backend.value["values"] == DEFAULTS
