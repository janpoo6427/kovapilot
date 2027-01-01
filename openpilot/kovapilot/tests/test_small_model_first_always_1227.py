"""KOVA kova_smallfirst2_1227 (janpoo 12/27 19:31:39 글 1586693036279079082 '아예 실험실이라는 구분을 제거하고 코드에 임베딩 시키는건데 이전
값의 유무가 의미가 있어?'): the small model first has no setting any more - always on in the code. The labs switch
labs.small_model_first is out of the catalog and retired (the out-of-catalog rule): a saved 0 or 1 is not read (a comma that saved 0 starts on
the small model first too) and is dropped at the next start or save, the settings import skips it. modeld takes it only with an
eGPU, as before (no eGPU: nothing changes). What it does (the hand-over rule, the child process, the way back) is as 12/17-12/24.
The other labs settings and labs.enabled are untouched. Memory store only (no file, no comma).
KOVA kova_smallfirst2_1227: 작은 모델 먼저 = 설정 없음·늘 켬 — 정의에 키 없음(은퇴), 옛 저장값 0 이 있어도 작은 모델 먼저, eGPU 없으면 그대로.
KOVA kova_smallfirst3_1227 (janpoo 12/27 20:22:51 글 1586705921793331243 '시험을 다시 정리해야지'): the old switch test
test_small_model_first_switch_1217 is merged here (its definition, read, broken store, eGPU and link row cases are 1, 2, 3, 7;
its 'read once at the start' is 8). KOVA: 옛 스위치 시험 파일을 여기에 합침.
"""
from copy import deepcopy
from pathlib import Path

import pytest

from openpilot.kovapilot.config import kova_params, kova_params_cache
from openpilot.kovapilot.config.kova_params import (KOVA_PARAMS_KEY, LABS_ENABLED_KEY, KovaParamsStore, kova_params_settings,
                                                   load_bundled_catalog)
from openpilot.kovapilot.models import small_first as sf
from tools.kovapilot import kova_params_import as imp

from openpilot.kovapilot.tests.test_longdef_rule_0101 import dropped  # KOVA kova_longdef1b_0101: 은퇴 목록 대신 규칙
OP = Path(__file__).resolve().parents[2]
KEY = "labs.small_model_first"
CATALOG = load_bundled_catalog()
DEFAULTS = {setting["key"]: setting["defaultValue"] for setting in kova_params_settings(CATALOG)}
OTHER = {"steering.always_on": 1, "steering.lane_change_mode": 2, LABS_ENABLED_KEY: 1}  # saved away from their defaults
SAVED = {**DEFAULTS, **OTHER}
REVISION = 3
# the labs settings that stay (task: only this one out)
LABS_KEPT = ("labs.enabled", "cruise.accelerator_sync_stock_shadow", "steering.lane_change_one_touch_tap_off",
             "steering.low_speed_curvature")


class FakeParams:
  """Params with the saved KovaParams only (values None: nothing saved at all)."""

  def __init__(self, values=None, broken=False):
    self.value = None if values is None else {"schemaVersion": 1, "revision": 1, "values": dict(values)}
    self.broken = broken

  def get(self, key, *args, **kwargs):
    if key != KOVA_PARAMS_KEY:
      return None
    return {"schemaVersion": 999} if self.broken else deepcopy(self.value)

  def get_bool(self, key, *args, **kwargs):
    return False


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


@pytest.fixture(autouse=True)
def fresh_cache(monkeypatch):
  monkeypatch.setattr(kova_params_cache, "_shared", None)


def test_1_no_key_in_the_definition_and_retired():
  keys = [s["key"] for s in CATALOG["settings"]]
  assert KEY not in keys and KEY not in DEFAULTS
  # KOVA kova_longdef1b_0101: 옛 기대 RETIRED_KEYS 안·은퇴 상수 둘 → 새 기대 읽힘·버려짐·은퇴 상수 없음 · 까닭 장푸님 16:03 글 1588452651727855728
  assert dropped(KEY) and not hasattr(kova_params, "SMALL_MODEL_FIRST_RETIRED_KEY") and not hasattr(sf, "SMALL_MODEL_FIRST_KEY")
  text = (OP / "kovapilot/config/kova_params.json").read_text(encoding="utf-8")
  for word in (KEY, "small_model_first", "작은 모델로 먼저", "Small model first", "small_first"):
    assert word not in text, word
  assert not [d for s in CATALOG["settings"] for d in s.get("dependencies", ()) if d.get("setting") == KEY]
  kovaweb = (OP / "kovapilot/gateway/kovaweb/static/kovaweb.js").read_text(encoding="utf-8")
  assert KEY not in kovaweb and "작은 모델로 먼저" not in kovaweb
  # the other labs settings and the labs switch stay
  assert all(k in keys for k in LABS_KEPT)
  assert CATALOG["schemaVersion"] == 1


@pytest.mark.parametrize("saved", [
  None,  # nothing saved at all
  {},  # a store without it
  {KEY: 0},  # the old switch saved off (the default before): on now
  {KEY: 0, LABS_ENABLED_KEY: 0},
  {KEY: 0, LABS_ENABLED_KEY: 1},
  {KEY: 1},
  {KEY: 1, LABS_ENABLED_KEY: 1},
  {LABS_ENABLED_KEY: 0},
  {KEY: 7},  # not a value it ever had
], ids=["none", "empty", "old0", "old0_labs0", "old0_labs1", "old1", "old1_labs1", "labs0", "old7"])
def test_2_small_model_first_without_a_setting(saved):
  assert sf.small_model_first_running(FakeParams(saved)) is True
  kova_params_cache._shared = None
  assert sf.SmallFirst.from_params(FakeParams(saved), True).enabled  # an eGPU: the small model first
  kova_params_cache._shared = None
  assert not sf.SmallFirst.from_params(FakeParams(saved), False).enabled  # no eGPU: nothing changes


def test_3_a_broken_store_or_no_params_still_on():
  assert sf.small_model_first_running(FakeParams(broken=True)) is True
  assert sf.small_model_first_running(None) is True
  assert sf.SmallFirst.from_params(FakeParams(broken=True), True).enabled
  assert not sf.SmallFirst.from_params(FakeParams(broken=True), False).enabled
  assert not hasattr(sf, "read_small_model_first")  # nothing reads the saved value any more


@pytest.mark.parametrize("old", [0, 1])
def test_4_a_store_with_the_old_value_reads_as_one_without_it(old):
  backend = Backend({**SAVED, KEY: old})
  store, clean = KovaParamsStore(backend), KovaParamsStore(Backend(SAVED))
  values, web = store.values(), store.web_state()
  assert KEY not in values and KEY not in web["values"] and KEY not in web["pending"]
  assert values == clean.values() == SAVED and web == clean.web_state()
  assert backend.puts == 0 and backend.value["values"][KEY] == old  # reading writes nothing


@pytest.mark.parametrize("old", [0, 1])
def test_5_the_start_and_a_save_drop_the_old_value(old):
  backend = Backend({**SAVED, KEY: old})
  KovaParamsStore(backend).initialize_storage()
  assert backend.puts == 1 and backend.value == {"schemaVersion": CATALOG["schemaVersion"], "revision": REVISION, "values": SAVED}
  backend = Backend({**SAVED, KEY: old})
  KovaParamsStore(backend).update("steering.always_on", 0, REVISION, is_offroad=True)
  assert backend.value["values"] == {**SAVED, "steering.always_on": 0}
  fresh = Backend()
  KovaParamsStore(fresh).initialize_storage()
  assert KEY not in fresh.value["values"] and fresh.value["values"] == DEFAULTS


def test_6_the_settings_import_skips_it_as_retired():
  data = {"format": "kova-settings", "formatVersion": 1, "schemaVersion": CATALOG["schemaVersion"],
          "values": {KEY: 0, "steering.always_on": 1}}
  plan = imp.plan_import(KovaParamsStore(Backend({})), data)
  # KOVA kova_longdef1b_0101: 옛 기대 'retired setting' → 새 기대 'unknown setting'(은퇴 목록 없음) · 까닭 장푸님 16:03 글 1588452651727855728
  assert (KEY, 0, "unknown setting") in plan.skipped and plan.changes == {"steering.always_on": 1}


def test_7_no_link_row_and_no_document_item():
  import json
  for name in ("vehicle_info_big_running.json", "vehicle_info_big_failed_local_running.json", "vehicle_info_offroad.json"):
    fixture = json.loads((OP / "kovapilot/tests/fixtures" / name).read_text(encoding="utf-8"))
    assert KEY not in json.dumps(fixture), name
  document = KovaParamsStore(Backend({**SAVED, KEY: 0})).document()
  assert KEY not in [s["key"] for s in document["settings"]]


def test_8_modeld_and_selfdrived_ask_the_same_one_place():
  modeld = (OP / "selfdrive/modeld/modeld.py").read_text(encoding="utf-8")
  main = modeld[modeld.index("def main(demo=False):"):]
  assert main.count("kova_small_first.SmallFirst.from_params(") == 1 and "small_model_first" not in main
  # KOVA kova_smallfirst3_1227 (from test_small_model_first_switch_1217.test_read_once_at_the_start): once, at the start
  assert (main.index('  cloudlog.warning("loading model")') < main.index("SmallFirst.from_params(") <
          main.index("  if CHESTNUT:\n    big_model = None") < main.index("  config_realtime_process(7, 54)"))
  selfdrived = (OP / "kovapilot/addon/selfdrived.py").read_text(encoding="utf-8")
  assert selfdrived.count("small_model_first_running(") == 1 and KEY not in selfdrived
  init = selfdrived[selfdrived.index("  def _kova_init(self) -> None:"):selfdrived.index("  def _kova_small_first_loading(")]
  assert "self.small_first_on = small_model_first_running(self.params)" in init  # not in the 100 Hz step
  source = (OP / "kovapilot/models/small_first.py").read_text(encoding="utf-8")
  assert source.count("small_model_first_running(") == 2  # its def and from_params only
  assert "bool(chestnut) and small_model_first_running(params)" in source
