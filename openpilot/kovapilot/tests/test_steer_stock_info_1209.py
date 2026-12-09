"""KOVA kova_labinfo_1209 (janpoo 12/09 09:17:23 '콤마가 조향중일때는 항상 많은 정보를 최대한 받을 수 있어야해', 10:05:37 '맞아 실험실
기능으로 별도의 브랜치어서 작업'): the labs setting labs.steer_stock_info (keep the stock camera info while openpilot steers, default
off): the definition (labs group, under the labs switch, condition steerStockInfo, off value row), labs off = off on the car, the car
condition (the janpoo car IONIQ 9 with openpilot longitudinal yes, stock longitudinal and the Sorento no) and the panda flag from the
next start (other flags untouched). New tests only.
KOVA kova_labinfo_1209: 조향 중 순정 정보 늘 켬 새 시험(설정 정의·실험실 밑·조건·끔 값 줄·실험실 끔 = 끔·지원 차·다음 시동 비트). 옛 시험은 한 줄씩만."""
from copy import deepcopy
from pathlib import Path

from opendbc.car import gen_empty_fingerprint
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.tests import test_hyundai  # the module, not its classes (pytest would collect them here)
from opendbc.car.hyundai.values import CAR, HyundaiFlags
from opendbc.car.structs import car
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from openpilot.kovapilot.config import setting_conditions as sc
from openpilot.kovapilot.config.kova_params import KOVA_PARAMS_KEY, KovaParamsStore, load_bundled_catalog
from openpilot.kovapilot.vehicle.steer_stock_info import (STEER_STOCK_INFO_KEY, apply_steer_stock_info, read_steer_stock_info,
                                                          read_steer_stock_info_effective, steer_stock_info_available,
                                                          steer_stock_info_enabled)

REPO = Path(__file__).parents[3]
FLAG = ALTERNATIVE_EXPERIENCE.STEER_STOCK_INFO
LONG = int(HyundaiFlags.CANFD | HyundaiFlags.CANFD_CAMERA_SCC | HyundaiFlags.CANFD_ANGLE_STEERING | HyundaiFlags.EV |
           HyundaiFlags.CANFD_LONGITUDINAL_CANDIDATE)
CATALOG = load_bundled_catalog()
BY_KEY = {s["key"]: s for s in CATALOG["settings"]}


def _cp(**kwargs):
  values = {"brand": "hyundai", "flags": LONG, "openpilotLongitudinalControl": True,
            "safetyConfigs": [{"safetyModel": "hyundaiCanfd", "safetyParam": 1}]}
  values.update(kwargs)
  return car.CarParams.new_message(**values)


def _ioniq9_cp(long=True):
  fingerprint = test_hyundai.TestHyundaiFingerprint._ioniq9_fingerprint()
  return CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, fingerprint, test_hyundai.TestHyundaiFingerprint._ioniq9_fw(), long, False, False)


def _sorento_cp():
  return CarInterface.get_params(CAR.KIA_SORENTO, gen_empty_fingerprint(), [], True, False, False)


class _Backend:
  """Params with the saved KovaParams only (test_settings_structure.py Backend form)."""

  def __init__(self, values=None, broken=False):
    self.value = None if values is None else {"schemaVersion": 1, "revision": 1, "values": dict(values)}
    self.broken = broken

  def get(self, key, *args, **kwargs):
    if self.broken:
      return {"schemaVersion": 999}
    assert key == KOVA_PARAMS_KEY
    return deepcopy(self.value)

  def put(self, key, value, block=False):
    self.value = deepcopy(value)


def _store(values=None, broken=False):
  return KovaParamsStore(_Backend(values, broken))


# ---- the setting ----------------------------------------------------------------------------------------------------
def test_definition_under_the_labs_switch():
  setting = BY_KEY[STEER_STOCK_INFO_KEY]
  assert (setting["groupId"], setting["order"], setting["options"], setting["defaultValue"], setting["offValue"],
          setting["errorValue"]) == ("labs", 102, [0, 1], 0, 0, 0)
  assert setting["statusTitle"] == {"ko": "순정 정보 늘 켬", "en": "Stock info kept on"}
  assert setting["title"] == {"ko": "조향 중 순정 정보 늘 켬", "en": "Keep stock camera info while steering"}
  assert setting["readers"] == ["openpilot.kovapilot.vehicle.steer_stock_info"]
  assert (setting["applyPolicy"], setting["risk"], setting["control"]) == ("restart", "control", "switch")
  deps = setting["dependencies"]
  assert (deps[0]["setting"], deps[0]["equals"]) == ("labs.enabled", 1) and sc.parent_of(setting) == "labs.enabled"
  assert [d.get("condition") for d in deps[1:]] == ["steerStockInfo"]
  assert "steerStockInfo" in {c["id"] for c in CATALOG["conditions"]}
  ko = setting["description"]["ko"]
  for words in ("콤마가 조향하는 동안", "0x4B9", "판다가 넘기지 않아", "순정 HDA", "주변 차·차선·차로", "콤마가 조향하지 않을 때는 지금처럼",
                "다음 시동부터", "판다 펌웨어가 다시 깔립니다", "시험 중 기능"):
    assert words in ko, words
  labs = sorted((s for s in CATALOG["settings"] if s["groupId"] == "labs"), key=lambda s: s["order"])
  assert [s["key"] for s in labs] == ["labs.enabled", "cruise.accelerator_sync_stock_shadow", STEER_STOCK_INFO_KEY]


def test_off_value_row_is_off():
  from openpilot.kovapilot.gateway import runtime_states
  setting = BY_KEY[STEER_STOCK_INFO_KEY]
  row = {**setting, "availability": "available", "applyStatus": "available", "applyState": "applied",
         "dependencies": [{**d, "state": "met"} for d in setting["dependencies"]]}
  assert runtime_states.row_state({**row, "value": 0, "appliedValue": 0}) == "off"
  assert runtime_states.row_state({**row, "value": 1, "appliedValue": 1}) == "active"
  rows = [{**row, "value": 0}]
  runtime_states.add_runtime_states(rows)
  assert rows[0]["runtimeStates"] == [{"title": setting["statusTitle"], "state": "off"}]


def test_labs_off_hides_it_and_runs_off():
  values = {s["key"]: s["defaultValue"] for s in CATALOG["settings"]}
  met = dict.fromkeys({c["id"] for c in CATALOG["conditions"]} | {sc.LONGITUDINAL}, sc.MET)
  for labs, saved, visibility, effective in ((0, 1, sc.CONDITION_HIDDEN, 0), (0, 0, sc.CONDITION_HIDDEN, 0),
                                              (1, 1, sc.SHOWN, 1), (1, 0, sc.SHOWN, 0)):
    trial = {**values, "labs.enabled": labs, STEER_STOCK_INFO_KEY: saved}
    item = sc.evaluate(CATALOG["settings"], trial, met, CATALOG["conditions"])[STEER_STOCK_INFO_KEY]
    assert item["visibility"] == visibility, (labs, saved)
    assert sc.effective_values(CATALOG, trial, met)[STEER_STOCK_INFO_KEY] == effective, (labs, saved)
  # the car condition unsupported: not supported on this car, off
  trial = {**values, "labs.enabled": 1, STEER_STOCK_INFO_KEY: 1}
  item = sc.evaluate(CATALOG["settings"], trial, {**met, "steerStockInfo": sc.UNSUPPORTED}, CATALOG["conditions"])[STEER_STOCK_INFO_KEY]
  assert item["visibility"] == sc.UNSUPPORTED and "이 차는 지원 안 함" in item["guide"]["ko"]
  assert sc.effective_values(CATALOG, trial, {**met, "steerStockInfo": sc.UNSUPPORTED})[STEER_STOCK_INFO_KEY] == 0


def test_car_reads_it_under_the_labs_switch():
  for labs, saved, expected in ((0, 0, False), (0, 1, False), (1, 0, False), (1, 1, True)):
    store = _store({"labs.enabled": labs, STEER_STOCK_INFO_KEY: saved})
    assert read_steer_stock_info_effective(store) == expected, (labs, saved)
    assert read_steer_stock_info(store) == bool(saved)
  assert not read_steer_stock_info_effective(_store())  # nothing saved: the defaults (off)
  assert not read_steer_stock_info_effective(_store(broken=True)) and not read_steer_stock_info(_store(broken=True))


# ---- the car condition ---------------------------------------------------------------------------------------------
def test_condition_janpoo_car_with_openpilot_longitudinal_yes_sorento_no():
  ioniq9 = _ioniq9_cp()
  assert ioniq9.openpilotLongitudinalControl and ioniq9.flags & HyundaiFlags.CANFD_ANGLE_STEERING
  states = sc.condition_states(sc.car_facts(ioniq9), release_branch=False, longitudinal_saved=True, disengage_on_accelerator=False)
  assert states["steerStockInfo"] == sc.MET
  for cp in (_sorento_cp(), _ioniq9_cp(long=False)):
    states = sc.condition_states(sc.car_facts(cp), release_branch=False, longitudinal_saved=False, disengage_on_accelerator=False)
    assert states["steerStockInfo"] == sc.UNSUPPORTED, (cp.carFingerprint, cp.openpilotLongitudinalControl)
  assert sc.condition_states(None, release_branch=False, longitudinal_saved=False,
                             disengage_on_accelerator=False)["steerStockInfo"] == sc.UNKNOWN


def test_condition_is_the_car_of_the_wake_up_and_0x4a3_copy():
  from opendbc.car.hyundai.stock_hda_road import stock_hda_road_supported
  from opendbc.car.hyundai.stock_hda_sync import stock_hda_sync_supported
  from openpilot.kovapilot.vehicle.stock_hda_road import stock_hda_road_available
  for cp in (_cp(), _cp(openpilotLongitudinalControl=False), _cp(flags=LONG | int(HyundaiFlags.CANFD_LKA_STEER_MSG)),
             _cp(flags=LONG & ~int(HyundaiFlags.CANFD_ANGLE_STEERING)), _cp(brand="toyota"), _cp(passive=True),
             _ioniq9_cp(), _ioniq9_cp(long=False), _sorento_cp()):
    assert steer_stock_info_available(cp) == stock_hda_road_available(cp) == \
      (stock_hda_sync_supported(cp) and stock_hda_road_supported(cp) and not cp.passive)


# ---- the flag ------------------------------------------------------------------------------------------------------
def test_setting_to_flag_next_start():
  for cp, expected in ((_cp(), True), (_cp(openpilotLongitudinalControl=False), False),
                       (_cp(flags=LONG & ~int(HyundaiFlags.CANFD_ANGLE_STEERING)), False), (_cp(brand="toyota"), False),
                       (_cp(passive=True), False), (_ioniq9_cp(), True), (_ioniq9_cp(long=False), False), (_sorento_cp(), False)):
    assert steer_stock_info_available(cp) == expected
    assert apply_steer_stock_info(cp, True) == expected
    assert bool(cp.alternativeExperience & FLAG) == expected and steer_stock_info_enabled(cp) == expected
    assert not apply_steer_stock_info(cp, False)
    assert not cp.alternativeExperience & FLAG and not steer_stock_info_enabled(cp)
  others = (ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL | ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC | ALTERNATIVE_EXPERIENCE.STOCK_HDA_ROAD |
            ALTERNATIVE_EXPERIENCE.STOCK_LFA_GREEN | ALTERNATIVE_EXPERIENCE.STOCK_HANDS_OFF_CLEAR |
            ALTERNATIVE_EXPERIENCE.STOCK_AUTO_CRUISE | ALTERNATIVE_EXPERIENCE.LANE_DEPARTURE_HAPTIC | ALTERNATIVE_EXPERIENCE.PEDAL_RESUME)
  cp = _cp(alternativeExperience=others)
  assert apply_steer_stock_info(cp, True) and cp.alternativeExperience == others | FLAG
  assert not apply_steer_stock_info(cp, False) and cp.alternativeExperience == others


def test_flag_bit_is_free_and_fits_int16():
  used = [v for k, v in vars(ALTERNATIVE_EXPERIENCE).items() if k.isupper() and k not in ("STEER_STOCK_INFO", "DEFAULT")]
  assert FLAG == 64 and all(not (FLAG & v) for v in used)
  assert sum(used) + FLAG < 2 ** 15  # CarParams.alternativeExperience is Int16
  header = REPO / "opendbc_repo/opendbc/safety/declarations.h"
  if header.exists() and "ALT_EXP" in header.read_text():  # the submodule checkout (empty in some test copies)
    assert "#define ALT_EXP_STEER_STOCK_INFO 64U" in header.read_text()


def test_card_applies_it_once_per_session_under_labs():
  card = (REPO / "openpilot/selfdrive/car/card.py").read_text()
  ldw = card.index("apply_lane_departure_haptic(self.CP, read_lane_departure_haptic(")
  info = card.index("apply_steer_stock_info(self.CP, read_steer_stock_info_effective(KovaParamsStore(ParamsKovaParamsBackend(self.params))))")
  assert ldw < info < card.index("apply_auto_blinker(self.CP")
  assert card.count("apply_steer_stock_info(") == 1


def test_gateway_session_key():
  from openpilot.kovapilot.gateway import apply_states
  assert STEER_STOCK_INFO_KEY in apply_states.SESSION_KEYS
  for alt, expected in ((FLAG, True), (0, False)):
    flags = apply_states._session_flags(_cp(alternativeExperience=alt))
    assert flags.takes[STEER_STOCK_INFO_KEY] and flags.flag[STEER_STOCK_INFO_KEY] == expected
  assert not apply_states._session_flags(_cp(openpilotLongitudinalControl=False)).takes[STEER_STOCK_INFO_KEY]


def test_docs_have_the_setting():
  text = (REPO / "docs/kovapilot/KOVA_PARAMS.md").read_text(encoding="utf-8")
  assert "`labs.steer_stock_info`" in text and "`steerStockInfo`" in text and "ALT_EXP_STEER_STOCK_INFO" in text
