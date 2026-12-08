"""KOVA kova_lfagreen3_1208 (janpoo 12/08 13:10, 13:21, 13:22, 13:33, 13:37, 14:27 '해', decisions 1-3 A): the setting
steering.stock_lfa_green (stock LFA green while openpilot steers, the carrot form, default off): its definition, condition,
off value row, the panda flag from the next start and its place in the steering group.
KOVA kova_lfagreen3_1208: 콤마 조향 중 순정 LFA 켜기 설정 새 시험(정의·조건·끔 값 링크 줄·다음 시동 비트·자리 108)."""
import json
from pathlib import Path
from types import SimpleNamespace

from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.car.structs import car
from opendbc.safety import ALTERNATIVE_EXPERIENCE

from openpilot.kovapilot.config import setting_conditions as sc
from openpilot.kovapilot.vehicle.stock_lfa_green import (STOCK_LFA_GREEN_KEY, apply_stock_lfa_green, read_stock_lfa_green,
                                                         stock_lfa_green_available)

REPO = Path(__file__).parents[3]
CATALOG = json.loads((Path(__file__).parents[1] / "config" / "kova_params.json").read_text())
ANGLE = int(HyundaiFlags.CANFD | HyundaiFlags.CANFD_CAMERA_SCC | HyundaiFlags.CANFD_ANGLE_STEERING | HyundaiFlags.EV)
GREEN = ALTERNATIVE_EXPERIENCE.STOCK_LFA_GREEN
# the steering places kova_paramstree_1208 uses (TASK 2: 100, 101, 110, 111, 112, 120, 121) and the three LFA settings (105-107)
PARAMSTREE_STEERING_ORDERS = (100, 101, 105, 106, 107, 110, 111, 112, 120, 121)


def _cp(**kwargs):
  values = {"brand": "hyundai", "flags": ANGLE, "openpilotLongitudinalControl": False,
            "safetyConfigs": [{"safetyModel": "hyundaiCanfd", "safetyParam": 1}]}
  values.update(kwargs)
  return car.CarParams.new_message(**values)


def _setting():
  return next(s for s in CATALOG["settings"] if s["key"] == STOCK_LFA_GREEN_KEY)


def test_definition():
  setting = _setting()
  assert setting["groupId"] == "steering" and setting["order"] == 108
  assert setting["order"] not in PARAMSTREE_STEERING_ORDERS
  assert setting["control"] == "switch" and setting["options"] == [0, 1]
  assert setting["defaultValue"] == 0 and setting["offValue"] == 0 and setting["errorValue"] == 0  # decision 1 A
  assert setting["statusTitle"] == {"ko": "순정 LFA 켜기", "en": "Stock LFA on"}
  assert setting["readers"] == ["openpilot.kovapilot.vehicle.stock_lfa_green"]
  assert setting["applyPolicy"] == "restart" and setting["risk"] == "control"
  assert setting["title"]["ko"] == "콤마 조향 중 순정 LFA 켜기"
  assert setting["dependencies"] == [{"condition": "stockLfaGreenCapable",
                                      "title": {"ko": "콤마 조향 중 순정 LFA 켜기 지원", "en": "Stock LFA on while openpilot steers support"}}]
  ko, en = setting["description"]["ko"], setting["description"]["en"]
  for text in ("계기판 LFA가 초록", "순정 차로 변경 판단", "조향을 쉬는 동안에도 순정 '핸들을 잡으세요' 경고가 뜨지 않습니다",
               "순정 LFA가 곧바로 조향을 이을 수 있습니다", "다음 시동부터"):
    assert text in ko, text
  for text in ("cluster LFA shows green", "also while openpilot rests", "take over the steering at once", "next start"):
    assert text in en, text
  conditions = {c["id"]: c for c in CATALOG["conditions"]}
  assert set(conditions["stockLfaGreenCapable"]) >= {"id", "title", "guide", "unsupportedReason"}


def test_off_value_row_is_off():
  from openpilot.kovapilot.gateway import runtime_states
  setting = _setting()
  row = {**setting, "availability": "available", "applyStatus": "available", "applyState": "applied",
         "dependencies": [{**d, "state": "met"} for d in setting["dependencies"]]}
  assert runtime_states.row_state({**row, "value": 0, "appliedValue": 0}) == "off"
  assert runtime_states.row_state({**row, "value": 1, "appliedValue": 1}) == "active"
  rows = [{**row, "value": 0}]
  runtime_states.add_runtime_states(rows)
  assert rows[0]["runtimeStates"] == [{"title": {"ko": "순정 LFA 켜기", "en": "Stock LFA on"}, "state": "off"}]


def test_condition_and_flag_on_angle_steering_only():
  for cp, expected in (
    (_cp(), True),
    (_cp(openpilotLongitudinalControl=True), True),
    (_cp(flags=ANGLE & ~int(HyundaiFlags.CANFD_ANGLE_STEERING)), False),
    (_cp(flags=ANGLE | int(HyundaiFlags.CANFD_LKA_STEER_MSG)), False),
    (_cp(flags=int(HyundaiFlags.CANFD)), False),
    (_cp(brand="toyota"), False),
    (_cp(dashcamOnly=True), False),
    (_cp(passive=True), False),
  ):
    assert stock_lfa_green_available(cp) == expected
    assert sc.stock_lfa_green_capable(cp) == expected  # the condition takes the same judgement as card
    assert apply_stock_lfa_green(cp, True) == expected
    assert bool(cp.alternativeExperience & GREEN) == expected
    assert not apply_stock_lfa_green(cp, False)
    assert not cp.alternativeExperience & GREEN
  facts = sc.car_facts(_cp())
  assert facts.stock_lfa_green is True


def test_flag_leaves_other_flags():
  others = (ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL | ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC |
            ALTERNATIVE_EXPERIENCE.STOCK_HANDS_OFF_CLEAR | ALTERNATIVE_EXPERIENCE.STOCK_AUTO_CRUISE)
  cp = _cp(alternativeExperience=others)
  assert apply_stock_lfa_green(cp, True)
  assert cp.alternativeExperience == others | GREEN
  assert not apply_stock_lfa_green(cp, False)
  assert cp.alternativeExperience == others


def test_flag_bit_is_free_and_fits_int16():
  used = [v for k, v in vars(ALTERNATIVE_EXPERIENCE).items() if k.isupper() and k != "STOCK_LFA_GREEN"]
  assert GREEN == 256 and GREEN not in used and all(not (GREEN & v) for v in used)
  assert GREEN < 2 ** 15  # CarParams.alternativeExperience is Int16
  header = (REPO / "opendbc_repo/opendbc/safety/declarations.h")
  if header.exists():  # the submodule checkout (empty in some test copies)
    assert "#define ALT_EXP_STOCK_LFA_GREEN 256U" in header.read_text()


def test_read_setting():
  assert read_stock_lfa_green(SimpleNamespace(values=lambda: {STOCK_LFA_GREEN_KEY: 1}))
  assert not read_stock_lfa_green(SimpleNamespace(values=lambda: {STOCK_LFA_GREEN_KEY: 0}))
  assert not read_stock_lfa_green(SimpleNamespace(values=dict))

  def broken():
    raise RuntimeError("params")
  assert not read_stock_lfa_green(SimpleNamespace(values=broken))


def test_card_applies_it_once_per_session_next_start():
  card = (REPO / "openpilot/selfdrive/car/card.py").read_text()
  hands_off = card.index("apply_stock_hands_off_clear(self.CP, read_stock_hands_off_clear(")
  green = card.index("apply_stock_lfa_green(self.CP, read_stock_lfa_green(")
  assert hands_off < green < card.index("apply_auto_blinker(self.CP")
  from openpilot.kovapilot.gateway import apply_states
  assert STOCK_LFA_GREEN_KEY in apply_states.SESSION_KEYS
  flags = apply_states._session_flags(_cp(alternativeExperience=GREEN))
  assert flags.takes[STOCK_LFA_GREEN_KEY] and flags.flag[STOCK_LFA_GREEN_KEY]
  flags = apply_states._session_flags(_cp())
  assert flags.takes[STOCK_LFA_GREEN_KEY] and not flags.flag[STOCK_LFA_GREEN_KEY]


def test_docs_have_the_setting():
  text = (REPO / "docs/kovapilot/KOVA_PARAMS.md").read_text(encoding="utf-8")
  assert "`steering.stock_lfa_green`" in text and "`stockLfaGreenCapable`" in text
