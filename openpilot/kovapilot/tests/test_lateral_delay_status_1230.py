"""KOVA kova_lagd_status_1230 (janpoo 12/30 10:45:55 글 1587647895572578335 '4. A', 14:43:30 글 1587707686563217481 'A 해'): the
KovaLink status row of the steering delay (steering.lateral_delay) is not 'off' when Automatic (0). The definition's statusOffValue
"none" is the status row's own off value (runtime_states.is_on); the car still uses offValue 0 (setting_conditions). No app change.
1 the definition: statusOffValue "none", offValue = defaultValue = 0 (the car's off value as it was)
2 a torque steering car, the condition met, applied: 0 and 45 -> active
3 for the next start (pendingRestart, 45 saved, 0 applied) -> waiting
4 an angle steering car (torqueSteering unsupported): 0 and 45 -> unsupported
5 the condition not known (neither met nor unsupported): 0 and 45 -> waiting
6 a copy of the definition without statusOffValue: 0 -> off (a setting without the field as before)
7 the check: statusOffValue 7 (not an option) raises, "none" passes
8 the car as before: the setting_conditions path - an angle steering car with 45 saved runs 0, a torque steering car 45
9 KovaLink GET /v1/kova-params, a torque steering CarParams, 0 saved: the row is [{"title": statusTitle, "state": "active"}]
KOVA kova_lagd_status_1230: 조향 늦음 상태 줄 — 자동(0)도 켬(statusOffValue "none", 상태 줄만) · 차가 쓰는 끔 값 offValue 0 그대로 · 앱 손 0.
"""
from copy import deepcopy

import pytest

from opendbc.car.hyundai.interface import CarInterface as HyundaiInterface
from opendbc.car.structs import car
import openpilot.cereal.messaging as messaging
from openpilot.kovapilot.config import setting_conditions as sc
from openpilot.kovapilot.config.kova_params import OFF_NONE, KovaParamsValidationError, bundled_setting, load_bundled_catalog, validate_catalog
from openpilot.kovapilot.gateway import runtime_states
from openpilot.kovapilot.lateral.lateral_delay import LATERAL_DELAY_KEY
from openpilot.kovapilot.tests.test_gateway_apply_states import car_params
from openpilot.kovapilot.tests.test_gateway_runtime_states import document

SORENTO_RAW = HyundaiInterface.get_non_essential_params("KIA_SORENTO").to_bytes()  # a torque steering car (test_lateral_delay_1219)
ANGLE_RAW = car_params(long=True)  # an angle steering car (test_lateral_delay_1219)
VALUES = (0, 45)  # Automatic and a fixed 0.45 s


def _row(setting, value, applied=None, *, state=sc.MET, apply_state="applied"):
  """The setting's row as the gateway document has it (availability, applyStatus, applyState, the dependency states)."""
  return {**setting, "availability": "available", "applyStatus": "available", "applyState": apply_state, "value": value,
          "appliedValue": value if applied is None else applied,
          "dependencies": [{**d, "state": state} for d in setting["dependencies"]]}


def _cp(raw):
  return messaging.log_from_bytes(raw, car.CarParams)  # as lagd reads it


def test_1_the_definition_keeps_the_car_off_value():
  setting = bundled_setting(LATERAL_DELAY_KEY)
  assert setting["statusOffValue"] == OFF_NONE == "none"
  assert setting["offValue"] == setting["defaultValue"] == 0


def test_2_a_torque_car_met_and_applied_is_active_for_automatic_and_a_fixed_value():
  setting = bundled_setting(LATERAL_DELAY_KEY)
  for value in VALUES:
    assert runtime_states.row_state(_row(setting, value)) == "active", value


def test_3_for_the_next_start_is_waiting():
  assert runtime_states.row_state(_row(bundled_setting(LATERAL_DELAY_KEY), 45, 0, apply_state="pendingRestart")) == "waiting"


def test_4_an_angle_steering_car_is_unsupported():
  setting = bundled_setting(LATERAL_DELAY_KEY)
  for value in VALUES:
    assert runtime_states.row_state(_row(setting, value, state=sc.UNSUPPORTED)) == "unsupported", value


def test_5_the_condition_not_known_is_waiting():
  setting = bundled_setting(LATERAL_DELAY_KEY)
  for value in VALUES:
    assert runtime_states.row_state(_row(setting, value, state=sc.UNKNOWN)) == "waiting", value


def test_6_without_the_field_the_off_value_is_off_as_before():
  setting = deepcopy(bundled_setting(LATERAL_DELAY_KEY))
  setting.pop("statusOffValue", None)
  assert runtime_states.row_state(_row(setting, 0)) == "off"
  assert runtime_states.row_state(_row(setting, 45)) == "active"


def test_7_the_check_takes_none_or_an_option():
  catalog = load_bundled_catalog()
  validate_catalog(catalog)  # "none"
  bad = deepcopy(catalog)
  next(s for s in bad["settings"] if s["key"] == LATERAL_DELAY_KEY)["statusOffValue"] = 7
  with pytest.raises(KovaParamsValidationError, match="invalid value for steering"):
    validate_catalog(bad)


def test_8_the_car_runs_by_the_off_value_as_before():
  setting = bundled_setting(LATERAL_DELAY_KEY)
  assert sc.car_effective(setting, {LATERAL_DELAY_KEY: 45}, _cp(ANGLE_RAW)) == 0
  assert sc.car_effective(setting, {LATERAL_DELAY_KEY: 45}, _cp(SORENTO_RAW)) == 45


def test_9_kovalink_shows_automatic_on_a_torque_car_as_active():
  item = document(raw=SORENTO_RAW, values={LATERAL_DELAY_KEY: 0})[LATERAL_DELAY_KEY]
  assert item["value"] == 0 and item["offValue"] == 0 and item["statusOffValue"] == OFF_NONE
  assert item["runtimeStates"] == [{"title": bundled_setting(LATERAL_DELAY_KEY)["statusTitle"], "state": "active"}]
