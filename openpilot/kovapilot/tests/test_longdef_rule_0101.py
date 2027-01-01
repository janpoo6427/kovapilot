"""KOVA kova_longdef1b_0101 (janpoo 2027-01-01 16:03:44 message 1588452651727855728 '은퇴 목록을 따로둬? 그렇게 하지 말고 아예 대체하는걸
원한건데?', 16:11:43 message 1588454663777296435 '관리 포인트를 여러군데 두고 싶지 않아'): no list of retired settings - one rule in
KovaParamsStore: a stored name the catalog does not have (the two switches kova_longdef1_0101 took out, the twelve names of the old retired
list, any other) is left out when read - KovaParams reads - and the next boot (initialize_storage) writes the values again without it, the
revision as it was; a renamed key's value still moves (RENAMED_KEYS). A stored state that is really broken (the revision, the schema, the
values) is still not read and not written. The settings import skips a name out of the catalog as an unknown setting.
BASE: what the code of ea2745a02 (the old retired list) gave for the same stored states, taken by running that code (kova_longdef1b_0101
s/gen_table.py -> out/table_ea.json), not written by hand; the only difference is the two switches kova_longdef1_0101 took out of the
catalog (BASE has them at their defaults).
KOVA: 은퇴 목록 없음 — 카탈로그에 없는 저장 이름은 읽을 때 버리고(KovaParams 읽힘) 다음 부팅에 지움(revision 그대로) · 이름 바뀐 키 값 옮기기 그대로 ·
정말 망가진 저장값은 안 읽고 안 씀 · 가져오기는 모르는 설정 · BASE = 바탕 코드를 돌려 뽑은 표(손으로 안 씀)."""
from copy import deepcopy

import pytest

from openpilot.kovapilot.config.kova_params import (KOVA_PARAMS_KEY, RENAMED_KEYS, KovaParamsStore, KovaParamsValidationError,
                                                   kova_params_settings, load_bundled_catalog)
from tools.kovapilot import kova_params_import as imp

KEYS = ("cruise.lead_go_one", "cruise.car_stop_form")
# the names of the old retired list (kova_params.py RETIRED_KEYS before kova_longdef1b_0101, the renamed keys apart). KOVA: 옛 은퇴 목록 12 이름
OLD_RETIRED = ("cruise.lead_restart_response", "steering.trailer_mode", "engagement.auto_engage", "navigation.road_speed_limit_profile",
               "steering.stock_hda_sync", "steering.stock_hda_road_override", "steering.stock_lfa_green", "steering.lane_camera_nav_edge",
               "steering.driver_blinker_adrv_hold", "engagement.cluster_white_box_icon", "engagement.cluster_gray_box_icon",
               "labs.small_model_first")


class Mem:
  """a KovaParams backend in memory (test_kova_params.MemoryBackend 꼴) - counts the writes. KOVA: 메모리 저장소(쓴 수 셈)"""
  def __init__(self, value=None):
    self.value, self.puts = deepcopy(value), 0

  def get(self, key):
    return deepcopy(self.value) if key == KOVA_PARAMS_KEY else None

  def put(self, key, value, block=False):
    assert key == KOVA_PARAMS_KEY
    self.value, self.puts = deepcopy(value), self.puts + 1


def stored(extra, revision=3):
  """every stored setting at its default (as a boot writes them) plus `extra`. KOVA: 모든 설정 기본값 + 더한 이름"""
  catalog = load_bundled_catalog()
  values = {s["key"]: s["defaultValue"] for s in kova_params_settings(catalog)}
  return {"schemaVersion": catalog["schemaVersion"], "revision": revision, "values": {**values, **extra}}


def dropped(key, value=1) -> bool:
  """a stored value of `key` (a name the catalog does not have): KovaParams reads without it and nothing is written; the next boot writes
  the values again without it, the revision as it was. KOVA: 읽힘·안 씀 → 다음 부팅에 지움(revision 그대로)"""
  backend = Mem(stored({key: value}))
  store = KovaParamsStore(backend)
  values = store.values()
  read = key not in values and backend.puts == 0
  store.initialize_storage()
  return read and key not in backend.value["values"] and backend.value["revision"] == 3 and backend.puts == 1


@pytest.mark.parametrize("key,value", [(k, v) for k in KEYS for v in (0, 1)] + [(k, 1) for k in OLD_RETIRED] + [("no.such.setting", True)])
def test_a_stored_name_out_of_the_catalog_is_read_past_and_dropped(key, value):
  assert dropped(key, value)


def test_all_at_once_keeps_every_other_value():
  extra = {**dict.fromkeys(KEYS, 1), **dict.fromkeys(OLD_RETIRED, 1), "no.such.setting": 7}
  base = stored({})
  backend = Mem(stored(extra))
  assert KovaParamsStore(backend).values() == KovaParamsStore(Mem(base)).values()
  KovaParamsStore(backend).initialize_storage()
  assert backend.value == base


@pytest.mark.parametrize("old,new_value", [("steering.auto_lane_change", 2), ("navigation.auto_blinker", 1),
                                           ("navigation.road_speed_limit_sync", 1)])
def test_a_renamed_key_still_moves(old, new_value):
  new, mapping = RENAMED_KEYS[old]
  state = stored({old: [k for k, v in mapping.items() if v == new_value][0]})
  del state["values"][new]
  backend = Mem(state)
  assert KovaParamsStore(backend).values()[new] == new_value
  KovaParamsStore(backend).initialize_storage()
  assert backend.value["values"][new] == new_value and old not in backend.value["values"] and backend.value["revision"] == 3


# really broken stored states (the checks the code had before the rule): not read, not written. KOVA: 정말 망가진 저장값 — 안 읽고 안 씀
BROKEN = {
  "revision_minus_1": {"schemaVersion": 1, "revision": -1, "values": {"steering.always_on": 1}},
  "revision_text": {"schemaVersion": 1, "revision": "3", "values": {"steering.always_on": 1}},
  "no_revision": {"schemaVersion": 1, "values": {"steering.always_on": 1}},
  "another_schema": {"schemaVersion": 99, "revision": 3, "values": {"steering.always_on": 1}},
  "values_a_list": {"schemaVersion": 1, "revision": 3, "values": ["steering.always_on"]},
  "no_values": {"schemaVersion": 1, "revision": 3},
  "revision_minus_1_with_old_names": {"schemaVersion": 1, "revision": -1,
                                      "values": {**dict.fromkeys(OLD_RETIRED, 1), **dict.fromkeys(KEYS, 1)}},
}


@pytest.mark.parametrize("name", list(BROKEN))
def test_a_really_broken_stored_state_is_not_read_and_not_written(name):
  backend = Mem(BROKEN[name])
  with pytest.raises(KovaParamsValidationError):
    KovaParamsStore(backend).values()
  with pytest.raises(KovaParamsValidationError):
    KovaParamsStore(backend).initialize_storage()
  assert backend.puts == 0 and backend.value == BROKEN[name]


# KOVA kova_longdef1b_0101: 바탕(ea2745a02 — 옛 은퇴 목록) 코드를 돌려 뽑은 표 = s/gen_table.py 가 쓴 out/table_ea.json 그대로(손으로 안 씀)
# table_ea.json md5 cf6cb63b984d7d171e18d547f8eb9234 · kova_params.py md5 73a011d15a8273b2800fa3f21b5ad0d3
# kova_params.json md5 71868fd6e4cec1be1a41a9b3896b5d5b
BASE = {'bad_revision_minus': {'boot_error': ['KovaParamsValidationError', 'stored KovaParams has an invalid revision or value set'],
                        'input': {'revision': -1, 'schemaVersion': 1, 'values': {'steering.always_on': 1}},
                        'puts': 0,
                        'puts_after_read': 0,
                        'read_error': ['KovaParamsValidationError', 'stored KovaParams has an invalid revision or value set'],
                        'stored': {'revision': -1, 'schemaVersion': 1, 'values': {'steering.always_on': 1}}},
 'bad_revision_text': {'boot_error': ['KovaParamsValidationError', 'stored KovaParams has an invalid revision or value set'],
                       'input': {'revision': '3', 'schemaVersion': 1, 'values': {'steering.always_on': 1}},
                       'puts': 0,
                       'puts_after_read': 0,
                       'read_error': ['KovaParamsValidationError', 'stored KovaParams has an invalid revision or value set'],
                       'stored': {'revision': '3', 'schemaVersion': 1, 'values': {'steering.always_on': 1}}},
 'bad_schema': {'boot_error': ['KovaParamsValidationError', 'stored KovaParams has an unsupported schemaVersion'],
                'input': {'revision': 3, 'schemaVersion': 99, 'values': {'steering.always_on': 1}},
                'puts': 0,
                'puts_after_read': 0,
                'read_error': ['KovaParamsValidationError', 'stored KovaParams has an unsupported schemaVersion'],
                'stored': {'revision': 3, 'schemaVersion': 99, 'values': {'steering.always_on': 1}}},
 'bad_values_list': {'boot_error': ['KovaParamsValidationError', 'stored KovaParams has an invalid revision or value set'],
                     'input': {'revision': 3, 'schemaVersion': 1, 'values': ['steering.always_on']},
                     'puts': 0,
                     'puts_after_read': 0,
                     'read_error': ['KovaParamsValidationError', 'stored KovaParams has an invalid revision or value set'],
                     'stored': {'revision': 3, 'schemaVersion': 1, 'values': ['steering.always_on']}},
 'old_names': {'input': {'revision': 7,
                         'schemaVersion': 1,
                         'values': {'cruise.lead_restart_response': 1,
                                    'engagement.auto_engage': 1,
                                    'engagement.cluster_gray_box_icon': 1,
                                    'engagement.cluster_white_box_icon': 1,
                                    'labs.small_model_first': 1,
                                    'navigation.auto_blinker': 1,
                                    'navigation.road_speed_limit_profile': 1,
                                    'navigation.road_speed_limit_sync': 2,
                                    'steering.always_on': 0,
                                    'steering.auto_lane_change': 1,
                                    'steering.driver_blinker_adrv_hold': 1,
                                    'steering.lane_camera_nav_edge': 1,
                                    'steering.stock_hda_road_override': 1,
                                    'steering.stock_hda_sync': 1,
                                    'steering.stock_lfa_green': 1,
                                    'steering.trailer_mode': 1}},
               'puts': 1,
               'puts_after_read': 0,
               'read': {'cruise.accelerator_sync': 0,
                        'cruise.accelerator_sync_stock_shadow': 0,
                        'cruise.car_stop_form': 0,
                        'cruise.curve_slowdown': 0,
                        'cruise.front_green_go': 1,
                        'cruise.lane_change_speed': 1,
                        'cruise.lead_go_one': 1,
                        'cruise.nav_turn_slowdown': 0,
                        'display.clock_timezone': 0,
                        'display.onroad_brightness_fixed': 100,
                        'display.onroad_brightness_mode': 0,
                        'display.onroad_screen_mode': 0,
                        'engagement.auto_cruise': 0,
                        'engagement.auto_cruise_min_speed_lead': 0,
                        'engagement.auto_cruise_no_lead_speed': 25,
                        'engagement.hill_rollback_hold': 0,
                        'engagement.lane_departure_haptic': 0,
                        'labs.enabled': 0,
                        'navigation.mobile_camera_slowdown': 0,
                        'navigation.road_speed_limit_lower': 1,
                        'navigation.speed_bump_profile': 0,
                        'navigation.speed_camera_profile': 0,
                        'power.auto_power_off_minutes': 1440,
                        'steering.always_on': 0,
                        'steering.always_on_min_speed': 0,
                        'steering.auto_blinker': 1,
                        'steering.lane_centering': 0,
                        'steering.lane_centering_low': 1,
                        'steering.lane_change_mode': 2,
                        'steering.lane_change_one_touch_hold': 0,
                        'steering.lane_change_one_touch_tap_off': 0,
                        'steering.lane_turn_desire': 0,
                        'steering.lateral_delay': 0,
                        'steering.low_speed_curvature': 0,
                        'steering.low_speed_gain': 100,
                        'steering.stock_hands_off_clear': 1,
                        'steering.torque_limit': 255},
               'stored': {'revision': 7,
                          'schemaVersion': 1,
                          'values': {'cruise.accelerator_sync': 0,
                                     'cruise.accelerator_sync_stock_shadow': 0,
                                     'cruise.car_stop_form': 0,
                                     'cruise.curve_slowdown': 0,
                                     'cruise.front_green_go': 1,
                                     'cruise.lane_change_speed': 1,
                                     'cruise.lead_go_one': 1,
                                     'cruise.nav_turn_slowdown': 0,
                                     'display.clock_timezone': 0,
                                     'display.onroad_brightness_fixed': 100,
                                     'display.onroad_brightness_mode': 0,
                                     'display.onroad_screen_mode': 0,
                                     'engagement.auto_cruise': 0,
                                     'engagement.auto_cruise_min_speed_lead': 0,
                                     'engagement.auto_cruise_no_lead_speed': 25,
                                     'engagement.hill_rollback_hold': 0,
                                     'engagement.lane_departure_haptic': 0,
                                     'labs.enabled': 0,
                                     'navigation.mobile_camera_slowdown': 0,
                                     'navigation.road_speed_limit_lower': 1,
                                     'navigation.speed_bump_profile': 0,
                                     'navigation.speed_camera_profile': 0,
                                     'power.auto_power_off_minutes': 1440,
                                     'steering.always_on': 0,
                                     'steering.always_on_min_speed': 0,
                                     'steering.auto_blinker': 1,
                                     'steering.lane_centering': 0,
                                     'steering.lane_centering_low': 1,
                                     'steering.lane_change_mode': 2,
                                     'steering.lane_change_one_touch_hold': 0,
                                     'steering.lane_change_one_touch_tap_off': 0,
                                     'steering.lane_turn_desire': 0,
                                     'steering.lateral_delay': 0,
                                     'steering.low_speed_curvature': 0,
                                     'steering.low_speed_gain': 100,
                                     'steering.stock_hands_off_clear': 1,
                                     'steering.torque_limit': 255}}},
 'old_names_bad_revision': {'boot_error': ['KovaParamsValidationError', 'stored KovaParams has an invalid revision or value set'],
                            'input': {'revision': -1,
                                      'schemaVersion': 1,
                                      'values': {'cruise.lead_restart_response': 1,
                                                 'engagement.auto_engage': 1,
                                                 'engagement.cluster_gray_box_icon': 1,
                                                 'engagement.cluster_white_box_icon': 1,
                                                 'labs.small_model_first': 1,
                                                 'navigation.auto_blinker': 1,
                                                 'navigation.road_speed_limit_profile': 1,
                                                 'navigation.road_speed_limit_sync': 2,
                                                 'steering.always_on': 0,
                                                 'steering.auto_lane_change': 1,
                                                 'steering.driver_blinker_adrv_hold': 1,
                                                 'steering.lane_camera_nav_edge': 1,
                                                 'steering.stock_hda_road_override': 1,
                                                 'steering.stock_hda_sync': 1,
                                                 'steering.stock_lfa_green': 1,
                                                 'steering.trailer_mode': 1}},
                            'puts': 0,
                            'puts_after_read': 0,
                            'read_error': ['KovaParamsValidationError', 'stored KovaParams has an invalid revision or value set'],
                            'stored': {'revision': -1,
                                       'schemaVersion': 1,
                                       'values': {'cruise.lead_restart_response': 1,
                                                  'engagement.auto_engage': 1,
                                                  'engagement.cluster_gray_box_icon': 1,
                                                  'engagement.cluster_white_box_icon': 1,
                                                  'labs.small_model_first': 1,
                                                  'navigation.auto_blinker': 1,
                                                  'navigation.road_speed_limit_profile': 1,
                                                  'navigation.road_speed_limit_sync': 2,
                                                  'steering.always_on': 0,
                                                  'steering.auto_lane_change': 1,
                                                  'steering.driver_blinker_adrv_hold': 1,
                                                  'steering.lane_camera_nav_edge': 1,
                                                  'steering.stock_hda_road_override': 1,
                                                  'steering.stock_hda_sync': 1,
                                                  'steering.stock_lfa_green': 1,
                                                  'steering.trailer_mode': 1}}},
 'old_names_zero': {'input': {'revision': 0,
                              'schemaVersion': 1,
                              'values': {'cruise.lead_restart_response': 0,
                                         'engagement.auto_engage': 0,
                                         'engagement.cluster_gray_box_icon': 0,
                                         'engagement.cluster_white_box_icon': 0,
                                         'labs.small_model_first': 0,
                                         'navigation.auto_blinker': 0,
                                         'navigation.road_speed_limit_profile': 0,
                                         'navigation.road_speed_limit_sync': 1,
                                         'steering.auto_lane_change': 0,
                                         'steering.driver_blinker_adrv_hold': 0,
                                         'steering.lane_camera_nav_edge': 0,
                                         'steering.stock_hda_road_override': 0,
                                         'steering.stock_hda_sync': 0,
                                         'steering.stock_lfa_green': 0,
                                         'steering.trailer_mode': 0}},
                    'puts': 1,
                    'puts_after_read': 0,
                    'read': {'cruise.accelerator_sync': 0,
                             'cruise.accelerator_sync_stock_shadow': 0,
                             'cruise.car_stop_form': 0,
                             'cruise.curve_slowdown': 0,
                             'cruise.front_green_go': 1,
                             'cruise.lane_change_speed': 1,
                             'cruise.lead_go_one': 1,
                             'cruise.nav_turn_slowdown': 0,
                             'display.clock_timezone': 0,
                             'display.onroad_brightness_fixed': 100,
                             'display.onroad_brightness_mode': 0,
                             'display.onroad_screen_mode': 0,
                             'engagement.auto_cruise': 0,
                             'engagement.auto_cruise_min_speed_lead': 0,
                             'engagement.auto_cruise_no_lead_speed': 25,
                             'engagement.hill_rollback_hold': 0,
                             'engagement.lane_departure_haptic': 0,
                             'labs.enabled': 0,
                             'navigation.mobile_camera_slowdown': 0,
                             'navigation.road_speed_limit_lower': 0,
                             'navigation.speed_bump_profile': 0,
                             'navigation.speed_camera_profile': 0,
                             'power.auto_power_off_minutes': 1440,
                             'steering.always_on': 0,
                             'steering.always_on_min_speed': 0,
                             'steering.auto_blinker': 0,
                             'steering.lane_centering': 0,
                             'steering.lane_centering_low': 1,
                             'steering.lane_change_mode': 1,
                             'steering.lane_change_one_touch_hold': 0,
                             'steering.lane_change_one_touch_tap_off': 0,
                             'steering.lane_turn_desire': 0,
                             'steering.lateral_delay': 0,
                             'steering.low_speed_curvature': 0,
                             'steering.low_speed_gain': 100,
                             'steering.stock_hands_off_clear': 1,
                             'steering.torque_limit': 255},
                    'stored': {'revision': 0,
                               'schemaVersion': 1,
                               'values': {'cruise.accelerator_sync': 0,
                                          'cruise.accelerator_sync_stock_shadow': 0,
                                          'cruise.car_stop_form': 0,
                                          'cruise.curve_slowdown': 0,
                                          'cruise.front_green_go': 1,
                                          'cruise.lane_change_speed': 1,
                                          'cruise.lead_go_one': 1,
                                          'cruise.nav_turn_slowdown': 0,
                                          'display.clock_timezone': 0,
                                          'display.onroad_brightness_fixed': 100,
                                          'display.onroad_brightness_mode': 0,
                                          'display.onroad_screen_mode': 0,
                                          'engagement.auto_cruise': 0,
                                          'engagement.auto_cruise_min_speed_lead': 0,
                                          'engagement.auto_cruise_no_lead_speed': 25,
                                          'engagement.hill_rollback_hold': 0,
                                          'engagement.lane_departure_haptic': 0,
                                          'labs.enabled': 0,
                                          'navigation.mobile_camera_slowdown': 0,
                                          'navigation.road_speed_limit_lower': 0,
                                          'navigation.speed_bump_profile': 0,
                                          'navigation.speed_camera_profile': 0,
                                          'power.auto_power_off_minutes': 1440,
                                          'steering.always_on': 0,
                                          'steering.always_on_min_speed': 0,
                                          'steering.auto_blinker': 0,
                                          'steering.lane_centering': 0,
                                          'steering.lane_centering_low': 1,
                                          'steering.lane_change_mode': 1,
                                          'steering.lane_change_one_touch_hold': 0,
                                          'steering.lane_change_one_touch_tap_off': 0,
                                          'steering.lane_turn_desire': 0,
                                          'steering.lateral_delay': 0,
                                          'steering.low_speed_curvature': 0,
                                          'steering.low_speed_gain': 100,
                                          'steering.stock_hands_off_clear': 1,
                                          'steering.torque_limit': 255}}}}


@pytest.mark.parametrize("case", sorted(BASE))
def test_old_names_store_as_the_base_code_did(case):
  """the stored states of BASE: the same read values and the same stored result (values, revision, writes) as the code of ea2745a02, the
  two switches kova_longdef1_0101 took out of the catalog apart (BASE has them at their defaults). KOVA: 바탕 코드와 같은 저장 결과(두 키 빼고)"""
  base = BASE[case]
  backend = Mem(base["input"])
  if "read_error" in base:
    with pytest.raises(KovaParamsValidationError, match=base["read_error"][1]):
      KovaParamsStore(backend).values()
  else:
    read = KovaParamsStore(backend).values()
    assert read == {k: v for k, v in base["read"].items() if k not in KEYS} and set(base["read"]) - set(read) == set(KEYS)
  assert backend.puts == base["puts_after_read"] == 0
  if "boot_error" in base:
    with pytest.raises(KovaParamsValidationError, match=base["boot_error"][1]):
      KovaParamsStore(backend).initialize_storage()
    assert backend.value == base["stored"] == base["input"]
  else:
    KovaParamsStore(backend).initialize_storage()
    got = backend.value
    assert {**got, "values": None} == {**base["stored"], "values": None}  # the schema and the revision as the base code stored them
    assert got["values"] == {k: v for k, v in base["stored"]["values"].items() if k not in KEYS}
    assert set(base["stored"]["values"]) - set(got["values"]) == set(KEYS)
  assert backend.puts == base["puts"]


def test_the_settings_import_skips_a_name_out_of_the_catalog_as_unknown():
  names = (*KEYS, *OLD_RETIRED, "no.such.setting")
  data = {"format": "kova-settings", "formatVersion": 1, "schemaVersion": load_bundled_catalog()["schemaVersion"], "values": dict.fromkeys(names, 1)}
  plan = imp.plan_import(KovaParamsStore(Mem(stored({}))), data)
  assert sorted(plan.skipped) == sorted((key, 1, "unknown setting") for key in names) and plan.changes == {}
