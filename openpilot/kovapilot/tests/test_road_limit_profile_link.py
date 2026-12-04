"""KovaLink shows the road speed limit profile as working only with the road speed limit sync on 'Raise and lower'
(kova_speedfix_1204, janpoo 2026-12-04 09:04: the profile is the deceleration of the sync 2, it slows the car to no road limit
with the sync off or raise only). The catalog gives the profile a setting dependency (navigation.road_speed_limit_sync equals
2): the gateway marks it met or unmet (setting_dependencies.evaluate_dependencies), the runtimeStates row is then 'waiting'
(runtime_states.row_state) and KovaLink shows '<title> · 조건 필요' with '저장됨 · 아래 조건이 맞아야 동작', not '작동 중'.

KOVA: 도로 제한속도 프로필은 동기화 '올리고 내리기'에서만 작동 중으로 보이고, 끔·올리기만이면 조건이 필요하다고 보인다.
"""
from openpilot.kovapilot.config.kova_params import load_bundled_catalog
from openpilot.kovapilot.longitudinal.road_limit_sync import OFF, RAISE_AND_LOWER, RAISE_ONLY
from openpilot.kovapilot.tests.kovalink_text import link_activity, link_badge
from openpilot.kovapilot.tests.test_gateway_apply_states import car_params
from openpilot.kovapilot.tests.test_gateway_runtime_states import document

PROFILE = "navigation.road_speed_limit_profile"
SYNC = "navigation.road_speed_limit_sync"
TITLE = {"ko": "도로 제한 속도 동기화 '올리고 내리기'", "en": "Road speed limit sync 'Raise and lower'"}


def test_the_catalog_profile_needs_the_sync_raise_and_lower():
  settings = {setting["key"]: setting for setting in load_bundled_catalog()["settings"]}
  extra = [d for d in settings[PROFILE]["dependencies"] if "condition" not in d]
  assert extra == [{"setting": SYNC, "equals": RAISE_AND_LOWER, "title": TITLE}]
  # the descriptions say it (ko and en)
  profile, sync = settings[PROFILE]["description"], settings[SYNC]["description"]
  assert "도로 제한 속도 동기화가 '올리고 내리기'일 때" in profile["ko"] and "'끔'이나 '올리기만'이면 도로 제한속도로 줄이지 않고" in profile["ko"]
  assert "With the road speed limit sync on 'Raise and lower'" in profile["en"] and "does not slow down to the road speed limit" in profile["en"]
  assert "끔: 도로 제한 속도를 따르지 않고" in sync["ko"] and "줄이는 세기와 돌아오는 성향은 도로 제한속도 프로필이 정합니다" in sync["ko"]
  assert "Off: does not follow the road speed limit" in sync["en"] and "the road speed limit profile then selects" in sync["en"].lower()


def test_the_profile_is_running_only_with_the_sync_raise_and_lower():
  raw = car_params(long=True)
  for sync in (OFF, RAISE_ONLY, RAISE_AND_LOWER):
    profile = document(raw=raw, values={PROFILE: 2, SYNC: sync})[PROFILE]
    dependency = next(d for d in profile["dependencies"] if d.get("setting") == SYNC)
    assert dependency["title"] == TITLE and dependency["state"] == ("met" if sync == RAISE_AND_LOWER else "unmet"), sync
    others_met = all(d["state"] == "met" for d in profile["dependencies"] if d is not dependency)
    if sync != RAISE_AND_LOWER:
      assert profile["runtimeStates"][0]["state"] == "waiting" and link_activity(profile) == "대기", sync
      assert link_badge(profile) == "저장됨 · 아래 조건이 맞아야 동작", sync
    elif others_met:
      assert profile["runtimeStates"][0]["state"] == "active" and link_activity(profile) == "작동 중"
  # off is off, whatever the sync
  for sync in (OFF, RAISE_AND_LOWER):
    assert link_activity(document(raw=raw, values={PROFILE: 0, SYNC: sync})[PROFILE]) == "꺼짐", sync


def test_the_sync_row_is_as_before():
  raw = car_params(long=True)
  rows = {sync: document(raw=raw, values={PROFILE: 2, SYNC: sync})[SYNC]["runtimeStates"] for sync in (OFF, RAISE_AND_LOWER)}
  assert rows[OFF][0]["state"] == "off" and rows[RAISE_AND_LOWER][0]["state"] in ("active", "waiting")
