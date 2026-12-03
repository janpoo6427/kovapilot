"""One runtimeStates row for each KovaParams setting, for KovaLink (kova_settingsapply_1203 D, janpoo 2026-12-03 22:11 and
22:27: "the text is to tell supported from unsupported on this car; when supported, showing whether it is on and the
chosen value is enough; do not spend CPU reading states every time"; 22:36 the automatic cruise the same way).

KovaLink (kovalink 76aa132 feature_activity.dart) shows '선택값: <saved value> · <text>'. The text is '작동 중' only when every
row is 'active', the setting's availability is available, its applyState is none or applied, all its dependencies are
met and it is on (settingIsRunning); with no row, or rows of different states, '작동 확인 안 됨'; otherwise the one state:
off 꺼짐, waiting 대기, unsupported 미지원 (and paused, preparing, awaitingAuthority, manualRequired, not sent here).
'active' has no text of its own there, so it is sent exactly when settingIsRunning holds.

The row uses only what the document already has (saved value, appliedValue, applyState, dependencies, availability;
the session CarParams went into applyState in apply_states.py): nothing is read for it.
- unsupported: not available on this car (availability or the gateway's applyStatus), or a dependency unsupported
- off: the saved value turns it off (a change for the next start keeps its '다음 시동부터' badge)
- waiting: for the next start (pendingRestart), awaitingStart, pendingParked, applying, awaitingLongitudinal, or a
  dependency neither met nor unsupported
- active: otherwise (supported, on, applied, every dependency met)
"""
from __future__ import annotations

from typing import Any

AUTO_CRUISE_KEY = "engagement.auto_cruise"
# key: (title ko, title en) of its row; another setting gets its own title
TITLES = {
  "steering.always_on": ("항시 조향", "Always-on steering"),
  "steering.stock_hda_sync": ("순정 MAIN·LFA", "Stock MAIN/LFA"),
  "steering.stock_hda_road_override": ("순정 HDA", "Stock HDA"),
  "steering.stock_hands_off_clear": ("손 놓음 경고 끄기", "Hands-off warning off"),
  "steering.lane_centering": ("가운데 보정", "Lane centering"),
  "steering.lane_camera_nav_edge": ("차선 카메라", "Lane camera"),  # kova_laneguardfix_1203
  "steering.lane_change_mode": ("차선 변경", "Lane change"),
  "steering.auto_blinker": ("방향지시등", "Turn signal"),
  AUTO_CRUISE_KEY: ("자동 크루즈", "Automatic cruise"),
  "navigation.speed_camera_profile": ("카메라 감속", "Camera slowdown"),
  "navigation.road_speed_limit_profile": ("제한 속도 감속", "Speed limit slowdown"),
  "navigation.speed_bump_profile": ("방지턱 감속", "Speed bump slowdown"),
  "navigation.road_speed_limit_sync": ("제한 속도 동기화", "Speed limit sync"),
  "display.onroad_screen_mode": ("주행 화면", "Onroad screen"),
  "display.onroad_brightness_mode": ("화면 밝기", "Brightness"),
  "display.onroad_brightness_fixed": ("화면 밝기", "Brightness"),
  "cruise.accelerator_sync": ("악셀 동기화", "Accelerator sync"),
  "cruise.curve_slowdown": ("커브 감속", "Curve slowdown"),
  "cruise.nav_turn_slowdown": ("회전 감속", "Turn slowdown"),
  "cruise.lane_change_speed": ("차선 변경 속도", "Lane change speed"),
  "cruise.accelerator_sync_stock_shadow": ("순정 ACC 진단", "Stock ACC check"),
  "power.auto_power_off_minutes": ("자동 전원 끄기", "Automatic power off"),
  "cruise.openpilot_longitudinal": ("종방향 제어", "Longitudinal control"),
  "software.auto_update": ("자동 업데이트", "Automatic updates"),
}
# the value that turns a choice off (a switch is off at 0; a choice not here has no off value: screen mode, brightness)
OFF_VALUES = {
  "steering.lane_change_mode": 0, "steering.auto_blinker": 0, "navigation.speed_camera_profile": 0,
  "navigation.road_speed_limit_profile": 0, "navigation.speed_bump_profile": 0, "navigation.road_speed_limit_sync": 0,
  "power.auto_power_off_minutes": 0,  # 0 = 항상 켜둠: never powers off
  "steering.lane_camera_nav_edge": 0,  # kova_laneguardfix_1203: 0 off, 1 record only, 2 allow when dashed
}
WAITING_APPLY_STATES = ("pendingRestart", "awaitingStart", "pendingParked", "applying", "awaitingLongitudinal")


def _numeric_switch(setting: dict[str, Any]) -> bool:
  # kova_params_document.dart numericSwitch
  options = setting.get("options") or []
  return setting.get("type") == "enum" and setting.get("control") == "switch" and len(options) == 2 and 0 in options and 1 in options


def is_on(setting: dict[str, Any], value: Any) -> bool:
  if setting.get("type") == "boolean":
    return value is True
  if _numeric_switch(setting):
    return value == 1
  if setting["key"] in OFF_VALUES:
    return value != OFF_VALUES[setting["key"]]
  return True


def row_state(setting: dict[str, Any]) -> str:
  dependencies = [d for d in setting.get("dependencies", ()) if isinstance(d, dict) and d.get("title")]
  if (setting.get("availability") != "available" or setting.get("applyStatus") == "unsupported" or
      any(d.get("state") == "unsupported" for d in dependencies)):
    return "unsupported"
  if not is_on(setting, setting.get("value")):
    return "off"  # the chosen value (a change for the next start keeps its badge)
  if setting.get("applyState") in WAITING_APPLY_STATES or any(d.get("state") != "met" for d in dependencies):
    return "waiting"
  applied = setting["appliedValue"] if setting.get("appliedValue") is not None else setting.get("value")
  if not is_on(setting, applied):
    return "waiting"  # KovaLink settingIsRunning looks at appliedValue ?? value
  return "active"


def add_runtime_states(settings: list[dict[str, Any]]) -> None:
  """After the dependency states are in (evaluate_dependencies): one titled row for every setting."""
  for setting in settings:
    if setting.get("applyStatus") == "available" and setting.get("availability") == "pendingConsumer":
      # the planner confirmed it uses the setting (app.py curve slowdown): the catalog's 'not on the car yet' is past
      setting["availability"] = "available"
    ko, en = TITLES.get(setting["key"], (None, None))
    title = {"ko": ko, "en": en} if ko else dict(setting.get("title") or {"ko": setting["key"], "en": setting["key"]})
    setting["runtimeStates"] = [{"title": title, "state": row_state(setting)}]
