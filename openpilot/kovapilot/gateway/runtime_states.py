"""One runtimeStates row for each KovaParams setting, for KovaLink (kova_settingsapply_1203 D, janpoo 2026-12-03 22:11 and
22:27: "the text is to tell supported from unsupported on this car; when supported, showing whether it is on and the
chosen value is enough; do not spend CPU reading states every time"; 22:36 the automatic cruise the same way).

KovaLink (kovalink 52a310a1 feature_activity.dart, as read for kova_lagd_status_1230) shows '선택값: <chosen option> · <text>'.
The text is '작동 중' when the status is fresh and every row is 'active' (settingIsRunning: the saved value and the off value
are not looked at there); otherwise the row's state: off 꺼짐, waiting 대기, unsupported 미지원, and a state it does not know
'작동 확인 안 됨'. So on or off is decided here, and 'active' is sent exactly when the setting runs (the older kovalink
76aa132 also looked at the value of a boolean or a 0/1 switch).

The row uses only what the document already has (saved value, appliedValue, applyState, dependencies, availability;
the session CarParams went into applyState in apply_states.py): nothing is read for it.
- unsupported: not available on this car (availability or the gateway's applyStatus), or a dependency unsupported
- off: the saved value turns it off (a change for the next start keeps its '다음 시동부터' badge)
- waiting: for the next start (pendingRestart), awaitingStart, pendingParked, applying, awaitingLongitudinal, or a
  dependency neither met nor unsupported
- active: otherwise (supported, on, applied, every dependency met)

kova_settingsfix_1204 (janpoo 12/04 11:15): the row title and the off value are the definition's (kova_params.json
statusTitle, and statusOffValue - the status row's own, kova_lagd_status_1230 - else offValue; 'none' = never off), so a new
setting needs no list here (the TITLES and OFF_VALUES tables are gone; kovapilot/tests/test_settings_structure.py checks every setting).
"""
from __future__ import annotations

from typing import Any

from openpilot.kovapilot.config.kova_params import OFF_NONE

WAITING_APPLY_STATES = ("pendingRestart", "awaitingStart", "pendingParked", "applying", "awaitingLongitudinal")


def _numeric_switch(setting: dict[str, Any]) -> bool:
  # kova_params_document.dart numericSwitch
  options = setting.get("options") or []
  return setting.get("type") == "enum" and setting.get("control") == "switch" and len(options) == 2 and 0 in options and 1 in options


def is_on(setting: dict[str, Any], value: Any) -> bool:
  # KOVA kova_lagd_status_1230 (janpoo 12/30 10:45:55 '4. A', 14:43:30 'A 해'): the status row's own off value first
  # (statusOffValue; steering.lateral_delay "none": Automatic is on too) - the car still runs by offValue (setting_conditions).
  # KOVA: 상태 줄만의 끔 값 먼저(조향 늦음 "none" = 자동도 켬), 차는 offValue 그대로.
  if "statusOffValue" in setting:
    return setting["statusOffValue"] == OFF_NONE or value != setting["statusOffValue"]
  if "offValue" in setting:
    return setting["offValue"] == OFF_NONE or value != setting["offValue"]
  # a definition without the field (a test catalog): a boolean or a switch is off at false / 0, anything else always on
  if setting.get("type") == "boolean":
    return value is True
  if _numeric_switch(setting):
    return value == 1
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
    ko, en = (setting.get("statusTitle") or {}).get("ko"), (setting.get("statusTitle") or {}).get("en")
    title = {"ko": ko, "en": en} if ko else dict(setting.get("title") or {"ko": setting["key"], "en": setting["key"]})
    setting["runtimeStates"] = [{"title": title, "state": row_state(setting)}]


# KOVA kova_greenlag_1230 (janpoo 12/30 21:24:43 'A', plan ① 21:11:19 '0.5초 넘게 밀리면 초록 출발만 끄고 화면 kova 줄에 작게 알립니다'):
# while the front green light start is held off as its detector is behind (kovaLongitudinalPlan.kovaFrontGreenLate), its row is this
# one, 'paused' (KovaLink 52a310a1: the settings panel '초록불 감지 늦음 · 일시중지', the road view '선택값: … · 일시중지'); no sound.
# KOVA: 감지 늦음 동안 맨 앞 초록불 출발 줄 = '초록불 감지 늦음 · 일시중지'(작동 중이던 줄만, 소리 0).
FRONT_GREEN_LATE_TITLE = {"ko": "초록불 감지 늦음", "en": "Green light detection late"}
FRONT_GREEN_LATE_STATE = "paused"


def front_green_late_row(settings: list[dict[str, Any]]) -> None:
  """After add_runtime_states: the front green light start's row, when it is active, becomes the 'late' one."""
  from openpilot.kovapilot.longitudinal.front_green import FRONT_GREEN_KEY
  for setting in settings:
    rows = setting.get("runtimeStates") or []
    if setting.get("key") == FRONT_GREEN_KEY and rows and all(row.get("state") == "active" for row in rows):
      setting["runtimeStates"] = [{"title": dict(FRONT_GREEN_LATE_TITLE), "state": FRONT_GREEN_LATE_STATE}]
