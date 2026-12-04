from typing import Any

from openpilot.kovapilot.config import setting_conditions


def evaluate_dependencies(settings: list[dict[str, Any]], conditions: dict[str, str]) -> None:
  """The state of every dependency (met, unmet, pendingRestart, unsupported, unknown), judged in one place
  (kovapilot/config/setting_conditions.py, kova_settingsfix_1204)."""
  values = {setting["key"]: setting["value"] for setting in settings}
  for setting in settings:
    for dependency in setting.get("dependencies", ()):
      dependency["state"] = setting_conditions.dependency_state(dependency, values, conditions)


def add_judgement(settings: list[dict[str, Any]], conditions: dict[str, str], table: list[dict[str, Any]] | None) -> None:
  """New fields of every setting for KovaLink, judged by the comma (kova_settingsfix_1204, janpoo 12/04 13:47 "링크는 규칙에
  따라 보여주고 가려줄 뿐, 판단하지 않음"): visibility ('shown', 'conditionHidden' or 'unsupported'; never 'hidden', which
  KovaLink 1.0.37 does not draw at all), hiddenBy (the dependencies that hide it, in order, with their state), guide
  ({ko, en}: how to show it, or why this car cannot; null when shown), parent (the setting it is drawn under, or null),
  hiddenOptions (values hidden by their own conditions: value, visibility, hiddenBy, guide) and dependents (the settings
  that need this one; the openpilot longitudinal switch lists what it brings). The saved value is never changed (A)."""
  values = {setting["key"]: setting["value"] for setting in settings}
  judged = setting_conditions.evaluate(settings, values, conditions, table)
  for setting in settings:
    item = judged[setting["key"]]
    for field in ("visibility", "hiddenBy", "guide", "parent", "hiddenOptions", "dependents"):
      setting[field] = item[field]
