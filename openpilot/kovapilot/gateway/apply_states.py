"""When a saved KovaParams value takes effect, for KovaLink: applyState and appliedValue (kova_settingsapply_1203).

janpoo 2026-12-03 21:43: what can change while driving changes at once, and what needs the next start says so. KovaLink
(kova_params_panel.dart _badges) shows '바로 적용됨' for (immediate, applied), '적용됨' for any other policy with applied,
'저장됨 · 적용 중' for applying, and '저장됨 · 다음 시동부터 적용' for pendingRestart or awaitingStart with an applied value
other than the saved one; without an applyState an immediate setting shows '저장값 · 적용 상태 확인 안 됨'.

Chosen once per vehicle session (SESSION_KEYS, and turning engagement.auto_cruise on): card sets the CarParams flags at
the start, before pandad configures the panda safety, and writes those CarParams (card.py). The value this session runs
is read back from them: the same value as saved is applied, another one pendingRestart. Offroad the next start applies the
saved value: awaitingStart, with the value of the last session (CarParams stays until the next start) as the applied value.
A car that cannot take the flag gets no applyState: the setting's dependency lines tell why.

Read again while running (applyPolicy immediate): the saved value is the applied value (janpoo 2026-12-03 22:27: no CPU to
read states for the display); how often each process reads it is in the setting's code (modeld and plannerd every second,
card every 0.1 s, the ui every 0.2 s, hardwared every 10 s).

Nothing here reads anything new for the display (parent note 22:31): the CarParams are read once per start
(SessionCarParams) and the flags parsed once per CarParams.
"""
from __future__ import annotations

from dataclasses import dataclass
from functools import lru_cache
from typing import Any

ALWAYS_ON_KEY = "steering.always_on"
STOCK_HDA_SYNC_KEY = "steering.stock_hda_sync"
STOCK_HDA_ROAD_KEY = "steering.stock_hda_road_override"
STOCK_HANDS_OFF_CLEAR_KEY = "steering.stock_hands_off_clear"
AUTO_BLINKER_KEY = "steering.auto_blinker"
AUTO_CRUISE_KEY = "engagement.auto_cruise"
# the settings card applies through CarParams flags once per session (card.py, before pandad sets the panda safety)
SESSION_KEYS = (ALWAYS_ON_KEY, STOCK_HDA_SYNC_KEY, STOCK_HDA_ROAD_KEY, STOCK_HANDS_OFF_CLEAR_KEY, AUTO_BLINKER_KEY)


@dataclass(frozen=True)
class SessionFlags:
  """What card chose for this vehicle session, from its CarParams."""
  takes: dict[str, bool]  # setting key -> this car and start take the flag (card's apply_* would set it)
  flag: dict[str, bool]  # setting key -> the flag is set in this session's CarParams
  keep_camera_hda_road: bool  # the road class flag is also on for the kept camera (vehicle/stock_hda_road.py)
  auto_cruise_possible: bool  # selfdrived engages it: openpilot longitudinal, or the stock automatic cruise
  auto_cruise_takes: bool  # its panda flag is possible: pedal resume (openpilot longitudinal) or stock automatic cruise
  auto_cruise_flag: bool


def _session_flags(cp) -> SessionFlags:
  from opendbc.safety import ALTERNATIVE_EXPERIENCE as AE
  from openpilot.kovapilot.vehicle.always_lateral import always_on_lateral_supported
  from openpilot.kovapilot.vehicle.auto_blinker import FLAG as BLINKER_FLAG, session_supported as blinker_session_supported
  from openpilot.kovapilot.vehicle.pedal_resume import pedal_resume_supported
  from openpilot.kovapilot.vehicle.stock_auto_cruise import stock_auto_cruise_available
  from openpilot.kovapilot.vehicle.stock_hda_road import keep_camera_hda_road, stock_hands_off_clear_available, stock_hda_road_available
  from openpilot.kovapilot.vehicle.stock_hda_sync import stock_hda_sync_supported

  experience = int(cp.alternativeExperience)
  configs = list(cp.safetyConfigs)
  blinker = bool(configs) and str(configs[-1].safetyModel) == "hyundaiCanfd" and bool(configs[-1].safetyParam & BLINKER_FLAG)
  takes = {
    ALWAYS_ON_KEY: always_on_lateral_supported(cp),
    STOCK_HDA_SYNC_KEY: stock_hda_sync_supported(cp),
    STOCK_HDA_ROAD_KEY: stock_hda_road_available(cp),
    STOCK_HANDS_OFF_CLEAR_KEY: stock_hands_off_clear_available(cp),
    AUTO_BLINKER_KEY: blinker_session_supported(cp),
  }
  flag = {
    ALWAYS_ON_KEY: bool(experience & AE.ALWAYS_ON_LATERAL),
    STOCK_HDA_SYNC_KEY: bool(experience & AE.STOCK_HDA_SYNC),
    STOCK_HDA_ROAD_KEY: bool(experience & AE.STOCK_HDA_ROAD),
    STOCK_HANDS_OFF_CLEAR_KEY: bool(experience & AE.STOCK_HANDS_OFF_CLEAR),
    AUTO_BLINKER_KEY: blinker,
  }
  # bridges/auto_engage_runtime.py AutoEngageRuntime: openpilot longitudinal engages, or the stock automatic cruise
  openpilot_engages = bool(cp.openpilotLongitudinalControl and not (cp.pcmCruise or cp.dashcamOnly or cp.passive or cp.notCar))
  stock = stock_auto_cruise_available(cp)
  return SessionFlags(takes=takes, flag=flag, keep_camera_hda_road=keep_camera_hda_road(cp),
                      auto_cruise_possible=openpilot_engages or stock,
                      auto_cruise_takes=pedal_resume_supported(cp) or stock,
                      auto_cruise_flag=bool(experience & (AE.PEDAL_RESUME | AE.STOCK_AUTO_CRUISE)))


@lru_cache(maxsize=4)
def session_flags(raw: bytes) -> SessionFlags | None:
  """The flags of the CarParams card wrote at this start (Params CarParams); None when unreadable."""
  from capnp import KjException
  from opendbc.car.structs import car

  try:
    with car.CarParams.from_bytes(raw) as cp:
      return _session_flags(cp)
  except (ValueError, KjException, AttributeError, TypeError):
    return None


class SessionCarParams:
  """This vehicle session's CarParams flags, read once per start: again when offroad turns on or off, and onroad until
  card has written them (a few seconds after the start). provider() -> the raw CarParams or None."""

  def __init__(self, provider):
    self.provider = provider
    self.offroad: bool | None = None
    self.session: SessionFlags | None = None
    self.reads = 0

  def get(self, offroad: bool) -> SessionFlags | None:
    if offroad != self.offroad or (not offroad and self.session is None):
      self.offroad = offroad
      self.reads += 1
      try:
        raw = self.provider()
      except Exception:
        raw = None
      self.session = session_flags(bytes(raw)) if raw else None
    return self.session


def session_applied_value(key: str, value: Any, session: SessionFlags) -> Any:
  """The value this session runs for a SESSION_KEYS setting (the car takes its flag)."""
  flag = session.flag[key]
  if key == AUTO_BLINKER_KEY:
    # the panda flag makes the session light turn signals; 0, 1 and 2 then change at once (nav_blinker reads every second)
    return value if flag else 0
  if key == STOCK_HDA_ROAD_KEY and session.keep_camera_hda_road:
    # on for the kept camera whatever the setting: this session does not tell the setting apart, the next one the same
    return value
  return int(flag)


def _apply(setting: dict[str, Any], applied: Any, offroad: bool) -> None:
  setting["appliedValue"] = applied
  if offroad:
    setting["applyState"] = "awaitingStart"  # the next start applies the saved value
  else:
    setting["applyState"] = "applied" if applied == setting["value"] else "pendingRestart"


def apply_session_setting(setting: dict[str, Any], session: SessionFlags | None, offroad: bool,
                          conditions: dict[str, str] | None = None) -> None:
  key = setting["key"]
  if session is None:
    # no CarParams yet: after the device started, or this start before card wrote them
    setting["applyState"] = "awaitingStart"
    return
  if not session.takes[key]:
    # this car or start cannot take it: unsupported (KovaLink '미지원'), unless a condition it depends on waits for the
    # next start or is off (openpilot longitudinal): then the dependency line says why
    waits = any((conditions or {}).get(d.get("condition")) in ("pendingRestart", "unmet") for d in setting.get("dependencies", ()))
    if not waits:
      setting["applyStatus"] = "unsupported"
    return
  _apply(setting, session_applied_value(key, setting["value"], session), offroad)


def apply_auto_cruise(setting: dict[str, Any], session: SessionFlags | None, offroad: bool) -> None:
  """engagement.auto_cruise. Off applies at once (card reads it every 0.1 s, selfdrived every second). On needs the panda
  flag card sets at the start where the car takes one (pedal resume with openpilot longitudinal, the SET/MAIN copies
  with stock longitudinal: card.py, bridges/auto_engage_runtime.py), so without it on applies from the next start."""
  if session is None:
    setting["applyState"] = "awaitingStart"
    return
  if not session.auto_cruise_possible:
    setting["applyStatus"] = "unsupported"
    return
  value = setting["value"]
  if value == 1 and session.auto_cruise_takes:
    applied = int(session.auto_cruise_flag)
  else:
    applied = value
  _apply(setting, applied, offroad)


def apply_immediate_setting(setting: dict[str, Any]) -> None:
  """Read again while running: the saved value is the applied one (no reads for the display)."""
  setting["appliedValue"] = setting["value"]
  setting["applyState"] = "applied"
