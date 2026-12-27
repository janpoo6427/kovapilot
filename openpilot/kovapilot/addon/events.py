"""KOVA addon for selfdrive/selfdrived/events.py: our alerts, put in the stock EVENTS table by one update line.

The stock file keeps `from openpilot.kovapilot.addon.events import auto_lane_change_alert, kova_events` and
`EVENTS.update(kova_events())` right after its EVENTS table (before the comma four table, as our entries were before).
Nothing here imports the stock events module at import time: it is read when the table is built (events.py is half done
then, its alert classes are there) and when an alert is made.
KOVA: 우리 알림 표 — 순정 events.py 는 가져오기 한 줄 + EVENTS.update 한 줄.
"""
import re

from openpilot.cereal import custom, log


def _events():
  from openpilot.selfdrive.selfdrived import events
  return events


def auto_lane_change_alert(CP, CS, sm, metric: bool, soft_disable_time: int, personality):
  E = _events()
  Alert, AlertStatus, AlertSize, Priority, VisualAlert, AudibleAlert = (E.Alert, E.AlertStatus, E.AlertSize, E.Priority, E.VisualAlert,
                                                                        E.AudibleAlert)
  meta = sm['modelV2'].meta
  auto = sm['kovaModelMeta'].kovaAutoLaneChange  # KOVA kova_up10_1215 5부 B: our modelV2.meta fields, sent just before it
  if auto == custom.KovaAutoLaneChange.returning:
    return Alert(
      "Lane Change Canceled",
      "Returning to Lane",
      AlertStatus.userPrompt, AlertSize.mid,
      Priority.LOW, VisualAlert.none, AudibleAlert.prompt, .1)
  side = "Left" if meta.laneChangeDirection == log.LaneChangeDirection.left else "Right"
  if auto == custom.KovaAutoLaneChange.edgeLane:
    # the navigation reports the outermost lane: no automatic lane change that way (UI shows it translated)
    text = "Leftmost Lane: No Auto Lane Change" if side == "Left" else "Rightmost Lane: No Auto Lane Change"
    return Alert(
      text,
      "",
      AlertStatus.normal, AlertSize.small,
      Priority.LOW, VisualAlert.none, AudibleAlert.none, .1)
  if auto == custom.KovaAutoLaneChange.waiting:
    text = f"Waiting for {side} Lane to Clear"
  else:
    text = f"Changing Lanes {side} Automatically"
  return Alert(
    text,
    "",
    AlertStatus.normal, AlertSize.small,
    Priority.LOW, VisualAlert.none, AudibleAlert.none, .1)


def personality_changed_alert(CP, CS, sm, metric: bool, soft_disable_time: int, personality):
  # KOVA: the stock alert with our fourth personality spelled out (moreRelaxed -> More Relaxed; the stock three read as before)
  personality = re.sub(r"(?<!^)(?=[A-Z])", " ", str(personality)).title()  # moreRelaxed -> More Relaxed
  return _events().NormalPermanentAlert(f"Driving Personality: {personality}", duration=1.5)


def kova_events() -> dict:
  E = _events()
  EventName, ET, Alert, NormalPermanentAlert, NoEntryAlert = E.EventName, E.ET, E.Alert, E.NormalPermanentAlert, E.NoEntryAlert
  AlertStatus, AlertSize, Priority, VisualAlert, AudibleAlert = E.AlertStatus, E.AlertSize, E.Priority, E.VisualAlert, E.AudibleAlert
  return {
    # KOVA: the driver's door or belt while driving with openpilot steering, cruise engaged or always-on lateral on
    # (janpoo 11/30 15:06): steering and cruise go on, only this warning with a chime, and no new engagement. Stopped it is
    # doorOpen or seatbeltNotLatched above (kovapilot/engagement/driver_condition.py). The UI shows it translated
    # (onroad/alert_renderer.py TRANSLATED_ALERT_EVENTS).
    EventName.doorOpenDriving: {
      ET.PERMANENT: Alert(
        "Door Open",
        "Close the Door",
        AlertStatus.userPrompt, AlertSize.mid,
        Priority.MID, VisualAlert.none, AudibleAlert.prompt, 1.),
      ET.NO_ENTRY: NoEntryAlert("Door Open"),
    },

    EventName.seatbeltUnlatchedDriving: {
      ET.PERMANENT: Alert(
        "Seatbelt Unlatched",
        "Fasten Your Seatbelt",
        AlertStatus.userPrompt, AlertSize.mid,
        Priority.MID, VisualAlert.none, AudibleAlert.prompt, 1.),
      ET.NO_ENTRY: NoEntryAlert("Seatbelt Unlatched"),
    },

    # KOVA: the stock personality alert, our fourth personality spelled out (personality_changed_alert above)
    EventName.personalityChanged: {
      ET.WARNING: personality_changed_alert,
    },

    # KOVA always-on lateral: steering assist without openpilot engaged
    # KOVA kova_aolalerttext_1214 (janpoo 12/14 08:46, 08:52 B): no alert when it turns on, no text and no engage sound; the wheel icon shows it
    # KOVA: 항시 조향 켜짐은 알림 없음(글·'띵' 소리 0) — 스티어링 아이콘이 보여 줌 (janpoo 12/14 08:46 · 08:52 B)
    EventName.alwaysLateralEngaged: {},

    EventName.alwaysLateralDisengaged: {
      ET.PERMANENT: Alert(
        "Always-on Steering Off",
        "",
        AlertStatus.normal, AlertSize.small,
        Priority.LOW, VisualAlert.none, AudibleAlert.disengage, 2.),
    },

    EventName.alwaysLateralUnavailable: {
      ET.PERMANENT: Alert(
        "TAKE CONTROL",
        "Always-on Steering Off",
        AlertStatus.userPrompt, AlertSize.mid,
        Priority.MID, VisualAlert.steerRequired, AudibleAlert.warningSoft, 2.),
    },

    # KOVA kova_steerfix_1223 (janpoo 12/23 07:47:24 '2. A', 05:45:34 글 1585035597142171771 '오류로 인해 조향이 꺼질때 경고가 나야'): comma
    # steering stopped by a fault, or by a cruise end after a fault released the steering that outlives cruise, whatever turned the
    # steering on (the one rule in selfdrived, bridges/steer_stop_warning.py). The size, sound and time of alwaysLateralUnavailable above,
    # one priority up (HIGH): the brake ending cruise in the same step adds its empty disengage alert (MID), which would otherwise hide it
    # for its 0.2 s. KOVA: 오류로 콤마 조향이 멈춘 순간 'TAKE CONTROL / Steering Off'(mid·warningSoft·2초, 순위 HIGH — 같은 걸음 브레이크의
    # 빈 해제 알림(MID 0.2초)에 안 가려짐)
    EventName.kovaSteeringFaultOff: {
      ET.PERMANENT: Alert(
        "TAKE CONTROL",
        "Steering Off",
        AlertStatus.userPrompt, AlertSize.mid,
        Priority.HIGH, VisualAlert.steerRequired, AudibleAlert.warningSoft, 2.),
    },
    # KOVA kova_steerfix_1223b (janpoo 12/23 10:00:03 글 1585099638078177386 '9. B'): turned on again by itself after a fault release with
    # cruise off, comma steering again - one short engage sound like the stock engagement, no text and no size (decision 4 unanswered:
    # nothing shown). HIGH like kovaSteeringFaultOff, so a 'TAKE CONTROL' of ours still on the screen does not hide it (same priority:
    # the later one shows); 1 s = engage.wav, so the sound plays out. KOVA: 크루즈 꺼진 채 저절로 다시 켜 조향 = 짧은 켜짐 소리 하나(글 0) ·
    # 순위 HIGH(화면에 남은 우리 TAKE CONTROL 에 안 묻힘, 같은 순위면 늦게 온 것) · 1초(engage.wav 길이)
    EventName.kovaSteeringResumed: {
      ET.PERMANENT: Alert(
        "",
        "",
        AlertStatus.normal, AlertSize.none,
        Priority.HIGH, VisualAlert.none, AudibleAlert.engage, 1.),
    },

    # KOVA: comma is getting ready after ignition until it can engage (janpoo 11/30 07:52, 08:45: not only the automatic
    # cruise), whatever the automatic cruise preference, the gear or the longitudinal mode. Small, no sound, lowest
    # priority (the startup alert stays first); gone as soon as the start-up is over or openpilot engages. The UI shows it
    # translated (onroad/alert_renderer.py TRANSLATED_ALERT_EVENTS).
    EventName.commaPreparing: {
      ET.PERMANENT: NormalPermanentAlert("Getting Ready", priority=Priority.LOWEST),
    },

    # KOVA lane change mode (steering.lane_change_mode)
    EventName.autoLaneChange: {
      ET.WARNING: auto_lane_change_alert,
    },

    # KOVA kova_leadgo_1207 (janpoo 12/07 21:03:20 D, 21:15:15 승인): standing behind a lead that left (3 m, 1 m/s) while the model says
    # stop: the model path 10 s ahead does not go, so only this alert (no departure), or it goes, so the car follows the lead off without
    # the model candidate (kovapilot/longitudinal/launch_profile.py). Since kova_leadalert_1223 (janpoo 12/23 19:02:35, 19:21:14 'B')
    # selfdrived gives only 'Lead Car Departed', once per stop, when either state (longitudinalPlan.kovaLeadGo 1 or 2) lasted 3.0 s with
    # the car still standing (kovapilot/bridges/lead_go_alert.py); 'Departing After Lead Car' stays defined, unused.
    # KOVA: 앞차 출발 — 떠남 칸(알림만·따라 출발)이 3초 이어지고 그동안 서 있을 때만 정차마다 한 번. 앞차 따라 출발은 안 띄움(정의만 남음).
    EventName.kovaLeadDeparted: {
      ET.WARNING: Alert(
        "Lead Car Departed",
        "",
        AlertStatus.normal, AlertSize.small,
        Priority.LOW, VisualAlert.none, AudibleAlert.prompt, 3.),
    },

    EventName.kovaLeadGo: {
      ET.WARNING: Alert(
        "Departing After Lead Car",
        "",
        AlertStatus.normal, AlertSize.small,
        Priority.LOW, VisualAlert.none, AudibleAlert.prompt, 3.),
    },

    # KOVA kova_teslasoftovimpl_1211 (janpoo 12/11 18:44:20 '3.A', 글 1580882925530914840): openpilot steering has paused for the driver
    # (carState.kovaSteerPause, Tesla HW4.5 hard steering) more than 3 s while comma steers, with cruise or always-on steering alone
    # (kovapilot/bridges/steer_yield.py). Small, no sound, the lowest priority: the lane change and blind spot alerts and every other
    # alert stay on top; gone as the pause or the steering ends. The UI shows it translated (onroad/alert_renderer.py TRANSLATED_ALERT_EVENTS).
    # KOVA: 핸들 쉼 3초 넘음 = 작은 '핸들 양보 중'(소리 0·가장 낮은 순위), 쉼·조향이 끝나면 곧바로 사라짐.
    EventName.kovaSteerYield: {
      ET.PERMANENT: NormalPermanentAlert("Yielding Steering", duration=.1, priority=Priority.LOWEST),
    },

    # KOVA kova_kovaweb_1216_fix3b (janpoo 12/16 D9 A 글 1582710210638778463, 12/17 00:48:25 글 1582786486133195004 '추천대로해'): the values
    # kovaweb reserved for this boot were not applied as one bundle (KovaParamsStore.apply_problem() with the apply journal left, read once
    # at the selfdrived start: kovapilot/engagement/settings_not_applied.py). The whole boot is an entry block: SET, the automatic cruise,
    # the LFA button and the MAIN do not turn driving assistance on (manual driving as usual), and the small silent "Settings Not Applied:
    # Reboot" stays above the low informational alerts (LOW: over the start-up, getting ready and yielding texts; the door, belt and every
    # take control alert stay on top). A try to engage shows the entry block with its sound once (an LFA press too: selfdrived addon
    # _kova_settings_refused_press). The UI shows it translated (onroad/alert_renderer.py TRANSLATED_ALERT_EVENTS).
    # KOVA: 설정 반영 실패 부팅 = 그 부팅 내내 진입 막힘(SET·자동 크루즈·LFA·MAIN 거절, 수동 운전 그대로) + 작은 글(소리 0, LOW 순위) ·
    # 켜려 하면 거절 알림(소리 한 번).
    EventName.kovaSettingsNotApplied: {
      ET.PERMANENT: NormalPermanentAlert("Settings Not Applied: Reboot", priority=Priority.LOW),
      ET.NO_ENTRY: NoEntryAlert("Settings Not Applied: Reboot"),
    },
  }
