"""kova_steerfix_1223 (janpoo 12/23 07:47:24 글 1585066257131241623 '1. A 2. A 3.B 6.A 7.A 8.A'; 07:55:18 글 1585068244367057151 'A'):
comma steering and faults.

1 A - a SOFT_DISABLE fault (the same events as before) is a fault for the steering that outlives cruise only after 0.5 s in a row
      (always_lateral_runtime.SOFT_FAULT_HOLD_NS): shorter, steering goes on with cruise engaged, alone and at the brake; IMMEDIATE_DISABLE,
      panda blocking and the terminal driver monitoring stay at once, and so do the SOFT_DISABLE events selfdrived does not add every
      step while their cause lasts (SOFT_AT_ONCE_EVENTS: the big model failure, kova_steerfix_1223b).
2 A - one rule in selfdrived (bridges/steer_stop_warning.py): at the step comma steering stops, a defined pause, the driver turning it off
      or a take control alert already there warn nothing; every other stop warns at once, 'TAKE CONTROL / Steering Off'
      (kovaSteeringFaultOff), also at the brake after a fault released the steering; released while cruise is engaged it stays silent
      as before (cruise steers on, the stock alert shows - kova_steerfix_1223b), the warning comes when the steering really stops.
3 B - released by such a held SOFT_DISABLE fault it turns on again by itself after more than 1 s of normal (FAULT_REARM_NS); not after
      IMMEDIATE_DISABLE, SOFT_AT_ONCE_EVENTS, panda blocking or the terminal driver monitoring, a driver off, P or R.
6 A, 7 A, 8 A and 4 stay as they are: no sound for a steering motor fault that began with the wheel held, the stock 'TAKE CONTROL
IMMEDIATELY' for 2 s at a 0.06 s fault, the small 'Always-on Steering Off' with its short sound at the LFA, and the display (controlsd's
steering request). The runtime steps count 10 ms (STEP_NS): 6 steps = 0.06 s, 51 = 0.51 s.
kova_steerfix_1223c (janpoo 12/23 10:30:22 글 1585107266560856126 '12. C 13. B'):
13 B - the 0.5 s are the fault steps of the last 1 s (SOFT_FAULT_WINDOW_NS) at a step with the fault: a fault in a row ends it at the same
       step as before, short ones apart are held as before, a flickering one (98 %, 83 %) ends it; 50 % never passes 0.5 s of a second.
12 C - at the step it turns on again by itself, our 'TAKE CONTROL' alerts of that stop still on the screen end (the stock alerts, the
       other ways on and a new fault after it stay as they are).
KOVA: 1 A 잠깐 SOFT 오류 0.5초 버팀(크루즈 켜짐 때만·한 번만·붙잡아 두는 SOFT 는 곧바로) · 2 A 멈춤 경고 한 규칙(크루즈 켜진 채 풀림은 조용) ·
3 B 1초 정상이면 다시 켬 · 6·7·8 A·4 그대로 · 13 B 최근 1초 중 0.5초 · 12 C 다시 켤 때 남은 우리 경고 끝. 걸음 = 10 ms.
"""
import pytest

from opendbc.car.structs import car
from openpilot.cereal import custom, log
from openpilot.common.realtime import DT_CTRL
from openpilot.kovapilot.addon.alert_renderer import TRANSLATED_ALERT_EVENTS
from openpilot.kovapilot.addon.controlsd import ControlsAddon
from openpilot.kovapilot.bridges import always_lateral_runtime as alr
from openpilot.kovapilot.bridges.always_lateral_runtime import (FAULT_REARM_NS, NOT_LATERAL_EVENTS, SOFT_AT_ONCE_EVENTS, SOFT_FAULT_HOLD_NS,
                                                                SOFT_FAULT_WINDOW_NS, STEP_NS, TX_BLOCKED_LIMIT)
from openpilot.kovapilot.bridges.steer_stop_warning import REARM_ENDS_EVENTS, SteerStopWarning, comma_steering
from openpilot.kovapilot.engagement.driver_condition import DRIVER_CONDITION_EVENTS
from openpilot.kovapilot.tests import test_auto_engage_brake_sound as brake_sound
from openpilot.kovapilot.tests.test_always_lateral_runtime import Drive as RuntimeDrive
from openpilot.kovapilot.tests.test_auto_engage_brake_sound import Drive as SelfdriveDrive
from openpilot.selfdrive.selfdrived.events import EVENT_NAME, EVENTS, ET, AlertSize, AlertStatus, AudibleAlert, Priority, VisualAlert

EventName = log.OnroadEvent.EventName
ButtonType = car.CarState.ButtonEvent.Type
State = log.SelfdriveState.OpenpilotState
UNAVAILABLE = [EventName.alwaysLateralUnavailable]
ENGAGED = [EventName.alwaysLateralEngaged]
HOLD = SOFT_FAULT_HOLD_NS // STEP_NS  # 50 steps = 0.50 s: not yet a fault
REARM = FAULT_REARM_NS // STEP_NS  # 100 steps = 1.00 s of normal: not yet on again
SOFT_FAULTS = (EventName.locationdTemporaryError, EventName.commIssue, EventName.steerTempUnavailable, EventName.calibrationInvalid)
IMMEDIATE_FAULTS = (EventName.controlsMismatch, EventName.canError, EventName.steerUnavailable)
SHORT = (6, 12, 30, 49)  # 0.06 0.12 0.3 0.49 s
LONG = (51, 100, 300)  # 0.51 1 3 s
# kova_steerfix_1223b: the SOFT_DISABLE events selfdrived adds every step while their cause lasts (selfdrive/selfdrived/selfdrived.py
# update_events, selfdrive/car/car_events.py) - held 0.5 s; the belt and door (driver condition) and the radar (cruise only) are left out
# as before; SOFT_AT_ONCE_EVENTS stay at once (RESULT 1절 표). KOVA: 걸음마다 나는 SOFT(버팀) · 빠지는 것 · 곧바로인 것
HELD_SOFT_EVENTS = frozenset((
  EventName.cameraMalfunction, EventName.cameraFrameRate, EventName.locationdTemporaryError, EventName.paramsdTemporaryError,
  EventName.steerTempUnavailable, EventName.sensorDataInvalid, EventName.overheat, EventName.wrongGear, EventName.calibrationInvalid,
  EventName.calibrationIncomplete, EventName.calibrationRecalibrating, EventName.espDisabled, EventName.commIssue,
  EventName.commIssueAvgFreq, EventName.selfdrivedLagging, EventName.processNotRunning, EventName.modeldLagging,
  EventName.posenetInvalid, EventName.lowMemory, EventName.espActive,
))
LEFT_OUT_SOFT_EVENTS = frozenset((EventName.doorOpen, EventName.seatbeltNotLatched, EventName.radarFault, EventName.radarTempUnavailable))


def test_constants_and_event_kinds():
  assert SOFT_FAULT_HOLD_NS == 500_000_000 and FAULT_REARM_NS == 1_000_000_000 and STEP_NS == 10_000_000
  assert SOFT_FAULT_WINDOW_NS == 1_000_000_000  # kova_steerfix_1223c 13 B
  assert REARM_ENDS_EVENTS == {EventName.alwaysLateralUnavailable, EventName.kovaSteeringFaultOff}  # kova_steerfix_1223c 12 C
  assert all(ET.SOFT_DISABLE in EVENTS[f] and ET.IMMEDIATE_DISABLE not in EVENTS[f] for f in SOFT_FAULTS)
  assert all(ET.IMMEDIATE_DISABLE in EVENTS[f] for f in IMMEDIATE_FAULTS)


def test_every_soft_disable_event_is_sorted():
  # kova_steerfix_1223b: a new SOFT_DISABLE event has to be sorted here first (held 0.5 s or at once)
  soft = {name for name, alerts in EVENTS.items() if ET.SOFT_DISABLE in alerts}
  assert soft & (DRIVER_CONDITION_EVENTS | NOT_LATERAL_EVENTS) == LEFT_OUT_SOFT_EVENTS
  assert SOFT_AT_ONCE_EVENTS == {EventName.bigModelFailed, EventName.excessiveActuation, EventName.steerTimeLimit}
  assert soft - LEFT_OUT_SOFT_EVENTS - SOFT_AT_ONCE_EVENTS == HELD_SOFT_EVENTS
  assert set(SOFT_FAULTS) <= HELD_SOFT_EVENTS
  assert all(ET.SOFT_DISABLE in EVENTS[name] and ET.IMMEDIATE_DISABLE not in EVENTS[name] for name in SOFT_AT_ONCE_EVENTS)


# ---- 1 A: the runtime, steering alone / with cruise / at the brake / standing still / in a gear pause ----
def _alone():
  d = RuntimeDrive()
  d.cruise_engage_then_cancel()
  assert d.rt.engaged and d.rt.active
  return d


def _cruise():
  d = RuntimeDrive()
  d.enabled = True
  assert d.step() == []
  assert d.rt.engaged
  return d


@pytest.mark.parametrize("fault", SOFT_FAULTS)
@pytest.mark.parametrize("steps", SHORT)
def test_short_soft_fault_steering_alone_goes_on(fault, steps):
  d = _alone()
  assert d.step(fault, n=steps) == []
  assert d.rt.engaged and d.rt.active and not d.rt.fault_released
  assert d.step(n=REARM + 10) == []
  assert d.rt.engaged and d.rt.active


@pytest.mark.parametrize("fault", SOFT_FAULTS)
@pytest.mark.parametrize("steps", LONG)
def test_long_soft_fault_steering_alone_ends_past_half_a_second(fault, steps):
  d = _alone()
  assert d.step(fault, n=HOLD) == []
  assert d.rt.engaged and d.rt.active
  assert d.step(fault) == UNAVAILABLE  # 0.51 s: off with 'TAKE CONTROL'
  assert not d.rt.engaged and d.rt.fault_released and d.rt.rearm_pending
  assert d.step(fault, n=steps - HOLD - 1) == []


@pytest.mark.parametrize("fault", SOFT_FAULTS)
@pytest.mark.parametrize("steps", SHORT)
def test_short_soft_fault_with_cruise_keeps_the_steering_for_the_brake(fault, steps):
  # the 12/22 drive: cruise engaged, a 0.06 s locationd error, 200 s later the brake ends cruise - the steering goes on, no alert
  d = _cruise()
  assert d.step(fault, n=steps) == []
  assert d.rt.engaged
  assert d.step(n=20_000) == []  # 200 s
  d.enabled = False  # the brake ends cruise
  assert d.step(EventName.pedalPressed) == ENGAGED  # the takeover event as before (no text, no sound since kova_aolalerttext_1214)
  assert d.rt.engaged and d.rt.active


@pytest.mark.parametrize("fault", SOFT_FAULTS)
@pytest.mark.parametrize("steps", LONG)
def test_long_soft_fault_with_cruise_ends_quietly(fault, steps):
  # kova_steerfix_1223b: cruise keeps steering (its own 3 s, the stock alert), the steering that outlives it ends at 0.51 s silently as
  # before; the moment the steering then really stops (the brake, CANCEL) warns in selfdrived (test_long_fault_then_brake_before_...)
  d = _cruise()
  assert d.step(fault, n=HOLD) == []
  assert d.step(fault) == []
  assert not d.rt.engaged and d.rt.fault_released and d.rt.rearm_pending
  assert d.step(fault, n=steps - HOLD - 1) == []


@pytest.mark.parametrize("fault", SOFT_FAULTS)
@pytest.mark.parametrize("steps", SHORT + LONG)
def test_soft_fault_from_the_brake_moment(fault, steps):
  d = _cruise()
  d.enabled = False  # the brake ends cruise, the fault comes with it
  alerts = d.step(EventName.pedalPressed, fault, n=steps)
  if steps <= HOLD:
    assert alerts == ENGAGED and d.rt.engaged and d.rt.active  # the takeover event only
  else:
    assert alerts == ENGAGED + UNAVAILABLE and not d.rt.engaged  # then off at 0.51 s with 'TAKE CONTROL'


@pytest.mark.parametrize("fault", SOFT_FAULTS)
@pytest.mark.parametrize("steps", SHORT + LONG)
def test_soft_fault_while_standing_still(fault, steps):
  d = _alone()
  d.cs.vEgo, d.cs.standstill = 0.1, True
  alerts = d.step(fault, n=steps)
  assert (alerts, d.rt.engaged) == (([], True) if steps <= HOLD else (UNAVAILABLE, False))


@pytest.mark.parametrize("gear", ("neutral", "park", "reverse"))
@pytest.mark.parametrize("steps", SHORT + LONG)
def test_soft_fault_in_the_gear_pause(gear, steps):
  d = _alone()
  d.cs.gearShifter = gear
  alerts = d.step(EventName.wrongGear, EventName.commIssue, n=steps)
  if steps <= HOLD:
    assert alerts == [] and d.rt.engaged and d.rt.paused
  else:
    assert alerts == UNAVAILABLE and not d.rt.engaged


@pytest.mark.parametrize("fault", IMMEDIATE_FAULTS)
def test_immediate_fault_ends_it_at_once_alone_and_with_cruise(fault):
  d = _alone()
  assert d.step(fault) == UNAVAILABLE
  assert not d.rt.engaged and not d.rt.rearm_pending
  d = _cruise()
  assert d.step(fault) == []  # quiet with cruise engaged as before (the stock alert shows)
  assert not d.rt.engaged and not d.rt.rearm_pending


@pytest.mark.parametrize("fault", sorted(SOFT_AT_ONCE_EVENTS))
def test_at_once_soft_event_alone_ends_it_at_once_and_no_rearm(fault):
  # kova_steerfix_1223b: the big model failure with cruise off comes one step (chk_bigmodel) - off at once with 'TAKE CONTROL' as before
  d = _alone()
  assert d.step(fault) == UNAVAILABLE
  assert not d.rt.engaged and d.rt.fault_released and not d.rt.rearm_pending
  assert d.step(n=3 * REARM) == []
  assert not d.rt.engaged


@pytest.mark.parametrize("fault", sorted(SOFT_AT_ONCE_EVENTS))
def test_at_once_soft_event_with_cruise_no_rearm_after_cruise_ends(fault):
  # kova_steerfix_1223b: with cruise engaged the big model failure comes every step until the stock soft disable ends cruise (3 s), then
  # it is gone - the big model is still broken, so it does not turn on again by itself
  d = _cruise()
  assert d.step(fault) == []  # off at once, quiet with cruise engaged (the stock alert shows)
  assert not d.rt.engaged and not d.rt.rearm_pending
  assert d.step(fault, n=299) == []
  d.enabled = False  # the stock soft disable ends cruise
  assert d.step(n=3 * REARM) == []
  assert not d.rt.engaged


def test_both_constants_zero_is_the_old_behavior(monkeypatch):
  # kova_steerfix_1223b: SOFT_FAULT_HOLD_NS 0 = one step is a fault, FAULT_REARM_NS 0 = never on again by itself
  monkeypatch.setattr(alr, "SOFT_FAULT_HOLD_NS", 0)
  monkeypatch.setattr(alr, "FAULT_REARM_NS", 0)
  d = _alone()
  assert d.step(EventName.commIssue) == UNAVAILABLE
  assert not d.rt.engaged and not d.rt.rearm_pending
  assert d.step(n=3 * REARM) == []
  assert not d.rt.engaged


def test_panda_blocking_ends_it_as_before_and_no_rearm():
  d = _alone()
  d.panda(100)
  d.panda(100 + 2 * TX_BLOCKED_LIMIT + 10)
  assert d.rt.engaged
  d.panda(100 + 4 * TX_BLOCKED_LIMIT + 20)
  assert not d.rt.engaged and d.rt.fault_released and not d.rt.rearm_pending
  assert d.step(n=3 * REARM) == []
  assert not d.rt.engaged


def test_driver_monitoring_terminal_ends_it_at_once_and_no_rearm():
  d = _alone()
  d.sm["driverMonitoringState"].lockout = True
  assert d.step() == UNAVAILABLE
  d.sm["driverMonitoringState"].lockout = False
  assert d.step(n=3 * REARM) == []
  assert not d.rt.engaged


def test_soft_hold_counts_the_fault_steps_of_the_last_second():
  # kova_steerfix_1223c (13 B): before, one step without it started over and 0.5 s fault / 0.01 s clean never ended it; now the 51st
  # fault step of the last second does (at a step with the fault)
  d = _alone()
  assert d.step(EventName.commIssue, n=HOLD) == []
  assert d.step() == []
  assert d.rt.engaged and d.rt.active
  assert d.step(EventName.commIssue) == UNAVAILABLE  # 0.52 s: 51 fault steps in the last 52
  assert not d.rt.engaged and d.rt.rearm_pending


# ---- 3 B: on again by itself after more than 1 s of normal ----
@pytest.mark.parametrize("start", (_alone, _cruise))
def test_on_again_past_one_second_of_normal(start):
  d = start()
  # off at 0.51 s: 'TAKE CONTROL' alone, quiet with cruise engaged (kova_steerfix_1223b)
  assert d.step(EventName.locationdTemporaryError, n=HOLD + 1) == (UNAVAILABLE if start is _alone else [])
  assert d.step(n=REARM) == []  # 1.00 s: still off
  assert not d.rt.engaged
  assert d.step() == ENGAGED  # 1.01 s: on again with its (silent) engaged event
  assert d.rt.engaged and d.rt.active and not d.rt.rearm_pending and not d.rt.fault_released


def test_a_short_fault_meanwhile_starts_the_second_over():
  d = _alone()
  d.step(EventName.commIssue, n=HOLD + 1)
  assert d.step(n=60) == []
  assert d.step(EventName.commIssue, n=10) == []
  assert d.step(n=REARM) == []
  assert not d.rt.engaged
  assert d.step() == ENGAGED


def _press(d, button, *event_names):
  d.cs.buttonEvents = [{"type": button, "pressed": True}]
  events = log_events(*event_names)
  d.rt.update(d.cs, d.sm, events, d.enabled)
  d.cs.buttonEvents = []
  return events


def log_events(*names):
  from openpilot.selfdrive.selfdrived.events import Events
  events = Events()
  for name in names:
    events.add(name)
  return events


def test_no_rearm_after_the_lfa_turned_the_steering_off_with_cruise():
  d = _cruise()
  d.step(EventName.commIssue, n=HOLD + 1)
  assert d.step(lfa=True) == [EventName.alwaysLateralDisengaged]  # cruise steers, the LFA turns its steering off
  assert d.step(n=3 * REARM) == []
  assert not d.rt.engaged and d.rt.driver_off


@pytest.mark.parametrize("button", (ButtonType.cancel, ButtonType.mainCruise))
def test_no_rearm_after_cancel_or_main(button):
  d = _cruise()
  d.step(EventName.commIssue, n=HOLD + 1)
  d.enabled = False
  _press(d, button, EventName.buttonCancel)
  assert d.step(n=3 * REARM) == []
  assert not d.rt.engaged


@pytest.mark.parametrize("gear", ("park", "reverse"))
def test_no_rearm_after_p_or_r(gear):
  d = _alone()
  d.step(EventName.commIssue, n=HOLD + 1)
  d.cs.gearShifter = gear
  d.step(EventName.wrongGear, n=5)
  d.cs.gearShifter = "drive"
  assert d.step(n=3 * REARM) == []
  assert not d.rt.engaged


def test_no_rearm_after_a_big_fault_during_the_wait():
  d = _alone()
  d.step(EventName.commIssue, n=HOLD + 1)
  d.step(EventName.controlsMismatch)
  assert d.step(n=3 * REARM) == []
  assert not d.rt.engaged


def test_new_cruise_engagement_arms_it_as_before():
  d = _alone()
  d.step(EventName.commIssue, n=HOLD + 1)
  d.enabled = True
  assert d.step() == []  # the cruise engagement arms it (the cruise path, no rearm event)
  assert d.rt.engaged and not d.rt.rearm_pending


def test_up_and_down_every_1_7_s():
  # 0.6 s fault, 1.1 s normal, five times: 'TAKE CONTROL' 0.51 s into each fault, on again 1.01 s into each normal - one warning
  # and one turn on every 1.7 s, off 1.1 s of each 1.7 s (RESULT 6절 위험)
  d = _alone()
  warn_at, on_at, step = [], [], 0
  for _ in range(5):
    for name, n in ((EventName.commIssue, 60), (None, 110)):
      for _ in range(n):
        step += 1
        alerts = d.step(name) if name is not None else d.step()
        warn_at += [step] * alerts.count(EventName.alwaysLateralUnavailable)
        on_at += [step] * alerts.count(EventName.alwaysLateralEngaged)
  assert warn_at == [51 + 170 * k for k in range(5)]
  assert on_at == [60 + 101 + 170 * k for k in range(5)]


def test_lfa_off_keeps_the_small_alert_and_short_sound():
  # decision 8 A
  d = _alone()
  assert d.step(lfa=True) == [EventName.alwaysLateralDisengaged]
  alert = EVENTS[EventName.alwaysLateralDisengaged][ET.PERMANENT]
  assert (alert.alert_text_1, alert.alert_size, alert.audible_alert, alert.duration) == \
    ("Always-on Steering Off", AlertSize.small, AudibleAlert.disengage, int(2. / DT_CTRL))


# ---- 3 B, kova_steerfix_1223b (janpoo 12/23 10:00:03 '9. B'): one short engage sound when it turns on again by itself with cruise off ----
RESUMED = EventName.kovaSteeringResumed


def _names(d, *event_names, n=1):
  seen = []
  for _ in range(n):
    events = log_events(*event_names)
    d.rt.update(d.cs, d.sm, events, d.enabled)
    seen += [name for name in events.names if name in (RESUMED, EventName.alwaysLateralEngaged)]
  return seen


def test_rearm_with_cruise_off_plays_one_short_engage_sound():
  d = _alone()
  assert d.step(EventName.locationdTemporaryError, n=HOLD + 1) == UNAVAILABLE
  assert _names(d, n=REARM) == []
  assert _names(d) == [EventName.alwaysLateralEngaged, RESUMED]  # 1.01 s: on again, comma steers - the sound once
  assert _names(d, n=300) == []
  alert = EVENTS[RESUMED][ET.PERMANENT]
  assert (alert.alert_text_1, alert.alert_text_2, alert.alert_size, alert.priority, alert.visual_alert, alert.audible_alert,
          alert.duration) == ("", "", AlertSize.none, Priority.HIGH, VisualAlert.none, AudibleAlert.engage, int(1. / DT_CTRL))


def test_rearm_with_cruise_on_no_sound():
  d = _cruise()
  d.step(EventName.locationdTemporaryError, n=HOLD + 1)
  assert _names(d, n=REARM) == []
  assert _names(d) == [EventName.alwaysLateralEngaged]  # cruise steers on, on again behind it quietly


@pytest.mark.parametrize("where", ("standing", "slow"))
def test_rearm_while_it_does_not_steer_yet_no_sound(where):
  d = _alone()
  d.step(EventName.locationdTemporaryError, n=HOLD + 1)
  if where == "standing":
    d.cs.vEgo, d.cs.standstill = 0.0, True
  else:
    d.cs.vEgo = 0.2  # below controlsd's steering speed (0.3 m/s)
  assert _names(d, n=3 * REARM) == [EventName.alwaysLateralEngaged]  # on again, quietly
  d.cs.vEgo, d.cs.standstill = 10.0, False
  assert RESUMED not in _names(d, n=3 * REARM)  # the start after that stays quiet as always


def test_rearm_waits_out_a_gear_pause_and_sounds_back_in_drive():
  d = _alone()
  d.step(EventName.locationdTemporaryError, n=HOLD + 1)
  d.cs.gearShifter = "neutral"
  assert _names(d, EventName.wrongGear, n=3 * REARM) == []  # N: its wrongGear is not normal - it does not turn on, no sound
  d.cs.gearShifter = "drive"
  assert _names(d, n=REARM) == []
  assert _names(d) == [EventName.alwaysLateralEngaged, RESUMED]  # Drive, 1 s normal: on again and steering at once - the sound


def test_ordinary_engagements_no_sound():
  d = RuntimeDrive()
  d.enabled = True
  assert _names(d) == []  # the cruise engagement arms it
  d.enabled = False
  assert _names(d) == [EventName.alwaysLateralEngaged]  # it takes over at the cruise end: no text, no sound as before
  d.cs.buttonEvents = [{"type": "lkas", "pressed": True}]
  assert _names(d) == []  # the LFA turns it off
  assert _names(d) == [EventName.alwaysLateralEngaged]  # and on again: no sound
  d.cs.buttonEvents = []
  assert _names(d, n=10) == []


def test_rearm_off_no_sound(monkeypatch):
  monkeypatch.setattr(alr, "FAULT_REARM_NS", 0)
  d = _alone()
  d.step(EventName.locationdTemporaryError, n=HOLD + 1)
  assert _names(d, n=3 * REARM) == []
  assert not d.rt.engaged


# ---- 2 A: the one rule in selfdrived (the real state machine, always-on lateral and alerts) ----
def _sd(monkeypatch, tmp_path, **kwargs):
  d = SelfdriveDrive(monkeypatch, tmp_path, **kwargs)
  d.sd.steer_stop = SteerStopWarning()  # as _kova_init makes it (this harness builds SelfdriveD without __init__)
  d.step()
  return d


def _steering(d):
  return comma_steering(d.sd.CP, d.cs, d.sd.active, d.sd.always_lateral)


def _alert(d):
  a = d.sd.AM.current_alert
  return a.alert_text_1, a.alert_text_2, a.audible_alert


def _alone_sd(d):
  d.cs.brakePressed = True
  assert not d.step(EventName.pedalPressed)
  d.cs.brakePressed = False
  d.step()
  d.step()
  assert not d.sd.enabled and d.sd.always_lateral.active and _steering(d)


WARNING_TEXT = ("TAKE CONTROL", "Steering Off", AudibleAlert.warningSoft)


def test_new_alert_form():
  alert = EVENTS[EventName.kovaSteeringFaultOff][ET.PERMANENT]
  assert (alert.alert_text_1, alert.alert_text_2, alert.alert_status, alert.alert_size, alert.priority, alert.visual_alert,
          alert.audible_alert, alert.duration) == ("TAKE CONTROL", "Steering Off", AlertStatus.userPrompt, AlertSize.mid, Priority.HIGH,
                                                   VisualAlert.steerRequired, AudibleAlert.warningSoft, int(2. / DT_CTRL))
  assert "kovaSteeringFaultOff" not in TRANSLATED_ALERT_EVENTS  # shown as it is, like alwaysLateralUnavailable


def test_1222_short_fault_then_brake_200_s_later_goes_on_quietly(monkeypatch, tmp_path):
  # 12/22 19:04:32 -> 19:07:55: cruise engaged, locationd 0.06 s (the stock 'TAKE CONTROL IMMEDIATELY' 2 s stays, 7 A), 200 s later the brake
  d = _sd(monkeypatch, tmp_path)
  for _ in range(6):
    assert d.step(EventName.locationdTemporaryError)
    assert EventName.kovaSteeringFaultOff not in d.sd.events.names
  assert d.sd.AM.current_alert.alert_text_1 == "TAKE CONTROL IMMEDIATELY"
  assert d.sd.AM.current_alert.audible_alert == AudibleAlert.warningSoft
  for _ in range(20_000):
    assert d.step()
  assert d.sd.always_lateral.engaged
  d.cs.brakePressed = True
  assert not d.step(EventName.pedalPressed)
  assert _steering(d) and d.sd.always_lateral.active
  assert EventName.kovaSteeringFaultOff not in d.sd.events.names
  assert d.sound() == AudibleAlert.none


def test_long_fault_then_brake_before_the_rearm_warns_at_the_brake(monkeypatch, tmp_path):
  # kova_steerfix_1223b: released at 0.51 s with cruise engaged - quiet, the stock 'TAKE CONTROL IMMEDIATELY' stays; the brake then stops
  # the steering: one 'TAKE CONTROL / Steering Off' at that moment
  d = _sd(monkeypatch, tmp_path)
  for _ in range(HOLD):
    assert d.step(EventName.locationdTemporaryError)
  assert d.step(EventName.locationdTemporaryError)
  assert not d.sd.always_lateral.engaged and d.sd.always_lateral.fault_released
  names = d.sd.events.names
  assert EventName.alwaysLateralUnavailable not in names and EventName.kovaSteeringFaultOff not in names
  assert d.sd.AM.current_alert.alert_text_1 == "TAKE CONTROL IMMEDIATELY"
  for _ in range(30):
    assert d.step()
    assert EventName.kovaSteeringFaultOff not in d.sd.events.names
    assert d.sd.AM.current_alert.alert_text_2 != "Always-on Steering Off"
  assert _steering(d) and not d.sd.always_lateral.engaged  # cruise steers
  d.cs.brakePressed = True
  assert not d.step(EventName.pedalPressed)
  assert not _steering(d)
  assert EventName.kovaSteeringFaultOff in d.sd.events.names
  assert _alert(d) == WARNING_TEXT  # at that moment, the brake's empty disengage alert does not hide it
  for _ in range(5):
    assert not d.step(EventName.pedalPressed)
    assert EventName.kovaSteeringFaultOff not in d.sd.events.names  # once
  assert d.sd.AM.current_alert.alert_text_2 == "Steering Off"


def test_long_fault_then_brake_after_the_rearm_goes_on(monkeypatch, tmp_path):
  d = _sd(monkeypatch, tmp_path)
  for _ in range(HOLD + 1):
    d.step(EventName.locationdTemporaryError)
  for _ in range(REARM + 1):
    assert d.step()
  assert d.sd.always_lateral.engaged
  d.cs.brakePressed = True
  assert not d.step(EventName.pedalPressed)
  assert _steering(d) and EventName.kovaSteeringFaultOff not in d.sd.events.names
  assert d.sound() == AudibleAlert.none


def test_cancel_after_a_fault_release_warns(monkeypatch, tmp_path):
  d = _sd(monkeypatch, tmp_path)
  for _ in range(HOLD + 1):
    d.step(EventName.commIssue)
  d.step()
  d.cs.buttonEvents = [car.CarState.ButtonEvent(type=ButtonType.cancel, pressed=True)]
  assert not d.step(EventName.buttonCancel)
  d.cs.buttonEvents = []
  assert not _steering(d) and EventName.kovaSteeringFaultOff in d.sd.events.names


def test_steering_alone_fault_release_warns_once(monkeypatch, tmp_path):
  d = _sd(monkeypatch, tmp_path, auto_engage=False)
  _alone_sd(d)
  for _ in range(HOLD):
    d.step(EventName.commIssue)
  assert _steering(d)
  d.step(EventName.commIssue)
  assert not _steering(d)
  names = d.sd.events.names
  assert EventName.alwaysLateralUnavailable in names and EventName.kovaSteeringFaultOff not in names
  assert _alert(d) == ("TAKE CONTROL", "Always-on Steering Off", AudibleAlert.warningSoft)


@pytest.mark.parametrize("fault", IMMEDIATE_FAULTS)
def test_immediate_fault_with_cruise_keeps_the_stock_alert_only(monkeypatch, tmp_path, fault):
  d = _sd(monkeypatch, tmp_path)
  assert not d.step(fault)
  assert EventName.kovaSteeringFaultOff not in d.sd.events.names
  assert ET.IMMEDIATE_DISABLE in d.sd.state_machine.current_alert_types


def test_big_model_failure_alone_at_speed_warns_once_and_stays_off(monkeypatch, tmp_path):
  # kova_steerfix_1223b: always-on steering alone in Drive, the big model failure comes one step (cruise off) - off at once with our
  # 'TAKE CONTROL / Always-on Steering Off' as before (no second warning), and it does not turn on again by itself
  d = _sd(monkeypatch, tmp_path, auto_engage=False)
  _alone_sd(d)
  d.step(EventName.bigModelFailed)
  assert not _steering(d) and not d.sd.always_lateral.engaged
  names = d.sd.events.names
  assert EventName.alwaysLateralUnavailable in names and EventName.kovaSteeringFaultOff not in names
  assert _alert(d) == ("TAKE CONTROL", "Always-on Steering Off", AudibleAlert.warningSoft)
  for _ in range(3 * REARM):
    d.step()
  assert not d.sd.always_lateral.engaged and not _steering(d)


def test_soft_disable_end_at_3_s_keeps_the_stock_alert_only(monkeypatch, tmp_path):
  d = _sd(monkeypatch, tmp_path)
  warned = []
  for _ in range(400):
    d.step(EventName.commIssue)
    warned.append(EventName.kovaSteeringFaultOff in d.sd.events.names)
    if not d.sd.enabled:
      break
  assert not d.sd.enabled and not _steering(d)
  assert not any(warned)


def test_steering_motor_fault_alone(monkeypatch, tmp_path):
  # held at the start: no event, no sound (stock, 6 A) / otherwise: the stock silent warning is not shown without cruise - warn
  d = _sd(monkeypatch, tmp_path, auto_engage=False)
  _alone_sd(d)
  d.cs.steerFaultTemporary = True
  d.step()
  assert not _steering(d) and EventName.kovaSteeringFaultOff not in d.sd.events.names
  assert d.sound() == AudibleAlert.none
  d.cs.steerFaultTemporary = False
  d.step()
  assert _steering(d)
  d.cs.steerFaultTemporary = True
  d.step(EventName.steerTempUnavailableSilent)
  assert EventName.kovaSteeringFaultOff in d.sd.events.names and _alert(d) == WARNING_TEXT


def test_steering_motor_soft_fault_alone_warns_once(monkeypatch, tmp_path):
  d = _sd(monkeypatch, tmp_path, auto_engage=False)
  _alone_sd(d)
  d.cs.steerFaultTemporary = True
  seen = []
  for _ in range(60):
    d.step(EventName.steerTempUnavailable)
    seen.append([n for n in d.sd.events.names if n in (EventName.kovaSteeringFaultOff, EventName.alwaysLateralUnavailable)])
  assert seen[0] == [EventName.kovaSteeringFaultOff]
  assert all(s == [] for s in seen[1:])  # the release at 0.51 s adds no second 'TAKE CONTROL'
  assert not d.sd.always_lateral.engaged


def test_steering_motor_fault_with_cruise_shows_the_stock_alert(monkeypatch, tmp_path):
  d = _sd(monkeypatch, tmp_path)
  d.cs.steerFaultTemporary = True
  assert d.step(EventName.steerTempUnavailableSilent)
  assert not _steering(d) and EventName.kovaSteeringFaultOff not in d.sd.events.names
  assert d.sd.AM.current_alert.alert_text_1 == "Steering Assist Temporarily Unavailable"


def test_rearm_alone_sounds_through_selfdrived(monkeypatch, tmp_path):
  # kova_steerfix_1223b (9 B): the real alerts - on again by itself with cruise off, comma steers and the engage sound is the current one
  d = _sd(monkeypatch, tmp_path, auto_engage=False)
  _alone_sd(d)
  for _ in range(HOLD + 1):
    d.step(EventName.commIssue)
  assert not d.sd.always_lateral.engaged
  for _ in range(REARM):
    d.step()
  d.step()
  assert d.sd.always_lateral.engaged and _steering(d)
  assert EventName.kovaSteeringResumed in d.sd.events.names
  assert (d.sd.AM.current_alert.alert_text_1, d.sound()) == ("", AudibleAlert.engage)


# defined pauses and the driver turning it off: no 'TAKE CONTROL' (the table of kova_steeroff_1223 RESULT 7절)
def _no_take_control(d, *event_names, steps=3):
  for _ in range(steps):
    d.step(*event_names)
    assert EventName.kovaSteeringFaultOff not in d.sd.events.names
    assert EventName.alwaysLateralUnavailable not in d.sd.events.names
    assert d.sd.AM.current_alert.alert_text_1 not in ("TAKE CONTROL", "TAKE CONTROL IMMEDIATELY")


def test_standing_still_no_warning(monkeypatch, tmp_path):
  d = _sd(monkeypatch, tmp_path, auto_engage=False)
  _alone_sd(d)
  d.cs.vEgo = d.cs.vEgoCluster = 0.2
  d.cs.standstill = True
  _no_take_control(d)
  assert not _steering(d) and d.sd.always_lateral.engaged


@pytest.mark.parametrize("gear,events", (("neutral", (EventName.wrongGear,)), ("park", (EventName.wrongGear,)),
                                         ("reverse", (EventName.wrongGear, EventName.reverseGear)), ("unknown", (EventName.wrongGear,))))
def test_gear_pause_no_warning(monkeypatch, tmp_path, gear, events):
  d = _sd(monkeypatch, tmp_path, auto_engage=False)
  _alone_sd(d)
  d.cs.gearShifter = gear
  _no_take_control(d, *events, steps=30)
  assert not _steering(d) and d.sd.always_lateral.paused


@pytest.mark.parametrize("condition,event", (("doorOpen", EventName.doorOpen), ("seatbeltUnlatched", EventName.seatbeltNotLatched)))
def test_belt_or_door_standing_still_no_warning(monkeypatch, tmp_path, condition, event):
  d = _sd(monkeypatch, tmp_path, auto_engage=False)
  _alone_sd(d)
  d.cs.vEgo = d.cs.vEgoCluster = 0.0
  d.cs.standstill = True
  d.step()
  setattr(d.cs, condition, True)
  _no_take_control(d, event, steps=30)


def test_regen_braking_no_warning(monkeypatch, tmp_path):
  d = _sd(monkeypatch, tmp_path, auto_engage=False)
  _alone_sd(d)
  d.cs.regenBraking = True
  _no_take_control(d)
  assert not _steering(d)


@pytest.mark.parametrize("auto_engage", (True, False))
def test_brake_with_the_steering_going_on_no_warning(monkeypatch, tmp_path, auto_engage):
  d = _sd(monkeypatch, tmp_path, auto_engage=auto_engage)
  d.cs.brakePressed = True
  _no_take_control(d, EventName.pedalPressed)
  assert _steering(d)


@pytest.mark.parametrize("auto_engage", (True, False))
def test_car_without_steering_after_cruise_brake_and_cancel_no_warning(monkeypatch, tmp_path, auto_engage):
  # always-on steering off: the brake (and CANCEL) end cruise and its steering together - intended, no 'TAKE CONTROL', sounds as now
  d = _sd(monkeypatch, tmp_path, auto_engage=auto_engage, always_on=False)
  assert d.sd.steer_stop is not None and d.sd.always_lateral is None
  d.cs.brakePressed = True
  _no_take_control(d, EventName.pedalPressed)
  assert not _steering(d)
  d = _sd(monkeypatch, tmp_path, auto_engage=auto_engage, always_on=False)
  d.cs.buttonEvents = [car.CarState.ButtonEvent(type=ButtonType.cancel, pressed=True)]
  _no_take_control(d, EventName.buttonCancel, steps=1)
  assert not _steering(d)


def test_car_without_steering_after_cruise_brake_keeps_its_quiet_sound(monkeypatch, tmp_path):
  d = _sd(monkeypatch, tmp_path, always_on=False)
  sounds, _ = d.brake()
  assert sounds == [AudibleAlert.none] * len(sounds)


def test_cancel_with_the_steering_going_on_no_warning(monkeypatch, tmp_path):
  d = _sd(monkeypatch, tmp_path)
  d.cs.buttonEvents = [car.CarState.ButtonEvent(type=ButtonType.cancel, pressed=True)]
  _no_take_control(d, EventName.buttonCancel, steps=1)
  d.cs.buttonEvents = []
  assert _steering(d) and d.sd.always_lateral.engaged


# ---- 4: the display reads the same steering value (controlsd unchanged) ----
@pytest.mark.parametrize("active", (False, True))
@pytest.mark.parametrize("aol_active", (False, True))
@pytest.mark.parametrize("driver_off", (False, True))
@pytest.mark.parametrize("fault", ("none", "temporary", "permanent"))
@pytest.mark.parametrize("v_ego,standstill", ((20.0, False), (0.2, False), (0.0, True)))
@pytest.mark.parametrize("at_standstill", (False, True))
def test_comma_steering_is_controlsd_lat_active(active, aol_active, driver_off, fault, v_ego, standstill, at_standstill):
  cp = car.CarParams.new_message(steerAtStandstill=at_standstill)
  cs = car.CarState.new_message(vEgo=v_ego, standstill=standstill, steerFaultTemporary=fault == "temporary",
                                steerFaultPermanent=fault == "permanent")
  ss = log.SelfdriveState.new_message(active=active)
  kss = custom.KovaSelfdriveState.new_message(alwaysOnLateralActive=aol_active, alwaysOnLateralDriverOff=driver_off)
  controls = object.__new__(ControlsAddon)
  controls.CP = cp
  controls.sm = {"selfdriveState": ss, "kovaSelfdriveState": kss}
  stand = abs(cs.vEgo) <= max(cp.minSteerSpeed, 0.3) or cs.standstill  # selfdrive/controls/controlsd.py:102
  runtime = type("R", (), {"active": aol_active, "driver_off": driver_off})()
  assert comma_steering(cp, cs, active, runtime) == controls._kova_lat_active(cs, stand)


# ---- kova_steerfix_1223c 13 B (janpoo 12/23 10:30:22 '13. B'): 0.5 s of fault in the last 1 s, at a step with the fault ----
WINDOW = SOFT_FAULT_WINDOW_NS // STEP_NS  # 100 steps = 1 s
FLICKERS = (  # (fault, fault steps, clean steps, repeated: the step it ends = the 51st fault step of the last second; None = never)
  (EventName.locationdTemporaryError, 45, 1, 52),  # 98 %: 0.45 s fault / 0.01 s clean (parent check chk_flicker J1)
  (EventName.locationdTemporaryError, 25, 1, 53),  # 96 % (J2)
  (EventName.locationdTemporaryError, 10, 2, 61),  # 83 % (J3)
  (EventName.locationdTemporaryError, 5, 5, None),  # 50 %: 0.5 s of each second, not more (J4)
  (EventName.commIssue, 45, 1, 52),  # 98 % (J5)
  (EventName.steerTempUnavailable, 10, 2, 61),
  (EventName.locationdTemporaryError, 49, 51, None),  # 0.49 s of each second
  (EventName.locationdTemporaryError, 50, 50, None),  # 0.50 s of each second
  (EventName.locationdTemporaryError, 51, 49, 51),  # 0.51 s in a row: the same step as before
  (EventName.commIssue, 1, 0, 51),  # in a row (J0): the same step as before
)


def _pattern(d, fault, on, off, n, *always):
  """on fault steps then off clean steps (off 0: the fault never stops), n steps; returns (the steps with an alert, first step off)."""
  alerts_at, off_at = [], None
  for step in range(1, n + 1):
    with_fault = off == 0 or (step - 1) % (on + off) < on
    alerts = d.step(fault, *always) if with_fault else d.step(*always)
    alerts_at += [step] * len(alerts)
    if off_at is None and not d.rt.engaged:
      off_at = step
  return alerts_at, off_at


@pytest.mark.parametrize("fault,on,off,ends", FLICKERS)
def test_flickering_fault_steering_alone_ends_past_half_of_a_second(fault, on, off, ends):
  d = _alone()
  alerts_at, off_at = _pattern(d, fault, on, off, 10 * WINDOW)
  if ends is None:
    assert (alerts_at, off_at) == ([], None) and d.rt.engaged and d.rt.active
  else:
    assert (alerts_at, off_at) == ([ends], ends)  # one 'TAKE CONTROL / Always-on Steering Off' at that step, not on again meanwhile
    assert not d.rt.engaged and d.rt.rearm_pending


@pytest.mark.parametrize("fault,on,off,ends", FLICKERS)
def test_flickering_fault_with_cruise_ends_quietly(fault, on, off, ends):
  d = _cruise()
  alerts_at, off_at = _pattern(d, fault, on, off, 10 * WINDOW)
  assert (alerts_at, off_at) == ([], ends)  # quiet with cruise engaged (kova_steerfix_1223b): cruise steers on


def test_two_faults_of_0_3_s_0_2_s_apart_end_it_inside_the_second():
  d = _alone()
  assert d.step(EventName.commIssue, n=30) == []
  assert d.step(n=20) == []
  assert d.step(EventName.commIssue, n=20) == []  # 0.3 + 0.2 s of fault in the last second: 0.5 s, not more
  assert d.rt.engaged and d.rt.active
  assert d.step(EventName.commIssue) == UNAVAILABLE  # 0.71 s: the 51st fault step of the last second
  assert not d.rt.engaged and d.rt.rearm_pending


def test_short_faults_apart_are_held():
  # 0.06 s and 0.12 s faults again and again (0.18 s of each second, the 12/21 and 12/22 kind): held as before
  d = _alone()
  for _ in range(20):
    for name, n in ((EventName.locationdTemporaryError, 6), (None, 44), (EventName.locationdTemporaryError, 12), (None, 38)):
      assert (d.step(name, n=n) if name is not None else d.step(n=n)) == []
  assert d.rt.engaged and d.rt.active and not d.rt.fault_released


def test_a_fault_a_second_back_is_out_of_the_window():
  # 0.4 s fault, 0.6 s clean, 0.4 s fault: never more than 0.4 s of fault in the last second - held
  d = _alone()
  assert d.step(EventName.commIssue, n=40) == []
  assert d.step(n=60) == []
  assert d.step(EventName.commIssue, n=40) == []
  assert d.rt.engaged and d.rt.active


def test_a_clean_step_is_no_fault_whatever_the_window_holds():
  d = _alone()
  assert d.step(EventName.commIssue, n=60) == UNAVAILABLE
  assert d.step(lfa=True) == ENGAGED  # 0.6 s of fault in the last second, none in this step: the LFA turns it on
  assert d.rt.engaged and d.rt.active
  assert d.step(EventName.commIssue) == UNAVAILABLE  # a fault step again: 0.61 s of the last second - off at once by the rule


def test_hold_zero_is_the_old_behavior_with_the_window(monkeypatch):
  # SOFT_FAULT_HOLD_NS 0: one fault step is a fault, a clean step is none (the old behavior)
  monkeypatch.setattr(alr, "SOFT_FAULT_HOLD_NS", 0)
  d = _alone()
  assert d.step() == []
  assert d.step(EventName.commIssue) == UNAVAILABLE
  assert d.step(lfa=True) == ENGAGED
  assert d.rt.engaged and d.rt.active


@pytest.mark.parametrize("gear", ("neutral", "park", "reverse"))
def test_flickering_fault_in_the_gear_pause_counts_the_same_window(gear):
  d = _alone()
  d.cs.gearShifter = gear
  alerts_at, off_at = _pattern(d, EventName.commIssue, 45, 1, 3 * WINDOW, EventName.wrongGear)
  assert (alerts_at, off_at) == ([52], 52)  # paused up to the 51st fault step of the last second, then off with 'TAKE CONTROL'


def test_no_rearm_while_the_flicker_goes_on():
  d = _alone()
  alerts_at, _ = _pattern(d, EventName.locationdTemporaryError, 45, 1, 6 * WINDOW)
  assert alerts_at == [52] and not d.rt.engaged and d.rt.rearm_pending  # each fault step starts the 1 s of normal over
  assert d.step(n=REARM) == []
  assert d.step() == ENGAGED  # 1.01 s after the flicker ends: on again


def test_flickering_fault_with_cruise_quiet_then_the_brake_warns(monkeypatch, tmp_path):
  d = _sd(monkeypatch, tmp_path)
  for step in range(1, 61):
    d.step(EventName.locationdTemporaryError) if (step - 1) % 46 < 45 else d.step()
    names = d.sd.events.names
    assert EventName.alwaysLateralUnavailable not in names and EventName.kovaSteeringFaultOff not in names
    assert d.sd.always_lateral.engaged == (step < 52)
  assert d.sd.AM.current_alert.alert_text_1 == "TAKE CONTROL IMMEDIATELY"  # the stock alert as it is
  for _ in range(30):
    d.step()
  d.cs.brakePressed = True
  assert not d.step(EventName.pedalPressed)
  assert not _steering(d) and EventName.kovaSteeringFaultOff in d.sd.events.names and _alert(d) == WARNING_TEXT


def test_brake_inside_a_flickering_fault_with_cruise_keeps_the_stock_alert_only(monkeypatch, tmp_path):
  # the brake while the stock soft disable is on (its 'TAKE CONTROL IMMEDIATELY' is there): no second warning (2 A rule as it is)
  d = _sd(monkeypatch, tmp_path)
  for step in range(1, 70):
    d.step(EventName.locationdTemporaryError) if (step - 1) % 46 < 45 else d.step()
  assert not d.sd.always_lateral.engaged and d.sd.state_machine.state == State.softDisabling
  d.cs.brakePressed = True
  texts = []
  for _ in range(20):
    assert not d.step(EventName.pedalPressed, EventName.locationdTemporaryError)
    assert EventName.kovaSteeringFaultOff not in d.sd.events.names
    texts.append(d.sd.AM.current_alert.alert_text_1)
  assert not _steering(d) and "TAKE CONTROL IMMEDIATELY" in texts and "TAKE CONTROL" not in texts


# ---- kova_steerfix_1223c 12 C (janpoo 12/23 10:30:22 '12. C'): on again by itself - our 'TAKE CONTROL' still on the screen ends ----
def test_rearmed_only_at_the_step_it_turns_on_by_itself():
  d = _alone()
  d.step(EventName.commIssue, n=HOLD + 1)
  assert not d.rt.rearmed
  for _ in range(REARM):
    d.step()
    assert not d.rt.rearmed
  assert d.step() == ENGAGED and d.rt.rearmed
  d.step()
  assert not d.rt.rearmed


def test_other_ways_on_are_not_rearmed():
  # at the very step it would turn on again by itself: the LFA / a new cruise engagement turn it on - not 'by itself' (12 C: left as is)
  d = _alone()
  d.step(EventName.commIssue, n=HOLD + 1)
  d.step(n=REARM)
  assert d.step(lfa=True) == ENGAGED and d.rt.engaged and not d.rt.rearmed  # the LFA
  d = _alone()
  d.step(EventName.commIssue, n=HOLD + 1)
  d.step(n=REARM)
  d.enabled = True
  d.step()
  assert d.rt.engaged and not d.rt.rearmed  # a new cruise engagement


def _frames_per_step(monkeypatch):
  # one selfdrived step = one 10 ms frame as in the car (100 Hz): the alert times and the runtime steps run together
  monkeypatch.setattr(brake_sound, "STEP_FRAMES", 1)


def _on_screen(d, name):
  entry = d.sd.AM.alerts.get(f"{EVENT_NAME[name]}/{ET.PERMANENT}")
  return entry is not None and entry.active(d.sm.frame)


def _alone_released(monkeypatch, tmp_path):
  d = _sd(monkeypatch, tmp_path, auto_engage=False)
  _alone_sd(d)
  _frames_per_step(monkeypatch)
  for _ in range(HOLD + 1):
    d.step(EventName.commIssue)
  assert not d.sd.always_lateral.engaged and _on_screen(d, EventName.alwaysLateralUnavailable)
  assert _alert(d) == ("TAKE CONTROL", "Always-on Steering Off", AudibleAlert.warningSoft)
  return d


def test_rearm_ends_our_steering_off_so_it_does_not_come_back(monkeypatch, tmp_path):
  # chk_alert_b C: 0.6 s fault with cruise engaged, the brake at 0.91 s ('TAKE CONTROL / Steering Off' 2 s), on again by itself at 1.61 s
  # with cruise off (the engage sound 1 s): before, 'Steering Off' came back after the sound until 2.91 s - now the screen stays empty
  d = _sd(monkeypatch, tmp_path)
  _frames_per_step(monkeypatch)
  for _ in range(60):
    d.step(EventName.locationdTemporaryError)
  for _ in range(30):
    d.step()
  d.cs.brakePressed = True
  assert not d.step(EventName.pedalPressed)
  assert _alert(d) == WARNING_TEXT and _on_screen(d, EventName.kovaSteeringFaultOff)
  for _ in range(REARM - 31):
    assert not d.step(EventName.pedalPressed)
    assert not d.sd.always_lateral.engaged
  assert not d.step(EventName.pedalPressed)  # 1.01 s of normal: on again by itself while the brake is held
  assert d.sd.always_lateral.rearmed and _steering(d)
  assert not _on_screen(d, EventName.kovaSteeringFaultOff)
  assert EventName.kovaSteeringResumed in d.sd.events.names
  assert (d.sd.AM.current_alert.alert_text_1, d.sound()) == ("", AudibleAlert.engage)
  shown = set()
  for _ in range(2 * REARM):
    d.step(EventName.pedalPressed)
    shown.add(d.sd.AM.current_alert.alert_text_2)
  assert "Steering Off" not in shown and _alert(d) == ("", "", AudibleAlert.none)


def test_rearm_standing_still_ends_our_take_control_quietly(monkeypatch, tmp_path):
  d = _alone_released(monkeypatch, tmp_path)
  d.cs.vEgo = d.cs.vEgoCluster = 0.0
  d.cs.standstill = True
  for _ in range(REARM):
    d.step()
  assert _alert(d)[1] == "Always-on Steering Off"  # 1.0 s after: still on the screen (2 s)
  d.step()  # on again by itself, standing: no sound
  assert d.sd.always_lateral.rearmed and EventName.kovaSteeringResumed not in d.sd.events.names
  assert not _on_screen(d, EventName.alwaysLateralUnavailable) and _alert(d) == ("", "", AudibleAlert.none)
  for _ in range(REARM):
    d.step()
    assert _alert(d) == ("", "", AudibleAlert.none)


def test_rearm_with_cruise_keeps_the_stock_alert(monkeypatch, tmp_path):
  d = _sd(monkeypatch, tmp_path)
  _frames_per_step(monkeypatch)
  for _ in range(60):
    d.step(EventName.locationdTemporaryError)
  for _ in range(REARM):
    d.step()
  d.step()  # 1.01 s of normal: on again by itself behind cruise (no sound)
  assert d.sd.always_lateral.rearmed and d.sd.enabled
  for _ in range(30):
    assert d.sd.AM.current_alert.alert_text_1 == "TAKE CONTROL IMMEDIATELY"  # the stock alert of the fault is not ended
    d.step()


def test_lfa_turn_on_keeps_our_take_control_as_before(monkeypatch, tmp_path):
  d = _alone_released(monkeypatch, tmp_path)
  for _ in range(10):
    d.step()
  d.cs.buttonEvents = [car.CarState.ButtonEvent(type=ButtonType.lkas, pressed=True)]
  d.step()
  d.cs.buttonEvents = []
  assert d.sd.always_lateral.engaged and not d.sd.always_lateral.rearmed
  assert _on_screen(d, EventName.alwaysLateralUnavailable) and _alert(d)[1] == "Always-on Steering Off"  # left as it is


def test_new_fault_after_the_rearm_warns_as_usual(monkeypatch, tmp_path):
  d = _alone_released(monkeypatch, tmp_path)
  for _ in range(REARM + 1):
    d.step()
  assert d.sd.always_lateral.rearmed and d.sound() == AudibleAlert.engage
  for _ in range(REARM + 10):
    d.step()
  for _ in range(HOLD + 1):
    d.step(EventName.commIssue)
  assert not d.sd.always_lateral.engaged and EventName.alwaysLateralUnavailable in d.sd.events.names
  assert _alert(d) == ("TAKE CONTROL", "Always-on Steering Off", AudibleAlert.warningSoft)
