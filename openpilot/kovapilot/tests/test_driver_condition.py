"""The driver's belt and door (janpoo 11/30 14:54, 14:56, 15:06; kovapilot/engagement/driver_condition.py).

000007b5 75 (4516.05 s): Park, standing still, braking, always-on lateral on and paused for the gear. Unlatching the
driver seatbelt (seatbeltNotLatched, SOFT_DISABLE) turned always-on lateral off with "TAKE CONTROL / Always-on Steering
Off" and warningSoft (the same in 000007b1 5447 s in R and 000007b2 660 s in P). janpoo:
1. the belt and the door together, a driver condition apart from real faults;
2. stopped (P, R, N or standing still): always-on lateral stays on, steering only pauses, no alert, no sound, no text;
   with the belt latched, the door closed and Drive it steers again quietly;
3. driving (Drive and moving): steering and cruise both go on, only the belt (door) warning with a sound, never a
   "TAKE CONTROL" or steering off; a new cruise engagement stays refused (criterion 7);
4. with a real fault at the same moment: "TAKE CONTROL" as before.
"""
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.kovapilot.bridges.always_lateral_runtime import AlwaysLateralRuntime, steering_requested
from openpilot.kovapilot.tests.test_always_lateral_runtime import SM, Drive, _cp
from openpilot.selfdrive.selfdrived.events import EVENTS, ET, Events
from openpilot.selfdrive.selfdrived.state import StateMachine

EN = log.OnroadEvent.EventName
State = log.SelfdriveState.OpenpilotState
AudibleAlert = log.SelfdriveState.AudibleAlert
ALWAYS_LATERAL_ALERTS = (EN.alwaysLateralEngaged, EN.alwaysLateralDisengaged, EN.alwaysLateralUnavailable)
CONDITIONS = ("seatbeltUnlatched", "doorOpen")
# (gear, standstill): stopped is P, R or N, or standing still in Drive
STOPS = (("park", True), ("reverse", True), ("neutral", True), ("drive", True), ("park", False), ("reverse", False))
GEAR_EVENTS = {"park": (EN.wrongGear,), "neutral": (EN.wrongGear,), "reverse": (EN.wrongGear, EN.reverseGear), "drive": ()}
FAULTS = (EN.controlsMismatch, EN.canError, EN.steerUnavailable, EN.commIssue)
TEXTS = {"seatbeltUnlatched": ("Seatbelt Unlatched", "Fasten Your Seatbelt"), "doorOpen": ("Door Open", "Close the Door")}


def _condition_events(cs, steering_engaged):
  from openpilot.kovapilot.engagement.driver_condition import driver_condition_events
  return driver_condition_events(cs, steering_engaged)


def _car_events(cs, steering_engaged, *other):
  # the gear part of car_events.create_common_events and the belt and door part, as selfdrived adds them
  return (*GEAR_EVENTS[str(cs.gearShifter)], *_condition_events(cs, steering_engaged), *other)


def _stop(d, gear, standstill):
  d.cs.gearShifter = gear
  d.cs.standstill = standstill
  d.cs.vEgo = 0.0 if standstill else 1.5


def _alerts(events_names, state=None):
  sm = StateMachine()
  if state is not None:
    sm.state = state
  events = Events()
  for name in events_names:
    events.add(name)
  sm.update(events)
  return [(a.alert_text_1, a.alert_text_2, a.audible_alert) for a in events.create_alerts(sm.current_alert_types, [None] * 6)]


def _on_then_paused(d, gear, standstill, condition):
  d.cruise_engage_then_cancel()
  assert d.rt.engaged and d.rt.active
  _stop(d, gear, standstill)
  setattr(d.cs, condition, True)
  added = d.step(*_car_events(d.cs, d.rt.engaged), n=100)
  return added


@pytest.mark.parametrize("condition", CONDITIONS)
@pytest.mark.parametrize("gear,standstill", STOPS)
def test_stopped_belt_or_door_pauses_without_any_alert(gear, standstill, condition):
  d = Drive()
  assert _on_then_paused(d, gear, standstill, condition) == []
  assert d.rt.engaged and not d.rt.active  # on, steering paused
  # no alert at all from the belt or the door, also from the car events themselves (openpilot not engaged): only what the
  # gear alone shows ("Reverse Gear" in R)
  names = _car_events(d.cs, d.rt.engaged)
  assert EN.alwaysLateralUnavailable not in names
  assert _alerts(names) == _alerts(GEAR_EVENTS[gear])


@pytest.mark.parametrize("condition", CONDITIONS)
@pytest.mark.parametrize("gear,standstill", STOPS)
def test_latched_closed_and_drive_resumes_quietly(gear, standstill, condition):
  d = Drive()
  _on_then_paused(d, gear, standstill, condition)
  setattr(d.cs, condition, False)
  d.cs.gearShifter = "drive"
  assert d.step(*_car_events(d.cs, d.rt.engaged), n=5) == []
  assert d.rt.engaged and d.rt.active  # steers again (controlsd waits for the car to move)
  d.cs.standstill = False
  d.cs.vEgo = 5.0
  assert d.step(*_car_events(d.cs, d.rt.engaged), n=5) == []
  assert d.rt.engaged and d.rt.active


@pytest.mark.parametrize("condition", CONDITIONS)
def test_still_unlatched_in_drive_standing_still_stays_paused_then_steers_with_the_warning_when_moving(condition):
  d = Drive()
  _on_then_paused(d, "park", True, condition)
  d.cs.gearShifter = "drive"
  assert d.step(*_car_events(d.cs, d.rt.engaged), n=20) == []
  assert d.rt.engaged and not d.rt.active
  d.cs.standstill = False
  d.cs.vEgo = 3.0
  names = _car_events(d.cs, d.rt.engaged)
  assert d.step(*names, n=20) == []
  assert d.rt.engaged and d.rt.active
  assert _alerts(names) == [(*TEXTS[condition], AudibleAlert.prompt)]


@pytest.mark.parametrize("condition", CONDITIONS)
def test_driving_always_on_lateral_keeps_steering_and_only_warns(condition):
  d = Drive()
  d.cruise_engage_then_cancel()
  setattr(d.cs, condition, True)
  names = _car_events(d.cs, d.rt.engaged)
  assert d.step(*names, n=1000) == []  # 10 s
  assert d.rt.engaged and d.rt.active
  ss = SimpleNamespace(active=False, alwaysOnLateralDriverOff=d.rt.driver_off, alwaysOnLateralActive=d.rt.active)
  assert steering_requested(ss)
  # the belt (door) warning with a chime, no "TAKE CONTROL", no steering off
  alerts = _alerts(names)
  assert alerts == [(*TEXTS[condition], AudibleAlert.prompt)]
  assert all("TAKE CONTROL" not in a[0] and "Steering Off" not in a[1] for a in alerts)


def _controls_cc(ss, CS):
  """controlsd.state_control with the controllers mocked: the steering and acceleration it asks for."""
  from openpilot.selfdrive.controls import controlsd
  c = object.__new__(controlsd.Controls)
  c.CP = car.CarParams.new_message(steerControlType="angle", openpilotLongitudinalControl=True)
  lp = SimpleNamespace(stiffnessFactor=1.0, steerRatio=14.0, angleOffsetDeg=0.0, roll=0.0)
  model = log.ModelDataV2.new_message()
  model.action.desiredCurvature = 0.001
  sm = {"carState": CS, "vehicleParameters": lp, "longitudinalPlan": SimpleNamespace(aTarget=0.5, shouldStop=False),
        "modelV2": model, "selfdriveState": ss, "onroadEvents": [], "lateralDelay": SimpleNamespace(lateralDelay=0.1),
        "lateralManeuverPlan": None}
  c.sm = MagicMock()
  c.sm.__getitem__.side_effect = sm.__getitem__
  c.sm.valid = {"lateralManeuverPlan": False}
  c.sm.alive = {"modelV2": True}
  c.VM = MagicMock()
  c.VM.calc_curvature.return_value = 0.0
  c.LaC = MagicMock()
  c.LaC.update.return_value = (0.0, 1.5, None)
  c.LoC = MagicMock()
  c.LoC.update.return_value = 0.4
  c.LoC.long_control_state = "pid"
  c.CI = MagicMock()
  c.CI.get_pid_accel_limits.return_value = (-3.5, 2.0)
  c.curvature = c.desired_curvature = 0.0
  c.steer_limited_by_safety = False
  CC, _ = c.state_control()
  return CC, c.LaC.update.call_args.args[0], c.LoC.update.call_args.args[0]


@pytest.mark.parametrize("condition", CONDITIONS)
def test_driving_with_cruise_keeps_steering_and_cruise(condition):
  # selfdrived's order: car events (with openpilot steering), the state machine, always-on lateral; then controlsd
  rt = AlwaysLateralRuntime(_cp())
  machine = StateMachine()
  machine.state = State.enabled
  cs = car.CarState.new_message(gearShifter="drive", vEgo=20.0, vCruise=80.0)
  sm = SM()
  enabled = True
  rt.update(cs, sm, Events(), enabled)  # cruise engaged, steering
  setattr(cs, condition, True)
  for _ in range(1000):  # 10 s, past the 3 s soft disable
    events = Events()
    for name in _car_events(cs, enabled or rt.engaged):
      events.add(name)
    enabled, active = machine.update(events)
    rt.update(cs, sm, events, enabled)
    assert machine.state == State.enabled and enabled and active
    assert not any(name in ALWAYS_LATERAL_ALERTS for name in events.names)
  alerts = [(a.alert_text_1, a.alert_text_2) for a in events.create_alerts(machine.current_alert_types, [None] * 6)]
  assert alerts == [TEXTS[condition]]
  ss = SimpleNamespace(enabled=enabled, active=active, alwaysOnLateralDriverOff=rt.driver_off,
                       alwaysOnLateralActive=rt.active)
  CC, lat_active, long_active = _controls_cc(ss, cs)
  assert CC.latActive and lat_active  # steering commands go on
  assert CC.longActive and long_active  # acceleration commands go on
  assert CC.actuators.accel == pytest.approx(0.4)
  assert CC.actuators.steeringAngleDeg == pytest.approx(1.5)


@pytest.mark.parametrize("condition", CONDITIONS)
@pytest.mark.parametrize("steering_engaged", (False, True))
@pytest.mark.parametrize("moving", (False, True))
def test_no_new_cruise_engagement(condition, steering_engaged, moving):
  cs = car.CarState.new_message(gearShifter="drive", vEgo=10.0 if moving else 0.0, standstill=not moving)
  setattr(cs, condition, True)
  machine = StateMachine()
  events = Events()
  for name in (*_condition_events(cs, steering_engaged), EN.buttonEnable):
    events.add(name)
  enabled, _ = machine.update(events)
  assert not enabled and machine.state == State.disabled
  assert ET.NO_ENTRY in machine.current_alert_types


@pytest.mark.parametrize("condition", CONDITIONS)
def test_no_new_always_on_lateral_with_the_lfa_button(condition):
  d = Drive()
  setattr(d.cs, condition, True)
  assert d.step(*_car_events(d.cs, d.rt.engaged), lfa=True) == []
  assert not d.rt.engaged


@pytest.mark.parametrize("condition", CONDITIONS)
@pytest.mark.parametrize("fault", FAULTS)
@pytest.mark.parametrize("gear,standstill", (("park", True), ("drive", True), ("drive", False)))
def test_a_real_fault_at_the_same_time_still_warns(gear, standstill, condition, fault):
  d = Drive()
  d.cruise_engage_then_cancel()
  if standstill:
    _stop(d, gear, standstill)
  setattr(d.cs, condition, True)
  assert d.step(*_car_events(d.cs, d.rt.engaged, fault)) == [EN.alwaysLateralUnavailable]
  assert not d.rt.engaged


@pytest.mark.parametrize("condition", CONDITIONS)
def test_engaged_cruise_standing_still_disengages_as_before(condition):
  # stopped the car events stay doorOpen and seatbeltNotLatched: engaged cruise standing still in Drive disengages
  # with the openpilot alert (not changed), always-on lateral stays on and paused
  rt = AlwaysLateralRuntime(_cp())
  machine = StateMachine()
  machine.state = State.enabled
  cs = car.CarState.new_message(gearShifter="drive", vEgo=0.0, standstill=True)
  sm = SM()
  rt.update(cs, sm, Events(), True)
  setattr(cs, condition, True)
  events = Events()
  for name in _car_events(cs, True):
    events.add(name)
  enabled, _ = machine.update(events)
  rt.update(cs, sm, events, enabled)
  assert machine.state == State.softDisabling
  assert rt.engaged and not rt.active
  assert EN.alwaysLateralUnavailable not in events.names


def test_event_definitions():
  from openpilot.kovapilot.engagement.driver_condition import DRIVER_CONDITIONS, stopped
  for field, stopped_event, driving_event in DRIVER_CONDITIONS:
    assert ET.SOFT_DISABLE in EVENTS[stopped_event] and ET.NO_ENTRY in EVENTS[stopped_event]  # openpilot's own
    assert set(EVENTS[driving_event]) == {ET.PERMANENT, ET.NO_ENTRY}  # no disable type
    alert = EVENTS[driving_event][ET.PERMANENT]
    assert (alert.alert_text_1, alert.alert_text_2) == TEXTS[field]
    assert alert.audible_alert == AudibleAlert.prompt
    assert alert.alert_status == log.SelfdriveState.AlertStatus.userPrompt
  for gear in ("park", "reverse", "neutral"):
    assert stopped(car.CarState.new_message(gearShifter=gear, vEgo=3.0))
  assert stopped(car.CarState.new_message(gearShifter="drive", standstill=True))
  assert not stopped(car.CarState.new_message(gearShifter="drive", vEgo=0.5))


def test_car_events_pick_by_motion_and_steering():
  from openpilot.selfdrive.car.car_events import CarEvents
  ce = CarEvents(car.CarParams.new_message(brand="hyundai", carFingerprint="HYUNDAI_IONIQ_9", openpilotLongitudinalControl=True))
  cs = car.CarState.new_message(gearShifter="drive", vEgo=15.0, seatbeltUnlatched=True, doorOpen=True, canValid=True,
                                cruiseState={"available": True})
  cc = car.CarControl.new_message()
  names = ce.update(cs, cs, cc, True).names
  assert EN.seatbeltUnlatchedDriving in names and EN.doorOpenDriving in names
  assert EN.seatbeltNotLatched not in names and EN.doorOpen not in names
  names = ce.update(cs, cs, cc, False).names  # openpilot not steering: openpilot's own events
  assert EN.seatbeltNotLatched in names and EN.doorOpen in names
  cs.standstill = True
  names = ce.update(cs, cs, cc, True).names
  assert EN.seatbeltNotLatched in names and EN.doorOpen in names


def test_korean_texts():
  from pathlib import Path
  from openpilot.selfdrive.ui.onroad import alert_renderer
  from openpilot.selfdrive.ui.translations.potools import parse_po
  from openpilot.system.ui.lib.multilang import TRANSLATIONS_DIR
  _, entries = parse_po(Path(str(TRANSLATIONS_DIR)) / "app_ko.po")
  ko = {entry.msgid: entry.msgstr for entry in entries}
  assert [ko[t] for t in TEXTS["seatbeltUnlatched"]] == ["안전벨트 풀림", "안전벨트를 매세요"]
  assert [ko[t] for t in TEXTS["doorOpen"]] == ["문 열림", "문을 닫으세요"]
  _, entries = parse_po(Path(str(TRANSLATIONS_DIR)) / "app.pot")
  pot = {entry.msgid for entry in entries}
  assert all(t in pot for texts in TEXTS.values() for t in texts)
  assert alert_renderer.TRANSLATED_ALERT_EVENTS["seatbeltUnlatchedDriving"] == TEXTS["seatbeltUnlatched"]
  assert alert_renderer.TRANSLATED_ALERT_EVENTS["doorOpenDriving"] == TEXTS["doorOpen"]
