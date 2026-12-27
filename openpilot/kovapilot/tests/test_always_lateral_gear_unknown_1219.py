"""Always-on lateral over the short unknown gear of the lever between two positions (kova_sorrev_1219, janpoo 12/19 15:23 'A').

12/19 Sorento (comma-8ed5e198, master-jh 61126d615), drive 00000041--2697d693a6 segment 2 (rlog, 100 Hz): braking at 0.13 m/s with
always-on lateral on and openpilot off, the driver moved the lever D, N, R, P. Between two positions LVR12 CF_Lvr_Gear read 14 (not in
hyundai_can.dbc VAL_ 871) for one frame, carState gearShifter unknown with wrongGear (SOFT_DISABLE): at t+139.464 that turned always-on
lateral off with "TAKE CONTROL | Always-on Steering Off" (alwaysLateralUnavailable). janpoo A: the short unknown is the gear change too,
a pause like N, P or R, up to GEAR_UNKNOWN_PAUSE_NS (0.5 s, 50 steps of 10 ms) in a row; longer it is a fault as before, and a real
fault at the same moment still warns at once.

KOVA kova_sorrev_1219: 레버 칸 사이 짧은 기어 모름(0.5초 안) = 기어 바꾸는 중(조용히 쉼), 넘거나 다른 고장이 같이면 지금처럼 'TAKE CONTROL'.
"""
import pytest

from openpilot.cereal import log
from openpilot.kovapilot.bridges import always_lateral_runtime as alr
from openpilot.kovapilot.tests.test_always_lateral_runtime import Drive
from openpilot.kovapilot.tests.test_tesla_always_lateral_1210 import TAKE_CONTROL, _alone
from openpilot.selfdrive.selfdrived.events import EVENTS, ET

EventName = log.OnroadEvent.EventName
# the gear part of selfdrive/car/car_events.py create_common_events, as selfdrived adds it
GEAR_EVENTS = {"drive": (), "neutral": (EventName.wrongGear,), "reverse": (EventName.wrongGear, EventName.reverseGear),
               "park": (EventName.wrongGear,), "unknown": (EventName.wrongGear,)}
FAULTS = (EventName.controlsMismatch, EventName.canError, EventName.commIssue, EventName.steerUnavailable)
PAUSE_STEPS = alr.GEAR_UNKNOWN_PAUSE_NS // alr.STEP_NS
# the lever as in the drive (carState frames): unknown one frame between D, N (6), R (9) and P
DRIVE_TO_PARK = (("unknown", 1), ("neutral", 6), ("unknown", 1), ("reverse", 9), ("unknown", 1), ("park", 30))
PARK_TO_DRIVE = (("unknown", 1), ("reverse", 9), ("unknown", 1), ("neutral", 6), ("unknown", 1))


def _gear(d, gear, *events, n=1):
  d.cs.gearShifter = gear
  return d.step(*GEAR_EVENTS[gear], *events, n=n)


def _braking_slow():
  # always-on lateral on, openpilot off, braking at walking speed (the drive before t+139.462)
  d = Drive()
  d.cruise_engage_then_cancel()
  d.cs.brakePressed = True
  d.cs.vEgo = 0.13
  assert d.step(EventName.pedalPressed, n=30) == []
  assert d.rt.engaged and d.rt.active
  return d


def test_constants():
  assert alr.GEAR_UNKNOWN_PAUSE_NS == 500_000_000  # 0.5 s
  assert alr.STEP_NS == 10_000_000 and PAUSE_STEPS == 50  # one step per carState (100 Hz)
  assert ET.SOFT_DISABLE in EVENTS[EventName.wrongGear]  # the unknown gear's own event is a disable type


def test_00000041_lever_d_n_r_p_and_back_pauses_quietly():
  # a: D -> unknown -> N -> unknown -> R -> unknown -> P: no alert, paused all the way
  d = _braking_slow()
  for gear, n in DRIVE_TO_PARK:
    assert _gear(d, gear, EventName.pedalPressed, n=n) == [], gear
    assert d.rt.engaged and d.rt.paused and not d.rt.active, gear
  # P -> unknown -> R -> unknown -> N -> unknown -> D: steering again without a new request and without an alert
  for gear, n in PARK_TO_DRIVE:
    assert _gear(d, gear, EventName.pedalPressed, n=n) == [], gear
    assert d.rt.engaged and d.rt.paused and not d.rt.active, gear
  assert _gear(d, "drive", EventName.pedalPressed) == []
  assert d.rt.engaged and d.rt.active and not d.rt.paused
  d.cs.brakePressed = False
  d.cs.vEgo = 5.0
  assert _gear(d, "drive", n=50) == []
  assert d.rt.engaged and d.rt.active


@pytest.mark.parametrize("slow", [True, False])
def test_unknown_half_a_second_pauses_longer_turns_it_off_once(slow):
  # b: 50 steps (0.5 s) in a row pause quietly; the 51st is a lost gear signal: off with "TAKE CONTROL" once, as before
  d = _braking_slow() if slow else Drive()
  if not slow:
    d.cruise_engage_then_cancel()
  extra = (EventName.pedalPressed,) if slow else ()
  assert _gear(d, "unknown", *extra, n=PAUSE_STEPS) == []
  assert d.rt.engaged and d.rt.paused and not d.rt.active
  assert _gear(d, "unknown", *extra) == [EventName.alwaysLateralUnavailable]
  assert not d.rt.engaged and not d.rt.active
  assert _gear(d, "unknown", *extra, n=50) == []
  # needs a new request, as before
  assert _gear(d, "drive", *extra, n=50) == []
  assert not d.rt.engaged and not d.rt.active


def test_a_known_gear_starts_the_count_over():
  # the lever: unknown frames with a position in between each start from 0 (N, R, P and D all reset it)
  d = _braking_slow()
  for gear in ("neutral", "reverse", "park", "drive"):
    assert _gear(d, "unknown", EventName.pedalPressed, n=PAUSE_STEPS) == []
    assert _gear(d, gear, EventName.pedalPressed) == []
    assert d.rt.engaged
  assert d.rt.active


@pytest.mark.parametrize("fault", FAULTS)
def test_unknown_with_a_real_fault_warns_at_once(fault):
  # c: a real fault (SOFT_DISABLE or IMMEDIATE_DISABLE) at the same moment: off with "TAKE CONTROL" at once, as before
  assert ET.SOFT_DISABLE in EVENTS[fault] or ET.IMMEDIATE_DISABLE in EVENTS[fault]
  d = _braking_slow()
  # KOVA kova_steerfix_1223 (janpoo 12/23 07:47:24 '1. A', 07:55:18 'A'): a SOFT_DISABLE fault counts after 0.5 s in a row - it lasts
  # that long first, the asserted step is the one past 0.5 s. KOVA: SOFT 오류는 0.5초 넘게 이어 줌(그다음 걸음이 끄는 걸음)
  if ET.SOFT_DISABLE in EVENTS[fault]:
    d.step(EventName.pedalPressed, fault, n=alr.SOFT_FAULT_HOLD_NS // alr.STEP_NS)
  assert _gear(d, "unknown", EventName.pedalPressed, fault) == [EventName.alwaysLateralUnavailable]
  assert not d.rt.engaged


def test_unknown_with_driver_monitoring_lockout_or_panda_refusing_warns_at_once():
  d = _braking_slow()
  d.sm["driverMonitoringState"].lockout = True
  assert _gear(d, "unknown", EventName.pedalPressed) == [EventName.alwaysLateralUnavailable]
  d = Drive()
  d.cruise_engage_then_cancel()
  d.panda(100)
  d.panda(200)  # panda refused our steering in the interval before too
  d.sm["pandaStates"][0].safetyTxBlocked = 300
  d.sm.updated["pandaStates"] = True
  assert _gear(d, "unknown") == [EventName.alwaysLateralUnavailable]


def test_driving_one_unknown_frame_pauses_one_step_quietly():
  # d: driving in D, the gear signal jumps for one frame: no alert, steering again at the next step
  d = Drive()
  d.cruise_engage_then_cancel()
  assert d.step(n=20) == []
  assert _gear(d, "unknown") == []
  assert d.rt.engaged and d.rt.paused and not d.rt.active
  assert _gear(d, "drive") == []
  assert d.rt.engaged and d.rt.active
  assert d.step(n=50) == []


def test_off_stays_off_quietly():
  # e: always-on lateral off: an unknown gear neither turns it on nor warns
  d = Drive()
  assert _gear(d, "unknown", n=PAUSE_STEPS + 10) == []
  assert _gear(d, "drive", n=10) == []
  assert not d.rt.engaged and not d.rt.active
  # turned off by the driver (LFA button): the same, and the LFA press during the unknown gear is refused (wrongGear NO_ENTRY)
  d = Drive()
  d.cruise_engage_then_cancel()
  assert d.step(lfa=True) == [EventName.alwaysLateralDisengaged]
  assert _gear(d, "unknown") == []
  d.cs.gearShifter = "unknown"
  assert d.step(EventName.wrongGear, lfa=True) == []
  assert _gear(d, "drive", n=10) == []
  assert not d.rt.engaged


def test_constant_zero_is_the_old_behavior(monkeypatch):
  # f: GEAR_UNKNOWN_PAUSE_NS = 0 gives the 61126d615 behavior: the drive's lever warns once at the first unknown frame
  monkeypatch.setattr(alr, "GEAR_UNKNOWN_PAUSE_NS", 0)
  # KOVA kova_steerfix_1223 (janpoo 12/23 07:47:24 '1. A', 07:55:18 'A'): the unknown frame's wrongGear (SOFT_DISABLE) counts after 0.5 s
  # now - the 61126d615 behavior is both constants at 0 (SOFT_FAULT_HOLD_NS = 0: one step is a fault, as then)
  # KOVA: 그 판 동작 = 두 상수 모두 0(SOFT 한 걸음 = 오류)
  monkeypatch.setattr(alr, "SOFT_FAULT_HOLD_NS", 0)
  monkeypatch.setattr(alr, "FAULT_REARM_NS", 0)  # KOVA kova_steerfix_1223 (janpoo 12/23 10:00:03 '11. A'): no turning on again then
  d = _braking_slow()
  alerts = []
  for gear, n in DRIVE_TO_PARK:
    alerts += _gear(d, gear, EventName.pedalPressed, n=n)
  assert alerts == [EventName.alwaysLateralUnavailable]
  assert not d.rt.engaged


def test_cruise_engaged_unknown_is_the_gear_change_too():
  # openpilot engaged: its own alerts apply (wrongGear, stock); always-on lateral adds none and pauses over the unknown like N,
  # so it still steers back in Drive after openpilot ended in N (before: the unknown frame disarmed it without an alert)
  d = Drive()
  d.enabled = True
  assert d.step() == []
  assert _gear(d, "unknown") == []
  assert d.rt.engaged and d.rt.paused
  assert _gear(d, "neutral", n=10) == []
  d.enabled = False
  assert _gear(d, "neutral", n=10) == []
  assert _gear(d, "unknown") == []
  assert _gear(d, "drive") == []
  assert d.rt.engaged and d.rt.active


def test_tesla_n_or_p_fast_still_ends_after_the_unknown_frame():
  # the Tesla HW4.5 end (N or P at 2.5 m/s or more) is unchanged: the unknown frame before it only pauses
  d = _alone()
  d.cs.vEgo = 3.0
  assert _gear(d, "unknown") == []
  assert d.rt.engaged and d.rt.paused
  assert _gear(d, "neutral") == TAKE_CONTROL
  assert not d.rt.engaged
