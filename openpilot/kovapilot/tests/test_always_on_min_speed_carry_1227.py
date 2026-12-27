"""KOVA kova_minspeed2_1227 (janpoo 2026-12-27 16:20:38 글 1586644964694167596 '1. A 2. B'): cruise ending (the brake) below
'항시 조향 최저 속도' carries the always-on steering on until the car stops (stopped: P, R, N or standing) or reaches the setting + 3 km/h;
the minimum speed counts from the start after that. Cruise engaged again clears it, every start begins without it, the gear, fault and
off rules are as before.
KOVA kova_minspeed2_1227: 브레이크로 크루즈를 끈 주행은 설 때까지 이어 감 → 설 때 쉼 → 출발 20 쉼 → 33 다시 잡음 · 40 에서 끔 = 보통 규칙 ·
크루즈 다시 켬 = 지움 · 기어 N/P 섞임 · 고장·LFA 끔 그대로 · 0 이면 이어 감 없음.
"""
from openpilot.cereal import log
from openpilot.kovapilot.bridges.always_lateral_runtime import AlwaysLateralRuntime
from openpilot.kovapilot.tests.test_always_lateral_runtime import _cp
from openpilot.kovapilot.tests.test_always_on_min_speed_1227 import OFF_EVENTS, Drive

EventName = log.OnroadEvent.EventName


def brake_off(d, kph):
  """cruise engaged at kph, then the brake ends it (the step returns its added events)."""
  d.cs.brakePressed = False
  d.enabled = True
  d.step(kph=kph, n=5)
  assert d.rt.engaged and d.rt.active
  d.enabled = False
  d.cs.brakePressed = True
  return d.step(EventName.pedalPressed, kph=kph)


def test_brake_off_at_20_steers_on_to_the_stop_then_pauses_and_33_takes_it_again():
  d = Drive(30, kph=20.0)
  added = brake_off(d, 20.0)
  assert added == [EventName.alwaysLateralEngaged]  # always-on lateral takes over as at any speed
  assert d.rt.active and not d.rt.paused and d.rt.min_speed_carry  # carried on: no pause at the brake moment
  for kph in (18.0, 15.0, 10.0, 5.0, 2.0, 0.5):  # braking down to a stop: steers on
    added += d.step(kph=kph, n=10)
    assert d.rt.active and not d.rt.paused and d.rt.min_speed_carry, kph
  added += d.step(kph=0.0)  # stopped: the standstill pause, the carry ends
  assert d.rt.paused and not d.rt.active and not d.rt.min_speed_carry and d.rt.engaged
  added += d.step(kph=0.0, n=20)
  assert d.rt.paused
  d.cs.brakePressed = False
  for kph in (3.0, 10.0, 20.0):  # starting again: below 30 the minimum speed pause now
    added += d.step(kph=kph, n=20)
    assert d.rt.paused and not d.rt.active and not d.rt.min_speed_carry, kph
  assert d.step(kph=32.9) == [] and d.rt.paused
  assert d.step(kph=33.01) == [EventName.kovaSteeringResumed] and d.rt.active  # 33: steers again, the short sound
  assert added == [EventName.alwaysLateralEngaged]  # nothing else on the way: no alert, no take control
  assert d.rt.engaged and not d.rt.driver_off


def test_brake_off_at_40_is_the_usual_rule():
  d = Drive(30, kph=40.0)
  assert brake_off(d, 40.0) == [EventName.alwaysLateralEngaged]
  assert d.rt.active and not d.rt.min_speed_carry  # at or above the setting: nothing to carry
  assert d.step(kph=31.0, n=20) == [] and d.rt.active and not d.rt.paused  # 31: steers on
  assert d.step(kph=29.0) == [] and d.rt.paused and not d.rt.active  # 29: pauses (the 1. A rule)
  assert d.step(kph=33.01) == [EventName.kovaSteeringResumed] and d.rt.active


def test_the_carry_ends_at_the_setting_plus_3_and_the_usual_rule_follows():
  d = Drive(30, kph=20.0)
  brake_off(d, 20.0)
  d.cs.brakePressed = False
  assert d.step(kph=25.0, n=20) == [] and d.rt.active and d.rt.min_speed_carry
  assert d.step(kph=32.9) == [] and d.rt.min_speed_carry
  assert d.step(kph=33.01) == [] and d.rt.active and not d.rt.min_speed_carry  # never paused: no sound
  assert d.step(kph=29.9) == [] and d.rt.paused  # the usual rule from now on


def test_cruise_on_again_while_carrying_clears_it():
  d = Drive(30, kph=20.0)
  brake_off(d, 20.0)
  assert d.rt.min_speed_carry
  d.cs.brakePressed = False
  d.enabled = True
  assert d.step(kph=20.0) == [] and not d.rt.min_speed_carry and d.rt.active  # cruise again: cleared
  assert d.step(kph=40.0, n=20) == [] and not d.rt.min_speed_carry
  d.enabled = False
  d.cs.brakePressed = True
  assert d.step(EventName.pedalPressed, kph=40.0) == [EventName.alwaysLateralEngaged] and not d.rt.min_speed_carry  # ended at 40
  d.cs.brakePressed = False
  assert d.step(kph=29.0) == [] and d.rt.paused  # not carried: 29 pauses
  # a new cruise end below the setting carries again
  assert brake_off(d, 20.0) == [EventName.alwaysLateralEngaged] and d.rt.min_speed_carry and d.rt.active


def test_gear_pauses_mix_with_the_carry():
  d = Drive(30, kph=20.0)
  brake_off(d, 20.0)
  d.cs.brakePressed = False
  d.cs.gearShifter = "neutral"
  assert d.step(kph=20.0, n=10) == [] and d.rt.paused  # N: the gear pause as before (and N is stopped: the carry ends)
  assert not d.rt.min_speed_carry
  d.cs.gearShifter = "drive"
  assert d.step(kph=20.0, n=10) == [] and d.rt.paused  # D at 20 after it: the minimum speed pause
  assert d.step(kph=33.01) == [EventName.kovaSteeringResumed] and d.rt.active
  # carried, then P at a stop
  brake_off(d, 20.0)
  assert d.rt.min_speed_carry and d.rt.active
  d.cs.gearShifter = "park"
  assert d.step(kph=0.0, n=5) == [] and d.rt.paused and not d.rt.min_speed_carry
  d.cs.gearShifter = "drive"
  d.cs.brakePressed = False
  assert d.step(kph=10.0, n=10) == [] and d.rt.paused  # the start after it: below 30 pauses
  assert d.rt.engaged and not d.rt.driver_off


def test_a_fault_or_the_lfa_while_carrying_end_it_as_before():
  d = Drive(30, kph=20.0)
  brake_off(d, 20.0)
  assert d.step(EventName.steerUnavailable, kph=20.0) == [EventName.alwaysLateralUnavailable]  # IMMEDIATE_DISABLE: as before
  assert not d.rt.engaged
  assert d.step(kph=20.0) == [] and not d.rt.min_speed_carry  # the next step: nothing to carry
  d = Drive(30, kph=20.0)
  brake_off(d, 20.0)
  assert d.step(kph=20.0, lfa=True) == [EventName.alwaysLateralDisengaged]
  assert not d.rt.engaged and d.rt.driver_off
  assert d.step(kph=20.0) == [] and not d.rt.min_speed_carry


def test_no_take_control_or_off_while_carrying_and_braking_down():
  d = Drive(50, kph=45.0)
  added = brake_off(d, 45.0)
  kph = 45.0
  while kph > 0.0:
    kph = max(0.0, kph - 0.05)
    added += d.step(kph=kph)
  assert not any(name in OFF_EVENTS for name in added)
  assert d.rt.engaged and d.rt.paused and not d.rt.min_speed_carry


def test_setting_0_never_carries_and_every_start_begins_without_it():
  d = Drive(0, kph=20.0)
  assert brake_off(d, 20.0) == [EventName.alwaysLateralEngaged]
  assert d.rt.active and not d.rt.min_speed_carry
  assert AlwaysLateralRuntime(_cp()).min_speed_carry is False
