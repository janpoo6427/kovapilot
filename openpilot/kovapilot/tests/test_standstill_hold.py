"""Standstill hold (kova_hillhold_fix_1201, janpoo 12/01 08:26/08:31/08:35): comma keeps the standing car from rolling back
on an uphill whatever the cruise state, hands over to the driver or the car at once, and lets go on the accelerator or the
planner's start once the drive force can hold the slope (opendbc keeps StopReq until then)."""
import math
from types import SimpleNamespace

from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.car.structs import car

from openpilot.kovapilot.engagement.pedal_resume import SOFT_HOLD_BRAKE_NS
from openpilot.kovapilot.longitudinal.standstill_hold import (GAS_RELEASE_NS, GO_CONFIRM_NS, HOLD_MIN_PITCH_DEG,
                                                              SOFT_ENGAGE_WINDOW_NS, StandstillHold, StandstillHoldInputs,
                                                              hold_available, hold_inputs, pitch_deg)
from openpilot.kovapilot.tests.test_pedal_resume import Driver

FRAME_NS = 10_000_000
UPHILL = 10.2   # 7ba segment 2, 20:37:24
FLAT = -1.5     # 7b5 engaged stops (-1 ~ -3 degrees)


class Car:
  def __init__(self, **kwargs):
    self.hold = StandstillHold()
    self.now = 0
    self.values = {"drive": True, "pitch_deg": UPHILL, "v_ego": 0.0, "a_ego": 0.0, "standstill": True,
                   "rolling_backward": False, "brake_pressed": False, "gas_pressed": False, "oem_hold": False,
                   "parking_brake": False, "enabled": False, "long_active": False, "stopping": False, "accel": 0.0,
                   "has_lead": False}
    self.values.update(kwargs)

  def step(self, **kwargs):
    self.now += FRAME_NS
    self.values.update(kwargs)
    return self.hold.update(StandstillHoldInputs(now_ns=self.now, **self.values))

  def frames(self, n, **kwargs):
    return [self.step(**kwargs) for _ in range(n)]


# --- when it holds ---------------------------------------------------------------------------------------------------

def test_cruise_off_uphill_stop_holds():
  # MAIN off or no cruise at all: the 20:37:24 scene (no pedal, +10.2 degrees, the car stops and rolls back)
  car = Car(standstill=False, v_ego=1.5, a_ego=-1.0)
  assert not car.step()
  assert car.step(v_ego=0.4)               # stopping, before it rolls back
  assert all(car.frames(1000, v_ego=0.0, standstill=True, a_ego=0.0))  # 10 s: comma does not let go by itself


def test_standby_and_engaged_uphill_stop_hold():
  # standby (MAIN on, not engaged)
  assert Car(enabled=False).step()
  # engaged and longcontrol stopping
  assert Car(enabled=True, long_active=True, stopping=True).step()
  # engaged while the planner drives (not stopping): the planner's, unless the car rolls back
  car = Car(enabled=True, long_active=True, stopping=False, accel=0.3, standstill=False, v_ego=0.4, a_ego=-0.3)
  assert not car.step()
  assert car.step(rolling_backward=True)


def test_rolling_back_holds_at_once():
  assert Car(standstill=False, v_ego=0.1, rolling_backward=True).step()


def test_flat_ground_does_not_hold():
  for pitch in (FLAT, 0.0, HOLD_MIN_PITCH_DEG - 0.1, -8.0, math.nan):
    car = Car(pitch_deg=pitch)
    assert not any(car.frames(100)), pitch
    assert not any(car.frames(100, rolling_backward=True)), pitch
  assert Car(pitch_deg=HOLD_MIN_PITCH_DEG).step()


def test_no_hold_while_driving_on():
  assert not Car(standstill=False, v_ego=2.0, a_ego=-0.5).step()   # faster than the stopping speed
  assert not Car(standstill=False, v_ego=0.4, a_ego=0.2).step()    # slow but not slowing down (creeping up)


def test_nobody_else_holding():
  for handoff in ({"brake_pressed": True}, {"oem_hold": True}, {"parking_brake": True}, {"gas_pressed": True},
                  {"drive": False}):
    assert not any(Car(**handoff).frames(50)), handoff


# --- when it lets go -------------------------------------------------------------------------------------------------

def test_brake_and_gears_hand_over_at_once():
  for handoff in ({"brake_pressed": True}, {"drive": False}, {"oem_hold": True}, {"parking_brake": True}):
    car = Car()
    assert all(car.frames(20))
    assert not car.step(**handoff), handoff


def test_brake_release_holds_again():
  car = Car()
  assert car.step()
  assert not any(car.frames(100, brake_pressed=True))
  assert car.step(brake_pressed=False)


def test_accelerator_lets_go_after_the_drive_force_builds():
  car = Car()
  assert all(car.frames(10))
  held = car.frames(GAS_RELEASE_NS // FRAME_NS + 1, gas_pressed=True)
  assert all(held[:-1]) and not held[-1]
  # the driver keeps pressing: no new hold while the accelerator is pressed
  assert not any(car.frames(50, gas_pressed=True, rolling_backward=True))


def test_accelerator_release_before_the_hold_lets_go_keeps_holding():
  car = Car()
  car.step()
  assert all(car.frames(GAS_RELEASE_NS // FRAME_NS // 2, gas_pressed=True))
  assert all(car.frames(GAS_RELEASE_NS // FRAME_NS, gas_pressed=False))


def test_planner_start_lets_go_after_go_confirm():
  car = Car(enabled=True, long_active=True, stopping=True)
  assert all(car.frames(100))
  frames = car.frames(GO_CONFIRM_NS // FRAME_NS + 1, stopping=False, accel=0.5)
  assert all(frames[:-1]) and not frames[-1]
  # a short start (longcontrol back to stopping within 0.2 s) keeps holding (no StopReq flicker)
  car = Car(enabled=True, long_active=True, stopping=True)
  car.step()
  assert all(car.frames(GO_CONFIRM_NS // FRAME_NS - 5, stopping=False, accel=0.1))
  assert all(car.frames(50, stopping=True, accel=-0.5))


def test_no_timeout_for_long_stops():
  # door open, 10 min stop: comma does not let go first, the car sets the parking brake and comma follows it
  car = Car()
  assert all(car.frames(60_000))
  assert not car.step(parking_brake=True)


# --- soft hold (decision 1 A, flat ground too) -----------------------------------------------------------------------

def soft_car(**kwargs):
  values = {"pitch_deg": FLAT, **kwargs}
  car = Car(**values)
  assert not any(car.frames(100, brake_pressed=True))
  released = car.frames(30, brake_pressed=False)   # released, pedal resume waits for panda
  assert all(released) if values["pitch_deg"] >= HOLD_MIN_PITCH_DEG and not values.get("oem_hold") else not any(released)
  return car


def test_soft_hold_after_the_brake_stop_until_the_accelerator():
  car = soft_car()
  assert car.step(enabled=True, long_active=True, stopping=False, accel=0.8)   # planner wants to go, no lead
  assert all(car.frames(1000))                                                  # stays standing
  assert not car.step(gas_pressed=True)                                         # flat: lets go at the accelerator


def test_soft_hold_follows_a_lead_that_drives_off():
  car = soft_car()
  assert car.step(enabled=True, long_active=True, stopping=True, accel=-0.5, has_lead=True)
  assert all(car.frames(100))
  frames = car.frames(GO_CONFIRM_NS // FRAME_NS + 1, stopping=False, accel=0.5)
  assert all(frames[:-1]) and not frames[-1]


def test_soft_hold_only_right_after_the_brake_release():
  car = soft_car()
  car.frames(SOFT_ENGAGE_WINDOW_NS // FRAME_NS)
  assert not car.step(enabled=True, long_active=True, accel=0.8)
  # engaged without a brake release (button, accelerator): the planner's
  car = Car(pitch_deg=FLAT)
  assert not car.step(enabled=True, long_active=True, accel=0.8)


def test_soft_hold_ends_with_a_cancel_and_on_brake():
  car = soft_car()
  assert car.step(enabled=True, long_active=True, accel=0.8)
  assert not car.step(enabled=False, long_active=False, accel=0.0)
  car = soft_car()
  assert car.step(enabled=True, long_active=True, accel=0.8)
  assert not car.step(brake_pressed=True)


def test_soft_hold_on_an_uphill_waits_for_the_drive_force():
  car = soft_car(pitch_deg=UPHILL)
  assert car.step(enabled=True, long_active=True, accel=0.8)
  held = car.frames(GAS_RELEASE_NS // FRAME_NS + 1, gas_pressed=True, long_active=False)
  assert all(held[:-1]) and not held[-1]


def test_soft_hold_not_with_auto_hold():
  car = soft_car(oem_hold=True)
  assert not car.step(enabled=True, long_active=True, accel=0.8)


# --- pedal resume soft hold start, availability ----------------------------------------------------------------------

def test_pedal_resume_soft_hold_start():
  stopped = {"v_ego": 0.0, "v_ego_cluster": 0.0}
  driver = Driver(**stopped)
  frames = SOFT_HOLD_BRAKE_NS // FRAME_NS + 2
  assert not any(driver.hold(frames, brake_pressed=True))
  assert driver.step()
  # a short stop with the brake (tap): no start without a close lead, as before
  assert not Driver(**stopped).brake_tap()
  # the wheel limit and the AUTO HOLD / parking brake still block it
  driver = Driver(**stopped, steering_angle_deg=80.0)
  assert not any(driver.hold(frames, brake_pressed=True))
  assert not driver.step()
  driver = Driver(**stopped, hold=True)
  assert not any(driver.hold(frames, brake_pressed=True))
  assert not driver.step()
  # held while rolling: not a stop
  driver = Driver(v_ego=3.0, v_ego_cluster=3.0)
  assert not any(driver.hold(frames, brake_pressed=True, v_ego=3.0, v_ego_cluster=3.0))
  assert driver.step(v_ego=0.0, v_ego_cluster=0.0) is False


def test_hold_available_and_pitch():
  CP = SimpleNamespace(brand="hyundai", flags=HyundaiFlags.CANFD | HyundaiFlags.CANFD_ANGLE_STEERING,
                       openpilotLongitudinalControl=True)
  assert hold_available(CP)
  assert not hold_available(SimpleNamespace(**{**vars(CP), "openpilotLongitudinalControl": False}))
  assert not hold_available(SimpleNamespace(**{**vars(CP), "flags": HyundaiFlags.CANFD}))
  assert not hold_available(SimpleNamespace(**{**vars(CP), "brand": "toyota"}))
  assert math.isclose(pitch_deg([0.0, math.radians(10.2), 0.0]), 10.2)
  assert math.isnan(pitch_deg([]))
  assert math.isnan(pitch_deg([0.0, math.nan, 0.0]))


def test_hold_inputs_from_car_state_and_car_control():
  # controlsd's inputs from the cereal messages (the new carState fields come from opendbc's car.capnp)
  CS = car.CarState.new_message(gearShifter="drive", vEgo=0.1, aEgo=-0.3, standstill=False, kovaRollingBackward=True,
                                brakePressed=False, gasPressed=False, brakeHoldActive=False, parkingBrake=False)
  CC = car.CarControl.new_message(enabled=False, longActive=False)
  CC.orientationNED = [0.0, math.radians(UPHILL), 0.0]
  i = hold_inputs(123, CS, CC, stopping=False, has_lead=False)
  assert i.now_ns == 123 and i.drive and i.rolling_backward and not i.oem_hold and not i.parking_brake
  assert math.isclose(i.pitch_deg, UPHILL, abs_tol=1e-4) and math.isclose(i.v_ego, 0.1, abs_tol=1e-6)  # float32 fields
  assert StandstillHold().update(i)
  CC.kovaStandstillHold = True
  assert CC.kovaStandstillHold
  for gear in ("park", "reverse", "neutral"):
    assert not hold_inputs(0, car.CarState.new_message(gearShifter=gear), CC, stopping=False, has_lead=False).drive
  # no calibrated pitch yet: never an uphill hold
  assert math.isnan(hold_inputs(0, CS, car.CarControl.new_message(), stopping=False, has_lead=False).pitch_deg)
  held = car.CarState.new_message(gearShifter="drive", brakeHoldActive=True, parkingBrake=True)
  i = hold_inputs(0, held, CC, stopping=True, has_lead=True)
  assert i.oem_hold and i.parking_brake and i.stopping and i.has_lead
