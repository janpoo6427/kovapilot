"""KOVA kova_laneturn_1231 (janpoo 12/30 12:41:01 글 1587676860186238998 '1. A 2. 승인', 12/31 07:08:47 글 1587955641354293329 'B'):
the Lane Turn state machine (kovapilot/lateral/lane_turn.py LaneTurnModeld.update) at the model rate, called as modeld calls it
(after DesireHelper, before NavBlinker.update), with the real NavBlinker (the automatic turn signal and its _stopped_steering), the
real AutoLaneChange.opposite_steer judgement and the TMAP navigation of test_auto_blinker: on, kept, ended, locked and the reasons.
Not checked: whether the model turns with it (no car, no replay). KOVA: Lane Turn 상태 기계(모델 장마다) — 켬·유지·끝·막음·까닭.
"""
import types
from types import SimpleNamespace

import numpy as np

from openpilot.cereal import log
from openpilot.kovapilot.lateral.auto_lane_change import AutoLaneChange
from openpilot.kovapilot.lateral.lane_turn import LaneTurnModeld
from openpilot.kovapilot.navigation.nav_blinker import LEFT, MODE_OFF, NAVIGATION_TIMEOUT_NS, RIGHT
from openpilot.kovapilot.tests.test_auto_blinker import FRAME_NS, SM, TS, World, navigation

LCS, LCD = log.LaneChangeState, log.LaneChangeDirection


def fake_model(n=132):
  """The input form of the driving models (desire [1, 8], state_desire_q [n, 1, 8]) and the desire record."""
  return SimpleNamespace(input_shapes={"desire": ((1, 8), "float32"), "state_desire_q": ((n, 1, 8), "float32")},
                         prev_desire=np.zeros(8, np.float32))


class Turn(World):
  """test_auto_blinker.World + LaneTurnModeld: 20 km/h in Drive, steering on, cruise cell 'on', TMAP left turn 80 m ahead, the
  automatic turn signal off (MODE_OFF: the lamp is the driver's stalk) unless mode is given. move: the guide distance follows
  the wheel distance (off: it stays, for the exact distance edges)."""

  def __init__(self, mode=MODE_OFF, setting=1, cruise="on", model=None):
    super().__init__(mode=mode)
    self.lamp = mode != MODE_OFF
    self.lt = LaneTurnModeld(None, None, setting=setting)
    self.model = model or fake_model()
    self.cs.vEgo, self.cs.leftBlindspot, self.cs.rightBlindspot = 20 / 3.6, False, False
    self.kss = SimpleNamespace(laneTurnCruise=cruise, active=True, alwaysOnLateralDriverOff=False, alwaysOnLateralActive=False)
    self.kss_age, self.valid, self.move = 0, True, False
    self.nav = navigation(12, 80.0)
    self.dh = SimpleNamespace(lane_change_state=LCS.off)
    self.alc = SimpleNamespace(CS=self.cs)
    self.alc.opposite_steer = types.MethodType(AutoLaneChange.opposite_steer, self.alc)
    self.meta, self.sent, self.small = SimpleNamespace(), [], None

  def step(self, n=1, nav=True):
    for _ in range(n):
      self.now += FRAME_NS
      if nav:
        self.nav_ns = self.now
        if self.move and self.nav.current.valid and self.nav.current.distanceM > 0:
          self.nav.current.distanceM = max(0.0, self.nav.current.distanceM - self.cs.vEgo * 0.05)
      inputs = {"desire_pulse": np.zeros(8, np.float32)}
      self.lt.before_run(self.model, self.small, inputs)
      self.sent.append(inputs["desire_pulse"].copy())
      if hasattr(self.model, "run"):  # test_laneturn_memory_1231.Model: the pulse rule and the memory of a model
        self.model.run(inputs)
      self.cc.orientationNED = [0.0, 0.0, 0.0]
      sm = SM({"carState": self.cs, "carControl": self.cc, "selfdriveState": self.ss, "kovaSelfdriveState": self.kss,
               "kovaNavigation": self.nav}, {"kovaNavigation": self.nav_ns, "kovaSelfdriveState": self.now - self.kss_age})
      sm.valid = {"kovaSelfdriveState": self.valid}
      driver_cs = self.nb.driver_blinkers(self.cs)
      self.lt.update(sm, SimpleNamespace(desireState=[0.0] * 8), self.meta, self.dh, self.nb, self.alc, driver_cs, self.now)
      self.signal = self.nb.update(sm, self.now, self.dh.lane_change_state, LCD.none)
      if self.lamp:
        self.cs.leftBlinker, self.cs.rightBlinker = self.signal == TS.left, self.signal == TS.right
    return self.lt.side

  def record(self):
    return self.meta.laneTurnDirection, self.meta.laneTurnState, self.meta.laneTurnReason


def left_on(**kw):
  """A Turn with the driver's left stalk on: on (left) at the first frame."""
  w = Turn(**kw)
  w.cs.leftBlinker = True
  assert w.step() == LEFT and w.record() == ("left", "active", "on_lever")
  return w


def test_desire_numbers_are_turn_left_1_and_turn_right_2():
  assert (log.Desire.turnLeft, log.Desire.turnRight) == (1, 2)
  w = left_on()
  w.step()
  assert w.sent[-1].tolist() == [0, 1, 0, 0, 0, 0, 0, 0]  # the next model frame gets turnLeft
  w = Turn()
  w.nav = navigation(13, 80.0)
  w.cs.rightBlinker = True
  assert w.step() == RIGHT and w.step() == RIGHT and w.sent[-1].tolist() == [0, 0, 1, 0, 0, 0, 0, 0]


def test_speed_edges_in_kmh():
  for kph, on in ((24.9, True), (25.0, False)):
    w = Turn()
    w.cs.vEgo, w.cs.leftBlinker = kph / 3.6, True
    assert (w.step() == LEFT) is on, kph
  w = left_on()
  w.cs.vEgo = 28.0 / 3.6
  assert w.step(20) == LEFT
  w.cs.vEgo = 28.1 / 3.6
  assert w.step() is None and w.record() == ("none", "clearing", "speed")


def test_hazard_and_the_other_side_end_it_or_keep_it_off():
  w = Turn()
  w.cs.leftBlinker = w.cs.rightBlinker = True  # both lamps (hazard)
  assert w.step(5) is None
  w = left_on()
  w.cs.rightBlinker = True
  assert w.step() is None and w.record()[1:] == ("clearing", "hazard")
  w = left_on()
  w.cs.leftBlinker, w.cs.rightBlinker = False, True
  assert w.step() is None and w.record()[2] == "opposite_blinker"
  w = left_on()
  w.cs.leftBlinker = False
  assert w.step() is None and w.record()[2] == "blinker_off"


def test_blind_spot_keeps_it_off_ends_it_and_locks_until_that_signal_goes_off():
  w = Turn()
  w.cs.leftBlinker = w.cs.leftBlindspot = True
  assert w.step(5) is None
  w.cs.leftBlindspot = False
  assert w.step() == LEFT
  w.cs.leftBlindspot = True
  assert w.step() is None and w.record() == ("none", "clearing", "bsm")
  w.cs.leftBlindspot = False
  assert w.step(10) is None and w.record() == ("none", "locked", "bsm")  # the same signal still on: not again
  w.cs.leftBlinker = False
  assert w.step() is None and w.record() == ("none", "off", "unlocked")
  w.cs.leftBlinker = True
  assert w.step() == LEFT


def test_a_car_without_blind_spot_signals_runs_the_rest_the_same():
  w = left_on()  # leftBlindspot / rightBlindspot always false on that car
  w.cs.vEgo = 28.1 / 3.6
  assert w.step() is None and w.record()[2] == "speed"


def test_steering_off_moving_never_on_and_ends_it():
  w = Turn()
  w.cc.latActive, w.cs.leftBlinker = False, True  # e.g. a low speed steering floor of that car: latActive false at 20 km/h
  assert w.step(5) is None
  w = left_on()
  w.cc.latActive = False
  assert w.step() is None and w.record()[2] == "lat_off"


def test_standing_with_steering_requested_keeps_it_and_a_steering_fault_ends_it():
  w = left_on()
  w.cs.vEgo, w.cs.standstill, w.cc.latActive = 0.0, True, False  # controlsd: latActive false only because it stands
  assert w.step(200) == LEFT and w.record() == ("left", "active", "on_lever")  # 10 s at a light
  w.cs.steerFaultTemporary = True  # NavBlinker._stopped_steering false now
  assert w.step() is None and w.record()[2] == "lat_off"


def test_cruise_cell_on_and_brake_wait_count_as_on_every_other_value_as_off():
  for cruise, on in (("on", True), ("brakeWait", True), ("off", False), ("waitEnded", False), ("cancel", False),
                     ("mainOff", False)):
    w = Turn(cruise=cruise)
    w.cs.leftBlinker = True
    assert (w.step() == LEFT) is on, cruise
  w = Turn()
  w.cs.leftBlinker = True
  w.valid = False
  assert w.step(3) is None
  w.valid, w.kss_age = True, 600_000_000  # older than CRUISE_FRESH_NS (0.5 s)
  assert w.step(3) is None
  w.kss_age = 400_000_000
  assert w.step() == LEFT


def test_brake_wait_keeps_it_and_its_ends_give_their_reasons():
  w = left_on()
  w.kss.laneTurnCruise = "brakeWait"
  assert w.step(100) == LEFT and w.record() == ("left", "active", "brake_wait")
  w.kss.laneTurnCruise = "on"
  assert w.step() == LEFT and w.record()[2] == "brake_wait_resumed"
  for cell, why in (("waitEnded", "wait_end"), ("cancel", "cancel"), ("mainOff", "main_off"), ("off", "cruise_off")):
    w = left_on()
    w.kss.laneTurnCruise = "brakeWait"
    w.step(5)
    w.kss.laneTurnCruise = cell
    assert w.step() is None and w.record()[1:] == ("clearing", why), cell
  w = left_on()
  w.kss_age = 600_000_000
  assert w.step() is None and w.record()[2] == "cruise_stale"
  w = left_on()
  w.valid = False
  assert w.step() is None and w.record()[2] == "cruise_stale"


def test_first_start_in_the_brake_wait_and_the_cruise_read_only_from_the_cell():
  w = Turn(cruise="brakeWait")  # every other condition holds: on as in TASK 2
  w.cs.leftBlinker = True
  assert w.step() == LEFT
  # cruiseState / selfdriveState / carControl.enabled off, the cell on: on; the other way round: off
  w = Turn()
  w.cs.cruiseState.enabled, w.ss.enabled, w.cc.enabled, w.cs.leftBlinker = False, False, False, True
  assert w.step() == LEFT
  w = Turn(cruise="off")
  w.cs.cruiseState.enabled, w.ss.enabled, w.cc.enabled, w.cs.leftBlinker = True, True, True, True
  assert w.step(3) is None
  import openpilot.kovapilot.lateral.lane_turn as lane_turn
  src = open(lane_turn.__file__, encoding="utf-8").read()
  assert "cruiseState" not in src and "selfdriveState\"]" not in src and "carControl\"].enabled" not in src


def test_cruise_off_by_the_brake_on_a_car_without_brake_wait_ends_it_and_starts_again_from_the_beginning():
  w = left_on()  # Tesla / VW: the brake ends cruise (the cell 'off', never brakeWait)
  w.kss.laneTurnCruise = "off"
  assert w.step() is None and w.record()[2] == "cruise_off"
  w.nav = navigation(12, 150.0)  # the guide point now out of 100 m
  w.kss.laneTurnCruise = "on"
  assert w.step(5) is None  # all the start conditions again, the navigation 100 m too
  w.nav = navigation(12, 90.0)
  assert w.step() == LEFT


def test_opposite_steering_ends_it_locks_it_and_the_signal_off_and_on_starts_it_again():
  w = left_on()
  w.cs.steeringPressed, w.cs.steeringTorque = True, -1.0  # against a left turn (AutoLaneChange.opposite_steer: left, torque < 0)
  assert w.step() is None and w.record()[1:] == ("clearing", "opposite_steer")
  w.cs.steeringPressed, w.cs.steeringTorque = False, 0.0
  assert w.step(10) is None and w.record()[1] == "locked"
  w.cs.leftBlinker = False
  w.step()
  w.cs.leftBlinker = True
  assert w.step() == LEFT
  w = left_on()
  w.cs.steeringPressed, w.cs.steeringTorque = True, 1.0  # towards the turn: kept
  assert w.step(10) == LEFT


def test_navigation_turn_codes_distance_edge_and_old_navigation():
  for code, on in ((12, True), (16, True), (17, True), (44, True), (75, True), (76, True), (14, False), (131, False),
                   (6, False), (7, False), (102, False), (112, False), (249, False)):  # U-turn, rotary, Y forks, ramps, any other code
    w = Turn()
    w.nav, w.cs.leftBlinker = navigation(code, 80.0), True
    assert (w.step() == LEFT) is on, code
  for distance, on in ((100.0, True), (100.1, False), (0.0, False)):
    w = Turn()
    w.nav, w.cs.leftBlinker = navigation(12, distance), True
    assert (w.step() == LEFT) is on, distance
  w = Turn()
  w.cs.leftBlinker = True
  w.step(nav=False)  # kovaNavigation never came
  assert w.lt.side is None
  w.nav_ns = w.now - NAVIGATION_TIMEOUT_NS  # the last one older than 2 s at the next frame
  assert w.step(nav=False) is None
  w.nav = navigation(12, 80.0, off_route=True)
  assert w.step() is None
  w.nav = navigation(13, 80.0)  # a right turn guidance with the left signal
  assert w.step() is None


def test_guidance_moving_on_after_the_start_keeps_it():
  w = left_on()
  w.nav = navigation(13, 400.0)  # the next point
  assert w.step(40) == LEFT
  w.step(nav=False)
  w.nav_ns -= 3 * NAVIGATION_TIMEOUT_NS  # the navigation lost meanwhile: still kept (looked at only to start)
  assert w.step(nav=False) == LEFT


def test_the_automatic_turn_signal_lit_for_a_turn_starts_it_a_ramp_or_lane_change_lamp_does_not():
  from openpilot.kovapilot.navigation.nav_blinker import MODE_TURN
  w = Turn(mode=MODE_TURN)  # the lamp follows NavBlinker, the driver's stalk untouched
  w.move = True
  while w.signal != TS.left:
    assert w.step() is None
  assert w.step() == LEFT and w.record()[2] == "on_auto_blinker"
  w = Turn(mode=MODE_TURN)
  w.move, w.nav = True, navigation(102, 80.0)  # a left exit ramp: the lamp comes on, Lane Turn does not
  for _ in range(60):
    assert w.step() is None
  assert w.signal == TS.left
  lamp = LaneTurnModeld._auto_turn_lamp
  assert lamp(LEFT, SimpleNamespace(side=LEFT, reason="turn", turn_type=12))
  assert not lamp(LEFT, SimpleNamespace(side=LEFT, reason="turn", turn_type=102))  # a ramp
  assert not lamp(LEFT, SimpleNamespace(side=LEFT, reason="lane", turn_type=12))  # a lane change lamp
  assert not lamp(RIGHT, SimpleNamespace(side=LEFT, reason="turn", turn_type=12))


def test_a_lane_change_starting_ends_it_and_none_starts_during_one():
  w = Turn()
  w.cs.leftBlinker, w.dh.lane_change_state = True, LCS.preLaneChange
  assert w.step(5) is None
  w.dh.lane_change_state = LCS.off
  assert w.step() == LEFT
  w.dh.lane_change_state = LCS.preLaneChange
  assert w.step() is None and w.record()[2] == "lane_change"


def test_gear_setting_off_and_the_record_of_each_frame():
  w = left_on()
  w.cs.gearShifter = "neutral"
  assert w.step() is None and w.record() == ("none", "clearing", "gear")
  assert w.step() is None and w.record() == ("none", "off", "gear")  # clearing is the ending frame only
  w = Turn(setting=0)
  w.cs.leftBlinker = True
  assert w.step(5) is None and w.record() == ("none", "off", "")
  w = left_on()
  w.lt.fixed = 0
  assert w.step() is None and w.record()[1:] == ("clearing", "setting_off")
