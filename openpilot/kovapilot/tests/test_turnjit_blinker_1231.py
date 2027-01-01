"""KOVA kova_turnjit_1231 (janpoo 2026-12-31 14:15:33 글 1588063039008145471 '3. 다'): the automatic turn signal's lamp of a navigation
turn through the brake wait (navigation/nav_blinker.py NavBlinker._turn_brake_wait; the cruise field read once for it and Lane Turn,
engagement/pedal_resume.py lane_turn_cruise) at the model rate with the real NavBlinker, the real BrakeWait of selfdrived at 100 Hz for the
field and test_auto_blinker's World / test_laneturn_state_1231's Turn with the field, its logMonoTime and valid in the sm: kept while
pressed and 0.5 s after the release, on again goes on, every other end its reason, the cancel button / gear / stalk at once, ramps and the
lane change lamp at once as before, no field or a stale one at once, the field still on in the frame of the disengagement decided at the
next frame, and Lane Turn on the lamp going on through the wait and ending with it (its turn places cleared). Not checked on a car.
KOVA: 자동 깜빡이 회전 램프 브레이크 대기 유지 시험 — 밟는 동안·뗀 뒤 0.5초 유지, 다시 켜지면 이어 감, 그 밖은 그 장에 끔(까닭), 진출입·차선 변경 그대로.
"""
from types import SimpleNamespace

import pytest

from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.engagement.pedal_resume import (CRUISE_BRAKE_WAIT, CRUISE_ON, CRUISE_STALE, AUTHORITY_WAIT_NS, BrakeWait,
                                                         lane_turn_cruise)
from openpilot.kovapilot.lateral import lane_turn
from openpilot.kovapilot.navigation.nav_blinker import LEFT, MODE_LANE, MODE_TURN
from openpilot.kovapilot.tests.test_auto_blinker import FRAME_NS, LCD, LCS, SM, TS, World, navigation
from openpilot.kovapilot.tests.test_laneturn_memory_1231 import Model
from openpilot.kovapilot.tests.test_laneturn_state_1231 import Turn


class WaitWorld(World):
  """World with kovaSelfdriveState as modeld reads it (laneTurnCruise, logMonoTime, valid); kss None: no such message in the sm."""

  def __init__(self, cruise="on", **kw):
    super().__init__(**kw)
    self.kss = SimpleNamespace(laneTurnCruise=cruise, active=True, alwaysOnLateralDriverOff=False, alwaysOnLateralActive=False)
    self.kss_age, self.valid = 0, True

  def step(self, n=1, nav=True):
    for _ in range(n):
      self.now += FRAME_NS
      if nav:
        self.nav_ns = self.now
        if self.nav.current.valid and self.nav.current.distanceM > 0:
          self.nav.current.distanceM = max(0.0, self.nav.current.distanceM - self.cs.vEgo * DT_MDL)
      self.cc.orientationNED = [0.0, 0.0, 0.0]
      items = {"carState": self.cs, "carControl": self.cc, "selfdriveState": self.ss, "kovaNavigation": self.nav}
      mono = {"kovaNavigation": self.nav_ns}
      if self.kss is not None:
        items["kovaSelfdriveState"], mono["kovaSelfdriveState"] = self.kss, self.now - self.kss_age
      sm = SM(items, mono)
      sm.valid = {"kovaSelfdriveState": self.valid}
      self.signal = self.nb.update(sm, self.now, self.lc_state, self.lc_dir)
      if self.lamp:
        self.cs.leftBlinker, self.cs.rightBlinker = self.signal == TS.left, self.signal == TS.right
    return self.signal


class Brake:
  """selfdrived's BrakeWait at 100 Hz (5 steps a model frame) for the field: the brake alone ends cruise on a pedal resume car (Hyundai /
  Kia openpilot longitudinal with the automatic cruise), MAIN on, in Drive."""

  def __init__(self, w):
    self.w, self.bw, self.ns = w, BrakeWait(), w.now
    self.enabled, self.pressed, self.cancel, self.main = True, False, False, True
    self.step(True)  # cruise on before the brake

  def step(self, ended):
    self.ns += 10_000_000
    self.w.kss.laneTurnCruise = self.bw.update(now_ns=self.ns, enabled=self.enabled, ended_by_brake=not ended and not self.enabled,
                                                resumes_on_pedal=True, cancel_state=self.cancel, cancel_pressed=self.cancel,
                                                cruise_available=self.main, driving=True, brake_pressed=self.pressed,
                                                resume_pending=False)

  def frame(self):
    for i in range(5):
      self.step(i > 0)
    self.w.cc.enabled = self.enabled
    return self.w.step()


def lit(world=None, turn_type=12, distance=90.0):
  w = world or WaitWorld()
  w.nav = navigation(turn_type, distance)
  assert w.step() in (TS.left, TS.right) and w.nb.reason == "turn"
  return w


def test_the_turn_lamp_stays_while_the_brake_is_pressed_and_half_a_second_after_the_release_then_goes_off():
  w = lit(WaitWorld())
  w.cs.vEgo = 6.0  # slowing for the turn
  b = Brake(w)
  b.enabled, b.pressed = False, True  # the brake ends cruise: brakeWait from that step
  for _ in range(60):  # 3 s pressed (standing too)
    assert b.frame() == TS.left and w.kss.laneTurnCruise == CRUISE_BRAKE_WAIT
  b.pressed = False
  kept = 0
  while b.frame() == TS.left:
    kept += 1
  assert kept == round(AUTHORITY_WAIT_NS / 1e9 / DT_MDL) and w.nb.stop_reason == "wait_end"  # 0.5 s after the release: 10 frames
  assert w.kss.laneTurnCruise == "waitEnded" and w.nb.turn_wait is None
  w.cc.enabled, w.kss.laneTurnCruise = True, CRUISE_ON
  assert w.step(5) == TS.none  # this guide point stays off


def test_cruise_on_again_in_the_wait_goes_on_as_before():
  w = lit()
  w.cs.vEgo = 8.0
  b = Brake(w)
  b.enabled, b.pressed = False, True
  assert [b.frame() for _ in range(10)] == [TS.left] * 10
  b.pressed = False
  assert [b.frame() for _ in range(3)] == [TS.left] * 3  # released, the pedal resume asks within the 0.5 s
  b.enabled = True  # it engages: on with no off step between
  assert b.frame() == TS.left and w.kss.laneTurnCruise == CRUISE_ON and w.nb.turn_wait is None
  frames = 0
  while w.step() == TS.left:
    frames += 1
  assert frames > 20 and w.nb.stop_reason == "passed"  # on to its own end, as before


@pytest.mark.parametrize("end, why", [("waitEnded", "wait_end"), ("cancel", "cancel"), ("mainOff", "main_off"), ("off", "cruise_off"),
                                      ("stale", "cruise_stale"), ("invalid", "cruise_stale"), ("none", "cruise_stale")])
def test_the_wait_ending_otherwise_stops_it_in_that_frame_with_its_reason(end, why):
  w = lit()
  w.cc.enabled, w.kss.laneTurnCruise = False, CRUISE_BRAKE_WAIT
  assert w.step(10) == TS.left and w.nb.turn_wait == "wait"
  if end == "stale":
    w.kss_age = 600_000_000  # older than the 0.5 s of CRUISE_FRESH_NS
  elif end == "invalid":
    w.valid = False
  elif end == "none":
    w.kss = None  # no kovaSelfdriveState at all
  else:
    w.kss.laneTurnCruise = end
  assert w.step() == TS.none and w.nb.stop_reason == why and w.nb.turn_wait is None


@pytest.mark.parametrize("change, why", [("cancel_button", "cancel"), ("gear", "gear"), ("stalk", "stalk"), ("lat_off", "lat_off")])
def test_in_the_wait_the_cancel_button_the_gear_the_stalk_and_steering_off_stop_it_at_once(change, why):
  w = lit()
  w.cc.enabled, w.kss.laneTurnCruise = False, CRUISE_BRAKE_WAIT
  assert w.step(5) == TS.left
  if change == "cancel_button":
    w.cs.buttonEvents = [SimpleNamespace(type="cancel", pressed=True)]  # the field still says brakeWait in this frame
  elif change == "gear":
    w.cs.gearShifter = "neutral"
  elif change == "stalk":
    w.cs.leftBlinkerStalk = True
  else:
    w.cc.latActive = False  # moving: not the stop at a light
  assert w.step() == TS.none and w.nb.stop_reason == why


def test_ramps_and_the_lane_change_lamp_stop_at_the_disengagement_as_before():
  w = lit(turn_type=101)  # a right exit ramp
  assert w.signal == TS.right
  w.cc.enabled, w.kss.laneTurnCruise = False, CRUISE_BRAKE_WAIT
  assert w.step() == TS.none and w.nb.stop_reason == "cancel"
  w = WaitWorld(mode=MODE_LANE)
  w.nav = navigation(None)
  w.lc_state, w.lc_dir = LCS.laneChangeStarting, LCD.left
  assert w.step() == TS.left and w.nb.reason == "lane"
  w.cc.enabled, w.kss.laneTurnCruise = False, CRUISE_BRAKE_WAIT
  assert w.step() == TS.none


def test_without_a_fresh_valid_field_the_disengagement_stops_it_at_once_as_before():
  for setup in ("none", "stale", "invalid"):
    w = lit(WaitWorld(cruise=CRUISE_BRAKE_WAIT))
    if setup == "none":
      w.kss = None
    elif setup == "stale":
      w.kss_age = 600_000_000
    else:
      w.valid = False
    w.cc.enabled = False
    assert w.step() == TS.none and w.nb.stop_reason == "cancel", setup
  w = lit(World())  # the old harness: kovaSelfdriveState without the field and its logMonoTime
  w.cc.enabled = False
  assert w.step() == TS.none and w.nb.stop_reason == "cancel"
  assert lane_turn_cruise({}, 0) == CRUISE_STALE


def test_the_field_still_on_in_the_frame_of_the_disengagement_is_decided_at_the_next_frame():
  for nxt, enabled, kept, why in ((CRUISE_BRAKE_WAIT, False, True, ""), ("off", False, False, "cancel"), (CRUISE_ON, False, False, "cancel"),
                                  (CRUISE_ON, True, True, "")):
    w = lit()
    w.cc.enabled = False  # the field (another process) still says on
    assert w.step() == TS.left and w.nb.turn_wait == "pending"
    w.kss.laneTurnCruise, w.cc.enabled = nxt, enabled
    assert (w.step() == TS.left) is kept and (w.nb.stop_reason == why if not kept else True)
    assert w.nb.turn_wait == ("wait" if nxt == CRUISE_BRAKE_WAIT else None)


def test_lane_turn_on_the_turn_lamp_goes_on_through_the_brake_wait_and_ends_with_it_its_turn_places_cleared():
  big = Model(132, seed=11)
  w = Turn(mode=MODE_TURN, model=big)  # the lamp follows NavBlinker (the automatic turn signal of a TMAP left turn)
  w.move = True
  while w.signal != TS.left:
    assert w.step() is None
  assert w.step() == LEFT and w.record() == ("left", "active", "on_auto_blinker")
  w.cs.vEgo = 3.0
  b = Brake(w)
  b.enabled, b.pressed = False, True  # the brake ends cruise: kovaSelfdriveState brakeWait, carControl disabled
  for _ in range(40):
    assert b.frame() == LEFT and w.signal == TS.left
  assert w.record() == ("left", "active", "brake_wait") and w.nb.turn_wait == "wait"
  b.pressed = False
  frames = 0
  while b.frame() == LEFT:
    assert w.signal == TS.left
    frames += 1
  assert frames == 10  # the 0.5 s after the release
  assert w.record() == ("none", "clearing", "wait_end") and w.signal == TS.none and w.nb.stop_reason == "wait_end"  # the same frame
  assert big.memory()[..., 1:3].any()  # cleared at the next model frame, before its run
  w.step()
  assert not big.memory()[..., 1:3].any() and big.prev_desire[1:3].tolist() == [0, 0] and w.lt.clears == 1


def test_the_cruise_field_is_read_in_one_place():
  src = open(lane_turn.__file__, encoding="utf-8").read()
  assert "lane_turn_cruise(sm, now_ns)" in src and 'sm.logMonoTime["kovaSelfdriveState"]' not in src
  from openpilot.kovapilot.navigation import nav_blinker
  src = open(nav_blinker.__file__, encoding="utf-8").read()
  assert "lane_turn_cruise(sm, now_ns)" in src and "laneTurnCruise" in src and 'sm.logMonoTime["kovaSelfdriveState"]' not in src
  sm = SM({"kovaSelfdriveState": SimpleNamespace(laneTurnCruise="brakeWait")}, {"kovaSelfdriveState": 5})
  sm.valid = {"kovaSelfdriveState": True}
  assert lane_turn_cruise(sm, 5 + 500_000_000) == "brakeWait" and lane_turn_cruise(sm, 6 + 500_000_000) == CRUISE_STALE
  assert lane_turn.LaneTurnModeld(None, None, setting=1)._cruise(sm, 10) == "brakeWait"
