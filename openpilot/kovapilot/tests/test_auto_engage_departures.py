"""Automatic start at every departure (11/29 drive, Ioniq 9, 7a5).

Of 5 shifts into Drive (P to D after ignition, R-N-D, R-N-D, P-D, N-D) only the first started at the accelerator press;
the others waited 20.5 to 21.9 s for pedal resume (the start was once per session, pedal resume waits 20 s after Drive).
Now standing still in P, R or N (Park seen in this session) arms the start again. Standing still in Drive (traffic)
does not; the driver turning cruise off on purpose stays locked until the car stands still in Park.
Pedal resume keeps carrot's 20 s wait after entering Drive (cruise.py autoCruiseControl_cancel_timer), but an
engagement in this Drive ends it.

모든 출발마다 자동 시작: P·R·N에서 멈췄다가 D로 가면 다시 걸림. D에서 멈춤(신호 대기)은 아님.
운전자가 일부러 끈 것은 P에서 멈출 때까지 잠김. 이 D에서 한 번 켜졌으면 페달 재개 20초 기다림 끝.
"""
from openpilot.kovapilot.engagement.auto_engage import READY_NS, AutoEngage, AutoEngageInputs
from openpilot.kovapilot.engagement.pedal_resume import DRIVE_WAIT_NS
from openpilot.kovapilot.tests.test_pedal_resume import Driver

STEP_NS = 100_000_000


class Car:
  def __init__(self, seen_session=False):
    self.policy = AutoEngage(seen_session=seen_session)
    self.now = 0
    self.enabled = False

  def step(self, gear, *, gas=False, stopped=True, hard_stop=False, n=1):
    out = False
    for _ in range(n):
      self.now += STEP_NS
      out = self.policy.request(AutoEngageInputs(
        now_ns=self.now, parked=gear == "P" and stopped, stopped_off_drive=gear in "PRN" and stopped,
        driving=gear == "D", ready=True, entry_ok=True, authority=True, gas_pressed=gas, hard_stop=hard_stop,
        enabled=self.enabled)) or out
    return out

  def depart(self, *gears):
    """Stand in each gear, then Drive and press the accelerator: True when the start was requested."""
    for g in gears:
      assert not self.step(g, n=3)
    assert not self.step("D", stopped=False, n=int(READY_NS / STEP_NS) + 1)
    started = self.step("D", gas=True, stopped=False)
    self.step("D", stopped=False)
    return started

  def engage_then_brake(self):
    self.enabled = True
    self.step("D", stopped=False, n=5)
    self.enabled = False
    self.step("D", stopped=False, n=5)


def test_drive_1129_every_departure_starts():
  c = Car()
  assert c.depart("P")             # 12:52:28 P to D after ignition
  c.engage_then_brake()
  assert c.depart("R", "N")        # 12:52:39 R-N-D
  c.engage_then_brake()
  assert c.depart("R", "N")        # 12:53:14 R-N-D
  c.engage_then_brake()
  assert c.depart("P")             # 12:55:08 P-D
  c.engage_then_brake()
  assert c.depart("N")             # 12:57:05 N-D


def test_engaged_departure_without_brake_also_rearms():
  c = Car()
  assert c.depart("P")
  c.enabled = True
  c.step("D", stopped=False, n=5)
  c.enabled = False                 # openpilot turns off when the driver leaves Drive
  assert c.depart("R")


def test_standing_still_in_drive_does_not_rearm():
  c = Car()
  assert c.depart("P")
  c.engage_then_brake()
  c.step("D", n=30)                 # stopped at a light in Drive
  assert not c.step("D", gas=True, stopped=False)
  assert not c.step("D", gas=False, stopped=False, n=3)
  assert not c.step("D", gas=True, stopped=False)


def test_reverse_before_park_was_seen_does_not_start():
  c = Car()
  assert not c.depart("R")
  assert c.depart("P")


def test_driver_cancel_stays_locked_until_park():
  c = Car()
  assert c.depart("P")
  c.step("D", stopped=False, hard_stop=True)   # CANCEL or MAIN on purpose
  assert not c.depart("R")
  assert not c.depart("N")
  assert c.depart("P")


def test_restarted_process_waits_for_park():
  c = Car(seen_session=True)
  assert not c.depart("R")
  assert c.depart("P")


def test_pedal_resume_drive_wait_ends_after_an_engagement_in_this_drive():
  d = Driver()
  d.step(driving=False)               # leave Drive
  d.step()                            # back in Drive: the 20 s wait starts
  d.step(enabled=True)                # the departure start engaged
  assert not any(d.hold(50, brake_pressed=True))
  assert d.step()                     # the brake release resumes well within 20 s


def test_pedal_resume_still_waits_20_s_without_an_engagement():
  d = Driver()
  d.step(driving=False)
  d.step()
  assert not any(d.hold(50, brake_pressed=True))
  assert not d.step()
  assert DRIVE_WAIT_NS == 20_000_000_000
