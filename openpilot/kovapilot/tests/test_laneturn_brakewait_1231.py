"""KOVA kova_laneturn_1231 (janpoo 12/31 07:08:47 글 1587955641354293329 'B'): the brake wait of selfdrived for Lane Turn
(engagement/pedal_resume.py BrakeWait -> custom.capnp KovaSelfdriveState.laneTurnCruise, made in kovapilot/addon/selfdrived.py).
- BrakeWait at 100 Hz: held long, released and engaged again with no off step (the resume request waiting for panda too), the
  release without a resume ending the step after AUTHORITY_WAIT_NS, the cancel button, MAIN off, leaving Drive, a second brake,
  a car without pedal resume;
- the real SelfdriveD.step (test_auto_engage_brake_sound.Drive: Hyundai CAN-FD, automatic cruise with pedal resume, always-on
  steering, 100 ms steps): the cell of each step for the same cases, the wheel over 70 degrees, the automatic cruise off.
KOVA: 브레이크 대기 칸 — BrakeWait 단위(100 Hz) + selfdrived 실제 step(현대 CAN-FD 꼴).
"""
from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.kovapilot.engagement.pedal_resume import (AUTHORITY_WAIT_NS, CRUISE_BRAKE_WAIT, CRUISE_CANCEL, CRUISE_MAIN_OFF,
                                                         CRUISE_OFF, CRUISE_ON, CRUISE_WAIT_ENDED, BrakeWait)
from openpilot.kovapilot.tests.test_auto_engage_brake_sound import Drive

STEP_NS = 10_000_000  # selfdrived 100 Hz
BASE = {"enabled": False, "ended_by_brake": False, "resumes_on_pedal": True, "cancel_state": False, "cancel_pressed": False,
        "cruise_available": True, "driving": True, "brake_pressed": False, "resume_pending": False}
WAIT_STEPS = AUTHORITY_WAIT_NS // STEP_NS + 1  # released steps up to exactly 0.5 s (the release step is 0 s) - all still the wait


class Run:
  def __init__(self):
    self.bw, self.now, self.values = BrakeWait(), 1_000_000_000, []

  def step(self, n=1, **kw):
    for _ in range(n):
      self.now += STEP_NS
      self.values.append(self.bw.update(now_ns=self.now, **{**BASE, **kw}))
    return self.values[-1]

  def last(self, n):
    return set(self.values[-n:])


def _braked(**kw):
  """On, then the step in which the brake alone ended cruise (pressed)."""
  r = Run()
  assert r.step(5, enabled=True, **kw) == CRUISE_ON
  assert r.step(ended_by_brake=True, brake_pressed=True, **kw) == CRUISE_BRAKE_WAIT
  return r


def test_held_long_then_released_and_on_again_has_no_off_step():
  r = _braked()
  r.step(3000, brake_pressed=True)  # 30 s pressed (standing or not: the same)
  r.step(30)  # released 0.3 s
  r.step(5, resume_pending=True)  # the start moment: the request waits for panda
  assert r.step(enabled=True) == CRUISE_ON
  assert r.values[5:] == [CRUISE_BRAKE_WAIT] * (1 + 3000 + 30 + 5) + [CRUISE_ON]


def test_release_without_resume_ends_the_step_after_half_a_second_and_stays_off():
  r = _braked()
  r.step(WAIT_STEPS)
  assert r.last(WAIT_STEPS) == {CRUISE_BRAKE_WAIT}
  assert r.step() == CRUISE_WAIT_ENDED
  r.step(100, brake_pressed=True)  # another brake press is no wait
  r.step(100)
  assert r.last(201) == {CRUISE_WAIT_ENDED}
  assert r.step(enabled=True) == CRUISE_ON


def test_a_resume_request_waiting_for_panda_keeps_the_wait_past_half_a_second():
  r = _braked()
  r.step(WAIT_STEPS - 5)
  r.step(20, resume_pending=True)  # 0.45 .. 0.65 s after the release: requested, panda not yet
  assert r.last(WAIT_STEPS + 15) == {CRUISE_BRAKE_WAIT}
  assert r.step(enabled=True) == CRUISE_ON
  # the request given up without engaging: the wait ends at that step (past 0.5 s)
  r = _braked()
  r.step(WAIT_STEPS - 5)
  r.step(20, resume_pending=True)
  assert r.step() == CRUISE_WAIT_ENDED


def test_cancel_in_the_wait_ends_it_in_that_step_and_after_it_stays_off():
  for kw in ({"cancel_pressed": True}, {"cancel_state": True}):
    r = _braked()
    r.step(10, brake_pressed=True)
    assert r.step(brake_pressed=True, **kw) == CRUISE_CANCEL
    r.step(10, brake_pressed=True)
    r.step(100)
    assert r.last(111) == {CRUISE_CANCEL}


def test_cruise_ended_by_cancel_or_main_off_starts_no_wait():
  r = Run()
  r.step(5, enabled=True)
  assert r.step(cancel_pressed=True) == CRUISE_CANCEL
  r.step(10, brake_pressed=True)
  r.step(100)
  assert r.last(110) == {CRUISE_CANCEL}  # after the cancel button: off whatever the brake does, until cruise is on again
  r = Run()
  r.step(5, enabled=True)
  assert r.step(cruise_available=False, ended_by_brake=True, brake_pressed=True) == CRUISE_MAIN_OFF
  r = Run()
  r.step(5, enabled=True)
  assert r.step(cancel_pressed=True, ended_by_brake=True, brake_pressed=True) == CRUISE_CANCEL


def test_main_off_leaving_drive_or_no_pedal_resume_in_the_wait_ends_it_in_that_step():
  assert _braked().step(brake_pressed=True, cruise_available=False) == CRUISE_MAIN_OFF
  assert _braked().step(brake_pressed=True, driving=False) == CRUISE_OFF
  assert _braked().step(resumes_on_pedal=False) == CRUISE_OFF
  r = _braked()
  r.step(brake_pressed=True, driving=False)
  r.step(10, brake_pressed=True)
  r.step(10)
  assert r.last(21) == {CRUISE_OFF}  # back in Drive: no wait again until cruise is on


def test_a_car_without_pedal_resume_or_a_brake_that_is_not_the_quiet_one_never_waits():
  r = Run()
  r.step(5, enabled=True, resumes_on_pedal=False)
  r.step(ended_by_brake=True, brake_pressed=True, resumes_on_pedal=False)
  r.step(100, brake_pressed=True, resumes_on_pedal=False)
  r.step(100, resumes_on_pedal=False)
  assert r.last(201) == {CRUISE_OFF}
  r = Run()  # Tesla / VW: AutoEngageRuntime.brake_ended_cruise false - the brake ends cruise
  r.step(5, enabled=True)
  assert r.step(brake_pressed=True) == CRUISE_OFF


# ---- the real SelfdriveD.step ---------------------------------------------------------------------------------------------------
EventName = log.OnroadEvent.EventName
ButtonType = car.CarState.ButtonEvent.Type
SD_WAIT_STEPS = AUTHORITY_WAIT_NS // 100_000_000 + 1  # Drive steps 100 ms: released steps up to exactly 0.5 s


def _cell(d, *events):
  enabled = d.step(*events)
  return enabled, d.sd.lane_turn_cruise


def _drive(monkeypatch, tmp_path, speed=13.0, **kw):
  d = Drive(monkeypatch, tmp_path, **kw)
  d.cs.vEgo = d.cs.vEgoCluster = speed
  assert _cell(d) == (True, CRUISE_ON)
  return d


def _brake(d, steps=30):
  d.cs.brakePressed = True
  cells = [_cell(d, EventName.pedalPressed) for _ in range(steps)]
  d.cs.brakePressed = False
  return cells


def test_selfdrived_brake_then_release_resumes_with_no_off_step(monkeypatch, tmp_path):
  d = _drive(monkeypatch, tmp_path)
  assert _brake(d) == [(False, CRUISE_BRAKE_WAIT)] * 30  # 3 s pressed
  assert _cell(d) == (True, CRUISE_ON)  # the pedal resume at the release


def test_selfdrived_slow_release_without_a_lead_ends_after_half_a_second(monkeypatch, tmp_path):
  d = _drive(monkeypatch, tmp_path, speed=5.0)  # 18 km/h, no lead: under '앞차 없이 켜는 속도' 25 km/h, no resume
  _brake(d, steps=3)
  assert [_cell(d) for _ in range(SD_WAIT_STEPS)] == [(False, CRUISE_BRAKE_WAIT)] * SD_WAIT_STEPS
  assert _cell(d) == (False, CRUISE_WAIT_ENDED)
  assert _brake(d, steps=5) == [(False, CRUISE_WAIT_ENDED)] * 5  # a second brake press is no wait


def test_selfdrived_cancel_button_in_the_wait_ends_it(monkeypatch, tmp_path):
  d = _drive(monkeypatch, tmp_path)
  _brake(d, steps=3)
  d.cs.brakePressed = True
  d.cs.buttonEvents = [car.CarState.ButtonEvent(type=ButtonType.cancel, pressed=True)]
  assert _cell(d, EventName.pedalPressed) == (False, CRUISE_CANCEL)
  d.cs.buttonEvents = []
  d.cs.brakePressed = False
  assert [_cell(d) for _ in range(10)] == [(False, CRUISE_CANCEL)] * 10  # no resume after the cancel: stays off


def test_selfdrived_main_off_and_leaving_drive_end_the_wait(monkeypatch, tmp_path):
  d = _drive(monkeypatch, tmp_path)
  _brake(d, steps=3)
  d.cs.brakePressed = True
  d.cs.cruiseState.available = False
  assert _cell(d, EventName.pedalPressed) == (False, CRUISE_MAIN_OFF)
  d = _drive(monkeypatch, tmp_path)
  _brake(d, steps=3)
  d.cs.brakePressed = True
  d.cs.gearShifter = "neutral"
  assert _cell(d, EventName.pedalPressed) == (False, CRUISE_OFF)


def test_selfdrived_wheel_over_70_degrees_keeps_the_wait_while_pressed_then_ends(monkeypatch, tmp_path):
  d = _drive(monkeypatch, tmp_path)
  d.cs.steeringAngleDeg = 80.0  # engagement/pedal_resume.py steering_blocks: no resume
  assert _brake(d, steps=20) == [(False, CRUISE_BRAKE_WAIT)] * 20
  assert [_cell(d) for _ in range(SD_WAIT_STEPS)] == [(False, CRUISE_BRAKE_WAIT)] * SD_WAIT_STEPS
  assert _cell(d) == (False, CRUISE_WAIT_ENDED)


def test_selfdrived_automatic_cruise_off_never_waits(monkeypatch, tmp_path):
  d = _drive(monkeypatch, tmp_path, auto_engage=False)
  assert _brake(d, steps=5) == [(False, CRUISE_OFF)] * 5
  assert [_cell(d) for _ in range(10)] == [(False, CRUISE_OFF)] * 10
