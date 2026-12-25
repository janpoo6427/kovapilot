"""kova_rebootsteer_1222 (janpoo 2026-12-22 07:30:08 글 1584699521361780758 '주행 중 재부팅 후에 ... 조향이 바로 되지 않고 한참 뒤에
크루즈가 켜졌어 ... 조향은 항시 조향을 켜 놨기 때문에 바로 됐어야'): comma (or the process) started again while the car drives. The first
readable carState of the process already in Drive at pedal_resume.ALREADY_DRIVING_MS (18 km/h) or more is no shift into Drive, so the 20 s
wait for the parking lot (kova_drive20s_1207) counts as passed; the pedal moment and every other condition stay. 0000084e (12/22 07:27,
IONIQ 9 CAN FD, openpilot longitudinal, the automatic cruise on): Drive at 50 km/h at the first readable carState, the accelerator held,
"Getting Ready" over at 8.04 s, the release at 12.59 s, steering and cruise only at the press at 25.33 s (20.3 s after the first carState).
KOVA: 달리는 중 다시 켜진 콤마 — 첫 읽힌 carState 가 D·18 km/h 이상이면 20초 기다림 없음(페달 순간·다른 조건은 그대로), 서 있거나 느리면 옛 동작.
"""
from types import SimpleNamespace

from opendbc.car.structs import car
from opendbc.safety import ALTERNATIVE_EXPERIENCE

from openpilot.cereal import custom, log
from openpilot.kovapilot.config import auto_engage_settings
from openpilot.kovapilot.config.kova_params import AUTO_CRUISE_KEY
from openpilot.kovapilot.engagement.pedal_resume import ALREADY_DRIVING_MS, DRIVE_AUTO_START_WAIT_NS, DriveStartWait
from openpilot.kovapilot.tests.test_auto_engage import Inputs, SelfdriveStep
from openpilot.kovapilot.tests.test_pedal_resume import _cp

FRAME_NS = 10_000_000
STEP_NS = 100_000_000  # SelfdriveStep.step
WAIT_STEPS = DRIVE_AUTO_START_WAIT_NS // STEP_NS
KPH_50 = 50 / 3.6


# ***** the timer *****

def test_threshold_is_18_kph():
  assert ALREADY_DRIVING_MS == 5.0


def test_first_readable_carstate_driving_counts_as_passed():
  wait = DriveStartWait()
  assert not wait.update(in_drive=True, now_ns=5_000_000_000, v_ego=KPH_50, can_valid=True)
  assert not wait.update(in_drive=True, now_ns=5_010_000_000, v_ego=KPH_50, can_valid=True)


def test_unreadable_first_carstate_counts_as_before_then_the_first_readable_decides():
  # 0000084e 5.05 s: card's first carState Park, 0 m/s, canValid false, then Drive at 50 km/h in the same moment
  wait = DriveStartWait()
  assert wait.update(in_drive=False, now_ns=5_000_000_000, v_ego=0.0, can_valid=False)
  assert not wait.update(in_drive=True, now_ns=5_010_000_000, v_ego=KPH_50, can_valid=True)


def test_first_readable_in_drive_slow_or_standing_waits_as_before():
  for speed in (0.0, 2.0, ALREADY_DRIVING_MS - 0.01):
    wait = DriveStartWait()
    assert wait.update(in_drive=True, now_ns=1_000_000_000, v_ego=speed, can_valid=True)
    assert wait.update(in_drive=True, now_ns=1_000_000_000 + DRIVE_AUTO_START_WAIT_NS - FRAME_NS, v_ego=KPH_50, can_valid=True)
    assert not wait.update(in_drive=True, now_ns=1_000_000_000 + DRIVE_AUTO_START_WAIT_NS, v_ego=KPH_50, can_valid=True)


def test_first_readable_in_park_then_drive_waits_as_before():
  # the normal ignition: Park first, the speed in Drive later does not matter
  wait = DriveStartWait()
  assert wait.update(in_drive=False, now_ns=0, v_ego=0.0, can_valid=True)
  assert wait.update(in_drive=True, now_ns=1_000_000_000, v_ego=KPH_50, can_valid=True)
  assert wait.update(in_drive=True, now_ns=20_990_000_000, v_ego=KPH_50, can_valid=True)
  assert not wait.update(in_drive=True, now_ns=21_000_000_000, v_ego=KPH_50, can_valid=True)


def test_after_the_restart_any_other_gear_fills_the_wait_again():
  wait = DriveStartWait()
  assert not wait.update(in_drive=True, now_ns=0, v_ego=KPH_50, can_valid=True)
  assert wait.update(in_drive=False, now_ns=1_000_000_000, v_ego=KPH_50, can_valid=True)   # N
  assert wait.update(in_drive=True, now_ns=1_010_000_000, v_ego=KPH_50, can_valid=True)
  assert wait.update(in_drive=True, now_ns=21_000_000_000, v_ego=KPH_50, can_valid=True)
  assert not wait.update(in_drive=True, now_ns=21_010_000_000, v_ego=KPH_50, can_valid=True)


# KOVA kova_testfix_1225: the callers that pass no speed keep the old timer - test_drive_start_wait_1207.py
# test_from_the_start_in_drive_it_is_full (the same body letter for letter; this copy removed). KOVA: 같은 몸 시험은 그쪽 하나만


def test_unreadable_steps_never_decide():
  wait = DriveStartWait()
  for i in range(100):
    assert wait.update(in_drive=True, now_ns=i * FRAME_NS, v_ego=KPH_50, can_valid=False) == (i * FRAME_NS < DRIVE_AUTO_START_WAIT_NS)
  assert wait.first_read


# ***** selfdrived (runtime): pedal resume of the CAN FD openpilot longitudinal, the automatic cruise on *****

def _runtime_restarted(monkeypatch, tmp_path, speed, *, gas=False, lead=0.0, unreadable_first=False):
  """selfdrived starting with the car already in Drive at this speed (a comma restart while driving). Not stepped yet."""
  tmp_path.mkdir(parents=True, exist_ok=True)
  monkeypatch.setattr(auto_engage_settings, "status_path", lambda: tmp_path / "auto-engage.json")
  alt = ALTERNATIVE_EXPERIENCE.PEDAL_RESUME
  cp = _cp(alternativeExperience=alt)
  params = SimpleNamespace(get=lambda key, **kwargs: 40 if key == "InitialCruiseSpeedKph" else {
    "schemaVersion": 1, "revision": 0, "values": {AUTO_CRUISE_KEY: 1},
  })
  sm = Inputs(
    deviceState=log.DeviceState.new_message(started=True, startedMonoTime=1_000_000_000),
    pandaStates=[log.PandaState.new_message(safetyModel="hyundaiCanfd", safetyParam=1, controlsAllowed=True,
                                            alternativeExperience=alt)],
    driverMonitoringState=log.DriverMonitoringState.new_message(),
    kovaDriverMonitoring=custom.KovaDriverMonitoring.new_message(),
    longitudinalPlan=log.LongitudinalPlan.new_message(),
    carControl=car.CarControl.new_message(),
    modelV2=log.ModelDataV2.new_message(),
    radarState=log.RadarState.new_message(),
  )
  sm.valid = dict.fromkeys(sm, True)
  sm.alive = dict.fromkeys(sm, True)
  sm.logMonoTime = {}
  if lead:
    sm["radarState"].leadOne.present = True
    sm["radarState"].leadOne.dRel = lead
  runtime = SelfdriveStep(monkeypatch, cp, params, sm)
  runtime.sd.disengage_on_accelerator = False
  if unreadable_first:
    runtime.cs.canValid = False
    assert not runtime.step()  # card's first carState: Park, standing, canValid false
    runtime.cs.canValid = True
  runtime.cs.gearShifter = "drive"
  runtime.cs.standstill = speed == 0.0
  runtime.cs.vEgo = runtime.cs.vEgoCluster = speed
  runtime.cs.gasPressed = gas
  return runtime


def _steps(runtime, count, **fields):
  for name, value in fields.items():
    setattr(runtime.cs, name, value)
  return [runtime.step() for _ in range(count)]


def test_restart_at_50_kph_the_first_press_after_getting_ready_starts(monkeypatch, tmp_path):
  runtime = _runtime_restarted(monkeypatch, tmp_path, KPH_50)
  assert not any(_steps(runtime, 30))                          # 3 s: comma ready, no pedal
  assert _steps(runtime, 1, gasPressed=True) == [True]          # 3.1 s: the press starts (was: only after 20 s)


def test_restart_with_the_accelerator_held_starts_at_its_release(monkeypatch, tmp_path):
  # 0000084e: held from the first carState (5.05 s) to 12.59 s; the press itself was before comma was ready
  runtime = _runtime_restarted(monkeypatch, tmp_path, KPH_50, gas=True)
  assert not any(_steps(runtime, 75))                          # held 7.5 s: no start while held
  assert _steps(runtime, 1, gasPressed=False) == [True]         # the release starts


def test_restart_after_an_unreadable_first_carstate(monkeypatch, tmp_path):
  runtime = _runtime_restarted(monkeypatch, tmp_path, KPH_50, unreadable_first=True)
  assert not any(_steps(runtime, 30))
  assert _steps(runtime, 1, gasPressed=True) == [True]


def test_restart_in_getting_ready_still_waits_for_comma(monkeypatch, tmp_path):
  # the end of "Getting Ready" (CommaStartUp, 1 s stable) stays: a press at the first step does not start
  runtime = _runtime_restarted(monkeypatch, tmp_path, KPH_50)
  assert _steps(runtime, 1, gasPressed=True) == [False]
  assert not any(_steps(runtime, 30))                          # held: no start while held
  assert _steps(runtime, 1, gasPressed=False) == [True]         # its release after comma is ready starts


def test_restart_without_panda_permission_does_not_start(monkeypatch, tmp_path):
  runtime = _runtime_restarted(monkeypatch, tmp_path, KPH_50)
  runtime.sd.sm["pandaStates"][0].controlsAllowed = False
  assert not any(_steps(runtime, 30))
  assert not any(_steps(runtime, 1, gasPressed=True))
  assert not any(_steps(runtime, 10))


def test_restart_slow_in_drive_waits_20_s_as_before(monkeypatch, tmp_path):
  # 11 km/h with a lead 30 m ahead (so the press may start at all, kova_lowspeedlead_1220)
  runtime = _runtime_restarted(monkeypatch, tmp_path, 3.0, lead=30.0)
  assert not any(_steps(runtime, 30))
  assert _steps(runtime, 1, gasPressed=True) == [False]         # 3.1 s: in the 20 s
  assert not any(_steps(runtime, WAIT_STEPS, gasPressed=False))  # released in the wait, then past 20 s
  assert _steps(runtime, 1, gasPressed=True) == [True]          # the next press after the wait


def test_restart_then_neutral_and_drive_waits_20_s_again(monkeypatch, tmp_path):
  runtime = _runtime_restarted(monkeypatch, tmp_path, KPH_50)
  assert not any(_steps(runtime, 30))
  assert not any(_steps(runtime, 1, gearShifter="neutral"))
  assert not any(_steps(runtime, 10, gearShifter="drive"))
  assert _steps(runtime, 1, gasPressed=True) == [False]         # 20 s again after N
  assert not any(_steps(runtime, WAIT_STEPS, gasPressed=False))
  assert _steps(runtime, 1, gasPressed=True) == [True]


def test_normal_ignition_in_park_unchanged(monkeypatch, tmp_path):
  runtime = _runtime_restarted(monkeypatch, tmp_path, 0.0)
  runtime.cs.gearShifter, runtime.cs.standstill = "park", True
  assert not any(_steps(runtime, 30))                          # 3 s in Park: comma ready, Park seen
  runtime.cs.gearShifter, runtime.cs.standstill = "drive", False
  runtime.cs.vEgo = runtime.cs.vEgoCluster = KPH_50
  assert not runtime.step()
  assert _steps(runtime, 1, gasPressed=True) == [False]         # Park then Drive: the 20 s as before
  assert not any(_steps(runtime, WAIT_STEPS, gasPressed=False))
  assert _steps(runtime, 1, gasPressed=True) == [True]
