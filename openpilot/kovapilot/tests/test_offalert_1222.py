"""kova_offalert_1222: no big model failure alert while the car is turned off (janpoo 12/22 11:22:37 '3. A', 19:47:46 '4.A').

In Park, standing still, not engaged, a big model failure (bigModelFailed) waits up to 0.5 s for the panda ignition: off in that time
(or already off) = no alert, and no 'TAKE CONTROL / Always-on Steering Off' either; still on after 0.5 s = the alert as now, 0.5 s
late; on again later = then. Out of Park (D, R, N), moving or engaged = as now, at once. Through the real update_events (a SelfdriveD
stand-in made without __init__ like test_small_model_first_1217, a fake clock) and the real always-on lateral runtime.
KOVA: 시동 끌 때 헛경고 시험 — P+0.5 s 안 시동 꺼짐 = 큰 모델 실패·상시 조향 꺼짐 경고 둘 다 없음 · P+시동 켜짐 = 0.5 s 뒤 지금 경고 ·
D·R·N·움직임·켜짐 = 지금처럼 바로 · 껐다 켬·판다 여럿·판다 상태 없음 · 달릴 때 경고 시각 지금과 같음.
"""
import random
from collections import defaultdict
from pathlib import Path
from types import SimpleNamespace

import pytest

import openpilot.cereal.messaging as messaging
from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.car.structs import car
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from openpilot.cereal import custom, log
from openpilot.kovapilot.bridges.always_lateral_runtime import AlwaysLateralRuntime
from openpilot.kovapilot.models import big_model_park_hold as bmh
from openpilot.kovapilot.tests.kova_flags_compat_1210 import KOVA_OLD_CANFD_ANGLE_STEERING, kova_flags_kw
from openpilot.selfdrive.selfdrived import selfdrived
from openpilot.selfdrive.selfdrived.events import ET, Events

OP = Path(__file__).resolve().parents[2]
EventName = log.OnroadEvent.EventName
FAILED = EventName.bigModelFailed
STEP = 0.01


# ***** stand-ins *****

class AnySM(dict):
  """SubMaster stand-in for the whole update_events (as test_small_model_first_1217): every service a default message, alive, valid."""

  def __init__(self, **services):
    super().__init__(**services)
    self.seen = defaultdict(lambda: True)
    self.alive = defaultdict(lambda: True)
    self.valid = defaultdict(lambda: True)
    self.freq_ok = defaultdict(lambda: True)
    self.updated = defaultdict(lambda: False)
    self.recv_frame = defaultdict(lambda: 1000)
    self.logMonoTime = defaultdict(int)
    self.frame = 1000

  def __missing__(self, key):
    value = getattr(messaging.new_message(key).as_reader(), key)
    self[key] = value
    return value

  def _all(self, table, services):
    return all(table[s] for s in (services if services is not None else list(self)))

  def all_checks(self, services=None):
    return self._all(self.alive, services) and self._all(self.valid, services) and self._all(self.freq_ok, services)

  def all_alive(self, services=None):
    return self._all(self.alive, services)

  def all_freq_ok(self, services=None):
    return self._all(self.freq_ok, services)


class FakeParams:
  def get_bool(self, key, block=False):
    return False

  def get(self, key, *args, **kwargs):
    return None

  def put_bool(self, key, value, block=False):
    pass

  def remove(self, key):
    pass


def pandas(*ignitions, types=None):
  """pandaStates readers: one panda per (ignitionLine, ignitionCan)."""
  msg = messaging.new_message('pandaStates', len(ignitions))
  for i, (line, can) in enumerate(ignitions):
    msg.pandaStates[i].ignitionLine = line
    msg.pandaStates[i].ignitionCan = can
    msg.pandaStates[i].pandaType = (types or ['cuatro'] * len(ignitions))[i]
  return msg.as_reader().pandaStates


ON, OFF = pandas((True, False)), pandas((False, False))


def selfdrived_standin(monkeypatch, hold=True):
  sd = object.__new__(selfdrived.SelfdriveD)
  sd.CP = car.CarParams.new_message(brand="hyundai", safetyConfigs=[{"safetyModel": "hyundaiCanfd"}]).as_reader()
  device = messaging.new_message('deviceState')
  device.deviceState.freeSpacePercent = 100
  device.deviceState.chestnutPresent = True
  calibration = messaging.new_message('extrinsicsCalibration')
  calibration.extrinsicsCalibration.calStatus = log.ExtrinsicsCalibration.Status.calibrated
  motion = messaging.new_message('deviceMotion')
  motion.deviceMotion.posenetOK = motion.deviceMotion.inputsOK = True
  model = messaging.new_message('modelV2')
  model.modelV2.big = True
  vehicle = messaging.new_message('vehicleParameters')
  vehicle.vehicleParameters.valid = True  # else the fake SubMaster adds paramsdTemporaryError every step
  sd.sm = AnySM(modelV2=model.as_reader().modelV2, deviceState=device.as_reader().deviceState,
                extrinsicsCalibration=calibration.as_reader().extrinsicsCalibration, deviceMotion=motion.as_reader().deviceMotion,
                vehicleParameters=vehicle.as_reader().vehicleParameters, pandaStates=ON)
  sd.sm.recv_frame["lateralManeuverPlan"] = sd.sm.recv_frame["alertDebug"] = 0
  sd.params = FakeParams()
  sd.events = Events()
  sd.enabled = False
  sd.initialized = True
  sd.startup_event = None
  sd.big_model_loading = sd.big_model_active = sd.big_model_failed = False
  sd.big_model_ready_t = 0.
  sd.chestnut_loading, sd.chestnut_active = False, True
  sd.small_first_on, sd.small_first_running = False, False
  sd.dashcam_hold = None
  sd.always_lateral = None
  sd.dm_lockout_set = False
  sd.car_events = SimpleNamespace(update=lambda *args: SimpleNamespace(to_msg=list))
  sd.CS_prev = car.CarState.new_message()
  sd.startup_cruise_checked = True
  sd.is_ldw_enabled = False
  sd.calibrated_pose = None
  sd.excessive_actuation = False
  sd.mismatch_counter = sd.cruise_mismatch_counter = sd.last_steering_pressed_frame = 0
  sd.panda_disallowed_steps = sd.steer_yield_frames = 0
  sd.not_running_prev = None
  sd.logged_comm_issue = None
  sd.rk = SimpleNamespace(lagging=False)
  sd.camera_packets = ["narrowRoadCameraState", "cabinCameraState", "wideRoadCameraState"]
  sd.sensor_packets = ["accelerometer", "gyroscope"]
  sd.gps_location_service = "gpsLocation"
  sd.distance_traveled = 0
  sd.disengage_on_accelerator = False  # read by the stock pedal check when a recorded carState has the accelerator pressed
  sd.big_model_park_hold = bmh.BigModelParkHold() if hold else None
  sd.clock = 1000.
  monkeypatch.setattr(selfdrived.time, "monotonic", lambda: sd.clock)
  return sd


def cs(gear="park", v=0.0, standstill=None, can_valid=True):
  standstill = (abs(v) < 0.1) if standstill is None else standstill
  return car.CarState.new_message(gearShifter=gear, vEgo=v, standstill=standstill, canValid=can_valid).as_reader()


def run(sd, seconds, fail_at=0.0, carstate=None, panda=None, enabled=None, start=-0.2, unavailable=False):
  """update_events every 10 ms from `start` s to `seconds` s; the big model fails at `fail_at` (ChestnutActive False, or modelV2 gone
  with the big model on when `unavailable`). carstate/panda/enabled: values or functions of the time. Returns [(t, [events])]."""
  out = []
  n = int(round((seconds - start) / STEP)) + 1
  for i in range(n):
    t = round(start + i * STEP, 2)
    sd.clock = 1000. + t
    if t >= fail_at:
      if unavailable:
        sd.sm.alive["modelV2"] = False
      else:
        sd.chestnut_active = False
    if panda is not None:
      p = panda(t) if callable(panda) else panda
      if p is None:
        sd.sm.seen["pandaStates"] = False
      else:
        sd.sm.seen["pandaStates"] = True
        sd.sm["pandaStates"] = p
    if enabled is not None:
      sd.enabled = enabled(t) if callable(enabled) else enabled
    state = carstate(t) if callable(carstate) else (carstate if carstate is not None else cs())
    sd.update_events(state)
    out.append((t, list(sd.events.names)))
  return out


def failed_times(steps):
  return [t for t, names in steps if FAILED in names]


def first_wait_step(fail_at=0.0, start=-0.2):
  """The first 10 ms step at least PARK_OFF_WAIT_S after the failure step, with the same float sums as the clock."""
  t0 = 1000. + fail_at
  for i in range(10_000):
    t = round(start + i * STEP, 2)
    if t >= fail_at and (1000. + t) - t0 >= bmh.PARK_OFF_WAIT_S:
      return t
  raise AssertionError


# ***** the pieces *****

def test_the_wait_and_the_standing_speed():
  assert bmh.PARK_OFF_WAIT_S == 0.5
  assert bmh.PARKED_SPEED == 0.1


def test_parked_still_is_park_and_standing():
  assert bmh.parked_still(cs("park"))
  assert bmh.parked_still(cs("park", can_valid=False))  # the car going off: CAN quiet, the last gear kept
  assert not bmh.parked_still(cs("drive"))
  assert not bmh.parked_still(cs("reverse"))
  assert not bmh.parked_still(cs("neutral"))
  assert not bmh.parked_still(cs("park", v=0.5))
  assert not bmh.parked_still(cs("park", v=0.0, standstill=False))


def test_panda_ignition_is_read_as_hardwared_reads_it():
  sm = AnySM()
  for ps, off in ((pandas((True, False)), False), (pandas((False, True)), False), (pandas((True, True)), False),
                  (pandas((False, False)), True),
                  (pandas((False, False), (True, False)), False),  # two pandas: any one on = on
                  (pandas((False, False), (False, False)), True),
                  (pandas((True, False), (False, False), types=['unknown', 'cuatro']), True),  # an unknown panda type does not count
                  (pandas(), False)):  # an empty list: not known, not off
    sm["pandaStates"] = ps
    assert bmh.panda_ignition_off(sm) is off
  sm.seen["pandaStates"] = False
  sm["pandaStates"] = pandas((False, False))
  assert not bmh.panda_ignition_off(sm)  # never seen: not known, not off


def test_hold_steps():
  h = bmh.BigModelParkHold()
  assert h.step(False, True, True, 0.0) == (False, False) and not h.holding  # nothing failed
  assert h.step(True, False, True, 0.0) == (False, False) and not h.holding  # not parked: the stock event stays
  assert h.step(True, True, False, 1.0) == (True, False) and h.holding  # parked, ignition on: held
  assert h.step(False, True, False, 1.49) == (False, False) and h.holding
  assert h.step(False, True, False, 1.5) == (False, True) and not h.holding  # 0.5 s, still on: the alert once
  assert h.step(False, True, False, 1.6) == (False, False)
  h = bmh.BigModelParkHold()
  assert h.step(True, True, True, 1.0) == (True, False)  # parked, ignition already off: held
  assert h.step(False, True, True, 9.0) == (False, False) and h.holding  # off: held as long as it is off
  assert h.step(False, True, False, 9.01) == (False, True) and not h.holding  # on again after the wait: then
  h = bmh.BigModelParkHold()
  assert h.step(True, True, False, 1.0) == (True, False)
  assert h.step(False, False, False, 1.2) == (False, True) and not h.holding  # out of Park in the wait: at once
  h = bmh.BigModelParkHold()
  assert h.step(True, True, False, 1.0) == (True, False)
  assert h.step(True, False, False, 1.1) == (False, False) and not h.holding  # a new stock one out of Park: it stays (no second)


def test_drop_event_takes_out_only_that_event():
  events = Events()
  for name in (FAILED, EventName.wrongGear, FAILED, EventName.doorOpen):
    events.add(name)
  bmh.drop_event(events, FAILED)
  assert sorted(events.names) == sorted([EventName.wrongGear, EventName.doorOpen])


# ***** update_events (the real stock and KOVA lines) *****

def test_park_ignition_already_off_no_alert(monkeypatch):
  # the 12/22 08:51:29 order: the panda ignition off 34 ms before the failure reached selfdrived
  sd = selfdrived_standin(monkeypatch)
  steps = run(sd, 3.0, panda=lambda t: OFF if t >= -0.04 else ON)
  assert failed_times(steps) == []
  stock = run(selfdrived_standin(monkeypatch, hold=False), 3.0, panda=lambda t: OFF if t >= -0.04 else ON)
  assert failed_times(stock) == [0.0]  # the stock alert this filters


@pytest.mark.parametrize("off_at", [0.01, 0.1, 0.2, 0.49])
def test_park_ignition_off_within_the_wait_no_alert(monkeypatch, off_at):
  sd = selfdrived_standin(monkeypatch)
  steps = run(sd, 3.0, panda=lambda t: OFF if t >= off_at else ON)
  assert failed_times(steps) == []


def test_park_ignition_on_alert_after_the_wait(monkeypatch):
  sd = selfdrived_standin(monkeypatch)
  steps = run(sd, 3.0, panda=ON)
  t_alert = first_wait_step()
  assert 0.49 <= t_alert <= 0.51
  assert failed_times(steps) == [t_alert]  # once, like the stock edge
  # the same alert as now: the stock event, its PERMANENT alert 'Big Model Failed'
  events = Events()
  events.add(FAILED)
  alerts = events.create_alerts([ET.PERMANENT])
  assert [a.alert_text_1.strip() for a in alerts] == ["Big Model Failed"]


def test_ignition_off_then_on_again(monkeypatch):
  sd = selfdrived_standin(monkeypatch)
  steps = run(sd, 3.0, panda=lambda t: OFF if 0.1 <= t < 0.3 else ON)
  assert failed_times(steps) == [first_wait_step()]  # on again before the wait ends: at the wait
  sd = selfdrived_standin(monkeypatch)
  steps = run(sd, 3.0, panda=lambda t: OFF if 0.1 <= t < 0.8 else ON)
  assert failed_times(steps) == [0.8]  # on again after the wait: then


def test_two_pandas_and_no_panda_states(monkeypatch):
  one_on = pandas((False, False), (True, False))
  assert failed_times(run(selfdrived_standin(monkeypatch), 2.0, panda=one_on)) == [first_wait_step()]
  both_off = pandas((False, False), (False, False))
  assert failed_times(run(selfdrived_standin(monkeypatch), 2.0, panda=both_off)) == []
  assert failed_times(run(selfdrived_standin(monkeypatch), 2.0, panda=None)) == [first_wait_step()]  # never seen: not known
  assert failed_times(run(selfdrived_standin(monkeypatch), 2.0, panda=pandas())) == [first_wait_step()]  # empty: not known


@pytest.mark.parametrize("state", [cs("drive", 20.0), cs("drive", 0.0), cs("reverse", 0.0), cs("neutral", 0.0), cs("park", 0.5),
                                   cs("park", 0.0, standstill=False)])
@pytest.mark.parametrize("ignition", [ON, OFF])
def test_out_of_park_or_moving_at_once_as_now(monkeypatch, state, ignition):
  steps = run(selfdrived_standin(monkeypatch), 2.0, carstate=state, panda=ignition)
  stock = run(selfdrived_standin(monkeypatch, hold=False), 2.0, carstate=state, panda=ignition)
  assert steps == stock  # every step the same events
  assert failed_times(steps) == [0.0]


def test_engaged_in_park_at_once_as_now(monkeypatch):
  steps = run(selfdrived_standin(monkeypatch), 2.0, panda=OFF, enabled=True)
  stock = run(selfdrived_standin(monkeypatch, hold=False), 2.0, panda=OFF, enabled=True)
  assert steps == stock and failed_times(steps)[0] == 0.0


def test_out_of_park_during_the_wait_at_once(monkeypatch):
  steps = run(selfdrived_standin(monkeypatch), 2.0, carstate=lambda t: cs("drive") if t >= 0.2 else cs("park"), panda=ON)
  assert failed_times(steps) == [0.2]


def test_model_gone_soft_disable_event_held_too(monkeypatch):
  # modelV2 gone while the big model is on: the stock edge and the HW soft disable one every step
  stock = run(selfdrived_standin(monkeypatch, hold=False), 2.0, panda=OFF, unavailable=True)
  assert len(failed_times(stock)) == len([t for t, _ in stock if t >= 0.0])
  assert failed_times(run(selfdrived_standin(monkeypatch), 2.0, panda=OFF, unavailable=True)) == []
  steps = run(selfdrived_standin(monkeypatch), 2.0, panda=ON, unavailable=True)
  t_alert = first_wait_step()
  assert failed_times(steps) == [t for t, _ in steps if t >= t_alert]  # after the wait: every step, as now
  assert [s for s in steps if s[0] > t_alert] == [s for s in stock if s[0] > t_alert]


def test_driving_failures_same_steps_as_now(monkeypatch):
  # D, moving, random ignition and failures that come and go: the events of every step are the stock ones
  rnd = random.Random(1222)
  plan = [(round(i * STEP, 2), rnd.random() < 0.02, rnd.random() < 0.5, 5 + 25 * rnd.random()) for i in range(1500)]
  sd, sd0 = selfdrived_standin(monkeypatch), selfdrived_standin(monkeypatch, hold=False)
  failing = False
  seen = 0
  for t, flip, ign, v in plan:
    failing = failing != flip
    for s in (sd, sd0):
      s.clock = 1000. + t
      s.chestnut_active = not failing
      s.sm["pandaStates"] = ON if ign else OFF
      s.update_events(cs("drive", v))
    assert sd.events.names == sd0.events.names
    seen += FAILED in sd.events.names
  assert seen > 3


# ***** always-on lateral: the 'TAKE CONTROL / Always-on Steering Off' goes with it *****

def _cp():
  flags = int(HyundaiFlags.CANFD | KOVA_OLD_CANFD_ANGLE_STEERING)
  return car.CarParams.new_message(brand="hyundai", **kova_flags_kw(flags), steerControlType="angle",
                                   safetyConfigs=[{"safetyModel": "hyundaiCanfd"}],
                                   alternativeExperience=ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL)


class LatSM(dict):
  def __init__(self):
    super().__init__(driverMonitoringState=log.DriverMonitoringState.new_message(),
                     kovaDriverMonitoring=custom.KovaDriverMonitoring.new_message(),
                     pandaStates=[log.PandaState.new_message(safetyModel="hyundaiCanfd")])
    self.updated = {"pandaStates": False}

  def all_checks(self, services=None):
    return True


def _engaged_in_park():
  rt, sm = AlwaysLateralRuntime(_cp()), LatSM()
  drive = car.CarState.new_message(gearShifter="drive", vEgo=20.0)
  rt.update(drive, sm, Events(), True)
  rt.update(drive, sm, Events(), False)  # cruise off, steering stays
  park = car.CarState.new_message(gearShifter="park", vEgo=0.0, standstill=True)
  for _ in range(20):
    events = Events()
    events.add(EventName.wrongGear)
    rt.update(park, sm, events, False)
  assert rt.engaged
  return rt, sm, park


@pytest.mark.parametrize("hold,ignition", [(True, OFF), (True, ON), (False, OFF)])
def test_always_on_steering_off_alert_goes_with_it(monkeypatch, hold, ignition):
  rt, lat_sm, park = _engaged_in_park()
  sd = selfdrived_standin(monkeypatch, hold=hold)
  unavailable = []
  steps = run(sd, 2.0, panda=lambda t: OFF if (ignition is OFF and t >= -0.04) else ON)
  assert all(names == [] for t, names in steps if t < 0.0)  # nothing else wrong before the failure (the stand-in is clean)
  for t, names in steps:
    events = Events()
    for name in names + [EventName.wrongGear]:
      events.add(name)
    rt.update(park, lat_sm, events, False)
    if EventName.alwaysLateralUnavailable in events.names:
      unavailable.append(t)
  if hold and ignition is OFF:
    assert unavailable == [] and rt.engaged  # neither alert while the car is turned off
  elif hold:
    assert unavailable == [first_wait_step()]  # ignition on: the same alert as now, 0.5 s late
  else:
    assert unavailable == [0.0]  # the stock: at the failure (the 12/22 08:51:29 'TAKE CONTROL')


# ***** the stock lines stay, ours right after them *****

def test_stock_lines_kept_and_ours_right_after():
  src = (OP / "selfdrive/selfdrived/selfdrived.py").read_text(encoding="utf-8")
  edge = "".join(["    if big_failed and not self.big_model_failed:\n", "      self.events.add(EventName.bigModelFailed)\n",
                  "      self.big_model_ready_t = time.monotonic()\n", "    self.big_model_failed = big_failed\n",
                  "    self._kova_big_model_park_hold(CS)  # KOVA kova_offalert_1222"])
  hw = "".join(["    num_events = len(self.events)\n\n", "    if self.big_model_active and big_failed:\n",
                "      self.events.add(EventName.bigModelFailed)\n", "    self._kova_big_model_park_hold_hw()  # KOVA kova_offalert_1222"])
  assert src.count(edge) == 1 and src.count(hw) == 1
  assert src.index(edge) < src.index("    num_events = len(self.events)\n")  # the edge one goes before the HW checks count
  assert src.count("_kova_big_model_park_hold") == 2
