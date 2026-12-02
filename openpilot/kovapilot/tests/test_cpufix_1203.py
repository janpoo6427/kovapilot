"""kova_cpufix_1203 (janpoo 12/03 08:13 "cpu쪽은 추천대로 해바"): selfdrived A1, cruiseMismatch B, core placement C.

A1: what selfdrived reads from managerState, radarState and pandaStates is looked at again only for a new message, and the
automatic engagement reads its repeated values once per step; both must follow a new message (or a new step) at once,
and the parameters (Params) are still read every step.
"""
from pathlib import Path
from types import SimpleNamespace

import pytest

from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.kovapilot.bridges import auto_engage_runtime as aer
from openpilot.selfdrive.selfdrived import selfdrived
from openpilot.selfdrive.selfdrived.events import ET, Events

OP = Path(__file__).resolve().parents[2]
EventName = log.OnroadEvent.EventName


def _src(rel: str) -> str:
  return (OP / rel).read_text()


class Looked(list):
  """A list that counts how often it is gone through."""

  def __init__(self, items):
    super().__init__(items)
    self.looks = 0

  def __iter__(self):
    self.looks += 1
    return super().__iter__()


def _manager(*procs):
  return SimpleNamespace(processes=Looked(SimpleNamespace(name=n, running=r, shouldBeRunning=s) for n, r, s in procs))


class RadarErrors:
  def __init__(self, **errors):
    self.errors = errors
    self.looks = 0

  def to_dict(self):
    self.looks += 1
    return dict(self.errors)


def _sd():
  sd = object.__new__(selfdrived.SelfdriveD)
  sd.CP = car.CarParams.new_message(safetyConfigs=[{"safetyModel": "hyundaiCanfd", "safetyParam": 1}]).as_reader()
  sd.sm = {}
  return sd


# ***** A1: selfdrived *****

def test_not_running_once_per_manager_state():
  sd = _sd()
  m1 = _manager(("a", False, True), ("b", True, True), ("c", False, False))
  sd.sm["managerState"] = m1
  assert sd.not_running() == {"a"}
  assert sd.not_running() == {"a"}
  assert m1.processes.looks == 1  # the same message is not gone through again
  # a new message is followed at once
  m2 = _manager(("a", True, True), ("d", False, True))
  sd.sm["managerState"] = m2
  assert sd.not_running() == {"d"}
  assert m2.processes.looks == 1
  sd.sm["managerState"] = _manager()
  assert sd.not_running() == set()


def test_radar_fault_once_per_radar_state():
  sd = _sd()
  e1 = RadarErrors(canError=False, radarFault=False)
  sd.sm["radarState"] = SimpleNamespace(radarErrors=e1)
  assert not sd.radar_fault()
  assert not sd.radar_fault()
  assert e1.looks == 1
  e2 = RadarErrors(canError=False, radarFault=True)
  sd.sm["radarState"] = SimpleNamespace(radarErrors=e2)
  assert sd.radar_fault()
  sd.sm["radarState"] = SimpleNamespace(radarErrors=RadarErrors(radarFault=False))
  assert not sd.radar_fault()


def _panda(**kw):
  return log.PandaState.new_message(**kw).as_reader()


def _old_panda_checks(CP, pandas):
  """The loop of update_events before kova_cpufix_1203."""
  out = []
  for i, ps in enumerate(pandas):
    if i < len(CP.safetyConfigs):
      mismatch = ps.safetyModel != CP.safetyConfigs[i].safetyModel or ps.safetyParam != CP.safetyConfigs[i].safetyParam or \
                 ps.alternativeExperience != CP.alternativeExperience
    else:
      mismatch = ps.safetyModel not in selfdrived.IGNORED_SAFETY_MODES
    out.append((mismatch, ps.safetyRxChecksInvalid, log.PandaState.FaultType.relayMalfunction in ps.faults))
  return tuple(out)


@pytest.mark.parametrize("pandas", [
  [],
  [{"safetyModel": "hyundaiCanfd", "safetyParam": 1}],
  [{"safetyModel": "hyundaiCanfd", "safetyParam": 2}],
  [{"safetyModel": "hyundai", "safetyParam": 1}],
  [{"safetyModel": "hyundaiCanfd", "safetyParam": 1, "alternativeExperience": 4}],
  [{"safetyModel": "hyundaiCanfd", "safetyParam": 1, "safetyRxChecksInvalid": True}],
  [{"safetyModel": "hyundaiCanfd", "safetyParam": 1, "faults": ["relayMalfunction"]}],
  [{"safetyModel": "hyundaiCanfd", "safetyParam": 1}, {"safetyModel": "silent"}],
  [{"safetyModel": "hyundaiCanfd", "safetyParam": 1}, {"safetyModel": "noOutput"}],
  [{"safetyModel": "hyundaiCanfd", "safetyParam": 1}, {"safetyModel": "elm327", "faults": ["relayMalfunction"]}],
])
def test_panda_checks_same_as_before(pandas):
  sd = _sd()
  msg = [_panda(**p) for p in pandas]
  sd.sm["pandaStates"] = msg
  assert sd.panda_checks() == _old_panda_checks(sd.CP, msg)


def test_panda_checks_follow_a_new_message():
  sd = _sd()
  ok = [_panda(safetyModel="hyundaiCanfd", safetyParam=1)]
  sd.sm["pandaStates"] = ok
  assert sd.panda_checks() == ((False, False, False),)
  assert sd.panda_checks() is sd.panda_checks()  # the same message: not looked at again
  sd.sm["pandaStates"] = [_panda(safetyModel="hyundaiCanfd", safetyParam=1, faults=["relayMalfunction"])]
  assert sd.panda_checks() == ((False, False, True),)
  sd.sm["pandaStates"] = [_panda(safetyModel="hyundaiCanfd", safetyParam=3)]
  assert sd.panda_checks() == ((True, False, False),)


class FakeSM(dict):
  def __init__(self, **services):
    super().__init__(**services)
    self.recv_frame = {"lateralManeuverPlan": 0, "alertDebug": 0}
    self.seen = dict.fromkeys(services, True)
    self.alive = dict.fromkeys(services, True)


class FakeParams:
  def __init__(self):
    self.values = {"ChestnutLoading": False, "ChestnutActive": None}
    self.reads = []

  def get_bool(self, key):
    self.reads.append(key)
    return bool(self.values[key])

  def get(self, key):
    self.reads.append(key)
    return self.values[key]


def test_params_still_read_every_step():
  # the big model loading state (Params written by modeld while driving) is followed at the next step (janpoo 07:43)
  sd = object.__new__(selfdrived.SelfdriveD)
  sd.sm = FakeSM(controlsState=log.ControlsState.new_message().as_reader(), deviceState=log.DeviceState.new_message().as_reader(),
                 modelV2=log.ModelDataV2.new_message().as_reader())
  sd.params = FakeParams()
  sd.events = Events()
  sd.big_model_loading = sd.big_model_active = sd.big_model_failed = False
  sd.big_model_ready_t = 0.
  sd.enabled = False
  sd.startup_event = None
  sd.initialized = False
  cs = car.CarState.new_message()
  sd.update_events(cs)
  assert EventName.bigModelLoading not in sd.events.names
  sd.params.values["ChestnutLoading"] = True
  sd.update_events(cs)
  assert EventName.bigModelLoading in sd.events.names
  sd.params.values["ChestnutLoading"] = False
  sd.update_events(cs)
  assert EventName.bigModelLoading not in sd.events.names
  assert sd.params.reads.count("ChestnutLoading") == 3 and sd.params.reads.count("ChestnutActive") == 3


# ***** A1: automatic engagement, once per step *****

class ReadsSM(dict):
  def __init__(self, now_ns, **services):
    super().__init__(**services)
    self.valid = dict.fromkeys(services, True)
    self.alive = dict.fromkeys(services, True)
    self.logMonoTime = dict.fromkeys(services, now_ns)


def test_step_reads_once_per_step(monkeypatch):
  calls = []
  real = aer.has_control_authority

  def counted(cp, pandas, **kw):
    calls.append(1)
    return real(cp, pandas, **kw)
  monkeypatch.setattr(aer, "has_control_authority", counted)

  cp = car.CarParams.new_message(safetyConfigs=[{"safetyModel": "hyundaiCanfd", "safetyParam": 1}]).as_reader()
  now = 10_000_000_000
  sm = ReadsSM(now, pandaStates=[_panda(safetyModel="hyundaiCanfd", safetyParam=1, controlsAllowed=True)],
               longitudinalPlan=log.LongitudinalPlan.new_message().as_reader(), carControl=car.CarControl.new_message().as_reader(),
               modelV2=log.ModelDataV2.new_message().as_reader(), radarState=log.RadarState.new_message().as_reader())
  events = Events()
  reads = aer.StepReads(cp, sm, events, now)
  assert reads.authority() and reads.authority() and reads.authority()
  assert len(calls) == 1
  assert reads.pandas_fresh() and reads.services_fresh() and reads.entry_unblocked()
  assert reads.lead_distance() == 0.0

  # the next step looks again: a panda that lost controls allowed and a blocking event are followed at once
  sm["pandaStates"] = [_panda(safetyModel="hyundaiCanfd", safetyParam=1, controlsAllowed=False)]
  events.add(EventName.pedalPressed)
  nxt = aer.StepReads(cp, sm, events, now + 10_000_000)
  assert not nxt.authority()
  assert len(calls) == 2
  assert not nxt.entry_unblocked()  # pedalPressed is a USER_DISABLE
  # a message older than 0.5 s is not fresh
  late = aer.StepReads(cp, sm, events, now + 600_000_000)
  assert not late.pandas_fresh() and not late.services_fresh()


def test_step_reads_values_like_before():
  cp = car.CarParams.new_message(safetyConfigs=[{"safetyModel": "hyundaiCanfd", "safetyParam": 1}]).as_reader()
  now = 5_000_000_000
  lead = log.RadarState.new_message(leadOne={"present": True, "dRel": 23.5}).as_reader()
  sm = ReadsSM(now, pandaStates=[_panda(safetyModel="hyundaiCanfd", safetyParam=1, controlsAllowed=True)],
               longitudinalPlan=log.LongitudinalPlan.new_message().as_reader(), carControl=car.CarControl.new_message().as_reader(),
               modelV2=log.ModelDataV2.new_message().as_reader(), radarState=lead)
  sm.valid["modelV2"] = False
  for event in (None, EventName.pedalPressed, EventName.buttonEnable, EventName.controlsMismatch):
    events = Events()
    if event is not None:
      events.add(event)
    reads = aer.StepReads(cp, sm, events, now)
    assert reads.authority() == aer.has_control_authority(cp, sm["pandaStates"])
    assert reads.services_fresh() == all(aer.fresh_message(sm, now, s) for s in aer.READY_SERVICES)
    assert reads.entry_unblocked() == (not any(events.contains(t) for t in aer.ENTRY_BLOCKING_EVENTS))
    assert reads.lead_distance() == aer.lead_distance(sm, now)
  assert aer.StepReads(cp, sm, Events(), now).lead_distance() == pytest.approx(23.5)


# ***** B: cruiseMismatch *****

@pytest.mark.parametrize("car_cruise,enabled,expected", [
  (False, False, False), (False, True, False), (True, True, False), (True, False, True),
])
def test_cruise_mismatch_only_car_on_openpilot_off(car_cruise, enabled, expected):
  cs = car.CarState.new_message(cruiseState={"enabled": car_cruise})
  assert selfdrived.car_cruise_without_openpilot(cs, enabled) is expected


def test_cruise_mismatch_threshold_and_event_unchanged():
  src = _src("selfdrive/selfdrived/selfdrived.py")
  assert "cruise_mismatch = car_cruise_without_openpilot(CS, self.enabled)" in src
  assert "if self.cruise_mismatch_counter > int(6. / DT_CTRL):\n        self.events.add(EventName.cruiseMismatch)" in src
  assert "not self.CP.pcmCruise)" not in src
  # still no alert of its own
  from openpilot.selfdrive.selfdrived.events import EVENTS
  assert EVENTS[EventName.cruiseMismatch] == {}


# ***** C: core placement *****

class Stop(Exception):
  pass


def _first_affinity(monkeypatch, module, fn):
  seen = []

  def record(cores):
    seen.append(list(cores))
    raise Stop
  monkeypatch.setattr(module, "set_core_affinity", record)
  with pytest.raises(Stop):
    fn()
  return seen


def test_navcamd_core_7_first(monkeypatch):
  from openpilot.kovapilot.navigation import navcamd
  assert navcamd.NAVCAMD_CORE == 7
  # the first thing main does, before its threads (v2 server) start
  assert _first_affinity(monkeypatch, navcamd, navcamd.main) == [[7]]


def test_gateway_core_7_first(monkeypatch):
  import importlib
  gateway = importlib.import_module("openpilot.kovapilot.gateway.__main__")
  assert gateway.GATEWAY_CORE == 7
  assert _first_affinity(monkeypatch, gateway, gateway.main) == [[7]]


def test_ui_core_6():
  src = _src("selfdrive/ui/ui.py")
  assert "UI_CORE = 6" in src
  assert "  cores = {UI_CORE, }" in src
  # the priorities stay: FIFO 53 offroad, nice 19 onroad
  assert "ONROAD_NICE = 19" in src
  assert "os.sched_param(Priority.CTRL_HIGH)" in src


def test_set_core_affinity_keeps_the_priority():
  # navcamd and the gateway only change their core: set_core_affinity does not touch the scheduler (normal priority stays)
  src = _src("common/realtime.py")
  body = src.split("def set_core_affinity", 1)[1].split("\ndef ", 1)[0]
  assert "sched_setaffinity" in body and "sched_setscheduler" not in body and "nice" not in body


def test_event_type_names_used():
  # the event types the step reads look for are the ones of the automatic engagement
  assert aer.ENTRY_BLOCKING_EVENTS == (ET.NO_ENTRY, ET.SOFT_DISABLE, ET.IMMEDIATE_DISABLE, ET.USER_DISABLE)
