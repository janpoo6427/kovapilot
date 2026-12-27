"""Optional BEV activity: actual producer evidence, not scalar defaults or engaged."""
from types import SimpleNamespace as NS

import pytest

from opendbc.car import structs
from openpilot.kovapilot.gateway.telemetry import road_scene
from openpilot.kovapilot.tests.test_gateway_radar_objects import NOW, _sm


KEYS = {"latActive", "longActive"}


def sample(lat=False, long=False):
  sm = _sm([])
  sm["carState"].canValid, sm["carState"].canTimeout = True, False
  cc = structs.CarControl.new_message(latActive=lat, longActive=long)
  cc.hudControl.leftLaneVisible = cc.hudControl.rightLaneVisible = True
  sm["carControl"] = cc.as_reader()
  sm["managerState"] = NS(processes=[NS(name=n, pid=i, running=True) for i, n in enumerate(("card", "controlsd"), 1)])
  sm.valid = dict(sm.valid, carControl=True, managerState=True)
  sm.alive = dict(sm.alive, carControl=True, managerState=True)
  sm.logMonoTime = dict(sm.logMonoTime, carControl=NOW-1, managerState=NOW-100)
  return sm


@pytest.mark.parametrize("lat,long", [(False, False), (False, True), (True, False), (True, True)])
def test_independent_flags_with_real_capnp_bools(lat, long):
  sm = sample(lat, long)
  scene = road_scene(sm, NOW)
  assert scene["latActive"] is lat and scene["longActive"] is long
  assert scene["engaged"] is True
  sm.valid["managerState"] = False
  assert {k: v for k, v in scene.items() if k not in KEYS} == road_scene(sm, NOW)


@pytest.mark.parametrize("service", ["managerState", "carControl", "carState"])
@pytest.mark.parametrize("fault", ["invalid", "dead", "future", "stale"])
def test_each_source_must_be_valid_and_fresh(service, fault):
  sm = sample(True, True)
  if fault == "invalid":
    sm.valid[service] = False
  elif fault == "dead":
    sm.alive[service] = False
  else:
    sm.logMonoTime[service] = NOW + (1 if fault == "future" else -2_000_000_001)
  assert not KEYS.intersection(road_scene(sm, NOW) or {})


@pytest.mark.parametrize("fault", ["controlsdStopped", "cardStopped", "joystick", "emptyCapnp", "noPid", "canInvalid", "canTimeout", "missingManager"])
def test_omit_without_onroad_producer_and_initialized_payload(fault):
  sm = sample()
  if fault == "emptyCapnp":
    sm["carControl"] = structs.CarControl.new_message().as_reader()
    assert sm["carControl"].latActive is False
  elif fault == "missingManager":
    del sm.valid["managerState"]
  elif fault == "noPid":
    sm["managerState"].processes[1].pid = 0
  elif fault == "joystick":
    sm["managerState"].processes.append(NS(name="joystickd", pid=7, running=True))
  elif fault.endswith("Stopped"):
    sm["managerState"].processes[0 if fault == "cardStopped" else 1].running = False
  else:
    sm["carState"].canTimeout = fault == "canTimeout"
    sm["carState"].canValid = fault != "canInvalid"
  assert not KEYS.intersection(road_scene(sm, NOW))


@pytest.mark.parametrize("earlier", [("carControl",), ("carState",), ("carControl", "carState")])
def test_newer_manager_snapshot_does_not_drop_still_fresh_control_flags(earlier):
  sm = sample(True, False)
  # Immediately after a 2 Hz manager update the latest 100 Hz samples can precede it.
  sm.logMonoTime.update(managerState=NOW - 1_000_000, carState=NOW, carControl=NOW)
  for service in earlier:
    sm.logMonoTime[service] = NOW - 7_000_000
  scene = road_scene(sm, NOW)
  assert scene["latActive"] is True and scene["longActive"] is False


def test_unsupported_scalar_fields_are_not_inferred_and_no_cross_source_carry():
  sm = sample(True, False)
  first = road_scene(sm, NOW)
  assert first["latActive"]
  car = sm["carState"]
  for key, value in {"aEgo": 0., "yawRate": 0., "gasPressed": False, "kovaGasDepth": 0., "fuelGauge": 0.}.items():
    setattr(car, key, value)
  assert road_scene(sm, NOW) == first
  assert not KEYS.intersection(road_scene(_sm([]), NOW))


def test_missing_malformed_flag_is_not_coerced_or_copied_from_other_axis():
  sm = sample()
  sm["carControl"] = NS(hudControl=NS(leftLaneVisible=True, rightLaneVisible=True), latActive=False, longActive=1)
  scene = road_scene(sm, NOW)
  assert scene["latActive"] is False and "longActive" not in scene
