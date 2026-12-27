from types import SimpleNamespace

import pytest

from opendbc.car.hyundai.values import HyundaiFlags, HyundaiSafetyFlags
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from openpilot.kovapilot.tests.test_always_lateral_runtime import Drive, Events, _cp
from openpilot.kovapilot.vehicle.always_lateral import apply_always_on_lateral, apply_canfd_lateral_departure


def configured(*, auto_cruise, pcm, ev=True):
  cp = _cp(pcmCruise=pcm, openpilotLongitudinalControl=not pcm)
  if ev:
    cp.flags |= int(HyundaiFlags.EV)
    cp.safetyConfigs[-1].safetyParam |= int(HyundaiSafetyFlags.EV_GAS)
  apply_always_on_lateral(cp, True)
  apply_canfd_lateral_departure(cp, auto_cruise)
  return cp


class Departure(Drive):
  def step_at(self, second, *, gear="drive", speed=5., gas=False, brake=False, cancel=False, auto_off=True):
    ns = int(second * 1e9)
    self.cs.canValid = True
    self.cs.gearShifter = gear
    self.cs.vEgo = speed
    self.cs.vEgoCluster = speed
    self.cs.standstill = speed == 0.
    self.cs.gasPressed = gas
    self.cs.brakePressed = brake
    self.cs.buttonEvents = [{"type": "cancel", "pressed": True}] if cancel else []
    self.sm.valid = self.sm.alive = dict.fromkeys(("pandaStates", "longitudinalPlan", "carControl", "modelV2", "deviceState"), True)
    self.sm["deviceState"] = SimpleNamespace(started=True)
    self.sm.logMonoTime = dict.fromkeys(self.sm.valid, ns)
    self.sm["pandaStates"][0].safetyParam = self.rt.cp.safetyConfigs[-1].safetyParam
    self.sm["pandaStates"][0].alternativeExperience = self.rt.cp.alternativeExperience
    self.rt.update(self.cs, self.sm, Events(), self.enabled, initialized=True, auto_cruise_off=auto_off, now_ns=ns)
    return self.rt.engaged


@pytest.mark.parametrize("pcm", [False, True])
def test_only_independent_steering_arms_after_valid_departure(pcm):
  drive = Departure(configured(auto_cruise=False, pcm=pcm))
  assert not drive.step_at(1, gear="park", speed=0.)
  assert not drive.step_at(2)
  assert not drive.step_at(21.9, gas=True)
  assert not drive.step_at(22.0, gas=True)
  assert drive.step_at(22.1)
  assert drive.rt.active and not drive.enabled


@pytest.mark.parametrize("pcm", [False, True])
def test_auto_cruise_uses_its_existing_engagement_path(pcm):
  cp = configured(auto_cruise=True, pcm=pcm)
  assert not cp.alternativeExperience & ALTERNATIVE_EXPERIENCE.CANFD_LATERAL_DEPARTURE
  drive = Departure(cp)
  assert not drive.step_at(1, gear="park", speed=0., auto_off=False)
  assert not drive.step_at(2, auto_off=False)
  assert not drive.step_at(23, gas=True, auto_off=False)
  drive.enabled = True
  assert drive.step_at(24, auto_off=False)


def test_brake_and_cancel_block_automatic_departure():
  drive = Departure(configured(auto_cruise=False, pcm=True))
  assert not drive.step_at(1, gear="park", speed=0.)
  assert not drive.step_at(2)
  assert not drive.step_at(23, gas=True, brake=True)
  assert not drive.step_at(23.2, gas=True, cancel=True)
  assert not drive.step_at(24)
  assert not drive.step_at(25, gas=True)


def test_unverified_shifter_source_keeps_manual_engagement():
  cp = configured(auto_cruise=False, pcm=True, ev=False)
  assert not (cp.alternativeExperience & ALTERNATIVE_EXPERIENCE.CANFD_LATERAL_DEPARTURE)


def test_cancel_ends_lateral_departure_without_rearming():
  drive = Departure(configured(auto_cruise=False, pcm=True))
  assert not drive.step_at(1, gear="park", speed=0.)
  assert not drive.step_at(2)
  assert drive.step_at(23, gas=True)
  assert not drive.step_at(24, cancel=True)
  assert not drive.step_at(25, gas=True)
