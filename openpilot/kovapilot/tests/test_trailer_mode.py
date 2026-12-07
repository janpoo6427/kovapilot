import pytest

from opendbc.car.structs import CarState
from opendbc.car.hyundai.trailer import TrailerStateObserver
from openpilot.cereal import log
from openpilot.kovapilot.config.kova_params import KovaParamsApplyPolicyError, KovaParamsStore, bundled_setting
from openpilot.kovapilot.hud.lane_display import lane_change_available
from openpilot.kovapilot.lateral.auto_lane_change import AutoLaneChange, MODE_AUTO, MODE_NUDGE, TRAILER_MODE_KEY
from openpilot.kovapilot.tests.test_auto_lane_change import Drive, LCD, LCS, car_params
from openpilot.kovapilot.tests.test_settings_structure import FakeParams


def test_trailer_mode_requires_parked_settings_write():
  store = KovaParamsStore(FakeParams())
  with pytest.raises(KovaParamsApplyPolicyError):
    store.update(TRAILER_MODE_KEY, 1, 0, is_offroad=False)
  store.update(TRAILER_MODE_KEY, 1, 0, is_offroad=False, is_parked=True)
  assert store.values()[TRAILER_MODE_KEY] == 1


@pytest.mark.parametrize("mode", [MODE_NUDGE, MODE_AUTO])
@pytest.mark.parametrize("state,enabled", [("unknown", True), ("disconnected", True), ("connected", False)])
def test_trailer_mode_preserves_reference_when_inactive(mode, state, enabled):
  reference = Drive(mode=mode)
  candidate = Drive(mode=mode)
  assert not reference.alc.trailer_mode
  assert bundled_setting(TRAILER_MODE_KEY)["defaultValue"] == 0
  candidate.alc.trailer_mode = enabled
  candidate.cs.trailerState = CarState(trailerState=state).trailerState
  for drive in (reference, candidate):
    drive.blinker("left")
    drive.step()
    drive.cs.steeringPressed = True
    drive.cs.steeringTorque = 500.0
    drive.lane_change_prob = 0.9
    drive.seconds(1.5)
  assert candidate.states == reference.states
  assert candidate.dh.desire == reference.dh.desire == log.Desire.laneChangeLeft


@pytest.mark.parametrize("mode", [MODE_NUDGE, MODE_AUTO])
def test_attachment_cancels_pending_change_and_holds_until_fresh_request(mode):
  drive = Drive(mode=mode)
  drive.alc.trailer_mode = True
  drive.blinker("left")
  drive.step()
  assert drive.dh.lane_change_state == LCS.preLaneChange
  for state in ("connected", "staleConnected", "disconnected"):
    drive.cs.trailerState = CarState(trailerState=state).trailerState
    drive.cc.enabled = False
    drive.step()
    drive.cc.enabled = True
    drive.cs.steeringPressed = True
    drive.cs.steeringTorque = 500.0
    drive.seconds(1.5)
    assert drive.dh.lane_change_state == LCS.off
    assert drive.dh.desire == log.Desire.none
    assert not lane_change_available(drive.alc, drive.cs, LCD.left)
    assert drive.cc.latActive

  drive.blinker(None)
  drive.step()
  drive.blinker("left")
  drive.lane_change_prob = 0.9
  drive.seconds(1.5)
  assert drive.dh.desire == log.Desire.laneChangeLeft


def test_attachment_leaves_an_in_progress_change_on_existing_path():
  drive = Drive()
  drive.alc.trailer_mode = True
  drive.blinker("left")
  drive.seconds(1.2)
  assert drive.dh.lane_change_state == LCS.laneChangeStarting
  drive.lane_change_prob = 0.9
  drive.cs.trailerState = "connected"
  drive.step()
  assert drive.dh.lane_change_state == LCS.laneChangeStarting
  assert not drive.alc.returning
  assert not lane_change_available(drive.alc, drive.cs, LCD.right)

  drive.lane_change_prob = 0.0
  drive.seconds(0.6)
  assert drive.dh.lane_change_state == LCS.off
  drive.blinker(None)
  drive.step()
  drive.blinker("right")
  drive.seconds(1.5)
  assert drive.dh.lane_change_state == LCS.off


def test_can_signal_and_saved_setting_drive_lane_change_inhibition():
  drive = Drive()
  drive.alc = AutoLaneChange(car_params(True), params=FakeParams({TRAILER_MODE_KEY: 1}), mode=MODE_AUTO)
  drive.seconds(3.0)
  observer = TrailerStateObserver(0)
  frame = (0x437, bytes([1]) + bytes(7), 0)
  drive.cs.trailerState = CarState(trailerState=observer.update([(1_000_000_000, [frame])])).trailerState
  drive.blinker("left")
  drive.seconds(1.5)
  assert drive.dh.lane_change_state == LCS.off
  assert drive.alc.trailer_blocked
