"""KOVA lane line camera at the navigation outermost-lane block (steering.lane_camera_nav_edge, kova_laneguardfix_1203):
the automatic lane change (kovapilot/lateral/auto_lane_change.py) with kovaLaneLine as modeld gets it. Rule R lifts only
the nav_edge block of the blinker side in 2, records only in 1, does nothing in 0, and never blocks; every other block
stays. The process side (counting, kovalaned, manager) is in test_lane_camera_process.py."""
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.cereal import log
from openpilot.cereal.messaging import log_from_bytes, new_message
from openpilot.kovapilot.config.kova_params import KovaParamsStore
from openpilot.kovapilot.lateral.auto_lane_change import MODE_AUTO, AutoLaneChange, AutoState, LaneCameraRelease
from openpilot.kovapilot.tests.test_auto_blinker import FRAME_NS, SEC, SM, NavDrive
from openpilot.kovapilot.tests.test_auto_lane_change import car_params, model, no_tracks
from openpilot.kovapilot.tests.test_kova_params import MemoryBackend
from openpilot.kovapilot.vision.lane_camera import LANE_CAMERA_KEY, MODE_OFF, MODE_RECORD, MODE_RELEASE

LCS = log.LaneChangeState
REPO = Path(__file__).resolve().parents[3]


class LaneDrive(NavDrive):
  """NavDrive (DesireHelper + AutoLaneChange + NavBlinker as modeld runs them) with kovaLaneLine received at
  now - age (None: no kovaLaneLine in sm, as with the setting 0 or old logs)."""

  def __init__(self, lanes=(3, 1), lane_camera=MODE_RELEASE, left=3, right=0, age=0.0, valid=True, **kw):
    self.line = SimpleNamespace(valid=valid, leftDashedCount=left, rightDashedCount=right)
    self.age = age
    self.lane_camera_value = lane_camera
    self.releases = []
    kw.setdefault("mode", MODE_AUTO)
    super().__init__(lanes=lanes, **kw)
    self.releases = []

  def step(self, n=1):
    for _ in range(n):
      if self.lane_camera_value is not None:
        self.alc.lane_camera_fixed = self.alc.lane_camera_mode = self.lane_camera_value
      self.now += FRAME_NS
      m = model(self.offset, left_lane=self.left_lane)
      items = {"carState": self.cs, "carControl": self.cc, "driverMonitoringState": self.dm, "kovaNavigation": self.nav}
      times = {"kovaNavigation": self.now}
      if self.age is not None:
        items["kovaLaneLine"] = self.line
        times["kovaLaneLine"] = self.now - int(self.age * SEC)
      sm = SM(items, times)
      if self.radar:
        sm["radarTracks"] = no_tracks()
      driver_cs = self.nb.driver_blinkers(self.cs) if hasattr(self.cs, "blinkerStalkFresh") else self.cs
      self.alc.update(sm, m, self.dh.lane_change_state, self.lane_change_prob, driver_cs, self.now)
      self.dh.update(driver_cs, self.cc.latActive, self.lane_change_prob, self.alc)
      self.alc.publish_state(self.dh.lane_change_state)
      if hasattr(self.cs, "blinkerStalkFresh"):
        self.signal = self.nb.update(sm, self.now, self.dh.lane_change_state, self.dh.lane_change_direction)
      self.states.append((self.dh.lane_change_state, self.dh.lane_change_direction, self.alc.state))
      self.releases.append(self.alc.lane_camera_release)
    return self.dh.lane_change_state


def started(d):
  return any(s[0] == LCS.laneChangeStarting for s in d.states)


def blocked_at_edge(d):
  return not started(d) and d.dh.lane_change_state == LCS.preLaneChange and d.alc.state == AutoState.edgeLane and \
    d.alc.reason == "nav_edge"


@pytest.mark.parametrize("lanes,side,left,right", [((3, 1), "left", 3, 0), ((3, 3), "right", 0, 3), ((1, 1), "left", 5, 0),
                                                   ((1, 1), "right", 0, 4)])
def test_release_lifts_the_blinker_side_block(lanes, side, left, right):
  d = LaneDrive(lanes=lanes, left=left, right=right)
  d.blinker(side)
  d.seconds(3.0)
  assert started(d)
  first_start = next(i for i, s in enumerate(d.states) if s[0] == LCS.laneChangeStarting)
  assert LaneCameraRelease.released in d.releases[:first_start + 1]
  assert all(s[2] != AutoState.edgeLane for s in d.states)  # no 'Outermost Lane' alert while released
  assert set(d.releases) <= {LaneCameraRelease.released, LaneCameraRelease.none}


@pytest.mark.parametrize("case", ["two_dashed", "stale", "invalid", "other_side", "no_message", "mode_off", "mode_record"])
def test_block_stays_without_rule_r_or_in_0_and_1(case):
  kw = {}
  if case == "two_dashed":
    kw = {"left": 2}
  elif case == "stale":
    kw = {"age": 1.6}  # the last result older than 1.5 s (12/07 janpoo B 1.5 s; 0.9 / 0.8 s before)
  elif case == "invalid":
    kw = {"valid": False}
  elif case == "other_side":
    kw = {"left": 0, "right": 9}  # only the other side dashed
  elif case == "no_message":
    kw = {"age": None}
  elif case == "mode_off":
    kw = {"lane_camera": MODE_OFF}
  elif case == "mode_record":
    kw = {"lane_camera": MODE_RECORD}
  d = LaneDrive(lanes=(3, 1), **kw)
  d.blinker("left")
  d.seconds(3.0)
  assert blocked_at_edge(d)
  if case == "mode_record":  # recorded: the block would have been lifted every frame it applied
    assert LaneCameraRelease.wouldRelease in d.releases and LaneCameraRelease.released not in d.releases
  else:
    assert set(d.releases) == {LaneCameraRelease.none}


def test_freshness_edge_and_rule_r_from_the_message():
  d = LaneDrive(lanes=(3, 1), age=1.5)  # exactly 1.5 s old still counts (12/07 janpoo B 1.5 s; 0.8 s before)
  d.blinker("left")
  d.seconds(3.0)
  assert started(d)


def test_other_blocks_stay_when_released():
  # blind spot car on that side: released, but the start waits (blind spot) and never starts while it stays
  d = LaneDrive(lanes=(3, 1))
  d.cs.leftBlindspot = True
  d.blinker("left")
  d.seconds(3.0)
  assert not started(d) and LaneCameraRelease.released in d.releases and d.alc.state != AutoState.edgeLane
  assert d.alc.block_reason(log.LaneChangeDirection.left) not in ("", "nav_edge", "delay")
  # no side lane seen by the model: released, but it waits for the lane
  d = LaneDrive(lanes=(3, 1))
  d.left_lane = False
  d.blinker("left")
  d.seconds(3.0)
  assert not started(d) and LaneCameraRelease.released in d.releases and d.alc.state != AutoState.edgeLane
  assert d.alc.block_reason(log.LaneChangeDirection.left) not in ("", "nav_edge", "delay")
  # slow: the speed check comes before nav_edge, nothing is recorded
  d = LaneDrive(lanes=(3, 1))
  d.cs.vEgo = 20 / 3.6
  d.blinker("left")
  d.seconds(3.0)
  assert not started(d) and set(d.releases) == {LaneCameraRelease.none}
  # driver monitoring warning: released, still no start
  d = LaneDrive(lanes=(3, 1))
  d.dm.alertLevel = log.DriverMonitoringState.AlertLevel.one
  d.blinker("left")
  d.seconds(3.0)
  assert not started(d) and LaneCameraRelease.released in d.releases and d.alc.reason == "driver_monitoring"


@pytest.mark.parametrize("left", [0, 3])
@pytest.mark.parametrize("lane_camera", [MODE_OFF, MODE_RECORD, MODE_RELEASE])
def test_never_adds_a_block(lane_camera, left):
  # not the outermost lane: solid or dashed results change nothing, the start is as without the lane camera
  d = LaneDrive(lanes=(3, 2), lane_camera=lane_camera, left=left)
  d.blinker("left")
  d.seconds(3.0)
  base = LaneDrive(lanes=(3, 2), lane_camera=None, age=None)
  base.blinker("left")
  base.seconds(3.0)
  assert started(d) and d.states == base.states and set(d.releases) == {LaneCameraRelease.none}


def test_nudge_mode_is_not_changed():
  d = LaneDrive(lanes=(3, 1), mode=1)  # on steering input: no automatic start, nothing to lift
  d.blinker("left")
  d.seconds(3.0)
  assert not started(d) and set(d.releases) == {LaneCameraRelease.none}


def test_setting_is_read_again_at_once():
  backend = MemoryBackend()
  store = KovaParamsStore(backend)
  store.update("steering.lane_change_mode", 2, store.document()["revision"], is_offroad=True)

  class Params:
    def get(self, key, *a, **k):
      return backend.get(key)

    def put(self, key, value, *a, **k):
      backend.put(key, value)

    def get_param_path(self, key):
      return "/nonexistent/KovaParams"

  d = LaneDrive(lanes=(3, 1), lane_camera=None)
  d.alc = AutoLaneChange(car_params(True), Params())
  assert d.alc.lane_camera_mode == MODE_OFF and d.alc.mode == MODE_AUTO
  d.seconds(2.0)
  d.states, d.releases = [], []
  d.blinker("left")
  d.seconds(1.5)
  assert blocked_at_edge(d)
  store.update(LANE_CAMERA_KEY, MODE_RELEASE, store.document()["revision"], is_offroad=False)
  d.seconds(2.5)  # read within a second, then the start delay
  assert d.alc.lane_camera_mode == MODE_RELEASE and started(d)


def test_record_field_and_modeld_wiring():
  msg = new_message("modelV2")
  msg.modelV2.meta.kovaLaneCameraRelease = LaneCameraRelease.wouldRelease
  assert log_from_bytes(msg.to_bytes()).modelV2.meta.kovaLaneCameraRelease == LaneCameraRelease.wouldRelease
  assert new_message("modelV2").modelV2.meta.kovaLaneCameraRelease == LaneCameraRelease.none
  assert log.ModelDataV2.MetaData.schema.fields["kovaLaneCameraRelease"].proto.ordinal.explicit == 17
  assert log.ModelDataV2.MetaData.schema.fields["kovaLaneCenteringAccel"].proto.ordinal.explicit == 16
  source = (REPO / "openpilot/selfdrive/modeld/modeld.py").read_text()
  assert '"kovaLaneLine"])' in source and "meta.kovaLaneCameraRelease = ALC.lane_camera_release" in source
