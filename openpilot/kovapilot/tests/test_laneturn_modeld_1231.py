"""KOVA kova_laneturn_1231 (janpoo 12/30 12:41:01 글 1587676860186238998 '1. A 2. 승인', 12/31 07:08:47 글 1587955641354293329 'B'):
Lane Turn around modeld - the setting (labs, openpilot longitudinal applied, read through the real path: kova_values + car_effective)
and the frames from saving it off while on to (a) the first model frame with no turn desire and (b) the frame its turn places were
cleared (model frames of 50 ms in this test, not a car time); LaneCurvature adding no lane centering and no VW lane guard while it
is on and the same as before when it is not; the telemetry laneTurn; the lane change and the automatic lane change block as they
are (DesireHelper + AutoLaneChange + NavBlinker of test_auto_blinker.NavDrive); the words of the setting texts.
KOVA: Lane Turn 둘레 — 설정 읽기·끈 뒤 (가)(나) 장 수 · 가운데 보정·넘음 방지 더하기 0 · telemetry · 차선 변경 그대로 · 글.
"""
import json
from types import SimpleNamespace

import openpilot.cereal.messaging as messaging
from opendbc.car.structs import car
from openpilot.cereal import custom, log
from openpilot.kovapilot.config.kova_params import bundled_setting
from openpilot.kovapilot.lateral.lane_turn import LANE_TURN_KEY, READ_EVERY_ON, LaneTurnModeld, read_lane_turn, running_lane_turn
from openpilot.kovapilot.navigation.nav_blinker import LEFT, MODE_OFF, MODE_TURN
from openpilot.kovapilot.tests.test_auto_blinker import SM, TS, NavDrive, navigation
from openpilot.kovapilot.tests.test_auto_lane_change import model, no_tracks
from openpilot.kovapilot.tests.test_gateway_apply_states import car_params
from openpilot.kovapilot.tests.test_lateral_delay_1219 import FakeParams
from openpilot.kovapilot.tests.test_laneturn_memory_1231 import Model
from openpilot.kovapilot.tests.test_laneturn_state_1231 import Turn

ON = {"labs.enabled": 1, LANE_TURN_KEY: 1}


def _reader(raw):
  return messaging.log_from_bytes(raw, car.CarParams)


def test_the_setting_runs_only_with_labs_on_and_openpilot_longitudinal_and_reads_off_on_any_fault():
  long, stock = car_params(long=True), car_params(long=False)
  assert running_lane_turn(FakeParams(long, ON), _reader(long)) is True
  assert running_lane_turn(FakeParams(long, {**ON, "labs.enabled": 0}), _reader(long)) is False
  assert running_lane_turn(FakeParams(long, {"labs.enabled": 1}), _reader(long)) is False  # the default 0
  assert running_lane_turn(FakeParams(stock, ON), _reader(stock)) is False  # not openpilot longitudinal: off as run
  for saved, want in ((0, 0), (1, 1), (2, 0), ("1", 0)):
    assert read_lane_turn(FakeParams(long, {LANE_TURN_KEY: saved})) == want, saved
  assert read_lane_turn(FakeParams(long, broken=True)) == 0
  w = Turn()
  w.lt = LaneTurnModeld(_reader(stock), FakeParams(stock, ON))  # the real read on a car without openpilot longitudinal
  w.cs.leftBlinker = True
  assert w.step(30) is None
  s = bundled_setting(LANE_TURN_KEY)
  assert (s["groupId"], s["offValue"], s["defaultValue"], s["applyPolicy"], s["options"]) == ("labs", 0, 0, "immediate", [0, 1])
  assert {d.get("setting") for d in s["dependencies"]} == {"labs.enabled", "cruise.openpilot_longitudinal"}
  assert any(d.get("condition") == "openpilotLongitudinalApplied" for d in s["dependencies"])


def test_saving_it_off_while_on_stops_the_desire_and_clears_within_read_every_on_frames():
  raw = car_params(long=True)
  frames = []
  for phase in range(READ_EVERY_ON):
    params = FakeParams(raw, ON)
    w = Turn(model=Model(132, seed=phase))
    w.lt = LaneTurnModeld(_reader(raw), params)
    w.cs.leftBlinker = True
    assert w.step(30) == LEFT  # read at frames 0, 10, 20 (while on every READ_EVERY_ON frames), the next read at 30
    w.step(phase)
    params.kova = {"schemaVersion": 1, "revision": 2, "values": {**ON, LANE_TURN_KEY: 0}}  # the app saves it off
    saved = len(w.sent)  # the first frame after the save
    while w.lt.clears == 0:
      w.step()
      assert len(w.sent) - saved <= 2 * READ_EVERY_ON
    stop = next(i for i in range(saved, len(w.sent)) if w.sent[i][1] == 0)
    frames.append((stop - saved, len(w.sent) - 1 - saved))
    assert w.record()[2] == "setting_off" and not w.model.memory()[..., 1:3].any()
  # (a) the desire stopped and (b) the turn places cleared in the same model frame: 1 frame when the save came just before a read,
  # else up to READ_EVERY_ON (10 frames = 0.5 s at 20 Hz; the target is 1 s)
  assert frames == [(1, 1)] + [(READ_EVERY_ON + 1 - p, READ_EVERY_ON + 1 - p) for p in range(1, READ_EVERY_ON)]
  assert max(a for a, _ in frames) == READ_EVERY_ON


def test_the_texts_say_what_it_does_and_not_checked_on_a_car():
  s = bundled_setting(LANE_TURN_KEY)
  ko, en = s["description"]["ko"], s["description"]["en"]
  assert ko.endswith("차에서는 아직 확인 전입니다.") and en.endswith("Not checked on a car yet.")
  for text in (ko, s["title"]["ko"], s["statusTitle"]["ko"]):
    assert "지원" not in text and "꺾" not in text
  assert "support" not in en.lower() and "Turn intent" == s["statusTitle"]["en"]
  assert json.dumps(s, ensure_ascii=False).count("TMAP") >= 1


def _curvature(monkeypatch, lane_turn_on):
  """LaneCurvature.update with lane centering giving 0.002, a VW lane guard 0.003, nothing else; the curvature it sends."""
  from openpilot.kovapilot.addon import modeld as kova
  monkeypatch.setattr(kova, "lane_centering_model_key", lambda *a, **k: "key")
  lc = kova.LaneCurvature(None)
  lc.guard = SimpleNamespace(update=lambda *a: 0.003)
  if lane_turn_on is not None:
    LaneTurnModeld(None, None, curvature=lc, setting=1).side = LEFT if lane_turn_on else None
  lcn = SimpleNamespace(model_key="key", set_model_key=lambda key: None, update_modeld=lambda *a: 0.002,
                        publish=lambda meta: setattr(meta, "kovaLaneCenteringAccel", 0.3))
  alc = SimpleNamespace(assist_curvature=lambda *a: 0.0, return_curvature=lambda *a: None, settle_curvature=lambda *a: None)
  send = messaging.new_message("modelV2")
  action = log.ModelDataV2.Action(desiredCurvature=0.01)
  send.modelV2.action.desiredCurvature = 0.01
  meta = custom.KovaModelMeta.new_message()
  models = SimpleNamespace(big_sha=None, provenance=SimpleNamespace(record=dict))
  lc.update({}, send, meta, SimpleNamespace(lane_change_state=0), alc, lcn, None, 5.0, action, action, False, models)
  return float(send.modelV2.action.desiredCurvature), meta.kovaLaneCenteringAccel


def test_lane_curvature_adds_no_centering_and_no_lane_guard_while_it_is_on_and_is_as_before_otherwise(monkeypatch):
  import pytest
  from openpilot.kovapilot.lateral.lane_centering import corrected_curvature
  base = _curvature(monkeypatch, None)  # no Lane Turn: lane centering, then the lane guard on top, the record from lane centering
  assert base[0] == pytest.approx(corrected_curvature(0.01, 0.002) + 0.003, abs=1e-7) and base[1] == pytest.approx(0.3)
  assert _curvature(monkeypatch, False) == base  # Lane Turn there but not on: byte for byte as before
  assert _curvature(monkeypatch, True) == (float(log.ModelDataV2.Action(desiredCurvature=0.01).desiredCurvature), 0.0)


def test_the_telemetry_lane_turn_only_from_a_fresh_valid_record():
  from openpilot.kovapilot.gateway.telemetry import road_scene

  class Sample(dict):
    pass

  meta = custom.KovaModelMeta.new_message(laneTurnDirection="left", laneTurnState="active", laneTurnReason="on_lever")
  sm = Sample(carState=car.CarState.new_message(vEgo=5.0, gearShifter="drive"), kovaModelMeta=meta,
              selfdriveState=log.SelfdriveState.new_message(enabled=False))
  sm.valid = {"carState": True, "selfdriveState": True, "kovaModelMeta": True, "modelV2": False, "kovaNavigation": False}
  sm.alive = dict(sm.valid)
  sm.logMonoTime = dict.fromkeys(sm.valid, 1_000_000_000)
  assert road_scene(sm, 1_000_000_001)["laneTurn"] == {"direction": "left", "state": "active", "reason": "on_lever"}
  sm.logMonoTime["kovaModelMeta"] = 1_000_000_001 - 600_000_000  # older than 0.5 s: left out
  assert "laneTurn" not in road_scene(sm, 1_000_000_001)
  sm.logMonoTime["kovaModelMeta"] = 1_000_000_000
  sm.valid["kovaModelMeta"] = False
  assert "laneTurn" not in road_scene(sm, 1_000_000_001)
  sm.valid["kovaModelMeta"] = True
  sm["kovaModelMeta"] = custom.KovaModelMeta.new_message()
  assert road_scene(sm, 1_000_000_001)["laneTurn"] == {"direction": "none", "state": "off", "reason": None}


# ---- the lane change first, the automatic lane change block as it is --------------------------------------------------------
LCS = log.LaneChangeState


class TurnDrive(NavDrive):
  """NavDrive (AutoLaneChange.update, DesireHelper.update, NavBlinker.update as modeld runs them) + LaneTurnModeld.update between
  DesireHelper and NavBlinker as in modeld; cruise cell 'on'; lamp: the car lamp follows NavBlinker's request."""

  def __init__(self, lamp=False, **kw):
    self.lt = LaneTurnModeld(None, None, setting=1)
    self.lt.before_run(Model(132), None, {"desire_pulse": [0.0] * 8})
    self.lamp, self.turn = lamp, []
    self.kss = SimpleNamespace(laneTurnCruise="on", active=True, alwaysOnLateralDriverOff=False, alwaysOnLateralActive=False)
    super().__init__(**kw)
    self.cc.orientationNED = [0.0, 0.0, 0.0]

  def step(self, n=1):
    for _ in range(n):
      self.now += 50_000_000
      kss = self.kss
      sm = SM({"carState": self.cs, "carControl": self.cc, "driverMonitoringState": self.dm, "kovaDriverMonitoring": self.dm,
               "kovaNavigation": self.nav, "kovaSelfdriveState": kss},
              {"kovaNavigation": self.now, "kovaSelfdriveState": self.now})
      sm.valid = {"kovaSelfdriveState": True}
      if self.radar:
        sm["radarTracks"] = no_tracks()
      m = model(self.offset, left_lane=self.left_lane)
      driver_cs = self.nb.driver_blinkers(self.cs) if hasattr(self.cs, "blinkerStalkFresh") else self.cs
      self.alc.update(sm, m, self.dh.lane_change_state, self.lane_change_prob, driver_cs, self.now)
      self.dh.update(driver_cs, self.cc.latActive, self.lane_change_prob, self.alc)
      self.alc.publish_state(self.dh.lane_change_state)
      if hasattr(self.cs, "blinkerStalkFresh"):  # as NavDrive: from the end of its settle
        self.lt.update(sm, SimpleNamespace(desireState=[0.0] * 8), SimpleNamespace(), self.dh, self.nb, self.alc, driver_cs, self.now)
        self.signal = self.nb.update(sm, self.now, self.dh.lane_change_state, self.dh.lane_change_direction)
      if self.lamp:
        self.cs.leftBlinker, self.cs.rightBlinker = self.signal == TS.left, self.signal == TS.right
      self.turn.append(self.lt.side)
      self.states.append((self.dh.lane_change_state, self.dh.lane_change_direction, self.alc.state))
    return self.dh.lane_change_state


def _speed_up(d, to_kph=45.0):
  while d.cs.vEgo < to_kph / 3.6:
    d.cs.vEgo += 0.05  # 1 m/s² at 20 Hz
    d.step()
  d.step(60)


def test_the_driver_signal_held_from_lane_turn_past_the_lane_change_speed_starts_no_lane_change():
  d = TurnDrive(blinker_mode=MODE_OFF)
  d.nav, d.cs.vEgo, d.states = navigation(12, 80.0), 20 / 3.6, []
  d.cs.leftBlinker = True
  d.step()
  assert d.lt.side == LEFT
  _speed_up(d)
  assert LEFT in d.turn and d.turn[-1] is None  # ended above 28 km/h
  assert all(state == LCS.off for state, _, _ in d.states)


def test_the_automatic_turn_signal_lamp_of_a_turn_starts_lane_turn_and_no_lane_change():
  d = TurnDrive(lamp=True, blinker_mode=MODE_TURN)
  d.nav, d.cs.vEgo, d.states = navigation(12, 35.0), 20 / 3.6, []  # within the 7 s start distance of 20 km/h (38.9 m)
  d.step(40)
  assert d.signal == TS.left and LEFT in d.turn
  _speed_up(d)
  assert all(state == LCS.off for state, _, _ in d.states)
