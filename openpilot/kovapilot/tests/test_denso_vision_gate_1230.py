"""KOVA kova_sorfixc_1230 (janpoo 12/30 18:59:15 message 1587772047998718064 '나 B', 19:04:00 message 1587773241802489981 '승인'):
the Denso front radar (opendbc HyundaiKovaFlags.DENSO_RADAR, kova_sorfixb_1230) gives only the distance and the relative speed of
the lead the driving model sees (kovapilot/vehicle/denso_radar.py).
1 denso_vision_gated: a Hyundai / Kia with the mark only (no CarParams, no mark or another brand: False).
2 radard: on the Denso radar a lead comes and goes with the model - no low speed lead from a track alone, a model lead takes the
  values of the track the stock match picks (match_vision_to_track; kova_sorfixd_1230: only within 1.5 m aside and 3 m/s,
  test_denso_match_gate_1230.py) and is never replaced by a nearer slow track; the same inputs on a radar without the mark as
  before (the low speed lead on).
3 the cut-in (radar_cut_in.py): never runs on the Denso radar, as before elsewhere.
4 every other reader of radar objects: the Denso radar as with radarUnavailable, a radar without the mark as before.
KOVA: Denso 레이더 차 — 앞차는 비전이 정하고 맞춘 트랙의 값만, 그 밖에 레이더 물체를 쓰는 곳은 '레이더 없음'과 같게."""
import inspect
from pathlib import Path
from types import SimpleNamespace

import pytest

from opendbc.car.hyundai.values import HyundaiKovaFlags
from opendbc.car.structs import car
from openpilot.cereal import messaging
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.addon import plannerd as kova_plannerd
from openpilot.kovapilot.config import setting_conditions
from openpilot.kovapilot.gateway.radar_objects import LANE_EGO, LANE_RIGHT, RadarObjects, vision_only_radar
from openpilot.kovapilot.lateral.auto_lane_change import AutoLaneChange
from openpilot.kovapilot.longitudinal.lane_change_speed import LaneChangeSpeed
from openpilot.kovapilot.longitudinal.stand_creep import creep_car
from openpilot.kovapilot.tests import test_gateway_radar_objects as objs
from openpilot.kovapilot.tests import test_lead_go_1207 as scene
from openpilot.kovapilot.tests.test_camera_runtime import planner_inputs
from openpilot.kovapilot.tests.test_id4_official_plan_1222 import car_params
from openpilot.kovapilot.vehicle import denso_radar
from openpilot.kovapilot.vehicle.denso_radar import denso_vision_gated
from openpilot.selfdrive.controls import radard
from openpilot.selfdrive.controls.radard import RADAR_TO_CAMERA, RadarD

DENSO = int(HyundaiKovaFlags.DENSO_RADAR)
SORENTO = "KIA_SORENTO"


def cp(brand="hyundai", kova_flags=0):
  return car.CarParams.new_message(brand=brand, kovaFlags=kova_flags)


def sorento(kind):
  """The 2019 Sorento CarParams of each kind: denso (the mark, radar parsed), unavailable (no radar), other (a radar without the mark)."""
  CP = car_params(SORENTO)
  CP.radarUnavailable = kind == "unavailable"
  CP.kovaFlags = (int(CP.kovaFlags) | DENSO) if kind == "denso" else (int(CP.kovaFlags) & ~DENSO)
  return CP


# 1 the function ------------------------------------------------------------------------------------------------------------------

@pytest.mark.parametrize("brand,flags,expected", [
  ("hyundai", DENSO, True),
  ("hyundai", DENSO | int(HyundaiKovaFlags.CANFD_RADAR_GROUP3), True),
  ("hyundai", 0, False),
  ("hyundai", int(HyundaiKovaFlags.CANFD_RADAR_GROUP3), False),
  ("toyota", DENSO, False),
  ("tesla", DENSO, False),
  ("volkswagen", DENSO, False),
  ("", DENSO, False),
])
def test_gate_only_on_a_hyundai_with_the_mark(brand, flags, expected):
  builder = cp(brand, flags)
  assert denso_vision_gated(builder) is expected
  assert denso_vision_gated(builder.as_reader()) is expected


def test_gate_false_without_car_params():
  assert denso_vision_gated(None) is False
  assert denso_vision_gated(SimpleNamespace()) is False
  assert denso_vision_gated(SimpleNamespace(brand="hyundai")) is False
  assert denso_vision_gated(SimpleNamespace(brand="hyundai", kovaFlags=DENSO)) is True


def test_gate_value_comes_from_opendbc():
  src = Path(denso_radar.__file__).read_text()
  assert "HyundaiKovaFlags.DENSO_RADAR" in src and "1024" not in src
  assert denso_vision_gated(sorento("denso")) and not denso_vision_gated(sorento("other")) and not denso_vision_gated(sorento("unavailable"))


# 2 radard ------------------------------------------------------------------------------------------------------------------------

class FakeSM:
  def __init__(self):
    self.d = {}
    self.seen = {"modelV2": True}
    self.recv_frame = {"carState": 0}
    self.logMonoTime = {"modelV2": 0}

  def __getitem__(self, k):
    return self.d[k]

  def all_checks(self):
    return True


def _radar_data(points):
  msg = messaging.new_message("radarTracks")
  rt = msg.radarTracks
  rt.init("points", len(points))
  for p, (i, d, y, v) in zip(rt.points, points, strict=True):
    p.trackId, p.dRel, p.yRel, p.vRel = i, d, y, v
  return msg.as_reader().radarTracks


def _model_msg(lead_prob=0.0, lead_d=60.0, lead_v=0.0, lead_y=0.0):
  """lead_d: the model lead's radar distance (its x is lead_d + RADAR_TO_CAMERA)."""
  msg = messaging.new_message("modelV2")
  md = msg.modelV2
  md.position.x = [float(x) for x in range(0, 100, 3)]
  md.position.y = [0.0] * len(md.position.x)
  md.init("laneLines", 4)
  for line, o in zip(md.laneLines, (-5.25, -1.75, 1.75, 5.25), strict=True):
    line.x = list(md.position.x)
    line.y = [o] * len(md.position.x)
  md.laneLineProbs = [0.5, 0.9, 0.9, 0.5]
  md.meta.laneChangeState = "off"
  md.init("leadsV3", 3)
  for lead in md.leadsV3:
    lead.prob = lead_prob
    lead.x, lead.y, lead.v, lead.a = [lead_d + RADAR_TO_CAMERA], [lead_y], [lead_v], [0.0]
    lead.xStd, lead.yStd, lead.vStd = [1.0], [1.0], [1.0]
  return msg.as_reader().modelV2


def _run(points, denso, v_ego=1.0, frames=20, **lead):
  rd = RadarD(0.1)
  rd.kova_denso_vision = denso
  sm = FakeSM()
  cs = messaging.new_message("carState")
  cs.carState.vEgo = v_ego
  sm.d["carState"] = cs.as_reader().carState
  ones, twos = [], []
  for k in range(frames):
    sm.d["modelV2"] = _model_msg(**lead)
    sm.logMonoTime["modelV2"] = int(k * DT_MDL * 1e9)
    sm.recv_frame["carState"] += 1
    rd.update(sm, _radar_data(points(k) if callable(points) else points))
    ones.append(rd.radar_state.leadOne.to_dict())
    twos.append(rd.radar_state.leadTwo.to_dict())
  return ones, twos


SLOW = 1.0  # m/s: below radard V_EGO_STATIONARY (4 m/s, 14.4 km/h) - the low speed lead's speed


def test_radard_default_and_main_wiring():
  assert RadarD().kova_denso_vision is False
  assert "RD.kova_denso_vision = denso_vision_gated(CP)" in inspect.getsource(radard.main)


def test_no_model_lead_a_slow_track_alone_makes_no_lead_on_denso():
  # a standing object 5 m ahead, 0.2 m aside, the model sees no lead
  points = [(3, 5.0, 0.2, -SLOW)]
  denso, _ = _run(points, True)
  other, _ = _run(points, False)
  assert not any(ld["present"] for ld in denso)
  assert all(ld["present"] and ld["radar"] and ld["radarTrackId"] == 3 and ld["dRel"] == pytest.approx(5.0) for ld in other)


@pytest.mark.parametrize("d,y", [(0.8, 0.0), (5.0, -0.9), (12.0, 0.5), (24.9, 0.0)])
def test_every_low_speed_track_alone_makes_no_lead_on_denso(d, y):
  denso, _ = _run([(9, d, y, -SLOW)], True)
  other, _ = _run([(9, d, y, -SLOW)], False)
  assert not any(ld["present"] for ld in denso)
  assert other[-1]["present"] and other[-1]["radarTrackId"] == 9


def test_model_lead_with_a_matching_track_takes_the_track_values():
  # the model lead 5 m ahead standing, a track there: the track's distance, speed and Kalman values on both radars
  points = [(3, 5.0, 0.2, -SLOW)]
  denso, _ = _run(points, True, lead_prob=0.9, lead_d=5.3, lead_v=0.0)
  other, _ = _run(points, False, lead_prob=0.9, lead_d=5.3, lead_v=0.0)
  assert all(ld["present"] and ld["radar"] and ld["radarTrackId"] == 3 and ld["dRel"] == pytest.approx(5.0) for ld in denso)
  assert denso[-1]["modelProb"] == pytest.approx(0.9)
  assert [(ld["dRel"], ld["vRel"], ld["vLeadK"], ld["aLeadK"]) for ld in denso] == \
         [(ld["dRel"], ld["vRel"], ld["vLeadK"], ld["aLeadK"]) for ld in other]


def test_model_lead_without_a_matching_track_keeps_the_model_values():
  # the model lead 20 m ahead, the only track 40 m ahead (not within max(25 %, 5 m)): the model values on both radars
  points = [(4, 40.0, 0.2, -SLOW)]
  denso, _ = _run(points, True, lead_prob=0.9, lead_d=20.0, lead_v=0.0)
  other, _ = _run(points, False, lead_prob=0.9, lead_d=20.0, lead_v=0.0)
  assert all(ld["present"] and not ld["radar"] and ld["dRel"] == pytest.approx(20.0) for ld in denso)
  assert denso == other


def test_a_nearer_slow_track_never_replaces_the_model_lead_on_denso():
  # the model lead 20 m ahead, a slow track 8 m ahead 0.3 m aside (not matched): the model lead stays on Denso, the track leads elsewhere
  points = [(5, 8.0, 0.3, -SLOW)]
  denso, _ = _run(points, True, lead_prob=0.9, lead_d=20.0, lead_v=0.0)
  other, _ = _run(points, False, lead_prob=0.9, lead_d=20.0, lead_v=0.0)
  assert all(ld["present"] and not ld["radar"] and ld["dRel"] == pytest.approx(20.0) for ld in denso)
  assert all(ld["radar"] and ld["radarTrackId"] == 5 and ld["dRel"] == pytest.approx(8.0) for ld in other)


def test_a_nearer_slow_track_never_replaces_the_matched_track_on_denso():
  points = [(6, 15.0, 0.1, -SLOW), (7, 4.0, 0.4, -SLOW)]
  denso, _ = _run(points, True, lead_prob=0.9, lead_d=15.0, lead_v=0.0)
  other, _ = _run(points, False, lead_prob=0.9, lead_d=15.0, lead_v=0.0)
  assert all(ld["radar"] and ld["radarTrackId"] == 6 for ld in denso)
  assert all(ld["radar"] and ld["radarTrackId"] == 7 for ld in other)


def test_lead_goes_with_the_model_on_denso():
  # the model lead leaves (prob 0.9 -> 0.0) with the track still there: the lead goes after the stock prob filter, as without radar
  points = [(3, 5.0, 0.2, -SLOW)]
  rd = RadarD(0.1)
  rd.kova_denso_vision = True
  sm = FakeSM()
  cs = messaging.new_message("carState")
  cs.carState.vEgo = SLOW
  sm.d["carState"] = cs.as_reader().carState
  present = []
  for k in range(60):
    sm.d["modelV2"] = _model_msg(lead_prob=0.9 if k < 20 else 0.0, lead_d=5.3)
    sm.recv_frame["carState"] += 1
    rd.update(sm, _radar_data(points))
    present.append(rd.radar_state.leadOne.present)
  assert all(present[:20]) and not any(present[40:])


@pytest.mark.parametrize("lead", [{}, {"lead_prob": 0.9, "lead_d": 12.0, "lead_v": 9.0}])
def test_driving_the_same_on_both_radars(lead):
  # above 4 m/s and without a cut-in both radars give the same leads (the low speed lead never runs there) while the stock match's
  # pick is within the Denso radar's 1.5 m and 3 m/s (kova_sorfixd_1230: the model lead 30 m ahead at 15 m/s with track 1 at 7 m/s
  # moved to test_denso_match_gate_1230.py, the model values on Denso)
  points = [(1, 30.0, 0.3, -3.0), (2, 12.2, -0.2, -1.0), (3, 45.0, 3.5, 1.0)]
  assert _run(points, True, v_ego=10.0, **lead) == _run(points, False, v_ego=10.0, **lead)


@pytest.mark.parametrize("lead", [{}, {"lead_prob": 0.9, "lead_d": 5.3}, {"lead_prob": 0.9, "lead_d": 20.0}])
def test_lead_two_the_same_on_both_radars(lead):
  points = [(3, 5.0, 0.2, -SLOW), (5, 8.0, 0.3, -SLOW), (4, 40.0, 0.2, -SLOW)]
  assert _run(points, True, **lead)[1] == _run(points, False, **lead)[1]


# 3 the cut-in --------------------------------------------------------------------------------------------------------------------

def _cut_in_frames(k):
  # left side car at 20 m moving in at 0.8 m/s (radar yRel left +), as test_radar_cut_in
  return [(7, 20.0, 3.5 - 0.8 * DT_MDL * k, -2.0)]


def test_cut_in_never_runs_on_denso(monkeypatch):
  calls = []
  real = radard.RadarCutIn.update
  monkeypatch.setattr(radard.RadarCutIn, "update", lambda self, *a, **k: calls.append(1) or real(self, *a, **k))
  denso, _ = _run(_cut_in_frames, True, v_ego=20.0, frames=60)
  assert calls == [] and not any(ld["present"] for ld in denso)
  other, _ = _run(_cut_in_frames, False, v_ego=20.0, frames=60)
  assert len(calls) == 60 and other[-1]["present"] and other[-1]["radar"] and other[-1]["radarTrackId"] == 7


# 4 the other readers of radar objects ----------------------------------------------------------------------------------------------

KINDS = ("denso", "unavailable", "other")


def test_lane_change_speed_as_without_radar():
  got = {k: LaneChangeSpeed(sorento(k), enabled=True).supported for k in KINDS}
  assert got == {"denso": False, "unavailable": False, "other": True}


def test_lane_change_radar_sources_as_without_radar():
  got = {k: (lambda a: (a.radar.has_radar, a.front_cells.has_radar))(AutoLaneChange(sorento(k))) for k in KINDS}
  assert got == {"denso": (False, False), "unavailable": (False, False), "other": (True, True)}


def test_radar_tracks_condition_as_without_radar():
  got = {k: setting_conditions.radar_tracks(sorento(k)) for k in KINDS}
  assert got == {"denso": False, "unavailable": False, "other": True}


def test_stand_creep_car_as_without_radar():
  # CAN-FD only (stop_go_available): this CAN car has none with any radar
  assert {k: creep_car(sorento(k)) for k in KINDS} == dict.fromkeys(KINDS, False)


def _plannerd_first(monkeypatch, CP):
  params = Params()
  monkeypatch.setattr(kova_plannerd, "param_stamp", lambda *a: None)
  monkeypatch.setattr(kova_plannerd, "read_profiles", lambda p: {})
  monkeypatch.setattr(kova_plannerd.time, "monotonic_ns", lambda: 10_000_000_000)
  sm = planner_inputs(vEgo=0.0, vCruise=60.0)

  class SM(dict):
    logMonoTime = {"modelV2": 0}
  return next(kova_plannerd.plannerd_addon(CP, params, SM(sm)))


def test_plannerd_lane_change_speed_and_launch_as_without_radar(monkeypatch):
  got = {}
  for k in KINDS:
    out = _plannerd_first(monkeypatch, sorento(k))
    got[k] = (out["lane_change_speed"] is not None, out["launch"].radar_leads)
  assert got == {"denso": (False, False), "unavailable": (False, True), "other": (True, True)}


def _vision_lead(t):
  ld = scene.scene_lead(t)
  return None if ld is None else {**ld, "radar": False, "track": -1}


def _rows(rows):
  return [(r["t"], r["a"], r["stop"], r["src"], r["lg"]) for r in rows]


def test_launch_on_denso_as_with_a_vision_lead(monkeypatch):
  real = scene.LaunchRuntime

  def denso_runtime():
    out = real()
    out.radar_leads = False
    return out
  other = scene.drive()  # the scene's radar lead 3015 as before
  vision = scene.drive(lead=_vision_lead)  # a car without radar: the same lead from the model only
  monkeypatch.setattr(scene, "LaunchRuntime", denso_runtime)
  denso = scene.drive()
  assert _rows(denso) == _rows(vision)
  assert _rows(other) != _rows(vision)  # the scene follows the radar lead off elsewhere (test_lead_go_1207)


def _bytes(kind):
  return sorento(kind).to_bytes()


def test_vision_only_radar_reads_the_car_params():
  assert vision_only_radar(lambda: _bytes("denso")) is True
  assert vision_only_radar(lambda: _bytes("other")) is False
  assert vision_only_radar(lambda: _bytes("unavailable")) is False
  assert vision_only_radar(lambda: None) is False
  assert vision_only_radar(lambda: b"not car params") is False
  assert vision_only_radar(lambda: (_ for _ in ()).throw(OSError)) is False


def test_app_objects_on_denso_as_an_empty_radar():
  points = [objs._point(5, 12.3, 3.8, -1.25), objs._point(9, 25., -3.7, 2.)]
  lead = objs._lead(5)
  denso = objs._run(RadarObjects(car_params=lambda: _bytes("denso")), objs._sm(points, lead_one=lead))["objects"]
  empty = objs._run(RadarObjects(car_params=lambda: _bytes("unavailable")),
                    objs._sm([], lead_one=objs._lead(-1, radar=False)))["objects"]
  other = objs._run(RadarObjects(car_params=lambda: _bytes("other")), objs._sm(points, lead_one=lead))["objects"]
  before = objs._run(RadarObjects(car_params=lambda: None), objs._sm(points, lead_one=lead))["objects"]
  assert denso == empty == []
  assert other == before and len(other) == 2 and {o["lane"] for o in other} == {LANE_EGO, LANE_RIGHT}


def test_app_objects_read_the_car_params_once_while_current():
  reads = []
  tracker = RadarObjects(car_params=lambda: reads.append(1) or _bytes("denso"))
  points = [objs._point(5, 12.3, 3.8, -1.25)]
  objs._run(tracker, objs._sm(points), times=10)
  assert len(reads) == 1 and tracker.vision_only is True
  objs._run(tracker, objs._sm(points, radar_fresh=False), times=1)  # the tracks stop: read again when they come back
  assert tracker.vision_only is None
  objs._run(tracker, objs._sm(points), times=3)
  assert len(reads) == 2
