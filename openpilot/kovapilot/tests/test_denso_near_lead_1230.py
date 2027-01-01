"""KOVA kova_sorfixe_1230 (janpoo 12/30 21:51:20 message 1587815352358674585 'B', the parent's 21:47 message 1587814331511349440):
on the Denso front radar, below 30 km/h, a model lead that took a track's values (vehicle/denso_radar.py denso_match_ok,
kova_sorfixd_1230) takes the nearer of the track's distance and the model's own (the model x minus radard RADAR_TO_CAMERA, as radard
gives a model lead) - vehicle/denso_radar.py denso_near_distance through addon/radard.py denso_near_leads, leadOne and leadTwo. The
relative speed, the speed, the Kalman values, the side and radar=True stay the track's. At or above 30 km/h (strictly below only),
without a match and on every other car (a radar without the mark, no radar, another brand) as before: the same inputs give the
stock match's track. carState.vEgo is a Float32: 30 / 3.6 itself is stored as 8.3333330 m/s (29.999999 km/h) and counts as below;
the first Float32 at or above 30 / 3.6 (30.000002 km/h) does not.
KOVA: Denso 레이더 — 시속 30 km 미만에서 맞춘 트랙 앞차는 거리만 트랙·비전 가운데 가까운 쪽(속도·가속은 트랙), 30 km 이상·못 맞춤·다른 차는 그대로."""
import numpy as np
import pytest

from openpilot.kovapilot.addon import radard as kova_radard
from openpilot.kovapilot.tests.test_denso_match_gate_1230 import numbers
from openpilot.kovapilot.tests.test_denso_vision_gate_1230 import DENSO, _run, cp, sorento
from openpilot.kovapilot.vehicle import denso_radar
from openpilot.kovapilot.vehicle.denso_radar import DENSO_NEAR_MAX_V, denso_near_distance, denso_vision_gated

KMH = 1 / 3.6
V29, V31 = 29 * KMH, 31 * KMH
V30_F32_BELOW = float(np.float32(30 * KMH))  # 8.3333330 m/s: how carState stores 30 / 3.6 (below it)
V30_F32_UP = float(np.nextafter(np.float32(30 * KMH), np.float32(np.inf)))  # 8.3333340 m/s: the first Float32 at or above 30 / 3.6
TRACK_KEYS = ("yRel", "vRel", "vLead", "vLeadK", "aLeadK")  # the track's values besides the distance
VISION_D = 15.0  # m: the model lead's radar distance (its x is VISION_D + RADAR_TO_CAMERA)
FAR = [(1, VISION_D + 2.0, 0.1, 1.0)]  # a track 2 m farther than the model lead, 0.1 m aside, 1 m/s faster than us


def lead_at(v_ego, **lead):
  """The model lead VISION_D ahead, straight ahead, at our speed."""
  return {"lead_prob": 0.9, "lead_d": VISION_D, "lead_v": v_ego, "lead_y": 0.0, **lead}


def last_leads(points, denso, v_ego, lead):
  ones, twos = _run(points, denso, v_ego=v_ego, **lead)
  return ones[-1], twos[-1]


def is_track(ld, tid, d):
  return ld["present"] and ld["radar"] and ld["radarTrackId"] == tid and ld["dRel"] == pytest.approx(d, abs=1e-4)


def is_model(ld, d):
  return ld["present"] and not ld["radar"] and ld["radarTrackId"] == -1 and ld["dRel"] == pytest.approx(d, abs=1e-4)


def check(points, v_ego, lead, denso_d, tid=1):
  """The other radar: the stock match's track (its own distance) on both leads. Denso: the same track with distance denso_d and every
  other value the track's (denso_d None: the model's own values)."""
  other = last_leads(points, False, v_ego, lead)
  denso = last_leads(points, True, v_ego, lead)
  for o, d in zip(other, denso, strict=True):
    assert is_track(o, tid, points[0][1])
    if denso_d is None:
      assert is_model(d, lead["lead_d"])
    else:
      assert is_track(d, tid, denso_d)
      assert [d[k] for k in TRACK_KEYS] == [o[k] for k in TRACK_KEYS]
  return other, denso


# the rule (below 30 km/h, a matched track) ------------------------------------------------------------------------------------

def test_29_km_h_a_track_2_m_farther_takes_the_model_distance_and_the_track_speed():
  # the track 17 m ahead 1 m/s faster than us, the model 15 m at our speed: Denso 15 m with the track's relative speed (+1, the model's
  # own would be 0), speed and Kalman values, radar True
  _, denso = check(FAR, V29, lead_at(V29), VISION_D)
  for d in denso:
    assert d["vRel"] == pytest.approx(1.0, abs=1e-4) and d["radar"] is True and d["radarTrackId"] == 1


def test_29_km_h_a_track_1_m_nearer_keeps_the_track_distance():
  check([(1, VISION_D - 1.0, 0.1, 1.0)], V29, lead_at(V29), VISION_D - 1.0)


def test_29_km_h_closing_in_the_track_keeps_its_own_speed():
  # the model lead at 6 m/s, the track at 7 m/s (1 m/s off, within the Denso 3 m/s) while we drive 29 km/h: the distance from the
  # model, the relative speed from the track (7 - 29 km/h, not the model's 6 - 29 km/h)
  points = [(1, VISION_D + 2.0, -0.3, 7.0 - V29)]
  _, denso = check(points, V29, lead_at(V29, lead_v=6.0), VISION_D)
  for d in denso:
    assert d["vRel"] == pytest.approx(7.0 - V29, abs=1e-4) and d["vRel"] != pytest.approx(6.0 - V29, abs=0.5)


# 30 km/h and above as before (strictly below only) ------------------------------------------------------------------------------

@pytest.mark.parametrize("v_ego", [V30_F32_UP, V31, 40 * KMH])
def test_at_or_above_30_km_h_the_track_distance(v_ego):
  check(FAR, v_ego, lead_at(v_ego), VISION_D + 2.0)


def test_30_km_h_in_float32_is_just_below():
  # carState.vEgo = 30 / 3.6 is stored as 8.3333330 m/s (29.999999 km/h): below, the model distance (the same as the replay variant x1)
  assert V30_F32_BELOW < DENSO_NEAR_MAX_V <= V30_F32_UP
  check(FAR, 30 * KMH, lead_at(30 * KMH), VISION_D)


def test_the_boundary_itself_is_as_before():
  def lead():
    return {"present": True, "radar": True, "radarTrackId": 4, "dRel": 17.0, "vRel": -1.0}
  assert denso_near_distance(lead(), 15.0, 30 * KMH) == lead()  # exactly 30 km/h: as before
  assert denso_near_distance(lead(), 15.0, DENSO_NEAR_MAX_V) == lead()
  assert denso_near_distance(lead(), 15.0, float(np.nextafter(DENSO_NEAR_MAX_V, 0.0))) == {**lead(), "dRel": 15.0}
  assert denso_near_distance(lead(), 15.0, 0.0) == {**lead(), "dRel": 15.0}


@pytest.mark.parametrize("ld", [
  {"present": False},
  {"present": True, "radar": False, "radarTrackId": -1, "dRel": 17.0},  # a model lead
  {"present": True, "radar": True, "radarTrackId": -1, "dRel": 17.0},  # no track id
  {"present": True, "radar": True, "radarTrackId": 4, "dRel": 14.0},  # the track nearer
  {"present": True, "radar": True, "radarTrackId": 4, "dRel": 15.0},  # the same distance
])
def test_only_a_farther_track_lead_changes(ld):
  assert denso_near_distance(dict(ld), 15.0, V29) == ld


# no match as before ---------------------------------------------------------------------------------------------------------------

@pytest.mark.parametrize("y,dv", [(2.0, 0.0), (0.1, 4.0)])
def test_29_km_h_without_a_match_the_model_values(y, dv):
  # the track 2 m farther but 2 m aside or 4 m/s off (kova_sorfixd_1230 check): the model's own values on Denso, the track elsewhere
  check([(1, VISION_D + 2.0, y, dv)], V29, lead_at(V29), None)


def test_29_km_h_no_sane_track_the_model_values_on_denso():
  # only a track 40 m ahead (not within max(25 %, 5 m)): the model values
  for ld in last_leads([(1, 40.0, 0.0, 0.0)], True, V29, lead_at(V29)):
    assert is_model(ld, VISION_D)


# the 6a 14:35:53-55 scenes of kova_sorfixd_1230 (the same car, the radar farther) -------------------------------------------------

@pytest.mark.parametrize("v_ego,track_d,model_d,v_lead", [
  (7.0, 11.3, 9.3, 3.0),  # kova_sorfixd_1230 test_6a_1435_the_same_car_2_m_farther_keeps_the_track_on_denso (25.2 km/h), moved here
  (25.8 * KMH, 17.4, 15.1, 4.0),  # 6a 14:35:53 (0.65 s)
  (18.0 * KMH, 11.2, 9.3, 2.0),  # 6a 14:35:54 (1.25 s)
])
def test_6a_1435_the_same_car_farther_takes_the_model_distance_on_denso(v_ego, track_d, model_d, v_lead):
  points = [(252, track_d, 0.1, v_lead - v_ego)]
  check(points, v_ego, {"lead_prob": 0.9, "lead_d": model_d, "lead_y": 0.0, "lead_v": v_lead}, model_d, tid=252)


# every other car as before --------------------------------------------------------------------------------------------------------

@pytest.mark.parametrize("kind", ["sorento_other_radar", "sorento_no_radar", "hyundai_no_mark", "toyota_same_bit", "tesla_same_bit"])
def test_cars_without_the_mark_keep_the_track_distance(kind):
  CP = {"sorento_other_radar": sorento("other"), "sorento_no_radar": sorento("unavailable"), "hyundai_no_mark": cp("hyundai", 0),
        "toyota_same_bit": cp("toyota", DENSO), "tesla_same_bit": cp("tesla", DENSO)}[kind]
  gated = denso_vision_gated(CP)
  assert gated is False
  for ld in last_leads([(252, 11.3, 0.1, 3.0 - 7.0)], gated, 7.0, {"lead_prob": 0.9, "lead_d": 9.3, "lead_y": 0.0, "lead_v": 3.0}):
    assert is_track(ld, 252, 11.3)
  assert denso_vision_gated(sorento("denso")) is True


def test_other_cars_never_ask_for_the_near_distance(monkeypatch):
  asked = []

  def ask(*a, **k):
    asked.append(a)
    return denso_near_distance(*a, **k)

  monkeypatch.setattr(kova_radard, "denso_near_distance", ask)
  for v in (V29, V31):
    _run(FAR, False, v_ego=v, **lead_at(v))
  assert asked == []
  _run(FAR, True, v_ego=V29, **lead_at(V29))
  assert len(asked) == 2 * 20  # leadOne and leadTwo, every frame


def test_the_number_is_named_in_one_place():
  assert DENSO_NEAR_MAX_V == 30.0 / 3.6
  assert "DENSO_NEAR_MAX_V" in denso_radar.denso_near_distance.__code__.co_names
  for fn in (denso_near_distance, kova_radard.denso_near_leads, kova_radard.kova_leads):
    assert not numbers(fn) & {30, 3.6, 30.0 / 3.6}
