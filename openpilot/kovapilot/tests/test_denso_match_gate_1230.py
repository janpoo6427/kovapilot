"""KOVA kova_sorfixd_1230 (janpoo 12/30 21:04:03 message 1587803456222011497 'B', the parent's 20:02 message 1587787919446376510):
on the Denso front radar the track the stock match picks (selfdrive/controls/radard.py match_vision_to_track - the largest product
of the distance, side and speed likelihoods, then its distance check max(25 %, 5 m)) gives a model lead its values only within
1.5 m aside and 3 m/s (vehicle/denso_radar.py DENSO_MATCH_MAX_DY / DENSO_MATCH_MAX_DV, both strictly below, no 'moving track' way
through), otherwise the model's own values (addon/radard.py denso_match_tracks) - leadOne and leadTwo. Every other car (a radar
without the mark, no radar, another brand) matches as before: the same inputs give the stock match's track.
KOVA: Denso 레이더 — 순정 맞춤이 고른 트랙이 비전 앞차와 옆 1.5 m·속도 3 m/s 미만일 때만 그 값, 아니면 비전 값. 다른 차는 그대로."""
import ast
import inspect
import textwrap

import pytest

from openpilot.kovapilot.addon import radard as kova_radard
from openpilot.kovapilot.tests.test_denso_vision_gate_1230 import DENSO, _run, cp, sorento
from openpilot.kovapilot.vehicle.denso_radar import DENSO_MATCH_MAX_DV, DENSO_MATCH_MAX_DY, denso_match_ok, denso_vision_gated

V_EGO = 10.0  # m/s (36 km/h): above radard V_EGO_STATIONARY (4 m/s), so the low speed lead never runs on the other radar either
LEAD = {"lead_prob": 0.9, "lead_d": 20.0, "lead_v": V_EGO, "lead_y": 0.0}  # the model lead 20 m ahead at our speed, straight ahead
TRACK_D = 21.0  # m: 1 m behind the model lead (within max(25 %, 5 m)), so a track's values differ from the model's

# kova_sorfixc_1230 replay 6a 14:36:19.7 (28 km/h): the model lead 11 m ahead 4.7 m aside (the next lane) at 8 m/s, the stock match's
# track 11 m ahead 2 m on the other side, standing (vLead 0.2 m/s)
SIX_A_V = 7.8
SIX_A_POINTS = [(272, 11.0, -2.0, 0.2 - SIX_A_V)]
SIX_A_LEAD = {"lead_d": 11.0, "lead_y": -4.7, "lead_v": 8.0}


def last_leads(points, denso, v_ego=V_EGO, **lead):
  ones, twos = _run(points, denso, v_ego=v_ego, **{**LEAD, **lead})
  return ones[-1], twos[-1]


def is_track(ld, tid, d):
  return ld["present"] and ld["radar"] and ld["radarTrackId"] == tid and ld["dRel"] == pytest.approx(d, abs=1e-4)


def is_model(ld, d):
  return ld["present"] and not ld["radar"] and ld["radarTrackId"] == -1 and ld["dRel"] == pytest.approx(d, abs=1e-4)


def check(points, denso_track, tid=1, d=TRACK_D, v_ego=V_EGO, **lead):
  """The other radar: the stock match's track on both leads. Denso: that track when denso_track, else the model values."""
  model_d = {**LEAD, **lead}["lead_d"]
  for ld in last_leads(points, False, v_ego=v_ego, **lead):
    assert is_track(ld, tid, d)
  for ld in last_leads(points, True, v_ego=v_ego, **lead):
    assert is_track(ld, tid, d) if denso_track else is_model(ld, model_d)


# the side ---------------------------------------------------------------------------------------------------------------------

@pytest.mark.parametrize("y,denso_track", [(2.0, False), (1.4, True), (1.5, False), (0.0, True), (-1.4, True), (-1.5, False), (-2.0, False)])
def test_side_below_1_5_m_only_on_denso(y, denso_track):
  check([(1, TRACK_D, y, 0.0)], denso_track)


@pytest.mark.parametrize("model_y,track_y,denso_track", [(-1.0, 2.4, True), (-1.0, -0.5, False), (1.0, -2.4, True), (1.0, 0.5, False)])
def test_side_is_the_track_against_minus_the_model_y(model_y, track_y, denso_track):
  # as the stock likelihood (radard.py prob_y: c.yRel against -lead.y[0]); the model y -1.0 is the radar side +1.0
  check([(1, TRACK_D, track_y, 0.0)], denso_track, lead_y=model_y)


# the speed --------------------------------------------------------------------------------------------------------------------

@pytest.mark.parametrize("dv,denso_track", [(4.0, False), (2.9, True), (3.0, False), (0.0, True), (-2.9, True), (-3.0, False), (-4.0, False)])
def test_speed_below_3_m_s_only_on_denso(dv, denso_track):
  # the track's vLead (vEgo + vRel) dv off the model lead's v
  check([(1, TRACK_D, 0.0, dv)], denso_track)


@pytest.mark.parametrize("track_v_lead", [10.0, 20.0])
def test_a_moving_track_has_no_way_through_on_denso(track_v_lead):
  # the model lead at 5 m/s, a track moving at 10 m/s (within the stock 10 m/s) or 20 m/s (only the stock 'moving faster than
  # 3 m/s' way through): the track elsewhere, the model values on Denso
  points = [(1, TRACK_D, 0.0, track_v_lead - V_EGO)]
  check(points, False, lead_v=5.0)
  one, two = last_leads(points, True, lead_v=5.0)
  assert one["vLead"] == pytest.approx(5.0, abs=1e-4) and two["vLead"] == pytest.approx(5.0, abs=1e-4)


# the two 6a scenes of kova_sorfixc_1230 -----------------------------------------------------------------------------------------

def test_6a_1436_a_standing_object_on_the_other_side_gives_the_model_lead_on_denso():
  check(SIX_A_POINTS, False, tid=272, d=11.0, v_ego=SIX_A_V, **SIX_A_LEAD)
  one, two = last_leads(SIX_A_POINTS, True, v_ego=SIX_A_V, **SIX_A_LEAD)
  for ld in (one, two):
    assert ld["yRel"] == pytest.approx(4.7, abs=1e-4) and ld["vLead"] == pytest.approx(8.0, abs=1e-4)


# kova_sorfixe_1230 (janpoo 12/30 21:51:20 'B'): 6a 14:35:53-55 (the same car 0.1 m aside at the same speed, the radar 2 m farther
# than the model, 25 km/h) moved to test_denso_near_lead_1230.py - below 30 km/h the Denso radar takes the model distance there.


def test_driving_a_track_8_m_s_off_the_model_lead_gives_the_model_values_on_denso():
  # kova_sorfixc_1230 test_driving_the_same_on_both_radars' second case: the model lead 30 m ahead at 15 m/s, the stock match picks
  # track 1 (30 m, 0.3 m aside, vLead 7 m/s - within its 10 m/s) - the track elsewhere, the model values on Denso (8 m/s off)
  points = [(1, 30.0, 0.3, -3.0), (2, 12.2, -0.2, -1.0), (3, 45.0, 3.5, 1.0)]
  lead = {"lead_prob": 0.9, "lead_d": 30.0, "lead_v": 15.0}
  d_ones, d_twos = _run(points, True, v_ego=10.0, **lead)
  o_ones, o_twos = _run(points, False, v_ego=10.0, **lead)
  assert all(is_track(ld, 1, 30.0) for ld in o_ones + o_twos)
  assert all(is_model(ld, 30.0) for ld in d_ones + d_twos)


def test_the_pick_stays_the_stock_pick_on_denso():
  # track 1 is the stock pick (20 m, 1.6 m aside: e^-1.6) over track 2 (23 m, straight ahead: e^-3) - on Denso track 1 fails the side
  # check, so the model values (never track 2, which the stock match did not pick)
  points = [(1, 20.0, 1.6, 0.0), (2, 23.0, 0.0, 0.0)]
  for ld in last_leads(points, False):
    assert is_track(ld, 1, 20.0)
  for ld in last_leads(points, True):
    assert is_model(ld, LEAD["lead_d"])


# every other car as before ------------------------------------------------------------------------------------------------------

@pytest.mark.parametrize("kind", ["sorento_other_radar", "sorento_no_radar", "hyundai_no_mark", "toyota_same_bit", "tesla_same_bit"])
def test_cars_without_the_mark_match_as_before(kind):
  CP = {"sorento_other_radar": sorento("other"), "sorento_no_radar": sorento("unavailable"), "hyundai_no_mark": cp("hyundai", 0),
        "toyota_same_bit": cp("toyota", DENSO), "tesla_same_bit": cp("tesla", DENSO)}[kind]
  gated = denso_vision_gated(CP)
  assert gated is False
  for ld in last_leads(SIX_A_POINTS, gated, v_ego=SIX_A_V, **SIX_A_LEAD):
    assert is_track(ld, 272, 11.0)
  assert denso_vision_gated(sorento("denso")) is True


def test_other_cars_never_ask_the_check(monkeypatch):
  asked = []

  def ask(*a, **k):
    asked.append(a)
    return denso_match_ok(*a, **k)

  monkeypatch.setattr(kova_radard, "denso_match_ok", ask)
  for points, lead in ((SIX_A_POINTS, SIX_A_LEAD), ([(1, TRACK_D, 2.0, 0.0)], {}), ([(1, TRACK_D, 0.0, 4.0)], {})):
    _run(points, False, v_ego=SIX_A_V, **{**LEAD, **lead})
  assert asked == []
  _run(SIX_A_POINTS, True, v_ego=SIX_A_V, **{**LEAD, **SIX_A_LEAD})
  assert len(asked) == 2 * 20  # leadOne and leadTwo, every frame


def numbers(fn):
  """The number constants in a function's code (not its comments or docstring)."""
  tree = ast.parse(textwrap.dedent(inspect.getsource(fn)))
  return {n.value for n in ast.walk(tree) if isinstance(n, ast.Constant) and type(n.value) in (int, float)}


def test_the_two_numbers_are_named_in_one_place():
  assert (DENSO_MATCH_MAX_DY, DENSO_MATCH_MAX_DV) == (1.5, 3.0)
  assert "DENSO_MATCH_MAX_DY" in inspect.getsource(denso_match_ok) and "DENSO_MATCH_MAX_DV" in inspect.getsource(denso_match_ok)
  for fn in (denso_match_ok, kova_radard.denso_match_tracks, kova_radard.kova_leads):
    assert not numbers(fn) & {1.5, 3.0}
