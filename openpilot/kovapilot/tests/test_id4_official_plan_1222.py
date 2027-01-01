"""KOVA kova_id4official_1222 (geniu 2026-12-22 '감속기능을 제외하고 나머지는 official과 동일하게 수정해줘'): the VW MEB longitudinal side is comma
openpilot 1.0's plus our deceleration targets only (longitudinal/stock_plan.py official_plan); every other car as before.
KOVA: MEB 종방향 = 공식 1.0 + 감속 목표만, 다른 차는 그대로."""
from types import SimpleNamespace

import numpy as np
import pytest

from opendbc.car.car_helpers import interfaces
from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.kovapilot.addon import plannerd as kova_plannerd
from openpilot.kovapilot.addon.controlsd import ControlsAddon
from openpilot.kovapilot.config import setting_conditions as sc
from openpilot.kovapilot.longitudinal import stock_plan
from openpilot.kovapilot.tests.test_camera_runtime import planner_inputs
from openpilot.kovapilot.tests.test_free_road_raise import set_model
from openpilot.selfdrive.controls import radard
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import A_CHANGE_COST, J_EGO_COST, get_jerk_factor
from openpilot.selfdrive.controls.lib.longitudinal_planner import A_CRUISE_MIN, LongitudinalPlanner

P = log.LongitudinalPersonality
ID4, IONIQ = "VOLKSWAGEN_ID4_MK1", "HYUNDAI_IONIQ_5"
FRAME_NS = 50_000_000
CAPS = {"camera": "camera_speed_cap", "curve": "curve_speed_cap", "road_limit": "road_limit_speed_cap", "bump": "bump_speed_cap",
        "nav_turn": "nav_turn_speed_cap"}


def car_params(fingerprint):
  CP = interfaces[fingerprint].get_non_essential_params(fingerprint)
  CP.openpilotLongitudinalControl, CP.pcmCruise, CP.dashcamOnly = True, False, False
  return CP


def run(fingerprint, *, personality=P.standard, v_ego=25.0, v_cruise_kph=120.0, lead=None, model_accel=0.5, frames=60, **update):
  planner = LongitudinalPlanner(car_params(fingerprint), init_v=v_ego)
  t_follow, weights = [], []
  update_mpc, set_weights = planner.mpc.update, planner.mpc.set_cost_weights
  planner.mpc.update = lambda model, radar, personality: (t_follow.append(personality), update_mpc(model, radar, personality=personality))
  planner.mpc.set_cost_weights = lambda cost, constraint: (weights.append(list(cost)), set_weights(cost, constraint))
  sm = planner_inputs(vEgo=v_ego, vCruise=v_cruise_kph)
  sm["selfdriveState"].personality = personality
  set_model(sm, v_ego, model_accel)
  if lead is not None:
    sm["radarState"].leadOne = lead
  for i in range(frames):
    planner.update(sm, now_ns=i * FRAME_NS, **update)
  return planner, t_follow, weights


def test_only_meb():
  assert stock_plan.official_plan(car_params(ID4)) and stock_plan.official_plan(car_params("VOLKSWAGEN_ID4_MK2"))
  for fingerprint in ("VOLKSWAGEN_GOLF_MK7", IONIQ, "TOYOTA_RAV4_TSS2"):
    CP = car_params(fingerprint)
    assert not stock_plan.official_plan(CP) and stock_plan.longitudinal_addons(CP)
  CP = car_params(ID4)
  assert not stock_plan.longitudinal_addons(CP) and stock_plan.decel_targets(CP)
  assert not stock_plan.stock_plan_only(CP)  # Tesla's set speed display and road limit path stay Tesla's
  assert stock_plan.road_limit_path(CP) == stock_plan.ROAD_LIMIT_SET_SPEED


@pytest.mark.parametrize("personality", [P.aggressive, P.standard, P.relaxed])
def test_stock_gap_and_weights(personality):
  _, gaps, weights = run(ID4, personality=personality)
  expected = P.aggressive if personality == P.aggressive else P.standard
  assert all(gap == expected for gap in gaps)  # comma 1.0: relaxed 1.45 s like standard
  assert weights[-1][4:] == [get_jerk_factor(personality) * A_CHANGE_COST, get_jerk_factor(personality) * J_EGO_COST]
  assert all(gap == personality for gap in run(IONIQ, personality=personality, frames=3)[1])


@pytest.mark.parametrize("personality", [P.aggressive, P.standard, P.relaxed])
def test_stock_cruise_limit(personality):
  planner, _, _ = run(ID4, personality=personality, v_cruise_kph=40.0)
  assert planner.a_cruise == pytest.approx(A_CRUISE_MIN)


def test_no_follow_boost_or_early_approach():
  leaving = {"present": True, "radar": True, "dRel": 60.0, "vRel": 3.0, "vLead": 28.0, "vLeadK": 28.0, "aLeadK": 1.0, "aLeadTau": 1.5,
             "modelProb": 0.9}
  assert not run(ID4, lead=leaving)[0].follow_boost.active and run(IONIQ, lead=leaving)[0].follow_boost.active
  slower = {"present": True, "radar": True, "dRel": 110.0, "vRel": -9.0, "vLead": 16.0, "vLeadK": 16.0, "aLeadK": 0.0, "aLeadTau": 1.5,
            "modelProb": 0.9}
  assert run(ID4, lead=slower, frames=3)[0].a_approach is None and run(IONIQ, lead=slower, frames=3)[0].a_approach is not None


@pytest.mark.parametrize("source", list(CAPS))
def test_deceleration_targets_stay(source):
  caps = {CAPS[source]: 15.0, f"{source}_eligible": True}
  planner, _, _ = run(ID4, model_accel=0.0, **caps)
  assert planner.speed_cap_source == source and planner.output_a_target == pytest.approx(A_CRUISE_MIN)
  assert run(ID4, model_accel=0.0)[0].output_a_target > -0.05


def test_plannerd_follows_the_lead_off_only(monkeypatch):
  made = []
  monkeypatch.setattr(kova_plannerd, "LaunchRuntime", lambda lead_go_only=False: made.append("lead go" if lead_go_only else "launch"))
  monkeypatch.setattr(kova_plannerd, "LaneChangeSpeed", lambda *a: made.append("lane_change_speed"))
  monkeypatch.setattr(kova_plannerd, "param_stamp", lambda *a: None)
  profiles = []
  monkeypatch.setattr(kova_plannerd, "read_profiles", lambda params: profiles.append(1) or {})
  for fingerprint, expected in ((ID4, ["lead go"]), (IONIQ, ["launch", "lane_change_speed"])):
    made.clear()
    profiles.clear()
    CP = car_params(fingerprint)
    CP.radarUnavailable = False
    kova_plannerd.plannerd_addon(CP, {}, None)
    assert made == expected and profiles  # the deceleration profiles are read on both
  monkeypatch.setattr(stock_plan, "MEB_LEAD_GO", False)  # kova_id4leadgo_1222 off: comma 1.0's departure, no launch state at all
  made.clear()
  CP = car_params(ID4)
  CP.radarUnavailable = False
  kova_plannerd.plannerd_addon(CP, {}, None)
  assert made == []


def test_lane_change_speed_setting_unsupported():
  for fingerprint, radar in ((ID4, False), (IONIQ, True)):
    CP = car_params(fingerprint)
    CP.radarUnavailable = False
    assert sc.radar_tracks(CP) is radar


def test_no_speed_feedback(monkeypatch):
  monkeypatch.setattr("openpilot.kovapilot.addon.controlsd.plan_speed_now", lambda sm: 20.0)
  for official, expected in ((True, None), (False, 20.0)):
    controls = SimpleNamespace(kova_official_plan=official, sm=None, LoC=SimpleNamespace())
    ControlsAddon._kova_velocity_plan(controls)
    assert controls.LoC.kova_v_plan_now == expected


class Messages(SimpleNamespace):
  def __getitem__(self, service):
    return self.services[service]


def _radar(points, *, official, v_ego=20.0, lead_x=1.0, prob=0.0):
  model = log.ModelDataV2.new_message()
  model.velocity = {"x": [v_ego] * 33, "t": [0.0] * 33}
  model.position = {"x": np.linspace(0, 150, 33).tolist(), "y": [0.0] * 33, "t": [0.0] * 33}
  model.init("leadsV3", 3)
  for lead in model.leadsV3:
    lead.prob, lead.x, lead.y, lead.v, lead.a = prob, [lead_x] * 6, [0.0] * 6, [v_ego] * 6, [0.0] * 6
    lead.xStd, lead.yStd, lead.vStd = [5.0] * 6, [1.0] * 6, [2.0] * 6
  RD = radard.RadarD(0.0)
  RD.kova_official_plan = official
  for frame in range(20):
    sm = {"modelV2": model.as_reader(), "carState": SimpleNamespace(vEgo=v_ego)}
    inputs = Messages(services=sm, seen={"modelV2": True}, recv_frame={"carState": frame}, all_checks=lambda: True,
                      logMonoTime={"modelV2": frame * FRAME_NS})
    rows = [SimpleNamespace(trackId=i, dRel=d, yRel=y - vy * frame * 0.05, vRel=v) for i, d, y, v, vy in points]
    RD.update(inputs, SimpleNamespace(points=rows, errors=car.RadarData.new_message().errors))
  return RD.radar_state.leadOne


def test_radard_stock_lead_picks():
  cutting_in = [(4, 20.0, 2.6, -1.0, 1.0)]
  assert _radar(cutting_in, official=False).radarTrackId == 4
  assert not _radar(cutting_in, official=True).present
  bumper = [(5, 0.0, 0.0, 0.0, 0.0)]
  assert not _radar(bumper, official=False, lead_x=3.0, prob=0.9).radar  # the model lead instead of the bumper point
  assert _radar(bumper, official=True, lead_x=3.0, prob=0.9).radarTrackId == 5  # comma 1.0 takes it


def test_switch_off_is_every_other_car(monkeypatch):
  monkeypatch.setattr(stock_plan, "MEB_OFFICIAL_PLAN", False)
  assert not stock_plan.official_plan(car_params(ID4)) and stock_plan.longitudinal_addons(car_params(ID4))
