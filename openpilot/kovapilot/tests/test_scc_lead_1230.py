"""KOVA kova_sorfixa_1230 (janpoo 2026-12-30 17:26:47 글 1587748775873609731 '가. A'): controlsd fills hudControl leadDistance and
leadRelSpeed from radarState leadOne for the SCC11 of a moved-radar Hyundai/Kia CAN car (kovapilot/hud/scc_lead.py).

- a lead: (dRel, vRel); no lead (not present, dRel <= 0 or not finite): (0, 0); a NaN vRel: 0; never raises;
- leadDistance has the VW MEB cluster's meaning: the same value as vw_meb_cluster.cluster_fields for the same radarState;
- which cars: the moved-radar path (the 12/07 Sorento and a bound car's moved start) with openpilot longitudinal only;
- controlsd (ControlsAddon._kova_hud): that car gets both fields, any other car neither (the VW MEB values stay its own).
KOVA: 앞차 거리·상대속도 채움 — 있음·없음·NaN, VW MEB 와 같은 거리, 옮긴 꼴·종방향만, controlsd 채움.
"""
import copy
import math
from collections import defaultdict
from types import SimpleNamespace

import pytest

from opendbc.car.hyundai.interface import CarInterface as HyundaiInterface
from opendbc.car.hyundai.radar_scc_moved import RadarSccKept
from opendbc.car.hyundai.tests.test_radar_scc_moved_1207 import can_fingerprint
from opendbc.car.hyundai.values import CAR as HYUNDAI
from opendbc.car.structs import car
from opendbc.car.volkswagen.interface import CarInterface as VWInterface
from opendbc.car.volkswagen.values import CAR as VW
from openpilot.cereal import custom, log
from openpilot.kovapilot.addon.controlsd import ControlsAddon
from openpilot.kovapilot.hud import scc_lead as sl
from openpilot.kovapilot.hud import vw_meb_cluster as vc
from openpilot.kovapilot.hud.lane_display import LaneLineDisplay
from openpilot.kovapilot.lateral.lane_centering import CenteringIcon


def radar(d_rel=0., v_rel=0., present=False):
  r = log.RadarState.new_message()
  r.leadOne.dRel, r.leadOne.vRel, r.leadOne.present = d_rel, v_rel, present
  return r


CASES = [
  ((12.5, -1.5, True), (12.5, -1.5)),
  ((3.25, 2.0, True), (3.25, 2.0)),
  ((150.0, 0.0, True), (150.0, 0.0)),
  ((12.5, -1.5, False), (0., 0.)),
  ((0.0, -1.5, True), (0., 0.)),
  ((-2.0, 1.0, True), (0., 0.)),
  ((math.nan, 1.0, True), (0., 0.)),
  ((math.inf, 1.0, True), (0., 0.)),
  ((8.0, math.nan, True), (8.0, 0.)),
]


@pytest.mark.parametrize("lead,expected", CASES)
def test_fields(lead, expected):
  assert sl.scc_lead_fields(radar(*lead)) == pytest.approx(expected)


@pytest.mark.parametrize("lead,expected", CASES)
def test_lead_distance_is_the_vw_meb_one(lead, expected):
  plan = SimpleNamespace(hasLead=False, longitudinalPlanSource="cruise", kovaLimitReason=0, kovaLimitTargetKph=0)
  vw = vc.cluster_fields(plan, radar(*lead), None, 0, 10_000_000_000, log.ModelDataV2.new_message())
  assert sl.scc_lead_fields(radar(*lead))[0] == vw[0]


def test_never_raises():
  assert sl.scc_lead_fields(None) == sl.NO_LEAD
  assert sl.scc_lead_fields(SimpleNamespace(leadOne=SimpleNamespace(present=True, dRel="x", vRel=0.))) == sl.NO_LEAD
  hud = car.CarControl.HUDControl.new_message()
  hud.leadDistance, hud.leadRelSpeed = 9., 9.
  sl.apply_scc_lead_fields(hud, None)
  assert (hud.leadDistance, hud.leadRelSpeed) == (0., 0.)
  sl.apply_scc_lead_fields(None, radar(5., 1., True))  # nothing to write to: no exception


def moved_sorento(alpha_long=True):
  return HyundaiInterface.get_params(str(HYUNDAI.KIA_SORENTO), copy.deepcopy(can_fingerprint((2,))), [], alpha_long, False, False,
                                     kova_radar_scc_moved=True)


def test_which_cars():
  assert sl.scc_lead_schema_present()
  assert sl.scc_lead_enabled(moved_sorento())
  assert not sl.scc_lead_enabled(moved_sorento(alpha_long=False))
  seltos = HyundaiInterface.get_params(str(HYUNDAI.KIA_SELTOS), copy.deepcopy(can_fingerprint((2,))), [], True, False, False,
                                       kova_radar_scc_moved=RadarSccKept(str(HYUNDAI.KIA_SELTOS), None, True))
  assert sl.scc_lead_enabled(seltos)
  stock = HyundaiInterface.get_params(str(HYUNDAI.KIA_SELTOS), copy.deepcopy(can_fingerprint((0,))), [], True, False, False,
                                      kova_radar_scc_moved=RadarSccKept(str(HYUNDAI.KIA_SELTOS), None, False))
  assert stock.openpilotLongitudinalControl and not sl.scc_lead_enabled(stock)
  sonata = HyundaiInterface.get_params(str(HYUNDAI.HYUNDAI_SONATA), copy.deepcopy(can_fingerprint((0,))), [], True, False, False,
                                       kova_radar_scc_moved=RadarSccKept(str(HYUNDAI.HYUNDAI_SONATA), None, False))
  assert sonata.openpilotLongitudinalControl and not sl.scc_lead_enabled(sonata)
  ioniq5 = HyundaiInterface.get_non_essential_params(str(HYUNDAI.HYUNDAI_IONIQ_5))
  ioniq5.openpilotLongitudinalControl = True
  assert not sl.scc_lead_enabled(ioniq5)
  meb = VWInterface.get_non_essential_params(str(VW.VOLKSWAGEN_ID4_MK1))
  meb.openpilotLongitudinalControl = True
  assert not sl.scc_lead_enabled(meb)
  assert not sl.scc_lead_enabled(None) and not sl.scc_lead_enabled(SimpleNamespace(brand="hyundai"))


class SM(dict):
  def __init__(self, **kw):
    super().__init__(kw)
    self.alive = defaultdict(lambda: True)
    self.logMonoTime = defaultdict(int)


def model_v2():
  m = log.ModelDataV2.new_message()
  m.laneLineProbs = [0.] * 4
  return m


def _hud(scc_lead, vw_meb_cluster, radar_state):
  sm = SM(kovaSelfdriveState=custom.KovaSelfdriveState.new_message(), kovaNavigation=custom.KovaNavigation.new_message(),
          modelV2=model_v2(), kovaModelMeta=custom.KovaModelMeta.new_message(), radarState=radar_state,
          longitudinalPlan=log.LongitudinalPlan.new_message(), kovaLongitudinalPlan=custom.KovaLongitudinalPlan.new_message())
  controls = SimpleNamespace(sm=sm, lane_lines=LaneLineDisplay(), lane_centering_icon=CenteringIcon(), lane_departure_haptic=None,
                             vw_meb_cluster=vw_meb_cluster, scc_lead=scc_lead)
  CC = car.CarControl.new_message()
  ControlsAddon._kova_hud(controls, car.CarState.new_message(), CC, CC.hudControl)
  return CC.hudControl.leadDistance, CC.hudControl.leadRelSpeed


def test_controlsd_fills_only_that_car():
  lead = radar(17.5, -2.25, True)
  assert _hud(True, False, lead) == (17.5, -2.25)
  assert _hud(True, False, radar(17.5, -2.25, False)) == (0., 0.)
  assert _hud(False, False, lead) == (0., 0.)
  # a VW MEB: its own lead distance as before, no relative speed
  assert _hud(False, True, lead) == (17.5, 0.)
  # a controls object made without _kova_init (some tests): nothing
  sm = SM(kovaSelfdriveState=custom.KovaSelfdriveState.new_message(), kovaNavigation=custom.KovaNavigation.new_message(),
          modelV2=model_v2(), kovaModelMeta=custom.KovaModelMeta.new_message(), radarState=lead)
  controls = SimpleNamespace(sm=sm, lane_lines=LaneLineDisplay(), lane_centering_icon=CenteringIcon())
  CC = car.CarControl.new_message()
  ControlsAddon._kova_hud(controls, car.CarState.new_message(), CC, CC.hudControl)
  assert (CC.hudControl.leadDistance, CC.hudControl.leadRelSpeed) == (0., 0.)
