"""KOVA kova_teslasyncfix_1226 (janpoo 12/26 09:13:36 message 1586175113232130169, 09:16:53 message 1586175937265795073 '최대가 97인데 차량은
100으로 달리네?', 10:30:24 message 1586194440807252052 '추천대로 적용해줘' = decision 2 B): the Tesla set speed on the cluster basis. New tests only.
- the planner target on a Tesla (PCM cruise) is the TACC number x the wheel / cluster ratio (VCruiseHelper.cluster_ratio, the non-PCM
  cars' form, no new ratio); every other PCM car and the non-PCM cars as before; no cluster speed, a ratio out of its window, 255 / -1
- the unit table on the Tesla path (the cluster 3 % over the wheel as rlogs 00000049 of 12/26): the accelerator sync release speed and
  held target (cluster numbers), the held target for the planner through the same ratio, hudControl.setSpeed (vCruiseCluster) against
  the TACC number for the wheel ticks, the comma screen MAX (the TACC number), the road limit target (planner through the ratio, the
  comma number as it is, its display against TACC in cluster numbers), the camera and bump cap ratio (as on Hyundai/Kia), V_CRUISE_MAX
KOVA kova_teslasyncfix_1226: 테슬라 설정 숫자 = 계기판 기준 새 시험 — 계획 목표 = TACC x 비(비 PCM 길과 같은 꼴) · 다른 PCM 차·비 PCM 차 그대로 ·
비 없음·창 밖·255/-1 · 단위 표 자리마다(동기화 뗀 속도·든 목표·휠 칸 문턱·화면 MAX·도로 제한 목표·카메라 상한 비·145)."""
from types import SimpleNamespace

import pytest

from opendbc.car.structs import car
from opendbc.car.tesla.stock_set_speed_tick import ABOVE_KPH
from openpilot.common.constants import CV
from openpilot.kovapilot.bridges.road_limit_sync import RoadLimitSyncBridge
from openpilot.kovapilot.longitudinal import limit_display as ld
from openpilot.kovapilot.longitudinal.cluster_speed import RATIO_MAX, RATIO_MIN, pcm_set_speed_on_cluster, set_speed_ratio
from openpilot.kovapilot.longitudinal.stock_plan import ROAD_LIMIT_TARGET, road_limit_path
from openpilot.kovapilot.tests.test_tesla_set_speed_tick_1219 import TickCard, comma_screen, hw45
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET, VCruiseHelper

CLUSTER = 1.03  # the cluster over the wheel speed (rlogs 00000049 of 12/26: 1.028-1.031)
RATIO = 1 / CLUSTER


def cp_of(brand, pcm=True, long=True):
  return car.CarParams(brand=brand, pcmCruise=pcm, openpilotLongitudinalControl=long)


def cs(wheel_kph, cluster_kph, tacc_kph, *, available=True, speed_ms=None):
  speed = speed_ms if speed_ms is not None else (max(tacc_kph * CV.KPH_TO_MS, 1e-3) if tacc_kph > 0 else 0.0)
  return car.CarState(vEgo=wheel_kph * CV.KPH_TO_MS, vEgoCluster=cluster_kph * CV.KPH_TO_MS,
                      cruiseState={"available": available, "enabled": available, "speed": speed, "speedCluster": speed})


def helper_after(CP, wheel_kph, cluster_kph, tacc_kph, seconds=20.0):
  helper = VCruiseHelper(CP)
  for _ in range(round(seconds * 100)):
    helper.update_v_cruise(cs(wheel_kph, cluster_kph, tacc_kph), enabled=True, is_metric=True)
  return helper


# ---- the planner target -----------------------------------------------------------------------------------------------------
def test_the_one_judgement_is_tesla():
  assert pcm_set_speed_on_cluster(hw45()) and pcm_set_speed_on_cluster(cp_of("tesla"))
  for brand in ("hyundai", "toyota", "honda", "gm", "volkswagen", "rivian", "byd", "mock"):
    assert not pcm_set_speed_on_cluster(cp_of(brand)), brand


def test_tesla_pcm_target_is_tacc_times_the_ratio():
  # 09:16 of 12/26: TACC 97, wheel 96.97, cluster 100 -> the planner target about 94 (the cluster then shows about 97)
  helper = helper_after(hw45(), 96.97, 100.0, 97.0)
  ratio = helper.cluster_ratio.ratio
  assert ratio == pytest.approx(96.97 / 100.0, abs=2e-4)
  assert helper.v_cruise_kph == pytest.approx(97.0)  # the TACC number, a cluster number
  assert helper.v_cruise_cluster_kph == pytest.approx(97.0)
  assert helper.planner_v_cruise_kph == pytest.approx(97.0 * ratio)
  assert helper.planner_v_cruise_kph == pytest.approx(94.06, abs=0.03)
  # the non-PCM form itself (no new ratio): ClusterSpeedRatio.planner_kph
  assert helper.planner_v_cruise_kph == helper.cluster_ratio.planner_kph(helper.v_cruise_kph)


@pytest.mark.parametrize("brand", ["toyota", "honda", "gm", "hyundai", "volkswagen", "rivian"])
def test_other_pcm_cars_byte_for_byte(brand):
  # a PCM car with a cluster speed 3 % over the wheel: the planner still gets its PCM number as it is
  helper = helper_after(cp_of(brand), 96.97, 100.0, 97.0)
  assert helper.cluster_ratio.ratio != 1.0  # the ratio is measured on every car (as before)
  assert helper.planner_v_cruise_kph == helper.v_cruise_kph
  assert helper.v_cruise_kph == pytest.approx(97.0, abs=1e-4)


def test_non_pcm_cars_as_before():
  CP = cp_of("hyundai", pcm=False)
  helper = VCruiseHelper(CP)
  helper.v_cruise_kph = 97.0
  for _ in range(1000):
    helper.cluster_ratio.update(96.97 * CV.KPH_TO_MS, 100.0 * CV.KPH_TO_MS)
  assert helper.planner_v_cruise_kph == helper.cluster_ratio.planner_kph(97.0)


def test_no_cluster_speed_or_odd_numbers():
  # no cluster number (vEgoCluster 0 or = vEgo): the ratio stays 1, the TACC number as before
  for cluster in (0.0, 96.97):
    helper = helper_after(hw45(), 96.97, cluster, 97.0)
    assert helper.cluster_ratio.ratio == 1.0 and helper.planner_v_cruise_kph == helper.v_cruise_kph
  # a ratio out of its window (0.8-1.05) is held, here at 1
  for cluster in (96.97 / (RATIO_MIN - 0.05), 96.97 / (RATIO_MAX + 0.05)):
    helper = helper_after(hw45(), 96.97, cluster, 97.0)
    assert helper.cluster_ratio.ratio == 1.0 and helper.planner_v_cruise_kph == helper.v_cruise_kph
  # TACC off (255) and the -1 of the PCM pass through untouched
  helper = helper_after(hw45(), 96.97, 100.0, 97.0)
  helper.update_v_cruise(cs(96.97, 100.0, 0.0, available=False), enabled=True, is_metric=True)
  assert helper.planner_v_cruise_kph == V_CRUISE_UNSET
  helper.update_v_cruise(cs(96.97, 100.0, 0.0), enabled=True, is_metric=True)  # speed 0: unset
  assert helper.planner_v_cruise_kph == V_CRUISE_UNSET
  helper.update_v_cruise(cs(96.97, 100.0, 0.0, speed_ms=-1.0), enabled=True, is_metric=True)
  assert helper.v_cruise_kph == -1 and helper.planner_v_cruise_kph == -1


def test_the_max_is_145_on_the_planner():
  # a TACC number over 145 (09:32:10 of 12/26: 148 by the ticks) reaches the planner at 148 x ratio, clipped at 145 as before
  helper = helper_after(hw45(), 143.6, 148.0, 148.0)
  assert helper.planner_v_cruise_kph == pytest.approx(148.0 * 143.6 / 148.0, abs=0.05)
  assert min(helper.planner_v_cruise_kph, V_CRUISE_MAX) == pytest.approx(143.6, abs=0.05)
  helper = helper_after(hw45(), 145.6, 150.0, 150.0)
  assert min(helper.planner_v_cruise_kph, V_CRUISE_MAX) == V_CRUISE_MAX


# ---- the unit table on the Tesla path ---------------------------------------------------------------------------------------
class ClusterTickCard(TickCard):
  """TickCard with the cluster number CLUSTER x the wheel speed (carState.vEgoCluster as opendbc tesla/carstate.py gives it now)."""

  def step(self, speed_kph=60.0, *, enabled=True, buttons=(), brake=False, gas=False, main=True, cluster_ratio=1.0, tacc_on=True,
           gear=car.CarState.GearShifter.drive):
    self.car.sm["carControl"] = car.CarControl(enabled=enabled, longActive=enabled and not gas)
    speed = max(self.tacc * CV.KPH_TO_MS, 1e-3)
    state = car.CarState(canValid=True, gasPressed=gas, brakePressed=brake, vEgo=speed_kph * CV.KPH_TO_MS,
                         vEgoCluster=speed_kph * CLUSTER * CV.KPH_TO_MS, standstill=speed_kph == 0, gearShifter=gear,
                         cruiseState={"available": main, "enabled": tacc_on, "speed": speed, "speedCluster": speed},
                         buttonEvents=[{"type": kind, "pressed": pressed} for kind, pressed in buttons])
    self.car.CI = SimpleNamespace(update=lambda _: state, CC=SimpleNamespace(set_speed_tick=self.tick))
    out = self.car.state_update()[0]
    self.car.CC_prev = self.car.sm["carControl"]
    self.car.CS_prev = out
    self.now += STEP_NS
    return out


STEP_NS = 10_000_000


def settled(monkeypatch, tacc=60.0, wheel=60.0, **kw):
  drive = ClusterTickCard(monkeypatch, **kw)
  drive.tacc = tacc
  drive.step(wheel, enabled=False)
  drive.run(12.0, speed_kph=wheel)  # the ratio settles (2 s time constant)
  assert drive.car.v_cruise_helper.cluster_ratio.ratio == pytest.approx(RATIO, abs=1e-4)
  return drive


def test_sync_release_speed_and_held_target_are_cluster_numbers(monkeypatch):
  # wheel 60 -> 75 with the pedal (cluster 61.8 -> 77.25): the held target is the cluster number 77, the planner gets 77 x ratio
  drive = settled(monkeypatch)
  out = drive.ramp(60.0, 75.0, 3.0, gas=True)
  assert drive.held == 77.0
  out = drive.step(75.0)  # released at wheel 75 / cluster 77.25
  ratio = drive.car.v_cruise_helper.cluster_ratio.ratio
  assert drive.held == 77.0
  assert out.vCruiseCluster == pytest.approx(77.0)  # hudControl.setSpeed: what the ticks raise TACC toward (a cluster number)
  assert out.vCruise == pytest.approx(77.0 * ratio, abs=1e-3)  # the planner: the release speed on the wheel (74.76 for 75)
  assert abs(out.vCruise - 75.0) < 0.5  # 'the speed at the release' within half a km/h (the rounding of the cluster number)
  # before (vEgoCluster = vEgo, TACC read as wheel): the target would be 75 on the cluster basis and the planner 77 after the ticks
  assert comma_screen(drive, out) == 60.0  # the comma screen MAX = the TACC number (kova_teslasetnum_1219), unchanged


def test_tick_threshold_compares_cluster_numbers(monkeypatch):
  drive = settled(monkeypatch)
  drive.ramp(60.0, 75.0, 3.0, gas=True)
  out = drive.step(75.0)
  tacc = drive.tacc
  # stock_set_speed_tick.py: want = hudControl.setSpeed > TACC + ABOVE_KPH; hudControl.setSpeed = carState.vCruiseCluster (controlsd)
  assert out.vCruiseCluster > tacc + ABOVE_KPH
  drive.tacc = 77.0  # the car took the ticks up to the cluster number 77
  out = drive.step(75.0)
  assert drive.held is None
  assert not out.vCruiseCluster > drive.tacc + ABOVE_KPH  # no tick past the cluster number
  ratio = drive.car.v_cruise_helper.cluster_ratio.ratio
  assert out.vCruise == pytest.approx(77.0 * ratio, abs=1e-3) and out.vCruiseCluster == pytest.approx(77.0)  # 74.76 on the wheel
  assert comma_screen(drive, out) == 77.0


def test_road_limit_target_on_the_cluster_basis():
  CP = hw45()
  helper = helper_after(CP, 96.97, 100.0, 100.0)
  ratio = helper.cluster_ratio.ratio
  bridge = RoadLimitSyncBridge(helper, subscribe=False, path=road_limit_path(CP))
  assert bridge.path == ROAD_LIMIT_TARGET
  CS = car.CarState(vCruise=helper.planner_v_cruise_kph, vCruiseCluster=helper.v_cruise_cluster_kph)
  bridge.target_kph = 80.0
  bridge.apply_target(CS)
  assert CS.vCruiseCluster == pytest.approx(80.0)  # the comma screen's number
  assert CS.vCruise == pytest.approx(80.0 * ratio, abs=1e-3)  # the planner, as a Hyundai/Kia set speed 80
  bridge.target_kph = None
  CS = car.CarState(vCruise=helper.planner_v_cruise_kph, vCruiseCluster=helper.v_cruise_cluster_kph)
  bridge.apply_target(CS)
  assert (CS.vCruise, CS.vCruiseCluster) == (pytest.approx(100.0 * ratio, abs=1e-3), pytest.approx(100.0))


def _limit_sm(v_cruise, v_cruise_cluster, tacc):
  state = car.CarState(vCruise=v_cruise, vCruiseCluster=v_cruise_cluster, cruiseState={"speed": tacc * CV.KPH_TO_MS})
  return {"carState": state, "carControl": car.CarControl(longActive=True)}


def test_road_limit_display_compares_cluster_numbers():
  display = ld.LimitDisplay(hw45(), 0.05)
  # no target: vCruise (the planner, x ratio) is under TACC but the comma number is TACC itself: no road limit
  assert display.road_limit(_limit_sm(100.0 * RATIO, 100.0, 100.0)) is None
  # a target 80 under TACC 100: shown as the comma number 80
  assert display.road_limit(_limit_sm(80.0 * RATIO, 80.0, 100.0)) == pytest.approx(80.0)
  # a held sync target over TACC: none
  assert display.road_limit(_limit_sm(105.0 * RATIO, 105.0, 100.0)) is None


def test_camera_and_bump_caps_take_the_ratio_as_on_hyundai():
  helper = helper_after(hw45(), 96.97, 100.0, 97.0)
  CS = car.CarState(vCruise=helper.planner_v_cruise_kph, vCruiseCluster=helper.v_cruise_cluster_kph)
  assert set_speed_ratio(CS) == pytest.approx(helper.cluster_ratio.ratio)
  assert 0.96 < set_speed_ratio(CS) < 0.98
  # without a cluster number (vEgoCluster = vEgo): exactly 1 as before
  helper = helper_after(hw45(), 96.97, 96.97, 97.0)
  CS = car.CarState(vCruise=helper.planner_v_cruise_kph, vCruiseCluster=helper.v_cruise_cluster_kph)
  assert set_speed_ratio(CS) == 1.0


def test_held_target_planner_number_follows_the_ratio(monkeypatch):
  # apply_tesla_target: vCruise = max(vCruise, held x ratio), vCruiseCluster = max(vCruiseCluster, held)
  drive = settled(monkeypatch, tacc=97.0, wheel=96.97)
  bridge = drive.car.cruise_accelerator_sync
  ratio = drive.car.v_cruise_helper.cluster_ratio.ratio
  bridge.tesla_target_kph = 135.0
  CS = car.CarState(vCruise=97.0 * ratio, vCruiseCluster=97.0)
  bridge.apply_tesla_target(CS)
  assert CS.vCruise == pytest.approx(135.0 * ratio, abs=1e-3) and CS.vCruiseCluster == pytest.approx(135.0)
  # 131 on the wheel at the release (09:23:02 of 12/26: wheel 131.6, cluster 136, TACC set to 135 by the tick): the planner 131, not 135
  assert CS.vCruise == pytest.approx(131.07, abs=0.05)
  bridge.tesla_target_kph = None
  CS = car.CarState(vCruise=97.0 * ratio, vCruiseCluster=97.0)
  bridge.apply_tesla_target(CS)
  assert (CS.vCruise, CS.vCruiseCluster) == (pytest.approx(97.0 * ratio), pytest.approx(97.0))
