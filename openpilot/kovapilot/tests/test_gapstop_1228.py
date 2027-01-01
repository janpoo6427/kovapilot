"""kova_gapstop_1228 (janpoo 2026-12-28 20:04:28 message 1587063685174661181 '20:04 의 정차 상황에서는 너무 앞차에 가까워 전체적으로
차간 간격에 따른 정차시 앞차와의 간격을 조금 더 벌려야할 것 같아', 21:27:51 message 1587084666740154371 '1. A' = the parent's 21:26
message 1587084408731607184 1. A, 22:00:09 message 1587092796739948676 'A'): the stand behind a standing radar lead
(kovapilot/longitudinal/stand_creep.py STAND_CREEP_TARGET_M, Hyundai / Kia CAN-FD with openpilot longitudinal and a radar) 1.0 m farther
on each gap level - 3.0 / 3.5 / 4.0 / 4.5 m; every other number, the MPC's stop distance while driving and every other car as they are.
The scenes are test_jamfix_1223's (creep_drive) and test_creepgo_1224's (stop_drive) closed loops. Numbers: seconds, metres, m/s, m/s^2.
KOVA: 단별 정차 간격 +1.0 m 새 시험 — 단별 숫자 · 다른 숫자 그대로 · 처음 선 자리가 새 목표 + 1.0 m 안이면 다가감 0(19:45 꼴) · 그 밖이면
한 번 다가가 새 목표에 섬(20:04 꼴, 옛 목표 판보다 1.0 m 멀리) · 달리다 서는 A 가 새 목표에 섬 · 달리다 서는 MPC 멈춤 거리 그대로 · 다른 차 0."""
import pytest

from openpilot.kovapilot.longitudinal import stand_creep as sc
from openpilot.kovapilot.longitudinal.gap_scale import GAP_SCALE, stop_distance
from openpilot.kovapilot.tests import test_creepgo_1224 as cg
from openpilot.kovapilot.tests import test_creepgo4_1224 as c4
from openpilot.kovapilot.tests import test_jamfix_1223 as jf
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import STOP_DISTANCE

P = jf.P
LEVELS = jf.LEVELS
BEFORE = {P.aggressive: 2.0, P.standard: 2.5, P.relaxed: 3.0, P.moreRelaxed: 3.5}  # kova_jamfix_1223 (janpoo 12/23 20:38:21)
ADD_M = 1.0  # m farther on each level (janpoo 12/28 21:27:51 '1. A'). KOVA: 단마다 +1.0 m


def old_targets(fn, *a, **kw):
  """The same scene with kova_jamfix_1223's targets (2.0 / 2.5 / 3.0 / 3.5 m) - every other number as it is."""
  mp = pytest.MonkeyPatch()
  try:
    for level, d in BEFORE.items():
      mp.setitem(sc.STAND_CREEP_TARGET_M, level, d)
    return fn(*a, **kw)
  finally:
    mp.undo()


def test_each_level_is_1_m_farther():
  assert {k: sc.creep_target(k) for k in LEVELS} == {P.aggressive: 3.0, P.standard: 3.5, P.relaxed: 4.0, P.moreRelaxed: 4.5}
  assert all(sc.creep_target(k) == pytest.approx(BEFORE[k] + ADD_M) for k in LEVELS)
  assert set(sc.STAND_CREEP_TARGET_M) == set(GAP_SCALE) and sc.creep_target(None) is None


def test_the_other_numbers_are_as_before():
  """The doors around the target move with it (they are the target + these), these themselves as they are."""
  assert (sc.CREEP_SPEED, sc.CREEP_ACCEL, sc.START_MARGIN_M, sc.END_MARGIN_M, sc.MAX_PER_STOP) == (3.0 / 3.6, 0.3, 1.0, 0.3, 2)
  assert (sc.GLIDE_SPEED, sc.GLIDE_START_MARGIN_M, sc.GLIDE_AIM_M, sc.CREEP_LEAD_MOVE_M, sc.ROLL_NEAR_M) == (20.0 / 3.6, 0.3, 0.1, 0.5, 3.0)


def test_the_mpc_stop_while_driving_is_as_before():
  """The first stand while driving (the MPC's stop distance, longitudinal_planner kova_stop_distance: 6 m x the level's scale under
  60 km/h) is not the creep's target: 4.2 / 4.5 / 4.8 / 5.1 m as before (kova_jamfix_1223 '달리다 서는 자리는 4.5m')."""
  assert STOP_DISTANCE == 6.0
  got = {k: stop_distance(GAP_SCALE[k], STOP_DISTANCE) for k in LEVELS}
  assert got == pytest.approx({P.aggressive: 4.2, P.standard: 4.5, P.relaxed: 4.8, P.moreRelaxed: 5.1})


@pytest.mark.parametrize("level", LEVELS)
def test_a_first_stand_within_1_m_of_the_new_target_stays(level):
  """The 19:45 stop (log 0000086b, standard): stood 4.1 m behind a standing lead - with the old target 2.5 m it crept (over 2.5 + 1.0)
  and the car's jump stood it again at 3.1 m; now 4.1 m is inside the new target 3.5 + START_MARGIN_M: no creep, it stays. Each level:
  the new target + 0.6 m stays; the same scene with the old targets creeps to them."""
  d0 = sc.creep_target(level) + 0.6
  rows = jf.creep_drive(level, stand=d0)
  assert jf.summary(rows) is None and rows[-1]["d"] == pytest.approx(d0)
  old = jf.summary(old_targets(jf.creep_drive, level, stand=d0))
  assert old is not None and old["stood"] is not None and abs(old["final"] - BEFORE[level]) <= 0.3, old


@pytest.mark.parametrize("gap", [2.7, 5.5])
@pytest.mark.parametrize("level", LEVELS)
def test_a_creep_stands_1_m_farther_than_before(level, gap):
  """Standing the new target + 2.7 / + 5.5 m behind a standing lead the model sees (the 20:04 stop behind a bus: 6.4 m on standard =
  3.5 + 2.9): one creep to the new target +-0.3 m, never closer than the target - 0.3, at most 0.83 m/s, no FCW - 1.0 m (+-0.15)
  farther than the same scene with the old targets."""
  target = sc.creep_target(level)
  d0 = target + gap
  new, old = jf.summary(jf.creep_drive(level, stand=d0)), jf.summary(old_targets(jf.creep_drive, level, stand=d0))
  assert new is not None and new["stood"] is not None and old is not None and old["stood"] is not None, (new, old)
  assert abs(new["final"] - target) <= 0.3 and new["closest"] >= target - 0.3 and not new["fcw"], new
  assert new["v_max"] <= sc.CREEP_SPEED + 1e-6, new
  assert abs(new["final"] - old["final"] - ADD_M) <= 0.15 and new["closest"] >= old["closest"] + ADD_M - 0.15, (new, old)


@pytest.mark.parametrize("v0k", [20.0, 10.0])
@pytest.mark.parametrize("level", LEVELS)
def test_slowing_down_to_a_standing_lead_glides_to_the_new_target(level, v0k):
  """From 20 / 10 km/h behind a lead standing all along (test_creepgo4_1224's closed loop, the car's lag 0.15 s, the radar's 0): it
  glides in, one stand at the new target +0 to +0.3 m, never closer than the target - 0.3, the speed never up again, no FCW."""
  target = sc.creep_target(level)
  s = c4.stop_numbers(cg.stop_drive(level, tau=0.15, v0=v0k / 3.6, seconds=30.0))
  assert s["glide"] is not None and s["rises"] == 0 and s["stands"] == 1, s
  assert target - 1e-6 <= s["final"] <= target + 0.3 and s["closest"] >= target - 0.3 and not s["fcw"], s


@pytest.mark.parametrize("name,long,radar", [("HYUNDAI_SONATA", True, True), ("HYUNDAI_IONIQ_9", True, False),
                                             ("HYUNDAI_IONIQ_9", False, True), ("TOYOTA_RAV4_TSS2", True, True),
                                             ("TESLA_MODEL_Y", True, True)])
def test_other_cars_never_run_it(name, long, radar):
  CP = jf.car_params(name, long=long, radar=radar)
  assert not sc.creep_car(CP)
  creep = c4.gate(cp=CP)
  assert not creep.enabled and not creep.active and not creep.glide and creep.reason == "off"
