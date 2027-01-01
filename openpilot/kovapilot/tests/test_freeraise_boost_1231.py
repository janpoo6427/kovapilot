"""KOVA kova_freeraise_1231 (janpoo 12/31 07:52:04 message 1587966532355489845 'B 로 해줘', 07:52:55 message 1587966748387450981
'차간 간격이 2단계였는데도 안올라갔다는데?', 08:19:38 message 1587973469113421972 'A'): on a Hyundai / Kia / Genesis the free road raise
(kovapilot/longitudinal/free_accel.py, 1.0 / 0.7 / 0.55 / 0.45 m/s^2 on levels 1-4, its hold reasons and its 3 s wait) runs again on
top of comma's AccelBoost (upstream_v10.ACCEL_BOOST, the default): the model candidate is the larger of the two and the car never goes
over the set speed. Tesla, a VW MEB and every other brand as before (stock_plan.hyundai_free_raise). The scenes are numbers: km/h, s,
m/s^2; 'before' is the planner with stock_plan.HYUNDAI_FREE_RAISE False (the code before this change).
KOVA: 현대·기아 빈 길 올림 다시(순정 AccelBoost 그대로, 둘 중 큰 값) — 칸마다 62→72 km/h 닿음·설정 안 넘음·12/18 꼴 닿음·앞차 보이면 0·
같은 입력에서 모델 후보가 지금보다 작아지는 장 0·다른 차 그대로·멈춤 까닭마다 0."""
from collections import namedtuple
from contextlib import nullcontext
from unittest.mock import patch

import pytest
from opendbc.car.structs import car

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.config import upstream_v10
from openpilot.kovapilot.longitudinal import free_accel as fa
from openpilot.kovapilot.longitudinal import stock_plan
from openpilot.kovapilot.longitudinal.lane_change_speed import LaneChangeSpeedPlan
from openpilot.kovapilot.tests.test_camera_runtime import planner_inputs
from openpilot.kovapilot.tests.test_free_road_raise import curve, set_model
from openpilot.kovapilot.tests.test_id4_official_plan_1222 import ID4
from openpilot.kovapilot.tests.test_id4_official_plan_1222 import car_params as meb_car_params
from openpilot.kovapilot.tests.test_jamfix_1223 import car_params
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.modeld.constants import ModelConstants

P = log.LongitudinalPersonality
LEVELS = (P.aggressive, P.standard, P.relaxed, P.moreRelaxed)  # levels 1-4
KPH = 1 / 3.6
SEC = 1_000_000_000
DT_NS = int(DT_MDL * 1e9)
T_IDXS = list(ModelConstants.T_IDXS)
DELAY_S = 0.5  # the planner output acts on the car after this (car_params: longitudinalActuatorDelay 0.5)
IONIQ9 = "HYUNDAI_IONIQ_9"
Row = namedtuple("Row", "t kmh a model state reasons")


def at(value, t):
  return value(t) if callable(value) else value


def holding_plan(sm, v, accel=0.0):
  """The model asking `accel`, its plan going as the car would: comma AccelBoost reads the plan's 10 s distance against the speed now
  (accel_boost.py plan_ahead - a model only holding its speed opens a third of its gate), the raise reads the speed plan."""
  set_model(sm, v, accel)
  n = len(T_IDXS)
  model = sm["modelV2"]
  model.velocity = {"x": [v + accel * t for t in T_IDXS], "y": [0.0] * n, "z": [0.0] * n, "t": T_IDXS}
  model.position = {"x": [v * t + 0.5 * accel * t * t for t in T_IDXS], "y": [0.0] * n, "z": [0.0] * n, "t": T_IDXS}


def drive(CP, *, v0_kph, set_kph, personality, seconds, model_accel=0.0, model=holding_plan, fixed=False, base=False, lead=None,
          event=None, small_model=False, **update):
  """At 20 Hz without a lead (or with `lead(v)`): the planner output becomes the car's acceleration after DELAY_S (fixed: the car keeps
  v0 and aEgo 0 - the same inputs every frame, open loop). set_kph may be a function of t, an update keyword a function of (t, v).
  base: stock_plan.HYUNDAI_FREE_RAISE False, the planner before this change. Rows: t, km/h, output, the model candidate after the
  raise (the one _kova_late_candidates gets), the raise state and its reasons."""
  with patch.object(stock_plan, "HYUNDAI_FREE_RAISE", False) if base else nullcontext():
    planner = LongitudinalPlanner(CP, init_v=v0_kph * KPH)
  model_candidates = []
  late_candidates = planner._kova_late_candidates

  def record(sm, candidates, *args, **kwargs):
    model_candidates.append(float(candidates[2][0]))
    return late_candidates(sm, candidates, *args, **kwargs)
  planner._kova_late_candidates = record

  v = v0_kph * KPH
  sm = planner_inputs(vEgo=v, vCruise=at(set_kph, 0.0))
  pipe = [0.0] * int(round(DELAY_S / DT_MDL))
  rows = []
  for i in range(int(round(seconds / DT_MDL))):
    t = i * DT_MDL
    cs = sm["carState"]
    cs.vEgo, cs.aEgo, cs.vCruise, cs.standstill = v, 0.0 if fixed else pipe[-1], at(set_kph, t), v < 0.01
    sm["selfdriveState"].personality = personality
    model(sm, v, model_accel)
    sm["radarState"] = log.RadarState.new_message()
    if lead is not None:
      sm["radarState"].leadOne = lead(v)
    if event is not None:
      event(t, sm)
    planner.update(sm, now_ns=SEC + i * DT_NS, small_model=small_model,
                   **{key: (value(t, v) if callable(value) else value) for key, value in update.items()})
    a = float(planner.output_a_target)
    rows.append(Row(t, v / KPH, a, model_candidates[-1], planner.free_raise.state, tuple(planner.free_raise.reasons)))
    pipe = [a] + pipe[:-1]
    if not fixed:
      v = max(0.0, v + pipe[-1] * DT_MDL)
  return rows


def reach(rows, kmh, t0=0.0):
  return next((r.t - t0 for r in rows if r.t >= t0 and r.kmh >= kmh), None)


def motion(rows):
  return [(r.t, r.kmh, r.a, r.model) for r in rows]


# ---- which cars -----------------------------------------------------------------------------------------------------------------
def test_which_cars():
  assert upstream_v10.ACCEL_BOOST and stock_plan.HYUNDAI_FREE_RAISE
  for name in (IONIQ9, "KIA_EV6", "HYUNDAI_SONATA", "GENESIS_GV80"):
    assert stock_plan.hyundai_free_raise(car_params(name)), name
  assert not stock_plan.hyundai_free_raise(car_params(IONIQ9, long=False))
  dashcam = car_params(IONIQ9)
  dashcam.dashcamOnly = True
  assert not stock_plan.hyundai_free_raise(dashcam)
  for name in ("TOYOTA_RAV4_TSS2", "TESLA_MODEL_Y"):
    assert not stock_plan.hyundai_free_raise(car_params(name)), name
  assert not stock_plan.hyundai_free_raise(meb_car_params(ID4))
  assert not stock_plan.hyundai_free_raise(car.CarParams.new_message(openpilotLongitudinalControl=True))  # no brand


def test_switch_off_is_the_planner_before(monkeypatch):
  monkeypatch.setattr(stock_plan, "HYUNDAI_FREE_RAISE", False)
  assert not stock_plan.hyundai_free_raise(car_params(IONIQ9))
  rows = drive(car_params(IONIQ9), v0_kph=62.0, set_kph=72.0, personality=P.moreRelaxed, seconds=15.0)
  assert all(r.state == fa.RaiseState.off and r.reasons == ("off",) for r in rows)
  assert max(r.kmh for r in rows) <= 62.0 + 1e-6  # level 4: AccelBoost adds nothing while the model holds its speed


# ---- ① every level from 62 to a set speed of 72 km/h, no lead, the model holding its speed -----------------------------------
@pytest.mark.parametrize("level", LEVELS)
def test_open_road_62_to_72_reaches_the_set_speed(level):
  rows = drive(car_params(IONIQ9), v0_kph=62.0, set_kph=72.0, personality=level, seconds=40.0)
  assert reach(rows, 71.0) is not None
  assert max(r.kmh for r in rows) <= 72.5
  first = next(r.t for r in rows if r.state == fa.RaiseState.raising)
  assert fa.WAIT_S < first <= fa.WAIT_S + 2 * DT_MDL
  assert 0.4 < max(r.a for r in rows) <= fa.RAISE_ACCEL[level] + 1e-6  # at most the level's raise


def test_reach_times_order_the_levels_and_are_never_later_than_before():
  def times(base):
    return [reach(drive(car_params(IONIQ9), v0_kph=62.0, set_kph=72.0, personality=level, seconds=60.0, base=base), 71.0)
            for level in LEVELS]
  now, before = times(False), times(True)
  assert None not in now and now == sorted(now)  # level 1 <= 2 <= 3 <= 4
  assert all(old is None or new < old for new, old in zip(now, before, strict=True))
  assert before[2] is None and before[3] is None  # levels 3 and 4 never got there before (AccelBoost 0)


# ---- ② the 12/18 scene (test_personality_cruise_accel.test_stock_boost_model_holding_keeps_the_speed) on a Hyundai -----------------
@pytest.mark.parametrize("level", LEVELS)
@pytest.mark.parametrize("scene", ((60.0, 80.0), (80.0, 100.0)))
def test_the_1218_scene_now_reaches_the_set_speed_on_a_hyundai(level, scene):
  # the set speed raised at 2 s, the model holding its speed with no plan ahead (set_model), 55 s: before 0 km/h (as the brandless car
  # of that test still does), now the set speed. KOVA: 12/18 꼴 — 전 판 55초 0 km/h, 고친 판 닿음
  before_kph, after_kph = scene
  kw = {"v0_kph": before_kph, "set_kph": lambda t: before_kph if t < 2.0 else after_kph, "personality": level, "seconds": 55.0,
        "model": set_model}
  rows, old = drive(car_params(IONIQ9), **kw), drive(car_params(IONIQ9), base=True, **kw)
  assert reach(rows, after_kph - 1.0, t0=2.0) is not None
  assert max(r.kmh for r in rows) <= after_kph + 0.5
  assert reach(old, after_kph - 1.0, t0=2.0) is None and max(r.kmh for r in old) <= before_kph + 0.5


# ---- ③ a lead in sight, also far away: no raise, the same as before -------------------------------------------------------------
@pytest.mark.parametrize("level", LEVELS)
@pytest.mark.parametrize("distance", (60.0, 100.0, 150.0))
def test_a_lead_in_sight_holds_the_raise(level, distance):
  def lead(v):
    return log.RadarState.LeadData(dRel=distance, vLead=v, vLeadK=v, aLeadK=0.0, vRel=0.0, aLeadTau=1.5, present=True, radar=True,
                                   modelProb=0.9)
  kw = {"v0_kph": 62.0, "set_kph": 72.0, "personality": level, "seconds": 15.0, "lead": lead}
  rows = drive(car_params(IONIQ9), **kw)
  assert all(r.state == fa.RaiseState.off and "lead" in r.reasons for r in rows)
  assert motion(rows) == motion(drive(car_params(IONIQ9), base=True, **kw))


# ---- ④ the same inputs: the model candidate never lower than before (AccelBoost alone) --------------------------------------------
@pytest.mark.parametrize("level", LEVELS)
@pytest.mark.parametrize("model_accel", (0.0, 0.5, 1.5))
def test_model_candidate_never_lower_than_before(level, model_accel):
  kw = {"v0_kph": 62.0, "set_kph": 72.0, "personality": level, "seconds": 12.0, "model_accel": model_accel, "fixed": True}
  rows, old = drive(car_params(IONIQ9), **kw), drive(car_params(IONIQ9), base=True, **kw)
  assert all(r.model >= o.model - 1e-9 for r, o in zip(rows, old, strict=True))
  if model_accel == 0.0:
    assert max(r.model - o.model for r, o in zip(rows, old, strict=True)) > 0.3  # the raise lifts it over AccelBoost


# ---- ⑤ Tesla, a VW MEB with the big model and other brands: frame for frame as before ---------------------------------------------
OTHER_CARS = {
  "tesla": (lambda: car.CarParams.new_message(brand="tesla", openpilotLongitudinalControl=True, pcmCruise=True,
                                              longitudinalActuatorDelay=0.15), {}),
  "meb_big_model": (lambda: meb_car_params(ID4), {"small_model": False}),
  "toyota": (lambda: car.CarParams.new_message(brand="toyota", openpilotLongitudinalControl=True, pcmCruise=False,
                                               longitudinalActuatorDelay=0.5), {}),
  "no_brand": (lambda: car.CarParams.new_message(openpilotLongitudinalControl=True, pcmCruise=False, longitudinalActuatorDelay=0.5), {}),
}


@pytest.mark.parametrize("name", list(OTHER_CARS))
@pytest.mark.parametrize("level", LEVELS)
def test_other_cars_as_before(name, level):
  make, extra = OTHER_CARS[name]
  kw = {"v0_kph": 62.0, "set_kph": 72.0, "personality": level, "seconds": 15.0, **extra}
  rows = drive(make(), **kw)
  assert rows == drive(make(), base=True, **kw)
  assert all(r.state == fa.RaiseState.off and r.reasons == ("off",) for r in rows)


# ---- ⑥ each hold reason on a Hyundai with the default: no raise, the same as before ----------------------------------------------
class LaneChangeWaiting:
  """A lane change speed plan while the turn signal waits (lane_change_speed.LaneChangeSpeed.update), no cap or floor of its own."""
  def update(self, sm, now_ns, **kwargs):
    return LaneChangeSpeedPlan(active=True, reason="test")


HOLDS = {
  "camera_cap": ({"camera_speed_cap": 55.0 * KPH, "camera_eligible": True, "camera_decel_mps2": 1.2}, "cap"),
  "curve_cap": ({"curve_speed_cap": 55.0 * KPH, "curve_eligible": True}, "cap"),
  "curve": ({"event": curve}, "cap"),  # the vision curve offset (curve_speed.py)
  "lane_change": ({"lane_change_speed": LaneChangeWaiting()}, "cap"),
  "nav_turn_within_12s": ({"turn_ahead_m": lambda t, v: max(1.0, v * 11.0), "nav_known": True}, "turn"),
  "under_3_mps": ({"v0_kph": 9.0, "fixed": True}, "slow"),
}


@pytest.mark.parametrize("name", list(HOLDS))
@pytest.mark.parametrize("level", (P.aggressive, P.standard))
def test_each_hold_reason_holds_the_raise(name, level):
  extra, reason = HOLDS[name]
  kw = {"v0_kph": 62.0, "set_kph": 72.0, "personality": level, "seconds": 10.0} | extra
  rows = drive(car_params(IONIQ9), **kw)
  assert all(r.state != fa.RaiseState.raising for r in rows)
  assert sum(reason in r.reasons for r in rows) >= len(rows) - 2
  assert motion(rows) == motion(drive(car_params(IONIQ9), base=True, **kw))
