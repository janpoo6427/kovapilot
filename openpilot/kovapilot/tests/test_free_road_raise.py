"""Free road raise (janpoo 2026-12-02 10:34, 11:12 A, 11:17 A): with no lead and the model only holding its speed the
planner climbs to the set speed after 3 s, at 0.3 / 0.5 / 0.8 m/s^2 by personality, never over the set speed, and keeps
the model value at once for each hold reason (model braking or stop, model speed plan drop, lead, curve or speed cap,
navigation turn within 12 s)."""
from types import SimpleNamespace

import numpy as np
import pytest
from opendbc.car.structs import car

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.longitudinal import free_accel as fa
from openpilot.kovapilot.tests.test_camera_runtime import planner_inputs
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.modeld.constants import ModelConstants

P = log.LongitudinalPersonality
DT_NS = int(DT_MDL * 1e9)
T_IDXS = list(ModelConstants.T_IDXS)


def kph(value):
  return value / 3.6


def set_model(sm, v, accel=0.0, *, stop=False, drop_mps=0.0, drop_at_s=4.0):
  model = sm["modelV2"]
  model.action.desiredAcceleration = accel
  model.action.shouldStop = stop
  speeds = [v - (drop_mps if t >= drop_at_s else 0.0) for t in T_IDXS]
  model.velocity = {"x": speeds, "y": [0.0] * len(T_IDXS), "z": [0.0] * len(T_IDXS), "t": T_IDXS}
  model.position = {"x": [0.0] * len(T_IDXS), "y": [0.0] * len(T_IDXS), "z": [0.0] * len(T_IDXS), "t": T_IDXS}
  model.orientationRate = {"x": [0.0] * len(T_IDXS), "y": [0.0] * len(T_IDXS), "z": [0.0] * len(T_IDXS), "t": T_IDXS}


V0_DEFAULT = 48 / 3.6


def drive(*, seconds=20.0, v0=V0_DEFAULT, set_kph=56.0, personality=P.standard, model_accel=0.0, event=None,
          turn_ahead=None, delay_s=0.2):
  """Closed loop: the planner output becomes the car's acceleration after delay_s. event(t, sm) may change the inputs.
  Returns per frame (t, v, output accel, model candidate after the raise, state)."""
  cp = car.CarParams.new_message(openpilotLongitudinalControl=True, pcmCruise=False, longitudinalActuatorDelay=delay_s)
  planner = LongitudinalPlanner(cp, init_v=v0)
  sm = planner_inputs(vEgo=v0, vCruise=set_kph)
  sm["selfdriveState"].personality = personality
  pipe = [0.0] * max(1, int(round(delay_s / DT_MDL)))
  v, rows = v0, []
  for i in range(int(seconds / DT_MDL)):
    t = i * DT_MDL
    cs = sm["carState"]
    cs.vEgo, cs.aEgo, cs.standstill = v, pipe[-1], v < 0.01
    set_model(sm, v, model_accel)
    sm["radarState"] = log.RadarState.new_message()
    ta = turn_ahead(t, v) if turn_ahead is not None else None
    if event is not None:
      event(t, sm)
    planner.update(sm, now_ns=1_000_000_000 + i * DT_NS, turn_ahead_m=ta)
    a = float(planner.output_a_target)
    rows.append((t, v, a, planner.free_raise.a_raise, planner.free_raise.state))
    pipe = [a] + pipe[:-1]
    v = max(0.0, v + pipe[-1] * DT_MDL)
  return rows


def first_raise(rows):
  return next((t for t, _, _, _, state in rows if state == fa.RaiseState.raising), None)


def test_climbs_to_set_speed_after_waiting_3s():
  rows = drive()
  start = first_raise(rows)
  assert start is not None and fa.WAIT_S < start <= fa.WAIT_S + 2 * DT_MDL
  # nothing changes while waiting: the model value (0) wins as before
  assert all(abs(a) < 1e-6 for t, _, a, _, _ in rows if t < start)
  reached = next((t for t, v, *_ in rows if v >= kph(56) - kph(1)), None)
  assert reached is not None and reached < start + 10.0
  assert max(v for _, v, *_ in rows) <= kph(56) + 0.05


@pytest.mark.parametrize("personality,accel", [(P.relaxed, 0.3), (P.standard, 0.5), (P.aggressive, 0.8),
                                               (P.moreRelaxed, 0.3)])
def test_raise_accel_by_personality(personality, accel):
  rows = drive(personality=personality, v0=kph(40), set_kph=80.0, seconds=12.0)
  top = max(r[2] for r in rows)
  assert top == pytest.approx(accel, abs=0.02)
  assert max(v for _, v, *_ in rows) <= kph(80)


@pytest.mark.parametrize("personality", [P.relaxed, P.standard])
def test_never_over_set_speed_from_just_under(personality):
  for set_kph in (30.0, 56.0, 100.0):
    for gap in (2.0, 8.0, 20.0):
      rows = drive(v0=kph(set_kph - gap), set_kph=set_kph, personality=personality, seconds=30.0)
      assert max(v for _, v, *_ in rows) <= kph(set_kph) + 0.01


def test_aggressive_overshoot_not_more_than_the_model_boost(monkeypatch):
  # aggressive adds AGGRESSIVE_ACCEL_BOOST (0.1 m/s^2) to the model value as before; the raise itself adds no overshoot
  for set_kph in (56.0, 100.0):
    raised = max(v for _, v, *_ in drive(v0=kph(set_kph - 2), set_kph=set_kph, personality=P.aggressive, seconds=30.0))
    with monkeypatch.context() as m:
      m.setattr(fa, "WAIT_S", 1e9)
      before = max(v for _, v, *_ in drive(v0=kph(set_kph - 2), set_kph=set_kph, personality=P.aggressive, seconds=30.0))
    assert raised <= before + 0.01


def test_on_set_speed_model_value_kept():
  rows = drive(v0=kph(56), set_kph=56.0, model_accel=0.0, seconds=8.0)
  assert all(raise_ is None or raise_ <= 0.02 for *_, raise_, _ in rows)
  assert max(v for _, v, *_ in rows) <= kph(56) + 1e-6


def lead(t, sm):
  ld = sm["radarState"].leadOne
  ld.present, ld.dRel, ld.vLead, ld.vLeadK, ld.vRel, ld.aLeadTau, ld.modelProb = True, 90.0, 14.0, 14.0, 0.0, 1.5, 0.9


def model_brake(t, sm):
  sm["modelV2"].action.desiredAcceleration = -0.35


def model_stop(t, sm):
  sm["modelV2"].action.shouldStop = True


def plan_drop(t, sm):
  v = sm["carState"].vEgo
  set_model(sm, v, sm["modelV2"].action.desiredAcceleration, drop_mps=kph(3.5), drop_at_s=5.5)


def curve(t, sm):
  # the model turns at 3 m/s^2 of lateral acceleration within 6 s: the vision curve offset (curve_speed.py)
  v = sm["carState"].vEgo
  sm["modelV2"].orientationRate = {"x": [0.0] * len(T_IDXS), "y": [0.0] * len(T_IDXS), "z": [3.0 / max(v, 1.0)] * len(T_IDXS),
                                   "t": T_IDXS}


def turn_close(t, v):
  return max(1.0, v * 11.0)


HOLDS = {"model_brake": (model_brake, None), "model_stop": (model_stop, None), "plan_drop": (plan_drop, None),
         "lead": (lead, None), "curve": (curve, None), "turn_within_12s": (None, turn_close)}


@pytest.mark.parametrize("name", list(HOLDS))
def test_no_raise_for_each_hold_reason(name):
  event, turn = HOLDS[name]
  rows = drive(event=event, turn_ahead=turn, seconds=10.0)
  assert first_raise(rows) is None
  assert all(raise_ is None for *_, raise_, _ in rows)


def test_plan_drop_of_3kph_or_less_does_not_hold():
  def small_drop(t, sm):
    set_model(sm, sm["carState"].vEgo, 0.0, drop_mps=kph(2.5), drop_at_s=5.0)

  def late_drop(t, sm):  # more than 3 km/h, but after 6 s
    set_model(sm, sm["carState"].vEgo, 0.0, drop_mps=kph(6.0), drop_at_s=6.5)
  assert first_raise(drive(event=small_drop, seconds=6.0)) is not None
  assert first_raise(drive(event=late_drop, seconds=6.0)) is not None


def test_turn_beyond_12s_does_not_hold():
  assert first_raise(drive(turn_ahead=lambda t, v: v * 13.0 + 5.0, seconds=6.0)) is not None


def test_speed_cap_holds():
  cp = car.CarParams.new_message(openpilotLongitudinalControl=True, pcmCruise=False, longitudinalActuatorDelay=0.2)
  planner = LongitudinalPlanner(cp, init_v=kph(45))
  sm = planner_inputs(vEgo=kph(45), vCruise=80.0)
  for i in range(int(6.0 / DT_MDL)):
    set_model(sm, kph(45))
    planner.update(sm, now_ns=1_000_000_000 + i * DT_NS, road_limit_speed_cap=kph(60), road_limit_eligible=True)
    assert planner.free_raise.state == fa.RaiseState.off and "cap" in planner.free_raise.reasons


@pytest.mark.parametrize("name", list(HOLDS))
def test_hold_reason_stops_raise_at_once(name):
  event, turn = HOLDS[name]
  t_on = 5.0
  rows = drive(v0=kph(40), set_kph=80.0, seconds=7.0, event=(lambda t, sm: event(t, sm) if t >= t_on and event else None),
               turn_ahead=(lambda t, v: turn(t, v) if t >= t_on and turn else None))
  before = [r for r in rows if r[0] < t_on]
  assert before[-1][4] == fa.RaiseState.raising and before[-1][3] > 0.2
  first = next(r for r in rows if r[0] >= t_on)
  assert first[4] == fa.RaiseState.off and first[3] is None
  # the output is back to the model or below on that same frame (lead MPC, curve offset, model braking)
  assert first[2] <= 0.0 + 1e-6


def test_wait_restarts_after_a_short_hold():
  def blink_lead(t, sm):
    if 2.0 <= t < 2.2:
      lead(t, sm)
  rows = drive(event=blink_lead, seconds=8.0)
  assert first_raise(rows) == pytest.approx(2.2 + fa.WAIT_S + DT_MDL, abs=2 * DT_MDL)


def test_disengaged_or_gas_resets():
  cp = car.CarParams.new_message(openpilotLongitudinalControl=True, pcmCruise=False, longitudinalActuatorDelay=0.2)
  planner = LongitudinalPlanner(cp, init_v=kph(45))
  sm = planner_inputs(vEgo=kph(45), vCruise=80.0)
  for i in range(int(5.0 / DT_MDL)):
    set_model(sm, kph(45))
    planner.update(sm, now_ns=1_000_000_000 + i * DT_NS)
  assert planner.free_raise.state == fa.RaiseState.raising
  sm["controlsState"].longControlState = "off"
  planner.update(sm, now_ns=2_000_000_000)
  assert planner.free_raise.state == fa.RaiseState.off and planner.free_raise.a_raise is None


def test_slow_or_standing_holds():
  rows = drive(v0=kph(8), set_kph=56.0, seconds=6.0)
  assert first_raise(rows) is None


def test_missing_model_plan_holds():
  reasons = fa.hold_reasons(a_e2e=0.0, should_stop_e2e=False, model=log.ModelDataV2.new_message(),
                            radar_state=log.RadarState.new_message(), capped=False, turn_ahead_m=None, v_ego=15.0,
                            standstill=False)
  assert reasons == ("plan",)


def navigation(distance, next_gap=None, *, turn=12, source="carrotV2", active=True):
  return SimpleNamespace(source=source, guidanceActive=active, offRoute=False,
                         current=SimpleNamespace(valid=True, turnType=turn, distanceM=distance),
                         next=SimpleNamespace(valid=next_gap is not None, turnType=13, distanceM=next_gap or 0.0))


def test_turn_ahead_counts_down_and_expires():
  ahead = fa.TurnAhead()
  ahead.receive(navigation(200.0), 1_000_000_000)
  assert ahead.distance(1_000_000_000, 10.0) == pytest.approx(200.0)
  assert ahead.distance(1_050_000_000, 10.0) == pytest.approx(199.5)
  assert ahead.distance(1_100_000_000, 10.0) == pytest.approx(199.0)
  assert ahead.distance(2_200_000_000, 10.0) is None  # older than 1 s
  ahead.receive(navigation(300.0, 50.0, turn=11), 3_000_000_000)  # 11 is not a turn: the next one (350 m) counts
  assert ahead.distance(3_000_000_000, 10.0) == pytest.approx(350.0)
  ahead.receive(navigation(80.0, source="carrotLegacy"), 3_100_000_000)
  assert ahead.distance(3_100_000_000, 10.0) is None


def test_turn_ahead_12s_examples():
  # 40 km/h: about 133 m, 80 km/h: about 267 m (janpoo 11:17 A)
  base = {"a_e2e": 0.0, "should_stop_e2e": False, "radar_state": log.RadarState.new_message(), "capped": False,
          "standstill": False}
  sm = planner_inputs()
  set_model(sm, kph(40))
  assert "turn" in fa.hold_reasons(model=sm["modelV2"], turn_ahead_m=130.0, v_ego=kph(40), **base)
  assert "turn" not in fa.hold_reasons(model=sm["modelV2"], turn_ahead_m=140.0, v_ego=kph(40), **base)
  assert "turn" in fa.hold_reasons(model=sm["modelV2"], turn_ahead_m=265.0, v_ego=kph(80), **base)
  assert "turn" not in fa.hold_reasons(model=sm["modelV2"], turn_ahead_m=270.0, v_ego=kph(80), **base)
  assert np.isclose(kph(40) * fa.TURN_TIME_S, 133.3, atol=0.1)
