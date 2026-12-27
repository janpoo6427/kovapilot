"""kova_curvefix_1223 (janpoo 12/23 09:23:52 message 1585090531250278553 '1. A'): the curve speed cap slows down at most -1.2 m/s^2
(the camera's A_SPEED_CAP_MIN) instead of -0.5 (A_CRUISE_MIN) only in a bend the car would take over the steering limit at its speed
now (the model path past 0.9 of controls' 3.0 + roll * g, curve_steer_decel.py), kept while the curve cap stays the one followed.

Hand made model paths only (no logs): a bend whose radius closes from 190 to 54 m at 70 km/h (on), long highway bends the 2.0 m/s^2
curve target slows for but under 0.9 of the steering limit (as before), the latch, the roll, the model missing, invalid or in a lane
change (as before), the minimum with the MPC lead and the model (e2e) candidates (only more braking) and a_max (ACCEL_MAX as before).
The old behaviour is the same planner with the bend check answering False (the -0.5 of before).
KOVA: 넘을 굽이에서만 커브 감속 -0.5 → -1.2 — 넘을 굽이·안 넘을 굽이(고속도로)·유지·기울기·모델 없음/차로 바꿈·후보 min·a_max.
"""
from contextlib import nullcontext
from dataclasses import dataclass
from unittest.mock import patch

import pytest
from opendbc.car.structs import car

from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.addon import longitudinal_planner as addon
from openpilot.kovapilot.bridges.camera_runtime import camera_cruise_speed
from openpilot.kovapilot.bridges.curve_runtime import CurveRuntime
from openpilot.kovapilot.longitudinal import curve_steer_decel
from openpilot.kovapilot.longitudinal.curve_slowdown import MIN_MOVING_SPEED_MPS, CurveLimits, model_path_curvatures
from openpilot.kovapilot.tests.test_camera_runtime import planner_inputs
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.selfdrive.controls.lib.drive_helpers import ACCELERATION_DUE_TO_GRAVITY, MAX_LATERAL_ACCEL_NO_ROLL, clip_curvature
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalPlanSource
from openpilot.selfdrive.controls.lib.longitudinal_planner import (A_CRUISE_MIN, A_SPEED_CAP_MIN, CRUISE_ACCEL_RESPONSE_TIME,
                                                                   J_CRUISE_VALS, LongitudinalPlanner)
from openpilot.selfdrive.modeld.constants import ModelConstants

T_IDXS = list(ModelConstants.T_IDXS)
N = len(T_IDXS)
KPH = CV.KPH_TO_MS
DELAY_S = 0.5  # longitudinalActuatorDelay (the IONIQ 9's)
SEC = 1_000_000_000
DT_NS = int(DT_MDL * 1e9)
# plannerd's curve_limits (addon/plannerd.py): 0.5 m/s^2, 0.6 m/s^3, 1.0 + 0.5 s
CURVE_LIMITS = CurveLimits(decel_mps2=-A_CRUISE_MIN, jerk_mps3=min(J_CRUISE_VALS), response_s=CRUISE_ACCEL_RESPONSE_TIME + DELAY_S,
                           min_turn_speed_mps=MIN_MOVING_SPEED_MPS)


class SM(dict):
  """plannerd's SubMaster as the planner and the curve runtime read it: the messages, valid and alive per service, logMonoTime."""

  def __init__(self, messages, now_ns):
    super().__init__(messages)
    self.valid = dict.fromkeys(messages, True)
    self.alive = dict.fromkeys(messages, True)
    self.logMonoTime = dict.fromkeys(messages, now_ns)

  def all_checks(self, services=None):
    return all(self.valid[s] and self.alive[s] for s in (list(self) if services is None else services))

  def stamp(self, now_ns):
    for service in self.logMonoTime:
      self.logMonoTime[service] = now_ns


def inputs(v, set_kph, roll=0.0):
  sm = SM(planner_inputs(vEgo=v, vCruise=set_kph), SEC)
  sm["selfdriveState"].personality = log.LongitudinalPersonality.standard
  sm["vehicleParameters"].roll = roll
  return sm


def set_path(sm, v, curvature_at, model_accel=0.0):
  """The model path from the car: the speed now planned (v), curvature_at(d) (1/m, + to the right as the model frame) d m ahead (yaw rate
  = curvature * speed)."""
  model = sm["modelV2"]
  ahead = [v * t for t in T_IDXS]
  model.position = {"x": ahead, "y": [0.0] * N, "z": [0.0] * N, "t": T_IDXS}
  model.velocity = {"x": [v] * N, "y": [0.0] * N, "z": [0.0] * N, "t": T_IDXS}
  model.orientationRate = {"x": [0.0] * N, "y": [0.0] * N, "z": [curvature_at(d) * v for d in ahead], "t": T_IDXS}
  model.action.desiredAcceleration = model_accel
  model.action.shouldStop = False


def bend(start_m, radius_from_m, radius_to_m, closing_m, sign=1.0):
  """A road straight up to start_m, then a bend whose radius closes from radius_from_m to radius_to_m over closing_m, then stays."""
  def curvature(s):
    if s < start_m:
      return 0.0
    if s < start_m + closing_m:
      return sign / (radius_from_m + (radius_to_m - radius_from_m) * (s - start_m) / closing_m)
    return sign / radius_to_m
  return curvature


def planner(v):
  cp = car.CarParams.new_message(openpilotLongitudinalControl=True, pcmCruise=False, longitudinalActuatorDelay=DELAY_S)
  return LongitudinalPlanner(cp, init_v=v)


def old_rule(new=False):
  """The old behaviour: the bend check never answers (the curve cap at A_CRUISE_MIN as before); new=True: as it is."""
  return nullcontext() if new else patch.object(addon, "curve_over_steer_limit", lambda sm, v_ego: False)


@dataclass
class Row:
  t: float
  pos: float
  v: float
  a: float
  cap: float | None
  source: str | None
  a_cap: float | None
  on: bool
  road_k: float


def drive(road, *, v0_kph=70.0, set_kph=72.0, roll=0.0, seconds=24.0, new=True, each=None):
  """Closed loop at 20 Hz: the model path of the road ahead -> plannerd's curve runtime -> the planner, whose output becomes the
  car's acceleration after DELAY_S; the car moves along the road. each(i, sm) may change the inputs of a frame."""
  v = v0_kph * KPH
  plan = planner(v)
  runtime = CurveRuntime(CURVE_LIMITS)
  sm = inputs(v, set_kph, roll)
  pipe = [0.0] * int(round(DELAY_S / DT_MDL))
  pos, rows = 0.0, []
  with old_rule(new):
    for i in range(int(seconds / DT_MDL)):
      now = SEC + i * DT_NS
      sm.stamp(now)
      cs = sm["carState"]
      cs.vEgo, cs.aEgo = v, pipe[-1]
      here = pos
      set_path(sm, v, lambda d, here=here: road(here + d))
      if each is not None:
        each(i, sm)
      cruise = camera_cruise_speed(sm, V_CRUISE_MAX, V_CRUISE_UNSET, KPH)
      eligible = cruise is not None and runtime.eligible(sm, now, cruise)
      cap = runtime.speed_cap(sm, cruise) if eligible else None
      if not eligible:
        runtime.invalidate()
      plan.update(sm, curve_speed_cap=cap, curve_eligible=eligible, now_ns=now)
      a = float(plan.output_a_target)
      rows.append(Row(i * DT_MDL, pos, v, a, cap, plan.speed_cap_source, plan.a_speed_cap, plan.kova_curve_steer_decel, road(pos)))
      pipe = [a] + pipe[:-1]
      v = max(0.0, v + pipe[-1] * DT_MDL)
      pos += v * DT_MDL
  return rows


def speed_at(rows, pos_m):
  return next(r.v for r in rows if r.pos >= pos_m)


# 1 -------------------------------------------------------------------------------------------------------------------------------
def test_bend_past_the_steering_limit_slows_down_to_1_2_with_the_jerk():
  # a right bend (+) closing from 190 to 54 m at 70 km/h (set 72), the road banked for it (roll 0.03, right side down: the limit
  # 3.0 + 0.29 = 3.29), as 0851--18 07:26
  road = bend(150.0, 190.0, 54.0, 120.0)
  new, old = drive(road, roll=0.03), drive(road, roll=0.03, new=False)
  assert not any(r.on for r in old)
  first = next(i for i, r in enumerate(new) if r.on)
  # it turns on while the curve cap is the one followed, with the path past 0.9 of the limit at the speed now
  assert new[first].source == "curve"
  assert any(r.source == "curve" and not r.on for r in new[:first])  # the cap came first (2.0 m/s^2 target), at -0.5 then
  # kept every frame the curve cap stays the one followed, off once it is not
  for r in new[first:]:
    if r.source != "curve":
      break
    assert r.on
  # the curve candidate goes down to -1.2 (not past it), through the cruise jerk; the old one stays at -0.5
  caps = [r.a_cap for r in new if r.a_cap is not None]
  assert min(caps) == pytest.approx(A_SPEED_CAP_MIN, abs=1e-6)
  assert min(r.a_cap for r in old if r.a_cap is not None) == pytest.approx(A_CRUISE_MIN, abs=1e-6)
  assert min(r.a for r in new) == pytest.approx(A_SPEED_CAP_MIN, abs=1e-6)
  for prev, r in zip(new[first:], new[first + 1:], strict=False):
    if r.a_cap is not None and prev.a_cap is not None:
      assert r.a_cap - min(prev.a_cap, prev.a) >= -max(J_CRUISE_VALS) * DT_MDL - 1e-9
  reach = next(i for i, r in enumerate(new) if r.a_cap is not None and r.a_cap <= A_SPEED_CAP_MIN + 1e-6)
  assert (reach - first) * DT_MDL >= (A_CRUISE_MIN - A_SPEED_CAP_MIN) / max(J_CRUISE_VALS) - 1e-6
  # the car comes into the tight part (54 m from 270 m on) slower than before
  assert speed_at(new, 270.0) < speed_at(old, 270.0) - 1.0
  # same frames as before until it turns on
  assert [r.a for r in new[:first]] == [r.a for r in old[:first]]


# 2 -------------------------------------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("radius_m,v_kph", [(400.0, 110.0), (300.0, 100.0), (500.0, 120.0)])
def test_long_highway_bend_under_the_steering_limit_is_as_before(radius_m, v_kph):
  # the 2.0 m/s^2 curve target slows the car for it (cap under the set speed), but its lateral acceleration now is under 0.9 x 3.0
  assert 2.0 < (v_kph * KPH) ** 2 / radius_m < 0.9 * MAX_LATERAL_ACCEL_NO_ROLL
  road = bend(200.0, radius_m, radius_m, 1.0)
  new, old = drive(road, v0_kph=v_kph, set_kph=v_kph + 2.0), drive(road, v0_kph=v_kph, set_kph=v_kph + 2.0, new=False)
  assert any(r.source == "curve" for r in new)
  assert not any(r.on for r in new)
  assert [r.a for r in new] == [r.a for r in old]
  assert [r.a_cap for r in new] == [r.a_cap for r in old]
  assert min(r.a_cap for r in new if r.a_cap is not None) >= A_CRUISE_MIN - 1e-9


# 3 -------------------------------------------------------------------------------------------------------------------------------
def sharp(d):
  return 1.0 / 60.0  # 70 km/h: 6.3 m/s^2, far past the limit


def straight(d):
  return 0.0


def step(plan, sm, i, path, *, v=70.0 * KPH, curve_cap=15.0, curve_eligible=True, model_accel=0.0, **caps):
  now = SEC + i * DT_NS
  sm.stamp(now)
  sm["carState"].vEgo = v
  set_path(sm, v, path, model_accel)
  plan.update(sm, curve_speed_cap=curve_cap, curve_eligible=curve_eligible, now_ns=now, **caps)
  return plan.kova_curve_steer_decel


def test_kept_while_the_curve_cap_is_followed_off_once_it_is_not():
  v = 70.0 * KPH
  plan, sm = planner(v), inputs(v, 72.0)
  assert step(plan, sm, 0, straight) is False  # the curve cap followed, the path under the limit: -0.5 as before
  assert step(plan, sm, 1, sharp) is True
  assert step(plan, sm, 2, straight) is True  # a frame without it keeps it
  sm.valid["modelV2"] = False
  assert step(plan, sm, 3, straight) is True  # kept also with an invalid model frame (not newly turned on, see below)
  sm.valid["modelV2"] = True
  assert step(plan, sm, 4, sharp, curve_eligible=False) is False  # the curve cap released (its input stopped counting)
  assert plan.speed_cap_releasing
  assert step(plan, sm, 5, straight) is False  # followed again: checked again
  assert step(plan, sm, 6, sharp) is True
  # another cap followed (a lower camera cap): off; back to the curve cap without the bend: stays off
  assert step(plan, sm, 7, sharp, camera_speed_cap=12.0, camera_eligible=True) is False
  assert plan.speed_cap_source == "camera"
  assert step(plan, sm, 8, straight) is False
  assert step(plan, sm, 9, sharp) is True
  # the cap at or over the set speed (not followed, released at the jerk): off
  sm["carState"].vCruise = 50.0
  assert step(plan, sm, 10, sharp) is False
  sm["carState"].vCruise = 72.0
  # no cap: off, the planner resets (long control off): off
  assert step(plan, sm, 11, sharp) is True
  assert step(plan, sm, 12, sharp, curve_cap=None) is False
  assert step(plan, sm, 13, sharp) is True
  sm["controlsState"].longControlState = "off"
  assert step(plan, sm, 14, sharp) is False


# 4 -------------------------------------------------------------------------------------------------------------------------------
def constant_path_sm(v, lat_accel, roll):
  sm = inputs(v, 200.0, roll)
  set_path(sm, v, lambda d: lat_accel / v ** 2)
  return sm


@pytest.mark.parametrize("roll", [0.0, 0.03, -0.03, 0.06])
def test_limits_are_those_controls_clips_to(roll):
  # clip_curvature (drive_helpers) clips a far too sharp curvature to these lateral accelerations on either side
  v = 20.0
  low, high = curve_steer_decel.lateral_accel_limits(roll)
  for sign, bound in ((1, high), (-1, low)):
    clipped, limited = clip_curvature(v, sign * 0.1, sign * 0.1, roll)
    assert limited
    assert clipped * v ** 2 == pytest.approx(bound, abs=1e-9)
  assert high == pytest.approx(MAX_LATERAL_ACCEL_NO_ROLL + roll * ACCELERATION_DUE_TO_GRAVITY)


@pytest.mark.parametrize("lat_accel,roll,expected", [
  (2.85, 0.0, True), (2.65, 0.0, False), (-2.85, 0.0, True), (-2.65, 0.0, False),
  # the bank on the bend's side lifts the limit (0.9 x 3.29 = 2.97), against it lowers it (0.9 x 2.71 = 2.44)
  (2.85, 0.03, False), (2.85, -0.03, True), (-2.85, 0.03, True), (-2.85, -0.03, False),
  (2.50, -0.03, True), (2.50, 0.0, False), (2.95, 0.03, False), (3.00, 0.03, True),
])
def test_roll_side_and_size(lat_accel, roll, expected):
  v = 19.4
  assert curve_steer_decel.curve_over_steer_limit(constant_path_sm(v, lat_accel, roll), v) is expected
  # and in the planner: the curve candidate past -0.5 only when on
  plan, sm = planner(v), constant_path_sm(v, lat_accel, roll)
  sm["carState"].vCruise = 72.0
  for i in range(60):
    step(plan, sm, i, lambda d: lat_accel / v ** 2, v=v, curve_cap=12.0)
  assert plan.kova_curve_steer_decel is expected
  assert (plan.a_speed_cap < A_CRUISE_MIN - 1e-6) is expected


@pytest.mark.parametrize("radius_m,v_kph,expected", [(300.0, 110.0, True), (300.0, 100.0, False), (54.0, 57.5, True), (54.0, 47.0, True),
                                                      (54.0, 40.0, False)])
def test_radius_and_speed(radius_m, v_kph, expected):
  # 300 m at 110 km/h is 3.1 m/s^2 (past the 3.0 limit itself), at 100 km/h 2.57 (under 2.7); 54 m at 57.5 km/h 4.7, at 47 km/h
  # 3.2 (still past 2.7), at 40 km/h 2.3
  v = v_kph * KPH
  sm = inputs(v, 200.0)
  set_path(sm, v, lambda d: 1.0 / radius_m)
  assert curve_steer_decel.curve_over_steer_limit(sm, v) is expected


def test_same_curvatures_as_the_curve_slowdown():
  # the median of three neighbouring points, as estimate_curve: one odd point does not count, two do
  v = 20.0
  sm = inputs(v, 200.0)
  set_path(sm, v, straight)
  model = sm["modelV2"]
  yaw = [0.0] * N
  yaw[8] = 0.5  # one point at 25 m/s^2
  model.orientationRate = {"x": [0.0] * N, "y": [0.0] * N, "z": yaw, "t": T_IDXS}
  assert max(abs(c) for c in model_path_curvatures(model)) == 0.0
  assert curve_steer_decel.curve_over_steer_limit(sm, v) is False
  yaw[9] = 0.5
  model.orientationRate = {"x": [0.0] * N, "y": [0.0] * N, "z": yaw, "t": T_IDXS}
  assert max(model_path_curvatures(model)) == pytest.approx(0.5 / v)
  assert curve_steer_decel.curve_over_steer_limit(sm, v) is True
  # beyond 6 s it is not read (as the curve slowdown)
  yaw = [0.0] * N
  late = [i for i, t in enumerate(T_IDXS) if t > 6.0]
  for i in late:
    yaw[i] = 0.5
  model.orientationRate = {"x": [0.0] * N, "y": [0.0] * N, "z": yaw, "t": T_IDXS}
  assert curve_steer_decel.curve_over_steer_limit(sm, v) is False


# 5 -------------------------------------------------------------------------------------------------------------------------------
def lane_change(sm):
  sm["modelV2"].meta.laneChangeState = log.LaneChangeState.laneChangeStarting


def invalid(sm):
  sm.valid["modelV2"] = False


def not_alive(sm):
  sm.alive["modelV2"] = False


def no_path(sm):
  model = sm["modelV2"]
  model.position = {"x": [], "y": [], "z": [], "t": []}
  model.velocity = {"x": [], "y": [], "z": [], "t": []}
  model.orientationRate = {"x": [], "y": [], "z": [], "t": []}


@pytest.mark.parametrize("spoil", [lane_change, invalid, not_alive])
def test_no_model_invalid_or_lane_change_is_as_before(spoil):
  v = 70.0 * KPH
  rows = {}
  for new in (True, False):
    plan, sm = planner(v), inputs(v, 72.0)
    out = []
    with old_rule(new):
      for i in range(80):
        now = SEC + i * DT_NS
        sm.stamp(now)
        set_path(sm, v, sharp)
        spoil(sm)
        plan.update(sm, curve_speed_cap=15.0, curve_eligible=True, now_ns=now)
        out.append((float(plan.output_a_target), plan.a_speed_cap, plan.kova_curve_steer_decel))
    rows[new] = out
  assert not any(on for _, _, on in rows[True])
  assert rows[True] == rows[False]
  assert min(a for _, a, _ in rows[True]) == pytest.approx(A_CRUISE_MIN, abs=1e-6)


def test_no_model_path_is_off():
  v = 70.0 * KPH
  sm = inputs(v, 72.0)
  set_path(sm, v, sharp)
  assert curve_steer_decel.curve_over_steer_limit(sm, v) is True
  no_path(sm)
  assert curve_steer_decel.curve_over_steer_limit(sm, v) is False
  assert curve_steer_decel.curve_over_steer_limit(SM({"modelV2": log.ModelDataV2.new_message(),
                                                      "vehicleParameters": log.VehicleParameters.new_message()}, SEC), v) is False
  for roll in (float("nan"), float("inf")):
    sm = inputs(v, 72.0, roll)
    set_path(sm, v, sharp)
    assert curve_steer_decel.curve_over_steer_limit(sm, v) is False
  sm = inputs(v, 72.0)
  set_path(sm, v, sharp)
  assert curve_steer_decel.curve_over_steer_limit(sm, float("nan")) is False


# 6 -------------------------------------------------------------------------------------------------------------------------------
def run_pair(frames, *, model_accel=0.0, lead=None, v=70.0 * KPH):
  out = {}
  for new in (True, False):
    plan, sm = planner(v), inputs(v, 72.0)
    if lead is not None:
      sm["radarState"].leadOne = lead
    rows = []
    with old_rule(new):
      for i in range(frames):
        step(plan, sm, i, sharp, v=v, model_accel=model_accel)
        rows.append((float(plan.output_a_target), plan.mpc.source, plan.a_speed_cap, plan.kova_curve_steer_decel))
    out[new] = rows
  return out[True], out[False]


def test_a_stronger_model_or_lead_braking_is_kept_the_curve_only_adds():
  # the model (e2e) asks -2.0: it stays the lowest candidate, frame by frame the same as before
  new, old = run_pair(60, model_accel=-2.0)
  assert all(on for *_, on in new[1:])
  assert [a for a, *_ in new] == [a for a, *_ in old]
  assert all(src == LongitudinalPlanSource.e2e for _, src, *_ in new[5:])
  assert min(c for _, _, c, _ in new) < A_CRUISE_MIN - 0.3  # the curve candidate itself went lower than before
  # a slow lead close ahead (the MPC brakes harder than 1.2): the lead's braking, the same as before
  lead = {"present": True, "dRel": 18.0, "yRel": 0.0, "vRel": -9.4, "vLead": 10.0, "vLeadK": 10.0, "aLeadK": -1.0, "aLeadTau": 1.5,
          "modelProb": 1.0, "radar": True}
  new, old = run_pair(40, lead=lead)
  assert all(src in (LongitudinalPlanSource.lead0, LongitudinalPlanSource.lead1) for _, src, *_ in new[:20])
  assert [a for a, *_ in new] == [a for a, *_ in old]
  # the curve candidate is one more in the minimum: never a higher output than before
  new, old = run_pair(60)
  assert all(a_new <= a_old + 1e-9 for (a_new, *_), (a_old, *_) in zip(new, old, strict=True))
  assert min(a for a, *_ in new) < min(a for a, *_ in old) - 0.3


# 7 -------------------------------------------------------------------------------------------------------------------------------
def test_a_max_stays_accel_max():
  # on, with the cap 3 m/s over the car: the curve candidate climbs as before (to ACCEL_MAX at the jerk, not the camera's
  # (cap - v) / SPEED_CAP_SETTLE_TIME = 1.0 settle)
  v = 70.0 * KPH
  rows = {}
  for new in (True, False):
    plan, sm = planner(v), inputs(v, 100.0)
    out = []
    with old_rule(new):
      for i in range(80):
        out.append((step(plan, sm, i, sharp, v=v, curve_cap=v + 3.0), plan.a_speed_cap))
    rows[new] = out
  assert all(on for on, _ in rows[True])
  assert [c for _, c in rows[True]] == [c for _, c in rows[False]]
  assert max(c for _, c in rows[True]) > (3.0 / addon.SPEED_CAP_SETTLE_TIME) + 0.5
