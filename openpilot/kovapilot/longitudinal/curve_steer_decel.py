"""KOVA kova_curvefix_1223 (janpoo 12/23 09:23:52 message 1585090531250278553 '1. A', plan 09:29 message 1585091891194765505): the
curve speed cap may slow down as hard as the camera one (A_SPEED_CAP_MIN, -1.2 m/s^2) instead of the cruise limit (A_CRUISE_MIN,
-0.5), only in a bend the car would take over the steering limit at its speed now.

The bend: the model path the curve slowdown reads (curve_slowdown.model_path_curvatures - the same points 6 s or 180 m ahead and the
same three point median) has a curvature whose lateral acceleration at the speed now is past STEER_LIMIT_FRACTION of the bound controls
clips the desired curvature to on that side (drive_helpers.clip_curvature: MAX_LATERAL_ACCEL_NO_ROLL + roll * g for a curvature to the
right (+, the model frame has y to the right), -MAX_LATERAL_ACCEL_NO_ROLL + roll * g to the left, roll = vehicleParameters.roll, + with
the right side down). Not with the model message missing or invalid, nor during a lane change (the curve slowdown reads no path then).

Why (0851--18 07:26, 1223a): the curve slowdown caught the bend at 07:26:03.08 (target 66 -> 50 -> 42 km/h, the car at 70.6 km/h),
but its cap candidate was held at -0.5 m/s^2 and the car went into the bend at 57.5 km/h, where the steering stayed at its limit for
4 s; with -1.2 from 07:26:03.37 (the path first past 0.9 of the limit) it would have been 47 km/h there [open replay]. A long
highway bend the 2.0 m/s^2 curve target slows for but under 0.9 of the steering limit (400 m radius at 110 km/h: 2.3 m/s^2 now,
the target 102 km/h) keeps -0.5, so such bends are not slowed down harder than before; a bend past it (300 m at 110 km/h: 3.1 m/s^2,
over the 3.0 limit itself) gets the -1.2.

KOVA: 커브 상한이 고른 굽이를 지금 빠르기로 돌면 조향 한도(3.0+기울기, controls 와 같은 셈)의 0.9 를 넘을 때만 그 굽이 동안 감속 한도를
-0.5 → -1.2(카메라와 같은 값). 07:26 셈 57.5 → 47 km/h. 고속도로 긴 굽이(2.0 기준 상한은 잡히지만 한도 0.9 안, 예 반지름 400 m·110 km/h)는
지금 그대로 -0.5.
"""
from math import isfinite

from openpilot.kovapilot.longitudinal.curve_slowdown import lane_change_active, model_path_curvatures
from openpilot.selfdrive.controls.lib.drive_helpers import ACCELERATION_DUE_TO_GRAVITY, MAX_LATERAL_ACCEL_NO_ROLL

# A bend over this part of the steering (lateral acceleration) limit at the speed now. KOVA: 조향 한도의 0.9 넘는 굽이
STEER_LIMIT_FRACTION = 0.9


def lateral_accel_limits(roll: float) -> tuple[float, float]:
  """The lateral acceleration bounds (m/s^2, + to the right) controls clips the desired curvature to, as drive_helpers.clip_curvature."""
  roll_compensation = roll * ACCELERATION_DUE_TO_GRAVITY
  return -MAX_LATERAL_ACCEL_NO_ROLL + roll_compensation, MAX_LATERAL_ACCEL_NO_ROLL + roll_compensation


def path_over_steer_limit(curvatures, v_ego: float, roll: float) -> bool:
  """True if a path curvature (1/m, + to the right) at v_ego is past STEER_LIMIT_FRACTION of the bound of its side."""
  if not (isfinite(v_ego) and isfinite(roll)):
    return False
  min_lat_accel, max_lat_accel = lateral_accel_limits(roll)
  v2 = v_ego * v_ego
  return any(v2 * curvature > STEER_LIMIT_FRACTION * max_lat_accel or v2 * curvature < STEER_LIMIT_FRACTION * min_lat_accel
             for curvature in curvatures)


def curve_over_steer_limit(sm, v_ego: float) -> bool:
  """The bend of the frame's model path is one the car would take over the steering limit at v_ego (see the module). False with the
  model message not alive or invalid (SubMaster.all_checks, as the plan's own valid) or during a lane change."""
  if not sm.all_checks(['modelV2']):
    return False
  model = sm['modelV2']
  if lane_change_active(model):
    return False
  return path_over_steer_limit(model_path_curvatures(model), v_ego, sm['vehicleParameters'].roll)
