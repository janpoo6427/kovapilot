"""KOVA kova_id4laneguard_1224 (geniu 2026-12-24 '차선넘음 방지를 만드는게 좋을거 같어'): in a traffic jam a VW MEB keeps its sides inside
the lane lines. Below 30 km/h the driving model (Impala) steers at the line of the car ahead, 0.0013-0.0035 1/m per metre beside it,
and hardly at the lane centre (-0.0009 to 0.0010; drives 000001cf and 000001d4, 2026-12-22 and 12-24): a lead that keeps to one side
takes us over the line, most of all in lanes of 2.4-2.8 m. steering.lane_centering acts from 30 km/h only and
steering.lane_centering_low learns an average, about 0 here.

The guard adds nothing while each side of the car has MARGIN_M to its line PREVIEW_S ahead (less in a narrow lane: MARGIN_SHARE of the
free half). Nearer than that it adds a small curvature toward the lane centre, GAIN per metre short, at most CURVATURE_MAX and
ACCEL_MAX, changing by at most CURVATURE_RATE; so it gives the model its place in the lane and only holds it off the line. In full up to
FULL_KPH, out by END_KPH; under HOLD_KPH it stays as it is (no steering on the spot).

Not (out within a second) while the conditions of lane_centering hold (driver steering, turn signals, lane changes, returns, navigation
turn signals, model desires, each with its hold), without both lines at LINE_PROB, a width outside WIDTH, after a jump of the lane,
when the car already is OFFSET_MAX or more off the centre (between two lanes) or when the model's path leaves the lane on purpose
(PATH_OFF_BP from the centre at PATH_X_M: around something in the way).
modeld adds it to modelV2.action.desiredCurvature after lane centering, before a return after a cancelled lane change; prev_action keeps
the model's own. Signs as in lane_centering: + is right. Every other car: no guard.
KOVA: MEB 저속 차선 넘음 방지 — 시속 30 km 밑에서 옆면과 차선 사이가 20 cm 보다 가까워질 때만 가운데 쪽으로 약하게 되돌림. 깜빡이·핸들·차선 변경·
차선 안 보임·모델이 일부러 비켜 갈 때는 안 함."""
from dataclasses import dataclass
import math

import numpy as np

HALF_WIDTH_M = 0.93     # half the ID.4 without mirrors (1.852 m)
MARGIN_M = 0.20         # m kept between the car's side and the line
MARGIN_SHARE = 0.6      # and at most this share of the free half of the lane (2.4 m: 0.16 m)
PREVIEW_S = 1.0
PREVIEW_M = (4.0, 8.0)  # the guard looks this far ahead: PREVIEW_S x v within these
GAIN = 0.03             # 1/m per metre short of the margin
CURVATURE_MAX = 0.006   # 1/m, about 15 degrees of the steering wheel
ACCEL_MAX = 0.15        # m/s^2, as lane_centering on a straight road
CURVATURE_RATE = 0.006  # 1/m per second
FILTER_S = 0.25         # s, the lane lines jump by 1-3 cm from frame to frame
FULL_KPH, END_KPH, HOLD_KPH = 25.0, 30.0, 3.0
LINE_PROB = 0.6
WIDTH = (2.3, 4.0)      # m
OFFSET_MAX = 1.3        # m
PATH_X_M = 10.0
PATH_OFF_BP = (1.0, 1.4)  # m from the lane centre: 1 -> 0
JUMP_M = 0.4            # m, the centre or the width from one frame to the next
JUMP_HOLD_S = 1.0
IN_PER_S, OUT_PER_S = 1.0, 2.0


MEB_LANE_GUARD = True   # False: no guard at all. KOVA: False = 끔(모델 조향 그대로)


def lane_guard(CP, dt: float):
  """This car's LaneGuard, None: none (every car but a VW MEB)."""
  from opendbc.car.volkswagen.values import VolkswagenFlags
  if not (MEB_LANE_GUARD and CP.brand == "volkswagen" and CP.flags & VolkswagenFlags.MEB):
    return None
  return LaneGuard(dt)


@dataclass
class Lane:
  """The ego lane as modelV2 gives it: lines 1 and 2 over lane_x, the model's path, the curvature the model asks for."""
  lane_x: np.ndarray
  left_y: np.ndarray
  right_y: np.ndarray
  left_prob: float
  right_prob: float
  path_x: np.ndarray
  path_y: np.ndarray
  model_curvature: float


class LaneGuard:
  def __init__(self, dt: float):
    self.dt = dt
    self.reset()

  def reset(self) -> None:
    self.curvature = 0.0
    self.share = 0.0
    self.short = 0.0  # m short of the margin, filtered; + right side
    self.last: tuple[float, float] | None = None
    self.jump_s = 0.0

  def _short(self, lane: Lane, v_ego: float) -> tuple[float, float] | None:
    """(m short of the margin, + on the right, 0 inside it; the share of the model's own path), None without a lane."""
    if not (lane.left_prob >= LINE_PROB and lane.right_prob >= LINE_PROB):
      self.last = None
      return None
    x = float(np.clip(PREVIEW_S * v_ego, *PREVIEW_M))
    left, right = float(np.interp(x, lane.lane_x, lane.left_y)), float(np.interp(x, lane.lane_x, lane.right_y))
    centre, width = (left + right) / 2.0, right - left
    if not (math.isfinite(centre) and math.isfinite(lane.model_curvature) and WIDTH[0] <= width <= WIDTH[1]):
      self.last = None
      return None
    if self.last is not None and max(abs(centre - self.last[0]), abs(width - self.last[1])) > JUMP_M:
      self.jump_s = JUMP_HOLD_S
    self.last = (centre, width)
    offset = lane.model_curvature * x * x / 2.0 - centre  # the car x ahead from the lane centre
    if self.jump_s > 0.0 or abs(offset) >= OFFSET_MAX:
      return None
    free = max(width / 2.0 - HALF_WIDTH_M, 0.0)
    allowed = free - min(MARGIN_M, MARGIN_SHARE * free)
    # the model's path from the lane centre; a path that ends sooner (stopping) says nothing
    own = 1.0
    if len(lane.path_x) > 1 and lane.path_x[-1] >= PATH_X_M:
      path = float(np.interp(PATH_X_M, lane.path_x, lane.path_y))
      middle = float(np.interp(PATH_X_M, lane.lane_x, (np.asarray(lane.left_y) + np.asarray(lane.right_y)) / 2.0))
      own = float(np.interp(abs(path - middle), PATH_OFF_BP, (1.0, 0.0))) if math.isfinite(path - middle) else 0.0
    return math.copysign(max(abs(offset) - allowed, 0.0), offset), own

  def update(self, lane: Lane | None, v_ego: float, lat_active: bool, blocked: bool) -> float:
    """The curvature to add in this frame (exactly 0.0 while it does nothing)."""
    if not lat_active or not math.isfinite(v_ego):
      self.reset()
      return 0.0
    kph = v_ego * 3.6
    self.jump_s = max(self.jump_s - self.dt, 0.0)
    if kph >= END_KPH and self.curvature == 0.0:
      self.share = self.short = 0.0
      self.last = None
      return 0.0
    found = self._short(lane, v_ego) if lane is not None else None
    ok = found is not None and not blocked
    if kph < HOLD_KPH and ok:
      return self.curvature
    share = found[1] * float(np.interp(kph, (FULL_KPH, END_KPH), (1.0, 0.0))) if ok else 0.0
    self.share = float(np.clip(share, self.share - OUT_PER_S * self.dt, self.share + IN_PER_S * self.dt))
    if found is not None:
      self.short += (found[0] - self.short) * self.dt / FILTER_S
    else:
      self.short -= self.short * self.dt / FILTER_S
    limit = min(CURVATURE_MAX, ACCEL_MAX / max(v_ego, 1.0) ** 2)
    wanted = float(np.clip(-GAIN * self.short, -limit, limit)) * self.share
    step = CURVATURE_RATE * self.dt * (1.0 if ok else 2.0)
    self.curvature = float(np.clip(wanted, self.curvature - step, self.curvature + step))
    if abs(self.curvature) < 1e-6 and abs(wanted) < 1e-6:
      self.curvature = 0.0
    return self.curvature


class ModeldLaneGuard:
  """modeld: LaneGuard with the conditions of lane_centering (its block_reason() and holds, whatever its settings are)."""

  def __init__(self, guard: LaneGuard, conditions):
    self.guard = guard
    self.conditions = conditions  # a LaneCentering of its own with the setting on: only its block_reason() runs

  def update(self, sm, model, CS, lane_change_state, alc, v_ego: float, kova_meta=None) -> float:
    if len(model.laneLines) < 3 or len(model.laneLineProbs) < 3:
      return self.guard.update(None, v_ego, bool(sm["carControl"].latActive), True)
    i = self.conditions.model_inputs(sm, model, CS, lane_change_state, alc, v_ego, kova_meta)
    blocked = self.conditions.block_reason(i) != ""
    lane = None
    if len(i.lane_x) > 1 and len(i.lane_x) == len(i.left_y) == len(i.right_y) and len(i.path_x) == len(i.path_y):
      lane = Lane(i.lane_x, i.left_y, i.right_y, i.left_prob, i.right_prob, i.path_x, i.path_y, i.model_curvature)
    return self.guard.update(lane, i.v_ego, i.lat_active, blocked)
