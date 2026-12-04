"""KOVA lane centering (steering.lane_centering): 0 off (default), 1 on = carrot LanelessCentering 100 %.

kova_lanemode2_1202 (janpoo 2026-12-02 11:41 "1. A": curves too the carrot way, 11:43 start). A port of the carrot Rust
controlsd centering (ajouatom/openpilot 1792e639 controlsd/src/centering.rs, used in controller.rs 222-240) to modeld:
in laneless driving the model's curvature gets a small, bounded curvature toward the centre of the ego lane
(modelV2.laneLines 1 and 2), and nothing else. The carrot notes on why (its drives, not measured here): the models held
their path about 0.19 m off the lane centre without a lead and 0.32-0.37 m inside firm curves.

* P: the pure-pursuit curvature that moves the model's path point at the lookahead L (2 s of travel, 15..50 m) onto the
  lane centre at L, 2 (centre - path) / L^2. Path and centre bend together in a curve, so only their offset counts.
* I: the car's own offset from the lane centre 5 m ahead (less the bend the car's own curvature puts there), integrated
  (0.02 m/s^2 per m per s, at most 0.08 m/s^2, leaking over 2 s while off), to remove what the model pulls back.

Both in lateral acceleration (curvature x v^2). The sum is capped at 0.15 m/s^2 on a straight road plus 0.15 per m/s^2 of
the road's lateral acceleration (the model's curvature x v^2, counted up to 3 m/s^2). It is smoothed over 0.5 s and may
change by 0.4 m/s^2 per second (carrot: a correction taken as it came shook at 2-3 Hz, felt as a tapping wheel), and it
ramps in over 1 s and out over 0.5 s. It acts only above 30 km/h with both ego lane lines at probability 0.5 or more and
2.6-4.3 m apart, a road gentler than an 80 m radius (50 m with both lines at 0.6 or more), the car within 0.8 m and the
model's path within 0.6 m (0.9 m in a curve) of the lane centre; with both lines at 0.6 or more a curve accepts 1.5 m of
car and 2.0 m of path offset (these curve allowances grow with the road's lateral acceleration up to 1.5 m/s^2). A jump
of more than 0.7 m of the lane centre at the car point between two model frames (the model swapping lanes) holds it off
for 1 s.

KOVA keeps the car inside (kova_lanemode3_1202, janpoo 2026-12-02 12:49 decision 1 A): when the car already is past the
lane centre to the left (the centre line side) or, in a curve (the road's lateral acceleration over 0.5 m/s^2), to its
outside, the correction toward that side is cut to 0 in that same frame (not through the 0.5 s smoothing) and the
integral does not grow toward that side; the correction back toward the centre stays as it is. The car's side is the
car offset 5 m ahead (car_offset, the one the integral uses). carrot pulls on there: the open-loop replay of
kova_lanemode2_1202 counted 576 curve and 6,469 centre line side frames of it.

KOVA conditions on top (LaneCentering): steering active (carControl.latActive; always-on steering without cruise the
same), no driver steering (and 1 s after), no turn signal of the driver (also while a lane change waits), no lane change
in progress or by the automatic lane change, no return after a cancelled lane change (AutoLaneChange.returning) or settle
into the new lane after a crossing (AutoLaneChange.settling, kova_lcsettle_1204), no
navigation turn signal (modelV2.meta.kovaTurnSignal), no turn or lane change desire of the model (carrot: desireState
1-4 summed at 0.2 or more), each of these 2 s after it ends. Without latActive it resets (carrot resets it outside laneless
lateral control).

modeld runs at 20 Hz (DT_MDL) and carrot's controlsd at 100 Hz: every time value here is in seconds as there.
Signs: the modelV2 lateral positions and the openpilot curvature both grow to the right (auto_lane_change.return_curvature),
so a lane centre right of the path gives a curvature to the right, as in carrot.

modeld adds the correction to modelV2.action.desiredCurvature after the model curvature and before the return after a
cancelled lane change (AutoLaneChange.return_curvature), which still overwrites it; the model's own curvature
(prev_action) stays uncorrected. With the setting 0 the correction is exactly 0 and the curvature is not touched.
"""
from dataclasses import dataclass
import math

import numpy as np

from openpilot.common.realtime import DT_CTRL, DT_MDL

LANE_CENTERING_KEY = "steering.lane_centering"
SETTING_OFF = 0
SETTING_ON = 1
SETTING_DEFAULT = SETTING_OFF
SETTING_POLL_FRAMES = int(round(1.0 / DT_MDL))

# carrot centering.rs, in seconds (carrot DT 0.01 s at 100 Hz, here DT_MDL 0.05 s)
DT = DT_MDL
MIN_SPEED = 30. / 3.6
LOOKAHEAD_S = 2.
LOOKAHEAD_MIN = 15.
LOOKAHEAD_MAX = 50.
CAR_POINT = 5.
INTEGRAL_GAIN = 0.02  # m/s^2 of integral per metre of car offset per second
INTEGRAL_MAX = 0.08
INTEGRAL_LEAK_S = 2.
ACCEL_MAX = 0.15
STRENGTH_MAX = 2.
RAMP_IN_S = 1.
RAMP_OUT_S = 0.5
LINE_PROB_MIN = 0.5
WIDTH_MIN = 2.6
WIDTH_MAX = 4.3
CAR_OFFSET_MAX = 0.8
PATH_OFFSET_MAX = 0.6
PATH_OFFSET_MAX_CURVE = 0.9
CURVE_CAP_GAIN = 0.15  # m/s^2 of cap per m/s^2 of the road's lateral acceleration
CURVE_ACCEL_MAX = 3.
CURVE_FULL = 1.5
CURVATURE_MAX = 1. / 80.
CONFIDENT_PROB = 0.6
PATH_OFFSET_MAX_CONFIDENT = 2.0
CAR_OFFSET_MAX_CONFIDENT = 1.5
CURVATURE_MAX_CONFIDENT = 1. / 50.
LANE_JUMP = 0.7
LANE_JUMP_HOLD_S = 1.
ACCEL_TAU_S = 0.5
ACCEL_RATE_MAX = 0.4  # m/s^2 per second

# KOVA: a side of the lane is the outside of a curve above this road lateral acceleration (|model curvature| x v^2)
OUTSIDE_CURVE_ACCEL = 0.5
LEFT = -1.
RIGHT = 1.

# KOVA holds after the condition ends
DRIVER_STEER_HOLD_S = 1.0
LANE_CHANGE_HOLD_S = 2.0
DESIRE_MIN = 0.2  # carrot: model desire 1-4 (turn and lane change) summed

# KOVA cluster LKA icon (CCNC_0x161 LKA_ICON, hudControl.laneCentering) while openpilot steers, CenteringIcon: green after
# both lane lines were seen for more than ICON_HOLD_S, gray after they were not for more than ICON_HOLD_S (kova_lkaicona_1203,
# janpoo 12/03 10:35 plan A; from kova_lanemode2_1202 it showed this correction acting, so always gray with the setting off)
ICON_HOLD_S = 1.0


class State:
  """modelV2.meta.kovaLaneCentering (log.KovaLaneCentering)."""
  off = 0      # setting off
  idle = 1     # nothing added: a condition is not met
  active = 2   # the correction acts (also while ramping in)
  fading = 3   # a condition ended, the correction ramps out


STATE_NAMES = {State.off: "off", State.idle: "idle", State.active: "active", State.fading: "fading"}


def read_setting(params) -> int:
  """Runtime reader: never raises, a missing or broken store means SETTING_DEFAULT."""
  try:
    from openpilot.kovapilot.config.kova_params import KovaParamsStore, ParamsKovaParamsBackend
    value = KovaParamsStore(ParamsKovaParamsBackend(params)).values()[LANE_CENTERING_KEY]
    return value if type(value) is int and value in (SETTING_OFF, SETTING_ON) else SETTING_DEFAULT
  except Exception:
    return SETTING_DEFAULT


@dataclass
class Sample:
  """What one model frame needs (carrot Sample)."""
  strength: float  # setting / 100 % (carrot LanelessCentering x 0.01); 0 switches it off
  allowed: bool  # nothing else owns the path
  speed: float
  model_curvature: float
  lane_x: np.ndarray  # ego lane lines (laneLines[1] left, [2] right): shared x, each y
  left_y: np.ndarray
  right_y: np.ndarray
  left_prob: float
  right_prob: float
  path_x: np.ndarray  # modelV2.position
  path_y: np.ndarray


def at(xs, ys, x: float) -> float | None:
  """Linear interpolation of y at x along increasing xs; None outside the data (carrot at())."""
  if len(xs) < 2 or len(xs) != len(ys) or not math.isfinite(x):
    return None
  if x < xs[0] or x > xs[-1]:
    return None
  if not np.all(np.diff(xs) > 0.):  # KOVA: a grid that does not increase gives no point
    return None
  value = float(np.interp(x, xs, ys))
  return value if math.isfinite(value) else None


def lookahead(speed: float) -> float:
  return float(np.clip(speed * LOOKAHEAD_S, LOOKAHEAD_MIN, LOOKAHEAD_MAX))


def curve_accel(sample: Sample) -> float:
  """The road's lateral acceleration as the model drives it, capped for the allowances."""
  return min(abs(sample.model_curvature * sample.speed ** 2), CURVE_ACCEL_MAX)


def centre(sample: Sample, x: float) -> tuple[float, float] | None:
  """The lane centre and width at x."""
  left = at(sample.lane_x, sample.left_y, x)
  right = at(sample.lane_x, sample.right_y, x)
  if left is None or right is None:
    return None
  return (left + right) / 2., right - left


def car_offset(sample: Sample) -> float | None:
  """The centre 5 m ahead less the bend the car's own curvature puts there (k 5^2 / 2)."""
  c = centre(sample, CAR_POINT)
  if c is None:
    return None
  return c[0] - sample.model_curvature * CAR_POINT * CAR_POINT / 2.


def offsets(sample: Sample) -> tuple[float, float] | None:
  """The car's offset from the lane centre and the path's offset from it at the lookahead (both + when the centre is to
  the right), or None when the geometry or the conditions do not allow centring."""
  sure = sample.left_prob >= CONFIDENT_PROB and sample.right_prob >= CONFIDENT_PROB
  curvature_max = CURVATURE_MAX_CONFIDENT if sure else CURVATURE_MAX
  if (not sample.allowed or sample.speed < MIN_SPEED or abs(sample.model_curvature) > curvature_max or
      sample.left_prob < LINE_PROB_MIN or sample.right_prob < LINE_PROB_MIN):
    return None
  near = centre(sample, CAR_POINT)
  car = car_offset(sample)
  look = lookahead(sample.speed)
  far = centre(sample, look)
  point = at(sample.path_x, sample.path_y, look)
  if near is None or car is None or far is None or point is None:
    return None
  width = near[1]
  path = far[0] - point
  curve = min(curve_accel(sample) / CURVE_FULL, 1.)
  if sure:
    path_max = PATH_OFFSET_MAX + (PATH_OFFSET_MAX_CONFIDENT - PATH_OFFSET_MAX) * curve
    car_max = CAR_OFFSET_MAX + (CAR_OFFSET_MAX_CONFIDENT - CAR_OFFSET_MAX) * curve
  else:
    path_max = PATH_OFFSET_MAX + (PATH_OFFSET_MAX_CURVE - PATH_OFFSET_MAX) * curve
    car_max = CAR_OFFSET_MAX
  if WIDTH_MIN <= width <= WIDTH_MAX and abs(car) <= car_max and abs(path) <= path_max:
    return car, path
  return None


def outer_sides(sample: Sample, car: float | None) -> tuple[float, ...]:
  """KOVA: the sides (LEFT -1, RIGHT +1) the car already is past the lane centre on, toward which nothing may pull: the
  left (centre line side) when the car is left of the centre, the outside of a curve (road lateral acceleration over
  OUTSIDE_CURVE_ACCEL) when the car is on that side of the centre. car: car_offset() (+ when the centre is to the right of
  the car); None (no lane lines at the car) gives none."""
  if car is None or not math.isfinite(car):
    return ()
  position = -car  # the car from the lane centre, + right
  sides = []
  if position < 0.:
    sides.append(LEFT)
  if abs(sample.model_curvature * sample.speed ** 2) > OUTSIDE_CURVE_ACCEL:
    outside = -math.copysign(1., sample.model_curvature)
    if position * outside > 0. and outside not in sides:
      sides.append(outside)
  return tuple(sides)


class Centering:
  """carrot Centering: blend, integral, the lane centre last frame (lane swap), the hold after a swap and the lateral
  acceleration added (m/s^2, + right). KOVA: cut (the correction toward an outer side cut to 0 this frame) and
  integral_held (the integral kept from growing toward one)."""

  def __init__(self, dt: float = DT):
    self.dt = dt
    self.blend = 0.
    self.integral = 0.
    self.last_car: float | None = None
    self.hold = 0.
    self.accel = 0.
    self.acting = False  # the conditions held this frame (offsets found, no hold)
    self.cut = False
    self.integral_held = False

  def update(self, sample: Sample) -> float:
    """The curvature to add to the model's this frame."""
    dt = self.dt
    car = car_offset(sample)
    if car is not None and self.last_car is not None and abs(car - self.last_car) > LANE_JUMP:
      self.hold = LANE_JUMP_HOLD_S
    self.last_car = car
    sides = outer_sides(sample, car)
    self.cut = False
    self.integral_held = False
    held = self.hold > 0.
    self.hold = max(self.hold - dt, 0.)
    found = offsets(sample) if sample.strength > 0. and not held else None
    self.acting = found is not None
    if found is not None:
      car, path = found
      self.blend = min(self.blend + dt / RAMP_IN_S, 1.)
      scale = min(sample.strength, STRENGTH_MAX)
      limit = INTEGRAL_MAX * scale
      integral = float(np.clip(self.integral + INTEGRAL_GAIN * scale * car * dt, -limit, limit))
      if any((integral - self.integral) * side > 0. for side in sides):  # KOVA: no wind-up toward an outer side
        integral = self.integral
        self.integral_held = True
      self.integral = integral
      look = lookahead(sample.speed)
      pursuit = 2. * path * sample.speed ** 2 / look ** 2
      cap = (ACCEL_MAX + CURVE_CAP_GAIN * curve_accel(sample)) * scale
      target = float(np.clip(scale * pursuit + self.integral, -cap, cap))
      filtered = self.accel + (target - self.accel) * dt / ACCEL_TAU_S
      step = ACCEL_RATE_MAX * scale * dt
      self.accel += float(np.clip(filtered - self.accel, -step, step))
    else:
      self.blend = max(self.blend - dt / RAMP_OUT_S, 0.)
      if self.blend < 1e-9:  # KOVA: 1.0 less ten 0.1 steps is 1.4e-16, not 0 (ramp out in 0.5 s = 10 frames)
        self.blend = 0.
      self.integral *= math.exp(-dt / INTEGRAL_LEAK_S)
      if sample.strength <= 0.:
        self.integral = 0.
    if self.blend > 0. and any(self.accel * side > 0. for side in sides):  # KOVA: nothing further out, at once (not through the smoothing)
      self.accel = 0.
      self.cut = True
    if self.blend == 0.:
      self.accel = 0.
      return 0.
    return self.blend * self.accel / max(sample.speed, MIN_SPEED) ** 2


@dataclass
class Inputs:
  """One model frame of the KOVA conditions and the model geometry (LaneCentering.step)."""
  lat_active: bool
  v_ego: float
  steering_pressed: bool
  driver_blinker: bool  # the driver's turn signal (the lamp openpilot lights taken out)
  lane_change: bool  # DesireHelper lane change state not off (waiting, starting, finishing)
  auto_lane_change: bool  # AutoLaneChange lane change in progress
  returning: bool  # AutoLaneChange.returning
  nav_turn_signal: bool  # modelV2.meta.kovaTurnSignal not none
  desire: float  # modelV2.meta.desireState 1-4 summed
  model_curvature: float
  lane_x: np.ndarray
  left_y: np.ndarray
  right_y: np.ndarray
  left_prob: float
  right_prob: float
  path_x: np.ndarray
  path_y: np.ndarray


def _arr(values) -> np.ndarray:
  return np.asarray(list(values), dtype=float)


class LaneCentering:
  """modeld: update_modeld() once per model frame after DesireHelper.update() and NavBlinker.update(), before
  AutoLaneChange.return_curvature(). Returns the curvature to add (exactly 0.0 when off)."""

  def __init__(self, params=None, setting: int | None = None, dt: float = DT_MDL):
    self.params = params
    self.fixed = setting
    self.setting = setting if setting is not None else (read_setting(params) if params is not None else SETTING_DEFAULT)
    self.poll_frame = 0
    self.dt = dt
    self.centering = Centering(dt)
    self.steer_hold_frames = int(round(DRIVER_STEER_HOLD_S / dt))
    self.change_hold_frames = int(round(LANE_CHANGE_HOLD_S / dt))
    self.steer_hold = 0  # frames left after the driver steered
    self.change_hold = 0  # frames left after a turn signal, a lane change, a return, a navigation turn signal or a desire
    self.state = State.off if self.setting != SETTING_ON else State.idle
    self.accel = 0.  # lateral acceleration added this frame (m/s^2, + right)
    self.reason = ""

  def poll_setting(self) -> None:
    if self.fixed is not None or self.params is None:
      return
    self.poll_frame += 1
    if self.poll_frame >= SETTING_POLL_FRAMES:
      self.poll_frame = 0
      self.setting = read_setting(self.params)

  def block_reason(self, i: Inputs) -> str:
    """The KOVA condition that blocks the correction this frame ('' none), with the holds after it."""
    # the holds count the frames after the condition: DRIVER_STEER_HOLD_S = 20 frames blocked after the last pressed one
    steer_held = False
    if i.steering_pressed:
      self.steer_hold = self.steer_hold_frames
    elif self.steer_hold > 0:
      self.steer_hold -= 1
      steer_held = True
    change = (i.driver_blinker or i.lane_change or i.auto_lane_change or i.returning or i.nav_turn_signal or
              i.desire >= DESIRE_MIN)
    change_held = False
    if change:
      self.change_hold = self.change_hold_frames
    elif self.change_hold > 0:
      self.change_hold -= 1
      change_held = True
    if self.setting != SETTING_ON:
      return "off"
    if not i.lat_active:
      return "lat"
    if i.returning:
      return "returning"
    if i.lane_change or i.auto_lane_change:
      return "lane_change"
    if i.driver_blinker:
      return "blinker"
    if i.nav_turn_signal:
      return "nav_turn_signal"
    if i.desire >= DESIRE_MIN:
      return "desire"
    if change_held:
      return "lane_change_hold"
    if i.steering_pressed:
      return "steering"
    if steer_held:
      return "steering_hold"
    return ""

  def step(self, i: Inputs) -> float:
    self.reason = self.block_reason(i)
    if self.setting != SETTING_ON or not i.lat_active:
      # carrot resets the centring outside laneless lateral control; the setting off zeroes it at once too
      self.centering = Centering(self.dt)
      self.accel = 0.
      self.state = State.off if self.setting != SETTING_ON else State.idle
      return 0.
    sample = Sample(strength=1.0, allowed=self.reason == "", speed=i.v_ego, model_curvature=i.model_curvature,
                    lane_x=i.lane_x, left_y=i.left_y, right_y=i.right_y, left_prob=i.left_prob, right_prob=i.right_prob,
                    path_x=i.path_x, path_y=i.path_y)
    correction = self.centering.update(sample)
    if not math.isfinite(correction):
      self.centering = Centering(self.dt)
      correction = 0.
    self.accel = correction * max(i.v_ego, MIN_SPEED) ** 2
    if self.centering.acting and self.centering.blend > 0.:
      self.state = State.active
    elif self.centering.blend > 0.:
      self.state = State.fading
    else:
      self.state = State.idle
    return float(correction)

  def update_modeld(self, sm, model, CS, lane_change_state, alc, v_ego: float) -> float:
    """model: this frame's modelV2 builder (action, laneLines, position, meta filled); CS: carState with the lamp openpilot
    lights taken out (NavBlinker.driver_blinkers); alc: AutoLaneChange after DesireHelper.update()."""
    self.poll_setting()
    if self.setting != SETTING_ON:
      return self.step_off()
    from openpilot.cereal import log
    meta = model.meta
    lines = model.laneLines
    probs = list(model.laneLineProbs)
    desire_state = list(meta.desireState)
    if len(lines) < 3 or len(probs) < 3:
      return self.step_off(lat_active=bool(sm["carControl"].latActive))
    i = Inputs(
      lat_active=bool(sm["carControl"].latActive),
      v_ego=float(v_ego),
      steering_pressed=bool(CS.steeringPressed),
      driver_blinker=bool(CS.leftBlinker or CS.rightBlinker),
      lane_change=lane_change_state != log.LaneChangeState.off,
      auto_lane_change=getattr(alc, "active_dir", log.LaneChangeDirection.none) != log.LaneChangeDirection.none,
      # kova_lcsettle_1204: the new-lane settle after a crossing steers the car like a return; it waits the same way
      returning=bool(getattr(alc, "returning", False) or getattr(alc, "settling", False)),
      nav_turn_signal=meta.kovaTurnSignal != log.KovaTurnSignal.none,
      desire=float(sum(desire_state[1:5])) if len(desire_state) >= 5 else 0.,
      model_curvature=float(model.action.desiredCurvature),
      lane_x=_arr(lines[1].x), left_y=_arr(lines[1].y), right_y=_arr(lines[2].y),
      left_prob=float(probs[1]), right_prob=float(probs[2]),
      path_x=_arr(model.position.x), path_y=_arr(model.position.y),
    )
    return self.step(i)

  def step_off(self, lat_active: bool = False) -> float:
    self.centering = Centering(self.dt)
    self.accel = 0.
    self.reason = "off" if self.setting != SETTING_ON else ("lat" if not lat_active else "no_lines")
    self.state = State.off if self.setting != SETTING_ON else State.idle
    return 0.

  def publish(self, meta) -> None:
    """modelV2.meta.kovaLaneCentering / kovaLaneCenteringAccel."""
    meta.kovaLaneCentering = STATE_NAMES[self.state]
    meta.kovaLaneCenteringAccel = float(self.accel)


def corrected_curvature(model_curvature: float, correction: float) -> float:
  """modelV2.action.desiredCurvature with the correction; the model curvature itself (untouched) with none."""
  if correction == 0.:
    return model_curvature
  return float(model_curvature + correction)


class CenteringIcon:
  """controlsd: hudControl.laneCentering for the cluster LKA icon while openpilot steers, "steering with the lane lines
  seen" (kova_lkaicona_1203, janpoo 12/03 10:35 plan A). Green after lines_seen (kovapilot/hud/lane_display.py
  lka_icon_lines_seen: both lane lines next to the car above 0.5) held for more than ICON_HOLD_S, gray after it was off
  for more than ICON_HOLD_S (a shorter change keeps the colour); gray from the start of steering, off at once without
  steering. It reads neither steering.lane_centering nor this correction: the same with the setting on or off. The name
  stays with the hudControl field (opendbc reads laneCentering)."""

  def __init__(self, dt: float = DT_CTRL):
    self.frames = int(round(ICON_HOLD_S / dt))
    self.green = False
    self.count = 0

  def update(self, steering: bool, lines_seen: bool) -> bool:
    if not steering:
      self.green, self.count = False, 0
      return False
    if lines_seen != self.green:
      self.count += 1
      if self.count > self.frames:
        self.green, self.count = lines_seen, 0
    else:
      self.count = 0
    return self.green
