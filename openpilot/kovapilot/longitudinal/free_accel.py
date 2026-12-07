"""Free road raise (janpoo 2026-12-02 10:34, 11:12, 11:17, 12:37): climb to the set speed when nothing ahead slows the car.

The planner takes the smallest of the lead MPC, the cruise, the driving model (e2e) and the speed caps
(longitudinal_planner.py). The model does not know the set speed, so with no lead and the model only holding its
speed (about 0 m/s^2) the car stayed 7 to 16 km/h under the set speed (drives 7c8, 7ca, 7cb: 13 stretches).

Here the model candidate alone is lifted to the raise acceleration of the driving personality, never past what is
left to the set speed; the cruise candidate stays in the minimum, so the car never goes over the set speed. It is one
state (off / waiting / raising) over one set of hold reasons; any reason keeps the model value as before at once:
  model     the model asks for more than 0.3 m/s^2 of braking, or to stop;
  plan      the model speed plan drops more than 3 km/h within the next 6 s;
  lead      a lead car (radarState leadOne or leadTwo);
  cap       a curve slowdown, a speed cap (camera, road limit, bump, navigation turn, lane change) or a lane change; not
            the recovery ramp back to the set speed after a road limit, speed camera or bump (kova_limitsync2_1203,
            janpoo 12/03 23:45), which stays in the planner minimum as the upper limit;
  turn      the next navigation turn is within 12 s at the current speed;
  slow      under 3 m/s or standing (the launch profile drives the start).
With navigation guidance (guidance_known) and no reason for more than 3 s the raise starts at the cruise jerk limit of
0.6 m/s^3. Without guidance (janpoo 12:37, answer 1: the raise must not feel like a sudden push) the turn reason cannot
see the junctions ahead, so the raise waits 5 s, climbs at half the acceleration (levels 1-4 0.5 / 0.35 / 0.275 / 0.225
m/s^2 since kova_accelup_1207, before 0.4 / 0.25 / 0.15 / 0.15), grows from
the model value over 2 s at least and never faster than 0.15 m/s^3, and fades out over the last 5 km/h to the set
speed. The hold reasons still stop it at once in both cases.
The guidance is held (janpoo 12:51 plan kova_cruisefix3_1202): a guidance that goes missing counts as gone only after
more than NAV_LOST_HOLD_S (one late kovaNavigation frame leaves the raise as it is), and when the held guidance changes
while raising (gone after the hold, or back) the raise acceleration moves to the new one at NAV_SWITCH_RATE at most,
never past what is left to the set speed. The hold reasons are not held: they stop the raise at once as before.
The cruise states (engage, standby, SET) are not touched: this only changes one acceleration candidate.
"""
from enum import IntEnum
from math import isfinite

from openpilot.cereal import log
from openpilot.kovapilot.longitudinal.curve_slowdown import MIN_MOVING_SPEED_MPS
from openpilot.kovapilot.longitudinal.nav_turn import GUIDANCE_TIMEOUT_NS, turn_points
from openpilot.kovapilot.longitudinal.shadow import MAX_INPUT_AGE_NS

Personality = log.LongitudinalPersonality
# m/s^2 by driving personality, levels 1-4 (kova_accelup_1207, janpoo 2026-12-07 11:58:11 'raise the acceleration of every
# driving personality a little; even level 4 is too slow to reach the target speed', answer 1 A): 1.0 / 0.7 / 0.55 / 0.45
# (before 0.8 / 0.5 / 0.3 / 0.3, janpoo 2026-12-02 11:12 A); unknown: standard
# KOVA: 빈 길 올림(내비 안내 있음) 1~4칸 1.0 / 0.7 / 0.55 / 0.45 m/s²(12/07 kova_accelup_1207, 전 0.8 / 0.5 / 0.3 / 0.3), 안내 없으면 그 절반.
RAISE_ACCEL = {Personality.aggressive: 1.0, Personality.standard: 0.7, Personality.relaxed: 0.55, Personality.moreRelaxed: 0.45}
RAISE_ACCEL_DEFAULT = 0.7
RAISE_JERK = 0.6  # m/s^3, the lowest cruise jerk (longitudinal_planner.J_CRUISE_VALS)
SETTLE_TIME_S = 2.0  # what is left to the set speed is removed in this time at most, so the raise fades out on the set speed
MODEL_DECEL_MIN = -0.3  # m/s^2
PLAN_TIME_S = 6.0
PLAN_DROP_MPS = 3.0 / 3.6
WAIT_S = 3.0
TURN_TIME_S = 12.0  # janpoo 11:17 A: 40 km/h about 130 m, 80 km/h about 270 m
# Without navigation guidance (janpoo 12:37, plan kova_cruiseplan2_1202 answer 1 and replay (c)): half the acceleration
# (kova_accelup_1207: half of RAISE_ACCEL above, 0.5 / 0.35 / 0.275 / 0.225; before 0.4 / 0.25 / 0.15 / 0.15)
NO_NAV_RAISE_ACCEL = {Personality.aggressive: 0.5, Personality.standard: 0.35, Personality.relaxed: 0.275,
                      Personality.moreRelaxed: 0.225}
NO_NAV_RAISE_ACCEL_DEFAULT = 0.35
NO_NAV_WAIT_S = 5.0
NO_NAV_JERK = 0.15  # m/s^3 at most while the raise grows
NO_NAV_RAMP_S = 2.0  # the raise acceleration is reached in this time at least
NO_NAV_FADE_MPS = 5.0 / 3.6  # within 5 km/h of the set speed the raise fades out linearly
NAV_LOST_HOLD_S = 1.0  # a missing guidance counts as gone only after more than this
NAV_SWITCH_RATE = 0.15  # m/s^2 per second: the raise acceleration moves at most this when the held guidance changes


def raise_accel(personality) -> float:
  # the selfdriveState field reads as a capnp enum: compare, do not hash
  return next((accel for level, accel in RAISE_ACCEL.items() if personality == level), RAISE_ACCEL_DEFAULT)


def no_nav_raise_accel(personality) -> float:
  return next((accel for level, accel in NO_NAV_RAISE_ACCEL.items() if personality == level), NO_NAV_RAISE_ACCEL_DEFAULT)


class RaiseState(IntEnum):
  off = 0
  waiting = 1
  raising = 2


def model_plan_drop(model) -> float | None:
  """How much the model speed plan falls under its current speed within PLAN_TIME_S, m/s; None without a plan."""
  try:
    speeds = list(model.velocity.x)
    times = list(model.velocity.t) or list(model.position.t)
  except AttributeError:
    return None
  if not speeds or len(times) < len(speeds) or not all(map(isfinite, speeds)):
    return None
  ahead = [v for t, v in zip(times, speeds, strict=False) if t <= PLAN_TIME_S]
  return speeds[0] - min(ahead) if ahead else None


def hold_reasons(*, a_e2e: float, should_stop_e2e: bool, model, radar_state, capped: bool, turn_ahead_m: float | None,
                 v_ego: float, standstill: bool) -> tuple[str, ...]:
  """The reasons to keep the model value (an empty tuple: the car may climb to the set speed)."""
  reasons = []
  if should_stop_e2e or not isfinite(a_e2e) or a_e2e < MODEL_DECEL_MIN:
    reasons.append("model")
  drop = model_plan_drop(model)
  if drop is None or drop > PLAN_DROP_MPS:
    reasons.append("plan")
  if radar_state.leadOne.present or radar_state.leadTwo.present:
    reasons.append("lead")
  if capped:
    reasons.append("cap")
  if turn_ahead_m is not None and turn_ahead_m <= max(v_ego, 0.0) * TURN_TIME_S:
    reasons.append("turn")
  if standstill or not isfinite(v_ego) or v_ego < MIN_MOVING_SPEED_MPS:
    reasons.append("slow")
  return tuple(reasons)


def guidance_known(navigation) -> bool:
  """The navigation guidance the turn reason relies on: the WebSocket v2 app linked, guiding, on the route, with a
  current guide point (navcamd drops it 4 s after the last guidance_current, kova_navi_v2.ITEM_TIMEOUT_NS).
  Not guiding, no app (or only the legacy UDP app), no guide point, off route, no message: no guidance."""
  try:
    return (str(navigation.source) == "kovaNaviV2" and bool(navigation.guidanceActive) and not navigation.offRoute and
            bool(navigation.current.valid))
  except AttributeError:
    return False


class FreeRoadRaise:
  def __init__(self, dt: float):
    self.dt = dt
    # the held guidance (not cleared by reset: it follows the navigation, not the raise)
    self.nav_known = False
    self.nav_lost_frames = 0
    self.reset()

  def reset(self) -> None:
    self.state = RaiseState.off
    self.wait_s = 0.0
    self.a_raise: float | None = None
    self.reasons: tuple[str, ...] = ("off",)
    self.raise_nav: bool | None = None  # the held guidance of the last raising frame
    self.cap: float | None = None  # the raise acceleration target of the last raising frame
    self.switching = False  # moving the target to the other guidance at NAV_SWITCH_RATE

  def hold_nav(self, nav_known: bool) -> bool:
    """Guidance back counts at once; guidance missing counts as gone after more than NAV_LOST_HOLD_S."""
    if nav_known:
      self.nav_known, self.nav_lost_frames = True, 0
    elif self.nav_known:
      self.nav_lost_frames += 1
      if self.nav_lost_frames * self.dt > NAV_LOST_HOLD_S + 1e-9:
        self.nav_known, self.nav_lost_frames = False, 0
    return self.nav_known

  def update(self, *, enabled: bool, reasons: tuple[str, ...], a_e2e: float, v_ego: float, v_cruise: float,
             personality, nav_known: bool = False) -> float:
    """The model candidate: a_e2e, or lifted towards the set speed while raising."""
    nav_known = self.hold_nav(nav_known)
    if not enabled or reasons:
      self.reset()
      self.reasons = reasons if enabled else ("off",)
      return a_e2e
    self.reasons = ()
    if self.state == RaiseState.off:
      self.state, self.wait_s = RaiseState.waiting, 0.0
    elif self.state == RaiseState.waiting:
      self.wait_s += self.dt
      if self.wait_s > (WAIT_S if nav_known else NO_NAV_WAIT_S):
        self.state = RaiseState.raising
    if self.state != RaiseState.raising:
      return a_e2e
    left = v_cruise - v_ego if isfinite(v_cruise) and isfinite(v_ego) else 0.0
    accel = no_nav_raise_accel(personality)
    if nav_known:
      target = min(raise_accel(personality), left / SETTLE_TIME_S)
      step = RAISE_JERK * self.dt
    else:
      target = min(accel, accel * left / NO_NAV_FADE_MPS, left / SETTLE_TIME_S)
      step = min(NO_NAV_JERK, accel / NO_NAV_RAMP_S) * self.dt
    if self.a_raise is not None and self.cap is not None and self.raise_nav is not None and nav_known != self.raise_nav:
      self.switching = True
    self.raise_nav = nav_known
    reached = True
    if self.switching:
      # the held guidance changed while raising: no step in the raise acceleration (both ways), still settling on the set
      # speed at once; done once the raise is on the new target
      moved = min(max(target, self.cap - NAV_SWITCH_RATE * self.dt), self.cap + NAV_SWITCH_RATE * self.dt)
      reached = moved == target
      target = min(moved, left / SETTLE_TIME_S)
      step = min(step, NAV_SWITCH_RATE * self.dt)
    if target <= 0.0:
      self.a_raise = None  # on or over the set speed: the model value as before
      self.cap, self.switching = None, False
      return a_e2e
    self.cap = target
    prev = self.a_raise if self.a_raise is not None else a_e2e
    self.a_raise = min(target, prev + step)
    if self.switching and reached and self.a_raise >= target:
      self.switching = False
    return max(a_e2e, self.a_raise)


class TurnAhead:
  """Distance to the next navigation turn (nav_turn.turn_points: turns, U-turns, roundabouts) from kovaNavigation,
  counted down with the wheel distance between guidance messages (navcamd publishes every 200 ms)."""
  def __init__(self):
    self.invalidate()

  def invalidate(self) -> None:
    self.navigation = None
    self.received_ns: int | None = None
    self.odo_m = 0.0
    self.anchor_odo_m = 0.0
    self.last_ns: int | None = None

  def receive(self, navigation, received_ns: int) -> None:
    self.navigation, self.received_ns = navigation, received_ns
    self.anchor_odo_m = self.odo_m

  def fresh(self, now_ns: int) -> bool:
    return self.received_ns is not None and 0 <= now_ns - self.received_ns <= GUIDANCE_TIMEOUT_NS

  def known(self, now_ns: int) -> bool:
    """Navigation guidance within 1 s (guidance_known); a missing or older kovaNavigation is no guidance."""
    return self.navigation is not None and self.fresh(now_ns) and guidance_known(self.navigation)

  def distance(self, now_ns: int, v_ego: float) -> float | None:
    if self.last_ns is not None and 0 < now_ns - self.last_ns <= MAX_INPUT_AGE_NS and isfinite(v_ego) and v_ego > 0:
      self.odo_m += v_ego * (now_ns - self.last_ns) / 1e9
    self.last_ns = now_ns
    points = turn_points(self.navigation) if self.fresh(now_ns) else None
    if not points:
      return None
    travelled = self.odo_m - self.anchor_odo_m
    return max(0.0, min(distance for distance, _ in points) - travelled)
