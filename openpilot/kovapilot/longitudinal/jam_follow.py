"""KOVA kova_id4jam_1224 (geniu 2026-12-24 '막히는 구간에서는 앞차를 7~8m 간격으로 잘 따라가게 해줘'): following the lead through a traffic jam on
a car whose plan is comma 1.0's (stock_plan.jam_follow, VW MEB). Log 000001d4 (12/24 17:32-17:41): 16 accelerator presses in nine
minutes. Under 12 km/h, the lead no slower and more than 8 m ahead, the driving model kept asking for -0.1 to -0.4 m/s^2 until the
car stood; at 16:23:56 and 16:29:06 it let go of its stop at a green light but asked for about 0, and the car crawled at 1 km/h.

Three parts, all of them off outside a jam (the plan is comma 1.0's to the byte then):
- the gap: the lead MPC's following time goes down to JAM_T_FOLLOW, so it follows at 6 m + 0.6 s x v = 6.8 m at 5 km/h, 7.7 m at
  10 km/h, 8.5 m at 15 km/h; from FULL_SPEED to END_SPEED it goes back to the driving personality's.
- the model: while the lead is at that gap or further and not being closed in on, a mild slowing down of the model is lifted to what
  the lead MPC wants (at most LIFT_ACCEL_MAX). The model stays as it is when it brakes harder (MODEL_BP), when it plans to stop
  (its 10 s path under PATH_M / PATH_END_M), when the lead brakes, is close or closed in on, is not a radar lead straight ahead, or a
  nearer one came in. The lead MPC, the cruise and the speed caps stay in the minimum as they are. A standing car whose model says
  stop is not touched here: that is following the lead off (launch_profile.MEB_LEAD_GO_RULE).
- the hand over: once following the lead off ends, the model candidate comes down at HANDOVER_JERK at most, for HANDOVER_NS, unless it
  brakes harder than HANDOVER_ACCEL_MIN (17:34:15: -0.26 to -0.84 m/s^2 in one frame).
KOVA: 정체에서 앞차 따라가기(MEB만). 목표 간격 6 m + 0.6초(시속 5·10·15 km 에서 6.8·7.7·8.5 m), 시속 15~25 km 사이에서 원래 간격으로.
앞차가 그 간격 밖에 있고 다가가지 않으면 모델의 약한 감속만 앞차 MPC 값까지 올림 — 모델이 세게 줄이거나 서려고 하면(10초 길이 짧음), 앞차가
제동·가까움·다가감·레이더 앞차 아님·더 가까운 차가 끼어들면 모델 그대로. 앞차 MPC·크루즈·상한은 늘 최소값에 그대로. 출발이 끝날 때는 천천히 넘김."""
from math import isfinite

import numpy as np

FULL_SPEED = 4.2   # m/s (15 km/h): the jam following in full up to here
END_SPEED = 7.0    # m/s (25 km/h): none from here
JAM_T_FOLLOW = 0.6  # s, the following time of the lead MPC in a jam (its stop distance of 6 m stays)
STOP_DISTANCE_M = 6.0  # long_mpc.STOP_DISTANCE
MAX_DISTANCE_M = 40.0
MAX_LATERAL_M = 1.5
MIN_MODEL_PROB = 0.5
# the shares below multiply: 0 leaves the plan as it is, 1 is the jam following in full
CLOSING_BP = (0.5, 1.2)      # m/s faster than the lead: 1 -> 0
LEAD_ACCEL_BP = (-1.2, -0.6)  # m/s^2 of the lead: 0 -> 1
MODEL_BP = (-1.0, -0.6)      # m/s^2 the model asks for: 0 -> 1 (the lift only, at once)
GAP_BP = (-1.0, 0.0)         # m beyond the jam gap, one second ahead: 0 -> 1 (the lift only)
PATH_M = 6.0                 # m the model plans in 10 s to start lifting (as MEB_LEAD_GO_RULE)
PATH_END_M = 3.0             # and to go on
SAME_LEAD_M = 1.0            # a new radar number more than this nearer is another car: the lift starts over
LIFT_ACCEL_MAX = 1.0         # m/s^2
RISE_PER_S, FALL_PER_S = 2.0, 4.0           # the lift's share
T_DOWN_PER_S, T_UP_PER_S = 0.7, 1.5         # the following time's share
HANDOVER_NS = 500_000_000
HANDOVER_JERK = 2.5          # m/s^3
HANDOVER_ACCEL_MIN = -1.2    # m/s^2


def jam_gap(v_ego: float) -> float:
  return STOP_DISTANCE_M + JAM_T_FOLLOW * max(v_ego, 0.0)


def _slew(now: float, target: float, up: float, down: float) -> float:
  return float(np.clip(target, now - down, now + up))


class JamFollow:
  def __init__(self, dt: float):
    self.dt = dt
    self.reset()

  def reset(self) -> None:
    self.gap_share = 0.0   # of the shorter following time
    self.lift_share = 0.0  # of the model's lift, without the model's own part
    self.track: tuple[int, float] | None = None
    self.path_goes = False
    self.following_before = False
    self.handover_since: int | None = None

  def _lead_ok(self, lead) -> bool:
    return bool(lead.present and lead.radar and lead.radarTrackId >= 0 and lead.modelProb >= MIN_MODEL_PROB and
                all(isfinite(x) for x in (lead.dRel, lead.yRel, lead.vLead, lead.aLeadK)) and
                0.0 < lead.dRel <= MAX_DISTANCE_M and abs(lead.yRel) <= MAX_LATERAL_M)

  def update(self, lead, v_ego: float, path_m: float, enabled: bool) -> None:
    """Once a frame before the lead MPC: lead = radarState.leadOne, path_m = how far the model plans to go in its 10 s."""
    if not enabled or not isfinite(v_ego):
      self.reset()
      return
    self.path_goes = isfinite(path_m) and path_m > (PATH_END_M if self.path_goes else PATH_M)
    if self._lead_ok(lead):
      if self.track is not None and lead.radarTrackId != self.track[0] and lead.dRel < self.track[1] - SAME_LEAD_M:
        self.lift_share = 0.0  # another car came in between
      self.track = (lead.radarTrackId, lead.dRel)
      share = float(np.interp(v_ego, (FULL_SPEED, END_SPEED), (1.0, 0.0)) * np.interp(v_ego - lead.vLead, CLOSING_BP, (1.0, 0.0)) *
                    np.interp(lead.aLeadK, LEAD_ACCEL_BP, (0.0, 1.0)))
      ahead = lead.dRel + max(lead.vLead - v_ego, 0.0) - jam_gap(v_ego)
      lift = share * float(np.interp(ahead, GAP_BP, (0.0, 1.0))) if self.path_goes else 0.0
    else:
      self.track = None
      share = lift = 0.0
    self.gap_share = _slew(self.gap_share, share, T_DOWN_PER_S * self.dt, T_UP_PER_S * self.dt)
    self.lift_share = _slew(self.lift_share, lift, RISE_PER_S * self.dt, FALL_PER_S * self.dt)

  def t_follow(self, t_personality: float) -> float | None:
    """The lead MPC's following time of this frame; None: the personality's as it is."""
    if self.gap_share <= 0.0:
      return None
    return t_personality + self.gap_share * (min(JAM_T_FOLLOW, t_personality) - t_personality)

  def lift(self, model_accel: float, model_should_stop: bool, mpc_accel: float, standstill: bool) -> tuple[float, bool]:
    """The model candidate of this frame (accel, stop)."""
    if standstill and model_should_stop:
      return model_accel, model_should_stop
    share = self.lift_share * float(np.interp(model_accel, MODEL_BP, (0.0, 1.0)))
    wanted = min(mpc_accel, LIFT_ACCEL_MAX)
    if share <= 0.0 or wanted <= model_accel:
      return model_accel, model_should_stop
    accel = model_accel + share * (wanted - model_accel)
    return accel, model_should_stop and (share < 0.5 or accel < 0.0)

  def hand_over(self, accel: float, others_accel: float, previous_accel: float, following: bool, now_ns: int) -> float:
    """The target after the launch state: following = the lead is being followed off in this frame."""
    if following:
      self.handover_since = None
    elif self.following_before:
      self.handover_since = now_ns
    self.following_before = following
    if self.handover_since is None:
      return accel
    floor = previous_accel - HANDOVER_JERK * self.dt
    if now_ns - self.handover_since >= HANDOVER_NS or accel >= floor or accel < HANDOVER_ACCEL_MIN:
      self.handover_since = None
      return accel
    return min(floor, others_accel)  # never over the lead MPC, the cruise or a speed cap
