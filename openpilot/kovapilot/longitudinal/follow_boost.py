"""KOVA kova_drive10_1216 (janpoo 12/16 20:03:52 '선행 차량 추종시 … 1 2 3 4 단계 모두 좀 추종 가속을 조금 올릴 필요'): a little more
acceleration while following a lead that pulls away.

In 1.0 the planner takes the smallest of the lead MPC, the cruise, the driving model (e2e) and the speed caps
(longitudinal_planner.py). Following a lead that speeds up, the model candidate was the smallest nearly all the time (drive
00000828 12/16: 86 stretches, model 'e2e' source, our 0.29 to 0.74 m/s^2 against the lead's 0.64 to 0.91 m/s^2), so the gap grew and
the car felt slow at every gap level.

Here the model candidate alone gets a bias and a share of its own acceleration by the gap level (FOLLOW_BOOST), only while
  - we drive (2 m/s or more; the start from a stop stays with the launch profile),
  - a radar-matched lead (model probability 0.5 or more) drives away from us (0.5 m/s faster, its acceleration 0.2 m/s^2 or more;
    to keep it: 0.2 m/s faster and not braking harder than HOLD_LEAD_ACCEL -0.1 m/s^2, kova_boostgo_1224),
  - the gap is at least the gap level's following distance (the lead MPC's own distance),
  - the model asks for no braking (to keep it: HOLD_MODEL_ACCEL -0.05 m/s^2 or more, kova_boostgo_1224) and no stop, and no speed
    cap, curve or lane change holds the plan.
The boost comes in at FOLLOW_BOOST_JERK. It goes out (kova_boostgo_1224): at FOLLOW_BOOST_JERK when the lead no longer pulls away; at
FOLLOW_BOOST_OUT_JERK on a slight slowing (the lead braking under HOLD_LEAD_ACCEL down to LEAD_BRAKE_ACCEL, the model under
HOLD_MODEL_ACCEL down to MODEL_BRAKE_ACCEL, the gap inside the following distance, the radar mark alone missing with the lead still
seen (kova_boostgo2_1224): 0 within 0.2 s); in that frame at every other door.
The lead MPC and the cruise candidate stay in the minimum, so the car never gets closer than the gap level's distance and never goes
over the set speed; the braking they ask for is never changed (only the model's own slight braking, -0.05 to -0.3 m/s^2, keeps what
is left of the boost for at most 0.2 s: at most 0.02 m/s less slowing).
KOVA: 앞차가 멀어질 때(빨라질 때)만 모델 후보에 칸별로 조금 더함 — 앞차 MPC·크루즈는 그대로 최소값에 남아 간격·설정 속도는 안 넘음.

KOVA kova_boostgo_1224 (janpoo 12/24 09:13:50 '가속시 균일하지 않고 붕붕붕', 10:42:33 '1. A', 11:15:52 '1번은 붕붕붕 또는 붕끽이 없게
자연스럽게 연결되었으면해'): drive 0000085a 09:10~09:14 the boost went on and off every 0.4-2.4 s (+0.15-0.23 m/s^2) because the doors
to keep it sat at 0 (the model candidate >= 0.0, the lead's aLeadK >= 0.0) and it dropped in one frame (kova_accelpulse_1224 RESULT 5).
Now, once on, it keeps while the model candidate is HOLD_MODEL_ACCEL (-0.05) or more and the lead's acceleration HOLD_LEAD_ACCEL (-0.1)
or more; the start door is as before. It goes out three ways: (1) the lead no longer pulls away (under HOLD_REL_SPEED faster) - at
FOLLOW_BOOST_JERK 0.5 m/s^3 (0.15 in 0.3 s, 0.20 in 0.4 s); (2) a slight slowing - the lead -0.3 to -0.1 m/s^2, the model -0.3 to
-0.05 m/s^2 or the gap inside the following distance - at FOLLOW_BOOST_OUT_JERK 1.0 m/s^3 (0.15 in 0.15 s, 0.20 in 0.2 s); (3) in that
frame (a stronger brake first): not enabled, a cap/curve/lane change hold, the model's stop, slower than MIN_SPEED, numbers not fit, no
lead (present, dRel over 0, probability 0.5; the radar mark alone missing goes out as (2), kova_boostgo2_1224 below), the lead braking
past LEAD_BRAKE_ACCEL (-0.3) or the model past MODEL_BRAKE_ACCEL (-0.3). Going out, the start door open again: up from where it is at
the jerk limit. Gone out to 0 by (1) or (2), it does not start again for RESTART_WAIT_S (1.0 s; the 2nd round of the parent 11:22 - the
replay still had an on-and-out stretch of 0.4-2.4 s); after (3) it may at once as before.
KOVA: 붕붕 A — 켜진 뒤 유지 문 여유(모델 후보 -0.05 이상·앞차 가속 -0.1 이상), 켜는 문은 그대로. 빠짐 세 갈래(장푸님 11:15:52 '붕끽 없게'):
ㄱ 앞차가 더는 안 멀어짐 = 0.5 m/s³ · ㄴ 살짝 줄임(앞차 -0.3~-0.1·모델 -0.3~-0.05·간격 안·레이더 표시만 빠짐) = 1.0 m/s³(0.2초 안 0) ·
ㄷ 그 장 0 = 끔·상한·서라·
느림·값 비정상·앞차 놓침(아예 없음 — 레이더 표시만 빠짐은 ㄴ, kova_boostgo2_1224)·앞차 -0.3 밑·모델 -0.3 밑.
빠지는 중 켜는 문이 다시 열리면 그 값에서 오름 · ㄱ·ㄴ 으로 0 이 된 뒤
1.0초 안에는 다시 안 켬(둘째 회). 앞차 MPC·크루즈 감속은 그대로.

KOVA kova_boostgo2_1224 (janpoo 12/24 12:12:43 message 1585495411886526590 '2. B'): drive 0000085a 09:10:57.01 the radar mark alone
dropped for a frame (the lead present, radar 0, 100.1 -> 91.5 m) and the boost (+0.15) went out in that frame - the one 'bung-kkik'
left in the replay (kova_boostgo_1224 RESULT 3-1). On or going out, the lead still seen (present, its numbers fit, dRel over 0,
probability 0.5) with the radar mark alone missing now goes out as (2) at FOLLOW_BOOST_OUT_JERK (1.0 m/s^3: 0.15 in 0.15 s, 0.20 in
0.2 s; out to 0, RESTART_WAIT_S as (2)); another door of (3) in that frame wins (the lead or the model past -0.3, the stop, a hold, off,
slow, numbers not fit, no lead at all). It never starts on such a frame (the start door needs the radar mark, as before; going out it is
not the start door open again); the radar back is as before (the start door open: up from where it is; the hold door alone: on down).
KOVA: 카메라엔 앞차가 보이는데 레이더 표시만 빠질 때 = ㄴ(1.0 m/s³ 로 내림, 전: 그 장 0) · 앞차 아예 없음·값 비정상·
앞차/모델 -0.3 밑·서라 등은 그대로 그 장 0 · 켜는 문은 레이더 참이어야(그대로) · 레이더가 돌아오면 지금 규칙 그대로.
"""
from math import isfinite

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import STOP_DISTANCE  # KOVA kova_stopscale_1222
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import (get_T_FOLLOW, get_safe_obstacle_distance,
                                                                              get_stopped_equivalence_factor)

Personality = log.LongitudinalPersonality
# (bias m/s^2, share of the model's own acceleration) by gap level 1-4 (aggressive, standard, relaxed, moreRelaxed)
FOLLOW_BOOST = {
  Personality.aggressive: (0.20, 0.15),
  Personality.standard: (0.15, 0.10),
  Personality.relaxed: (0.12, 0.10),
  Personality.moreRelaxed: (0.10, 0.10),
}
FOLLOW_BOOST_DEFAULT = FOLLOW_BOOST[Personality.standard]
MIN_SPEED = 2.0            # m/s
LEAD_PROB = 0.5
START_REL_SPEED = 0.5      # m/s the lead is faster than us to start
HOLD_REL_SPEED = 0.2       # m/s to keep going
START_LEAD_ACCEL = 0.2     # m/s^2 the lead speeds up to start
# KOVA kova_boostgo_1224 (janpoo 12/24 10:42:33 '1. A', 11:15:52 '붕붕붕 또는 붕끽이 없게'): the doors to keep it get a margin (were 0.0 /
# a_e2e >= 0.0, the 'bung bung' of drive 0000085a: kova_accelpulse_1224 RESULT 5); between the margin and the brake thresholds it goes
# out at FOLLOW_BOOST_OUT_JERK, past them in that frame; the start door is as before. KOVA: 유지 문 여유(전 0.0) · 그 밑 -0.3 까지는
# 1.0 m/s³ 로 빠짐 · -0.3 밑은 그 장 0 · 켜는 문은 그대로.
HOLD_LEAD_ACCEL = -0.1     # m/s^2 to keep going (not braking harder than this)
LEAD_BRAKE_ACCEL = -0.3    # m/s^2 the lead braking past this: out in that frame
START_MODEL_ACCEL = 0.0    # m/s^2 the model candidate to start (as before)
HOLD_MODEL_ACCEL = -0.05   # m/s^2 the model candidate to keep going
MODEL_BRAKE_ACCEL = -0.3   # m/s^2 the model braking past this: out in that frame
FOLLOW_BOOST_JERK = 0.5    # m/s^3 the boost comes in at (and goes out at when the lead no longer pulls away, kova_boostgo_1224)
FOLLOW_BOOST_OUT_JERK = 1.0  # m/s^3 it goes out at on a slight slowing (kova_boostgo_1224)
# KOVA kova_boostgo_1224 (2nd round, the parent 11:22 (라): the replay of drive 0000085a still had a 0.4-2.4 s stretch): once it went out
# to 0 (the lead no longer pulling away or a slight slowing) it does not start again for this long; after a drop in that frame it may
# (test_follow_boost_1216 as it is). KOVA: 천천히 빠져 0 이 된 뒤 1.0초 안에는 다시 안 켬(그 장 0 뒤엔 지금처럼 곧바로).
RESTART_WAIT_S = 1.0
# KOVA kova_boostgo_1224: the doors of a frame - 0 out in that frame, 1 a slight slowing (FOLLOW_BOOST_OUT_JERK), 2 the lead no longer
# pulls away (FOLLOW_BOOST_JERK), 3 open (on / keeps). KOVA: 0 그 장 0 · 1 살짝 줄임 · 2 더는 안 멀어짐 · 3 열림
DOOR_OUT, DOOR_SOFT, DOOR_SLOW, DOOR_OPEN = 0, 1, 2, 3


def follow_boost_values(personality) -> tuple[float, float]:
  # the selfdriveState field reads as a capnp enum: compare, do not hash
  return next((v for level, v in FOLLOW_BOOST.items() if personality == level), FOLLOW_BOOST_DEFAULT)


def following_distance(v_ego: float, v_lead: float, personality, t_follow_scale: float = 1.0,
                       stop_dist: float = STOP_DISTANCE) -> float:  # KOVA kova_stopscale_1222: stop_dist
  """The lead MPC's distance at these speeds for the gap level (long_mpc: safe obstacle distance - the lead's stopping one).
  KOVA kova_gap70_1222: t_follow_scale = the planner's gap scale of the frame (gap_scale.py, 1.0 other brands)."""
  t_follow = get_T_FOLLOW(personality if personality is not None else Personality.standard) * t_follow_scale
  distance = get_safe_obstacle_distance(v_ego, t_follow) - get_stopped_equivalence_factor(v_lead)
  if stop_dist != STOP_DISTANCE:  # KOVA kova_stopscale_1222: the frame's stop distance (6 m x the scale). KOVA: 그 장 멈춤 거리
    distance -= STOP_DISTANCE - stop_dist
  return distance


class FollowBoost:
  def __init__(self, dt: float):
    self.dt = dt
    self.reset()

  def reset(self) -> None:
    self.active = False
    self.boost = 0.0
    self.wait = 0  # KOVA kova_boostgo_1224: frames left before it may start again (after going out to 0)

  def _gate(self, lead, v_ego: float, personality, t_follow_scale: float = 1.0, stop_dist: float = STOP_DISTANCE) -> bool:
    """The lead's door of before for this state (the model candidate apart). KOVA kova_boostgo_1224: _door below."""
    return self._door(lead, v_ego, START_MODEL_ACCEL, personality, self.active, t_follow_scale, stop_dist) == DOOR_OPEN

  def _door(self, lead, v_ego: float, a_e2e: float, personality, hold: bool, t_follow_scale: float = 1.0,
            stop_dist: float = STOP_DISTANCE) -> int:
    """KOVA kova_boostgo_1224: the door of this frame. Off (hold False): DOOR_OPEN on the start's thresholds, else DOOR_OUT. On or
    going out (hold True): DOOR_OUT (no lead, its numbers, the lead or the model braking past -0.3), DOOR_SOFT (the lead -0.3 to -0.1,
    the model -0.3 to -0.05, the gap inside the following distance, the radar mark alone missing - kova_boostgo2_1224), DOOR_SLOW
    (under HOLD_REL_SPEED faster), else DOOR_OPEN. KOVA: 끔=켜는 문(레이더 참이어야) · 켜짐/빠지는 중=유지 문(그 장 0 · 살짝 줄임(레이더 표시만
    빠짐 포함) · 더는 안 멀어짐 · 열림)."""
    # KOVA kova_boostgo2_1224 (janpoo 12/24 12:12:43 '2. B'): on or going out, the radar mark alone missing (the lead still present) is no
    # longer out in that frame - it goes out as a slight slowing below; the start door needs the radar mark as before.
    # KOVA: 레이더 표시만 빠짐 = 유지 문에선 ㄴ(아래), 켜는 문은 그대로 레이더 참이어야.
    radar = lead is not None and bool(getattr(lead, 'radar', False))
    if lead is None or not getattr(lead, 'present', False) or not (radar or hold):
      return DOOR_OUT
    values = (lead.dRel, lead.vLead, lead.aLeadK, lead.modelProb)
    if not all(isfinite(v) for v in values) or lead.dRel <= 0.0 or lead.modelProb < LEAD_PROB:
      return DOOR_OUT
    close = lead.dRel < following_distance(v_ego, lead.vLead, personality, t_follow_scale, stop_dist)
    if not hold:
      start = (a_e2e >= START_MODEL_ACCEL and lead.aLeadK >= START_LEAD_ACCEL and lead.vLead - v_ego >= START_REL_SPEED and not close)
      return DOOR_OPEN if start else DOOR_OUT
    if lead.aLeadK < LEAD_BRAKE_ACCEL or a_e2e < MODEL_BRAKE_ACCEL:
      return DOOR_OUT
    if not radar or lead.aLeadK < HOLD_LEAD_ACCEL or a_e2e < HOLD_MODEL_ACCEL or close:
      return DOOR_SOFT  # KOVA kova_boostgo2_1224: + the radar mark alone missing. KOVA: + 레이더 표시만 빠짐
    return DOOR_SLOW if lead.vLead - v_ego < HOLD_REL_SPEED else DOOR_OPEN

  def update(self, *, enabled: bool, lead, v_ego: float, a_e2e: float, should_stop_e2e: bool, held: bool, personality,
             t_follow_scale: float = 1.0, stop_dist: float = STOP_DISTANCE) -> float:  # KOVA kova_gap70_1222·kova_stopscale_1222
    """The model candidate: a_e2e, or a_e2e + the boost while following a lead that pulls away.
    KOVA kova_boostgo_1224: on, the hold's door; out three ways (the lead no longer pulling away at FOLLOW_BOOST_JERK, a slight slowing
    at FOLLOW_BOOST_OUT_JERK, the rest in that frame); going out, the start door again: up from where it is at the jerk limit.
    KOVA: 유지 문·빠짐 세 갈래(0.5 m/s³ · 1.0 m/s³ · 그 장 0), 빠지는 중 켜는 문 다시 열리면 그 값에서 오름."""
    if not (enabled and not held and not should_stop_e2e and isfinite(v_ego) and v_ego >= MIN_SPEED and isfinite(a_e2e)):
      self.reset()
      return a_e2e
    if not self.active and self.boost <= 0.0 and self.wait > 0:
      self.wait -= 1  # KOVA kova_boostgo_1224: it went out to 0 under RESTART_WAIT_S ago - no start yet. KOVA: 1.0초 안 다시 안 켬
      return a_e2e
    bias, share = follow_boost_values(personality)
    target = bias + share * a_e2e
    if self.active:
      door = self._door(lead, v_ego, a_e2e, personality, True, t_follow_scale, stop_dist)
    elif self._door(lead, v_ego, a_e2e, personality, False, t_follow_scale, stop_dist) == DOOR_OPEN:
      door = DOOR_OPEN  # off, or going out with the start door open again: up from where it is
    elif self.boost > 0.0:
      door = self._door(lead, v_ego, a_e2e, personality, True, t_follow_scale, stop_dist)
      door = DOOR_SLOW if door == DOOR_OPEN else door  # going out, the start door not open again: on down
    else:
      door = DOOR_OUT
    if door == DOOR_OPEN:
      self.active = True
      self.boost = min(target, self.boost + FOLLOW_BOOST_JERK * self.dt)
      return a_e2e + self.boost
    if door == DOOR_OUT:
      self.reset()
      return a_e2e
    # going out: a slight slowing at FOLLOW_BOOST_OUT_JERK, the lead no longer pulling away at FOLLOW_BOOST_JERK. KOVA: 1.0 / 0.5 m/s³
    self.active = False
    jerk = FOLLOW_BOOST_OUT_JERK if door == DOOR_SOFT else FOLLOW_BOOST_JERK
    self.boost = max(0.0, min(target, self.boost - jerk * self.dt))
    if self.boost <= 1e-9:
      self.boost = 0.0
      self.wait = int(round(RESTART_WAIT_S / self.dt))  # KOVA kova_boostgo_1224: out to 0 - no start for RESTART_WAIT_S
    return a_e2e + self.boost
