"""KOVA kova_gap70_1222 (janpoo 12/22 18:47:13 '1. A 현대 기아도 반영해줘', 18:52:48 'aggressive 기준 0.7배인데 1,2,3,4단 모두
비율적으로 적절이 조절해줘 안전에 크게 영향받지 않게', 18:54:25 '간격은 조절하되 급정지 판단이 되면 부딛히지 않게 감속하게 한다면?',
19:01:44 '속도별로 하지말고 차간 간격을 비율로 줄인다면?' = form B): a shorter following time on Tesla and Hyundai/Kia/Genesis, one
scale by gap level at every speed, and the original following time again at once when the lead brakes hard (the hard brake restore).

- The scale of the lead MPC following time (long_mpc t_follow, the T of T x v; the 6 m stop distance, COMFORT_BRAKE and the limits
  stay) on the opendbc brands 'tesla' and 'hyundai' (Hyundai, Kia, Genesis) with openpilot longitudinal, the same at every speed:
  closest (aggressive) 0.70, standard 0.75, relaxed 0.80, more relaxed (moreRelaxed) 0.85 - 1.25 -> 0.875 s, 1.45 -> 1.0875 s,
  1.75 -> 1.40 s, 2.0 -> 1.70 s. Every other brand, stock longitudinal and an unknown gap level: 1.0 (the same bytes as before).
- The hard brake restore: the lead the planner uses (radarState.leadOne) brakes at RESTORE_LEAD_ACCEL (-2.0 m/s^2) or harder, or
  closes in (vRel under -0.5 m/s) with a time to collision under RESTORE_TTC (2.5 s): the scale is 1.0 (the original following
  time) from that frame. It is released once the lead is calm (aLeadK over -0.5 m/s^2 and a time to collision over 4 s or not
  closing in) or gone for RELEASE_HOLD_TIME (2 s), then goes back to the scale straight over RELEASE_RAMP_TIME (3 s); a new hard
  brake makes it 1.0 again at once. Only the target gap changes: ACCEL_MIN, the jerk limits, FCW, AEB and the crash check stay as
  they are; the restore only makes the MPC start braking earlier, never harder than its limits.
The numbers live here only (the MPC, the early approach, the follow boost and the lane change speed read the frame's scale).
KOVA kova_gap70_1222: 테슬라·현대(기아·제네시스) 콤마 종방향 차간 시간 배율 — 속도와 상관없이 성향마다 하나(janpoo 19:01:44 꼴 B):
가까움 0.70·보통 0.75·멂 0.80·더 멂 0.85(1.25→0.875·1.45→1.0875·1.75→1.40·2.0→1.70 초), 멈춤 6 m 그대로, 그 밖 브랜드 1.0.
KOVA kova_gap70_1222: 급정지 되돌림 — 앞차가 -2.0 m/s² 넘게 서거나(aLeadK) 다가가며(vRel < -0.5 m/s) 부딪힐 때까지 2.5 초 밑이면 그 장부터
배율 1.0(원래 간격). 앞차가 잠잠(가속 > -0.5 이고 4 초 넘게 남거나 안 다가감)하거나 없음이 2 초 이어지면 3 초에 걸쳐 배율로 돌아감.
감속 한계·저크·FCW·AEB·충돌 셈은 그대로 — 목표 간격만 바뀌어 더 일찍 감속을 시작할 뿐, 한계보다 세게는 못 함.
KOVA kova_stopscale_1222 (janpoo 12/22 20:52:15 'B'): the 6 m stop distance scales the same way (stop_distance: 4.2 / 4.5 /
4.8 / 5.1 m, 6 m while the restore holds and back along the ramp) in the MPC (long_mpc KOVA block), the radar fallback range,
the early approach and the follow boost; the lane change speed keeps its own 6 m. The '6 m stop distance stays' above is replaced.
KOVA kova_stopscale_1222: 멈춤 6 m 도 같은 배율(가까움 4.2·보통 4.5·멂 4.8·더 멂 5.1 m, 되돌림 동안 6 m, 풀린 뒤 3 초 오르막도
배율 따라) — 위 '멈춤 6 m 그대로' 는 이것으로 갈음, 차로 변경 자리 셈은 6 m 그대로, 그 밖 브랜드 6 m 바이트 같음.
KOVA kova_gapc2_1222 (janpoo 12/22 22:02:53 'C2', 22:03:15 '그럼 고속에서는 거리를 좀 더 두자'): the scale goes by the speed
too (speed_scale, v_ego = carState.vEgo of the frame) - the gap level's scale above at SCALE_LOW_SPEED (60 km/h) and down,
1.0 (the original gap) at SCALE_HIGH_SPEED (100 km/h) and up, straight between. The stop distance follows (6 m x the frame's
scale), the restore is 1.0 at any speed and its 3 s ramp goes back to the frame's speed scale. The 'same at every speed'
above is replaced.
KOVA kova_gapc2_1222: 차간 배율이 시속도 따라감 — 시속 60 km 밑은 위 성향 배율(0.70·0.75·0.80·0.85), 100 km 위는 1.0(원래
간격), 사이는 곧게(speed_scale, 그 장 carState.vEgo). 멈춤 거리도 6 m x 그 장 배율, 되돌림은 속도 상관없이 1.0, 풀린 뒤 3 초
오르막은 그 장 속도 배율로. 위 '속도와 상관없이 성향마다 하나' 는 이것으로 갈음.
KOVA kova_gaph13_1223 (janpoo 12/23 05:42:10 'B 하자' = H1.3; 12/22 22:03:15 '고속에서는 거리를 좀 더 두자', 23:42:51 '앞차가
정지차일때도 안전을 위한거야'): over 100 km/h the scale goes on up - 1.0 at SCALE_HIGH_SPEED (100 km/h), SCALE_TOP (1.3) at
SCALE_TOP_SPEED (130 km/h) and up, straight between (speed_scale); the stop distance follows (6 m x the frame's scale, 7.8 m at
130 km/h and up). The hard brake restore is max(1.0, the frame's speed scale) and its 3 s ramp never goes under the frame's speed
scale, so a hard brake at a highway speed keeps the longer gap; at 100 km/h and down it is 1.0 and the ramp from 1.0 as before (the
same bytes). The '1.0 (the original gap) at 100 km/h and up' and 'the restore is 1.0 at any speed' above are replaced.
KOVA kova_gaph13_1223: 시속 100 km 위는 배율을 더 올림 - 100 km 1.0, 130 km 위 1.3(SCALE_TOP), 사이 곧게. 멈춤 거리도 6 m x 그 장
배율(130 km 위 7.8 m). 급정지 되돌림은 max(1.0, 그 장 속도 배율), 풀린 뒤 3 초 오르막은 그 장 속도 배율 밑으로 안 감 - 시속 100 km
밑은 1.0·1.0 에서 오르막 그대로(같은 바이트). 위 '100 km 위는 1.0(원래 간격)'·'되돌림은 속도 상관없이 1.0' 은 이것으로 갈음.
"""
from math import isfinite

import numpy as np

from openpilot.cereal import log
from openpilot.common.constants import CV

Personality = log.LongitudinalPersonality
GAP_LEVELS = (Personality.aggressive, Personality.standard, Personality.relaxed, Personality.moreRelaxed)

# opendbc CarParams.brand of the cars that get the scale (hyundai = Hyundai, Kia, Genesis). KOVA: 테슬라·현대(기아·제네시스)
GAP_SCALE_BRANDS = ("tesla", "hyundai")
# by gap level at SCALE_LOW_SPEED (60 km/h) and down (kova_gapc2_1222: 1.0 at SCALE_HIGH_SPEED, straight between;
# kova_gaph13_1223: on up to SCALE_TOP at SCALE_TOP_SPEED and up, straight between):
# aggressive (Tesla steps 1-2, four level cars level 1), standard (Tesla 3-4), relaxed (Tesla 5-7), moreRelaxed (four level cars only).
# KOVA: 가까움(aggressive)·보통(standard)·멂(relaxed)·더 멂(moreRelaxed) — 시속 60 km 밑 배율(C2·H1.3: 100 km 1.0·130 km 위 1.3, 사이 곧게)
GAP_SCALE = {
  Personality.aggressive: 0.70,
  Personality.standard: 0.75,
  Personality.relaxed: 0.80,
  Personality.moreRelaxed: 0.85,
}
# KOVA kova_gapc2_1222 (janpoo 12/22 22:02:53 'C2'): the speeds of speed_scale - the gap level's scale at SCALE_LOW_SPEED and down,
# 1.0 (the original gap) at SCALE_HIGH_SPEED, straight between (kova_gaph13_1223: then on up to SCALE_TOP at SCALE_TOP_SPEED).
# KOVA: 시속 60 km 밑 성향 배율 · 100 km 1.0 · 사이 곧게(H1.3: 그 위 130 km 까지 1.3 으로 곧게)
SCALE_LOW_SPEED = 60.0 * CV.KPH_TO_MS    # m/s, 60 km/h. KOVA: 이 속도 밑은 성향 배율 그대로
SCALE_HIGH_SPEED = 100.0 * CV.KPH_TO_MS  # m/s, 100 km/h. KOVA: 이 속도에서 1.0(원래 간격), 그 위는 130 km 까지 곧게 올라감(H1.3)
# KOVA kova_gaph13_1223 (janpoo 12/23 05:42:10 'B 하자' = H1.3): over SCALE_HIGH_SPEED the scale goes on up straight to SCALE_TOP
# at SCALE_TOP_SPEED and stays there above it (more room at a highway hard brake). KOVA: 100 km 1.0 -> 130 km 1.3 곧게, 그 위 1.3
SCALE_TOP_SPEED = 130.0 * CV.KPH_TO_MS   # m/s, 130 km/h. KOVA: 이 속도 위는 SCALE_TOP
SCALE_TOP = 1.3                          # the scale at SCALE_TOP_SPEED and up (1.3 x the original gap). KOVA: 130 km 위 배율

# the hard brake restore (see the module text). KOVA: 급정지 되돌림 문턱
RESTORE_LEAD_ACCEL = -2.0   # m/s^2, the lead brakes at this or harder: restore. KOVA: 앞차 가속 이하면 되돌림
RESTORE_CLOSING = -0.5      # m/s, vRel under this counts as closing in. KOVA: 이보다 빨리 다가가면
RESTORE_TTC = 2.5           # s, dRel / -vRel under this while closing in: restore. KOVA: 부딪힐 때까지 남은 시간
RELEASE_LEAD_ACCEL = -0.5   # m/s^2, the lead accelerates over this to count as calm. KOVA: 풀림 앞차 가속
RELEASE_TTC = 4.0           # s, and the time to collision is over this (or the lead does not close in). KOVA: 풀림 남은 시간
RELEASE_HOLD_TIME = 2.0     # s, calm (or no lead) this long before going back. KOVA: 잠잠 2 초 이어진 뒤
RELEASE_RAMP_TIME = 3.0     # s, back to the scale straight over this. KOVA: 3 초에 걸쳐 배율로


def gap_level(personality):
  """The gap level of the selfdriveState personality (a capnp enum reads compare only, not hash), None if unknown."""
  return next((level for level in GAP_LEVELS if personality == level), None)


def gap_scale_car(CP) -> bool:
  """This car gets the scale: brand tesla or hyundai with openpilot longitudinal (the MPC of other cars and of stock
  longitudinal, FCW only there, stays as before). KOVA: 테슬라·현대 브랜드 + 콤마 종방향."""
  return bool(str(getattr(CP, 'brand', '') or '') in GAP_SCALE_BRANDS and CP.openpilotLongitudinalControl)


def table_scale(personality, table=None) -> float:
  """The following time scale of the gap level (GAP_SCALE, or another table in the closed loop simulation), 1.0 if unknown."""
  level = gap_level(personality)
  if level is None:
    return 1.0
  return float((GAP_SCALE if table is None else table)[level])


def speed_scale(personality, v_ego: float, table=None) -> float:
  """KOVA kova_gapc2_1222: the scale of the gap level at the speed v_ego (m/s, carState.vEgo) - table_scale at SCALE_LOW_SPEED
  and down, 1.0 at SCALE_HIGH_SPEED, straight between (1.0 for an unknown gap level or a speed that is not a number).
  KOVA kova_gaph13_1223: on up from 1.0 at SCALE_HIGH_SPEED to SCALE_TOP at SCALE_TOP_SPEED, SCALE_TOP above it (H1.3).
  KOVA: 그 속도의 배율 - 시속 60 km 밑 성향 배율, 100 km 1.0, 130 km 위 1.3, 사이 곧게(모르는 단·수 아닌 속도 1.0)."""
  if gap_level(personality) is None or not isfinite(v_ego):
    return 1.0  # KOVA kova_gaph13_1223: an unknown gap level stays 1.0 over 100 km/h too. KOVA: 모르는 단은 고속도 1.0
  low = table_scale(personality, table)
  return float(np.interp(v_ego, [SCALE_LOW_SPEED, SCALE_HIGH_SPEED, SCALE_TOP_SPEED], [low, 1.0, SCALE_TOP]))


def stop_distance(scale: float, base: float) -> float:
  """KOVA kova_stopscale_1222: the stop distance of the frame - base (long_mpc STOP_DISTANCE, 6 m) x the frame's scale, base
  itself at 1.0 (every other brand, the restore: the same bytes). KOVA: 그 장 멈춤 거리 = 6 m x 그 장 배율."""
  return float(base) if scale == 1.0 else float(base) * float(scale)


def _time_to_collision(lead) -> float | None:
  d_rel, v_rel = float(lead.dRel), float(lead.vRel)
  if not (isfinite(d_rel) and isfinite(v_rel)) or v_rel >= 0.0:
    return None
  return max(d_rel, 0.0) / -v_rel


def hard_brake(lead) -> bool:
  """The lead brakes hard: aLeadK at RESTORE_LEAD_ACCEL or harder, or closing in under RESTORE_CLOSING with a time to
  collision under RESTORE_TTC. KOVA: 앞차 급정지 판단."""
  if lead is None or not lead.present:
    return False
  a_lead = float(lead.aLeadK)
  if isfinite(a_lead) and a_lead <= RESTORE_LEAD_ACCEL:
    return True
  ttc = _time_to_collision(lead)
  return ttc is not None and float(lead.vRel) < RESTORE_CLOSING and ttc < RESTORE_TTC


def calm(lead) -> bool:
  """No lead, or a lead accelerating over RELEASE_LEAD_ACCEL with a time to collision over RELEASE_TTC or not closing in.
  KOVA: 풀림 조건(앞차 없음 또는 잠잠)."""
  if lead is None or not lead.present:
    return True
  a_lead = float(lead.aLeadK)
  if not (isfinite(a_lead) and a_lead > RELEASE_LEAD_ACCEL) or not isfinite(float(lead.vRel)):
    return False
  ttc = _time_to_collision(lead)
  return ttc is None or ttc > RELEASE_TTC


class GapScale:
  """The scale of the frame: speed_scale (C2, H1.3), max(1.0, speed_scale) while the hard brake restore holds (kova_gaph13_1223;
  1.0 at 100 km/h and down), straight back to the speed scale after the release and never under it. The
  replay and the tests count the restores from restore_count and restoring (no log field). KOVA: 그 장 배율·되돌림 셈."""
  def __init__(self, dt: float, enabled: bool, table=None, restore: bool = True):
    self.dt = dt
    self.enabled = enabled
    self.table = table
    self.restore = restore  # False only in the closed loop simulation (restore off)
    self.reset()

  def reset(self) -> None:
    self.restoring = False
    self.calm_time = 0.0
    self.ramp = None  # 0..1 on the way back to the table scale, None otherwise
    self.scale = 1.0
    self.restore_count = 0

  def update(self, personality, lead, v_ego: float = 0.0) -> float:
    """KOVA kova_gapc2_1222: v_ego = the frame's speed (m/s, carState.vEgo) for speed_scale; the default 0.0 gives the gap
    level's scale (the restore tests). KOVA: 그 장 내 속도(m/s) - 배율이 속도 따라감, 되돌림은 1.0, 오르막은 그 장 속도 배율로.
    KOVA kova_gaph13_1223: the restore is max(1.0, the frame's speed scale) and the ramp back never under the frame's speed scale
    (1.3 at 130 km/h stays at a hard brake). KOVA: 되돌림 = max(1.0, 그 장 속도 배율), 오르막은 그 장 속도 배율 밑으로 안 감."""
    if not self.enabled:
      self.scale = 1.0
      return self.scale
    target = speed_scale(personality, v_ego, self.table)  # KOVA kova_gapc2_1222: the frame's speed scale (C2)
    if self.restore and hard_brake(lead):
      if not self.restoring:
        self.restore_count += 1
      self.restoring = True
      self.calm_time = 0.0
      self.ramp = None
    elif self.restoring:
      self.calm_time = self.calm_time + self.dt if calm(lead) else 0.0
      if self.calm_time >= RELEASE_HOLD_TIME - 1e-9:
        self.restoring = False
        self.ramp = 0.0
    if self.restoring:
      self.scale = max(1.0, target)  # KOVA kova_gaph13_1223: never under the speed scale (1.0 at 100 km/h and down as before)
    elif self.ramp is not None:
      self.ramp = min(1.0, self.ramp + self.dt / RELEASE_RAMP_TIME)
      self.scale = max(1.0 + (target - 1.0) * self.ramp, target)  # KOVA kova_gaph13_1223: the ramp never under the speed scale
      if self.ramp >= 1.0 - 1e-9:
        self.ramp = None
        self.scale = target
    else:
      self.scale = target
    return self.scale
