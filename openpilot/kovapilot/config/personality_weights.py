"""Driving personality weights: features that follow LongitudinalPersonality (the comma Driving Personality, the
distance button levels 1-4: aggressive, standard, relaxed, moreRelaxed). Every table is keyed by personality and
standard is the behaviour before these weights existed. Safety conditions (the blind-spot clear time, the model
lane check, panda limits) do not follow the personality and are not here."""
from math import isfinite
from typing import NamedTuple

from opendbc.car.interfaces import ACCEL_MAX
from openpilot.cereal import log
from openpilot.kovapilot.config.longitudinal_personality import DEFAULT_PERSONALITY, VALID_PERSONALITIES
from openpilot.kovapilot.longitudinal.launch_profile import LaunchReaction

P = log.LongitudinalPersonality

# Automatic lane change (steering.lane_change_mode 2): seconds after the turn signal comes on before it may start.
LANE_CHANGE_START_DELAY_S = {
  P.aggressive: 0.7,
  P.standard: 1.0,
  P.relaxed: 1.3,
  P.moreRelaxed: 1.5,
}

# Launch from a standstill and leaving a turn (openpilot longitudinal, janpoo 2026-11-30 "1 departs at once, 4 slowly",
# turns follow the same rise and cap), see
# kovapilot/longitudinal/launch_profile.py: (start hold after the planner wants to move, ns; hold after a stopped
# lead's confirmed departure, ns or None; acceleration until the car moves, m/s^2 or None; acceleration rise, m/s^3 or
# None; acceleration cap below 20 km/h, m/s^2, opened to ACCEL_MAX at 40 km/h). It only lowers the planner target, so
# aggressive (no limits, cap ACCEL_MAX) departs exactly as before. The lead holds are those of the former lead restart
# response (relaxed 0.3 s, moreRelaxed 0.65 s; aggressive and standard none).
LAUNCH_PROFILE = {
  P.aggressive: LaunchReaction(start_hold_ns=0, lead_hold_ns=None, creep_accel=None, jerk=None, accel_cap=2.0),
  P.standard: LaunchReaction(start_hold_ns=0, lead_hold_ns=None, creep_accel=None, jerk=1.6, accel_cap=1.6),
  P.relaxed: LaunchReaction(start_hold_ns=300_000_000, lead_hold_ns=300_000_000, creep_accel=0.4, jerk=1.0, accel_cap=1.2),
  P.moreRelaxed: LaunchReaction(start_hold_ns=600_000_000, lead_hold_ns=650_000_000, creep_accel=0.3, jerk=0.6, accel_cap=0.9),
}


class CruiseAccelLimits(NamedTuple):
  a_min: float  # m/s^2, the strongest deceleration towards a lower set speed
  a_max_low: float  # m/s^2, the highest acceleration at or under CRUISE_ACCEL_MAX_BP[0]
  a_max_high: float  # m/s^2, the highest acceleration from CRUISE_ACCEL_MAX_BP[1] on (linear in between)


# Reaching the set speed (openpilot longitudinal; janpoo 2026-12-04 00:48 "설정 속도에 맞추기 위한 가속과 감속은 driving personality에
# 따라 변화되지? 아니라면 변화될 수 있게 해줘. 추천 가속도는 너가 정해", kova_personaccel_1204): the limits the planner cruise candidate
# towards carState.vCruise is clipped to (longitudinal_planner.get_cruise_accel a_min / a_max). Slowing down to a lower set speed
# (a cruise button, road limit sync 2, a downhill that runs over it) at most 0.8 / 0.5 / 0.4 / 0.3 m/s^2. Accelerating at most
# ACCEL_MAX on levels 1 and 2; levels 3 and 4 go on with their launch caps (1.2, 0.9 m/s^2) past 40 km/h, eased linearly to
# 0.8 / 0.6 m/s^2 by 80 km/h. Standard is A_CRUISE_MIN and ACCEL_MAX, exactly as before. The cruise candidate is in the planner
# minimum, so the acceleration cap also holds a lead followed by the MPC, the model and the lane change raise. The cruise jerk
# limits and response time, the speed caps (camera, road limit, bump, curve, navigation turn, lane change) and their
# deceleration, the free road raise, the launch profile and a forced deceleration (controlsState.forceDecel) do not follow it.
# KOVA: 설정 속도에 맞추는 크루즈 후보의 감속(1~4칸 0.8/0.5/0.4/0.3)과 가속 상한(1·2칸 2.0, 3칸 40 km/h까지 1.2 → 80 km/h부터 0.8,
# 4칸 0.9 → 0.6)이 주행 성향을 따른다. 2칸은 지금과 같다.
CRUISE_ACCEL_MAX_BP = (40.0 / 3.6, 80.0 / 3.6)  # m/s
CRUISE_ACCEL_LIMITS = {
  P.aggressive: CruiseAccelLimits(a_min=-0.8, a_max_low=ACCEL_MAX, a_max_high=ACCEL_MAX),
  P.standard: CruiseAccelLimits(a_min=-0.5, a_max_low=ACCEL_MAX, a_max_high=ACCEL_MAX),  # 지금과 같음 / as before (A_CRUISE_MIN, ACCEL_MAX)
  P.relaxed: CruiseAccelLimits(a_min=-0.4, a_max_low=1.2, a_max_high=0.8),
  P.moreRelaxed: CruiseAccelLimits(a_min=-0.3, a_max_low=0.9, a_max_high=0.6),
}


def personality_key(personality) -> int:
  """The table key for a personality from a message (enum), an int or nothing; unknown means standard."""
  raw = getattr(personality, "raw", personality)
  return raw if type(raw) is int and raw in VALID_PERSONALITIES else DEFAULT_PERSONALITY


def personality_value(table: dict, personality):
  return table[personality_key(personality)]


def received_personality(sm):
  """selfdriveState.personality once selfdrived has published it; None (standard) before that, while the message still holds
  its default 0 (which reads as aggressive), or without it. The same as auto_lane_change.current_personality."""
  seen = getattr(sm, "seen", None)
  try:
    if seen is not None and not seen["selfdriveState"]:
      return None
    return sm["selfdriveState"].personality
  except KeyError:
    return None


def cruise_accel_limits(personality, v_ego: float) -> tuple[float, float]:
  """(a_min, a_max) of the planner cruise candidate towards the set speed for this personality (unknown or None: standard)
  at v_ego m/s: CRUISE_ACCEL_LIMITS, the acceleration cap linear between CRUISE_ACCEL_MAX_BP."""
  limits = personality_value(CRUISE_ACCEL_LIMITS, personality)
  a_max = limits.a_max_low
  low, high = CRUISE_ACCEL_MAX_BP
  if limits.a_max_high != limits.a_max_low and isfinite(v_ego) and v_ego > low:
    a_max = limits.a_max_high if v_ego >= high else \
            limits.a_max_low + (v_ego - low) / (high - low) * (limits.a_max_high - limits.a_max_low)
  return limits.a_min, a_max
