"""Driving personality weights: features that follow LongitudinalPersonality (the comma Driving Personality, the
distance button levels 1-4: aggressive, standard, relaxed, moreRelaxed). Every table is keyed by personality and
standard is the behaviour before these weights existed. Safety conditions (the blind-spot clear time, the model
lane check, panda limits) do not follow the personality and are not here."""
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


def personality_key(personality) -> int:
  """The table key for a personality from a message (enum), an int or nothing; unknown means standard."""
  raw = getattr(personality, "raw", personality)
  return raw if type(raw) is int and raw in VALID_PERSONALITIES else DEFAULT_PERSONALITY


def personality_value(table: dict, personality):
  return table[personality_key(personality)]
