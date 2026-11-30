"""Launch from a standstill (openpilot longitudinal), by driving personality (janpoo 2026-11-30).

One state for every departure, with or without a lead ahead:
  stopped -> hold -> ramp -> done (idle).
- stopped: the car stands while engaged. Nothing changes until the planner wants to move (target > 0, no stop).
- hold: the planner wants to move. The stop request is kept (no roll back) for the personality's start hold and,
  when a stopped lead stood ahead (lead_restart.LeadDeparture armed), until its departure is confirmed and
  lead_hold has passed. Personalities without holds leave this state at once.
- ramp: acceleration rises at most `jerk` m/s^3, is at most `creep_accel` until the car moves and at most
  `accel_cap`, released linearly to ACCEL_MAX between RELEASE_SPEED_BP (20 to 40 km/h). While the car still stands the
  stop request stays on until the command reaches `creep_accel` (without it the planner's 0.1 m/s^2 stop line).
- done: at RELEASE_SPEED_BP[-1]; again at the next standstill.

The result only ever lowers the planner target (min); the planner's stop decision, every deceleration and the lead
MPC win as they are. Driver pedals, gear, disengaging and stale inputs end it at once (kovapilot/bridges/launch_runtime.py).
The table is kovapilot/config/personality_weights.py LAUNCH_PROFILE.
"""
from dataclasses import dataclass
from enum import IntEnum

import numpy as np
from opendbc.car.interfaces import ACCEL_MAX

from openpilot.kovapilot.longitudinal.lead_restart import LeadDeparture, LeadObservation
from openpilot.selfdrive.controls.lib.drive_helpers import should_stop as should_stop_at

RELEASE_SPEED_BP = (20.0 / 3.6, 40.0 / 3.6)  # m/s: the acceleration cap opens to ACCEL_MAX between these, done above
# The start hold counts from the planner's first wish to move; a target at or under 0 for this long starts it over (a
# shorter dip, radar noise behind a rolling lead, keeps it, so the hold is not restarted again and again).
GO_FORGET_NS = 500_000_000
# The car has moved (the creep cap ends, the next standstill is a new launch) from this speed, the planner's stop speed:
# the standstill flag flickers while the wheels start to turn, which must not start the hold again.
MOVED_SPEED = 0.3  # m/s


@dataclass(frozen=True)
class LaunchReaction:
  start_hold_ns: int            # keep standing this long after the planner first wants to move
  lead_hold_ns: int | None      # after a stopped lead's confirmed departure; None: no wait on the lead
  creep_accel: float | None     # m/s^2 at most until the car moves; None: no limit
  jerk: float | None            # m/s^3 at most while rising; None: no limit
  accel_cap: float              # m/s^2 at most below RELEASE_SPEED_BP[0]


class LaunchPhase(IntEnum):
  idle = 0
  stopped = 1
  hold = 2
  ramp = 3


class LaunchProfile:
  def __init__(self, reaction: LaunchReaction):
    self.reaction = reaction
    self.departure = LeadDeparture()
    self.reset()

  def set_reaction(self, reaction: LaunchReaction) -> None:
    self.reaction = reaction

  def reset(self) -> None:
    self.phase = LaunchPhase.idle
    self.go_since: int | None = None
    self.idle_since: int | None = None
    self.lead_clear_since: int | None = None
    self.moved = False
    self.departure.reset()

  def _stop(self) -> None:
    self.phase = LaunchPhase.stopped
    self.go_since = self.idle_since = self.lead_clear_since = None
    self.moved = False
    self.departure.reset()

  def accel_limit(self, v_ego: float, previous_accel: float, dt: float) -> float:
    r = self.reaction
    limit = float(np.interp(v_ego, RELEASE_SPEED_BP, (r.accel_cap, ACCEL_MAX)))
    if r.creep_accel is not None and not self.moved:
      limit = min(limit, r.creep_accel)
    if r.jerk is not None:
      limit = min(limit, max(previous_accel, 0.0) + r.jerk * dt)
    return limit

  def _released(self, now_ns: int) -> bool:
    r = self.reaction
    if now_ns - self.go_since < r.start_hold_ns:
      return False
    if r.lead_hold_ns is None or not self.departure.armed:
      return True
    return self.lead_clear_since is not None and now_ns - self.lead_clear_since >= r.lead_hold_ns

  def constrain(self, lead: LeadObservation | None, *, allowed: bool, standing: bool, v_ego: float, should_stop: bool,
                target_accel: float, previous_accel: float, now_ns: int, dt: float) -> tuple[float, bool]:
    if not allowed:
      self.reset()
      return target_accel, should_stop
    if standing and (self.phase == LaunchPhase.idle or (self.phase == LaunchPhase.ramp and self.moved)):
      self._stop()
    elif not standing:
      if self.phase == LaunchPhase.idle:
        return target_accel, should_stop
      if v_ego >= RELEASE_SPEED_BP[-1]:
        self.reset()
        return target_accel, should_stop
      self.phase = LaunchPhase.ramp
      if v_ego >= MOVED_SPEED:
        self.moved = True

    waits_on_lead = self.reaction.lead_hold_ns is not None
    if not waits_on_lead:
      self.departure.reset()
      self.lead_clear_since = None
    elif standing:
      self.departure.observe(lead, standing)
      if not self.departure.moving:
        self.lead_clear_since = None

    # standing (also released but not yet rolling): hold while the planner wants to move and a hold is not over. The
    # holds count while the target stays positive, also when the planner's own stop flickers (a target under 0.1 m/s^2
    # at a standstill is a stop): otherwise holding at 0 would keep the next plan under 0.1 and restart the hold.
    if standing:
      if target_accel <= 0.0:
        if self.go_since is not None:
          self.idle_since = now_ns if self.idle_since is None else self.idle_since
          if now_ns - self.idle_since >= GO_FORGET_NS:
            self.go_since = self.idle_since = None
        self.phase = LaunchPhase.stopped if self.go_since is None else LaunchPhase.hold
        self.lead_clear_since = None
        # a stopped lead stands ahead: keep the stop request as the lead restart response did
        return target_accel, should_stop or (waits_on_lead and self.departure.armed)
      self.idle_since = None
      if self.go_since is None:
        self.go_since = now_ns
      if self.departure.confirmed and self.lead_clear_since is None:
        self.lead_clear_since = now_ns
      if not self._released(now_ns):
        self.phase = LaunchPhase.hold
        return 0.0, True
      self.phase = LaunchPhase.ramp

    if should_stop:
      return target_accel, should_stop
    out = min(target_accel, self.accel_limit(v_ego, previous_accel, dt))
    # lowered under the stop line: keep the stop request like the planner does for its own candidates (0.1 m/s^2 below
    # 0.3 m/s); before the car moves the line is the creep cap, so the brakes go only with the full creep acceleration
    # and a slow rise never stands on the slope with almost no acceleration (no roll back)
    r = self.reaction
    line = r.creep_accel if r.creep_accel is not None and not self.moved else None
    stop = out < target_accel and (should_stop_at(v_ego, out) or (line is not None and v_ego < 0.3 and out < line))
    return out, stop
