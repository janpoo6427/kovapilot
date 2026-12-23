"""Display-only fields. Fresh carState and healthy CAN do not date each pedal/wheel frame."""

import math

from capnp import KjException
from opendbc.car.structs import CarParams


def _supported(raw):
  """None: no readable session yet; False: a readable but unsupported configuration."""
  from opendbc.car.gm.values import CAR as GM
  from opendbc.car.hyundai.values import CAR as Hyundai

  if not isinstance(raw, bytes) or not raw:
    return None
  try:
    with CarParams.from_bytes(raw) as cp:
      if cp.notCar or cp.passive or cp.dashcamOnly or str(cp.fingerprintSource) == 'fixed':
        return False
      return (cp.brand == 'hyundai' and cp.carFingerprint in Hyundai.__members__) or (cp.brand == 'gm' and cp.carFingerprint in GM.__members__)
  except (KjException, ValueError, TypeError):
    return None


class MotionSession:
  """Manager clears CarParams on onroad transition. Card writes it before its first carState.

  Keep only the producer support verdict per running card PID, never sensor values. A cached
  FW match can legitimately select the port that card uses for the current session.
  """

  def __init__(self, params):
    self.params = params
    self.pid = self.allowed = None
    self.retry_at = 0
    self.since = 0

  def __call__(self, sm, now):
    cards = [p.pid for p in sm['managerState'].processes if p.name == 'card' and p.running and p.pid > 0]
    pid = cards[0] if len(cards) == 1 else None
    if pid != self.pid:
      self.pid, self.allowed, self.retry_at, self.since = pid, None, 0, now
    if pid is None or sm.logMonoTime['carState'] <= self.since:
      return False  # don't combine a retained carState with a newly observed card
    if self.allowed is None and now >= self.retry_at:
      self.retry_at = now + 1_000_000_000
      self.allowed = _supported(self.params.get('CarParams'))
    return self.allowed is True


def motion_fields(sm, now, car, gear, session):
  if session is None or getattr(car, 'canValid', None) is not True or getattr(car, 'canTimeout', None) is not False:
    return {}
  try:
    if not (sm.valid['managerState'] and sm.alive['managerState'] and 0 <= now - sm.logMonoTime['managerState'] <= 2_000_000_000 and session(sm, now)):
      return {}
  except (KeyError, AttributeError, OSError, ValueError, RuntimeError):
    return {}
  result = {}
  accel = getattr(car, 'aEgo', None)
  if gear == 'drive' and type(accel) is float and math.isfinite(accel):
    result['aEgo'] = accel  # m/s², speed-filter estimate, may be zero at initialization/reset
  pressed = getattr(car, 'gasPressed', None)
  if type(pressed) is bool:
    result['gasPressed'] = pressed  # switch/threshold, not pedal travel
  return result
