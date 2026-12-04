"""Road speed limit sync (navigation.road_speed_limit_sync, kova_limitsync_1203). janpoo 12/03 20:18: "만약 현재 크루즈 설정
속도가 차량 네비든 외부 네비든 도로 제한 속도보다 낮으면 자동으로 도로 제한 속도까지 설정 속도를 맞춰주는 '도로 제한 속도
동기화' 사용자 설정"; 21:05 "3번으로 하자": 0 off, 1 raise only, 2 raise and lower.

While openpilot drives the car with cruise engaged and the same road speed limit has lasted SYNC_HOLD_NS, the cruise set
speed is set to the limit number, so the cluster and the comma screen show that number: 1 only when it is below the limit,
2 also when it is above.

- The limit is the one the road speed limit profile follows, chosen by navcamd (navcamd.road_limit_choice: the v2 app while it
  reports, else the car navigation while no app is connected) and sent as kovaNavigation.selectedRoadLimitKph. The sync works
  whether the road speed limit profile is on or off; the profile slows the car only with 2 (the last point).
- The set speed compared and set is the one the driver sees and sets with the buttons (VCruiseHelper.v_cruise_kph, the
  cluster number), not carState.vCruise (that number x the wheel / cluster speed ratio, ea42ac17f: a cluster 84 is about 80.5
  there). Imperial cars: the limit in mph on the cruise button grid (IMPERIAL_INCREMENT), as the accelerator sync. Within
  V_CRUISE_MIN..V_CRUISE_MAX. sync_set_speed() is the one place that decides a change.
- Driving: engaged (the accelerator does not matter), valid inputs, not braking, stopped or faulted, and no cruise button
  pressed or held; the limit has to last SYNC_HOLD_NS while driving, so a short other value (a junction, rlog 7d1 19:52:05)
  and the first seconds after an engagement change nothing.
- A lost limit (0 or none) changes nothing, the set speed stays; the same value coming back is no change (the last valid
  value counts).
- The driver: a set speed changed while engaged by anything but the sync (the cruise buttons, or the accelerator with the
  cruise accelerator sync) is left alone while that limit lasts. A different valid limit held SYNC_HOLD_NS, or a new
  engagement (SET/-, RES/+, MAIN, accelerator), syncs again. Engaging again on the brake release after braking (janpoo 11/30
  rule 3, resume_set_speed Start.BRAKE_*) is not a new engagement.
- The road speed limit profile (kova_speedfix_1204, janpoo 12/04 09:04 "도로 제한 속도 동기화 옵션을 켰을 때만 들어오는
  제한 속도에 맞춰 옵션의 기능을 반영"): its speed cap slows the car only while follows() holds, i.e. with RAISE_AND_LOWER while the
  cluster number follows the limit (set to it, or to be set once it lasted SYNC_HOLD_NS). Off and RAISE_ONLY never slow the
  car to a road limit, and once the driver changed the set speed under a limit nothing slows the car to it until the sync
  follows a limit again (a different limit, or a new engagement). card sends it as kovaRoadLimitSync for plannerd.

KOVA: 도로 제한 속도 동기화 — 크루즈가 켜져 달리는 동안 같은 도로 제한이 3초 이어지면 설정 속도를 제한 숫자로 맞춘다(1 올리기만,
2 올리고 내리기). 제한이 끊기면 그대로, 운전자가 바꾸면 그 제한 동안 그대로(제한이 바뀌거나 새로 켜면 다시).
도로 제한속도 프로필(상한)은 2(올리고 내리기)에서 숫자가 그 제한을 따르는 동안만 줄인다(follows, kova_speedfix_1204).
"""
from dataclasses import dataclass
import math

from openpilot.common.constants import CV
from openpilot.kovapilot.navigation.kova_navi_udp import MAX_LIMIT_KPH, MIN_LIMIT_KPH
from openpilot.selfdrive.car.cruise import IMPERIAL_INCREMENT, V_CRUISE_MAX, V_CRUISE_MIN

OFF, RAISE_ONLY, RAISE_AND_LOWER = 0, 1, 2
SYNC_HOLD_NS = 3_000_000_000
SET_EPS_KPH = 0.05  # set speeds are on the 1 km/h (or IMPERIAL_INCREMENT) grid


def limit_number(limit_kph: float | None, is_metric: bool) -> int | None:
  """The limit as the cluster shows it: km/h, or mph on an imperial car. None when unknown or out of range."""
  if limit_kph is None or not math.isfinite(limit_kph) or not MIN_LIMIT_KPH <= limit_kph <= MAX_LIMIT_KPH:
    return None
  return round(limit_kph) if is_metric else round(limit_kph * CV.KPH_TO_MPH)


def limit_set_kph(number: int, is_metric: bool) -> float:
  """The set speed that shows the limit number (VCruiseHelper keeps an imperial set speed on the IMPERIAL_INCREMENT grid)."""
  kph = float(number) if is_metric else round(number * IMPERIAL_INCREMENT, 1)
  return min(max(kph, float(V_CRUISE_MIN)), float(V_CRUISE_MAX))


def sync_set_speed(mode: int, set_kph: float, target_kph: float) -> float | None:
  """The one place that decides a change of the set speed: the limit set speed when the set speed is below it, and with
  RAISE_AND_LOWER also when it is above; else None."""
  if set_kph < target_kph - SET_EPS_KPH or (mode == RAISE_AND_LOWER and set_kph > target_kph + SET_EPS_KPH):
    return target_kph
  return None


@dataclass
class RoadLimitSync:
  limit: int | None = None  # the last valid limit number (a lost limit keeps it)
  limit_since_ns: int = 0  # since when that number lasts
  driving_since_ns: int | None = None
  declined: bool = False  # the driver changed the set speed under declined_limit
  declined_limit: int | None = None
  set_prev_kph: float | None = None  # the set speed after the last engaged step

  def update(self, *, now_ns: int, mode: int, limit_kph: float | None, is_metric: bool, engaged: bool, driving: bool,
             new_engagement: bool, buttons: bool, set_kph: float) -> float | None:
    """One card step after the cruise buttons and the accelerator sync. Returns the set speed to use, or None."""
    number = limit_number(limit_kph, is_metric)
    if number is not None and number != self.limit:
      self.limit, self.limit_since_ns = number, now_ns
    held = self.limit is not None and now_ns - self.limit_since_ns >= SYNC_HOLD_NS
    if new_engagement or (self.declined and held and self.limit != self.declined_limit):
      self.declined = False
    if engaged and self.set_prev_kph is not None and abs(set_kph - self.set_prev_kph) > SET_EPS_KPH:
      self.declined, self.declined_limit = True, self.limit
    if not driving:
      self.driving_since_ns = None
    elif self.driving_since_ns is None:
      self.driving_since_ns = now_ns
    target = None
    if (mode in (RAISE_ONLY, RAISE_AND_LOWER) and driving and number is not None and held and not buttons and not self.declined
        and now_ns - max(self.limit_since_ns, self.driving_since_ns) >= SYNC_HOLD_NS):
      target = sync_set_speed(mode, set_kph, limit_set_kph(number, is_metric))
    self.set_prev_kph = (set_kph if target is None else target) if engaged else None
    return target

  def follows(self, mode: int) -> bool:
    """RAISE_AND_LOWER and the cluster number follows the last valid limit: set to it, or to be set once it has lasted
    SYNC_HOLD_NS while driving. False once the driver changed the set speed under that limit (until a different limit
    held SYNC_HOLD_NS or a new engagement), with no limit, and with OFF or RAISE_ONLY (kova_speedfix_1204)."""
    return mode == RAISE_AND_LOWER and self.limit is not None and not (self.declined and self.limit == self.declined_limit)
