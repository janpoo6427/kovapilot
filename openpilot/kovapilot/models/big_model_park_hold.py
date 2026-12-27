"""KOVA kova_offalert_1222 (janpoo 2026-12-22 11:22:37 '3. A', 19:47:46 '4.A'): no big model failure alert while the car is turned off.

Turning a parked car off cuts the eGPU supply; the big model then answers late, modeld goes back to the small model (ChestnutActive
False) and selfdrived raised bigModelFailed - with always-on steering engaged also 'TAKE CONTROL / Always-on Steering Off'
(alwaysLateralUnavailable: the SOFT_DISABLE of bigModelFailed is a system fault for it) - just as the car went off. Drive 0000084e
segment 84 (12/22 08:51:29, qlog): panda ignition off, +13 ms eGPU supply fault, +15 ms deviceState.started False, +18 ms the big
model 100.3 ms late, +34 ms the alert; 00000848-2 (12/20 12:35) and 0000084a-1 (12/21 07:12) the same order, the failure +37 and
+50 ms after the ignition off.

In Park, standing still, openpilot not engaged, a big model failure waits up to PARK_OFF_WAIT_S for the panda ignition (any panda of
a known type with ignitionLine or ignitionCan, the reading of hardwared and manager): while it is off the event is held back (the
device is going offroad); on after the wait - or on again later - it comes then, once, as the stock one (at most the wait late).
Out of Park (D, R, N), moving or engaged: as now, at once; a held one comes as soon as that happens. Only bigModelFailed is held back:
the small model fallback (modeld), the other events, the stock 5 s settling after the failure and the screen are untouched.
deviceState.started (2 a second) is not used: on 12/22 it went False 3 ms before the failure only by chance.

KOVA: 시동 끌 때 큰 모델 실패 헛경고 거르기 — P·서 있음·콤마 안 켜짐에서 큰 모델 실패면 판다 시동(시동선·CAN 시동)을 0.5 s 봄:
꺼져 있는 동안은 경고를 안 냄(꺼지는 중), 0.5 s 지나도(또는 나중에 다시) 켜져 있으면 그때 지금 경고 그대로 한 번(늦어야 0.5 s).
P 아님(D·R·N)·움직임·콤마 켜짐 = 지금처럼 바로(기다리던 것도 그때 바로). 작은 모델로 넘어가기·다른 경고·화면은 그대로, 경고만 거름.
"""
from opendbc.car.structs import car
from openpilot.cereal import log

GearShifter = car.CarState.GearShifter
PandaType = log.PandaState.PandaType

# KOVA: 기다리는 시간 0.5 s — 판다 상태는 1초에 10번(0.1 s 마다) 오니 시동 꺼짐이 큰 모델 실패보다 늦게 보여도 이 안에 들어옴
# (기록 세 번은 시동 꺼짐이 실패보다 18·37·50 ms 먼저). 시동이 켜진 채면 경고가 늦어야 0.5 s.
# The wait: pandaStates comes 10 times a second, so an ignition off seen a few messages after the failure still falls inside it (in
# the three drives the ignition off came 18, 37 and 50 ms before the failure); with the ignition on the alert is at most this late.
PARK_OFF_WAIT_S = 0.5

# KOVA: 서 있음 = 이 속도(m/s) 밑 — config/parked_setting.py stopped_in_park 와 같은 0.1. Standing still: below this speed (as stopped_in_park).
PARKED_SPEED = 0.1


def parked_still(CS) -> bool:
  """Park and standing still: config/parked_setting.py stopped_in_park without its canValid (when the car goes off its CAN goes
  quiet with the last gear, Park, kept). KOVA: P 이고 서 있음(CAN 유효는 안 봄 — 시동 끄면 CAN 도 끊기고 마지막 기어 P 가 남음)."""
  return CS.gearShifter == GearShifter.park and bool(CS.standstill) and abs(CS.vEgo) < PARKED_SPEED


def panda_ignition_off(sm) -> bool:
  """The panda says the ignition is off: pandaStates seen with at least one panda and none of a known type with ignitionLine or
  ignitionCan (as system/hardware/hardwared.py and system/manager/manager.py read it). Never seen or an empty list: not known, so not
  off. KOVA: 판다 시동 꺼짐 = hardwared·manager 와 같은 읽기. 판다 상태가 없거나 비었으면 '모름' = 꺼짐 아님."""
  if not sm.seen['pandaStates']:
    return False
  pandas = sm['pandaStates']
  if len(pandas) == 0:
    return False
  return not any(ps.ignitionLine or ps.ignitionCan for ps in pandas if ps.pandaType != PandaType.unknown)


def drop_event(events, name: int) -> None:
  """Takes every `name` out of this step's events (the stock Events has no remove; its counters follow at the next clear).
  KOVA: 이 걸음 사건에서 그 이름을 뺌."""
  events.names[:] = [e for e in events.names if e != name]


class BigModelParkHold:
  """The wait of a big model failure in Park for the ignition off (selfdrived update_events, each step it matters).
  KOVA: P 에서 큰 모델 실패가 시동 꺼짐을 기다리는 상태."""

  def __init__(self) -> None:
    self.since: float | None = None  # when the held failure came (monotonic s); None = not holding

  @property
  def holding(self) -> bool:
    return self.since is not None

  def step(self, failed_now: bool, parked: bool, ignition_off: bool, now: float) -> tuple[bool, bool]:
    """(drop, add) of this step: drop = take this step's stock bigModelFailed out, add = raise one now (the held failure, once).
    failed_now: the stock failure event is in this step's events; parked: Park, standing still and not engaged."""
    if self.since is None:
      if not (failed_now and parked):
        return False, False
      self.since = now
    if not parked:
      self.since = None  # out of Park, moving or engaged: as now, at once
      return False, not failed_now
    if ignition_off:
      return failed_now, False  # being turned off: held back
    if now - self.since >= PARK_OFF_WAIT_S:
      self.since = None  # the ignition stayed on (or is on again): the stock alert now
      return False, not failed_now
    return failed_now, False
