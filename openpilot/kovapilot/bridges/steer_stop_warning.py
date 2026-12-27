"""KOVA kova_steerfix_1223 (janpoo 12/23 07:47:24 '1. A 2. A 3.B 6.A 7.A 8.A' 글 1585066257131241623; 05:45:34 글 1585035597142171771
'오류로 인해 조향이 꺼질때 경고가 나야', 06:05:21 글 1585040574480908432 '의도된 동작이나 일부러 껐을때는 안나고'): one rule for every
stop of comma steering, in selfdrived right before the alerts (addon/selfdrived.py _kova_steer_stop).

Comma steers (carControl.latActive) while controlsd's steering request holds (engaged cruise unless the driver turned the steering off
with the LFA button, or always-on lateral active), the steering motor has no fault and the car is not standing still
(addon/controlsd.py _kova_lat_active). selfdrived works out the same value from this step (comma_steering) and at the step it goes from
on to off looks at the cause once (stop_warns):
- no warning: a defined pause (standing still or below the car's steering speed, the gear change N, P or R or a short unknown gear,
  the belt or door while stopped, regen braking); the driver turning it off (LFA, the CAN MAIN, the Tesla driver off and wheel, or
  cruise and its steering ended together by the brake, CANCEL or the MAIN on a car whose steering ends with cruise); a take control
  alert already there at that moment (stock cruise soft or immediate disable and the end of its soft disable, terminal driver
  monitoring, our 'TAKE CONTROL / Always-on Steering Off'); a steering motor fault that began with the wheel held (stock: no event and
  no sound, decision 6 A) or one whose stock alert cruise shows.
- every other stop warns at that moment with 'TAKE CONTROL / Steering Off' (kovaSteeringFaultOff): a fault, or cruise ending (the
  brake, CANCEL or otherwise) after a fault released the steering that outlives cruise - the 12/21 and 12/22 drives stopped the
  steering four times at the brake without a warning that way (kova_steeroff_1223 RESULT 2절).
One warning per stop: while the steering stays stopped after this warning, a later 'TAKE CONTROL / Always-on Steering Off' of the same
stop is left out (the steering motor fault of always-on lateral alone lasting past the 0.5 s SOFT_DISABLE hold).
KOVA: 콤마 조향이 멈추는 순간 한 곳에서 까닭을 가림 — 정해 둔 쉼·운전자 끔·그 순간 이미 뜬 TAKE CONTROL·핸들 잡은 채 시작된 조향 모터
오류는 경고 0, 그 밖(오류 · 오류로 풀린 뒤 크루즈 끝 — 브레이크·CANCEL·그 밖)은 그 순간 'TAKE CONTROL / Steering Off'. 멈춤 하나에 경고 하나.
"""
from types import SimpleNamespace

from openpilot.cereal import log
from openpilot.kovapilot.bridges.always_lateral_runtime import steering_requested
from openpilot.kovapilot.models.big_model_park_hold import drop_event
from openpilot.selfdrive.selfdrived.events import ET, EVENT_NAME

EventName = log.OnroadEvent.EventName

WARNING_EVENT = EventName.kovaSteeringFaultOff
# Take control alerts that already tell the driver at that moment: no second warning for the same stop
# KOVA: 그 순간 이미 'TAKE CONTROL' 을 알리는 것(운전자 감시 3단계·우리 항시 조향 경고·이 경고) — 겹쳐 두 번 안 냄
TAKE_CONTROL_EVENTS = frozenset((
  EventName.alwaysLateralUnavailable, WARNING_EVENT, EventName.driverDistracted3, EventName.driverUnresponsive3,
))
# The stock steering motor fault events (selfdrive/car/car_events.py); none while a temporary fault began with the wheel held
# KOVA: 순정 조향 모터 오류 사건 — 핸들 잡은 채 시작된 잠깐 오류는 사건 0
STEER_FAULT_EVENTS = frozenset((EventName.steerTempUnavailable, EventName.steerTempUnavailableSilent, EventName.steerUnavailable))
# KOVA kova_steerfix_1223c (janpoo 12/23 10:30:22 글 1585107266560856126 '12. C'): our two 'TAKE CONTROL' alerts of a steering stop, ended
# on the screen at the step always-on lateral turns on again by itself (the steering is back: no 'Steering Off' coming back after its
# engage sound). The stock alerts, alwaysLateralDisengaged and a turn on some other way (LFA, cruise, the start) are left as they are.
# KOVA kova_steerfix_1223c: 저절로 다시 켜는 걸음에 화면에서 끝내는 우리 경고 둘(순정 알림·작은 꺼짐 알림·다른 길로 켬은 그대로)
REARM_ENDS_EVENTS = frozenset((EventName.alwaysLateralUnavailable, WARNING_EVENT))


def end_stop_alerts(alert_manager) -> None:
  """KOVA kova_steerfix_1223c (12 C): ends the alert manager entries of REARM_ENDS_EVENTS (alert_type 'name/event type'), as
  process_alerts ends a cleared type; called before this step's alerts are added and picked.
  KOVA kova_steerfix_1223c: 알림 관리자의 그 두 칸만 끝(이번 걸음 알림 고르기 전)."""
  names = {EVENT_NAME[name] for name in REARM_ENDS_EVENTS}
  for alert_type, entry in alert_manager.alerts.items():
    if alert_type.split("/", 1)[0] in names:
      entry.end_frame = -1


def steer_standstill(CP, CS) -> bool:
  """controlsd's standstill of the steering (selfdrive/controls/controlsd.py: below max(minSteerSpeed, 0.3 m/s) or standing)."""
  return abs(CS.vEgo) <= max(CP.minSteerSpeed, 0.3) or CS.standstill


def _requested(active: bool, runtime) -> bool:
  kss = SimpleNamespace(alwaysOnLateralDriverOff=bool(runtime is not None and runtime.driver_off),
                        alwaysOnLateralActive=bool(runtime is not None and runtime.active))
  return steering_requested(SimpleNamespace(active=active), kss)


def comma_steering(CP, CS, active: bool, runtime) -> bool:
  """carControl.latActive as controlsd makes it from this step's selfdriveState (addon/controlsd.py _kova_lat_active).
  active: selfdriveState.active (cruise); runtime: the AlwaysLateralRuntime after its update (None: none).
  KOVA: controlsd 의 latActive 와 같은 값을 selfdrived 에서 셈."""
  return (_requested(active, runtime) and not CS.steerFaultTemporary and not CS.steerFaultPermanent and
          (not steer_standstill(CP, CS) or (CP.steerAtStandstill and active)))


def stop_warns(CP, CS, events, alert_types, *, active: bool, runtime, soft_disable_ended: bool) -> bool:
  """At the step comma steering stopped: True = warn now (WARNING_EVENT). alert_types: the state machine's alert types of this step;
  soft_disable_ended: cruise went from softDisabling to off in this step. KOVA: 멈춘 걸음의 까닭 — 참 = 지금 경고."""
  motor_fault = bool(CS.steerFaultTemporary or CS.steerFaultPermanent)
  if _requested(active, runtime) and not motor_fault:
    return False  # standing still or below the steering speed: a defined pause. KOVA: 정차 쉼
  if runtime is not None:
    if runtime.paused or runtime.driver_ended:
      return False  # the gear change, the belt or door while stopped / the driver turned it off. KOVA: 기어·벨트·문 쉼 / 운전자 끔
    if runtime.engaged and not runtime.active and CS.regenBraking:
      return False  # regen braking. KOVA: 회생 제동 쉼
  if ET.IMMEDIATE_DISABLE in alert_types or ET.SOFT_DISABLE in alert_types or soft_disable_ended:
    return False  # the stock cruise take control alert is there. KOVA: 순정 크루즈 해제 경고가 이미 남
  if any(name in TAKE_CONTROL_EVENTS for name in events.names):
    return False  # driver monitoring or our always-on steering 'TAKE CONTROL'. KOVA: 운전자 감시·항시 조향 경고가 이미 남
  if motor_fault:
    if not any(name in STEER_FAULT_EVENTS for name in events.names):
      return False  # began with the wheel held: stock no sound (decision 6 A). KOVA: 핸들 잡은 채 시작 = 순정처럼 0
    return not (active and ET.WARNING in alert_types)  # cruise shows the stock steering alert. KOVA: 크루즈면 순정 알림이 뜸
  if ET.USER_DISABLE in alert_types:
    # cruise ended by the driver (the brake, CANCEL, the MAIN): its steering ends with it, unless a fault had released the steering
    # that outlives cruise (then this cruise end stops the steering: warn). KOVA: 운전자가 크루즈를 끝냄 — 앞서 오류로 풀렸으면 경고
    return runtime is not None and runtime.fault_released
  return True


class SteerStopWarning:
  """The steering stop rule of each selfdrived step. KOVA: 걸음마다 콤마 조향 멈춤 판단."""

  def __init__(self) -> None:
    self.steering_prev = False  # comma steered in the last step
    self.warned = False  # the stop going on now was warned by this rule

  def update(self, CP, CS, events, alert_types, *, active: bool, runtime, soft_disable_ended: bool) -> bool:
    """Adds WARNING_EVENT at a stop that warns and leaves out a later 'TAKE CONTROL / Always-on Steering Off' of a stop it warned;
    True = warned in this step. KOVA: 경고할 멈춤이면 경고를 넣고, 경고한 멈춤의 뒤늦은 항시 조향 경고는 뺌."""
    steering = comma_steering(CP, CS, active, runtime)
    prev, self.steering_prev = self.steering_prev, steering
    if steering:
      self.warned = False
      return False
    if not prev:
      if self.warned:
        drop_event(events, EventName.alwaysLateralUnavailable)
      return False
    self.warned = stop_warns(CP, CS, events, alert_types, active=active, runtime=runtime, soft_disable_ended=soft_disable_ended)
    if self.warned:
      events.add(WARNING_EVENT)
    return self.warned
