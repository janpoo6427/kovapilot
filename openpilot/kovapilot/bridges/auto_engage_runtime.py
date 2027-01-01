import copy
from math import isfinite

from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.kovapilot.config.auto_engage_settings import publish_auto_engage_status, read_auto_cruise, read_auto_engage_status
from openpilot.kovapilot.config.auto_engage_settings import read_auto_cruise_no_lead_speed  # KOVA kova_lowspeedlead_1220
from openpilot.kovapilot.config.auto_engage_settings import read_auto_cruise_min_speed_lead  # KOVA kova_minspeed_1227
from opendbc.car.kova_auto_cruise_speed import lead_counts  # KOVA kova_minspeed_1227
from openpilot.kovapilot.config.kova_params_cache import OnceValues, cached_values  # KOVA kova_lowspeedlead_1220
from opendbc.car.kova_auto_cruise_speed import DEFAULT_KPH as NO_LEAD_DEFAULT_KPH, no_lead_start_allowed  # KOVA kova_lowspeedlead_1220
from openpilot.kovapilot.config.parked_setting import fresh_message, stopped_in_park
from openpilot.kovapilot.config.setting_conditions import openpilot_auto_engage_capable
from openpilot.kovapilot.engagement.auto_engage import READY_NS, AutoEngage, AutoEngageInputs
from openpilot.kovapilot.engagement.main_cruise import MainCruiseInputs, MainCruiseStart
from openpilot.kovapilot.engagement.pedal_resume import (DriveStartWait, PedalResume, PedalResumeInputs,
                                                         accelerator_start_allowed, steering_blocks)
from openpilot.kovapilot.vehicle.pedal_resume import pedal_resume_enabled
from openpilot.kovapilot.vehicle.stock_auto_cruise import stock_auto_cruise_flag
from opendbc.car.hyundai.stock_hda_sync import driver_main_off_supported
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX
from openpilot.selfdrive.selfdrived.events import ET, EVENT_NAME, EVENTS, AudibleAlert


IGNORED_MODES = (car.CarParams.SafetyModel.silent, car.CarParams.SafetyModel.noOutput)
ButtonType = car.CarState.ButtonEvent.Type
# The driver turning cruise off on purpose locks the automatic start: CANCEL, MAIN, and LFA when it turns
# always-on lateral off. LFA turning always-on lateral on keeps the start waiting (janpoo 11/27 23:12).
MANUAL_SELECTION_BUTTONS = (ButtonType.cancel, ButtonType.mainCruise)
SET_RESUME_BUTTONS = (ButtonType.accelCruise, ButtonType.decelCruise, ButtonType.setCruise, ButtonType.resumeCruise)
# another button in a MAIN press: the press is not a plain MAIN start
MAIN_START_OTHER_BUTTONS = SET_RESUME_BUTTONS + (ButtonType.cancel, ButtonType.gapAdjustCruise, ButtonType.lkas)
ENTRY_BLOCKING_EVENTS = (ET.NO_ENTRY, ET.SOFT_DISABLE, ET.IMMEDIATE_DISABLE, ET.USER_DISABLE)
# the automatic start is made at the accelerator press, so the press itself does not block it
ACCELERATOR_OVERRIDE = log.OnroadEvent.EventName.gasPressedOverride
# braking (also regen) before the start is normal driving: it does not lock the start
PEDAL_PRESSED = log.OnroadEvent.EventName.pedalPressed
# KOVA kova_engagesound_1220: the car's cruise coming on / going off (pcmCruise cars, the stock automatic cruise path)
PCM_ENABLE = log.OnroadEvent.EventName.pcmEnable
PCM_DISABLE = log.OnroadEvent.EventName.pcmDisable
# The start-up of the system ends when panda has run the safety of these CarParams with valid rx checks this long
PANDA_READY_NS = 500_000_000
# The services comma needs before it can engage (steering or cruise); the automatic start uses the same ones
READY_SERVICES = ("pandaStates", "longitudinalPlan", "carControl", "modelV2")
# The saved preference is re-read while driving. Turning it off stops any later
# automatic start at once; turning it on only arms the next departure from Park.
PREFERENCE_POLL_NS = 1_000_000_000
# With the automatic engagement on, the brake press that ends cruise is part of pedal driving (pedal resume
# engages again at the release): its disengage sound and the always-on steering takeover sound of the same
# moment are left out (janpoo 11/28 11:09). Their alerts are still shown; every other alert keeps its sound.
QUIET_BRAKE_ALERT_TYPES = frozenset((
  f"{EVENT_NAME[log.OnroadEvent.EventName.pedalPressed]}/{ET.USER_DISABLE}",
  f"{EVENT_NAME[log.OnroadEvent.EventName.alwaysLateralEngaged]}/{ET.PERMANENT}",
))
# KOVA kova_engagesound_1220 (janpoo 12/20 14:14:39 '꺼질때도 소리도 현대기아처럼' 글 1584076547747348533): the Tesla stock automatic cruise
# turns TACC on again after the brake (at the next accelerator release), so the brake ending TACC is quiet there too: the same two
# alert types and the car's own cruise end of that moment (pcmDisable). Their alerts are still shown; the Hyundai/Kia list stays.
# KOVA: 테슬라 자동 크루즈에서 브레이크로 TACC 꺼짐 — 현대·기아 둘 + pcmDisable 소리 뺌(화면 알림 그대로), 현대·기아 목록은 그대로.
QUIET_TESLA_BRAKE_ALERT_TYPES = QUIET_BRAKE_ALERT_TYPES | frozenset((f"{EVENT_NAME[PCM_DISABLE]}/{ET.USER_DISABLE}",))
TESLA_BRAKE_DISABLES = frozenset((PEDAL_PRESSED, PCM_DISABLE))
# The engagement comma makes by itself (pedal resume at the brake release or the accelerator, the automatic start) plays no engage
# sound (janpoo 12/02 15:36, A), except the first engagement of this ignition (janpoo 12/20 13:47:22 A). The driver's own SET/RES/MAIN
# press keeps it, also when it comes in the same step as an automatic request. Only the engage sound: the engagement itself, its state
# and the other alerts and sounds (disengage, warnings, fcw) stay as they are; the engage alert has no text of its own.
# KOVA: 콤마가 스스로 다시 켤 때(브레이크 뗌·악셀·자동 출발)만 켜짐 소리 없음, 이번 시동 첫 켜짐·운전자 SET·RES·MAIN은 소리 그대로.
QUIET_ENGAGE_ALERT_TYPES = frozenset((
  f"{EVENT_NAME[log.OnroadEvent.EventName.buttonEnable]}/{ET.ENABLE}",
))
# KOVA kova_engagesound_1220 (janpoo 12/20 13:47:22 A): on the stock automatic cruise path comma presses the car's button and openpilot
# engages on the car's cruise (pcmEnable): that engagement plays no engage sound when the car's cruise came on within
# COMMA_PRESS_ENGAGE_NS after comma's press with no driver press since (card kovaAutoCruisePress), and it is not the first of this
# ignition. Only there: pcmEnable keeps its sound on every other path.
# KOVA: 순정 자동 크루즈 길 — 콤마 누름 뒤 1.0 s 안 차 크루즈 켜짐(그사이 운전자 누름 0, 첫 켜짐 아님)의 pcmEnable 소리만 뺌.
QUIET_STOCK_ENGAGE_ALERT_TYPES = frozenset((f"{EVENT_NAME[PCM_ENABLE]}/{ET.ENABLE}",))
COMMA_PRESS_ENGAGE_NS = 1_000_000_000


def contains_except(events, event_type: str, ignored) -> bool:
  return any(event_type in EVENTS.get(name, {}) for name in events.names if name != ignored)


def _without_sounds(alerts, alert_types, sounds=None):
  quiet = []
  for alert in alerts:
    if (alert.alert_type in alert_types and alert.audible_alert != AudibleAlert.none and
        (sounds is None or alert.audible_alert in sounds)):
      alert = copy.copy(alert)  # the alert definitions are shared
      alert.audible_alert = AudibleAlert.none
    quiet.append(alert)
  return quiet


def without_brake_sounds(alerts, alert_types=QUIET_BRAKE_ALERT_TYPES):
  return _without_sounds(alerts, alert_types)


def without_engage_sound(alerts, alert_types=QUIET_ENGAGE_ALERT_TYPES):
  return _without_sounds(alerts, alert_types, (AudibleAlert.engage,))


def lead_distance(sm, now_ns: int) -> float:
  """radarState leadOne distance, 0 without a current lead (pedal resume and the first start)."""
  try:
    lead = sm["radarState"].leadOne
    return lead.dRel if lead.present and fresh_message(sm, now_ns, "radarState") else 0.0
  except KeyError:
    return 0.0


def stopped_off_drive(cs) -> bool:
  # standing still in Park, Reverse or Neutral: the next shift into Drive is a new departure
  return bool(cs.canValid and cs.standstill and abs(cs.vEgo) < 0.1 and
              cs.gearShifter in (car.CarState.GearShifter.park, car.CarState.GearShifter.reverse, car.CarState.GearShifter.neutral))


def has_control_authority(cp, pandas, *, need_controls_allowed: bool = True) -> bool:
  configs = cp.safetyConfigs
  if not configs or len(pandas) < len(configs):
    return False
  active_pandas = 0
  for index, panda in enumerate(pandas):
    if panda.safetyRxChecksInvalid or len(panda.faults):
      return False
    if index >= len(configs):
      if panda.safetyModel not in IGNORED_MODES:
        return False
      continue
    config = configs[index]
    if (panda.safetyModel != config.safetyModel or panda.safetyParam != config.safetyParam or
        panda.alternativeExperience != cp.alternativeExperience):
      return False
    if panda.safetyModel not in IGNORED_MODES:
      active_pandas += 1
      if need_controls_allowed and not panda.controlsAllowed:
        return False
  return active_pandas > 0


def panda_safety_ready(cp, pandas) -> bool:
  # panda runs the safety of these CarParams with every rx check valid (controls allowed or not)
  return has_control_authority(cp, pandas, need_controls_allowed=False)


def system_ready(cs, sm, *, initialized: bool, now_ns: int) -> bool:
  """The system part of every start: selfdrived initialized, CAN valid, the services comma needs fresh."""
  return bool(initialized and cs.canValid and all(fresh_message(sm, now_ns, service) for service in READY_SERVICES))


class StepReads:
  """KOVA kova_cpufix_1203 (A1, janpoo 12/03 08:13): what one step of the automatic engagement reads more than once
  (pedal resume, MAIN start, the first start), read once per step. Within one step the messages and the events are the
  same, so each value is the one every reader computed before; nothing is kept from one step to the next.
  KOVA: 한 번 돌 때 같은 계산(판다 권한·진입 막는 경고·신선도·앞차 거리)을 한 번만, 다음 번에는 새로 잰."""

  __slots__ = ("cp", "sm", "events", "now_ns", "_authority", "_pandas_fresh", "_services_fresh", "_entry_unblocked", "_lead")

  def __init__(self, cp, sm, events, now_ns: int):
    self.cp, self.sm, self.events, self.now_ns = cp, sm, events, now_ns
    self._authority = self._pandas_fresh = self._services_fresh = self._entry_unblocked = self._lead = None

  def authority(self) -> bool:
    """has_control_authority of this step's pandaStates."""
    if self._authority is None:
      self._authority = has_control_authority(self.cp, self.sm["pandaStates"])
    return self._authority

  def pandas_fresh(self) -> bool:
    if self._pandas_fresh is None:
      self._pandas_fresh = fresh_message(self.sm, self.now_ns, "pandaStates")
    return self._pandas_fresh

  def services_fresh(self) -> bool:
    """Every READY_SERVICES message fresh (as in system_ready)."""
    if self._services_fresh is None:
      self._services_fresh = all(fresh_message(self.sm, self.now_ns, service) for service in READY_SERVICES)
    return self._services_fresh

  def entry_unblocked(self) -> bool:
    """No ENTRY_BLOCKING_EVENTS type among this step's events."""
    if self._entry_unblocked is None:
      self._entry_unblocked = not any(self.events.contains(event_type) for event_type in ENTRY_BLOCKING_EVENTS)
    return self._entry_unblocked

  def lead_distance(self) -> float:
    if self._lead is None:
      self._lead = lead_distance(self.sm, self.now_ns)
    return self._lead


class CommaStartUp:
  """Comma is getting ready after ignition until it can give its functions (janpoo 11/30 08:45: not only the
  automatic cruise; steering, cruise and always-on lateral alike).

  Ready = system_ready and panda runs the safety of these CarParams with valid rx checks, all for READY_NS (the 1 s
  the automatic start needs too), or openpilot engaged. Latched for the ignition session: a later loss of these is a
  fault with its own alerts, not the start-up. The driver's part (brake, gear, doors, belt, speed, MAIN, the buttons)
  is not looked at, and neither is the automatic cruise preference or the longitudinal mode. Dashcam, passive and
  not-a-car CarParams never engage: nothing to get ready for."""

  def __init__(self, cp):
    self.cp = cp
    self.engages = not (cp.passive or cp.dashcamOnly or cp.notCar)
    self.reset()

  def reset(self) -> None:
    self.ready = False
    self.since: int | None = None

  def update(self, cs, sm, *, initialized: bool, enabled: bool, now_ns: int) -> None:
    if self.ready:
      return
    if enabled:
      self.ready = True
      return
    if system_ready(cs, sm, initialized=initialized, now_ns=now_ns) and panda_safety_ready(self.cp, sm["pandaStates"]):
      if self.since is None:
        self.since = now_ns
      self.ready = now_ns - self.since >= READY_NS
    else:
      self.since = None

  @property
  def preparing(self) -> bool:
    return self.engages and not self.ready


class AutoEngageRuntime:
  def __init__(self, cp, params):
    # KOVA kova_sorentolongimpl_1207: the same judgement as the condition autoCruiseCapable (a Hyundai/Kia CAN car is not)
    self.supported = openpilot_auto_engage_capable(cp)
    # automatic cruise with stock longitudinal (engagement.auto_cruise, janpoo 11/29): the car controller presses SET towards
    # the camera (opendbc stock_auto_cruise.py) and openpilot engages on the stock cruise as usual; here only the status
    self.stock = not self.supported and stock_auto_cruise_flag(cp)
    self.cp = cp
    self.params = params
    self.requested = False
    self.session = 0
    self.policy = AutoEngage(seen_session=True)
    self.last_publish = 0
    self.last_status: tuple[str, str] | None = None
    self.next_preference_read = 0
    # pedal resume: re-engage on the driver's brake release or accelerator press (panda ALT_EXP_PEDAL_RESUME)
    self.pedal = PedalResume() if self.supported and pedal_resume_enabled(cp) else None
    # MAIN start (janpoo 11/29 19:50): the driver MAIN press turns openpilot cruise on, on the cars where carstate tells a
    # MAIN off press (driver_main_off) and panda allows the driver MAIN press with the same flag (angle steering)
    self.main = MainCruiseStart() if self.pedal is not None and driver_main_off_supported(cp) else None
    self.disengage_on_accelerator = False
    # panda ran the safety of these CarParams with valid rx checks in this session (see _update_supported)
    self.panda_ready = False
    self.panda_ready_since: int | None = None
    # comma is getting ready after ignition (CommaStartUp); a waiting automatic start is "preparing" meanwhile
    self.startup = CommaStartUp(cp)
    # comma is getting ready and not engaged: selfdrived shows commaPreparing (whatever the automatic cruise)
    self.preparing = False
    # this step's request is comma's own (pedal resume or the first start), not the driver's MAIN press
    self.automatic_request = False
    # the reads of the current step (StepReads)
    self.reads: StepReads | None = None
    # KOVA kova_drive20s_1207 (janpoo 12/07 19:13 A, carrot autoCruiseControl_cancel_timer): the first 20 s in Drive, for
    # pedal resume and the first start alike (one timer); the driver's SET, RES and MAIN are not held back
    # KOVA: D 넣고 20초 동안 페달 자동 켜짐 안 함(두 길 한 타이머), 운전자 버튼은 그대로.
    self.drive_start_wait = DriveStartWait()
    self.drive_wait = True
    # KOVA kova_engagesound_1220 (janpoo 12/20 13:47:22 A): openpilot engaged already in this ignition session (note_engagement): the
    # first engagement keeps its engage sound on every path; not kept over a process restart (its first engagement keeps it too)
    # KOVA: 이번 시동에 이미 켜진 적 있음(첫 켜짐은 어느 길이든 소리) — 프로세스를 다시 띄우면 그 뒤 첫 켜짐도 소리.
    self.engaged_once = False
    # KOVA kova_lowspeedlead_1220: the setting '앞차 없이 켜는 속도' (km/h), read with the automatic cruise setting
    # KOVA kova_lowspeedlead_1220: 자동 크루즈 설정과 같이 읽음(시동마다·1초마다)
    self.no_lead_min_kph = NO_LEAD_DEFAULT_KPH
    self.min_speed_lead = False  # KOVA kova_minspeed_1227: '앞차 있어도 최저 속도 지킴', read with it (off = as before)
    # KOVA kova_engagesound_1220 (janpoo 12/20 14:14:39): the Tesla stock automatic cruise path (CarParams brand), and the alert
    # types each path leaves the sound out of. KOVA: 테슬라 순정 자동 크루즈 길 · 길마다 소리 뺄 알림 목록.
    self.tesla_stock = self.stock and cp.brand == "tesla"
    self.brake_alert_types = QUIET_TESLA_BRAKE_ALERT_TYPES if self.tesla_stock else QUIET_BRAKE_ALERT_TYPES
    self.engage_alert_types = QUIET_STOCK_ENGAGE_ALERT_TYPES if self.stock else QUIET_ENGAGE_ALERT_TYPES

  @property
  def resumes_on_pedal(self) -> bool:
    # the automatic engagement is on and pedal resume (panda flag set at the start) engages again
    return self.pedal is not None and self.requested

  def quiet_brake_disengage(self, cs, events, *, was_enabled: bool, enabled: bool) -> bool:
    """This step ended cruise by the brake pedal alone, with the automatic engagement on."""
    if self.tesla_stock:  # KOVA kova_engagesound_1220: the Tesla stock automatic cruise (no pedal resume there)
      return self._quiet_tesla_brake(cs, events, was_enabled=was_enabled, enabled=enabled)
    if not (self.resumes_on_pedal and was_enabled and not enabled and cs.brakePressed):
      return False
    # a fault at the same moment keeps every sound
    if events.contains(ET.IMMEDIATE_DISABLE) or events.contains(ET.SOFT_DISABLE):
      return False
    disables = {name for name in events.names if ET.USER_DISABLE in EVENTS.get(name, {})}
    return disables == {PEDAL_PRESSED}

  def _quiet_tesla_brake(self, cs, events, *, was_enabled: bool, enabled: bool) -> bool:
    """KOVA kova_engagesound_1220 (janpoo 12/20 14:14:39 '꺼질때도 소리도 현대기아처럼'): the brake alone ended TACC while the Tesla stock
    automatic cruise can turn it on again (the setting on now and DisengageOnAccelerator off - card lets the presses go then), as the
    Hyundai/Kia pedal resume above; the car's own cruise end (pcmDisable) of that moment counts as the brake's too.
    KOVA: 테슬라 — 자동 크루즈 켬·'악셀 때 끄기' 끔에서 브레이크만으로 꺼진 걸음(같은 걸음 고장 0, 끄는 사건 = pedalPressed·pcmDisable 만)."""
    if not (self.requested and not self.disengage_on_accelerator and was_enabled and not enabled and cs.brakePressed):
      return False
    if events.contains(ET.IMMEDIATE_DISABLE) or events.contains(ET.SOFT_DISABLE):
      return False
    disables = {name for name in events.names if ET.USER_DISABLE in EVENTS.get(name, {})}
    return bool(disables) and disables <= TESLA_BRAKE_DISABLES

  def quiet_automatic_engage(self, *, driver_enable: bool, was_enabled: bool, enabled: bool) -> bool:
    """This step engaged openpilot on comma's own request alone (no engage sound).

    driver_enable: the car events of this step had an enable of their own before the automatic request was added
    (the driver SET/RES release, buttonEnable; or pcmEnable): the driver's press wins and keeps the sound.
    KOVA kova_engagesound_1220 (janpoo 12/20 13:47:22 A): the first engagement of this ignition keeps it too."""
    return self.automatic_request and not driver_enable and not was_enabled and enabled and self.engaged_once

  def quiet_stock_engage(self, presses: tuple[int, int], car_enables, *, driver_buttons: bool, was_enabled: bool, enabled: bool,
                         now_ns: int) -> bool:
    """KOVA kova_engagesound_1220 (janpoo 12/20 13:47:22 A): on the stock automatic cruise path this step engaged openpilot on the car's
    cruise that came on just after comma's own press (no engage sound): pcmEnable the only enable of the car events, at most
    COMMA_PRESS_ENGAGE_NS after comma's last press, no driver press since it (presses = card's comma and driver press times) nor a
    driver cruise button in this step, and not the first engagement of this ignition. Any other engagement keeps the sound.
    KOVA: 콤마 누름 뒤 1.0 s 안 pcmEnable 하나만으로 켜짐 ∧ 그사이·이 걸음 운전자 누름 0 ∧ 첫 켜짐 아님 → 조용, 그 밖 소리."""
    if not (self.stock and not was_enabled and enabled and self.engaged_once):
      return False
    if set(car_enables) != {PCM_ENABLE} or driver_buttons:
      return False
    comma_ns, driver_ns = presses
    return comma_ns > 0 and 0 <= now_ns - comma_ns <= COMMA_PRESS_ENGAGE_NS and driver_ns < comma_ns

  def note_engagement(self, enabled: bool) -> None:
    """KOVA kova_engagesound_1220: after this step's sounds - openpilot engaged in this ignition session (the next engagements may be
    quiet). KOVA: 이 걸음 소리를 정한 뒤, 켜져 있으면 '이번 시동 켜진 적 있음'."""
    if enabled:
      self.engaged_once = True

  def brake_ended_cruise(self, cs, events, *, was_enabled: bool, enabled: bool) -> bool:
    """KOVA kova_laneturn_1231 (janpoo 12/31 07:08:47 'B'): a read only, for the brake wait of Lane Turn (engagement/pedal_resume.py
    BrakeWait) - this step ended cruise by the brake pedal alone on a car whose pedal resume engages again: the judgement of
    quiet_brake_disengage itself (the automatic engagement on with pedal resume, enabled before and not now, carState.brakePressed, no
    fault, the only disable event pedalPressed), the Tesla stock automatic cruise left out (no pedal resume there: its brake ends cruise).
    KOVA: 읽기만 — 조용한 브레이크 끌 판단 그대로(테슬라 순정 자동 크루즈 뺌), 기존 판단·상태 바꿈 0."""
    return not self.tesla_stock and self.quiet_brake_disengage(cs, events, was_enabled=was_enabled, enabled=enabled)

  def pedal_reads(self) -> tuple[bool, bool, bool]:
    """KOVA kova_laneturn_1231: a read only - (resumes_on_pedal, PedalResume.cancel_state, PedalResume.resume_pending()) after this step;
    a car without pedal resume (False, False, False). KOVA: 읽기만 — 페달 다시 켜기 차인가·취소 눌림 기억·다시 켜기 기다림."""
    if self.pedal is None:
      return False, False, False
    return self.resumes_on_pedal, self.pedal.cancel_state, self.pedal.resume_pending()

  def _read_preferences(self) -> None:
    """KOVA kova_lowspeedlead_1220: engagement.auto_cruise and engagement.auto_cruise_no_lead_speed from one values() of the store
    (the KovaParams file read once, as for the automatic cruise alone before). KOVA: 두 설정을 한 번 읽어서."""
    try:
      store = OnceValues(cached_values(self.params))
    except Exception:  # each reader then reads by itself and handles it as before
      store = None
    self.requested = read_auto_cruise(self.params, store)
    self.no_lead_min_kph = read_auto_cruise_no_lead_speed(self.params, store)
    self.min_speed_lead = read_auto_cruise_min_speed_lead(self.params, store)  # KOVA kova_minspeed_1227

  def _start_session(self, session: int, now_ns: int) -> None:
    self.session = session
    self._read_preferences()  # KOVA kova_lowspeedlead_1220: the automatic cruise and its '앞차 없이 켜는 속도' in one read
    self.next_preference_read = now_ns + PREFERENCE_POLL_NS
    try:
      prior = read_auto_engage_status()
      self.policy = AutoEngage(seen_session=prior is not None and prior["session"] >= session)
      # Reserve this session before the first opportunity to enable. A restarted
      # process may never issue a new automatic request for the same session.
      publish_auto_engage_status(session, now_ns, self.requested, "waiting", "waiting")
    except (OSError, TypeError, ValueError):
      self.policy = AutoEngage(seen_session=True)
    self.last_status = None
    self.panda_ready = False
    self.panda_ready_since = None
    self.startup.reset()
    self.engaged_once = False  # KOVA kova_engagesound_1220: a new ignition - its first engagement keeps the engage sound

  def update(self, cs, sm, events, *, initialized: bool, enabled: bool, now_ns: int, lateral_engaged: bool = False) -> bool:
    self.preparing = False
    self.automatic_request = False
    # every step, before anything can return: the gear alone (carrot: CS.gearShifter != drive fills the timer)
    # KOVA kova_rebootsteer_1222: the speed and canValid of this step too (the restart while driving, pedal_resume.ALREADY_DRIVING_MS)
    self.drive_wait = self.drive_start_wait.update(in_drive=cs.gearShifter == car.CarState.GearShifter.drive, now_ns=now_ns,
                                                   v_ego=cs.vEgo, can_valid=cs.canValid)
    device = sm["deviceState"]
    if (not sm.valid["deviceState"] or not sm.alive["deviceState"] or
        not 0 <= now_ns - sm.logMonoTime["deviceState"] <= 1_500_000_000 or
        not device.started or not 0 < device.startedMonoTime <= now_ns):
      if self.session:
        self.policy.locked = True
      return False
    if device.startedMonoTime != self.session:
      self._start_session(device.startedMonoTime, now_ns)
    elif now_ns >= self.next_preference_read:
      self._read_preferences()  # KOVA kova_lowspeedlead_1220
      self.next_preference_read = now_ns + PREFERENCE_POLL_NS
    self.startup.update(cs, sm, initialized=initialized, enabled=enabled, now_ns=now_ns)

    self.reads = StepReads(self.cp, sm, events, now_ns)
    request = False
    pedal_request = self.pedal is not None and self._update_pedal(cs, sm, events, initialized, enabled, now_ns)
    main_request = self.main is not None and self._update_main(cs, sm, events, initialized, enabled, now_ns)
    if self.stock:
      controls = sm["carControl"]
      fresh = fresh_message(sm, now_ns, "carControl")
      status = (("off", "off") if not self.requested else
                ("active" if fresh and controls.latActive else "paused", "active") if enabled else ("waiting", "waiting"))
    elif not self.supported:
      status = ("unsupported", "unsupported")
    elif not self.requested:
      status = ("off", "off")
    else:
      request, status = self._update_supported(cs, sm, events, initialized, enabled, now_ns, lateral_engaged)
      # the driver's MAIN press in the same step makes it the driver's engagement (the sound stays)
      self.automatic_request = bool((request or pedal_request) and not main_request)
      request = request or pedal_request or main_request
      if self.pedal is not None and not enabled and status == ("manualRequired", "manualRequired") and self.pedal.waiting():
        status = ("waiting", "waiting")
    # comma-wide, also with the automatic cruise off, locked or unsupported (janpoo 11/30 08:45); gone at the engagement
    self.preparing = self.startup.preparing and not (enabled or request)
    if status != self.last_status or now_ns - self.last_publish >= 1_000_000_000:
      try:
        publish_auto_engage_status(self.session, now_ns, self.requested, *status)
      except OSError:
        self.policy.locked = True
        self.automatic_request = False
        return False
      self.last_status = status
      self.last_publish = now_ns
    return request

  def _update_pedal(self, cs, sm, events, initialized: bool, enabled: bool, now_ns: int) -> bool:
    reads = self.reads
    authority = reads.pandas_fresh() and reads.authority()
    entry_ok = initialized and cs.canValid and reads.entry_unblocked()
    return self.pedal.update(PedalResumeInputs(
      now_ns=now_ns, enabled=enabled, driving=cs.gearShifter == car.CarState.GearShifter.drive and cs.canValid,
      cruise_available=cs.cruiseState.available, brake_pressed=cs.brakePressed, gas_pressed=cs.gasPressed,
      v_ego=cs.vEgo, v_ego_cluster=cs.vEgoCluster, a_ego=cs.aEgo, steering_angle_deg=cs.steeringAngleDeg,
      blinker=cs.leftBlinker or cs.rightBlinker, hold=cs.brakeHoldActive or cs.parkingBrake,
      cancel_pressed=any(button.type == ButtonType.cancel for button in cs.buttonEvents),
      set_resume_released=any(button.type in SET_RESUME_BUTTONS and not button.pressed for button in cs.buttonEvents),
      lead_distance=reads.lead_distance(), disengage_on_accelerator=self.disengage_on_accelerator,
      authority=authority, entry_ok=entry_ok,
      # after the end of "Getting Ready" (janpoo 11/30 09:01) and after the first 20 s in Drive (janpoo 12/07 19:13 A)
      comma_ready=self.startup.ready, drive_wait=self.drive_wait,
      no_lead_min_kph=self.no_lead_min_kph,  # KOVA kova_lowspeedlead_1220
      min_speed_lead=self.min_speed_lead,  # KOVA kova_minspeed_1227
    ))

  def _update_main(self, cs, sm, events, initialized: bool, enabled: bool, now_ns: int) -> bool:
    reads = self.reads
    authority = reads.pandas_fresh() and reads.authority()
    entry_ok = initialized and cs.canValid and reads.entry_unblocked()
    return self.main.update(MainCruiseInputs(
      now_ns=now_ns, enabled=enabled, driving=cs.gearShifter == car.CarState.GearShifter.drive and cs.canValid,
      cruise_available=cs.cruiseState.available, brake_pressed=cs.brakePressed, hold=cs.brakeHoldActive or cs.parkingBrake,
      main_pressed=any(button.type == ButtonType.mainCruise and button.pressed for button in cs.buttonEvents),
      main_released=any(button.type == ButtonType.mainCruise and not button.pressed for button in cs.buttonEvents),
      other_button=any(button.type in MAIN_START_OTHER_BUTTONS and button.pressed for button in cs.buttonEvents),
      authority=authority, entry_ok=entry_ok, comma_ready=self.startup.ready,
    ))

  def _update_supported(self, cs, sm, events, initialized: bool, enabled: bool, now_ns: int,
                        lateral_engaged: bool) -> tuple[bool, tuple[str, str]]:
    driving = cs.gearShifter == car.CarState.GearShifter.drive
    # lateral_engaged: always-on lateral before this step, so an LFA press now turns it off
    # a MAIN press that turns the cruise on (MAIN start) is not the driver turning it off
    main_on = self.main is not None and self.main.on_event
    manual_selection = any((button.type in MANUAL_SELECTION_BUTTONS and not (main_on and button.type == ButtonType.mainCruise)) or
                           (button.type == ButtonType.lkas and lateral_engaged)
                           for button in cs.buttonEvents)
    # driver monitoring is not looked at (janpoo 11/28 00:23): neither its state nor its messages; what selfdrived
    # itself raises from it (tooDistracted NO_ENTRY when monitoring is on) still blocks like a manual start
    reads = self.reads
    fresh = reads.services_fresh()
    authority = fresh and reads.authority()
    # a brake press disables an engaged openpilot as before; before the start it does not lock
    user_disable = events.contains(ET.USER_DISABLE) if enabled else contains_except(events, ET.USER_DISABLE, PEDAL_PRESSED)
    # The start-up of the system is not a fault: after ignition pandad sets the panda safety only some seconds after
    # card (7b4 11/30: CarParams 2.16 s, panda safety 8.45 s, its rx checks valid 9.36 s) and selfdrived raises
    # controlsMismatch (IMMEDIATE_DISABLE) meanwhile. A driver already in Drive then had the start locked until Park,
    # and only pedal resume engaged, 20 s after Drive (28.86 s, first press 3.86 s). Until selfdrived is initialized
    # and panda has run this safety with valid rx checks for PANDA_READY_NS, such events only block the entry (ready,
    # entry_ok, authority); from then on a fault locks as before.
    if not self.panda_ready:
      if initialized and fresh_message(sm, now_ns, "pandaStates") and panda_safety_ready(self.cp, sm["pandaStates"]):
        if self.panda_ready_since is None:
          self.panda_ready_since = now_ns
        self.panda_ready = now_ns - self.panda_ready_since >= PANDA_READY_NS
      else:
        self.panda_ready_since = None
    fault = events.contains(ET.IMMEDIATE_DISABLE) and self.panda_ready
    hard_stop = (manual_selection or (driving and (user_disable or fault)) or
                 (enabled and not authority))
    # any speed from a stop on (no 40 km/h floor, also at standstill, janpoo 11/27 23:12); the car minimum stays
    speed_ok = isfinite(cs.vEgo) and self.cp.minEnableSpeed <= cs.vEgo <= V_CRUISE_MAX * CV.KPH_TO_MS
    controls = sm["carControl"]
    # system conditions, stable for 1 s before the press (in any gear after Park): the system part is the one of the
    # comma start-up (system_ready; panda comes in through authority at the start), plus cruise available, no faults
    ready = (
      bool(initialized and cs.canValid and fresh) and cs.cruiseState.available
      and not (cs.accFaulted or cs.steerFaultTemporary or cs.steerFaultPermanent)
    )
    # moment conditions at the start itself, shortly after the press: a brake released just before the press
    # does not block it, and neither does the stopping plan of a car still at standstill once it rolls.
    # The driver steering does not block it either (janpoo 11/28 00:23): the start goes into the override state
    # like the accelerator, and the set speed starts at the current speed. A wheel turned 70 degrees or more, a
    # blinker and a lead too close for the speed (unless stopped) do, as for pedal resume (janpoo 11/30 09:01).
    entry_ok = (
      speed_ok
      and not (cs.brakePressed or cs.regenBraking or cs.brakeHoldActive or cs.parkingBrake)
      and not cs.buttonEvents
      and not (sm["longitudinalPlan"].shouldStop or sm["longitudinalPlan"].fcw)
      and not any(events.contains(event_type) for event_type in (
        ET.NO_ENTRY, ET.PRE_ENABLE, ET.SOFT_DISABLE,
      ))
      and not contains_except(events, ET.OVERRIDE_LONGITUDINAL, ACCELERATOR_OVERRIDE)
    )
    request = self.policy.request(AutoEngageInputs(
      now_ns=now_ns, parked=stopped_in_park(cs), stopped_off_drive=stopped_off_drive(cs),
      driving=driving and cs.canValid, ready=ready, entry_ok=entry_ok,
      authority=authority,
      gas_pressed=cs.gasPressed, manual_engage=events.contains(ET.ENABLE), hard_stop=hard_stop, enabled=enabled,
      # KOVA kova_lowspeedlead_1220: the first start takes the one rule of '앞차 없이 켜는 속도' too (vEgo, lead > 0)
      # KOVA kova_lowspeedlead_1220: 첫 켜짐도 같은 규칙
      accelerator_start_ok=accelerator_start_allowed(v_ego=cs.vEgo, v_ego_cluster=cs.vEgoCluster,
                                                     lead_distance=reads.lead_distance(),
                                                     blinker=cs.leftBlinker or cs.rightBlinker) and
                           no_lead_start_allowed(cs.vEgo * 3.6, lead_counts(reads.lead_distance() > 0, self.min_speed_lead),
                                                 self.no_lead_min_kph),  # KOVA kova_minspeed_1227: the lead through lead_counts
      steering_ok=not steering_blocks(cs.steeringAngleDeg), drive_wait=self.drive_wait,
    ))
    status = (("manualRequired", "manualRequired") if hard_stop else
              self.policy.statuses(enabled=enabled, lateral_active=fresh and controls.latActive, longitudinal_active=fresh and controls.longActive))
    if status == ("waiting", "waiting") and self.startup.preparing:
      status = ("preparing", "preparing")
    elif status == ("waiting", "waiting") and self.policy.driver_departed and not authority:
      status = ("awaitingAuthority", "awaitingAuthority")
    return request, status
