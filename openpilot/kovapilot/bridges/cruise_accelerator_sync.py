from opendbc.car.structs import car
from opendbc.car.tesla.stock_set_speed_tick import ABOVE_KPH, tesla_set_speed_tick_enabled  # KOVA kova_teslatick_1219
from openpilot.common.constants import CV
from openpilot.kovapilot.longitudinal.cluster_speed import cluster_speed
from openpilot.kovapilot.longitudinal.cluster_speed import pcm_set_speed_on_cluster  # KOVA kova_teslasyncfix_1226
from openpilot.kovapilot.longitudinal.cruise_accelerator_sync import CruiseAcceleratorSync
from openpilot.kovapilot.longitudinal.road_limit_sync import SET_EPS_KPH  # KOVA kova_teslalimitaccel_1220
from openpilot.selfdrive.car.cruise import IMPERIAL_INCREMENT, VCruiseHelper, V_CRUISE_MAX


ButtonType = car.CarState.ButtonEvent.Type
CRUISE_BUTTONS = (ButtonType.accelCruise, ButtonType.decelCruise, ButtonType.cancel, ButtonType.mainCruise,
                  ButtonType.setCruise, ButtonType.resumeCruise, ButtonType.gapAdjustCruise)


def stopped_or_braking(CS) -> bool:
  """The car stands or is braked (brake pedal, regen, brake hold, parking brake): the set speed syncs do nothing then
  (also the road speed limit sync, kova_limitsync_1203)."""
  return bool(CS.standstill or CS.cruiseState.standstill or CS.brakePressed or CS.regenBraking or CS.brakeHoldActive or
              CS.parkingBrake)


class CruiseAcceleratorSyncBridge:
  def __init__(self, cruise: VCruiseHelper):
    self.cruise = cruise
    self.policy = CruiseAcceleratorSync()
    self.held_buttons: set[int] = set()
    # the current accelerator press has not been joined by a cruise button
    self.press_without_buttons = False
    self.gas_prev = False
    self.engaged_prev = False
    # cruise engaged while the accelerator press is still held (first start, pedal resume, or SET/RES)
    self.engaged_on_press = False
    # KOVA kova_teslatick_1219 (janpoo 12/19 17:19:10 '1. A', 17:27:18 '추천대로 진행해봐'): on the Tesla whose panda flag is set this
    # start (opendbc tesla/stock_set_speed_tick.py) the sync target above the TACC number is held here (tesla_target_kph) and goes to the car
    # as carState.vCruise and vCruiseCluster (apply_tesla_target -> hudControl.setSpeed), the car controller raises the TACC number
    # toward it one wheel tick at a time. KOVA: 테슬라(그 시동 비트) = TACC 위 동기화 목표를 여기 들고, carcontroller 가 휠 한 칸씩 올림.
    self.tesla_tick = tesla_set_speed_tick_enabled(cruise.CP)
    self.tesla_target_kph: float | None = None
    self.tesla_tacc_prev: float | None = None
    self.tesla_release_count: int | None = None
    # KOVA kova_teslalimitaccel_1220 (janpoo 12/20 20:09:39 'A', 20:22:58 '진행해'): under a road limit target (card's limit_kph = last
    # step's comma target under the TACC number) this step's sync target, for the road limit target (RoadLimitTarget.target accel_kph):
    # at or under the TACC number it is the comma target only (no tick), over it also the held target (the ticks) as before.
    # KOVA kova_teslalimitaccel_1220: 제한 목표 밑에서 밟은 속도(이 걸음) — TACC 밑이면 콤마 목표만, 위면 휠 올림 목표도.
    self.tesla_limit_press_kph: float | None = None

  def accelerator_alone(self, CS) -> bool:
    """On the step openpilot engages (CS from that step): the accelerator is held and no cruise button joined the press.

    Such an engagement (first start or pedal resume) takes its set speed from longitudinal/resume_set_speed.py (the
    current speed, or the kept set speed when lower; janpoo 11/30 19:09), and then the held pedal raises it
    (janpoo 11/27 23:12)."""
    return bool(CS.gasPressed and self.press_without_buttons and not self.held_buttons)

  def update(self, CS, CC, *, inputs_valid: bool, cruise_engaged: bool, enabled: bool, stock_shadow: bool,
             disengage_on_accelerator: bool, is_metric: bool, tick=None, limit_kph: float | None = None) -> float | None:
    stock = self.cruise.CP.pcmCruise
    tesla_tick = stock and self.tesla_tick  # KOVA kova_teslatick_1219
    manual_input = bool(self.held_buttons)
    for button in CS.buttonEvents:
      button_type = button.type.raw
      if button_type in CRUISE_BUTTONS:
        manual_input = True
        if button.pressed:
          self.held_buttons.add(button_type)
        else:
          self.held_buttons.discard(button_type)

    if CS.gasPressed and not self.gas_prev:
      self.press_without_buttons = not manual_input
    elif not CS.gasPressed or manual_input:
      self.press_without_buttons = False
    if not CS.gasPressed or not cruise_engaged or manual_input:
      self.engaged_on_press = False
    elif not self.engaged_prev and not stock:
      # also when a SET/RES press engaged with the pedal held: the set speed follows the pedal (janpoo 11/27 23:12)
      self.engaged_on_press = True
    self.gas_prev = CS.gasPressed
    self.engaged_prev = cruise_engaged
    if self.engaged_on_press:
      self.policy.allow_held_press()

    if tesla_tick:
      # KOVA kova_teslatick_1219: the Tesla TACC raised by the car controller's wheel ticks (the setting, openpilot longitudinal)
      mode_allowed = enabled and CS.cruiseState.enabled and not CC.cruiseControl.cancel
    elif stock:
      mode_allowed = stock_shadow and CS.cruiseState.enabled and not CC.cruiseControl.cancel
    else:
      mode_allowed = enabled and self.cruise.CP.openpilotLongitudinalControl

    eligible = (mode_allowed and inputs_valid and cruise_engaged and not disengage_on_accelerator and
                CS.cruiseState.available and not stopped_or_braking(CS) and not CS.accFaulted and
                not (manual_input or CS.buttonEnable or CC.cruiseControl.resume))
    step_kph = 1.0 if is_metric else CV.MPH_TO_KPH
    set_speed_kph = self.cruise.v_cruise_cluster_kph if stock else self.cruise.v_cruise_kph
    tacc_kph, under_limit = set_speed_kph, False  # KOVA kova_teslalimitaccel_1220
    self.tesla_limit_press_kph = None
    if tesla_tick:
      set_speed_kph = self._tesla_follow(CS, eligible, set_speed_kph, step_kph, tick)
      # KOVA kova_teslalimitaccel_1220 (janpoo 12/20 20:09:39 'A'): with a road limit target under the TACC number (none held: card drops a
      # held one under a road limit target) the sync's set speed is that comma target, so a press over it counts as on Hyundai/Kia.
      # KOVA kova_teslalimitaccel_1220: 도로 제한 목표(TACC 밑)가 있으면 정책 설정 속도 = 그 콤마 목표(그 사이 누름도 봄).
      under_limit = limit_kph is not None and self.tesla_target_kph is None
      if under_limit:
        set_speed_kph = min(set_speed_kph, limit_kph)
    target_kph = self.policy.update(
      eligible=eligible,
      can_arm=stock or CC.longActive,
      pressed=CS.gasPressed,
      speed_kph=CS.vEgo * CV.MS_TO_KPH,
      release_speed_kph=(CS.vEgoCluster if stock else cluster_speed(CS)) * CV.MS_TO_KPH,
      set_speed_kph=set_speed_kph,
      step_kph=step_kph,
      max_speed_kph=V_CRUISE_MAX,
    )
    if target_kph is not None:
      if tesla_tick:
        if under_limit:
          # KOVA kova_teslalimitaccel_1220: the road limit target goes up to it this step (at or over the TACC number it is gone)
          self.tesla_limit_press_kph = target_kph
        if not under_limit or target_kph > tacc_kph + ABOVE_KPH:
          # KOVA kova_teslatick_1219: hold it (above the TACC number and the held one); the next steps see it as the set speed (ours)
          self.tesla_target_kph = target_kph
        # KOVA kova_teslalimitaccel_1220: at the TACC number (not held) the road limit target is gone, the next set speed is the TACC number
        reached = under_limit and tacc_kph - SET_EPS_KPH <= target_kph <= tacc_kph + ABOVE_KPH
        self.policy.follow_setpoint(tacc_kph if reached else target_kph, step_kph)
        return None
      if stock:
        return target_kph
      if not is_metric:
        # Match VCruiseHelper's imperial grid so a subsequent long SET/RES press advances correctly.
        target_kph = round(target_kph * CV.KPH_TO_MPH) * IMPERIAL_INCREMENT
      target_kph = round(target_kph, 1)
      if target_kph > self.cruise.v_cruise_kph:
        self.cruise.v_cruise_kph = self.cruise.v_cruise_cluster_kph = target_kph
        # while the pedal is still held the set speed keeps following; this change is ours, not the driver's
        self.policy.follow_setpoint(self.cruise.v_cruise_kph, step_kph)
    return None

  def _tesla_follow(self, CS, eligible: bool, tacc_kph: float, step_kph: float, tick) -> float:
    """KOVA kova_teslatick_1219: the held target before this step's sync - released when the sync is not eligible (TACC or openpilot off,
    the setting off, brake, ...), not in Drive, the TACC number at or above it, the TACC number down (the driver), or the car controller
    gave it up or saw the driver's wheel (its release_count). The TACC number moving up toward it is ours: the sync sees the higher of
    the two as its set speed, so it does not end the accelerator press. Returns that set speed for the sync.
    KOVA kova_teslatick_1219: 든 목표 풀기(동기화 안 됨·D 아님·TACC ≥ 목표·TACC 내려감·carcontroller 가 풀거나 운전자 휠) —
    TACC 가 목표 쪽으로 오르는 것은 우리 것."""
    count = getattr(tick, "release_count", None)
    released = count is not None and self.tesla_release_count is not None and count != self.tesla_release_count
    self.tesla_release_count = count
    tacc_down = self.tesla_tacc_prev is not None and tacc_kph < self.tesla_tacc_prev - 0.05
    tacc_moved = self.tesla_tacc_prev is not None and abs(tacc_kph - self.tesla_tacc_prev) > 0.05
    self.tesla_tacc_prev = tacc_kph
    held = self.tesla_target_kph
    if held is not None and (not eligible or released or tacc_down or CS.gearShifter != car.CarState.GearShifter.drive or
                             tacc_kph >= held - ABOVE_KPH):
      if tacc_moved and not (released or tacc_down) and tacc_kph >= held - ABOVE_KPH:
        self.policy.follow_setpoint(tacc_kph, step_kph)  # our tick reached it (or a step of 5 went above): still ours
      self.tesla_target_kph = held = None
    return tacc_kph if held is None else max(tacc_kph, held)

  def apply_tesla_target(self, CS) -> None:
    """KOVA kova_teslatick_1219: after card set carState.vCruise and vCruiseCluster (before the road limit target lowers them): the held
    target, if any, for the planner and hudControl.setSpeed (the car controller's ticks). KOVA: 든 목표를 계획기·hudControl 로."""
    if self.tesla_target_kph is not None:
      # KOVA kova_teslasyncfix_1226 (janpoo 12/26 10:30:24 message 1586194440807252052 '추천대로 적용해줘' = decision 2 B):
      # the held target is a cluster number (the
      # release speed is carState.vEgoCluster, the cluster number on Tesla now, and TACC is one): the planner's speed through the
      # same ratio as the TACC number (VCruiseHelper.planner_v_cruise_kph), vCruiseCluster (hudControl.setSpeed: the wheel ticks
      # against TACC) as it is. KOVA kova_teslasyncfix_1226: 든 목표 = 계기판 숫자 → 계획기는 같은 비율(바퀴), vCruiseCluster(휠 칸)는 그대로
      planner_kph = (self.cruise.cluster_ratio.planner_kph(self.tesla_target_kph) if pcm_set_speed_on_cluster(self.cruise.CP)
                     else self.tesla_target_kph)  # KOVA kova_teslasyncfix_1226
      CS.vCruise = max(float(CS.vCruise), planner_kph)
      CS.vCruiseCluster = max(float(CS.vCruiseCluster), self.tesla_target_kph)

  def drop_tesla_target(self) -> None:
    """KOVA kova_teslatick_1219: a road limit target below the TACC number owns the comma target: no accelerator sync target is kept
    for when it ends. KOVA: 도로 제한 목표가 있으면 동기화 목표는 버림(끝난 뒤 늦게 올리지 않게).
    KOVA kova_teslalimitaccel_1220: a press over the comma target raises the road limit target instead (tesla_limit_press_kph) - over the
    TACC number it is gone and the held target stays, so this drops only a target held when a lowered limit target comes (as before).
    KOVA kova_teslalimitaccel_1220: 콤마 목표 위 누름은 제한 목표를 올림(TACC 위면 제한 목표 없음 → 안 버림), 새로 낮춘 제한 목표 때만 버림."""
    self.tesla_target_kph = None
