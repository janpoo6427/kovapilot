"""KOVA addon for selfdrive/selfdrived/selfdrived.py: what selfdrived adds for kovapilot, as a mixin of the stock SelfdriveD class.

The stock selfdrived keeps `class SelfdriveD(SelfdriveDAddon)` and the calling lines marked # KOVA: our state after its
StateMachine (_kova_init), the dashcam hold before the dashcam return, our driver monitoring switch (_kova_dm_disabled), the
belt and door inputs of the car events, our lane change events (_kova_lane_change), the steering yield and panda checks
(_kova_panda_events), the cached readers (not_running, radar_fault), the angle hold saturation (_kova_steer_saturated), the
IONIQ 9 stock camera collision warning as comma's fcw (_kova_stock_fca), the
lead go alert (_kova_lead_go), our gap levels (update_personality), the carState time and panda steps in data_sample, the
quiet alerts, our selfdriveState fields and the automatic engagement around the state machine in step. Same code and order
as when it was inside selfdrived.py; a SelfdriveD made without __init__ (the tests) finds the class defaults below.
KOVA: selfdrived 우리 몸통(믹스인) — 순정 selfdrived.py 는 가져오기 + 부르는 줄만.
"""
import os
import time

import openpilot.cereal.messaging as messaging

from openpilot.cereal import custom, log
from opendbc.car.structs import car
from openpilot.common.realtime import DT_CTRL
from openpilot.common.swaglog import cloudlog
from openpilot.kovapilot.longitudinal.front_green import FRONT_GREEN_PROCESS  # KOVA kova_tlgreen_1230
from openpilot.kovapilot.bridges.always_lateral_runtime import AlwaysLateralRuntime
from openpilot.kovapilot.bridges.auto_cruise_press import AutoCruisePressReader, driver_buttons  # KOVA kova_engagesound_1220
from openpilot.kovapilot.bridges.auto_engage_runtime import (QUIET_BRAKE_ALERT_TYPES, QUIET_ENGAGE_ALERT_TYPES, AutoEngageRuntime,
                                                             without_brake_sounds, without_engage_sound)
from openpilot.kovapilot.bridges.driver_monitoring import monitoring_is_disabled
from openpilot.kovapilot.bridges.steer_stop_warning import SteerStopWarning, end_stop_alerts  # KOVA kova_steerfix_1223, 1223c
from openpilot.kovapilot.bridges.lead_go_alert import LeadDepartedAlert  # KOVA kova_leadalert_1223: '앞차 출발' 은 못 따라갔을 때만
from openpilot.kovapilot.lateral.auto_lane_change import lane_change_blocked_alert
from openpilot.kovapilot.longitudinal.launch_profile import LeadGoState, lead_go_event  # KOVA kova_leadgo_1207: 앞차 떠남 알림
from openpilot.kovapilot.models.small_first import small_model_first_running  # KOVA kova_smallfirst_1217
from openpilot.kovapilot.vehicle.stock_fca_beep import stock_fca_fcw  # KOVA kova_fcabeep_1230: IONIQ 9 stock camera collision warning
from openpilot.kovapilot.models.big_model_park_hold import BigModelParkHold, drop_event, panda_ignition_off, parked_still  # KOVA kova_offalert_1222
from openpilot.kovapilot.bridges.steer_yield import steer_yield_alert, steer_yield_frames  # KOVA kova_teslasoftovimpl_1211
from openpilot.kovapilot.config.longitudinal_personality import (CruiseGapLevels, clamp_personality, get_longitudinal_personality,
                                                              normalize_longitudinal_personality)
from openpilot.kovapilot.config.parked_setting import stopped_in_park
from openpilot.kovapilot.engagement.settings_not_applied import boot_settings_not_applied  # KOVA kova_kovaweb_1216_fix3b (D9 A)
from openpilot.kovapilot.engagement.restart_car import restart_car_alerts, restart_car_needed  # KOVA kova_seltosrestart_1225
from openpilot.kovapilot.engagement.radar_restart import RadarRestart, restart_alerts  # KOVA kova_palimoved_1228
from openpilot.kovapilot.engagement.pedal_resume import CRUISE_OFF, BrakeWait  # KOVA kova_laneturn_1231: the cruise state of Lane Turn
from openpilot.kovapilot.engagement.park_cancel_hold import (DASHCAM_MODE_PARAM, ParkCancelHold, ParkCancelHoldInputs,
                                                             dashcam_mode_after_hold)
from openpilot.selfdrive.controls.lib.latcontrol_angle import angle_held_at_limit, get_angle_hold_limit, steer_saturated_alert
from openpilot.selfdrive.selfdrived.alertmanager import set_offroad_alert
from openpilot.selfdrive.selfdrived.events import ET, EVENTS

# KOVA kova_up10_1215 5부 B: our fields of modelV2, longitudinalPlan and driverMonitoringState arrive just before each; selfdrived reads them
# but checks only those (they are left out of its commIssue checks, so these add no new reason to disengage)
KOVA_CHECKED_WITH = ['kovaModelMeta', 'kovaLongitudinalPlan', 'kovaDriverMonitoring']

REPLAY = "REPLAY" in os.environ
SIMULATION = "SIMULATION" in os.environ

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection
EventName = log.OnroadEvent.EventName
ButtonType = car.CarState.ButtonEvent.Type
OpenpilotState = log.SelfdriveState.OpenpilotState  # KOVA kova_steerfix_1223

# KOVA kova_lcfix_1203 (cruise fault B, janpoo 12/03 09:27): with openpilot longitudinal engaged, a fresh pandaStates (sent
# after the carState of the engagement) without controlsAllowed for this many steps ends cruise at once (cruiseDisabled,
# cruise only: always-on steering keeps steering), instead of controlsMismatch after 200 steps (2 s). Drive 000007cf
# segment 78: panda blocked our SCC_CONTROL from 4729.639 s (pandaStates 0 at 4729.657 s) and the car set TCS ACCEnable 3
# (accFaulted, 'Cruise Fault: Restart the Car') at 4730.137 s, 0.48 s later, while we still thought we were engaged.
# The steps leave the normal end first: at the brake press of 4722.06 s the pandaStates 0 came 0.002 s before the
# carState with brakePressed (pedalPressed ends it quietly in that step).
# KOVA: 켜져 있는데 판다가 허락 0이면(켠 뒤에 온 판다 상태로 5번 잇따라) 2초 기다리지 않고 바로 가감속을 끔. 조향은 그대로.
PANDA_DISALLOWED_STEPS = 5


def car_cruise_without_openpilot(CS, enabled: bool) -> bool:
  """KOVA kova_cpufix_1203 (B, janpoo 12/03 08:13, like carrot): the car's cruise is on while openpilot is off.
  The stock check also counted every step of openpilot longitudinal (pcmCruise False) while engaged, where the car's
  cruise state is our own request coming back (Hyundai TCS ACC_REQ), so cruiseMismatch was logged on every drive after
  6 s. The 6 s, the event and its (absent) alert stay as they are.
  KOVA: 차 크루즈는 켜져 있는데 우리는 꺼져 있을 때만 셈(6초·이벤트 이름 그대로)."""
  return bool(CS.cruiseState.enabled and not enabled)


def _ignored_safety_modes():
  from openpilot.selfdrive.selfdrived.selfdrived import IGNORED_SAFETY_MODES  # the stock constant (read once selfdrived is loaded)
  return IGNORED_SAFETY_MODES


class SelfdriveDAddon:
  # KOVA kova_cpufix_1203 (A1, janpoo 12/03 08:13): what update_events reads from managerState (2 a second), radarState
  # (20 a second) and pandaStates (10 a second) is looked at again only when SubMaster has a new message (a new reader
  # object); in between it is the same message, so the same values. The parameters (Params) are still read every time.
  # KOVA: 프로세스 목록·레이더 오류·판다 비교는 새 메시지가 왔을 때만 다시 봄(값은 전과 같음).
  _manager_state_msg = None
  _not_running_names: set[str] | frozenset[str] = frozenset()
  _radar_state_msg = None
  _radar_fault = False
  _panda_states_msg = None
  _panda_checks: tuple = ()
  # KOVA kova_lcfix_1203 (PANDA_DISALLOWED_STEPS); also set in __init__
  panda_disallowed_steps = 0
  car_state_mono = 0
  engaged_mono = 0
  # KOVA kova_cancel5sfix_1204 (update_dashcam_hold); also set in __init__
  dashcam_hold: ParkCancelHold | None = None
  dashcam_mode = False
  dashcam_mode_saved = False
  # KOVA kova_leadgo_1207 (janpoo 12/07 21:03:20 D, 21:15:15 승인): longitudinalPlan.kovaLeadGo of the step before (update_events)
  # KOVA: 앞차 떠남 칸의 앞 걸음 값
  lead_go_prev = LeadGoState.none
  # KOVA kova_teslasoftovimpl_1211 (janpoo 12/11 18:44:20 '3.A'): carState steps in a row of the steering pause with comma steering (update_events)
  # KOVA: 쉼·콤마 조향이 이어진 걸음 수
  steer_yield_frames = 0
  # KOVA kova_up10_1215 7부 (#39566): the raw LongitudinalPersonality param params_thread saw last (also set in __init__)
  _personality_param = None
  # KOVA kova_kovaweb_1216_fix3b (janpoo 12/16 D9 A): this boot's reserved settings were not applied - driving assistance refused (read once
  # in _kova_init). KOVA: 설정 반영 실패 부팅(시작 때 한 번 읽음)
  settings_not_applied = False
  # KOVA kova_smallfirst_1217 (janpoo 12/17 08:08:24 D1, D4): the small model first switch (read once in _kova_init, also set there) and
  # whether its small model was seen running while ChestnutLoading is set (from then on not loading, for this selfdrived)
  # KOVA: 작은 모델 먼저 스위치(시작 때 한 번) · 그 작은 모델이 도는 것을 봤나
  small_first_on = False
  small_first_running = False
  # KOVA kova_engagesound_1220 (janpoo 12/20 13:47:22 A): the car events' own enables of this step (_kova_before_state) and card's
  # automatic cruise press times (the stock automatic cruise path only, made in _kova_init). KOVA: 이 걸음 차 사건의 켜기 · card 누름 시각
  car_enables: frozenset = frozenset()
  auto_cruise_press: AutoCruisePressReader | None = None
  # KOVA kova_offalert_1222 (janpoo 12/22 19:47:46 '4.A'): the wait of a big model failure in Park for the ignition off (update_events,
  # made in _kova_init; a SelfdriveD made without __init__ has none = the stock alert as it is). KOVA: P 에서 큰 모델 실패는 시동 꺼짐을 기다림
  big_model_park_hold: BigModelParkHold | None = None
  # KOVA kova_steerfix_1223 (janpoo 12/23 07:47:24 '2. A'): the one rule for a comma steering stop (made in _kova_init; a SelfdriveD made
  # without __init__ has none = no rule) and the cruise state before this step's state machine (_kova_before_state)
  # KOVA: 콤마 조향 멈춤 한 규칙(_kova_init 에서 만듦) · 이번 걸음 상태 기계 전 크루즈 상태
  steer_stop: SteerStopWarning | None = None
  kova_state_before = None
  # KOVA kova_leadalert_1223 (janpoo 12/23 19:02:35 · 19:21:14 'B'): the 'Lead Car Departed' rule (made in _kova_init; a SelfdriveD made
  # without __init__ has none = the alerts of lead_go_event as before) and the vEgo of this step's carState (data_sample, with its time)
  # KOVA kova_leadalert_1223: '앞차 출발' 규칙(_kova_init 에서 만듦, 없으면 옛 알림 그대로) · 이번 걸음 carState 의 vEgo
  lead_departed: LeadDepartedAlert | None = None
  car_state_v_ego = 0.0
  # KOVA kova_seltosrestart_1225 (janpoo 12/25 11:40:46 · 11:52:27 '추천대로' — 정할 것 9 A·10 A·11 A): this start's KovaObdMuxSkip record asks
  # for a restart (read once in _kova_init; a SelfdriveD made without __init__ has none = "Getting Ready" as it is)
  # KOVA kova_seltosrestart_1225: OBD 쉼을 새로 저장한 시동 = 'Getting Ready' 자리에 "Restart the Car"(시작 때 한 번 읽음)
  restart_car = False
  # KOVA kova_palimoved_1228 (janpoo 12/28 14:31:34 '3.A', 15:15:10 '차량을 한정짓지마'): this start's radar check newly kept 'moved' (made in
  # _kova_init; a SelfdriveD made without __init__ has none = the alerts as they are). KOVA: 이 시동 레이더 확인이 '옮겨짐'을 새로 저장했나
  radar_restart: RadarRestart | None = None
  # KOVA kova_laneturn_1231 (janpoo 12/31 07:08:47 글 1587955641354293329 'B'): the cruise state Lane Turn looks at (kovaSelfdriveState.laneTurnCruise)
  # of this step and its brake wait (made at the first step; a SelfdriveD made without __init__ makes it then too)
  # KOVA kova_laneturn_1231: Lane Turn 이 보는 이 걸음 크루즈 상태 · 브레이크 대기(첫 걸음에 만듦)
  lane_turn_cruise = CRUISE_OFF
  lane_turn_brake_wait: BrakeWait | None = None
  lane_turn_failed = False

  def _kova_init(self) -> None:
    """Right after the stock StateMachine (as these were in SelfdriveD.__init__)."""
    self.panda_disallowed_steps = 0  # PANDA_DISALLOWED_STEPS
    self.car_state_mono = 0  # logMonoTime of the carState of this step
    self.engaged_mono = 0  # logMonoTime of the carState of the step that engaged
    self.angle_hold_limit = get_angle_hold_limit(self.CP)
    self.gap_levels = CruiseGapLevels(self.params, self.CP.carFingerprint)
    self.personality = clamp_personality(get_longitudinal_personality(self.params), self.gap_levels.levels)
    self.dm_disabled_prev = False
    self.auto_engage = None if REPLAY or SIMULATION else AutoEngageRuntime(self.CP, self.params)
    # KOVA kova_minspeed_1227: + the Params for '항시 조향 최저 속도' (the runtime reads it once a second). KOVA: 1초마다 읽음
    self.always_lateral = None if self.CP.passive else AlwaysLateralRuntime(self.CP, self.params)
    # KOVA kova_cancel5sfix_1204: the dashcam mode this session started with (card read the same value) and its hold
    self.dashcam_mode = self.params.get_bool(DASHCAM_MODE_PARAM)
    self.dashcam_mode_saved = False
    self.dashcam_hold = None if REPLAY or SIMULATION else ParkCancelHold()
    # KOVA kova_kovaweb_1216_fix3b (janpoo 12/16 D9 A, 12/17 00:48:25 '추천대로해'): read once at the start (selfdrived starts after
    # manager_init's boot apply): a boot whose reserved settings were not applied refuses driving assistance - kovaSettingsNotApplied every
    # step (_kova_before_state); no apply journal (replay, tests, a PC, a finished apply): False (engagement/settings_not_applied.py)
    self.settings_not_applied = boot_settings_not_applied(self.params)
    # KOVA kova_smallfirst_1217: read once at the start, like modeld (the next start takes a change)
    self.small_first_on = small_model_first_running(self.params)
    self.small_first_running = False
    # KOVA kova_engagesound_1220: card's press times, read without waiting on the stock automatic cruise path only
    self.car_enables = frozenset()
    self.auto_cruise_press = AutoCruisePressReader() if self.auto_engage is not None and self.auto_engage.stock else None
    # KOVA kova_offalert_1222: a big model failure in Park waits for the ignition off (models/big_model_park_hold.py)
    self.big_model_park_hold = BigModelParkHold()
    # KOVA kova_steerfix_1223: the comma steering stop rule (bridges/steer_stop_warning.py); a dashcam (passive) does not steer
    self.steer_stop = None if self.CP.passive else SteerStopWarning()
    # KOVA kova_leadalert_1223 (janpoo 12/23 19:02:35 · 19:21:14 'B'): 'Lead Car Departed' only when the car did not start with the lead
    # (bridges/lead_go_alert.py) / '앞차 출발' 은 떠남 칸이 3초 이어지고 그동안 서 있을 때만, '앞차 따라 출발' 은 안 띄움
    self.lead_departed = LeadDepartedAlert()
    self.car_state_v_ego = 0.0
    # KOVA kova_seltosrestart_1225: read once at the start, after CarParams (card put the restart field in or took it out before that)
    self.restart_car = restart_car_needed(self.params)
    # KOVA kova_palimoved_1228: card's radar check record, read now and once a second until this start's check wrote it (at most 30 s
    # after panda took the car safety mode), then never again. KOVA: 지금 한 번 + 1초마다, 이 시동 확인이 쓰면(늦어도 차 모드 뒤 30초) 끝
    self.radar_restart = RadarRestart(self.CP, self.params)

  def _kova_small_first_loading(self, loading: bool) -> bool:
    """KOVA kova_smallfirst_1217 (janpoo 12/17 08:08:24 D1, D4): ChestnutLoading as update_events takes it. With the small model first
    switch on, modeld keeps ChestnutLoading set until the big model takes over (the screen), while its small model already sends
    modelV2: once that small model modelV2 is seen alive this selfdrived counts it as not loading - bigModelLoading no longer blocks
    the entry and the checks the load holds back (commIssue, modeldLagging, localizer) come back after the stock 5 s, as after a
    stock load; a later modelV2 loss is then a comm issue as at any time. Off: ChestnutLoading as it is.
    KOVA: 켜면 작은 모델 modelV2 가 살아 들어온 뒤로는 '불러오는 중 아님' — 진입 안 막고 5초 뒤 modeldLagging 등 다시 봄. 끄면 그대로."""
    if not self.small_first_on:
      return loading
    if (loading and not self.small_first_running and self.sm.seen['modelV2'] and self.sm.alive['modelV2'] and
        not self.sm['modelV2'].big):
      self.small_first_running = True
      cloudlog.event("kova_smallfirst", phase="selfdrived_small_running", error=True)
    return loading and not self.small_first_running

  def _kova_big_model_park_hold(self, CS) -> None:
    """KOVA kova_offalert_1222 (janpoo 12/22 11:22:37 '3. A', 19:47:46 '4.A'): right after the stock bigModelFailed of a new failure
    (update_events, before the HW checks count their events). In Park, standing still and not engaged the failure waits up to
    PARK_OFF_WAIT_S for the panda ignition: while it is off the event is taken out (the car is being turned off); still on after the
    wait, or on again, it comes then, once, as the stock one; out of Park, moving or engaged it stays as it is
    (models/big_model_park_hold.py). KOVA: P·서 있음·안 켜짐에서 큰 모델 실패면 판다 시동을 0.5 s 봄 — 꺼져 있으면 경고를 빼고,
    0.5 s 지나도(또는 다시) 켜져 있으면 그때 한 번 냄. P 아님·움직임·켜짐은 그대로."""
    hold = self.big_model_park_hold
    if hold is None:
      return
    failed_now = EventName.bigModelFailed in self.events.names
    if not (failed_now or hold.holding):
      return
    drop, add = hold.step(failed_now, parked_still(CS) and not self.enabled, panda_ignition_off(self.sm), time.monotonic())
    if drop:
      drop_event(self.events, EventName.bigModelFailed)
    if add:
      self.events.add(EventName.bigModelFailed)

  def _kova_big_model_park_hold_hw(self) -> None:
    """KOVA kova_offalert_1222: the stock soft disable bigModelFailed of the HW checks is taken out too while the wait above holds the
    failure (with modelV2 gone while the big model was on it comes every step). KOVA: 기다리는 동안은 HW 칸의 큰 모델 실패도 뺌."""
    hold = self.big_model_park_hold
    if hold is not None and hold.holding:
      drop_event(self.events, EventName.bigModelFailed)

  def _kova_dm_disabled(self) -> bool:
    dm_disabled = monitoring_is_disabled(self.sm)
    if dm_disabled and not self.dm_disabled_prev:
      set_offroad_alert("Offroad_DriverMonitoringUncertain", False)
      self.dm_uncertain_alerted = False
    self.dm_disabled_prev = dm_disabled
    return dm_disabled

  def _kova_car_event_args(self) -> tuple:
    # KOVA: the belt and door events depend on openpilot steering, cruise engaged or always-on lateral on (janpoo 11/30)
    steering_engaged = self.enabled or (self.always_lateral is not None and self.always_lateral.engaged)
    return steering_engaged, self.enabled

  def _kova_lane_change(self, CS) -> None:
    """The stock lane change events with our automatic lane change (returning, waiting, edge lane) and blind spot judgement."""
    auto_lane_change = self.sm['kovaModelMeta'].kovaAutoLaneChange  # KOVA kova_up10_1215 5부 B: our modelV2.meta fields
    if auto_lane_change == custom.KovaAutoLaneChange.returning:
      self.events.add(EventName.autoLaneChange)
    elif self.sm['modelV2'].meta.laneChangeState == LaneChangeState.preLaneChange:
      direction = self.sm['modelV2'].meta.laneChangeDirection
      if lane_change_blocked_alert(CS, self.sm['modelV2'].meta, self.sm['kovaModelMeta']):
        self.events.add(EventName.laneChangeBlocked)
      elif auto_lane_change != custom.KovaAutoLaneChange.none:
        self.events.add(EventName.autoLaneChange)
      else:
        if direction == LaneChangeDirection.left:
          self.events.add(EventName.preLaneChangeLeft)
        else:
          self.events.add(EventName.preLaneChangeRight)
    elif self.sm['modelV2'].meta.laneChangeState in (LaneChangeState.laneChangeStarting,
                                                    LaneChangeState.laneChangeFinishing):
      self.events.add(EventName.laneChange)

  def _kova_panda_events(self, CS) -> None:
    """The steering yield alert, then the stock panda checks (once per pandaStates message), then our panda steps."""
    # KOVA kova_teslasoftovimpl_1211 (janpoo 12/11 18:44:20 '3.A'): openpilot steering paused for the driver (carState.kovaSteerPause, Tesla HW4.5) more than
    # 3 s with comma steering on (carControl.latActive): the small silent "Yielding Steering" under every other alert
    # (kovapilot/bridges/steer_yield.py); false on every other car, carControl not read then
    # KOVA: 쉼이 콤마 조향 중 3초 넘으면 '핸들 양보 중'(다른 차는 늘 거짓)
    paused = bool(getattr(CS, "kovaSteerPause", False))
    lat_active = paused and bool(getattr(self.sm['carControl'], "latActive", False))
    self.steer_yield_frames = steer_yield_frames(self.steer_yield_frames, paused, lat_active)
    if steer_yield_alert(self.steer_yield_frames):
      self.events.add(EventName.kovaSteerYield)

    for safety_mismatch, rx_checks_invalid, relay_malfunction in self.panda_checks():
      # safety mismatch allows some time for pandad to set the safety mode and publish it back from panda
      if (safety_mismatch and self.sm.frame*DT_CTRL > 10.) or rx_checks_invalid or self.mismatch_counter >= 200:
        self.events.add(EventName.controlsMismatch)

      if relay_malfunction:
        self.events.add(EventName.relayMalfunction)

    # KOVA kova_lcfix_1203: panda took longitudinal control away while we are engaged (PANDA_DISALLOWED_STEPS)
    if self.panda_disallowed_steps >= PANDA_DISALLOWED_STEPS:
      self.events.add(EventName.cruiseDisabled)

  def _kova_steer_saturated(self, controlstate, lac, undershooting: bool, turning: bool) -> bool:
    # held at the angle limit (Hyundai CAN-FD angle): any speed, no lateral accel condition
    held_at_limit = (controlstate.lateralControlState.which() == 'angleState' and
                     angle_held_at_limit(self.angle_hold_limit, lac.steeringAngleDesiredDeg))
    return steer_saturated_alert(lac.saturated, undershooting, turning, held_at_limit)

  def _kova_stock_fca(self, CS) -> None:
    # KOVA kova_fcabeep_1230 (janpoo 12/30 18:08:22 · 21:24:43 'A'): right after the planner / model FCW - on the IONIQ 9 only the car's front
    # camera collision warning (carState.stockFcw with valid CAN, kovapilot/vehicle/stock_fca_beep.py) adds that same fcw ('BRAKE!', VisualAlert.fcw,
    # warningSoft); one fcw a step, so with comma's own FCW in the same step it is one alert and one sound. Every other car: nothing.
    # KOVA: 아이오닉 9 만 — 차 앞 카메라 충돌 경고 때 콤마 fcw 하나(콤마 자기 FCW 와 같은 걸음이면 하나), 다른 차 0.
    if stock_fca_fcw(self.CP, CS) and EventName.fcw not in self.events.names:
      self.events.add(EventName.fcw)

  def _kova_lead_go(self) -> None:
    # KOVA kova_leadgo_1207 (janpoo 12/07 21:03:20 D, 21:15:15 승인): the planner's state for a lead that left while the model said
    # stop (kovapilot/longitudinal/launch_profile.py: 1 the alert only, 2 following it off; each at most once per stop); lead_go_event gives
    # the moment it changes to 1 or 2.
    # KOVA kova_leadalert_1223 (janpoo 12/23 19:02:35 · 19:21:14 'B'): following the lead off sounds nothing; 'Lead Car Departed' comes once
    # per stop when that state stayed 1 or 2 for 3.0 s with the car under MOVED_SPEED (bridges/lead_go_alert.py: the moment it changes
    # starts the clock over). A SelfdriveD made without __init__ (no rule) alerts as before, once as it changes to 1 or 2.
    # KOVA: 따라 출발 소리 0 · '앞차 출발' 은 떠남 칸이 같은 1·2 로 3초 이어지고 그동안 초속 0.3 m 밑일 때 정차마다 한 번(바뀌는 순간 = 시계 새로).
    lead_go = self.sm['kovaLongitudinalPlan'].kovaLeadGo  # KOVA kova_up10_1215 5부 B
    lead_go_alert = lead_go_event(self.lead_go_prev, lead_go)
    if self.lead_departed is not None:
      lead_go_alert = self.lead_departed.update(lead_go, lead_go_alert is not None, self.car_state_v_ego, self.car_state_mono)
    if lead_go_alert is not None:
      self.events.add(lead_go_alert)
    self.lead_go_prev = lead_go

  def update_dashcam_hold(self, CS) -> None:
    """KOVA kova_cancel5sfix_1204 (janpoo 2026-12-04 15:41): cancel held 5 s in Park saves the other dashcam mode
    (DASHCAM_MODE_PARAM, kept until the same hold turns it off) and requests the onroad cycle, card applies it at the new
    start (engagement/park_cancel_hold.py). Both writes are non-blocking like DriverTooDistracted above (the 100 Hz loop
    goes on), and the one Params write thread puts them on disk in this order, so the new start reads the new value.
    KOVA: P에서 취소 5초 → 대시캠 저장값을 바꾸고 다시 띄움(약 1초). 이번 시동에 한 번만."""
    if self.dashcam_hold is None:
      return
    if self.sm.updated['carControl'] and self.sm['carControl'].cruiseControl.cancel:
      self.dashcam_hold.record_cancel_request(self.sm.logMonoTime['carControl'] / 1e9)
    held = self.dashcam_hold.update(ParkCancelHoldInputs(
      now=time.monotonic(), event_time=self.car_state_mono / 1e9, can_valid=CS.canValid,
      parked=stopped_in_park(CS) and not self.enabled, cruise_engaged=CS.cruiseState.enabled, brand=self.CP.brand,
      buttons=tuple((str(be.type), be.pressed) for be in CS.buttonEvents),
    ))
    if not held or self.dashcam_mode_saved:
      return
    value = dashcam_mode_after_hold(self.dashcam_mode, self.CP.passive)
    cloudlog.event("kova_dashcam_hold", dashcam_mode=self.dashcam_mode, passive=self.CP.passive, saved=value)
    if value is None:
      return
    self.params.put_bool(DASHCAM_MODE_PARAM, value)
    self.params.put_bool("OnroadCycleRequested", True)
    self.dashcam_mode_saved = True

  def not_running(self) -> set[str] | frozenset[str]:
    """The processes that should run and do not, from the current managerState (looked at once per message)."""
    msg = self.sm['managerState']
    if msg is not self._manager_state_msg:
      # KOVA kova_tlgreen_1230 (janpoo 12/30 07:36:09 'master-jh 에 반영해줘'): the front green light start's
      # detector (frontgreend) is left out - its stop only ends the green start (plannerd sees no fresh message), driving and its
      # alerts stay as they are. KOVA: 맨 앞 초록불 감지 프로세스는 빼고 봄(죽어도 초록 출발만 꺼짐)
      self._not_running_names = {p.name for p in msg.processes if not p.running and p.shouldBeRunning and p.name != FRONT_GREEN_PROCESS}
      self._manager_state_msg = msg
    return self._not_running_names

  def radar_fault(self) -> bool:
    """Any radar error of the current radarState (looked at once per message)."""
    msg = self.sm['radarState']
    if msg is not self._radar_state_msg:
      self._radar_fault = any(msg.radarErrors.to_dict().values())
      self._radar_state_msg = msg
    return self._radar_fault

  def panda_checks(self) -> tuple:
    """(safety mismatch, rx checks invalid, relay malfunction) of each panda of the current pandaStates (once per message)."""
    pandas = self.sm['pandaStates']
    if pandas is not self._panda_states_msg:
      checks = []
      for i, pandaState in enumerate(pandas):
        # All pandas must match the list of safetyConfigs, and if outside this list, must be silent or noOutput
        if i < len(self.CP.safetyConfigs):
          safety_mismatch = pandaState.safetyModel != self.CP.safetyConfigs[i].safetyModel or \
                            pandaState.safetyParam != self.CP.safetyConfigs[i].safetyParam or \
                            pandaState.alternativeExperience != self.CP.alternativeExperience
        else:
          safety_mismatch = pandaState.safetyModel not in _ignored_safety_modes()
        checks.append((safety_mismatch, pandaState.safetyRxChecksInvalid,
                       log.PandaState.FaultType.relayMalfunction in pandaState.faults))
      self._panda_checks = tuple(checks)
      self._panda_states_msg = pandas
    return self._panda_checks

  def update_personality(self, CS):
    # Decrement personality on distance button press. A car that reported its own gap level 4 has four levels and
    # follows the car's own level one to one; every other car keeps the three stock levels.
    if self.CP.openpilotLongitudinalControl:
      car_personality = self.gap_levels.update(CS.pcmCruiseGap)
      if any(not be.pressed and be.type == ButtonType.gapAdjustCruise for be in CS.buttonEvents):
        self.set_personality(self.gap_levels.next_personality(self.personality))
      elif car_personality is not None and car_personality != self.personality:
        self.set_personality(car_personality)

  def set_personality(self, personality):
    self.personality = personality
    self.params.put('LongitudinalPersonality', self.personality)
    self.events.add(EventName.personalityChanged)

  def _kova_personality_param(self, personality) -> None:
    """KOVA kova_up10_1215 7부 (janpoo 12/16 18:44:28 '성향 깜빡임 고침 A', comma #39566 3bf769c86): params_thread calls this only
    when the raw LongitudinalPersonality param changed (the stock two lines before the call), so a distance button press is not undone
    by a read from before its write. It takes the value as our level — a wrong value or moreRelaxed on a three level car as standard —
    never the raw value (the 100 Hz step reads LONGITUDINAL_PERSONALITY_MAP[self.personality]); the param is read once.
    KOVA: 파라미터 날 값이 바뀐 때만, 우리 칸 값으로(틀린 값·세 칸 차의 넷째 칸 → 표준)."""
    self._personality_param = personality
    self.personality = clamp_personality(normalize_longitudinal_personality(personality), self.gap_levels.levels)

  def _kova_car_state_mono(self, car_state_msg) -> None:
    if car_state_msg:
      self.car_state_mono = car_state_msg.logMonoTime
      self.car_state_v_ego = car_state_msg.carState.vEgo  # KOVA kova_leadalert_1223: the same carState's speed (_kova_lead_go)

  def _kova_panda_steps(self, disallowed: bool) -> None:
    # KOVA kova_lcfix_1203 (PANDA_DISALLOWED_STEPS): only with our longitudinal active (not preEnabled) and a pandaStates
    # sent after the carState of the engagement (one sampled before it may still show the panda before the engagement)
    fresh = self.sm.logMonoTime['pandaStates'] > self.engaged_mono
    if disallowed and self.active and fresh and self.CP.openpilotLongitudinalControl:
      self.panda_disallowed_steps += 1
    else:
      self.panda_disallowed_steps = 0

  def _kova_quiet_alerts(self, alerts, quiet_brake: bool, quiet_engage: bool):
    # KOVA kova_engagesound_1220: the alert types of this car's path (the Tesla stock automatic cruise: also pcmDisable; the stock
    # automatic cruise: pcmEnable), the lists as before without our runtime
    runtime = getattr(self, "auto_engage", None)
    ours = isinstance(runtime, AutoEngageRuntime)
    if quiet_brake:
      alerts = without_brake_sounds(alerts, runtime.brake_alert_types if ours else QUIET_BRAKE_ALERT_TYPES)
    if quiet_engage:
      alerts = without_engage_sound(alerts, runtime.engage_alert_types if ours else QUIET_ENGAGE_ALERT_TYPES)
    # KOVA kova_palimoved_1228 (janpoo 12/28 14:31:34 '3.A', 15:15:10 '차량을 한정짓지마'): the start whose radar check newly kept 'moved'
    # shows "Unknown Vehicle Variant" (canError) and "Getting Ready" (commaPreparing) as "Restart the Car" (engagement/radar_restart.py)
    # KOVA kova_palimoved_1228: 레이더 확인이 '옮겨짐'을 새로 저장한 시동만 그 두 글을 "Restart the Car" 로(크기·순위·소리 그대로), 다른 알림 그대로
    radar_restart = self.radar_restart
    if radar_restart is not None and radar_restart.update(self.sm):
      alerts = restart_alerts(alerts)
    # KOVA kova_seltosrestart_1225 (정할 것 9 A·10 A): the start that kept the OBD multiplexing skip shows "Getting Ready" (commaPreparing)
    # as "Restart the Car" - the same small alert, only its text (engagement/restart_car.py); every other alert as it is
    # KOVA kova_seltosrestart_1225: 그 시동만 'Getting Ready' 글을 "Restart the Car" 로(크기·순위·소리 0·종류 그대로), 다른 알림 그대로
    if self.restart_car:
      alerts = restart_car_alerts(alerts)
    return alerts

  def _kova_selfdrive_state(self) -> None:
    """KOVA kova_up10_1215 5부 B: our selfdriveState fields in kovaSelfdriveState, made and sent just before selfdriveState (controlsd wakes on
    selfdriveState and reads this one of the same cycle)."""
    msg = messaging.new_message('kovaSelfdriveState', valid=True)
    ss = msg.kovaSelfdriveState
    ss.personalityLevels = self.gap_levels.levels
    if self.always_lateral is not None:
      ss.alwaysOnLateralEngaged = self.always_lateral.engaged
      ss.alwaysOnLateralActive = self.always_lateral.active
      ss.alwaysOnLateralDriverOff = self.always_lateral.driver_off
    ss.kovaPreparing = self.auto_engage is not None and self.auto_engage.preparing
    ss.laneTurnCruise = self.lane_turn_cruise  # KOVA kova_laneturn_1231: made in _kova_after_state of this step
    self.pm.send('kovaSelfdriveState', msg)

  def _kova_before_state(self, CS) -> tuple[bool, bool]:
    """After update_events, before the state machine: the automatic engagement and getting ready (step)."""
    # KOVA kova_kovaweb_1216_fix3b (D9 A): first, so the automatic engagement and the state machine see the entry block
    if self.settings_not_applied:
      self.events.add(EventName.kovaSettingsNotApplied)
    if self.auto_engage is not None:
      # set by params_thread; pedal resume does not start on an accelerator press when it disengages
      self.auto_engage.disengage_on_accelerator = getattr(self, "disengage_on_accelerator", False)
    # the car events' own enable (the driver SET/RES release, pcmEnable), before the automatic request is added
    driver_enable = self.events.contains(ET.ENABLE)
    # KOVA kova_engagesound_1220: which ones (the stock automatic cruise path is quiet only for pcmEnable alone)
    self.car_enables = frozenset(name for name in self.events.names if ET.ENABLE in EVENTS.get(name, {}))
    if self.auto_engage is not None and self.auto_engage.update(
      CS, self.sm, self.events, initialized=self.initialized, enabled=self.enabled, now_ns=time.monotonic_ns(),
      lateral_engaged=self.always_lateral is not None and self.always_lateral.engaged,
    ):
      self.events.add(EventName.buttonEnable)
    # KOVA: comma is getting ready after ignition until it can engage (janpoo 11/30 08:45)
    if self.auto_engage is not None and self.auto_engage.preparing:
      self.events.add(EventName.commaPreparing)
    # KOVA kova_steerfix_1223: the cruise state before the state machine (the end of a soft disable, _kova_steer_stop)
    state_machine = getattr(self, "state_machine", None)
    self.kova_state_before = state_machine.state if state_machine is not None else None
    was_enabled = self.enabled
    return driver_enable, was_enabled

  def _kova_settings_refused_press(self) -> None:
    """KOVA kova_kovaweb_1216_fix3b (janpoo 12/16 D9 A): an LFA press refused in a boot whose reserved settings were not applied shows the
    entry block like a SET press (the state machine adds the entry block alerts only for an enable). Only in a step the state machine ran
    (its alert types are new each step). KOVA: 설정 반영 실패 부팅의 LFA 누름도 SET 처럼 거절 알림(소리 한 번)."""
    if (getattr(self.always_lateral, "refused_press", False) and not self.CP.passive and self.initialized and
        ET.NO_ENTRY not in self.state_machine.current_alert_types):
      self.state_machine.current_alert_types.append(ET.NO_ENTRY)

  def _kova_steer_stop(self, CS) -> bool:
    """KOVA kova_steerfix_1223 (janpoo 12/23 07:47:24 '2. A', 05:45:34 글 1585035597142171771): right after always-on lateral, before the quiet
    sounds and the alerts - at the step comma steering stops (the carControl.latActive controlsd makes from this step) the cause is looked
    at once: a defined pause, the driver turning it off, a take control alert already there or a steering motor fault that began with the
    wheel held warn nothing; every other stop warns now, 'TAKE CONTROL / Steering Off' (bridges/steer_stop_warning.py). True = warned now.
    KOVA: 콤마 조향이 멈추는 걸음에 한 곳에서 까닭을 가림 — 쉴·운전자 끔·이미 뜬 경고·핸들 잡은 채 시작된 모터 오류는 0, 그 밖은 그 순간 경고."""
    if self.steer_stop is None or self.CP.passive or not self.initialized:
      return False
    soft_disable_ended = (self.kova_state_before == OpenpilotState.softDisabling and
                          self.state_machine.state == OpenpilotState.disabled)
    return self.steer_stop.update(self.CP, CS, self.events, self.state_machine.current_alert_types, active=self.active,
                                  runtime=self.always_lateral, soft_disable_ended=soft_disable_ended)

  def _kova_after_state(self, CS, driver_enable: bool, was_enabled: bool) -> tuple[bool, bool]:
    """After the state machine, before the alerts: the engagement time, always-on lateral and the quiet sounds (step)."""
    if self.enabled and not was_enabled:
      self.engaged_mono = self.car_state_mono  # PANDA_DISALLOWED_STEPS: pandaStates after this one count
    if self.always_lateral is not None:
      # KOVA kova_aldep_1219: the departure inputs go by position like the first four (stand-ins take *args)
      self.always_lateral.update(CS, self.sm, self.events, self.enabled, self.initialized,
                                 self.auto_engage is not None and not self.auto_engage.requested, time.monotonic_ns())
      self._kova_settings_refused_press()  # KOVA kova_kovaweb_1216_fix3b (D9 A)
      # KOVA kova_steerfix_1223c (janpoo 12/23 10:30:22 '12. C'): on again by itself in this step - our 'TAKE CONTROL' alerts of that stop
      # still on the screen end here, before this step's alerts are picked (its engage sound plays out; the stock alerts stay)
      # KOVA kova_steerfix_1223c: 저절로 다시 켜는 걸음에 화면에 남은 우리 경고 둘 끝(알림 고르기 전, 순정 알림 그대로)
      alert_manager = getattr(self, "AM", None)
      if getattr(self.always_lateral, "rearmed", False) is True and alert_manager is not None:
        end_stop_alerts(alert_manager)
    # KOVA kova_steerfix_1223: the comma steering stop rule, before the quiet brake: a warned stop keeps every sound (the brake removes
    # sounds only when the steering goes on). KOVA kova_steerfix_1223: 멈춤 경고 먼저 — 경고한 멈춤엔 브레이크 소리 지우기 0
    stop_warned = self._kova_steer_stop(CS)
    # KOVA: with the automatic engagement on, the brake ending cruise plays no sound (the Tesla stock automatic cruise too, kova_engagesound_1220)
    quiet_brake = not stop_warned and self.auto_engage is not None and self.auto_engage.quiet_brake_disengage(
      CS, self.events, was_enabled=was_enabled, enabled=self.enabled)
    # KOVA: comma engaging by itself (brake release, accelerator, the automatic start) plays no engage sound (janpoo 12/02 15:36), the first
    # engagement of this ignition does (kova_engagesound_1220, janpoo 12/20 13:47:22 A)
    quiet_engage = self.auto_engage is not None and self.auto_engage.quiet_automatic_engage(
      driver_enable=driver_enable, was_enabled=was_enabled, enabled=self.enabled)
    runtime = self.auto_engage
    if isinstance(runtime, AutoEngageRuntime) and runtime.stock:
      # KOVA kova_engagesound_1220 (janpoo 12/20 13:47:22 A): the stock automatic cruise path - the car's cruise came on just after
      # comma's own press (card kovaAutoCruisePress) / 순정 자동 크루즈 길: 콤마 누름 뒤 1.0 s 안 켜짐이면 조용, 운전자 누름은 소리
      presses = self.auto_cruise_press
      if presses is not None:
        presses.poll()
      quiet_engage = runtime.quiet_stock_engage(
        presses.times if presses is not None else (0, 0), self.car_enables, driver_buttons=driver_buttons(CS),
        was_enabled=was_enabled, enabled=self.enabled, now_ns=time.monotonic_ns())
    if isinstance(runtime, AutoEngageRuntime):
      runtime.note_engagement(self.enabled)  # KOVA kova_engagesound_1220: after this step's sounds
    self._kova_lane_turn_cruise(CS, was_enabled)  # KOVA kova_laneturn_1231: reads this step only (kovaSelfdriveState.laneTurnCruise)
    return quiet_brake, quiet_engage

  def _kova_lane_turn_cruise(self, CS, was_enabled: bool) -> None:
    """KOVA kova_laneturn_1231 (janpoo 12/31 07:08:47 글 1587955641354293329 'B'): the cruise state Lane Turn looks at, from this step after
    the state machine (engagement/pedal_resume.py BrakeWait): on = self.enabled (what selfdriveState.enabled of this step sends), brakeWait
    from the step the brake alone ended cruise on a pedal resume car (AutoEngageRuntime.brake_ended_cruise), its end and the off values.
    It reads only: the pedal resume, the automatic engagement, the state file, the sounds, the alerts, selfdriveState, onroadEvents and what
    goes to carControl and panda are as before. Never raises: an error is logged once and gives off.
    KOVA: 이 걸음(상태 기계 뒤)을 읽기만 해 Lane Turn 크루즈 상태를 셈 — 기존 판단·상태 파일·소리·알림·보내는 것 바꿈 0, 오류면 off(한 번 기록)."""
    try:
      if self.lane_turn_brake_wait is None:
        self.lane_turn_brake_wait = BrakeWait()
      runtime = self.auto_engage if isinstance(self.auto_engage, AutoEngageRuntime) else None
      ended = runtime is not None and runtime.brake_ended_cruise(CS, self.events, was_enabled=was_enabled, enabled=self.enabled)
      resumes, cancel_state, pending = runtime.pedal_reads() if runtime is not None else (False, False, False)
      self.lane_turn_cruise = self.lane_turn_brake_wait.update(
        now_ns=time.monotonic_ns(), enabled=bool(self.enabled), ended_by_brake=bool(ended), resumes_on_pedal=bool(resumes),
        cancel_state=bool(cancel_state), cancel_pressed=any(be.type == ButtonType.cancel for be in CS.buttonEvents),
        cruise_available=bool(CS.cruiseState.available),
        driving=CS.gearShifter == car.CarState.GearShifter.drive and bool(CS.canValid), brake_pressed=bool(CS.brakePressed),
        resume_pending=bool(pending))
    except Exception:
      self.lane_turn_cruise = CRUISE_OFF
      if not self.lane_turn_failed:
        self.lane_turn_failed = True
        cloudlog.exception("kova_laneturn: the cruise state of Lane Turn failed, off")
