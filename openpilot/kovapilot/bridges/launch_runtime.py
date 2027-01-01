from math import isfinite

from openpilot.kovapilot.config.parked_setting import fresh_message
from openpilot.kovapilot.config.personality_weights import LAUNCH_PROFILE, personality_value
from openpilot.kovapilot.longitudinal.launch_profile import LaunchProfile, LeadGoInputs, turn_entered
from openpilot.kovapilot.longitudinal.lead_restart import LeadObservation
from openpilot.kovapilot.longitudinal.lead_restart import LEAD_GO_ALERT_MAX_DISTANCE_M, LEAD_GO_ALERT_MAX_LATERAL_M  # KOVA kova_drive10_1216
from openpilot.kovapilot.longitudinal.meb_lead_go import MebLaunchProfile, first_in_line, model_end_distance  # KOVA kova_id4impalago_1223
from openpilot.kovapilot.longitudinal.front_green import FrontGreenPath, green_message  # KOVA kova_tlgreen_1230: 맨 앞 초록불 출발
from openpilot.kovapilot.longitudinal.standstill_hold import pitch_deg  # KOVA kova_stopgo2_1223 ②: the hold's pitch
from openpilot.kovapilot.longitudinal.stop_go import stop_go_available  # KOVA kova_stopgo2_1223 ②: Hyundai/Kia CAN-FD only
from openpilot.kovapilot.longitudinal.stop_go import stop_go_hyundai_kia  # KOVA kova_sorstopfix_1229: Hyundai/Kia CAN and CAN-FD
from openpilot.kovapilot.longitudinal.jam_smooth import LEAD_GO_ROLLING_MAX_DISTANCE_M, jam_smooth_car  # KOVA kova_jamsmooth_1230 ②a
from openpilot.selfdrive.modeld.constants import ModelConstants


def turn_curvature(sm) -> float:
  """The path curvature (1/m) of the turn the car is in: the larger of the steering angle through the vehicle model
  (controlsState.curvature, what the car is turning now, also while the model already plans straight on leaving the turn)
  and the model's planned curvature (modelV2 action, ahead of the wheel on entering it). Both are in plannerd already; the
  IMU yaw rate (deviceMotion) is not subscribed here. An unusable value is left out (none usable: no turn, as before)."""
  values = [abs(value) for value in (sm["controlsState"].curvature, sm["modelV2"].action.desiredCurvature) if isfinite(value)]
  return max(values, default=0.0)


def model_end_speed(sm) -> float:
  """kova_leadgo_1207: the speed the model plans 10 s ahead (modelV2.velocity.x[-1], m/s); nan unless the whole path is there."""
  speeds = sm["modelV2"].velocity.x
  if len(speeds) != ModelConstants.IDX_N or not isfinite(speeds[ModelConstants.IDX_N - 1]):
    return float('nan')
  return float(speeds[ModelConstants.IDX_N - 1])


# KOVA kova_id4newmodel_1228: a model that just took over at a standstill (models/small_first.py) plans 90-200 m ahead at first, standing
# or at a red light too: in 12 recorded starts over 25 m for up to 0.8 s (7 of them over 0.5 s, which meb_lead_go.py takes for a green
# light) and over 6 m for up to 1.4 s. So on a VW MEB, for this long after the switch, its path starts nothing and a stop stays a stop.
# KOVA: 갓 바뀐 모델은 서 있어도 처음 1초쯤 먼 경로를 냄 — 모델이 바뀐 뒤 2초는 그 경로로 출발하지 않고 정지를 그대로 둠(MEB 만)
# KOVA kova_hknewmodel_1229 (janpoo 12/29 11:28:58 '1.A'): + Hyundai / Kia CAN-FD with the go cap, its following the lead off only
# (constrain). KOVA: 현대·기아 CAN-FD 출발 묶음도 같은 2초(앞차 따라 출발만).
NEW_MODEL_NS = 2_000_000_000


class LaunchRuntime:
  """The launch from a standstill and leaving a turn (kovapilot/longitudinal/launch_profile.py) in plannerd: follows the
  driving personality every frame, and is allowed only while openpilot longitudinal drives in Drive without driver pedals.

  The carControl cruise cancel flag is not a condition (janpoo 11/30 21:57 1A): controlsd sets it as
  `cruiseState.enabled and (not enabled or not pcmCruise)`, so on a car without PCM cruise (the launch runs only there,
  longitudinal_planner) it is true while the car cruise state is on (log 7b5: 5,979 of 5,979 engaged frames), and the
  launch never ran (7b5 3043 s: 220 of 220 calls off by it alone). When openpilot is off, selfdriveState.active,
  carControl.enabled and longActive already end it.

  lead_go_only (kova_id4leadgo_1222, stock_plan.lead_go_only, VW MEB): the target and the stop change only while following the lead
  off; in every other frame the planner's own come back as they went in and no turn counts (the stock weights and limits stay).
  KOVA: 앞차 따라 출발 중에만 바꾸고, 그 밖의 모든 프레임은 계획기 값 그대로(출발·회전 한도 0).
  It starts and ends by longitudinal/meb_lead_go.py (kova_id4impalago_1223). KOVA: 시작·끝 조건은 meb_lead_go.py."""
  def __init__(self, CP=None, lead_go_only: bool = False):
    self.profile: LaunchProfile | None = None
    # KOVA kova_stopgo2_1223 ② (janpoo 12/23 16:42:17 '추천대로'): the go cap (launch_profile.py) on Hyundai / Kia CAN-FD with openpilot
    # longitudinal only (plannerd's CarParams; None or another car: as before). KOVA: 현대·기아 CAN-FD 만 출발 묶음, 그 밖·CP 없음은 그대로.
    # KOVA kova_sorstopfix_1229 (janpoo 12/29 14:06:19 '1. B'): Hyundai / Kia CAN with openpilot longitudinal too (stop_go_hyundai_kia); the
    # first step behind a radar lead (go_soft_on) stays CAN-FD's (stop_go_available); CP None as before.
    # KOVA: 현대·기아 CAN 콤마 종방향도 출발 묶음(+0.3 한 단) · 레이더 앞차 뒤 +0.15 첫 단은 CAN-FD 만 · CP 없음 그대로.
    self.go_cap = CP is not None and stop_go_hyundai_kia(CP)
    self.go_soft_on = CP is None or stop_go_available(CP)
    # KOVA kova_jamsmooth_1230 ②a (janpoo 12/30 21:24:43 'A'): following a lead that never stood sees it out to 30 m - the Ioniq 9 only
    # (jam_smooth.jam_smooth_car; None or another car: off, as before). KOVA: 서 본 적 없는 앞차 30 m 관찰 — 아이오닉 9 만
    self.rolling_far = jam_smooth_car(CP)
    # KOVA kova_sorfixc_1230: plannerd sets it False on the Denso radar (vehicle/denso_radar.py): no radar lead is observed, as
    # without radar. KOVA: Denso 레이더 차는 plannerd 가 거짓 — 레이더 앞차를 안 봄('레이더 없음'과 같게).
    self.radar_leads = True
    self.lead_go_only = lead_go_only
    self.model_switched_ns: int | None = None  # kova_id4newmodel_1228: plannerd, free_accel.SmallModelDrives.switched_ns
    self.stopped = False  # the last constrain gave a stop (lead_go_only)
    # KOVA kova_tlgreen_1230 (janpoo 12/30 07:36:09 'master-jh 에 반영해줘'): the front green light start
    # (front_green.py) - plannerd makes front_green_path on the cars it is for and sets front_green (the detector's latest message)
    # every frame; None: as before. KOVA: 맨 앞 초록불 출발 — plannerd 가 대상 차에서만 채움(None = 지금 그대로)
    self.front_green_path: FrontGreenPath | None = None
    self.front_green = None
    # KOVA kova_greenlag_1230 (janpoo 12/30 21:24:43 'A', plan ① 21:11:19): plannerd sets these with front_green - the detector 0.5 s
    # behind (front_green.FrontGreenLate: the front green start off) and CLOCK_BOOTTIME - monotonic (front_green.boot_offset_ns, the
    # frames' clock). KOVA: 감지 늦음(맨 앞 초록 출발만 끔) · 찍힌 때 시계 차이
    self.front_green_late = False
    self.front_green_boot_ns = 0
    # KOVA kova_longsm1_1231: this frame's lead-go inputs as the profile gets them (constrain), read only by the planner's log
    # (long_trace.wait_bits: the front green door). KOVA: 이 장 따라 출발 입력 — 계측만 읽음(출발 셈 0)
    self.trace_inputs: LeadGoInputs | None = None
    # KOVA kova_longsm2_1231 (janpoo 12/31 23:05:20 message 1588196366163902517, the parent's decision 1588196963432529921 '정한 것' 4·7):
    # following the lead off in one place (launch_profile._lead_go_one) - plannerd sets it on the cars it is for (lead_go_one.py
    # lead_go_one_car: Hyundai / Kia CAN-FD with openpilot longitudinal and a radar); False (every other car, VW MEB): off.
    # KOVA kova_longdef1_0101 (janpoo 01/01 11:51:21 message 1588389137247903807): no setting - on or off for the whole start.
    # KOVA: 따라 출발 한 곳 — 대상 차면 plannerd 가 참(설정 없음·늘 켬), 그 밖 거짓 = 지금 그대로
    self.lead_go_one = False

  @property
  def lead_go_state(self) -> int:
    """kova_leadgo_1207: longitudinalPlan.kovaLeadGo as of the last constrain (launch_profile.LeadGoState)."""
    return int(self.profile.lead_go_state) if self.profile is not None else 0

  @property
  def lead_go_model_used(self) -> bool | None:
    """kova_leadgo_1207, the last constrain: None = the planner's own target; else it came from the candidates apart, True when
    the (returning) model candidate was the lowest (the plan source is the model's then, else the other candidates')."""
    return self.profile.lead_go_model_used if self.profile is not None else None

  @property
  def leaving_turn(self) -> bool:
    """In a turn or after it until the state is done, as of the last constrain (kova_launchaccelpush_1205, janpoo 12/05 17:00
    '2.B')."""
    return not self.lead_go_only and self.profile is not None and self.profile.after_turn

  def leaving_turn_now(self, sm, *, now_ns: int, reset_state: bool) -> bool:
    """The same for this frame, before constrain runs (the planner sets the MPC weights first): as of the last constrain, or a
    turn the state enters now (the inputs and the threshold of constrain), so the first frame of a turn counts too. The planner
    then keeps the cruise limits (personality_weights.TURN_CRUISE_ACCEL_LIMITS) and the MPC acceleration change weight
    (TURN_MPC_JERK_FACTOR) of before (kova_launchaccelpush2_1205, janpoo 12/05 18:40 '2.B')."""
    if self.leaving_turn:
      return True
    if self.lead_go_only or self.profile is None or not self._allowed(sm, now_ns, reset_state):
      return False
    state = sm["carState"]
    if state.standstill and abs(state.vEgo) < 0.1:  # standing: no turn (constrain's `standing`)
      return False
    curvature = turn_curvature(sm)
    return turn_entered(state.vEgo ** 2 * curvature, curvature)

  def select(self, personality) -> None:
    reaction = personality_value(LAUNCH_PROFILE, personality)
    if self.profile is None:
      self.profile = MebLaunchProfile(reaction) if self.lead_go_only else LaunchProfile(reaction)
      self.profile.go_cap = getattr(self, "go_cap", False)  # KOVA kova_stopgo2_1223 ②
      self.profile.go_soft_on = getattr(self, "go_soft_on", True)  # KOVA kova_sorstopfix_1229: +0.15 첫 단은 CAN-FD 만(없으면 그대로)
      self.profile.lead_go_rolling_far = getattr(self, "rolling_far", False)  # KOVA kova_jamsmooth_1230 ②a: 아이오닉 9 만(없으면 끔)
    else:
      self.profile.set_reaction(reaction)

  def _new_model(self, now_ns: int) -> bool:
    """kova_id4newmodel_1228: the other model took over less than NEW_MODEL_NS ago (a start under way goes on)."""
    return (self.model_switched_ns is not None and 0 <= now_ns - self.model_switched_ns < NEW_MODEL_NS
            and not (self.profile is not None and self.profile.lead_go_following))

  @staticmethod
  def _observation(sm, now_ns: int, max_distance_m: float = 20.0, max_lateral_m: float = 1.0) -> LeadObservation | None:
    # KOVA kova_drive10_1216: the distance and side limits as arguments (the launch: 20 m, 1.0 m as before; following (the same number only) and the alert
    # only: LEAD_GO_ALERT_MAX_DISTANCE_M, LEAD_GO_ALERT_MAX_LATERAL_M). KOVA: '2.B'·'1. B' 뒤 출발 20 m·1.0 m 그대로, 따라 출발(같은 번호만)·알림 30 m·1.8 m.
    if not fresh_message(sm, now_ns, "radarState"):
      return None
    radar = sm["radarState"]
    if any(radar.radarErrors.to_dict().values()):
      return None
    lead = radar.leadOne
    if (not lead.present or not lead.radar or lead.radarTrackId < 0 or
        not all(isfinite(value) for value in (lead.dRel, lead.yRel, lead.vLead, lead.modelProb)) or
        not 0.0 < lead.dRel <= max_distance_m or abs(lead.yRel) > max_lateral_m or lead.modelProb < 0.5):
      return None
    return LeadObservation(lead.radarTrackId, lead.dRel, lead.vLead, sm.logMonoTime["radarState"])

  @staticmethod
  def _allowed(sm, now_ns: int, reset_state: bool) -> bool:
    state, control = sm["carState"], sm["carControl"]
    manual_resume = any(button.pressed and str(button.type) in ("accelCruise", "resumeCruise", "setCruise") for button in state.buttonEvents)
    return (
      not reset_state and all(fresh_message(sm, now_ns, service) for service in ("carState", "carControl", "controlsState", "selfdriveState", "modelV2"))
      and sm["selfdriveState"].active and control.enabled and control.longActive
      and not sm["controlsState"].forceDecel and state.canValid and str(state.gearShifter) == "drive" and isfinite(state.vEgo)
      and not (state.brakePressed or state.regenBraking or state.parkingBrake or state.brakeHoldActive or state.gasPressed or state.accFaulted or manual_resume)
    )

  def constrain(self, sm, *, now_ns: int, reset_state: bool, should_stop: bool, target_accel: float,
                previous_accel: float, dt: float, lead_go: LeadGoInputs | None = None,
                creep_travel_m: float | None = None) -> tuple[float, bool]:
    """lead_go (kova_leadgo_1207): the planner's candidates apart, the model path 10 s ahead is added here; None: as before.
    KOVA kova_jamfix_1223 ②: creep_travel_m - the planner crept closer in this stop (stand_creep.py); None: the same call as before."""
    if self.profile is None:
      self.select(sm["selfdriveState"].personality)
    state = sm["carState"]
    allowed = self._allowed(sm, now_ns, reset_state)
    standing = state.standstill and abs(state.vEgo) < 0.1
    curvature = turn_curvature(sm) if allowed else 0.0
    if lead_go is not None:
      # KOVA kova_drive10_1216 (janpoo 12/16 21:35:54 '2. A'): + the lead seen for the 'lead departed' alert only
      alert_lead = (self._observation(sm, now_ns, LEAD_GO_ALERT_MAX_DISTANCE_M, LEAD_GO_ALERT_MAX_LATERAL_M)
                    if allowed and getattr(self, "radar_leads", True) else None)  # KOVA kova_sorfixc_1230: radar_leads
      # KOVA kova_hknewmodel_1229 (janpoo 12/29 11:28:58 '1.A', 12:25:45 'A'): with the go cap (Hyundai / Kia CAN-FD) too, for NEW_MODEL_NS
      # after the other model took over its path 10 s ahead is unusable (nan): following the lead off waits and the stop stays; a start
      # under way goes on (_new_model). KOVA: 현대·기아 CAN-FD 출발 묶음도 모델이 바뀐 뒤 2초는 모델 10초 뒤 속도를 안 씀 — 따라가는 중은 그대로.
      new_path = getattr(self, "go_cap", False) and not self.lead_go_only and self._new_model(now_ns)
      lead_go = lead_go._replace(model_end_speed=float('nan') if new_path else model_end_speed(sm), alert_lead=alert_lead)
      if getattr(self, "rolling_far", False) and not self.lead_go_only:
        # KOVA kova_jamsmooth_1230 ②a: the lead that never stood, seen out to LEAD_GO_ROLLING_MAX_DISTANCE_M (its side 1.0 m and the other
        # doors of _observation as they are). KOVA: 서 본 적 없는 앞차 관찰 30 m(옆 1.0 m · 나머지 문 그대로)
        lead_go = lead_go._replace(rolling_lead=self._observation(sm, now_ns, LEAD_GO_ROLLING_MAX_DISTANCE_M) if allowed else None)
      if self.lead_go_only:  # KOVA kova_id4impalago_1223, kova_id4jam_1224: what meb_lead_go.py reads as well
        new_model = self._new_model(now_ns)  # KOVA kova_id4newmodel_1228
        lead_go = lead_go._replace(model_end_distance=float('nan') if new_model else model_end_distance(sm),
                                   first_in_line=allowed and not new_model and first_in_line(sm, now_ns))
      elif getattr(self, "front_green_path", None) is not None:
        # KOVA kova_tlgreen_1230 (janpoo 12/30 07:36:09 'master-jh 에 반영해줘'): the detector's green start with
        # the model path (front_green.FrontGreenPath = the frozen mc4 mc_one), first in line (meb_lead_go.first_in_line) and not just
        # after the model switched (NEW_MODEL_NS). KOVA: 감지 '초록 출발' + 모델 길(얼린 mc4) + 맨 앞 + 모델 바뀐 뒤 2초 아님
        # KOVA kova_greenlag_1230: the green by its frame too (taken 0.2 s ago at most, in the frames' clock) and not while the detector
        # is 0.5 s behind (front_green.FrontGreenLate) - only this start; following a departing lead and the rest as before.
        # KOVA: 찍힌 때로도 0.2초 안 · 감지 0.5초 넘게 늦으면 맨 앞 초록 출발만 끔(앞차 따라 출발 등 그대로)
        go, go_on_s = green_message(getattr(self, "front_green", None), now_ns, getattr(self, "front_green_boot_ns", 0))
        path = self.front_green_path.update(sm.logMonoTime["modelV2"] * 1e-9, model_end_distance(sm), standing, go, go_on_s)
        late = bool(getattr(self, "front_green_late", False))
        lead_go = lead_go._replace(front_green=bool(allowed and path and not late and not self._new_model(now_ns) and first_in_line(sm, now_ns)))
    self.trace_inputs = lead_go  # KOVA kova_longsm1_1231: 계측만(읽기 — 출발 셈 0)
    # KOVA kova_stopgo2_1223 ②: with the go cap also the standstill hold's pitch (CarControl.orientationNED) and rolling back.
    # KOVA: 출발 묶음이 켜진 차만 밀림 방지와 같은 경사·뒤로 굴러감을 넘김(그 밖은 지금 그대로).
    go_cap = {}
    if getattr(self, "go_cap", False):
      go_cap = {"pitch": pitch_deg(list(sm["carControl"].orientationNED)), "rolling_backward": bool(state.kovaRollingBackward)}
    if creep_travel_m is not None:  # KOVA kova_jamfix_1223 ②: 다가간 정차만 넘김(없으면 지금 부름 그대로)
      go_cap["creep_travel_m"] = creep_travel_m
    # KOVA kova_longsm2_1231 · kova_longdef1_0101: the launch state's flag - on the cars it is for (plannerd, no setting); lead_go_only
    # (VW MEB): off as before. KOVA: 출발 상태기 깃발 — 대상 차만(설정 없음), MEB 는 끔
    self.profile.lead_go_one = bool(getattr(self, "lead_go_one", False) and not self.lead_go_only)
    out = self.profile.constrain(
      self._observation(sm, now_ns) if allowed and getattr(self, "radar_leads", True) else None,  # KOVA kova_sorfixc_1230: radar_leads
      allowed=allowed, standing=standing, v_ego=state.vEgo,
      should_stop=should_stop, target_accel=target_accel, previous_accel=previous_accel, now_ns=now_ns, dt=dt,
      lat_accel=state.vEgo ** 2 * curvature, curvature=curvature, lead_go=lead_go, **go_cap,
    )
    if self.lead_go_only:
      if self.lead_go_model_used is None:  # KOVA kova_id4leadgo_1222: not following the lead off
        out = (min(target_accel, 0.0), True) if standing and self.stopped and self._new_model(now_ns) else (target_accel, should_stop)
      self.stopped = out[1]
    return out
