"""Pedal resume (engagement.auto_cruise, automatic cruise, on Hyundai CAN FD with openpilot longitudinal).

The comma-side start conditions follow carrot's automatic cruise start (selfdrive/car/cruise.py
_update_cruise_state) for the driver's pedal moments: the brake release, the accelerator press
(janpoo 11/27 21:35) and the accelerator release (janpoo 11/28: also checked when the pedal is let go).
Panda safety (ALT_EXP_PEDAL_RESUME) allows controls only on those same moments, seen on the car bus.

The accelerator press and release use carrot's accelerator-release conditions without its
AutoGasCancelSpeed floor (janpoo 11/28: no 30 km/h minimum): a lead too close for the speed starts
only when stopped (accelerator_start_allowed; the first start of engagement/auto_engage.py uses the same, janpoo
11/30 09:01). A turn signal no longer keeps the accelerator press, its release or the first start from starting
(kova_blinkerresume_1204, janpoo 12/04 20:46 "깜빡이가 켜져있을 때 제한 되는 조건만 우선 빼면"; carrot and kovapilot before
did not start with it on), nor the brake release, moving or standing (kova_brakeblinker_1204, janpoo 12/04 22:32
"브레이크를 뗄 때도 깜빡이랑 상관없이 악셀과 동일하게 크루즈가 켜지는게 좋겠어", 22:40 A: standing too). With the turn
signal on at the start the automatic lane change judges that signal as if it had just come on
(kovapilot/lateral/auto_lane_change.py, 20:47).
carrot's tap start (press shorter than 0.4 s) is covered by the press and the release. The accelerator never starts
when it disengages (DisengageOnAccelerator).
Like carrot (selfdrive/car/cruise.py autoCruiseControl_cancel_timer), nothing starts by itself in the first
DRIVE_AUTO_START_WAIT_NS (20 s) in Drive (janpoo 12/07 19:13 A, kova_drive20s_1207: cruise came on too early in parking
lots): any gear other than Drive (P, R, N, unknown) fills the wait again, also right after ignition, so every shift R/N
to D waits 20 s again (DriveStartWait, kept by bridges/auto_engage_runtime.py for this and the first start). The end of
the wait is no start moment: the next pedal moment after it starts as before. The driver's SET, RES and MAIN are not
held back. The wait for comma to be ready after ignition (the end of "Getting Ready", CommaStartUp) stays: both must
have passed. Before (janpoo 11/30 09:01 "D 넣고 20초 지나기 전은 준비중 메시지가 끝날 때부터는 켜지는것으로")
only the comma ready wait applied. Drive is still needed.
KOVA: D 넣고 20초 동안은 페달로 안 켜짐(R·N·P 거치면 다시 20초), 버튼은 됨 — janpoo 12/07 19:13 A(11/30 09:01 결정 바꿈).
Starts that carrot makes without a driver pedal moment (forward collision distance, desired speed, traffic light) are not
made here. carrot's soft hold is (kova_hillhold_fix_1201, janpoo 12/01 decision 1 A): standing in Drive with the brake
held longer than SOFT_HOLD_BRAKE_NS, the brake release starts cruise standing still also without a close lead or with the
wheel between 20 and 70 degrees; kovapilot/longitudinal/standstill_hold.py then keeps the car standing until the
accelerator, or until the planner starts behind a lead that drives off.
KOVA kova_lowspeedlead_1220 (janpoo 2026-12-20 16:48:27 글 1584115250754617357 'B로 하고 이부분은 현대기아에도 동일하게
적용해줘', 17:00:02 글 1584118165875458091 '시속 몇 이상부터 켤지는 사용자 설정으로 빼자', 17:16:39 'B 가 좋을것 같은데?',
17:26:50 글 1584124912447127553 '승인'): the accelerator press and release, and the brake release while moving (the cluster
speed above AUTO_GAS_TOK_SPEED_KPH, decision B), take the one rule of opendbc/car/kova_auto_cruise_speed.py with the setting
'앞차 없이 켜는 속도' (no_lead_min_kph: the runtime passes the setting, 25 by default): at or above it as before, below it only
with a lead (lead_distance > 0); 0 any
speed (= before). The speed is vEgo, as on the Tesla and the stock longitudinal paths (the moving check of the brake release stays
the cluster speed v_kph). The soft hold and the standing brake release next
to a close lead (wheel below 20 degrees, lead within 20 m) stay as they are, and so does everything else.
KOVA kova_lowspeedlead_1220: 악셀 밟음·뗌·달리며 브레이크 뗌(B)은 설정 속도 이상이면 지금처럼, 밑이면 앞차 있을 때만(0 이면 무관).
서서 0.6초 넘게 밟았다 뗀 언덕 멈춤·서서 앞차 20 m 안 짧은 뗌은 그대로.
"""

from dataclasses import dataclass

from opendbc.car.kova_auto_cruise_speed import no_lead_start_allowed  # KOVA kova_lowspeedlead_1220
from opendbc.car.kova_auto_cruise_speed import lead_counts  # KOVA kova_minspeed_1227

GAS_TOK_NS = 400_000_000              # carrot _gas_tok_timer: accelerator held longer than 0.4 s
AUTO_GAS_TOK_SPEED_KPH = 0            # carrot AutoGasTokSpeed default
GAS_WHILE_BRAKING_NS = 5_000_000_000  # carrot "Cruise off (gas pressed while braking)" timer, with the brake pedal pressed too
MAX_STEERING_ANGLE_DEG = 70.0         # carrot AUTO_CRUISE_MAX_STEERING_ANGLE
LOW_SPEED_STEERING_ANGLE_DEG = 20.0   # carrot brake release below AutoGasTokSpeed
LOW_SPEED_LEAD_DISTANCE_M = 20.0      # carrot "Cruise on (lead car)"
AUTHORITY_WAIT_NS = 500_000_000       # wait for panda controlsAllowed after the release
SOFT_HOLD_BRAKE_NS = 600_000_000      # carrot soft hold: stood in Drive with the brake held longer than 0.6 s
# carrot autoCruiseControl_cancel_timer = 20 * 100 frames (selfdrive/car/cruise.py, 2c380c9be): no automatic start in the
# first 20 s in Drive (janpoo 12/07 19:13 A, kova_drive20s_1207)
DRIVE_AUTO_START_WAIT_NS = 20_000_000_000
# KOVA kova_rebootsteer_1222 (janpoo 12/22 07:30:08 글 1584699521361780758 '주행 중 재부팅 후에 ... 조향은 항시 조향을 켜 놨기 때문에
# 바로 됐어야'): comma (or the process) started again while the car drives - the first readable carState of this process (canValid) is
# already in Drive at this speed or more. There was no shift into Drive in this process, so it is not the departure from a parking lot the
# 20 s are for (kova_drive20s_1207): the wait counts as passed. The pedal moment and every other condition stay (the driver's accelerator or
# brake release still starts it, panda still allows it only on that moment). Standing or slower than this at the first readable carState,
# or any other gear after it, waits as before. 0000084e (12/22 07:27, IONIQ 9): the first readable carState in Drive at 50 km/h, steering
# and cruise came only at the accelerator press 20.3 s later (25.33 s); the first pedal moment after "Getting Ready" was 12.59 s.
# KOVA kova_rebootsteer_1222: 이 프로세스 첫 읽힌 carState 가 이미 D·시속 18 km 이상 = 달리는 중 다시 켜짐 → 20초 지난 것으로(페달 순간은 그대로)
ALREADY_DRIVING_MS = 5.0  # 18 km/h


@dataclass(frozen=True)
class PedalResumeInputs:
  now_ns: int
  enabled: bool
  driving: bool
  cruise_available: bool
  brake_pressed: bool
  gas_pressed: bool
  v_ego: float
  v_ego_cluster: float
  a_ego: float
  steering_angle_deg: float
  blinker: bool
  hold: bool                      # brake hold (AVH) or parking brake
  cancel_pressed: bool
  set_resume_released: bool
  lead_distance: float            # 0 when no lead
  disengage_on_accelerator: bool
  authority: bool                 # panda controls allowed
  entry_ok: bool                  # no NO_ENTRY and the existing entry checks pass
  comma_ready: bool = True        # comma is ready after ignition (the runtime passes CommaStartUp.ready)
  drive_wait: bool = False        # in the first 20 s in Drive (the runtime passes DriveStartWait, janpoo 12/07 19:13 A)
  # KOVA kova_lowspeedlead_1220: the setting '앞차 없이 켜는 속도' (km/h). The runtime always passes the setting it read (DEFAULT_KPH 25
  # when unread or odd); not given = 0 = as before, for the callers that build the inputs themselves (tests, the base comparisons)
  # KOVA kova_lowspeedlead_1220: runtime 은 늘 읽은 설정(못 읽으면 25)을 넘김, 안 주면 0(= 옛 동작)
  no_lead_min_kph: float = 0.0
  # KOVA kova_minspeed_1227 (janpoo 12/27 14:47:03 '2. A'): '앞차 있어도 최저 속도 지킴' (True: the lead does not count in the rule; the soft
  # hold and the standing brake release next to a close lead stay as they are). Not given = False = as before.
  # KOVA kova_minspeed_1227: 지킴 켬이면 규칙에서 앞차 0(언덕 멈춤·서서 앞차 가까이 뗌은 그대로), 안 주면 끔(옛 동작)
  min_speed_lead: bool = False


class DriveStartWait:
  """carrot autoCruiseControl_cancel_timer (janpoo 12/07 19:13 A): full while the gear is not Drive (P, R, N, unknown;
  also from the start), counting down only in Drive. update() returns True while the automatic starts wait.
  KOVA: D가 아니면 20초를 가득 채우고 D에서만 줌(carrot 꼴), 남아 있는 동안 자동으로 안 켬."""

  def __init__(self):
    self.drive_since: int | None = None
    self.first_read = True  # KOVA kova_rebootsteer_1222: no readable carState yet in this process. KOVA: 아직 읽힌 carState 없음

  def update(self, *, in_drive: bool, now_ns: int, v_ego: float | None = None, can_valid: bool = True) -> bool:
    """v_ego (with can_valid): the carState of this step, for the restart while driving (ALREADY_DRIVING_MS); None = as before.
    KOVA kova_rebootsteer_1222: v_ego 를 주면 첫 읽힌 carState 로 '달리는 중 다시 켜짐'을 봄, 안 주면 옛 동작."""
    # an unreadable step (canValid false: the first carState of card before the CAN) counts as before, the first readable one decides
    # KOVA kova_rebootsteer_1222: 못 읽은 걸음(canValid 거짓)은 옛 동작 그대로, 처음 읽힌 걸음이 정함
    if v_ego is not None and self.first_read and can_valid:
      self.first_read = False
      if in_drive and v_ego >= ALREADY_DRIVING_MS:
        self.drive_since = now_ns - DRIVE_AUTO_START_WAIT_NS
        return False
    if not in_drive:
      self.drive_since = None
      return True
    if self.drive_since is None:
      self.drive_since = now_ns
    return now_ns - self.drive_since < DRIVE_AUTO_START_WAIT_NS


def steering_blocks(steering_angle_deg: float) -> bool:
  """carrot AUTO_CRUISE_MAX_STEERING_ANGLE: no automatic start with the wheel turned this far (both starts)."""
  return abs(steering_angle_deg) >= MAX_STEERING_ANGLE_DEG


def accelerator_start_allowed(*, v_ego: float, v_ego_cluster: float, lead_distance: float, blinker: bool) -> bool:
  """carrot's accelerator start conditions, at the accelerator moment (pedal resume and the first start).

  A lead too close for the speed (closer than 0.8 s) starts only below 1 m/s. lead_distance 0: no lead.
  blinker is not a condition any more (kova_blinkerresume_1204, janpoo 12/04 20:46; before, with a blinker it did not
  start, after the close lead check as in carrot); the callers still pass it."""
  if 0 < lead_distance < v_ego * 0.8:
    return v_ego < 1.0
  return int(v_ego_cluster * 3.6 + 0.5) >= AUTO_GAS_TOK_SPEED_KPH


class PedalResume:
  def __init__(self):
    self.cancel_state = False
    self.blocked_until = 0
    self.brake_prev = False
    self.gas_prev = False
    self.gas_since: int | None = None
    self.pending_until: int | None = None
    self.brake_stand_since: int | None = None  # brake held standing in Drive since (soft hold)

  def update(self, i: PedalResumeInputs) -> bool:
    if i.cancel_pressed:
      self.cancel_state = True
    if i.set_resume_released:
      self.cancel_state = False

    brake_released = self.brake_prev and not i.brake_pressed
    standing = int(i.v_ego_cluster * 3.6 + 0.5) == 0
    soft_hold = (brake_released and self.brake_stand_since is not None and
                 i.now_ns - self.brake_stand_since > SOFT_HOLD_BRAKE_NS)
    # carrot counts the soft hold only once its 20 s Drive wait is over (soft_hold_available, cancel timer 0)
    if i.brake_pressed and i.driving and standing and not i.drive_wait:
      if self.brake_stand_since is None:
        self.brake_stand_since = i.now_ns
    else:
      self.brake_stand_since = None
    gas_pressed = i.gas_pressed and not self.gas_prev
    gas_released = self.gas_prev and not i.gas_pressed
    if i.gas_pressed:
      if not self.gas_prev:
        self.gas_since = i.now_ns
      elif i.now_ns - self.gas_since > GAS_TOK_NS and i.a_ego < -0.5 and i.brake_pressed:
        # both pedals: the brake pressed while the accelerator is held (kova_drive2_1201). The deceleration alone also
        # comes with a light accelerator (000007c3 16:38:31-16:38:32.8 at 14-20 km/h, no brake): that blocked the next
        # accelerator press at 16:38:35.58 with every start condition met, while panda allowed controls at 16:38:35.57.
        # KOVA: 브레이크 없이 악셀만 살짝 밟아 느려진 것은 막지 않음(7c3 16:38:35.58 조건 다 맞는데 안 켜짐).
        self.blocked_until = i.now_ns + GAS_WHILE_BRAKING_NS
    self.brake_prev, self.gas_prev = i.brake_pressed, i.gas_pressed

    if i.enabled or i.brake_pressed or i.cancel_pressed or self._blocked(i):
      self.pending_until = None
      return False

    accelerator = gas_pressed or gas_released
    if (brake_released or accelerator) and self._starts(i, brake_released, accelerator, soft_hold):
      self.pending_until = i.now_ns + AUTHORITY_WAIT_NS
    if self.pending_until is None:
      return False
    if i.now_ns > self.pending_until:
      self.pending_until = None
      return False
    if not (i.authority and i.entry_ok):
      return False
    self.pending_until = None
    return True

  def _blocked(self, i: PedalResumeInputs) -> bool:
    return (not i.driving or i.drive_wait or not i.comma_ready or not i.cruise_available or self.cancel_state or i.hold or
            steering_blocks(i.steering_angle_deg) or i.now_ns < self.blocked_until)

  @staticmethod
  def _starts(i: PedalResumeInputs, brake_released: bool, accelerator: bool, soft_hold: bool = False) -> bool:
    v_kph = int(i.v_ego_cluster * 3.6 + 0.5)
    # KOVA kova_lowspeedlead_1220: the one rule (at or above the setting, or a lead; 0 any speed) on vEgo like the stock paths / 한 규칙(vEgo)
    # KOVA kova_minspeed_1227: the lead through lead_counts ('앞차 있어도 최저 속도 지킴'). KOVA: 지킴 켬이면 앞차 0
    no_lead_ok = no_lead_start_allowed(i.v_ego * 3.6, lead_counts(i.lead_distance > 0, i.min_speed_lead), i.no_lead_min_kph)
    if accelerator:
      # the accelerator press or release, at any speed (no AutoGasCancelSpeed floor, janpoo 11/28), also with a turn
      # signal on (kova_blinkerresume_1204); the brake release below too (kova_brakeblinker_1204)
      # KOVA: 깜빡이를 켜도 악셀 밟기·떼기로 켜짐(브레이크 뗌도 같음).
      if i.disengage_on_accelerator:
        return False
      return accelerator_start_allowed(v_ego=i.v_ego, v_ego_cluster=i.v_ego_cluster, lead_distance=i.lead_distance,
                                       blinker=i.blinker) and no_lead_ok
    if brake_released:
      # also with a turn signal on, moving and standing (kova_brakeblinker_1204, janpoo 12/04 22:32 / 22:40 A; before
      # it did not start with the turn signal on, as in carrot)
      # KOVA: 깜빡이를 켜도 브레이크 뗌으로 켜짐(달릴 때·서 있을 때 모두, 나머지 조건은 그대로).
      if v_kph > AUTO_GAS_TOK_SPEED_KPH:
        # KOVA kova_lowspeedlead_1220 (decision B, janpoo 17:16:39 / 17:26:50): moving, the setting too / 달리며 뗌도 설정을 따름
        return no_lead_ok
      if soft_hold:
        # soft hold: standing with the brake held longer than 0.6 s (the wheel limit stays in _blocked)
        return True
      return abs(i.steering_angle_deg) < LOW_SPEED_STEERING_ANGLE_DEG and 0 < i.lead_distance < LOW_SPEED_LEAD_DISTANCE_M
    return False

  def waiting(self) -> bool:
    return not self.cancel_state

  def resume_pending(self) -> bool:
    """KOVA kova_laneturn_1231: a read only (BrakeWait) - a start moment came and this pedal resume still waits up to AUTHORITY_WAIT_NS for
    panda's controls allowed and the entry (pending_until). KOVA: 읽기만 — 다시 켜기 요청을 내고 판다 허락을 기다리는 중."""
    return self.pending_until is not None


# KOVA kova_laneturn_1231 (janpoo 12/31 07:08:47 글 1587955641354293329 'B' = 부모 00:10 글 1587850148330086612 B): the cruise state Lane Turn
# looks at (custom.capnp KovaSelfdriveState.laneTurnCruise, the same names). KOVA: Lane Turn 이 보는 크루즈 상태(capnp 이름 그대로).
CRUISE_OFF, CRUISE_ON, CRUISE_BRAKE_WAIT = "off", "on", "brakeWait"
CRUISE_WAIT_ENDED, CRUISE_CANCEL, CRUISE_MAIN_OFF = "waitEnded", "cancel", "mainOff"
# KOVA kova_turnjit_1231 (janpoo 12/31 14:15:33 글 1588063039008145471 '3. 다'): the one read of that field, for Lane Turn
# (lateral/lane_turn.py _cruise) and the automatic turn signal's turn lamp through the brake wait (navigation/nav_blinker.py), moved here
# from lane_turn.py as it was - the same names, values and reasons. KOVA: 그 칸 읽기 한 곳(Lane Turn·자동 깜빡이), 값·까닭 그대로.
# kovaSelfdriveState comes every 10 ms; older than this it is lost (the 0.5 s of the gateway's other cereal reads, CAR_CONTROL_FRESH_NS):
# then cruise counts as off / 크루즈 상태 칸이 이보다 오래되면 꺼짐으로 봄(게이트웨이 cereal 0.5초와 같음)
CRUISE_FRESH_NS = 500_000_000
CRUISE_STALE = "stale"
CRUISE_REASONS = {CRUISE_WAIT_ENDED: "wait_end", CRUISE_CANCEL: "cancel", CRUISE_MAIN_OFF: "main_off", CRUISE_STALE: "cruise_stale"}


def lane_turn_cruise(sm, now_ns: int) -> str:
  """kovaSelfdriveState.laneTurnCruise of a fresh valid message, CRUISE_STALE otherwise (no message, no logMonoTime or valid, not valid,
  older than CRUISE_FRESH_NS). A message without the field raises (the callers decide). / 새 메시지의 그 칸, 아니면 stale."""
  try:
    kss, mono, valid = sm["kovaSelfdriveState"], int(sm.logMonoTime["kovaSelfdriveState"]), sm.valid["kovaSelfdriveState"]
  except (KeyError, AttributeError, TypeError):
    return CRUISE_STALE
  if not valid or mono <= 0 or not 0 <= now_ns - mono <= CRUISE_FRESH_NS:
    return CRUISE_STALE
  return str(kss.laneTurnCruise)


class BrakeWait:
  """KOVA kova_laneturn_1231 (janpoo 12/31 07:08:47 'B'): '브레이크를 밟는 동안과 뗀 뒤 0.5초는 유지합니다. 그 사이 크루즈가 다시 켜지면
  이어 가고, 안 켜지면 0.5초 뒤 끝냅니다. 취소 버튼으로 끄면 바로 끝냅니다.' - the cruise state of each selfdrived step for Lane Turn, from
  what the step decided (it reads, it decides nothing of the engagement): on while openpilot is enabled; brakeWait from the step in which
  the brake alone ended cruise on a car whose pedal resume engages again (the caller's ended_by_brake: AutoEngageRuntime.brake_ended_cruise,
  the same judgement as its quiet brake), with the pedal resume not cancelled, MAIN on and in Drive, while the brake stays pressed (standing
  or long too) and AUTHORITY_WAIT_NS after the release, also while that pedal resume still waits for panda (resume_pending), so a resume
  engaging in that time goes on with no off step between; a wheel turned 70 degrees or more that holds the resume back changes nothing
  here. The cancel button (PedalResume.cancel_state set again), MAIN off or leaving Drive end it in that step, a release 0.5 s ago
  without cruise on again ends it then. Once it ended a brake press is no wait until cruise was on again. The off values say what
  ended it and stay until cruise is on again (a level for the 20 Hz modeld).
  KOVA: 브레이크 대기 — 페달 다시 켜기 차에서 브레이크만으로 꺼진 걸음부터 밟는 동안 + 뗀 뒤 0.5초(다시 켜기 요청~켬 사이 포함), 취소 버튼·MAIN 끔·D 아님은
  그 걸음에 끝, 끝난 뒤엔 크루즈가 다시 켜질 때까지 대기 아님. 기존 판단(PedalResume·AutoEngageRuntime)은 읽기만."""

  def __init__(self):
    self.state = CRUISE_OFF
    self.released_ns: int | None = None  # the brake release of this wait (None: pressed, or no wait)

  def update(self, *, now_ns: int, enabled: bool, ended_by_brake: bool, resumes_on_pedal: bool, cancel_state: bool,
             cancel_pressed: bool, cruise_available: bool, driving: bool, brake_pressed: bool, resume_pending: bool) -> str:
    """This step's value (one of the CRUISE_* names). enabled: openpilot enabled after this step's state machine (selfdriveState.enabled);
    ended_by_brake: the brake alone ended cruise in this step on a pedal resume car; resumes_on_pedal: AutoEngageRuntime.resumes_on_pedal;
    cancel_state: PedalResume.cancel_state after this step; cancel_pressed: a cancel button in this step's carState; cruise_available: MAIN
    on; driving: Drive with valid CAN (PedalResumeInputs.driving); resume_pending: PedalResume.resume_pending()."""
    if enabled:
      self.state, self.released_ns = CRUISE_ON, None
      return self.state
    if self.state == CRUISE_ON:  # cruise ends in this step
      self.released_ns = None
      if cancel_pressed:
        self.state = CRUISE_CANCEL
      elif not cruise_available:
        self.state = CRUISE_MAIN_OFF
      elif ended_by_brake and resumes_on_pedal and not cancel_state and driving:
        self.state = CRUISE_BRAKE_WAIT
      else:
        self.state = CRUISE_OFF
      return self.state
    if self.state != CRUISE_BRAKE_WAIT:
      return self.state  # the off values stay until cruise is on again
    if cancel_pressed or cancel_state:
      self.state = CRUISE_CANCEL
    elif not cruise_available:
      self.state = CRUISE_MAIN_OFF
    elif not driving or not resumes_on_pedal:
      self.state = CRUISE_OFF
    elif brake_pressed:
      self.released_ns = None
    else:
      if self.released_ns is None:
        self.released_ns = now_ns
      if now_ns - self.released_ns > AUTHORITY_WAIT_NS and not resume_pending:
        self.state = CRUISE_WAIT_ENDED
    if self.state != CRUISE_BRAKE_WAIT:
      self.released_ns = None
    return self.state
