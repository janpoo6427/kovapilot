"""Hyundai / Kia CAN-FD stop and go with openpilot longitudinal (kova_stopgo2_1223).

janpoo 2026-12-23 16:11:02 (message 1585192997786484787): the end of a stop presses down, the start jumps, and the hill hold
only has to work like the car's own; 16:42:17 (message 1585200864056975502) 'as recommended' = 1 A, 2 A and 3 A of the review
(kova_stopgo_1223 RESULT 6) with the safety rules of the parent's plan (message 1585201890533314652).

1 The end of a stop (LongControl's stopping state; longcontrol.py calls apply_stop_go on every output):
- the request follows the plan: min(the planner's target, 0). A stronger plan is sent as it is, never above 0. The stock
  stopping state ramps from its last output by 1 m/s^2 a second down to CarParams.stopAccel (-2.0) without the plan: about
  -1.2 as the car stands, -2.0 about 0.8 s later (log 00000851 2026-12-23, 14 stops: 0.74-1.08 m/s^2 over the plan).
- standing (carState.standstill) for STOP_ZERO_NS: 0, the stop request (StopReq) stays on as before (carrot, sunnypilot and the
  stock Ioniq stand with 0 and StopReq).
- safety a: the wheels rolling while held at 0 (not standing, or rolling back as the standstill hold sees it: carState.
  kovaRollingBackward faster than REGRAB_BACK_SPEED) - stopAccel at once (the car controller's step of the sent value as before)
  until this stop ends, never 0 again in it. An uphill seen while held at 0 does the same.
- safety b: an uphill of HOLD_MIN_PITCH_DEG or more (the standstill hold's calibrated pitch and threshold; unknown = not) seen
  before that: this stop as before (the stock ramp to -2.0; the standstill hold, where the car has it, holds at -2.0 as before).
2 The start (launch_profile.py, the go cap; its numbers are here): after the stop request ends (the standing release confirm of
  0.5 s as before) the planner's target is at most GO_CAP_ACCEL until the wheels roll faster than GO_CAP_ROLL_SPEED, then it
  rises from there at the personality's rise (the table as it is). It ends at once (to what it gives without it) after GO_CAP_NS,
  rolling back (the hold's judgement) or on an uphill (no cap there, as before). Decelerations are not capped.
Only Hyundai / Kia CAN-FD with openpilot longitudinal (stop_go_available); Hyundai CAN (SCC12) and every other car as before.
KOVA: (kova_stopgo2_1223, 장푸님 12/23 16:11:02 글 1585192997786484787 · 16:42:17 글 1585200864056975502 '추천대로 진행해줘')
현대·기아 CAN-FD + 콤마 종방향만 — ① 서라 상태 가속 = min(계획 목표, 0)(계획이 더 세면 그대로, 양수 0) · 선 뒤 0.2초 지나면 0
(StopReq 1 그대로) · 0 으로 잡는 동안 바퀴가 구르면(선 표시 꺼짐 또는 밀림 방지의 뒤로 굴러감) 곧바로 -2.0, 그 정차 끝까지 0 다시
안 감 · 밀림 방지와 같은 경사 1.5° 넘는 오르막이면 그 정차는 지금 그대로(0 으로 잡는 중에 보이면 곧바로 -2.0) · ② 출발: StopReq
끈 뒤(0.5초 확인 그대로) 바퀴가 시속 0.4 km(0.11 m/s) 넘게 구를 때까지 +0.3 안, 구르면 +0.3 에서 성향 오름, 1.5초·뒤로 밀림·
오르막이면 곧바로 묶음 없는 값(launch_profile.py). 현대 CAN 차·다른 브랜드는 바이트 같음.

kova_sorstopfix_1229 (janpoo 2026-12-29 13:18:25 message 1587323885022351382 'CAN and CAN FD differ only in how they send, the
calculation and the target are the same logic'; 14:06:19 message 1587335941247467652 '1. B'): 1 and 2's one step on Hyundai / Kia
CAN with openpilot longitudinal too (stop_go_hyundai_kia: CAN and CAN-FD; the same numbers) - 'Only Hyundai / Kia CAN-FD' above
is now CAN-FD and CAN. stop_go_available stays the CAN-FD gate of what needs a radar lead or is CAN-FD's own (stand_creep.py, the
go cap's first step behind a radar lead - launch_profile.LaunchProfile.go_soft_on). CAN carstate has no kovaRollingBackward
(always False): there safety a sees the rolling by the wheels only (carState.standstill off).
KOVA: (kova_sorstopfix_1229, 장푸님 12/29 13:18:25 'CAN·CAN FD 는 전달 방식만 다르고 계산·목표는 같은 로직' · 14:06:19 글
1587335941247467652 '1. B') ① 서라 상태 끝·② 출발 +0.3 한 단을 현대·기아 CAN 콤마 종방향에도 같은 숫자로(stop_go_hyundai_kia) —
위 'CAN-FD 만'·'현대 CAN 차 바이트 같음'을 갈음 · 레이더 앞차를 쓰는 것(다가감·레이더 앞차 뒤 +0.15 첫 단)은 stop_go_available
(CAN-FD) 그대로 · CAN 은 뒤로 굴러감 비트가 없어 0 중 '구름'은 바퀴(선 표시 꺼짐)로만 봄.

kova_longsm4_1231 (janpoo 2026-12-31 23:05:20 message 1588196366163902517 -> the parent's decision 1588196963432529921 '정한 것' 3, 4):
with the CAN-FD SCC stop form of this start (CarParams.kovaFlags CANFD_STOP_FORM - card sets it on its cars, car_stop_form.py; opendbc
car/hyundai/canfd_stop_form.py) 1 asks 0 instead of min(plan, 0) while the car is slower than the form's ENTRY_SPEED (0.7 m/s): the car
controller sends StopReq with 0 there and the car stops by itself. a and b come first (as they are), and a plan below stopAccel (a
stronger brake, E1) is sent as it is. Without the bit: as before.
KOVA: (kova_longsm4_1231) 정차 칸 꼴 비트가 있는 시동이면 ① 이 시속 2.5 km(0.7 m/s) 밑에서 min(계획, 0) 대신 0(차 칸은 StopReq + 0 —
차가 스스로 섬) · 안전 a·b 가 먼저(그대로) · stopAccel 밑 계획(E1 같은 센 제동)은 그대로 · 비트 없으면 그대로.
"""
import math

from opendbc.car.hyundai.canfd_stop_form import ENTRY_SPEED as STOP_FORM_ENTRY_SPEED  # KOVA kova_longsm4_1231
from opendbc.car.hyundai.canfd_stop_form import stop_form_enabled  # KOVA kova_longsm4_1231
from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.car.structs import car
from openpilot.common.realtime import DT_CTRL
from openpilot.kovapilot.longitudinal.standstill_hold import HOLD_MIN_PITCH_DEG, REGRAB_BACK_SPEED

LongCtrlState = car.CarControl.Actuators.LongControlState

STOP_ZERO_NS = 200_000_000     # 1: standing this long, the request is 0 (StopReq on). KOVA: 선 뒤 0.2초 지나면 0
GO_CAP_ACCEL = 0.3             # 2: m/s^2 at most after StopReq ends until the wheels roll. KOVA: 구르기 전 +0.3 안
GO_CAP_ROLL_SPEED = 0.4 / 3.6  # 2: m/s, the wheels roll (0.4 km/h, 0.11 m/s). KOVA: 시속 0.4 km 넘으면 구름
GO_CAP_NS = 1_500_000_000      # 2: the cap ends after this long at the latest, at once. KOVA: 1.5초 지나면 곧바로 풂


def stop_go_available(CP) -> bool:
  """Hyundai / Kia CAN-FD with openpilot longitudinal (HyundaiFlags.CANFD, as the standstill hold's hold_available without its
  angle steering flag). KOVA: 현대·기아 CAN-FD + 콤마 종방향."""
  return (getattr(CP, "brand", "") == "hyundai" and bool(getattr(CP, "flags", 0) & HyundaiFlags.CANFD) and
          bool(getattr(CP, "openpilotLongitudinalControl", False)))


def stop_go_hyundai_kia(CP) -> bool:
  """KOVA kova_sorstopfix_1229 (janpoo 12/29 14:06:19 '1. B'): 1 (the end of a stop) and 2 (the go cap's one step) - Hyundai / Kia
  with openpilot longitudinal, CAN and CAN-FD (stop_go_available without its CAN-FD flag). KOVA: 현대·기아 CAN·CAN-FD + 콤마 종방향."""
  return getattr(CP, "brand", "") == "hyundai" and bool(getattr(CP, "openpilotLongitudinalControl", False))


def uphill(pitch: float) -> bool:
  """The standstill hold's uphill: the calibrated pitch (degrees, nose up above 0) at HOLD_MIN_PITCH_DEG or more; unknown: not."""
  return math.isfinite(pitch) and pitch >= HOLD_MIN_PITCH_DEG


def rolling_back(rolling_backward: bool, v_ego: float) -> bool:
  """The standstill hold's rolling back: carState.kovaRollingBackward faster than REGRAB_BACK_SPEED."""
  return bool(rolling_backward) and v_ego > REGRAB_BACK_SPEED


class StopHold:
  """1 for one LongControl: the stopping state's output (the module text). A new stop (the state not stopping) starts over."""
  def __init__(self, available: bool, car_form: bool = False):
    self.available = available
    self.car_form = bool(available and car_form)  # KOVA kova_longsm4_1231: the CAN-FD SCC stop form of this start
    self._reset()

  def _reset(self) -> None:
    self.standing_frames: int | None = None  # frames since the car stood in this stop (None: not standing)
    self.zero = False      # held at 0. KOVA: 0 으로 잡는 중
    self.rolled = False    # a: stopAccel until this stop ends. KOVA: 구름(또는 0 중 오르막) → 정차 끝까지 -2.0
    self.uphill = False    # b: an uphill before 0, this stop as before. KOVA: 오르막 → 그 정차는 지금 그대로

  def update(self, stopping: bool, standstill: bool, rolling_backward: bool, v_ego: float, a_target: float, output: float,
             stop_accel: float, pitch: float) -> float:
    """`output` is the stock state's output of this frame (the stopping ramp, or pid / off), returned when nothing applies."""
    if not self.available:
      return output
    if not stopping:
      self._reset()
      return output
    if self.zero and not self.rolled and (not standstill or rolling_back(rolling_backward, v_ego) or uphill(pitch)):
      self.rolled = True
    if self.rolled:
      return float(stop_accel)
    if not self.zero and uphill(pitch):
      self.uphill = True
    if self.uphill:
      return output
    if standstill:
      self.standing_frames = 0 if self.standing_frames is None else self.standing_frames + 1
      if self.standing_frames * DT_CTRL * 1e9 >= STOP_ZERO_NS - 1:
        self.zero = True
    else:
      self.standing_frames = None
    if self.zero:
      return 0.0
    # KOVA kova_longsm4_1231 (the module text): with the stop form slower than its entry speed 0 (StopReq on, the car stops by itself);
    # a plan below stopAccel as before. KOVA: 정차 칸 꼴 — 시속 2.5 km 밑 0(stopAccel 밑 계획은 그대로)
    if self.car_form and v_ego < STOP_FORM_ENTRY_SPEED and a_target >= stop_accel:
      return 0.0
    return min(float(a_target), 0.0)


def apply_stop_go(loc, CS, a_target: float, output_accel: float) -> float:
  """longcontrol.py, every frame just before the output is clipped: 1 on the stopping state's output (LongControl.kova_pitch_deg:
  the calibrated pitch controlsd sets just before LongControl.update, nan without it). Other cars: output_accel as it is.
  KOVA: LongControl 출력 바로 앞 — 현대·기아 CAN-FD 콤마 종방향의 서라 상태만 바꿈, 그 밖 그대로."""
  hold = getattr(loc, "kova_stop_hold", None)
  if hold is None:
    # KOVA kova_sorstopfix_1229 (janpoo 12/29 14:06:19 '1. B'): Hyundai / Kia CAN too. KOVA: 현대·기아 CAN 도 같은 셈
    # KOVA kova_longsm4_1231: + the CAN-FD SCC stop form of this start (CarParams.kovaFlags CANFD_STOP_FORM). KOVA: + 정차 칸 꼴 비트
    hold = loc.kova_stop_hold = StopHold(stop_go_hyundai_kia(loc.CP), car_form=stop_form_enabled(loc.CP))
  if not hold.available:
    return output_accel
  return hold.update(loc.long_control_state == LongCtrlState.stopping, bool(CS.standstill),
                     bool(getattr(CS, "kovaRollingBackward", False)), float(CS.vEgo), float(a_target), output_accel,
                     float(loc.CP.stopAccel), float(getattr(loc, "kova_pitch_deg", math.nan)))
