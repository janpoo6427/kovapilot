"""KOVA kova_longsm4_1231 (janpoo 2026-12-31 23:05:20 message 1588196366163902517 '모든 판단을 검토하고 최종 결정만 물어봐' -> the parent's
decision 1588196963432529921 '정한 것' 3, 4, 7 - stage 4 of one standstill / launch / follow state): the cars of the Hyundai / Kia CAN-FD SCC
stop form (opendbc car/hyundai/canfd_stop_form.py, the module text there).
KOVA kova_longdef1_0101 (janpoo 2027-01-01 11:51:21 message 1588389137247903807 '사용자 설정에서 빼고 … 콤마 종방향의 기본 코드로 넣고',
16:03:44 message 1588452651727855728, 16:11:43 message 1588454663777296435): no setting - on for every car it is for, as the switch
cruise.car_stop_form on was (it was off by default); the switch is out of the catalog.
- the cars: car_stop_form_car - the stand creep's (stand_creep.creep_car; lead_go_one.py is gone since kova_longdef2_0101:
  Hyundai / Kia CAN-FD with openpilot longitudinal and a radar - the Ioniq 9, the EV9). Hyundai / Kia CAN (the Sorento), Tesla, VW MEB and
  every other car: never.
- card, once per start (apply_car_stop_form): a car it is for - CarParams.kovaFlags CANFD_STOP_FORM; another Hyundai - the bit cleared (no
  bit, the same bytes as before); another brand - untouched.
- with the bit (car_stop_form_on): the car controller sends the form, stop_go.py asks 0 below the form's entry speed, controlsd fills
  CarControl.kovaPlanJerk with plan_jerk_now.
KOVA: 정차 칸 꼴 — 설정 없음, 대상 차(다가감과 같은 문: 현대·기아 CAN-FD 콤마 종방향·레이더 — 아이오닉 9·EV9)면 card 가 시동마다 한 번
kovaFlags 비트를 늘 세움(옛 스위치 켬과 같음 — 옛 기본은 끔) · 그 밖 현대 차는 비트를 지움(바이트 같음) · 다른 브랜드는 손 0.
"""
import math

from openpilot.kovapilot.longitudinal.stand_creep import creep_car


def car_stop_form_car(CP) -> bool:
  """the cars the stop form is for (CarParams; None or unreadable: no) - the stand creep's door, read here since kova_longdef2_0101 (the
  one place needs no car door: lead_go_one.py is gone). KOVA: 대상 차(다가감과 같은 문 — lead_go_one.py 지움 뒤 여기서 바로)."""
  try:
    return bool(creep_car(CP))
  except Exception:
    return False


def apply_car_stop_form(CP) -> bool:
  """card, once per start on its CarParams builder (before CarParams is written): the bit set on a car it is for, else cleared; on a
  Hyundai only (the bit means something there only, opendbc kova_flags.py). Returns the bit; never raises (no bit then).
  KOVA: card 시동마다 한 번 — 대상 차면 비트, 아니면 지움(현대만)."""
  try:
    if getattr(CP, "brand", "") != "hyundai":
      return False
    from opendbc.car.hyundai.values import HyundaiKovaFlags
    from opendbc.car.kova_flags import kova_flags
    bit = int(HyundaiKovaFlags.CANFD_STOP_FORM)
    on = car_stop_form_car(CP)
    CP.kovaFlags = (kova_flags(CP) | bit) if on else (kova_flags(CP) & ~bit)
    return bool(on)
  except Exception:
    return False


def car_stop_form_on(CP) -> bool:
  """this start's bit (opendbc canfd_stop_form.stop_form_enabled: the bit on a Hyundai / Kia CAN-FD car); never raises: off then."""
  try:
    from opendbc.car.hyundai.canfd_stop_form import stop_form_enabled
    return getattr(CP, "brand", "") == "hyundai" and stop_form_enabled(CP)
  except Exception:
    return False


def plan_jerk_now(long_plan) -> float:
  """the plan's jerk now - longitudinalPlan.jerks[0], the MPC's (carrot's jTargetNow is that same first MPC value); 0 when missing or not a
  finite number. KOVA: 계획 jerk 지금(MPC 첫 값), 없으면 0."""
  try:
    jerks = long_plan.jerks
    j = float(jerks[0]) if len(jerks) else 0.0
  except Exception:
    return 0.0
  return j if math.isfinite(j) else 0.0
