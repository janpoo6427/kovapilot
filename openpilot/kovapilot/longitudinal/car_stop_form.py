"""KOVA kova_longsm4_1231 (janpoo 2026-12-31 23:05:20 message 1588196366163902517 '모든 판단을 검토하고 최종 결정만 물어봐' -> the parent's
decision 1588196963432529921 '정한 것' 3, 4, 7 and its change of 01/01 02:4x, the switch off by default - stage 4 of one standstill / launch /
follow state): the switch and the cars of the Hyundai / Kia CAN-FD SCC stop form (opendbc car/hyundai/canfd_stop_form.py, the module text there).
- the cars: car_stop_form_car - the ones following the lead off in one place is for (lead_go_one.lead_go_one_car = stand_creep.creep_car:
  Hyundai / Kia CAN-FD with openpilot longitudinal and a radar - the Ioniq 9, the EV9). Hyundai / Kia CAN (the Sorento), Tesla, VW MEB and
  every other car: never.
- the setting CAR_STOP_FORM_KEY, off by default (the car side has no closed loop model here - the SCC and the brakes: the stop and the start
  are checked on the car); card reads it once per start (apply_car_stop_form): on and a car it is for - CarParams.kovaFlags CANFD_STOP_FORM,
  so it applies from the next start; off, not readable or another car - no bit, the same bytes.
- with the bit (car_stop_form_on): the car controller sends the form, stop_go.py asks 0 below the form's entry speed, controlsd fills
  CarControl.kovaPlanJerk with plan_jerk_now.
KOVA: 정차 칸 꼴 스위치(기본 끔 — 차 칸은 모형이 없어 차에서 확인)와 대상 차(따라 출발 한 곳과 같은 문: 현대·기아 CAN-FD 콤마 종방향·레이더 —
아이오닉 9·EV9) · card 가 시동마다 한 번 읽어 kovaFlags 비트(다음 시동부터) · 끔·못 읽음·다른 차는 비트 0(바이트 같음).
"""
import math

from openpilot.kovapilot.longitudinal.lead_go_one import lead_go_one_car

CAR_STOP_FORM_KEY = "cruise.car_stop_form"


def car_stop_form_car(CP) -> bool:
  """the cars the stop form is for (CarParams; None or unreadable: no). KOVA: 대상 차(따라 출발 한 곳과 같은 문)."""
  return lead_go_one_car(CP)


def read_car_stop_form_saved(params) -> int:
  """the saved CAR_STOP_FORM_KEY (0 off, 1 on, the default 0 when not saved); never raises: the error value 0 then."""
  try:
    from openpilot.kovapilot.config.kova_params_cache import kova_values
    value = kova_values(params)[CAR_STOP_FORM_KEY]
    return value if type(value) is int and value in (0, 1) else 0
  except Exception:
    return 0


def read_car_stop_form(params, CP) -> bool:
  """the setting as the car runs it (car_effective - off without openpilot longitudinal or when not saved on); never raises: off then."""
  try:
    from openpilot.kovapilot.config.kova_params import bundled_setting
    from openpilot.kovapilot.config.kova_params_cache import kova_values
    from openpilot.kovapilot.config.setting_conditions import car_effective
    return car_effective(bundled_setting(CAR_STOP_FORM_KEY), kova_values(params), CP, params) == 1
  except Exception:
    return False


def apply_car_stop_form(CP, params) -> bool:
  """card, once per start on its CarParams builder (before CarParams is written): the bit set with the setting on a car it is for, else
  cleared; on a Hyundai only (the bit means something there only, opendbc kova_flags.py). Returns the bit; never raises (no bit then).
  KOVA: card 시동마다 한 번 — 설정 켬 ∧ 대상 차면 비트, 아니면 지움(현대만)."""
  try:
    if getattr(CP, "brand", "") != "hyundai":
      return False
    from opendbc.car.hyundai.values import HyundaiKovaFlags
    from opendbc.car.kova_flags import kova_flags
    bit = int(HyundaiKovaFlags.CANFD_STOP_FORM)
    on = car_stop_form_car(CP) and read_car_stop_form(params, CP)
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
