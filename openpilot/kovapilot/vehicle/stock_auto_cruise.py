"""Automatic cruise with stock longitudinal panda flag (ALT_EXP_STOCK_AUTO_CRUISE), chosen once per vehicle session.

card sets the flag in CarParams.alternativeExperience before pandad configures panda safety when engagement.auto_cruise
is on and the car supports it (Hyundai/Kia CAN-FD angle steering with camera SCC and stock longitudinal, opendbc
stock_auto_cruise.py). With the flag the car controller presses SET (MAIN first when it is off) towards the camera at the
driver accelerator press or release in Drive, and panda allows only those copies. A changed setting reaches panda from
the next start; turning it off stops the presses at once (card clears the controller stock_auto_cruise_allowed).
"""
from opendbc.car.hyundai.stock_auto_cruise import stock_auto_cruise_enabled, stock_auto_cruise_supported
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from openpilot.kovapilot.vehicle.can_main_steer import can_auto_set_enabled  # KOVA kova_canmain_1209
from openpilot.kovapilot.vehicle.can_main_steer import can_stock_main_steer_available  # KOVA kova_canmain2_1210

IGNORED_SAFETY_MODELS = ("noOutput", "silent")


def stock_auto_cruise_available(CP) -> bool:
  # KOVA kova_canmain_1209 (janpoo 12/09 20:40 'can 은 main 을 켜는 것 자체가 조향', 21:01 승인 ①B·②A): Hyundai/Kia CAN with
  # stock longitudinal too (janpoo 20:20 'CAN 차 ... 자동 크루즈까지 켜면 set 도'): the CLU11 MAIN and SET copies of opendbc
  # can_main_steer.py by the CAN FD rules. KOVA kova_canmain_1209: CAN 순정 종방향 차도 자동 크루즈 지원(링크 '지원 안 함' → 지원).
  # KOVA kova_canmain2_1210: the stock longitudinal CAN cars only (openpilot longitudinal CAN takes the openpilot automatic
  # engagement, vehicle/pedal_resume.py). KOVA kova_canmain2_1210: 순정 종방향 CAN 만(openpilot 종방향 CAN 은 openpilot 자동 켜기).
  if can_stock_main_steer_available(CP):
    return True
  if CP.passive or CP.dashcamOnly or CP.notCar or len(CP.safetyConfigs) == 0 or not stock_auto_cruise_supported(CP):
    return False
  models = [config.safetyModel for config in CP.safetyConfigs]
  return models[-1] == "hyundaiCanfd" and all(model in IGNORED_SAFETY_MODELS for model in models[:-1])


def stock_auto_cruise_flag(CP) -> bool:
  # KOVA kova_canmain_1209: the CAN automatic cruise (STOCK_AUTO_CRUISE with HYUNDAI_CAN_MAIN_STEER). KOVA: CAN 자동 크루즈 비트
  return stock_auto_cruise_enabled(CP) or can_auto_set_enabled(CP)


def apply_stock_auto_cruise(CP, requested: bool) -> bool:
  """Set or clear the flag on a CarParams builder; returns whether it is set."""
  enabled = requested and stock_auto_cruise_available(CP)
  if enabled:
    CP.alternativeExperience |= ALTERNATIVE_EXPERIENCE.STOCK_AUTO_CRUISE
  else:
    CP.alternativeExperience &= ~ALTERNATIVE_EXPERIENCE.STOCK_AUTO_CRUISE
  return enabled
