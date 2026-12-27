"""KOVA kova_teslatick_1219 (janpoo 12/19 17:19:10 '1. A', 17:27:18 '추천대로 진행해봐' = plan 1583761776565293089): the Tesla accelerator
sync wheel tick panda flag (ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC, its Tesla meaning on the Gen2 layout: opendbc
tesla/stock_set_speed_tick.py TICK_FLAG), chosen once per vehicle session.

card sets the flag in CarParams.alternativeExperience before pandad configures panda safety when cruise.accelerator_sync is on, the
accelerator does not disengage (DisengageOnAccelerator off) and the car takes it (the Model Y HW4.5 with openpilot longitudinal and the
tesla safety mode, opendbc tesla_set_speed_tick_supported). With the flag the car controller raises the TACC number toward the sync target
with copies of one right scroll wheel tick up and panda lets only that frame through. A changed setting reaches panda from the next
start; turning it off stops the ticks at once (card clears the controller stock_set_speed_tick_allowed and the bridge drops its target).
Only a car that takes it is touched: on every other car the bit keeps its Hyundai meaning and value (apply_stock_hda_sync runs first).
KOVA kova_teslatick_1219: 테슬라 악셀 동기화 휠 올림 판다 비트(4096 의 테슬라 뜻) — 설정 켬·악셀 해제 끔·지원 차(HW4.5·콤마 종방향·tesla 안전 모드)면
시동 때 켬. 다른 차는 손 0(현대 뜻 그대로).
"""
from opendbc.car.tesla.stock_set_speed_tick import TICK_FLAG, tesla_set_speed_tick_car

IGNORED_SAFETY_MODELS = ("noOutput", "silent")


def set_speed_tick_car(CP) -> bool:
  """The measured Gen2 Tesla with the tesla safety mode, any longitudinal (config/setting_conditions.py: then the openpilot longitudinal state)."""
  if CP.passive or CP.notCar or len(CP.safetyConfigs) == 0 or not tesla_set_speed_tick_car(CP):
    return False
  models = [config.safetyModel for config in CP.safetyConfigs]
  return models[-1] == "tesla" and all(model in IGNORED_SAFETY_MODELS for model in models[:-1])


def set_speed_tick_available(CP) -> bool:
  """This car and start take the flag: that car with openpilot longitudinal."""
  return set_speed_tick_car(CP) and bool(CP.openpilotLongitudinalControl)


def apply_set_speed_tick(CP, requested: bool) -> bool:
  """Set or clear the flag on a CarParams builder of a car that takes it; returns whether it is set. Another car is not touched."""
  if not set_speed_tick_available(CP):
    return False
  if requested:
    CP.alternativeExperience |= TICK_FLAG
  else:
    CP.alternativeExperience &= ~TICK_FLAG
  return requested
