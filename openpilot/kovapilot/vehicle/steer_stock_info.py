"""KOVA kova_labinfo_1209 (janpoo 12/09 09:17:23 '콤마가 조향중일때는 항상 많은 정보를 최대한 받을 수 있어야해 … hda, lfa 가 켜져야
주변 물체정보가 나온다 … 계획을 다시 수립해보자', 10:05:37 '맞아 실험실 기능으로 별도의 브랜치어서 작업하고'): labs.steer_stock_info
(labs, default off) - keep the stock camera info while openpilot steers, step 2 of the plan of 09:27.

- While openpilot steers, panda does not forward the car's own 0x4B9 (the navigation frame) to the stock camera: in the rlogs the
  camera HDA went off right after a car 0x4B9 (kova_lcaready_1209 106/106), and the stock camera gives its nearby cars, lane lines
  and lane information only with its HDA and LFA on. While openpilot does not steer it is forwarded as before (opendbc safety
  hyundai_canfd.h hyundai_canfd_fwd_hook, lateral_controls_allowed).
- The panda flag ALTERNATIVE_EXPERIENCE.STEER_STOCK_INFO is chosen once per vehicle session (card, apply_steer_stock_info): the
  setting on under the labs switch (its setting dependency, the same judgement as the app: setting_conditions.setting_effective)
  and a car whose panda forwards the car 0x4B9 to the camera with our 0x4B9 wake up and 0x4A3 copy (stock_hda_road_available:
  Hyundai/Kia CAN FD angle steering with openpilot longitudinal), so a change applies from the next start.
- Only panda follows the flag; the car code sends the same frames with it on or off. Off: everything as before.
KOVA kova_labinfo_1209: 조향 중 순정 정보 늘 켬(실험실, 기본 끔) — 실험실 기능 켬 ∧ 설정 켬 ∧ 지원 차면 판다 비트(다음 시동부터), 판다는
콤마 조향 중 차 0x4B9 를 카메라로 안 넘김(조향 아닐 땐 지금처럼). 차 코드가 보내는 장은 그대로. 끔 = 지금 그대로.
"""
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from openpilot.kovapilot.vehicle.stock_hda_road import _apply, _read, stock_hda_road_available

STEER_STOCK_INFO_KEY = "labs.steer_stock_info"
FLAG = ALTERNATIVE_EXPERIENCE.STEER_STOCK_INFO


def steer_stock_info_available(CP) -> bool:
  """This car and start take the flag (card apply_steer_stock_info; condition steerStockInfo, gateway/apply_states.py): the
  cars whose panda forwards the car 0x4B9 to the camera and sends our 0x4B9 wake up and 0x4A3 copy (vehicle/stock_hda_road.py)."""
  return stock_hda_road_available(CP)


def read_steer_stock_info(store) -> bool:
  """The saved value (labs.steer_stock_info 1); card runs it under the labs switch (read_steer_stock_info_effective)."""
  return _read(store, STEER_STOCK_INFO_KEY)


def read_steer_stock_info_effective(store) -> bool:
  """The value the car runs: the saved value while the labs switch is on, else off (its setting dependency, judged like the app
  by config/setting_conditions.setting_effective; the car condition is apply_steer_stock_info's); off when unreadable."""
  from openpilot.kovapilot.config.kova_params import KovaParamsError, bundled_setting
  from openpilot.kovapilot.config.setting_conditions import setting_effective
  try:
    return setting_effective(bundled_setting(STEER_STOCK_INFO_KEY), store.values()) == 1
  except (KovaParamsError, RuntimeError, KeyError, OSError):
    return False


def apply_steer_stock_info(CP, requested: bool) -> bool:
  """Set or clear the flag on a CarParams builder; returns whether it is set."""
  return _apply(CP, requested and steer_stock_info_available(CP), FLAG)


def steer_stock_info_enabled(CP) -> bool:
  """The flag in this start's CarParams on a car that takes it."""
  return bool(int(CP.alternativeExperience) & FLAG) and steer_stock_info_available(CP)
