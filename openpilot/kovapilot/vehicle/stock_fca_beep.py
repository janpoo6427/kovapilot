"""KOVA kova_fcabeep_1230 (janpoo 12/30 18:08:22 글 1587759242549403780 '18:06 쯤에는 계기판에 전방 추돌 경보는 뜬것 같은데 경고음이 없었어 이것도
같이 봐줘', 21:24:43 글 1587808656353796249 'A' — 계획 ③ '콤마가 차 앞 카메라 경고를 읽어서 콤마도 BRAKE! 경고음'): on the IONIQ 9 only, the car's
front camera collision warning (carState.stockFcw - opendbc update_canfd sets it for that car alone from CCNC_0x161 ALERTS_1 1
WARNING_ONLY_CAR_CENTER) also raises comma's own forward collision warning: the very fcw event of the planner / model FCW in selfdrived ('BRAKE!'
/ 'Risk of Collision', VisualAlert.fcw, AudibleAlert.warningSoft, at least 2 s while it lasts), one fcw a step, so both at once are one alert
and one sound. The stock stockFcw event stays an event without an alert for every car (events.py), so no other car gets a new sound; the
Hyundai CAN cars and the other brands that fill stockFcw keep it silent as before. CAN not valid: nothing (the car events read stockFcw only
with valid CAN too).
KOVA: 아이오닉 9 만 — 차 앞 카메라 충돌 경고(stockFcw, CAN 유효)면 콤마 자기 FCW 와 같은 fcw 이벤트 하나('BRAKE!'·warningSoft, 콤마 FCW 와 같은
때면 하나). 다른 차(현대 CAN·다른 CAN-FD·다른 브랜드)는 stockFcw 가 있어도 소리 0 그대로."""
from opendbc.car.hyundai.values import CAR


def stock_fca_beep_car(CP) -> bool:
  """The car whose stock camera collision warning gives comma's fcw: the IONIQ 9 alone."""
  return CP is not None and CP.carFingerprint == CAR.HYUNDAI_IONIQ_9


def stock_fca_fcw(CP, CS) -> bool:
  """This step's stock camera collision warning on that car, with valid CAN."""
  return bool(CS.stockFcw) and bool(CS.canValid) and stock_fca_beep_car(CP)
