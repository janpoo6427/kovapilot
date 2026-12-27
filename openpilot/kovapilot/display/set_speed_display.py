"""KOVA kova_teslasetnum_1219 (janpoo 12/19 17:19:10 '화면의 표시 설정 숫자와 콤마의 목표 설정과 같았으면 하거든 내부적으로 콤마가
속도를 줄이더라도 어쨌든 tacc의 목표속도와 콤마의 목표 속도 표시가 같았으면해', 17:27:18 '추천대로 진행해봐' = X): the set speed number
the comma screen draws. On a Tesla (stock_plan.stock_plan_only, PCM cruise) with TACC on it is the TACC number, the number on the car's
screen (carState.cruiseState.speedCluster), also while the road speed limit sync holds the comma target under it (that target shows
next to it as LIMIT, longitudinal/limit_display.py) or a comma target is over it. Everything else as before: carState.vCruiseCluster,
the same value. Only the drawing: carState, the planner, hudControl.setSpeed and what goes to the car stay, and so does when the
screen draws a number (its 0 < number < 255).
KOVA: 콤마 화면 설정 숫자 - 테슬라 TACC 켬이면 TACC 숫자(차 화면과 같은 숫자), 도로 제한으로 낮춘 콤마 목표는 옆 LIMIT 만 · 그 밖은
지금 그대로(vCruiseCluster 같은 값) · 그리기만(carState·계획기·hudControl·차로 보내는 것·숫자를 그리는 조건 손 0).
"""
from math import isfinite

from openpilot.common.constants import CV
from openpilot.kovapilot.longitudinal.stock_plan import stock_plan_only

SET_SPEED_NA = 255  # the screens' no set speed (hud_renderer.py SET_SPEED_NA). KOVA: 설정 속도 없음
# a TACC number under this is none (opendbc car/tesla/carstate.py floors the cruise speed at 1e-3 m/s). KOVA: 그 밑은 숫자 아님
TACC_MIN_KPH = 1.0
# the TACC number within this of vCruiseCluster (no comma target): vCruiseCluster itself. KOVA: 같으면 그 값 그대로
SAME_KPH = 0.05


def set_speed_kph(car_state, CP) -> float:
  """The set speed the comma screen draws, in km/h as carState.vCruiseCluster: the TACC number on a Tesla with TACC on while the
  screen draws a number now, else vCruiseCluster. CP: the UI's CarParams (ui_state.CP, None before it is read). Anything odd
  (no CP, another car, TACC off, a TACC number of 0 or out of range, an error): vCruiseCluster, nothing raised past it."""
  cluster = car_state.vCruiseCluster
  try:
    if CP is None or not (stock_plan_only(CP) and CP.pcmCruise and car_state.cruiseState.enabled):
      return cluster
    tacc = float(car_state.cruiseState.speedCluster) * CV.MS_TO_KPH
    if not (isfinite(cluster) and 0 < cluster < SET_SPEED_NA and isfinite(tacc) and TACC_MIN_KPH <= tacc < SET_SPEED_NA):
      return cluster
    return cluster if abs(tacc - cluster) <= SAME_KPH else tacc
  except Exception:
    return cluster
