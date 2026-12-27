"""KOVA kova_lowsteer_1219 (janpoo 12/19 16:38:45 '추천대로 수정해보고 다시 주행 후 로그분석을 해보자', 글 1583750422005420085 = the
parent's 16:08 ㉠; 16:39:21 '다른 차량도 조향감이 이상해질까봐'): steering.low_speed_gain - the strength of the low speed feedback
(저속 조향 세기) of the torque controller, torque steering cars only.

latcontrol_torque's PID takes its proportional gain from the speed table [INTERP_SPEEDS, KP_INTERP] (250 at 1 m/s .. 0.8 from 30 m/s):
- 100 (the default and off value), a reading that fails, a value that is not an option, the condition torqueSteering not met (an
  angle steering car, not known), no CarParams or any error: the two lists themselves ([INTERP_SPEEDS, KP_INTERP], the same objects),
  so the gain, the PID and the torque are byte for byte as before.
- 90/75/60: the gain times g(v): f = value / 100 up to 30 km/h (8.33 m/s), f to 1.0 in a straight line from 30 to 55 km/h
  (15.28 m/s), 1.0 from 55 km/h. The table has the speeds of INTERP_SPEEDS, 30 and 55 km/h and points 0.5 m/s apart between 30 and
  55 km/h; its values are np.interp(v, INTERP_SPEEDS, KP_INTERP) * g(v) (the points from 55 km/h hold the stock floats). Only the
  proportional (feedback) part changes: the feedforward (the turn the model wants), the integral, friction, the limits as before.
- Read once when the torque controller is made (controlsd start, every start), by the one judgement of the definition
  (setting_conditions.car_effective: the condition torqueSteering, else the off value); the value read is logged once.
KOVA kova_lowsteer_1219: 저속 조향 세기 — 100(기본)·읽기 실패·이상값·조건 안 맞음·CP 없음 = 원래 두 목록 그대로(바이트 같음) · 90/75/60 = 30 km/h 밑
그 배, 30~55 km/h 직선으로 100%, 55 km/h 위 100% · 되먹임(P)만, 앞먹임·적분·마찰·한도 그대로 · controlsd 시작(시동마다) 한 번 읽음.
"""
import numpy as np

LOW_SPEED_GAIN_KEY = "steering.low_speed_gain"
DEFAULT = 100
VALUES = (100, 90, 75, 60)  # %
LOW_SPEED = 30 / 3.6  # m/s: the chosen strength up to 30 km/h
FULL_SPEED = 55 / 3.6  # m/s: 100 % from 55 km/h
STEP = 0.5  # m/s: the table points between LOW_SPEED and FULL_SPEED


def read_low_speed_gain(store) -> int:
  """The saved value (100 on a store that cannot be read)."""
  from openpilot.kovapilot.config.kova_params import KovaParamsError
  try:
    value = store.values()[LOW_SPEED_GAIN_KEY]
  except (KovaParamsError, RuntimeError, KeyError, OSError):
    return DEFAULT
  return value if type(value) is int and value in VALUES else DEFAULT


def running_low_speed_gain(params, CP) -> int:
  """The value this start runs by the one judgement of the definition (car_effective). Never raises: 100 then."""
  try:
    from openpilot.kovapilot.config.kova_params import bundled_setting
    from openpilot.kovapilot.config.kova_params_cache import kova_values
    from openpilot.kovapilot.config.setting_conditions import car_effective
    value = car_effective(bundled_setting(LOW_SPEED_GAIN_KEY), kova_values(params), CP, params)
  except Exception:
    return DEFAULT
  return value if type(value) is int and value in VALUES else DEFAULT


def strength(v: float, f: float) -> float:
  """g(v): f up to LOW_SPEED, a straight line to 1.0 at FULL_SPEED, 1.0 from there."""
  if v <= LOW_SPEED:
    return f
  if v >= FULL_SPEED:
    return 1.0
  return f + (1.0 - f) * (v - LOW_SPEED) / (FULL_SPEED - LOW_SPEED)


def scaled_kp_table(speeds, values, f: float) -> list[list[float]]:
  """[speeds, values] of the gain times g(v) (sorted, no repeated speed)."""
  points = {float(v) for v in speeds} | {LOW_SPEED, FULL_SPEED}
  k = 1
  while LOW_SPEED + k * STEP < FULL_SPEED:
    points.add(LOW_SPEED + k * STEP)
    k += 1
  table_speeds = sorted(points)
  table_values = []
  for v in table_speeds:
    kp = float(np.interp(v, speeds, values))
    table_values.append(kp if v >= FULL_SPEED else kp * strength(v, f))
  if not all(np.isfinite(table_values)) or len(table_speeds) != len(table_values):
    raise ValueError("kp table")
  return [table_speeds, table_values]


def _log(value: int, f: float, scaled: bool) -> None:
  try:
    from openpilot.common.swaglog import cloudlog
    cloudlog.event("kova_low_speed_gain", value=value, strength=f, scaled=scaled)
  except Exception:
    pass


def low_speed_kp_table(CP, speeds, values, params=None):
  """latcontrol_torque's kp table for its PIDController: [speeds, values] themselves (100 and every failure) or the scaled table
  (90/75/60). Never raises."""
  table = [speeds, values]
  try:
    value = DEFAULT if CP is None else running_low_speed_gain(params, CP)
    if value == DEFAULT:
      _log(value, 1.0, False)
      return table
    f = value / 100
    scaled = scaled_kp_table(speeds, values, f)
    _log(value, f, True)
    return scaled
  except Exception:
    return table
