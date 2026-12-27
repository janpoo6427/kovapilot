"""KOVA kova_latdelay_1219 (janpoo 12/19 09:14:24 '3.A', 09:19 받음 글 1583639926506004717): steering.torque_limit - the steering torque
limit (조향 힘 한도) on the Hyundai/Kia CAN torque cars whose stock limit is 255 (opendbc hyundai/kova_steer_limit.py).

- 255 (the default and off value): the stock limit, nothing changes. 288/320/352/384: card sets one bit of CarParams.kovaFlags
  (HyundaiKovaFlags.STEER_TORQUE_LIMIT_*) once per start (apply_steer_torque_limit, right after the other session flags), so the
  value applies from the next start; the opendbc car controller reads it at update (the controller exists before card sets it).
- The command scale stays 255: up to 255 the same request gives the same torque, above it (a request above 1.0) up to the chosen
  limit, while the driver does not push against it; the torque controller's limit (latcontrol_torque steer_max, torque_steer_max)
  is the chosen limit on that scale (C / 255), so its PID limits and the saturation warning follow it.
- Only where the condition steerTorqueLimitRaisable holds (setting_conditions.car_effective: kova_steer_limit.raisable - the
  CAN cars of the 255 list whose panda limit is 384); a reading that fails, 255 or any other car: no bit.
- The panda (hyundai.h, 384 with the same driver formula) is not changed.
KOVA kova_latdelay_1219: 조향 힘 한도 — 255(기본) 그대로, 288~384 는 시동마다 한 번 kovaFlags 비트 하나(다음 시동부터), 눈금 255 그대로,
토크 제어기 한계 C/255, 255 목록 CAN 차(판다 384)만, 읽기 실패·255·다른 차는 비트 0, 판다 그대로.
"""
STEER_TORQUE_LIMIT_KEY = "steering.torque_limit"
DEFAULT = 255
VALUES = (255, 288, 320, 352, 384)


def read_steer_torque_limit(store) -> int:
  """The saved value (255 on a store that cannot be read)."""
  from openpilot.kovapilot.config.kova_params import KovaParamsError
  try:
    value = store.values()[STEER_TORQUE_LIMIT_KEY]
  except (KovaParamsError, RuntimeError, KeyError, OSError):
    return DEFAULT
  return value if type(value) is int and value in VALUES else DEFAULT


def running_steer_torque_limit(params, CP) -> int:
  """The value this start runs by the one judgement of the definition (car_effective). Never raises: 255 then."""
  try:
    from openpilot.kovapilot.config.kova_params import bundled_setting
    from openpilot.kovapilot.config.kova_params_cache import kova_values
    from openpilot.kovapilot.config.setting_conditions import car_effective
    value = car_effective(bundled_setting(STEER_TORQUE_LIMIT_KEY), kova_values(params), CP, params)
  except Exception:
    return DEFAULT
  return value if type(value) is int and value in VALUES else DEFAULT


def apply_steer_torque_limit(CP, params) -> int | None:
  """Set this start's bit on a CarParams builder (card, once per start); returns the raised limit set, None for the stock one."""
  from opendbc.car.hyundai.kova_steer_limit import set_limit_bits
  try:
    value = running_steer_torque_limit(params, CP)
    if CP.brand != "hyundai":
      return None  # the bits mean something on a Hyundai only (opendbc kova_flags.py)
    return set_limit_bits(CP, value)
  except Exception:
    return None


def torque_steer_max(CP, default: float = 1.0) -> float:
  """latcontrol_torque's limit: the raised limit on the 255 scale (C / 255) with the bit on a car that takes it, else default."""
  try:
    from opendbc.car.hyundai.kova_steer_limit import BASE_STEER_MAX, torque_limit
    limit = torque_limit(CP)
  except Exception:
    return default
  return default if limit is None else limit / BASE_STEER_MAX
