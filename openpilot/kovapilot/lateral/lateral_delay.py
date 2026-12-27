"""KOVA kova_latdelay_1219 (janpoo 12/19 08:36:51 '2.A로 하고 토크 차량에서만 코바웹에서 보이게', 09:14:24 승인 글 1583638597515354187):
steering.lateral_delay - a fixed steering delay (조향 늦음) in place of the learned one, torque steering cars only.

The car's steering delay is one number: lagd (selfdrive/locationd/lagd.py) starts from CarParams.steerActuatorDelay + 0.2 s, learns
it above MIN_VEGO (50 mph, 80.5 km/h) and sends it as lateralDelay.lateralDelay; modeld (when the steering is planned),
latcontrol_torque (delay_frames, through controlsd) and torqued (pairing the requests with the response) all read that one value.
- 0 (Automatic, the default and off value): lagd sends what it learns - byte for byte as before.
- 25..60 (0.01 s, 0.25..0.60 s): lagd still learns (status, lateralDelayEstimate and its std, validBlocks, calPerc, points as
  before), but the message it sends carries this value in lateralDelay; the LiveDelay it caches every 60 s is the learned message
  (the fixed value never becomes the next start's learned value).
- Read once when lagd starts (the next start after a reboot, applyTiming reboot), by the one judgement of the definition
  (setting_conditions.car_effective: the condition torqueSteering, else the off value): an angle steering car, a reading that
  fails or a value that is not an option runs Automatic.
KOVA kova_latdelay_1219: 조향 늦음 — 0 자동(배운 값, 지금과 바이트 같음) · 0.25~0.60초 고정(보내는 lateralDelay 만, 배우기·LiveDelay 저장은 배운 그대로),
토크 조향 차만(각도 차·읽기 실패·이상값 = 자동), lagd 시작 때 한 번 읽음(재부팅 뒤 첫 시동부터).
"""
LATERAL_DELAY_KEY = "steering.lateral_delay"
AUTOMATIC = 0
FIXED_VALUES = (25, 30, 35, 40, 45, 50, 55, 60)  # 0.01 s
SCALE = 0.01


def read_lateral_delay(store) -> int:
  """The saved value (0: Automatic; the default on a store that cannot be read)."""
  from openpilot.kovapilot.config.kova_params import KovaParamsError
  try:
    value = store.values()[LATERAL_DELAY_KEY]
  except (KovaParamsError, RuntimeError, KeyError, OSError):
    return AUTOMATIC
  return value if type(value) is int and (value == AUTOMATIC or value in FIXED_VALUES) else AUTOMATIC


def running_lateral_delay(params, CP) -> float | None:
  """The fixed delay (s) this start runs, None for Automatic: the saved value by the one judgement (car_effective). Never raises."""
  try:
    from openpilot.kovapilot.config.kova_params import bundled_setting
    from openpilot.kovapilot.config.kova_params_cache import kova_values
    from openpilot.kovapilot.config.setting_conditions import car_effective
    value = car_effective(bundled_setting(LATERAL_DELAY_KEY), kova_values(params), CP, params)
  except Exception:
    return None
  if type(value) is not int or value not in FIXED_VALUES:
    return None
  return value * SCALE


class LateralDelaySetting:
  """What lagd sends: the learned message (Automatic) or the same message with the fixed lateralDelay."""

  def __init__(self, fixed: float | None = None):
    self.fixed = fixed

  @classmethod
  def read(cls, params, CP) -> "LateralDelaySetting":
    return cls(running_lateral_delay(params, CP))

  def sent(self, msg, dat: bytes) -> bytes:
    """The bytes to send for the learned message msg (dat = msg.to_bytes(), kept for LiveDelay): dat itself for Automatic, else a
    copy of msg with the fixed lateralDelay (msg itself is never written again: pycapnp warns on a second write of a builder)."""
    if self.fixed is None:
      return dat
    fixed = msg.copy()
    fixed.lateralDelay.lateralDelay = self.fixed
    return fixed.to_bytes()
