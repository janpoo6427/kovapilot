"""Always-on lateral (steering.always_on): which vehicles support it, and the CarParams flag.

The choice is made once per vehicle session: card sets ALT_EXP_ALWAYS_ON_LATERAL in
CarParams.alternativeExperience before pandad configures panda safety, so a changed
setting applies from the next start.

KOVA kova_lfabtn_1208 (janpoo 12/08 17:40·18:03 A): the LFA button turns comma steering on and off whatever the
setting on the cars whose panda reads it (Hyundai/Kia/Genesis CAN FD): there the flag is set with the setting off too (the
same panda permission as with it on) together with CarParams.kovaAlwaysOnLateralLfaOnly, and then a cruise engagement does
not engage always-on lateral (its steering ends with cruise). The setting only decides whether steering engaged with cruise
continues after cruise. CAN cars (hyundai, hyundaiLegacy) are unchanged: the flag only with the setting on.
KOVA kova_lfabtn_1208: CAN FD 차는 설정과 상관없이 LFA 버튼으로 콤마 조향을 켜고 끔(끔이면 비트 + LfaOnly 칸, 크루즈로 켠 조향은
크루즈와 같이 꺼짐). 설정은 '크루즈로 켠 조향을 크루즈가 꺼진 뒤에도 이어 갈지'만. CAN 차는 지금 그대로.
"""
from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.safety import ALTERNATIVE_EXPERIENCE

ALWAYS_ON_STEERING_KEY = "steering.always_on"
# Panda safety modes whose steering checks and engagement (cruise, CAN FD LFA button) are covered
# by the always-on lateral safety tests.
SUPPORTED_SAFETY_MODELS = ("hyundai", "hyundaiLegacy", "hyundaiCanfd")
IGNORED_SAFETY_MODELS = ("noOutput", "silent")


def always_on_lateral_supported(CP) -> bool:
  if CP.brand != "hyundai" or CP.passive or CP.dashcamOnly or CP.notCar or len(CP.safetyConfigs) == 0:
    return False
  models = [config.safetyModel for config in CP.safetyConfigs]
  return models[-1] in SUPPORTED_SAFETY_MODELS and all(model in IGNORED_SAFETY_MODELS for model in models[:-1]) and \
    CP.steerControlType in ("torque", "angle")


def lfa_button_engages(CP) -> bool:
  # panda safety reads the LFA button only on CAN FD
  return CP.brand == "hyundai" and bool(CP.flags & HyundaiFlags.CANFD)


def always_on_lateral_enabled(CP) -> bool:
  return bool(CP.alternativeExperience & ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL)


def always_on_lateral_lfa_only(CP) -> bool:
  # KOVA kova_lfabtn_1208: the flag is set for the LFA button only (setting off, CAN FD): cruise does not engage always-on lateral
  # KOVA kova_lfabtn_1208: LFA 로만 켜는 차(설정 끔 CAN FD) — 크루즈 켜짐은 항시 조향을 켜지 않음
  return bool(getattr(CP, "kovaAlwaysOnLateralLfaOnly", False))


def read_always_on_steering(store) -> bool:
  from openpilot.kovapilot.config.kova_params import KovaParamsError
  try:
    return store.values()[ALWAYS_ON_STEERING_KEY] == 1
  except (KovaParamsError, RuntimeError, KeyError):
    return False


def apply_always_on_lateral(CP, requested: bool) -> bool:
  """Set or clear the flag on a CarParams builder; returns whether it is set."""
  supported = always_on_lateral_supported(CP)
  # KOVA kova_lfabtn_1208 (janpoo 12/08 17:40·18:03 A): on an LFA button car the flag is set with the setting
  # off too, and kovaAlwaysOnLateralLfaOnly tells selfdrived and the car controller that cruise does not engage it.
  # KOVA kova_lfabtn_1208: LFA 차(지원 ∧ CAN FD)는 설정 끔이어도 비트 켬 + LfaOnly 칸 켬, CAN 차는 지금처럼 설정 켬일 때만.
  lfa_only = supported and lfa_button_engages(CP) and not requested
  CP.kovaAlwaysOnLateralLfaOnly = lfa_only
  enabled = (requested and supported) or lfa_only
  if enabled:
    CP.alternativeExperience |= ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL
  else:
    CP.alternativeExperience &= ~ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL
  return enabled
