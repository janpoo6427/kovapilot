"""Stock HDA road class and stock hands-off warning panda flags, chosen once per vehicle session.

card sets the flags in CarParams.alternativeExperience before pandad configures panda safety (pandad sets the alternative
experience before the safety mode), so a changed setting applies from the next start.
- steering.stock_hda_road_override (default off): ALT_EXP STOCK_HDA_ROAD. The Hyundai CAN FD angle steering controller
  with openpilot longitudinal sends the navigation road info 0x4A3 to the stock camera with the highway road class
  (opendbc/car/hyundai/stock_hda_road.py). Never with stock longitudinal.
- steering.stock_hands_off_clear (default on): ALT_EXP STOCK_HANDS_OFF_CLEAR. While openpilot steers, the stock camera
  LFA 0x12A goes to the car without the hands-off sound and warning.
Off: nothing is sent, as before.
"""
from opendbc.car.hyundai.stock_hda_road import stock_hands_off_clear_supported, stock_hda_road_supported
from opendbc.safety import ALTERNATIVE_EXPERIENCE

STOCK_HDA_ROAD_KEY = "steering.stock_hda_road_override"
STOCK_HANDS_OFF_CLEAR_KEY = "steering.stock_hands_off_clear"
IGNORED_SAFETY_MODELS = ("noOutput", "silent")


def _session_supported(CP) -> bool:
  if CP.passive or CP.dashcamOnly or CP.notCar or len(CP.safetyConfigs) == 0:
    return False
  models = [config.safetyModel for config in CP.safetyConfigs]
  return models[-1] == "hyundaiCanfd" and all(model in IGNORED_SAFETY_MODELS for model in models[:-1])


def _read(store, key) -> bool:
  from openpilot.kovapilot.config.kova_params import KovaParamsError
  try:
    return store.values()[key] == 1
  except (KovaParamsError, RuntimeError, KeyError, OSError):
    return False


def read_stock_hda_road(store) -> bool:
  return _read(store, STOCK_HDA_ROAD_KEY)


def read_stock_hands_off_clear(store) -> bool:
  return _read(store, STOCK_HANDS_OFF_CLEAR_KEY)


def _apply(CP, enabled, flag) -> bool:
  if enabled:
    CP.alternativeExperience |= flag
  else:
    CP.alternativeExperience &= ~flag
  return enabled


def apply_stock_hda_road(CP, requested: bool) -> bool:
  """Set or clear the flag on a CarParams builder; returns whether it is set."""
  return _apply(CP, requested and _session_supported(CP) and stock_hda_road_supported(CP), ALTERNATIVE_EXPERIENCE.STOCK_HDA_ROAD)


def apply_stock_hands_off_clear(CP, requested: bool) -> bool:
  """Set or clear the flag on a CarParams builder; returns whether it is set."""
  return _apply(CP, requested and _session_supported(CP) and stock_hands_off_clear_supported(CP),
                ALTERNATIVE_EXPERIENCE.STOCK_HANDS_OFF_CLEAR)
