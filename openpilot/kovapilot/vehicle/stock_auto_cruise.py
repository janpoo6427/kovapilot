"""Automatic cruise with stock longitudinal panda flag (ALT_EXP_STOCK_AUTO_CRUISE), chosen once per vehicle session.

card sets the flag in CarParams.alternativeExperience before pandad configures panda safety when engagement.auto_cruise
is on and the car supports it (Hyundai/Kia CAN-FD angle steering with camera SCC and stock longitudinal, opendbc
stock_auto_cruise.py). With the flag the car controller presses SET (MAIN first when it is off) towards the camera at the
driver accelerator press or release in Drive, and panda allows only those copies. A changed setting reaches panda from
the next start; turning it off stops the presses at once (card clears the controller stock_auto_cruise_allowed).
"""
from opendbc.car.hyundai.stock_auto_cruise import stock_auto_cruise_enabled, stock_auto_cruise_supported
from opendbc.safety import ALTERNATIVE_EXPERIENCE

IGNORED_SAFETY_MODELS = ("noOutput", "silent")


def stock_auto_cruise_available(CP) -> bool:
  if CP.passive or CP.dashcamOnly or CP.notCar or len(CP.safetyConfigs) == 0 or not stock_auto_cruise_supported(CP):
    return False
  models = [config.safetyModel for config in CP.safetyConfigs]
  return models[-1] == "hyundaiCanfd" and all(model in IGNORED_SAFETY_MODELS for model in models[:-1])


def stock_auto_cruise_flag(CP) -> bool:
  return stock_auto_cruise_enabled(CP)


def apply_stock_auto_cruise(CP, requested: bool) -> bool:
  """Set or clear the flag on a CarParams builder; returns whether it is set."""
  enabled = requested and stock_auto_cruise_available(CP)
  if enabled:
    CP.alternativeExperience |= ALTERNATIVE_EXPERIENCE.STOCK_AUTO_CRUISE
  else:
    CP.alternativeExperience &= ~ALTERNATIVE_EXPERIENCE.STOCK_AUTO_CRUISE
  return enabled
