"""Automatic turn signal panda flag (steering.auto_blinker), chosen once per vehicle session.

card sets HyundaiSafetyFlags.CANFD_SPAS_BLINKER on the Hyundai CAN-FD safety config before pandad configures panda safety,
only on cars that take a turn signal in the parking ECU's SPAS frames (CarParams.kovaSpasBlinker, opendbc
car/hyundai/spas_blinker.py) and only with the setting on (1 or 2). Without the flag panda passes no SPAS frame and opendbc
sends none. Turning the setting on applies from the next start; turning it off stops the requests at once (modeld reads the
setting every second, nav_blinker.NavBlinker), the flag stays until the next start.
"""
from opendbc.car.hyundai.values import HyundaiSafetyFlags
from openpilot.kovapilot.navigation.nav_blinker import MODE_TURN, nav_blinker_output_supported, read_auto_blinker

IGNORED_SAFETY_MODELS = ("noOutput", "silent")
FLAG = HyundaiSafetyFlags.CANFD_SPAS_BLINKER.value


def session_supported(CP) -> bool:
  if CP.passive or CP.dashcamOnly or CP.notCar or len(CP.safetyConfigs) == 0 or not nav_blinker_output_supported(CP):
    return False
  models = [config.safetyModel for config in CP.safetyConfigs]
  return models[-1] == "hyundaiCanfd" and all(model in IGNORED_SAFETY_MODELS for model in models[:-1])


def read_auto_blinker_mode(params) -> int:
  return read_auto_blinker(params)


def apply_auto_blinker(CP, mode: int) -> bool:
  """Set or clear the panda flag on a CarParams builder; returns whether it is set."""
  enabled = mode >= MODE_TURN and session_supported(CP)
  if len(CP.safetyConfigs) and CP.safetyConfigs[-1].safetyModel == "hyundaiCanfd":
    # other safety models use this bit for their own flags: only the Hyundai CAN-FD config is touched
    config = CP.safetyConfigs[-1]
    config.safetyParam = (config.safetyParam | FLAG) if enabled else (config.safetyParam & ~FLAG)
  return enabled
