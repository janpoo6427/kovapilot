"""Stock 'press OK to enable lane change assist' prompt panda flag (steering.lane_change_mode), chosen once per vehicle session.

janpoo 2026-12-03 09:35 (kova_lcflag_1203): panda clears the prompt bits the stock camera sets in ADRV_0x1ea (byte 25 bits
6-7, opendbc safety/modes/hyundai_canfd.h hyundai_canfd_adrv_fwd_replace) only with the automatic lane change on. card sets
HyundaiSafetyFlags.CANFD_LC_PROMPT_CLEAR on the Hyundai CAN-FD angle steering safety config before pandad configures panda
safety, only with steering.lane_change_mode 2 (automatic) on a car whose blind-spot monitor is read
(auto_lane_change_supported); panda then clears the bits only while openpilot steers. Without the flag (0 off, 1 on steering
input, a store that cannot be read, other cars) the prompt stays stock. The setting is read once here: a change during the
drive applies to the prompt from the next start (card runs only onroad), the lane change itself follows it at once.
"""
from opendbc.car.hyundai.values import HyundaiSafetyFlags
from openpilot.kovapilot.lateral.auto_lane_change import MODE_AUTO, auto_lane_change_supported, read_lane_change_mode

IGNORED_SAFETY_MODELS = ("noOutput", "silent")
FLAG = HyundaiSafetyFlags.CANFD_LC_PROMPT_CLEAR.value
ANGLE_STEERING = HyundaiSafetyFlags.CANFD_ANGLE_STEERING.value


def session_supported(CP) -> bool:
  if CP.passive or CP.dashcamOnly or CP.notCar or len(CP.safetyConfigs) == 0 or not auto_lane_change_supported(CP):
    return False
  models = [config.safetyModel for config in CP.safetyConfigs]
  return (models[-1] == "hyundaiCanfd" and all(model in IGNORED_SAFETY_MODELS for model in models[:-1]) and
          bool(CP.safetyConfigs[-1].safetyParam & ANGLE_STEERING))


def read_lane_change_prompt_mode(params) -> int:
  return read_lane_change_mode(params)


def apply_lane_change_prompt(CP, mode: int) -> bool:
  """Set or clear the panda flag on a CarParams builder; returns whether it is set."""
  enabled = mode == MODE_AUTO and session_supported(CP)
  if len(CP.safetyConfigs) and CP.safetyConfigs[-1].safetyModel == "hyundaiCanfd":
    # other safety models use this bit for their own flags: only the Hyundai CAN-FD config is touched
    config = CP.safetyConfigs[-1]
    config.safetyParam = (config.safetyParam | FLAG) if enabled else (config.safetyParam & ~FLAG)
  return enabled
