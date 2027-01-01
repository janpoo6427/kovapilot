"""KOVA geniu 2026-12-21, 2026-12-22: VW MEB longitudinalActuatorDelay 0.3 s and radarDelay 0 s, the comma 1.0 values
(official opendbc 66b40028 volkswagen/interface.py: 0.3 for MEB, radarDelay not set).

The carrot MEB tuning in opendbc_repo sets 0.5 s and 0.8 s. The owner drove this branch with 0.5 and asked for 0.3 like comma 1.0
(2026-12-21), then for no radar delay ('레이더지연 보정은 0초로 바꿔줘', 2026-12-22). They are set here, once per session in card
(_kova_start, before CarParams is written for modeld, the planner and radard), because this branch's opendbc submodule is the
maintainer's repository and its pinned commit stays unchanged. Every other MEB value stays as opendbc sets it.
Users: longitudinalActuatorDelay - modeld (the model's action_t input), the longitudinal planner (action_t) and KOVA plannerd (camera
reserve); radarDelay - radard only (a radar lead's speed is its relative speed + our speed this long ago; 0: our speed now).
The carrot note on 0.8: without it the MEB_Distance_01 lead speed lags and brakes early. To go back, set a value to None.
KOVA: 폭스바겐 MEB 종방향 지연 0.3초·레이더 지연 보정 0초(둘 다 콤마 1.0 값). opendbc(carrot 0.5·0.8) 대신 card 에서 시동마다 한 번 덮어씀.
None 이면 그 값만 opendbc 그대로.
"""
from opendbc.car.volkswagen.values import VolkswagenFlags

MEB_LONGITUDINAL_ACTUATOR_DELAY: float | None = 0.3
MEB_RADAR_DELAY: float | None = 0.0


def meb_long_delay_applies(CP) -> bool:
  return CP.brand == "volkswagen" and bool(CP.flags & VolkswagenFlags.MEB)


def apply_meb_long_delay(CP) -> bool:
  """Set the delays on a VW MEB CarParams builder; returns whether one was set."""
  if not meb_long_delay_applies(CP):
    return False
  if MEB_LONGITUDINAL_ACTUATOR_DELAY is not None:
    CP.longitudinalActuatorDelay = MEB_LONGITUDINAL_ACTUATOR_DELAY
  if MEB_RADAR_DELAY is not None:
    CP.radarDelay = MEB_RADAR_DELAY
  return MEB_LONGITUDINAL_ACTUATOR_DELAY is not None or MEB_RADAR_DELAY is not None
