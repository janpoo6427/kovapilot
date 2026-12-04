from dataclasses import dataclass

from openpilot.kovapilot.config.kova_params import KovaParamsApplyPolicyError, KovaParamsRevisionConflict, bundled_setting

KEY = "cruise.openpilot_longitudinal"
PARAM = "AlphaLongitudinalEnabled"


class NativeLongitudinal:
  def __init__(self, params, capability, parked):
    self.params = params
    self.capability = capability
    self.parked = parked

  def setting(self):
    # the name, values and description are the definition's (kova_params.json, kova_settingsfix_1204); kept in the stock
    # Params AlphaLongitudinalEnabled (its storage), read and written here
    supported, applied = self.capability()
    requested = int(self.params.get_bool(PARAM))
    status = "unsupported" if supported is False else "available"
    item = bundled_setting(KEY)
    item.update(value=requested, access="readWrite" if supported else "readOnly", availability=status, applyStatus=status)
    if supported:
      item["savePolicy"] = "parked"
      item["appliedValue"] = int(applied)
      item["applyState"] = "applied" if requested == int(applied) else "pendingRestart"
    else:
      item.pop("savePolicy", None)  # nothing to save on a car that cannot (as before)
      if supported is None:
        item["applyState"] = "awaitingStart"
    return item

  def save(self, value: int, expected_value: int) -> None:
    if not self.capability()[0]:
      raise KovaParamsApplyPolicyError("openpilot longitudinal control is unsupported")
    if not self.parked():
      raise KovaParamsApplyPolicyError("setting can only be changed when parked and disengaged")
    if int(self.params.get_bool(PARAM)) != expected_value:
      raise KovaParamsRevisionConflict("longitudinal preference changed")
    self.params.put_bool(PARAM, value == 1, block=True)


@dataclass(frozen=True)
class VehicleFacts:
  """What the dependency conditions and the openpilot longitudinal capability take from one CarParams; None where reading
  it failed (that condition unknown). Parsed once per CarParams with the session flags (apply_states.parse_car_params,
  kova_settingsapply2_1203 (바): one CarParams read per start instead of five per KovaLink document)."""
  longitudinal: tuple[bool, bool, bool, bool] | None  # (usable, alphaLongitudinalAvailable, openpilotLongitudinalControl, pcmCruise)
  independent_lateral: bool | None
  blind_spot: bool | None
  blinker: bool | None


def _supported(predicate, cp) -> bool | None:
  from capnp import KjException

  try:
    return bool(predicate(cp))
  except (ValueError, KjException):
    return None


def vehicle_facts(cp) -> VehicleFacts:
  from capnp import KjException
  from openpilot.kovapilot.vehicle.always_lateral import always_on_lateral_supported

  try:
    longitudinal = (not cp.dashcamOnly and not cp.notCar, bool(cp.alphaLongitudinalAvailable),
                    bool(cp.openpilotLongitudinalControl), bool(cp.pcmCruise))
  except (ValueError, KjException):
    longitudinal = None
  return VehicleFacts(longitudinal=longitudinal, independent_lateral=_supported(always_on_lateral_supported, cp),
                      blind_spot=_supported(_blind_spot_monitor, cp), blinker=_supported(_blinker_output, cp))


def _vehicle_facts(params) -> VehicleFacts | None:
  # one CarParams read (none through apply_states.SessionParams), parsed once per CarParams
  from openpilot.kovapilot.gateway.apply_states import parse_car_params

  raw = params.get("CarParams")
  return parse_car_params(bytes(raw)).vehicle if raw is not None else None


def _longitudinal_state(release_branch: bool, facts: VehicleFacts | None) -> tuple[bool | None, bool, bool | None]:
  if facts is None or facts.longitudinal is None:
    return None, False, None
  usable, alpha_available, openpilot_longitudinal, pcm_cruise = facts.longitudinal
  return (bool(usable and not release_branch and alpha_available), bool(usable and openpilot_longitudinal),
          bool(pcm_cruise) if usable else None)


def _vehicle_longitudinal_state(params) -> tuple[bool | None, bool, bool | None]:
  release_branch = params.get_bool("IsReleaseBranch")
  return _longitudinal_state(release_branch, _vehicle_facts(params))


def _condition(value: bool | None) -> str:
  return "unknown" if value is None else "met" if value else "unsupported"


def vehicle_capability(params) -> tuple[bool | None, bool]:
  if params.get_bool("IsReleaseBranch"):
    return False, False
  supported, applied, _ = _vehicle_longitudinal_state(params)
  return supported, applied


def vehicle_dependency_conditions(params) -> dict[str, str]:
  facts = _vehicle_facts(params)
  supported, applied, pcm_cruise = _longitudinal_state(params.get_bool("IsReleaseBranch"), facts)
  if supported is None:
    longitudinal = "unknown"
  elif applied:
    longitudinal = "met"
  elif not supported:
    longitudinal = "unsupported"
  elif params.get_bool(PARAM):
    longitudinal = "pendingRestart"
  else:
    longitudinal = "unmet"
  if pcm_cruise is None:
    openpilot_speed_owner = stock_speed_owner = "unknown"
  elif pcm_cruise:
    openpilot_speed_owner = "unsupported" if applied else longitudinal
    stock_speed_owner = "met"
  else:
    openpilot_speed_owner, stock_speed_owner = "met", "unsupported"
  return {
    "openpilotLongitudinalApplied": longitudinal,
    "openpilotCruiseSpeedOwner": openpilot_speed_owner,
    "stockCruiseSpeedOwner": stock_speed_owner,
    "acceleratorDisengagementOff": "unmet" if params.get_bool("DisengageOnAccelerator") else "met",
    # navcamd supplies verified camera points (carrot-compatible app, stock navigation CAN) once the car is known.
    "verifiedCameraInput": "unknown" if supported is None else "met",
    "independentLateralControl": _condition(facts.independent_lateral if facts is not None else None),
    "blindSpotMonitor": _condition(facts.blind_spot if facts is not None else None),
    "blinkerOutput": _condition(facts.blinker if facts is not None else None),
  }


def _blind_spot_monitor(cp) -> bool:
  from openpilot.kovapilot.lateral.auto_lane_change import auto_lane_change_supported
  return auto_lane_change_supported(cp)


def _blinker_output(cp) -> bool:
  from openpilot.kovapilot.navigation.nav_blinker import nav_blinker_output_supported
  return nav_blinker_output_supported(cp)
