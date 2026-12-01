"""GET /v1/vehicle-info: the recognized vehicle, its supported KovaParams features and the driving model that runs.

KOVA kova_vehinfo_1201 (janpoo6427 2026-12-01 09:24, contract #kovalink 09:25/09:31). Read only.
KOVA: 차량 정보 읽기(차량명·지원 기능·지금 도는 모델). 증거가 하나라도 모자라면 이름 null·상태 unknown.

Model evidence: a name is filled only when
  1. the modeld pid in KovaModelProvenance is alive with the same /proc start time,
  2. modelV2 arrived within 1 s and was sent after that model was loaded and started running, and
  3. modelV2.big matches the model the record says runs.
A model file on disk or ChestnutActive alone is never runtime evidence.
"""
from __future__ import annotations

import re
from collections.abc import Callable
from typing import Any

from openpilot.kovapilot.vehicle.model_provenance import (BIG, LOCAL, PARAM as PROVENANCE_PARAM, RECORD_VERSION, SHA_PREFIX_LENGTH,
                                                          SLOTS, STATES, process_start_time)

SCHEMA_VERSION = 1
MODEL_V2_FRESH_NS = 1_000_000_000
MODEL_FILES = {LOCAL: "driving_tinygrad.pkl", BIG: "big_driving_tinygrad.pkl"}
_SHA = re.compile(rf"[0-9a-f]{{{SHA_PREFIX_LENGTH}}}")
# fingerprinting found no supported car (opendbc car_helpers)
_NOT_A_VEHICLE = ("", "MOCK")


class _ChosenCarParams:
  """Params whose "CarParams" is the CarParams chosen for the vehicle info (this drive or the last route)."""

  def __init__(self, params, car_params: bytes | None):
    self.params = params
    self.car_params = car_params

  def get(self, key, *args, **kwargs):
    if key == "CarParams":
      return self.car_params
    return self.params.get(key, *args, **kwargs)

  def get_bool(self, key, *args, **kwargs):
    return self.params.get_bool(key, *args, **kwargs)


def _parse_car_params(raw):
  from capnp import KjException
  from opendbc.car.structs import car

  if not isinstance(raw, bytes | bytearray) or not raw:
    return None
  try:
    with car.CarParams.from_bytes(bytes(raw)) as cp:
      return str(cp.carFingerprint)
  except (ValueError, KjException, TypeError):
    return None


def selected_vehicle(params) -> tuple[str | None, str, bytes | None]:
  """(carFingerprint or None, vehicleSource, the CarParams bytes the features use)."""
  for key, source in (("CarParams", "auto_fingerprint"), ("CarParamsPersistent", "last_route")):
    try:
      raw = params.get(key)
    except Exception:
      raw = None
    fingerprint = _parse_car_params(raw)
    if fingerprint is None:
      continue
    if fingerprint in _NOT_A_VEHICLE:
      # the car of this drive was not recognized: an older route's car is not this one
      return None, "unknown", bytes(raw) if source == "auto_fingerprint" else None
    return fingerprint, source, bytes(raw)
  return None, "unknown", None


def _title(item: dict, locale: str) -> str | None:
  title = item.get("title")
  if isinstance(title, dict):
    text = title.get(locale)
    if isinstance(text, str) and text:
      return text
    text = next((value for value in title.values() if isinstance(value, str) and value), None)
    return text
  return title if isinstance(title, str) and title else None


def _feature(item: dict, conditions: dict[str, str], locale: str) -> dict[str, Any]:
  unsupported, unknown = [], []
  for dependency in item.get("dependencies", ()):
    condition = dependency.get("condition")
    if condition is None:
      continue  # a dependency on another setting is a preference, not vehicle support
    state = conditions.get(condition, "unknown")
    label = _title(dependency, locale) or condition
    if state == "unsupported":
      unsupported.append(label)
    elif state == "unknown":
      unknown.append(label)
  if unsupported:
    state, reason = "unsupported", "이 차에 없음: " + ", ".join(unsupported)
  elif unknown:
    state, reason = "unknown", "확인 안 됨: " + ", ".join(unknown)
  else:
    state, reason = "supported", None
  return {"id": item["key"], "name": _title(item, locale), "state": state, "reason": reason}


def supported_features(params, car_params: bytes | None, catalog: dict | None = None) -> list[dict[str, Any]]:
  from openpilot.kovapilot.config.kova_params import load_bundled_catalog
  from openpilot.kovapilot.gateway.native_longitudinal import KEY as NATIVE_KEY, vehicle_capability, vehicle_dependency_conditions

  catalog = load_bundled_catalog() if catalog is None else catalog
  locale = catalog.get("defaultLocale", "ko")
  chosen = _ChosenCarParams(params, car_params)
  try:
    conditions = vehicle_dependency_conditions(chosen)
  except Exception:
    conditions = {}
  features = [_feature(item, conditions, locale) for item in catalog["settings"]]
  try:
    supported, _ = vehicle_capability(chosen)
  except Exception:
    supported = None
  # not in kova_params.json (the Gateway adds it to /v1/kova-params): no catalog title, so no name
  native: dict[str, Any] = {"id": NATIVE_KEY, "name": None}
  if supported is None:
    native.update(state="unknown", reason="확인 안 됨: 차량 정보 없음")
  elif supported:
    native.update(state="supported", reason=None)
  else:
    native.update(state="unsupported", reason="이 차 또는 배포판에서 지원 안 함")
  return [*features, native]


def _valid_record(record) -> bool:
  if not isinstance(record, dict) or record.get("version") != RECORD_VERSION:
    return False
  if type(record.get("pid")) is not int or record["pid"] <= 0 or type(record.get("pidStartTime")) is not int:
    return False
  if not isinstance(record.get("generation"), str) or not record["generation"]:
    return False
  if record.get("running") not in (*SLOTS, None):
    return False
  if record.get("running") is not None and type(record.get("runningSince")) is not int:
    return False
  for slot in SLOTS:
    model = record.get(slot)
    if not isinstance(model, dict) or model.get("state") not in STATES[slot]:
      return False
    if model.get("file") not in (None, MODEL_FILES[slot]):
      return False
    if model.get("sha256") is not None and (not isinstance(model["sha256"], str) or not _SHA.fullmatch(model["sha256"])):
      return False
    if model.get("loadedAt") is not None and type(model["loadedAt"]) is not int:
      return False
  running = record.get("running")
  if running is not None and record[running]["state"] != "running":
    return False
  if any(record[slot]["state"] == "running" and running != slot for slot in SLOTS):
    return False
  return True


def _unknown_models(running: str, fresh: bool, big_state: str = "unknown", local_state: str = "unknown") -> dict:
  return {"running": running, "modelV2Fresh": fresh,
          "local": {"name": None, "state": local_state}, "big": {"name": None, "state": big_state}}


def running_models(params, model_v2: tuple[int, bool] | None, *, offroad: bool, now_ns: int,
                   start_time: Callable[[int], int | None] = process_start_time) -> dict[str, Any]:
  """models block. model_v2 = (logMonoTime, big) of the last modelV2 received, or None."""
  if offroad:
    # modeld runs only onroad
    return _unknown_models("none", False, "not_loaded", "not_loaded")
  fresh = model_v2 is not None and 0 <= now_ns - model_v2[0] <= MODEL_V2_FRESH_NS
  try:
    record = params.get(PROVENANCE_PARAM)
  except Exception:
    record = None
  if not _valid_record(record):
    return _unknown_models("unknown", fresh)
  # 1. the same modeld process that wrote the record
  if start_time(record["pid"]) != record["pidStartTime"]:
    return _unknown_models("unknown", fresh)
  running = record["running"]
  evidence = False
  if fresh and running is not None:
    log_time, big = model_v2
    loaded_at = record[running]["loadedAt"]
    # 2. modelV2 sent after that model was loaded and started running, 3. modelV2.big agrees
    evidence = (loaded_at is not None and log_time > max(loaded_at, record["runningSince"]) and
                bool(big) == (running == BIG))
  if not evidence:
    # a loading big model shows as loading; nothing else is claimed without modelV2 evidence
    big_state = "loading" if record[BIG]["state"] == "loading" else "unknown"
    return _unknown_models("unknown", fresh, big_state)

  def slot(name: str) -> dict:
    model = record[name]
    state = model["state"]
    has_name = state in ("running", "loaded") and model["file"] is not None and model["sha256"] is not None
    return {"name": f"{model['file']}@{model['sha256']}" if has_name else None, "state": state}

  return {"running": running, "modelV2Fresh": True, "local": slot(LOCAL), "big": slot(BIG)}


def vehicle_info(params, model_v2: tuple[int, bool] | None, *, offroad: bool, now_ns: int,
                 start_time: Callable[[int], int | None] = process_start_time, catalog: dict | None = None) -> dict[str, Any]:
  name, source, car_params = selected_vehicle(params)
  return {
    "schemaVersion": SCHEMA_VERSION,
    "selectedVehicleName": name,
    "vehicleSource": source,
    "supportedFeatures": supported_features(params, car_params, catalog),
    "models": running_models(params, model_v2, offroad=offroad, now_ns=now_ns, start_time=start_time),
  }
