"""KOVA kova_sorfixa_1230 (janpoo 2026-12-30 17:26:47 글 1587748775873609731 '가. A'): the lead controlsd hands the car controller for
the SCC11 of a Hyundai/Kia CAN car whose radar was moved to bus 2 (opendbc hyundai/radar_scc_moved.py, hyundai/scc_real_lead.py).

- hudControl.leadDistance: radarState leadOne.dRel while it has a lead (present, finite, > 0), else 0 - the same meaning and the same
  rule as the VW MEB cluster's (hud/vw_meb_cluster.py, which stays as it is);
- hudControl.leadRelSpeed: radarState leadOne.vRel (+ = the lead moves away) with that lead, else 0.
Only on that car with openpilot longitudinal (scc_lead_enabled); every other car leaves both as before (0, or the VW MEB values).
Read only: nothing here changes the plan or the control; it never raises (controlsd).
KOVA: 레이더 옮긴 현대·기아 CAN 차(콤마 종방향)만 — 앞차 거리(VW MEB 와 같은 뜻)·상대속도를 hudControl 에 채움, 다른 차 그대로.
"""
from math import isfinite

NO_LEAD = (0., 0.)


def scc_lead_schema_present() -> bool:
  """True when the pinned opendbc car.capnp HUDControl has leadDistance and leadRelSpeed."""
  try:
    from opendbc.car.structs import car
    fields = set(car.CarControl.HUDControl.schema.fieldnames)
  except (AttributeError, ImportError):
    return False
  return {"leadDistance", "leadRelSpeed"} <= fields


def scc_lead_enabled(CP) -> bool:
  """A Hyundai/Kia CAN car on the moved-radar path (the test opendbc's car state and controller use) with openpilot longitudinal."""
  try:
    from opendbc.car.hyundai.radar_scc_moved import radar_scc_moved
    return (CP.brand == "hyundai" and bool(CP.openpilotLongitudinalControl) and radar_scc_moved(CP.flags, CP.carFingerprint)
            and scc_lead_schema_present())
  except (AttributeError, ImportError, TypeError, ValueError):
    return False


def scc_lead_fields(radar_state) -> tuple[float, float]:
  """(leadDistance m, leadRelSpeed m/s) of radarState leadOne; NO_LEAD without a lead; never raises."""
  try:
    lead = radar_state.leadOne
    d_rel, v_rel = float(lead.dRel), float(lead.vRel)
    if not (lead.present and isfinite(d_rel) and d_rel > 0):
      return NO_LEAD
    return d_rel, (v_rel if isfinite(v_rel) else 0.)
  except (AttributeError, TypeError, ValueError, OverflowError):
    return NO_LEAD


def apply_scc_lead_fields(hud_control, radar_state) -> None:
  """Fill hudControl.leadDistance and leadRelSpeed; a value that fails writes NO_LEAD instead; never raises (controlsd)."""
  try:
    hud_control.leadDistance, hud_control.leadRelSpeed = scc_lead_fields(radar_state)
  except Exception:
    try:
      hud_control.leadDistance, hud_control.leadRelSpeed = NO_LEAD
    except Exception:
      pass
