from math import isfinite

from openpilot.kovapilot.config.parked_setting import fresh_message
from openpilot.kovapilot.config.personality_weights import LAUNCH_PROFILE, personality_value
from openpilot.kovapilot.longitudinal.launch_profile import LaunchProfile
from openpilot.kovapilot.longitudinal.lead_restart import LeadObservation


def turn_curvature(sm) -> float:
  """The path curvature (1/m) of the turn the car is in: the larger of the steering angle through the vehicle model
  (controlsState.curvature, what the car is turning now, also while the model already plans straight on leaving the turn)
  and the model's planned curvature (modelV2 action, ahead of the wheel on entering it). Both are in plannerd already; the
  IMU yaw rate (deviceMotion) is not subscribed here. An unusable value is left out (none usable: no turn, as before)."""
  values = [abs(value) for value in (sm["controlsState"].curvature, sm["modelV2"].action.desiredCurvature) if isfinite(value)]
  return max(values, default=0.0)


class LaunchRuntime:
  """The launch from a standstill and leaving a turn (kovapilot/longitudinal/launch_profile.py) in plannerd: follows the
  driving personality every frame, and is allowed only while openpilot longitudinal drives in Drive without driver pedals.

  The carControl cruise cancel flag is not a condition (janpoo 11/30 21:57 1A): controlsd sets it as
  `cruiseState.enabled and (not enabled or not pcmCruise)`, so on a car without PCM cruise (the launch runs only there,
  longitudinal_planner) it is true while the car cruise state is on (log 7b5: 5,979 of 5,979 engaged frames), and the
  launch never ran (7b5 3043 s: 220 of 220 calls off by it alone). When openpilot is off, selfdriveState.active,
  carControl.enabled and longActive already end it."""
  def __init__(self):
    self.profile: LaunchProfile | None = None

  def select(self, personality) -> None:
    reaction = personality_value(LAUNCH_PROFILE, personality)
    if self.profile is None:
      self.profile = LaunchProfile(reaction)
    else:
      self.profile.set_reaction(reaction)

  @staticmethod
  def _observation(sm, now_ns: int) -> LeadObservation | None:
    if not fresh_message(sm, now_ns, "radarState"):
      return None
    radar = sm["radarState"]
    if any(radar.radarErrors.to_dict().values()):
      return None
    lead = radar.leadOne
    if (not lead.present or not lead.radar or lead.radarTrackId < 0 or
        not all(isfinite(value) for value in (lead.dRel, lead.yRel, lead.vLead, lead.modelProb)) or
        not 0.0 < lead.dRel <= 20.0 or abs(lead.yRel) > 1.0 or lead.modelProb < 0.5):
      return None
    return LeadObservation(lead.radarTrackId, lead.dRel, lead.vLead, sm.logMonoTime["radarState"])

  def constrain(self, sm, *, now_ns: int, reset_state: bool, should_stop: bool, target_accel: float,
                previous_accel: float, dt: float) -> tuple[float, bool]:
    if self.profile is None:
      self.select(sm["selfdriveState"].personality)
    state, control = sm["carState"], sm["carControl"]
    manual_resume = any(button.pressed and str(button.type) in ("accelCruise", "resumeCruise", "setCruise") for button in state.buttonEvents)
    allowed = (
      not reset_state and all(fresh_message(sm, now_ns, service) for service in ("carState", "carControl", "controlsState", "selfdriveState", "modelV2"))
      and sm["selfdriveState"].active and control.enabled and control.longActive
      and not sm["controlsState"].forceDecel and state.canValid and str(state.gearShifter) == "drive" and isfinite(state.vEgo)
      and not (state.brakePressed or state.regenBraking or state.parkingBrake or state.brakeHoldActive or state.gasPressed or state.accFaulted or manual_resume)
    )
    standing = state.standstill and abs(state.vEgo) < 0.1
    curvature = turn_curvature(sm) if allowed else 0.0
    return self.profile.constrain(
      self._observation(sm, now_ns) if allowed else None, allowed=allowed, standing=standing, v_ego=state.vEgo,
      should_stop=should_stop, target_accel=target_accel, previous_accel=previous_accel, now_ns=now_ns, dt=dt,
      lat_accel=state.vEgo ** 2 * curvature, curvature=curvature,
    )
