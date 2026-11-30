from math import isfinite

from openpilot.kovapilot.config.parked_setting import fresh_message
from openpilot.kovapilot.config.personality_weights import LAUNCH_PROFILE, personality_value
from openpilot.kovapilot.longitudinal.launch_profile import LaunchProfile
from openpilot.kovapilot.longitudinal.lead_restart import LeadObservation


class LaunchRuntime:
  """The launch from a standstill (kovapilot/longitudinal/launch_profile.py) in plannerd: follows the driving
  personality every frame, and is allowed only while openpilot longitudinal drives in Drive without driver pedals."""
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
      and sm["selfdriveState"].active and control.enabled and control.longActive and not control.cruiseControl.cancel
      and not sm["controlsState"].forceDecel and state.canValid and str(state.gearShifter) == "drive" and isfinite(state.vEgo)
      and not (state.brakePressed or state.regenBraking or state.parkingBrake or state.brakeHoldActive or state.gasPressed or state.accFaulted or manual_resume)
    )
    standing = state.standstill and abs(state.vEgo) < 0.1
    return self.profile.constrain(
      self._observation(sm, now_ns) if allowed else None, allowed=allowed, standing=standing, v_ego=state.vEgo,
      should_stop=should_stop, target_accel=target_accel, previous_accel=previous_accel, now_ns=now_ns, dt=dt,
    )
