"""Keep the optional lane line camera (kovalaned) out of the onroad start-up (kova_laneguardfix_1203).

carrot system/manager/xiaoge_startup.py XiaogeStartupGate (2c380c9b, docs/xiaoge_onroad_startup.md), the same checks:
kovalaned stays in the manager's not_run list until deviceState, selfdriveState, modelV2, carState and pandaStates are
fresh, alive, frequency-healthy and valid, newer than at the onroad transition, ControlsReady is set, CAN is valid without
a timeout, the panda safety models / parameters match CarParams (extra pandas silent or noOutput) and selfdriveState is
engageable, for SETTLE_SECONDS in a row (a manager observation gap over 1 s starts that again). Once released it stays
released for the onroad session; offroad and a manager restart clear it. The setting (process_config.lane_line_camera)
still starts and stops kovalaned at any time after that.
"""

LANE_CAMERA_PROCESS = "kovalaned"


class LaneCameraStartupGate:
  SERVICES = ('deviceState', 'selfdriveState', 'modelV2', 'carState', 'pandaStates')
  EXTRA_SERVICES = ('selfdriveState', 'modelV2', 'carState')  # the manager SubMaster has the others already
  SETTLE_SECONDS = 0.5

  def __init__(self):
    self.start_messages = None
    self.ready_since = None
    self.last_check = None
    self.ready = False

  def update(self, started, sm, CP, controls_ready, now):
    if not started:
      self.__init__()
      return False
    if self.start_messages is None:
      # Compare each publisher against itself; publishers may use different
      # monotonic clock domains across suspend. Require new onroad observations.
      self.start_messages = {s: sm.logMonoTime[s] for s in self.SERVICES}
      return False
    if self.ready:
      return True

    # Do not count a gap in manager observations as continuous readiness.
    if self.last_check is not None and now - self.last_check > 1.0:
      self.ready_since = None
    self.last_check = now
    fresh = (sm.all_checks(self.SERVICES) and
             all(sm.logMonoTime[s] > self.start_messages[s] for s in self.SERVICES))
    pandas = sm['pandaStates']
    configs = CP.safetyConfigs
    safety_ready = bool(configs) and len(pandas) >= len(configs) and all(
      (p.safetyModel == configs[i].safetyModel and p.safetyParam == configs[i].safetyParam)
      if i < len(configs) else str(p.safetyModel) in ('silent', 'noOutput')
      for i, p in enumerate(pandas))
    healthy = (controls_ready and fresh and safety_ready and sm['selfdriveState'].engageable
               and sm['carState'].canValid and not sm['carState'].canTimeout)
    if not healthy:
      self.ready_since = None
      return False
    if self.ready_since is None:
      self.ready_since = now
    self.ready = now - self.ready_since >= self.SETTLE_SECONDS
    return self.ready


def not_run_list(ignore: list[str], ready: bool) -> list[str]:
  """The manager's not_run: kovalaned too until the gate is released."""
  return ignore if ready else [*ignore, LANE_CAMERA_PROCESS]
