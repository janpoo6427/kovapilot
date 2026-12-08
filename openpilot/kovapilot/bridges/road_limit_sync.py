"""card side of the road speed limit sync (kovapilot/longitudinal/road_limit_sync.py, navigation.road_speed_limit_sync).

The limit comes from navcamd in kovaNavigation.selectedRoadLimitKph every 0.2 s. card reads it from a conflated socket
without waiting (recv_one_or_none), and only while the setting is on, so the 100 Hz card loop is not held. A change moves
VCruiseHelper's set speed (v_cruise_kph, the cluster number) and the cluster set speed together, like the accelerator sync;
card then publishes them as carState.vCruise (x the wheel / cluster ratio) and vCruiseCluster.

KOVA kova_speedfix_1204 (janpoo 12/04 09:04): card also sends its state every step as kovaRoadLimitSync (message()), and
plannerd (RoadLimitFollow) lets the road speed limit profile slow the car only while that says the sync follows the limit.
KOVA: card이 동기화 상태를 매 걸음 kovaRoadLimitSync로 보내고, plannerd는 그것이 '켬이 이 제한을 따름'일 때만 도로 제한 상한을 쓴다.
KOVA kova_limitlower_1208 (janpoo 12/08 20:11, 20:16): the setting is 0 off / 1 on = lower only (config/kova_params.py
ROAD_LIMIT_SYNC_KEY); an engagement no longer ends the driver's choice, so card's engaging and start are not used here.
KOVA kova_limitlower_1208: 설정은 끔·켬(내리기만), 다시 켜도 운전자 바꿈은 그대로라 card 가 주는 engaging·start 는 안 씀.
"""
from capnp import KjException

import openpilot.cereal.messaging as messaging
from openpilot.common.swaglog import cloudlog
from openpilot.kovapilot.bridges.cruise_accelerator_sync import CRUISE_BUTTONS, stopped_or_braking
from openpilot.kovapilot.config.kova_params import ROAD_LIMIT_SYNC_KEY, KovaParamsError
from openpilot.kovapilot.longitudinal.resume_set_speed import Start
from openpilot.kovapilot.longitudinal.road_limit_sync import OFF, ON, RoadLimitSync
from openpilot.selfdrive.car.cruise import V_CRUISE_UNSET, VCruiseHelper

NAVIGATION_SERVICE = "kovaNavigation"
SYNC_STATE_SERVICE = "kovaRoadLimitSync"  # kova_speedfix_1204: card -> plannerd, every card step
LIMIT_TIMEOUT_NS = 1_000_000_000  # navcamd sends kovaNavigation every 0.2 s; older is no limit
LIMIT_AHEAD_NS = 100_000_000  # a message logged just after card's time still counts (as hud/navigation.py)
SYNC_STATE_TIMEOUT_NS = 500_000_000  # card sends kovaRoadLimitSync at 100 Hz; older is no sync (plannerd)
MODES = (OFF, ON)  # KOVA kova_limitlower_1208: off / on (lower only)


def read_road_limit_sync(store) -> int:
  """The road speed limit sync (ROAD_LIMIT_SYNC_KEY) from KovaParams (CachedKovaValues or KovaParamsStore): 0 off, 1 on
  (lower only); off when unreadable or unknown. KOVA kova_limitlower_1208: a saved old navigation.road_speed_limit_sync
  comes here moved by the store (RENAMED_KEYS: 2 on, 1 and 0 off); another value given here (an old 2, a 3) is off."""
  try:
    value = store.values().get(ROAD_LIMIT_SYNC_KEY, OFF)
  except (KovaParamsError, RuntimeError, OSError):
    return OFF
  return value if type(value) is int and value in MODES else OFF


def road_limit_sync_supported(CP) -> bool:
  """KOVA owns the set speed (openpilot longitudinal without PCM cruise) on a car that is controlled."""
  return bool(CP.openpilotLongitudinalControl and not CP.pcmCruise and not CP.passive)


class RoadLimitSyncBridge:
  def __init__(self, cruise: VCruiseHelper, *, subscribe: bool = True):
    self.cruise = cruise
    self.policy = RoadLimitSync()
    self.sock = messaging.sub_sock(NAVIGATION_SERVICE, conflate=True) if subscribe else None
    self.limit_kph = 0.0
    self.limit_ns: int | None = None  # logMonoTime of the last kovaNavigation
    self.on_prev = False

  def receive(self, navigation, mono_ns: int) -> None:
    """A kovaNavigation reader and its logMonoTime."""
    self.limit_kph, self.limit_ns = float(navigation.selectedRoadLimitKph), mono_ns

  def _poll(self) -> None:
    if self.sock is None:
      return
    try:
      message = messaging.recv_one_or_none(self.sock)
      if message is not None:
        self.receive(message.kovaNavigation, message.logMonoTime)
    except KjException:  # a message this build cannot read: no limit until the next good one
      self.limit_ns = None

  def limit(self, now_ns: int) -> float | None:
    """The limit while fresh, else None."""
    if self.limit_ns is None or not -LIMIT_AHEAD_NS <= now_ns - self.limit_ns <= LIMIT_TIMEOUT_NS or not self.limit_kph > 0:
      return None
    return self.limit_kph

  def update(self, CS, CC, *, mode: int, now_ns: int, inputs_valid: bool, engaging: bool, start: Start | None,
             held_buttons, is_metric: bool) -> float | None:
    """Every card step after VCruiseHelper, the engagement and the accelerator sync; returns the new set speed or None.

    mode: the setting (0 off, 1 on = lower only). engaging, start: what card gives (openpilot engages on this step,
    ResumeSetSpeed.last_start), not used since kova_limitlower_1208 (an engagement keeps the driver's choice). held_buttons:
    the cruise buttons held (CruiseAcceleratorSyncBridge.held_buttons, already updated for this step)."""
    if mode != ON:
      if self.on_prev:
        self.policy = RoadLimitSync()
      self.on_prev = False
      return None
    self.on_prev = True
    self._poll()
    set_kph = self.cruise.v_cruise_kph
    engaged = bool(CC.enabled) and 0 < set_kph < V_CRUISE_UNSET
    driving = engaged and bool(inputs_valid) and not stopped_or_braking(CS) and not CS.accFaulted
    buttons = bool(held_buttons) or any(button.type.raw in CRUISE_BUTTONS for button in CS.buttonEvents)
    limit_kph = self.limit(now_ns)
    # KOVA kova_limitlower_1208 (janpoo 12/08 20:11): no new engagement (the driver's choice stays) and no speed (no raise bound)
    # KOVA: 다시 켬·지금 속도는 안 넘김 — 운전자 바꿈은 그 제한 동안 그대로, 올림 없음
    target = self.policy.update(now_ns=now_ns, mode=mode, limit_kph=limit_kph, is_metric=is_metric, engaged=engaged,
                                driving=driving, buttons=buttons, set_kph=set_kph)
    if target is not None:
      self.cruise.v_cruise_kph = self.cruise.v_cruise_cluster_kph = target
      cloudlog.event("road_limit_sync", mode=mode, set_kph=float(set_kph), target_kph=float(target), limit_kph=float(limit_kph))
    return target

  def message(self, mode: int):
    """kovaRoadLimitSync after update() on this step (kova_speedfix_1204): the setting as card runs it, the last valid limit
    number and whether the cluster number follows it (RoadLimitSync.follows), for plannerd."""
    msg = messaging.new_message(SYNC_STATE_SERVICE)
    msg.valid = True
    state = msg.kovaRoadLimitSync
    state.mode = mode if mode in MODES else OFF
    state.limitNumber = min(max(int(self.policy.limit or 0), 0), 255)
    state.follows = self.policy.follows(mode)
    return msg


class RoadLimitFollow:
  """plannerd side (kova_speedfix_1204, janpoo 12/04 09:04 "도로 제한 속도 동기화 옵션을 켰을 때만 들어오는 제한 속도에 맞춰 옵션의
  기능을 반영"): the road speed limit profile (plannerd's road limit CameraRuntime) may slow the car only while card's last
  kovaRoadLimitSync, at most SYNC_STATE_TIMEOUT_NS old, says on and follows (kova_limitlower_1208: on, the old 2). Off, a set
  speed the driver changed under that limit, no sync on this car or card not sending: the runtime gets no cruise speed
  (cruise()), so it slows the car to no road limit and keeps no approach, hold or recovery cap.
  KOVA: 도로 제한 상한은 동기화 켬이 그 제한을 따르는 동안만(운전자가 바꾸면 다음 새 제한까지 안 씀)."""

  def __init__(self, *, subscribe: bool = True):
    self.sock = messaging.sub_sock(SYNC_STATE_SERVICE, conflate=True) if subscribe else None
    self.mode = OFF
    self.follows_limit = False
    self.mono_ns: int | None = None  # logMonoTime of the last kovaRoadLimitSync

  def receive(self, state, mono_ns: int) -> None:
    """A kovaRoadLimitSync reader and its logMonoTime."""
    self.mode, self.follows_limit, self.mono_ns = int(state.mode), bool(state.follows), mono_ns

  def poll(self) -> None:
    """Every plannerd step: the newest kovaRoadLimitSync, without waiting."""
    if self.sock is None:
      return
    try:
      message = messaging.recv_one_or_none(self.sock)
      if message is not None:
        self.receive(message.kovaRoadLimitSync, message.logMonoTime)
    except KjException:  # a message this build cannot read: no sync until the next good one
      self.mono_ns = None

  def follows(self, now_ns: int) -> bool:
    return (self.mono_ns is not None and -LIMIT_AHEAD_NS <= now_ns - self.mono_ns <= SYNC_STATE_TIMEOUT_NS and
            self.mode == ON and self.follows_limit)

  def cruise(self, cruise_mps: float | None, now_ns: int) -> float | None:
    """The cruise speed for the road limit runtime: cruise_mps while the sync (on) follows the limit, else None."""
    return cruise_mps if cruise_mps is not None and self.follows(now_ns) else None
