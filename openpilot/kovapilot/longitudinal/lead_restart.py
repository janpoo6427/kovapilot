from dataclasses import dataclass


STABLE_STOP_NS = 500_000_000
DEPARTURE_CONFIRM_NS = 250_000_000
MIN_DEPARTURE_M = 0.8
MIN_DEPARTURE_MPS = 0.35
MAX_STOPPED_LEAD_SPEED_MPS = 0.25
# KOVA kova_leadgo_1207 (janpoo 2026-12-07 21:03:20 'D', 21:15:15 approved): the lead that leaves while the driving model still
# says stop (launch_profile.py, following the lead off) counts from this far beyond where it stood at this speed or more, for
# DEPARTURE_CONFIRM_NS, in its own LeadDeparture; MIN_DEPARTURE_M and MIN_DEPARTURE_MPS stay for the former use.
LEAD_GO_DEPARTURE_M = 3.0
LEAD_GO_DEPARTURE_MPS = 1.0
# KOVA kova_jamfix_1223 (janpoo 12/23 20:17:07 '1. B 2.A ... standard 3m', ① B): following the lead off (launch_profile.py,
# LeadGoState.following) starts once the stopped lead went this far beyond where it stood - its speed, time, track number, side and
# the model path 10 s ahead as they were; the 'lead departed' alert only keeps LEAD_GO_DEPARTURE_M (3 m), so a lead that goes 1.5 m
# and stops again in a jam sounds no more often than before. The reason (kova_jamgo_1223 RESULT 3, log 00000853 12/23): the 3 m gate
# took 1.46-2.16 s (1.86 s in the middle) of the 3.4 s from the lead leaving to our moving.
# KOVA: 따라 출발(2)을 켜는 앞차 거리 문 3 m → 1.5 m(장푸님 12/23 20:17:07 '1. B') — 앞차가 선 자리에서 간 거리만, 속도·시간·번호·옆·
# 모델 10초 뒤 속도 문은 그대로 · '앞차 출발' 알림만(1)은 3 m 그대로(1.5 m 가다 다시 서는 정체에서 소리 잦아짐 0). 까닭: 0853 3 m 문이
# 떠남→움직임 3.4초 가운데 1.46~2.16초(가운데 1.86)를 먹음.
LEAD_GO_FOLLOW_DEPARTURE_M = 1.5
# KOVA kova_drive10_1216 (janpoo 12/16 21:35:54 '2. A'): the 'lead departed' alert only (launch_profile LeadGoState.departed) also
# counts a slower departure (LEAD_GO_DEPARTURE_M at this speed or more), sees the lead further and wider (launch_runtime, the alert
# observation) and keeps its evidence over a new radar track number at or beyond the last one (LeadDeparture follow_farther: at most
# LEAD_GO_ALERT_SAME_LEAD_M nearer; log 00000828 12/16 19:19, the lead left at 0.6-0.9 m/s 1.0-1.9 m aside as 6340 -> 6781 -> 6787).
# Following the lead off and the launch keep the values above (the car moves as before). KOVA: '앞차 출발' 알림만 0.5 m/s·옆 1.8 m·
# 30 m·같은 줄 더 먼 새 번호는 이어 봄 — 따라 출발·출발 기다림은 옛 값 그대로(차 움직임 바뀜 0).
LEAD_GO_ALERT_DEPARTURE_MPS = 0.5
LEAD_GO_ALERT_MAX_DISTANCE_M = 30.0
LEAD_GO_ALERT_MAX_LATERAL_M = 1.8
LEAD_GO_ALERT_SAME_LEAD_M = 0.5
# KOVA kova_boostgo_1224 (janpoo 12/24 09:39:09 '정차 재출발에 정체 구간에 재출발을 안하는데??', 10:42:33 '2. A'): following the lead off
# (launch_profile lead_go_follow_departure) also counts a lead that never stood: rolling_baseline - from its distance in the frame we
# first stood (the first observation, before it is armed), LEAD_GO_FOLLOW_DEPARTURE_M beyond at LEAD_GO_DEPARTURE_MPS or more for
# DEPARTURE_CONFIRM_NS. The reason (kova_accelpulse_1224 RESULT 5b, drive 0000085a 09:36:27 / 09:36:57 / 09:37:40): in a jam the lead
# rolled on at 0.36-1.4 m/s and never stood 0.5 s, so the evidence never started and the driver pressed the accelerator 5.0-5.3 s on.
# KOVA: 앞차가 안 서고 구르는 정체 — 따라 출발 증거만 '우리가 선 때 거리 + 1.5 m·1.0 m/s·0.25초'(번호 바뀜·앞차 잃음 = 처음부터,
# 앞차가 나중에 0.5초 서면 그 자리 기준이 이김, armed 는 안 켬). 알림만·출발 기다림·같은 번호 증거는 그대로(인자 기본 거짓).



@dataclass(frozen=True)
class LeadObservation:
  track_id: int
  distance_m: float
  speed_mps: float
  sample_ns: int


class LeadDeparture:
  """Evidence that the stopped lead ahead drove away: the same continuously tracked, radar-matched lead stood still
  for STABLE_STOP_NS while we stood (armed), then moved MIN_DEPARTURE_M away at MIN_DEPARTURE_MPS or more for
  DEPARTURE_CONFIRM_NS (confirmed). A lost or replaced lead never confirms. The launch from a standstill waits on it
  (kovapilot/longitudinal/launch_profile.py); it was the evidence of the former lead restart response.
  The distance and speed are arguments (kova_leadgo_1207): MIN_DEPARTURE_M and MIN_DEPARTURE_MPS unless given, so the former
  use is as it was; following the lead off takes LEAD_GO_DEPARTURE_M and LEAD_GO_DEPARTURE_MPS.
  follow_farther (kova_drive10_1216, the 'lead departed' alert only): a new track number at most LEAD_GO_ALERT_SAME_LEAD_M nearer than
  the last one seen (the radar renumbers the same car as it pulls away) keeps the evidence; False (every other use): from the start.
  rolling_baseline (kova_boostgo_1224, following the lead off only): before it is armed, the lead's distance in the first observation
  standing (the frame we stood) is a baseline too - the same departure from there (a lead that rolls on and never stands); a new number
  or a lost lead clears it (no new one in that stop), a stand of STABLE_STOP_NS takes over with its own baseline; `armed` stays the
  stand's alone. False (every other use): as before."""
  def __init__(self, min_departure_m: float = MIN_DEPARTURE_M, min_departure_mps: float = MIN_DEPARTURE_MPS, follow_farther: bool = False,
               rolling_baseline: bool = False):
    self.min_departure_m = min_departure_m
    self.min_departure_mps = min_departure_mps
    self.follow_farther = follow_farther
    self.rolling_baseline = rolling_baseline  # KOVA kova_boostgo_1224
    self.reset()

  def reset(self) -> None:
    self.track: LeadObservation | None = None
    self.stopped_since: int | None = None
    self.moving_since: int | None = None
    self.baseline_distance: float | None = None
    self.armed = False
    self.rolling_distance: float | None = None  # KOVA kova_boostgo_1224: the lead's distance in the frame we stood
    self.stood = False  # KOVA kova_boostgo_1224: the first observation standing went by

  def observe(self, lead: LeadObservation | None, standing: bool) -> None:
    first_stand = self.rolling_baseline and standing and not self.stood  # KOVA kova_boostgo_1224: the frame we stood
    if standing:
      self.stood = True
    if lead is None:
      self.track = None
      self.stopped_since = self.moving_since = self.baseline_distance = None
      self.rolling_distance = None  # KOVA kova_boostgo_1224: a lost lead, from the start
      return
    if self.track is None or lead.track_id != self.track.track_id:
      # KOVA kova_drive10_1216: with follow_farther a new number at or beyond the last one is the same lead (its evidence goes on)
      if not (self.follow_farther and self.track is not None and lead.distance_m >= self.track.distance_m - LEAD_GO_ALERT_SAME_LEAD_M):
        self.stopped_since = self.moving_since = None
        self.baseline_distance = None
        self.rolling_distance = None  # KOVA kova_boostgo_1224: a new number, from the start
    elif lead.sample_ns <= self.track.sample_ns:
      return
    self.track = lead
    if first_stand and not self.armed:
      self.rolling_distance = lead.distance_m  # KOVA kova_boostgo_1224: where the lead was when we stood
    if standing and abs(lead.speed_mps) <= MAX_STOPPED_LEAD_SPEED_MPS:
      if self.stopped_since is None:
        self.stopped_since = lead.sample_ns
      if lead.sample_ns - self.stopped_since >= STABLE_STOP_NS:
        self.armed = True
        self.baseline_distance = lead.distance_m
      self.moving_since = None
    else:
      self.stopped_since = None
      # KOVA kova_boostgo_1224: the stand's baseline first, else (rolling_baseline) where the lead was when we stood
      baseline = self.baseline_distance if self.baseline_distance is not None else self.rolling_distance
      if (baseline is not None and lead.distance_m - baseline >= self.min_departure_m and
          lead.speed_mps >= self.min_departure_mps):
        if self.moving_since is None:
          self.moving_since = lead.sample_ns
      else:
        self.moving_since = None

  @property
  def moving(self) -> bool:
    return self.track is not None and self.moving_since is not None

  @property
  def confirmed(self) -> bool:
    return self.moving and self.track.sample_ns - self.moving_since >= DEPARTURE_CONFIRM_NS
