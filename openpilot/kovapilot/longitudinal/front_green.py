"""KOVA kova_tlgreen_1230 (janpoo 12/30 07:36:09 'master-jh 에 반영해줘 실제로 반영된 코드를 근거로 주행해볼께'): the front green light
start - which cars, the setting, the frontgreend process switch, and the launch's part in plannerd:
- the cars: FRONT_GREEN_CARS (the one list) with the Hyundai / Kia CAN-FD go cap (stop_go_available: radar, openpilot longitudinal).
- the setting FRONT_GREEN_KEY 'Front green light start', on by default; off: frontgreend sends nothing and the launch is as before.
- FrontGreenPath: the frozen mc4.py mc_one()'s 'path + color' at the model's 20 Hz: while the detector's green start (frontgreend,
  kovaFrontGreen, not older than FRESH_NS) is on, the model's 10 s path (modelV2.position.x[-1]) over PATH_M for PATH_S, counted
  from PATH_EARLY_S before the green start came on at the earliest, standing.
launch_runtime gives the launch (launch_profile.LaunchProfile._lead_go_inputs) front_green = that and first in line (meb_lead_go.first_in_line)
and not just after the model switched (NEW_MODEL_NS); the launch starts the car on it where it starts following a departing lead.
KOVA: 맨 앞 초록불 출발 — 대상 차(아이오닉 9 · 현대·기아 CAN-FD 출발 묶음), 설정(기본 켬), frontgreend 를 띄우는 문, plannerd 의 길+색(얼린 mc4 mc_one 꼴).

KOVA kova_greenlag_1230 (janpoo 12/30 21:06:18 '제기된 문제들을 모두 해결할 수 있는 방안이면 좋겠어', plan ① 21:11:19, 21:24:43 'A'):
- the green is fresh by when its frame was taken: green_message also wants the frame (frameTimestampSof, CLOCK_BOOTTIME like the camera's
  timestampSof) under FRESH_NS old - now taken in that clock (plannerd's monotonic now + boot_offset_ns()); 0, a later frame or an
  older one: no green. The go's on time goes to FrontGreenPath in plannerd's monotonic clock (minus that offset), as the model frames.
- FrontGreenLate: a frame LATE_ON_NS or more behind (or one from another clock) turns the front green start off (only it - following a
  departing lead and every other launch as before) and shows '초록불 감지 늦음' on its KovaLink status row (kovaLongitudinalPlan
  .kovaFrontGreenLate, gateway/runtime_states.py); back on once every frame is under LATE_OK_NS for LATE_CLEAR_NS.
KOVA: 초록 새로움 = 찍힌 때(같은 시계) 0.2초 안 · 0.5초 넘게 밀리면 맨 앞 초록 출발만 끄고 KovaLink 상태 줄 '초록불 감지 늦음' · 0.2초 밑 5초면 다시 켬.
"""
import time
from collections import deque
from math import isfinite

from openpilot.kovapilot.longitudinal.stop_go import stop_go_available

FRONT_GREEN_SERVICE = "kovaFrontGreen"
FRONT_GREEN_PROCESS = "frontgreend"
FRONT_GREEN_KEY = "cruise.front_green_go"
FRONT_GREEN_CARS = ("HYUNDAI_IONIQ_9",)   # janpoo's plan 12/30 07:49 ① A (no answer: A) - the one place to change. KOVA: 대상 차 한 곳
FRESH_NS = 200_000_000                    # the detector's message older than this: no green start
PATH_M = 25.0                             # mc4.py mc_one(): x10 > 25.0
PATH_S = 0.5                              # for 0.5 s
PATH_EARLY_S = 0.5                        # counted from 0.5 s before the green start came on
SETTING_READ_NS = 1_000_000_000           # the setting read every second
# KOVA kova_greenlag_1230 (plan ① 21:11:19, 21:24:43 'A'): the frame age rule - one place. KOVA: 밀림 규칙 숫자 한 곳
#   a frame is fresh (decoded by frontgreend, a green for the start) under FRESH_NS (0.2 s) after it was taken;
LATE_ON_NS = 500_000_000                  # a frame more behind than this: the front green start off and '초록불 감지 늦음'
LATE_OK_NS = FRESH_NS                     # back on once every frame is under this (0.2 s) ...
LATE_CLEAR_NS = 5_000_000_000             # ... for this long (5 s)


def frame_clock_ns() -> int:
  """KOVA kova_greenlag_1230: now in the clock of the camera's timestampSof (camerad compares it with nanos_since_boot(), CLOCK_BOOTTIME:
  system/camerad/cameras/spectra.cc processFrame; loggerd copies it to idx.timestampSof, encoder.cc). KOVA: 찍힌 때와 같은 시계(BOOTTIME)."""
  return time.clock_gettime_ns(time.CLOCK_BOOTTIME)


def boot_offset_ns() -> int:
  """KOVA kova_greenlag_1230: CLOCK_BOOTTIME - CLOCK_MONOTONIC now (the time the device slept; 0 when it never did - 12/30 on the car the
  frames' age by logMonoTime was 0.03~0.1 s, so 0 there). Python messages' logMonoTime are monotonic (messaging.new_message)."""
  return time.clock_gettime_ns(time.CLOCK_BOOTTIME) - time.monotonic_ns()


def front_green_car(CP) -> bool:
  """the car the front green light start is for (CarParams; None: no)."""
  try:
    return CP is not None and CP.carFingerprint in FRONT_GREEN_CARS and stop_go_available(CP)
  except Exception:
    return False


def front_green_process(started: bool, params, CP) -> bool:
  """process_config: frontgreend runs onroad on the cars it is for (the setting is read inside)."""
  return started and front_green_car(CP)


def read_front_green_saved(params) -> int:
  """the saved FRONT_GREEN_KEY (0 off, 1 on, the default when not saved); never raises: the error value 0 then."""
  try:
    from openpilot.kovapilot.config.kova_params_cache import kova_values
    value = kova_values(params)[FRONT_GREEN_KEY]
    return value if type(value) is int and value in (0, 1) else 0
  except Exception:
    return 0


def read_front_green(params, CP) -> bool:
  """the setting as the car runs it (car_effective - off on other cars or when not saved on); never raises: off then."""
  try:
    from openpilot.kovapilot.config.kova_params import bundled_setting
    from openpilot.kovapilot.config.kova_params_cache import kova_values
    from openpilot.kovapilot.config.setting_conditions import car_effective
    return car_effective(bundled_setting(FRONT_GREEN_KEY), kova_values(params), CP, params) == 1
  except Exception:
    return False


class FrontGreenSetting:
  """read_front_green on the first call, then every SETTING_READ_NS."""
  def __init__(self, params, CP):
    self.params, self.CP = params, CP
    self.read_ns: int | None = None
    self.on = False

  def update(self, now_ns: int) -> bool:
    if self.read_ns is None or now_ns - self.read_ns >= SETTING_READ_NS:
      self.read_ns = now_ns
      self.on = read_front_green(self.params, self.CP)
    return self.on


class FrontGreenPath:
  """mc4.py mc_one()'s path + color one model frame at a time (update), on the standing model frames: ok = x10 > PATH_M and the frame
  at or after (the green start's on - PATH_EARLY_S); a run of ok frames held PATH_S at a frame from the on, while that green start is
  on, is the start."""
  def __init__(self):
    self.frames: deque = deque(maxlen=100)  # (t s, x10 > PATH_M) of the standing model frames, oldest first

  def reset(self) -> None:
    self.frames.clear()

  def update(self, t_s: float, x10: float, standing: bool, go: bool, go_on_s: float | None) -> bool:
    if not standing:
      self.frames.clear()
      return False
    self.frames.append((t_s, isfinite(x10) and x10 > PATH_M))
    if not go or go_on_s is None or t_s < go_on_s:
      return False
    start = None
    for t, ok in reversed(self.frames):
      if not ok or t < go_on_s - PATH_EARLY_S - 1e-6:
        break
      start = t
    return start is not None and self.frames[-1][1] and t_s - start >= PATH_S - 1e-6


class FrontGreenLate:
  """KOVA kova_greenlag_1230: the detector behind - update(age_ns, now_ns) for each new message (age: frame_age_ns, None for a message
  without a frame time): on at an age over LATE_ON_NS or below 0 (the frame from another clock); off once every age was under LATE_OK_NS
  for LATE_CLEAR_NS (now_ns: plannerd's monotonic clock). count: how many times it came on (this drive). KOVA: 밀림 > 0.5초 켬, 0.2초 밑 5초 끔."""
  def __init__(self):
    self.on = False
    self.ok_since: int | None = None
    self.count = 0

  def reset(self) -> None:
    self.on, self.ok_since = False, None

  def update(self, age_ns: int | None, now_ns: int) -> bool:
    if age_ns is not None and (age_ns > LATE_ON_NS or age_ns < 0):
      if not self.on:
        self.count += 1
      self.on, self.ok_since = True, None
    elif age_ns is not None and age_ns < LATE_OK_NS:
      if self.ok_since is None:
        self.ok_since = now_ns
      if self.on and now_ns - self.ok_since >= LATE_CLEAR_NS:
        self.on = False
    else:
      self.ok_since = None
    return self.on


def frame_age_ns(msg, now_ns: int, boot_ns: int) -> int | None:
  """KOVA kova_greenlag_1230: how long ago the frame of a detector message was taken (frameTimestampSof, CLOCK_BOOTTIME) at plannerd's
  now_ns (monotonic) + boot_ns (boot_offset_ns); None when it has no frame time (0)."""
  try:
    sof = int(msg.frameTimestampSof)
  except Exception:
    return None
  return now_ns + boot_ns - sof if sof > 0 else None


class FrontGreenInput:
  """plannerd: the detector's latest message (conflated socket outside the SubMaster - its checks stay as they are) while the setting is
  on. poll(now_ns) -> (KovaFrontGreen, logMonoTime) or None (setting off, nothing yet, or a broken message).
  KOVA kova_greenlag_1230: + late (FrontGreenLate of each new message's frame age) and boot_ns (boot_offset_ns at that poll)."""
  def __init__(self, params, CP, sock=None, boot=boot_offset_ns):
    import openpilot.cereal.messaging as messaging
    self.setting = FrontGreenSetting(params, CP)
    self.sock = sock if sock is not None else messaging.sub_sock(FRONT_GREEN_SERVICE, conflate=True)
    self.last = None
    self.boot = boot
    self.boot_ns = 0
    self.lag = FrontGreenLate()

  @property
  def late(self) -> bool:
    return self.lag.on

  def poll(self, now_ns: int):
    import openpilot.cereal.messaging as messaging
    new = False
    try:
      msg = messaging.recv_one_or_none(self.sock)
      if msg is not None:
        self.last = (msg.kovaFrontGreen, msg.logMonoTime)
        new = True
    except Exception:
      self.last = None
    if not self.setting.update(now_ns):
      self.lag.reset()
      return None
    try:
      self.boot_ns = int(self.boot())
    except Exception:
      self.boot_ns = 0
    if new:
      self.lag.update(frame_age_ns(self.last[0], now_ns, self.boot_ns), now_ns)
    return self.last


def green_message(front_green, now_ns: int, boot_ns: int = 0):
  """(go on, its on time s) of a fresh detector message; (False, None) when none, older than FRESH_NS or not decoded.
  KOVA kova_greenlag_1230: fresh also by its frame - taken (frameTimestampSof) under FRESH_NS before now_ns + boot_ns (that clock),
  the go's on time not after it; the on time comes back in now_ns's clock (minus boot_ns), as FrontGreenPath compares it with the model
  frames' logMonoTime. KOVA: 찍힌 지 0.2초가 안 된 초록만 · 켜진 때는 plannerd 시계로."""
  if front_green is None:
    return False, None
  msg, mono = front_green
  try:
    if not 0 <= now_ns - mono <= FRESH_NS or not msg.go:
      return False, None
    go_on = int(msg.goOnNanos)
    sof = getattr(msg, "frameTimestampSof", None)   # a KovaFrontGreen always has it (0 when unset); a stand-in without it: as before
    if sof is not None and (int(sof) <= 0 or not 0 <= now_ns + boot_ns - int(sof) < FRESH_NS or go_on > int(sof)):
      return False, None
    return True, (go_on - boot_ns) * 1e-9 if go_on else None
  except Exception:
    return False, None
