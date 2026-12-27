"""KOVA kova_teslasyncfix_1226 (janpoo 12/26 09:13:36 message 1586175113232130169 '테슬라에서 크루즈 악셀 동기화를 할 때 … 악셀을 밟았다 뗄때 속도
감속 없이 자연스럽게 이어지게', 10:30:24 message 1586194440807252052 '추천대로 적용해줘' = decision 1 A): the carry after the accelerator release.

On a Tesla whose accelerator sync is on, for 1.2 s after the driver lets go of the accelerator the planner's output gets a floor: the
mean aEgo of the last 0.3 s before the release (0 if lower) + 0.3 m/s^2, at most 1.0, held 0.8 s then down to 0 over 0.4 s (straight).
Why (kova_teslasyncdip_1226, Model Y HW4.5 rlogs 00000049 of 12/26): the set speed did not lag (all 32 wheel ticks set TACC in 0.19-0.27 s,
the target at the release was the release speed), but at the release the car's own drive unit regenerates (-532 to -856 Nm for 0.7-1.2 s)
while comma asked only -0.12 to +0.20 m/s^2: 1.49 / 1.88 / 1.92 / 3.15 km/h lost (-0.85 to -1.16 m/s^2). On 12/19 01:05:50 a release with
+0.62 m/s^2 asked showed no dip (one scene, another version - a possibility). The numbers are a first guess the car decides.

It starts only on the planner frame the pedal goes 1 -> 0 (pressed more than 0.3 s of the last 1 s), with comma longitudinal engaged for
1 s, TACC on, the planner target at least the release speed - 0.5 km/h, over 30 km/h (the recorded scenes: 55-105 km/h), no brake and no
kova speed cap (kovaLimitReason 0, no cap followed). It ends for good, until the next release, on the brake, the pedal again, openpilot off,
the target under the release speed - 0.5 km/h (the driver lowered TACC, 09:27:11), the sync off, a kova speed cap, under 30 km/h, an FCW,
a stop or a forced deceleration. It never goes over the lowest of the lead MPC (while radard has a lead - without one the MPC has only
its fast fake lead and yref 0, so it only lets the acceleration fade and is no lead bound), the model (e2e) and our caps / approach / E1
candidates (only the cruise candidate is lifted - 09:23:08 lead and 08:57:29 model scenes), rises from the last output at most at the
Tesla DAS_control jerk (4.9 m/s^3), and stays inside ACCEL_MIN..ACCEL_MAX (the planner's clip). A frame with no floor returns the output
untouched (the same bytes), and on every other car or with the sync off nothing is computed.
KOVA kova_teslasyncfix_1226: 뗄 때 가속 이어주기 — 테슬라 ∧ 악셀 동기화 켬에서 페달을 뗀 걸음부터 1.2초 동안 계획기 출력에 바닥
(뗀 앞 0.3초 평균 aEgo(0 밑이면 0) + 0.3, 최대 1.0 m/s² 를 0.8초 든 뒤 0.4초에 0 으로). 까닭: 뗄 때 차 회생(-532~-856 Nm, 0.7~1.2 s)이
콤마 요청(-0.12~+0.20)을 앞섬(1.49~3.15 km/h 떨어짐). 앞차·모델·우리 상한 후보보다 높이지 않음(크루즈 후보만 올림), 오름은 테슬라 jerk
4.9 m/s³ 안, 바닥 0 인 걸음은 출력 그대로(바이트 같음), 다른 차·설정 끔은 셈 0. 앞차 후보(MPC)는 radard 앞차가 있을 때만 바닥의 위 한계 —
앞차가 없으면 MPC 는 가짜 먼 앞차·목표 0 뿐이라 가속을 그냥 줄여 가는 값(앞차 한계 아님). 숫자는 첫 값 — 차에서 정함(차량 미검증).
"""
from collections import deque

from opendbc.car.tesla.stock_set_speed_tick import tesla_set_speed_tick_enabled
from opendbc.car.tesla.values import CarControllerParams
from openpilot.common.constants import CV
from openpilot.common.swaglog import cloudlog

# ---- the numbers (one place; kova_teslasyncdip_1226 RESULT 끝본) ----------------------------------------------------------------
CARRY_BOOST = 0.3          # m/s^2 over the mean aEgo before the release (12/19 01:05:50: +0.62 asked, no dip)
CARRY_MAX = 1.0            # m/s^2, the floor at most
HOLD_S = 0.8               # s the floor is held
RAMP_S = 0.4               # s it goes down to 0, straight (regen of 12/26: 0.7-1.2 s)
PRE_S = 0.3                # s before the release for the mean aEgo
PRESS_WINDOW_S = 1.0       # s before the release in which ...
PRESS_MIN_S = 0.3          # ... the pedal was pressed more than this
TARGET_MARGIN_KPH = 0.5    # the planner target at least the release speed - this to start; under it ends (the driver lowered TACC)
MIN_SPEED_KPH = 30.0       # over this only (the scenes of 12/26: 55-105 km/h, none under 30)
ENGAGED_MIN_S = 1.0        # openpilot engaged at least this long before the release
JERK_UP = CarControllerParams.JERK_LIMIT_MAX  # m/s^3 (4.9, the Tesla DAS_control jerk): the floor rises from the last output at most this
SYNC_POLL_NS = 500_000_000  # the accelerator sync setting read again (when its file changed) at most this often
CRUISE_INDEX = 1           # the planner's cruise candidate (candidates[1]): the one the floor lifts; every other candidate bounds it
MPC_INDEX = 0              # the lead MPC candidate (candidates[0]): a bound while radard has a lead (leadOne / leadTwo present)


def release_carry_car(CP) -> bool:
  """The cars the carry runs on: a Tesla with openpilot longitudinal and PCM cruise whose accelerator sync wheel tick flag is set this
  start (card sets it when cruise.accelerator_sync is on and DisengageOnAccelerator off: vehicle/stock_set_speed_tick.py
  apply_set_speed_tick; opendbc tesla/stock_set_speed_tick.py tesla_set_speed_tick_enabled), not passive or dashcam only.
  KOVA: 이 시동에 악셀 동기화 휠 올림 비트가 선 테슬라 콤마 종방향만."""
  return bool(CP.brand == "tesla" and CP.openpilotLongitudinalControl and CP.pcmCruise and not CP.passive and not CP.dashcamOnly and
              tesla_set_speed_tick_enabled(CP))


class SyncSetting:
  """cruise.accelerator_sync as card reads it (config/cruise_sync_settings.py read_cruise_sync_settings()[0], card's
  cruise_sync_settings[0] that gates the sync every 0.1 s), read again when the saved settings file changed (saved_stamp), at most
  every SYNC_POLL_NS. KOVA: card 이 보는 그 설정(같은 함수), 파일이 바뀌면 다시 읽음."""

  def __init__(self, params=None):
    if params is None:
      from openpilot.common.params import Params
      params = Params()
    self.params = params
    self.stamp = None
    self.value = False
    self.next_ns: int | None = None

  def __call__(self, now_ns: int) -> bool:
    if self.next_ns is None or now_ns >= self.next_ns:
      from openpilot.kovapilot.config.cruise_sync_settings import read_cruise_sync_settings
      from openpilot.kovapilot.config.kova_params import KovaParamsStore, ParamsKovaParamsBackend
      from openpilot.kovapilot.config.kova_params_cache import saved_stamp
      self.next_ns = now_ns + SYNC_POLL_NS
      stamp = saved_stamp(self.params)
      if stamp is None or stamp != self.stamp:
        self.stamp = stamp
        try:
          self.value = bool(read_cruise_sync_settings(KovaParamsStore(ParamsKovaParamsBackend(self.params)))[0])
        except Exception:  # an unreadable setting: no carry (as card: off)
          self.value = False
    return self.value


class ReleaseCarry:
  """The floor after an accelerator release (see the module). apply() every planner frame from _kova_launch; inert (the output as it
  is, nothing computed) on every car but release_carry_car(). last: what the last frame did (tests, replays)."""

  def __init__(self, CP, dt: float, *, sync_on=None):
    self.CP = CP
    self.dt = dt
    self.enabled = release_carry_car(CP)
    self.sync_on = sync_on if sync_on is not None or not self.enabled else SyncSetting()
    self.history: deque[tuple[bool, float]] = deque(maxlen=max(1, round(PRESS_WINDOW_S / dt)))
    self.pre_frames = max(1, round(PRE_S / dt))
    self.press_min_frames = PRESS_MIN_S / dt
    self.engaged_min_frames = round(ENGAGED_MIN_S / dt)
    self.end_frames = round((HOLD_S + RAMP_S) / dt)
    self.gas_prev = False
    self.engaged_frames = 0
    self.active = False
    self.frames = 0  # planner frames since the release
    self.floor_max = 0.0
    self.release_kph = 0.0
    self.ended: str | None = None  # why the last carry ended (kept until the next release)
    self.last = {"active": False, "floor": 0.0, "applied": 0.0, "reason": None}

  def _end(self, reason: str, v_kph: float) -> None:
    if self.active:
      cloudlog.event("release_carry", on=False, reason=reason, t=round(self.frames * self.dt, 2), v_kph=round(v_kph, 1))
    self.active = False
    self.ended = reason
    self.last["reason"] = reason

  def apply(self, sm, candidates, output_a_target: float, a_prev: float, *, now_ns: int, reset_state: bool, fcw: bool,
            should_stop: bool, limit_reason: int, cap_followed: bool) -> float:
    if not self.enabled:
      return output_a_target
    cs = sm['carState']
    gas, brake = bool(cs.gasPressed), bool(cs.brakePressed)
    v_kph, target_kph = float(cs.vEgo) * CV.MS_TO_KPH, float(cs.vCruise)
    engaged = bool(sm['selfdriveState'].enabled) and bool(self.CP.openpilotLongitudinalControl)
    engaged_before = self.engaged_frames
    self.engaged_frames = self.engaged_frames + 1 if engaged else 0
    sync = bool(self.sync_on(now_ns))
    capped = limit_reason != 0 or cap_followed
    self.last = {"active": False, "floor": 0.0, "applied": 0.0, "reason": None, "bound": None}

    if self.gas_prev and not gas:  # the release frame: decide once
      history = list(self.history)
      pressed = sum(1 for g, _ in history if g)
      pre = [a for _, a in history[-self.pre_frames:]]
      mean_a = sum(pre) / len(pre) if pre else 0.0
      checks = (("sync", sync), ("engaged", engaged and engaged_before >= self.engaged_min_frames),
                ("tacc", bool(cs.cruiseState.enabled)), ("press", pressed > self.press_min_frames + 1e-9),
                ("speed", v_kph > MIN_SPEED_KPH), ("target", target_kph >= v_kph - TARGET_MARGIN_KPH), ("brake", not brake),
                ("cap", not capped), ("fcw", not (fcw or should_stop or sm['controlsState'].forceDecel)))
      failed = next((name for name, ok in checks if not ok), None)
      self.active, self.frames, self.ended = failed is None, 0, None
      self.last["reason"] = "on" if failed is None else f"not:{failed}"
      if self.active:
        self.floor_max = min(max(mean_a, 0.0) + CARRY_BOOST, CARRY_MAX)
        self.release_kph = v_kph
        cloudlog.event("release_carry", on=True, floor=round(self.floor_max, 2), v_kph=round(v_kph, 1), target_kph=round(target_kph, 1))
    elif self.active:
      self.frames += 1
    self.history.append((gas, float(cs.aEgo)))
    self.gas_prev = gas
    if not self.active:
      return output_a_target

    # the ends: this frame on no floor, until the next release
    for reason, end in (("brake", brake), ("gas", gas), ("off", not engaged), ("target", target_kph < self.release_kph - TARGET_MARGIN_KPH),
                        ("sync", not sync), ("cap", capped), ("speed", v_kph < MIN_SPEED_KPH),
                        ("fcw", fcw or should_stop or sm['controlsState'].forceDecel), ("time", self.frames >= self.end_frames)):
      if end:
        self._end(reason, v_kph)
        return output_a_target
    t = self.frames * self.dt
    floor = self.floor_max if t < HOLD_S else self.floor_max * max(0.0, (HOLD_S + RAMP_S - t) / RAMP_S)
    self.last.update(active=True, floor=floor)
    if reset_state:  # longitudinal control not on this frame yet (the frame of the release may still read it off): nothing, kept
      return output_a_target
    floor = min(floor, a_prev + JERK_UP * self.dt)
    radar = sm['radarState']
    lead = bool(radar.leadOne.present or radar.leadTwo.present)
    others = [c[0] for i, c in enumerate(candidates) if i != CRUISE_INDEX and (i != MPC_INDEX or lead)]
    if others:
      self.last["bound"] = min(others)
      floor = min(floor, self.last["bound"])
    if floor <= output_a_target:
      return output_a_target
    self.last["applied"] = floor
    return floor
