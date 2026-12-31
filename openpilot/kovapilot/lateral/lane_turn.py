"""KOVA kova_laneturn_1231 - Lane Turn (labs steering.lane_turn_desire): the low speed turn desire for the driving model.

janpoo 2026-12-30 12:41:01 (message 1587676860186238998) '1. A 2. 승인': the plan of 12/30 11:59 (1587666593159057505) and 12:12
(1587669629093019700, 1587669631420866742, 1587669634520449115), the automatic turn signal as it is (1 A: not widened, panda and opendbc
untouched); 12/31 07:08:47 (1587955641354293329) 'B': the brake wait of selfdrived (custom.capnp KovaSelfdriveState.laneTurnCruise,
engagement/pedal_resume.py BrakeWait).

On (all of them, judged on each model frame after DesireHelper.update, from the inputs the lane change reads - carState, carControl.latActive,
kovaNavigation - so no car code, opendbc or panda is touched): the labs setting on as the car runs it (config/setting_conditions.py
car_effective: Labs on and openpilot longitudinal applied), the cruise state of selfdrived on or brakeWait (that one field only, fresh and
valid), steering (carControl.latActive, or standing with steering requested and no steering fault: NavBlinker._stopped_steering, the
automatic turn signal's judgement), Drive, slower than ON_BELOW_KPH, the lane change state off, a turn signal on that side alone (the driver's
stalk as DesireHelper sees it, or the automatic turn signal lit for a turn code - not a ramp, not a lane change; both lamps = hazard: no), no
blind spot and no opposite steering on that side, the navigation (kovaNavigation, live by nav_blinker.navigation_live) guiding a turn that
way (nav_blinker.TURN_CODES: no U-turn, rotary, Y fork or tollgate) within NAV_TURN_DISTANCE_M, and the running model's inputs of the form
desire [8] and state_desire_q [N, 1, 8] (else unsupported).
Kept (the navigation is looked at only to turn on): also standing, also in the brake wait. One frame of none every (N - REPULSE_MARGIN)
frames gives the pulse again (N: the shorter desire memory of the two models). Meanwhile LaneCurvature adds no lane centering and no VW lane
guard (kovapilot/addon/modeld.py); the stop, the braking and the torque and angle limits are as they are.
Ended (any): that turn signal off, the other side's or both lamps, faster than OFF_ABOVE_KPH, the driver's opposite steering
(AutoLaneChange.opposite_steer, the lane change cancel's judgement) or the blind spot on that side (both lock: not again until that turn
signal goes off), a lane change starting (state not off), steering off, the cruise state neither on nor brakeWait (its value tells the
reason), leaving Drive, the setting off (Labs off too), a model switch (small <-> big) or a model of another form.
At the end the next model frame has no turn desire and the turn places 1 and 2 of the desire memory of both models (the big model's child
process too, through its RUN) and of their NaN hold copies (output_hold.StateBackup, its desire record too) are 0; every other place is
untouched. A model switch also clears the turn places of the new model's desire record (prev_desire), so the next start pulses once.
The setting is read every READ_EVERY_OFF frames, every READ_EVERY_ON frames while on. Whether the model turns with it is not checked: not on a
car yet. Never raises into modeld: an error is logged once and ends it (cleared).
KOVA kova_turnjit_1231 (janpoo 2026-12-31 14:05:31 message 1588060514469150861 '1.A'): the big (eGPU) model's turn places are cleared on
its device. On 12/31 13:06:30 the first and only clear of a drive took 334 ms in the big model's child (its RUN limit 0.1 s: 'Big Model
Failed'): the host read of an eGPU buffer (as_memoryview) has no host mapping over USB and becomes a copy program made mid-drive - Sunny
issue #2213, fixed by #2217 with a TinyJit warmed twice. So here: the child warms one TinyJit (TurnClear: places 1 and 2 of the desire
memory and of its NaN hold copy, the pick of turn_memory) twice at BACKUP, before tinygrad's compile pool closes, and clears through it
(no compile, no host read); a big model whose clear is not prepared (or one in modeld itself) is unsupported for Lane Turn (memory_length)
and never cleared through the host. The small model (QCOM: a host mapping) is cleared as before. Each clear has its line (ms, buffers).
The eGPU's time is not measured on the worker: not on a car yet.
KOVA kova_laneturn_1231: 실험실 'Lane Turn' — 조건이 다 맞으면 모델에 그쪽 회전 의도(1·2)를 넣고, (기억칸 - 2)장마다 한 장 none 으로 다시 펄스,
켠 동안 차로 가운데 보정·VW 넘음 방지 더하기만 끔. 끝나면 다음 장부터 의도 none + 두 모델 기억칸·NaN 참기 사본의 1·2칸만 0. 모델 반응 미확인.
kova_turnjit_1231: 큰 모델(외장 GPU) 기억칸·NaN 참기 사본은 자식이 BACKUP 때 두 번 데운 TinyJit 하나로 GPU 안에서 비움(컴파일·호스트 읽기 0,
Sunny #2217 꼴) — 준비 안 된 큰 모델(또는 modeld 안 큰 모델)은 Lane Turn 안 켬·호스트로 안 비움. 작은 모델은 그대로. 비울 때마다 ms 줄.
"""
import math
import time

import numpy as np

from openpilot.cereal import log
from openpilot.common.swaglog import cloudlog
from openpilot.kovapilot.engagement.pedal_resume import (CRUISE_BRAKE_WAIT, CRUISE_CANCEL, CRUISE_MAIN_OFF, CRUISE_ON,
                                                         CRUISE_WAIT_ENDED)
from openpilot.kovapilot.navigation.nav_blinker import LEFT, RIGHT, TURN_CODES, guidance_from_navigation, navigation_live

LANE_TURN_KEY = "steering.lane_turn_desire"
ON_BELOW_KPH = 25.0  # km/h: turns on below this (janpoo 12/30 '3 A') / 시속 25 km 밑에서 켬
OFF_ABOVE_KPH = 28.0  # km/h: ends above this, 3 km/h over the start (janpoo 12/30 '3 A') / 시속 28 km 넘으면 끝
NAV_TURN_DISTANCE_M = 100.0  # m: the navigation guides that turn within this (janpoo 12/30 '2 C') / 내비 그쪽 회전 안내 100 m 안
# the pulse again every (desire memory length - REPULSE_MARGIN) frames: one frame of none, so the turn stays inside the memory (Sunny
# modeld_v2 turn_repulse = min(desire frames) - 2; 132 places: 130 frames, 6.5 s) / (기억칸 길이 - 2)장마다 한 장 none
REPULSE_MARGIN = 2
DESIRE_LEN = 8  # log.Desire places (ModelConstants.DESIRE_LEN) / 의도 칸 수
READ_EVERY_OFF = 20  # model frames (1 s): the setting read while not on / 꺼져 있을 때 1초마다 읽음
READ_EVERY_ON = 10  # model frames (0.5 s): while on, so turning it off ends it within 1 s / 켠 동안 0.5초마다(끄면 1초 안 끝)
# kovaSelfdriveState comes every 10 ms; older than this it is lost (the 0.5 s of the gateway's other cereal reads, CAR_CONTROL_FRESH_NS):
# then cruise counts as off / 크루즈 상태 칸이 이보다 오래되면 꺼짐으로 봄(게이트웨이 cereal 0.5초와 같음)
CRUISE_FRESH_NS = 500_000_000
TURN_DESIRES = {LEFT: log.Desire.turnLeft, RIGHT: log.Desire.turnRight}  # 1, 2
TURN_PLACES = slice(log.Desire.turnLeft, log.Desire.turnRight + 1)  # places 1 and 2 / 1·2칸
MEMORY = "state_desire_q"  # the model's desire memory (state_pairs) / 모델 의도 기억칸
STATES = ("off", "active", "clearing", "locked")  # custom.KovaModelMeta.LaneTurnState
CRUISE_ON_KINDS = (CRUISE_ON, CRUISE_BRAKE_WAIT)
CRUISE_STALE = "stale"
CRUISE_REASONS = {CRUISE_WAIT_ENDED: "wait_end", CRUISE_CANCEL: "cancel", CRUISE_MAIN_OFF: "main_off", CRUISE_STALE: "cruise_stale"}
LOCKING = ("opposite_steer", "bsm")
# the short reasons of kovaModelMeta.laneTurnReason (the last change) / 까닭 글자
REASONS = {
  "on_lever": "켬 — 운전자 레버 깜빡이 / on, the driver's turn signal",
  "on_auto_blinker": "켬 — 자동 깜빡이가 회전 코드로 켠 램프 / on, the automatic turn signal of a turn",
  "brake_wait": "브레이크 대기로 이어 감 / goes on through the brake wait",
  "brake_wait_resumed": "브레이크 대기 뒤 크루즈 다시 켜져 이어 감 / cruise on again after the brake wait, goes on",
  "blinker_off": "깜빡이 꺼짐 / the turn signal off",
  "opposite_blinker": "반대쪽 깜빡이 / the other side's turn signal",
  "hazard": "양쪽 깜빡이(비상등) / both lamps (hazard)",
  "speed": "시속 28 km 넘음 / faster than 28 km/h",
  "opposite_steer": "반대쪽 핸들 힘(막음) / the driver's opposite steering (locked)",
  "bsm": "그쪽 BSM(막음) / the blind spot on that side (locked)",
  "lane_change": "차선 변경 시작 / a lane change starts",
  "lat_off": "조향 꺼짐 / steering off",
  "gear": "D 아님 / not in Drive",
  "wait_end": "대기 끝(0.5초) / the brake wait ended (0.5 s)",
  "cancel": "취소 버튼 / the cancel button",
  "main_off": "MAIN 끔 / MAIN off",
  "cruise_off": "크루즈 꺼짐 / cruise off",
  "cruise_stale": "크루즈 상태 없음·오래됨·valid 아님 / no fresh valid cruise state",
  "setting_off": "설정 끔(실험실 끔 포함) / the setting off (Labs off too)",
  "model_switch": "모델 바뀜 / the model switched",
  "unsupported": "모델 입력 꼴 다름 / a model of another input form",
  "unlocked": "막음 풀림(그 깜빡이 꺼짐) / the lock ended (that turn signal off)",
  "error": "오류(한 번 기록) / an error (logged once)",
}


def read_lane_turn(params) -> int:
  """The saved LANE_TURN_KEY (0 off, 1 on). Never raises: 0 then. / 저장 값(못 읽으면 0)."""
  try:
    from openpilot.kovapilot.config.kova_params_cache import kova_values
    value = kova_values(params)[LANE_TURN_KEY]
    return value if type(value) is int and value in (0, 1) else 0
  except Exception:
    return 0


def running_lane_turn(params, CP) -> bool:
  """The setting as the car runs it, by the one judgement of the definition (Labs on, openpilot longitudinal applied), as KovaLink shows
  it. Raises when it cannot be read (Lane Turn runs off then). / 차가 도는 값(한 판단) — 못 읽으면 예외(끔으로)."""
  from openpilot.kovapilot.config.kova_params import bundled_setting
  from openpilot.kovapilot.config.kova_params_cache import kova_values
  from openpilot.kovapilot.config.setting_conditions import car_effective
  return car_effective(bundled_setting(LANE_TURN_KEY), kova_values(params), CP, params) == 1


def _shapes(model) -> dict:
  """name -> shape of a model's inputs: ModelState.input_shapes, or the big model child's answer (BigModelProxy.kova_desire_shapes)."""
  shapes = getattr(model, "kova_desire_shapes", None)
  if shapes is not None:
    return {name: tuple(shape) for name, shape in shapes.items()}
  return {name: tuple(spec[0]) for name, spec in (getattr(model, "input_shapes", None) or {}).items()}


def memory_length(model) -> int | None:
  """N of a model whose inputs are desire [8] and state_desire_q [N, 1, 8]; None for any other form. / 꼴이 맞는 모델의 기억칸 길이.
  KOVA kova_turnjit_1231: None too for a big (eGPU) model whose turn places cannot be cleared on its device - kova_turn_ready True only
  after its child warmed TurnClear at BACKUP (big_model_proc.BigModelProxy); a big model built in modeld itself has none (never cleared
  through the host, Sunny #2213). / GPU 비우기 준비 안 된 큰 모델은 None(Lane Turn 안 켬)."""
  if getattr(model, "chestnut", False) and getattr(model, "kova_turn_ready", False) is not True:
    return None
  shapes = _shapes(model)
  desire, memory = shapes.get("desire"), shapes.get(MEMORY)
  if desire is None or memory is None or math.prod(desire) != DESIRE_LEN or desire[-1] != DESIRE_LEN:
    return None
  if len(memory) != 3 or memory[1] != 1 or memory[2] != DESIRE_LEN or memory[0] <= REPULSE_MARGIN:
    return None
  return int(memory[0])


def _models(*models) -> list:
  seen = []
  for model in models:
    if model is not None and all(model is not other for other in seen):
      seen.append(model)
  return seen


def _desire_memory(t) -> bool:
  shape = tuple(getattr(t, "shape", ()))
  return len(shape) == 3 and shape[1] == 1 and shape[2] == DESIRE_LEN


def zero_turn_places(t) -> None:
  """Places 1 and 2 of a desire memory buffer to 0 through the host, the rest byte for byte as it was: read back, set, copied in the way
  comma #39715 clears a state input (a buffer copy - no kernel of a tensor op compiled mid-drive).
  1·2칸만 0 — 호스트로 읽어 고친 뒤 버퍼 복사로 다시 씀(순정 #39715 꼴, 다른 칸 바이트 그대로)."""
  from tinygrad.tensor import Tensor
  buf = t._buffer()
  host = np.frombuffer(buf.as_memoryview(), dtype=np.dtype(t.dtype.fmt)).reshape(t.shape).copy()
  host[..., TURN_PLACES] = 0
  buf.copy_from(Tensor(np.ascontiguousarray(host).reshape(-1).view(np.uint8), device="NPY")._buffer())


def clear_prev_desire(model) -> None:
  prev = getattr(model, "prev_desire", None)
  if prev is not None:
    prev[TURN_PLACES] = 0


def turn_memory(model) -> list:
  """The desire memory buffers whose turn places are cleared, in order: a model's input queues named in state_pairs with 'desire' of the
  form [N, 1, 8], then the same pick of its NaN hold copy in this process (output_hold.StateBackup.backup; a RemoteBackup's copies are in
  the child). KOVA kova_turnjit_1231: the one pick of the host clear and of the device clear (TurnClear). / 비울 기억칸 고르기 한 곳."""
  picked = []
  queues = getattr(model, "input_queues", None) or {}
  for name in getattr(model, "state_pairs", None) or ():
    if "desire" in name and name in queues and _desire_memory(queues[name]):
      picked.append(queues[name])
  copies = getattr(getattr(model, "kova_hold_backup", None), "backup", None)
  if isinstance(copies, dict):  # a StateBackup in this process (a RemoteBackup's copies are in the child)
    for name, t in copies.items():
      if "desire" in name and _desire_memory(t):
        picked.append(t)
  return picked


def _clear_desire_records(model) -> None:
  """The host desire records (prev_desire) of the NaN hold copy in this process and of the model. / desire 기록(사본·모델)."""
  backup = getattr(model, "kova_hold_backup", None)
  if isinstance(getattr(backup, "backup", None), dict):
    clear_prev_desire(backup)
  clear_prev_desire(model)


def _turn_clear_line(**fields) -> None:
  """KOVA kova_turnjit_1231: one line for each clear in modeld (cloudlog 'kova_laneturn' phase turn_clear, in the qlog too: error=True).
  Never raises. / modeld 안 비우기마다 한 줄."""
  try:
    from openpilot.kovapilot.models import log_lines
    log_lines.write(cloudlog, "kova_laneturn", "turn_clear", fields, error=True)
  except Exception:
    pass


def clear_turn_memory(model) -> int:
  """The turn places of a model's desire memory, of its NaN hold copy (output_hold.StateBackup: its buffers and its desire record) and of
  its desire record (prev_desire); returns the buffers cleared here. The big model's child (BigModelProxy) clears its own before its next
  run (the request goes with that RUN: big_model_worker.Worker.on_run) - 1 here. A buffer of another form is left as it is.
  KOVA kova_turnjit_1231: there (the big model with its TurnClear, kova_turn_jit) on the device through the jit warmed at BACKUP - 0 and
  nothing cleared when it is not prepared; a big model without one is never cleared through the host (Sunny #2213: no host mapping over
  USB). The small model as before (through its host mapping), its line with the time and the buffers.
  모델 기억칸·NaN 참기 사본·desire 기록의 1·2칸 — 자식 프로세스 큰 모델은 다음 RUN 에 실어 자식이 GPU 안에서(준비 안 됐으면 안 비움), 작은 모델은 그대로."""
  if hasattr(model, "kova_turn_clear"):
    model.kova_turn_clear = True
    return 1
  device = getattr(model, "kova_turn_jit", None)
  if device is not None:  # the big model in its child: on its device (0 when the clear is not prepared)
    return device.clear(model)
  if getattr(model, "chestnut", False):
    return 0  # a big model with no device clear: never through the host (Lane Turn does not run on it: memory_length)
  t0 = time.perf_counter()
  tensors = turn_memory(model)
  for t in tensors:
    zero_turn_places(t)
  _clear_desire_records(model)
  _turn_clear_line(model="small", buffers=len(tensors), ms=round((time.perf_counter() - t0) * 1e3, 2))
  return len(tensors)


def _clear_turn_places(tensors) -> None:
  """TurnClear's TinyJit body (Sunny #2217 _clear_turns): places 1 and 2 of each desire memory to 0 on its device."""
  for t in tensors:
    t[..., TURN_PLACES].assign(0).realize()


class TurnClear:
  """KOVA kova_turnjit_1231 (janpoo 12/31 14:05:31 '1.A'; Sunny #2217): the big (eGPU) model's turn places cleared in its child on its
  device - one TinyJit over turn_memory's pick (the desire memory, then the NaN hold copy). Warmed twice at BACKUP (prepare: TinyJit
  compiles on its first two calls); after that a clear only queues the captured kernels on the device - no compile, no host read (an
  eGPU buffer has no host mapping over USB: as_memoryview would make and run a copy program mid-drive, Sunny #2213). The jit takes the
  buffers as they are at each call (the stock run swaps its queues: the same form, the other buffer). The host desire records as before.
  KOVA: 큰 모델 자식 안 회전 1·2칸 GPU 비우기 TinyJit 하나 — BACKUP 때 두 번 데움, 그 뒤 비우기는 잡아 둔 커널만 큐에(컴파일·호스트 읽기 0)."""

  def __init__(self):
    from tinygrad.engine.jit import TinyJit
    self.jit = TinyJit(_clear_turn_places)
    self.ready = False
    self.why: str | None = "not_prepared"
    self.buffers = 0  # the buffers it was warmed with
    self.ms: float | None = None  # the warming's time

  def prepare(self, model) -> dict:
    """Two calls on the model's buffers now (after the stock warmup's clearing they hold zeros: nothing changes); ready once the second
    captured it. Never raises (why instead). / 두 번 데움 — 못 하면 까닭."""
    t0 = time.perf_counter()
    self.ready, self.why = False, None
    try:
      tensors = turn_memory(model)
      if not tensors:
        self.why = "no_desire_memory"
      else:
        for _ in range(2):  # TinyJit compiles on its first two calls
          self.jit(tensors)
        if getattr(self.jit, "captured", None) is None:
          self.why = "not_captured"  # tinygrad's JIT off: every call would compile
        else:
          self.ready, self.buffers = True, len(tensors)
    except Exception as e:
      self.why = f"{type(e).__name__}: {e}"[:200]
    self.ms = round((time.perf_counter() - t0) * 1e3, 1)
    return {"ready": self.ready, "ms": self.ms, "why": self.why, "buffers": self.buffers}

  def clear(self, model) -> int:
    """The buffers cleared through the jit, and the desire records; 0 and nothing cleared when not prepared. What the jit raises goes
    on (the frame's error, as Sunny's). / 준비됐으면 jit 로 비움, 아니면 0(안 비움)."""
    if not self.ready:
      return 0
    tensors = turn_memory(model)
    self.jit(tensors)
    _clear_desire_records(model)
    return len(tensors)


def prepare_turn_clear(model) -> dict:
  """KOVA kova_turnjit_1231: the big model's child at BACKUP (big_model_worker, after StateBackup.build, before close_compile_pool): its
  TurnClear made and warmed (model.kova_turn_jit), the answer for modeld (ready, ms, why, buffers). Never raises.
  / 자식 BACKUP 에서 만들고 두 번 데움(컴파일 풀 닫기 전)."""
  try:
    model.kova_turn_jit = TurnClear()
  except Exception as e:
    return {"ready": False, "ms": None, "why": f"{type(e).__name__}: {e}"[:200], "buffers": 0}
  return model.kova_turn_jit.prepare(model)


class LaneTurnModeld:
  """modeld's one object (made next to LaneCurvature): before_run() right before each model run, update() after DesireHelper.update."""

  def __init__(self, CP, params, curvature=None, setting: int | None = None):
    self.CP = CP
    self.params = params
    self.fixed = setting  # tests: 0 / 1 instead of the reads
    self.setting = False
    self.read_frame = 0  # model frames since the last read (read when 0)
    self.reads = 0
    self.read_failed = False
    self.failed = False
    self.side: str | None = None  # the turn desire side (LEFT / RIGHT) while on
    self.lock_side: str | None = None
    self.frames = 0  # update() frames since it turned on (1 = the start)
    self.send_turn = False  # the next model frame gets the turn desire
    self.reason = ""
    self.ended = False  # it ended in this frame (the record says clearing)
    self.clear_pending = False  # the next before_run clears the turn places of both models
    self.cruise_prev: str | None = None
    self.model_prev = None
    self.memory_len: int | None = None
    self.repulse: int | None = None  # memory_len - REPULSE_MARGIN, None: unsupported
    self.prob = 0.0
    self.clears = 0  # buffers cleared (tests)
    if curvature is not None:
      curvature.lane_turn = self  # LaneCurvature adds no centering and no guard while it is on

  @property
  def active(self) -> bool:
    return self.side is not None

  # ---- before each model run ----------------------------------------------------------------------------------------------------
  def before_run(self, model, small_model, inputs) -> None:
    """A model switch ends it (and clears the new model's turn record), the turn places cleared after an end, then this frame's turn
    desire into inputs['desire_pulse'] (the stock pulse makes its rising edge). / 모델 바뀜 · 끝난 뒤 비우기 · 이 장 회전 의도."""
    try:
      before = []
      if model is not self.model_prev:
        if self.model_prev is not None:
          if self.side is not None:
            self._end("model_switch")
          clear_prev_desire(model)
          before.append(self.model_prev)  # cleared with them: a later switch back finds no turn in its memory / 앞 모델도
        self.model_prev = model
        lengths = [memory_length(m) for m in _models(model, small_model)]
        self.memory_len = None if lengths[0] is None else min(n for n in lengths if n is not None)
        self.repulse = None if self.memory_len is None else self.memory_len - REPULSE_MARGIN
      if self.side is not None and self.repulse is None:
        self._end("unsupported")
      if self.clear_pending:
        self.clear_pending = False
        for m in _models(model, small_model, *before):
          self.clears += clear_turn_memory(m)
      if self.side is not None and self.send_turn:
        inputs['desire_pulse'][TURN_DESIRES[self.side]] = 1.0
    except Exception:
      self._fail()

  # ---- after DesireHelper.update --------------------------------------------------------------------------------------------------
  def update(self, sm, meta, kova_meta, DH, NB, ALC, driver_cs, now_ns: int) -> None:
    """One model frame: the state for the next frame, and its record in kovaModelMeta. / 다음 장 상태와 이 장 기록."""
    try:
      self._poll_setting()
      self.prob = self._turn_prob(meta)
      self._step(sm, DH, NB, ALC, driver_cs, now_ns)
    except Exception:
      self._fail()
    self._publish(kova_meta)

  @staticmethod
  def _turn_prob(meta) -> float:
    """desireState turnLeft + turnRight of this frame (the record only), read by index as modeld reads its lane change places - never
    iterated, so a message of another form cannot run on; 0.0 without them. / 이 장 회전 확률(기록만) — 번호로 읽음(돌지 않음), 없으면 0."""
    try:
      desire_state = meta.desireState
      return float(desire_state[log.Desire.turnLeft]) + float(desire_state[log.Desire.turnRight])
    except (AttributeError, IndexError, TypeError, ValueError):
      return 0.0

  def _poll_setting(self) -> None:
    if self.fixed is not None:
      self.setting = bool(self.fixed)
      return
    if self.read_frame == 0:
      self.reads += 1
      try:
        self.setting = bool(running_lane_turn(self.params, self.CP))
      except Exception:
        self.setting = False
        if not self.read_failed:
          self.read_failed = True
          cloudlog.exception("kova_laneturn: the setting could not be read, runs off")
    self.read_frame = (self.read_frame + 1) % (READ_EVERY_ON if self.side is not None else READ_EVERY_OFF)

  def _cruise(self, sm, now_ns: int) -> str:
    """kovaSelfdriveState.laneTurnCruise of a fresh valid message, CRUISE_STALE otherwise - the only cruise Lane Turn looks at."""
    try:
      kss, mono, valid = sm["kovaSelfdriveState"], int(sm.logMonoTime["kovaSelfdriveState"]), sm.valid["kovaSelfdriveState"]
    except (KeyError, AttributeError, TypeError):
      return CRUISE_STALE
    if not valid or mono <= 0 or not 0 <= now_ns - mono <= CRUISE_FRESH_NS:
      return CRUISE_STALE
    return str(kss.laneTurnCruise)

  @staticmethod
  def _auto_turn_lamp(side: str, NB) -> bool:
    """The automatic turn signal lit on that side for a turn (TURN_CODES: not a ramp; reason 'turn': not a lane change or a hold)."""
    return getattr(NB, "side", None) == side and getattr(NB, "reason", "") == "turn" and getattr(NB, "turn_type", None) in TURN_CODES

  def _same_blinker(self, side: str, driver_cs, NB) -> tuple[bool, bool]:
    """(on, by the driver's stalk) of that side's turn signal for Lane Turn."""
    lever = bool(driver_cs.leftBlinker if side == LEFT else driver_cs.rightBlinker)
    return lever or self._auto_turn_lamp(side, NB), lever

  @staticmethod
  def _direction(side: str):
    return log.LaneChangeDirection.left if side == LEFT else log.LaneChangeDirection.right

  @staticmethod
  def _lat(sm, CS, NB) -> bool:
    if bool(sm["carControl"].latActive):
      return True
    return bool(NB._stopped_steering(sm, CS, float(CS.vEgo)))  # the automatic turn signal's judgement standing (called, not copied)

  def _nav_turn(self, sm, side: str, now_ns: int) -> bool:
    try:
      navigation, nav_ns = sm["kovaNavigation"], sm.logMonoTime["kovaNavigation"]
    except (KeyError, AttributeError):
      return False
    if not navigation_live(navigation, nav_ns, now_ns):
      return False
    guidance = guidance_from_navigation(navigation)
    return (guidance is not None and guidance.turn_type in TURN_CODES and guidance.side == side and
            0.0 < guidance.distance_m <= NAV_TURN_DISTANCE_M)

  def _end_reason(self, sm, CS, driver_cs, NB, ALC, DH, cruise: str) -> str:
    side = self.side
    if not self.setting:
      return "setting_off"
    if self.repulse is None:
      return "unsupported"
    if cruise not in CRUISE_ON_KINDS:
      return CRUISE_REASONS.get(cruise, "cruise_off")
    if str(CS.gearShifter) != "drive":
      return "gear"
    if not self._lat(sm, CS, NB):
      return "lat_off"
    if DH.lane_change_state != log.LaneChangeState.off:
      return "lane_change"
    left, right = bool(CS.leftBlinker), bool(CS.rightBlinker)
    if left and right:
      return "hazard"
    if right if side == LEFT else left:
      return "opposite_blinker"
    if not self._same_blinker(side, driver_cs, NB)[0]:
      return "blinker_off"
    if ALC.opposite_steer(self._direction(side)):
      return "opposite_steer"
    if CS.leftBlindspot if side == LEFT else CS.rightBlindspot:
      return "bsm"
    if CS.vEgo > OFF_ABOVE_KPH / 3.6:
      return "speed"
    return ""

  def _start(self, sm, CS, driver_cs, NB, ALC, DH, cruise: str, now_ns: int) -> tuple[str, str] | None:
    """(side, reason) when every condition to turn on holds, None otherwise."""
    if not self.setting or self.repulse is None or cruise not in CRUISE_ON_KINDS or str(CS.gearShifter) != "drive":
      return None
    if not CS.vEgo < ON_BELOW_KPH / 3.6 or DH.lane_change_state != log.LaneChangeState.off or not self._lat(sm, CS, NB):
      return None
    left, right = bool(CS.leftBlinker), bool(CS.rightBlinker)
    if left and right:
      return None
    for side in (LEFT, RIGHT):
      on, lever = self._same_blinker(side, driver_cs, NB)
      if not on or (right if side == LEFT else left) or (CS.leftBlindspot if side == LEFT else CS.rightBlindspot):
        continue
      if ALC.opposite_steer(self._direction(side)) or not self._nav_turn(sm, side, now_ns):
        continue
      return side, "on_lever" if lever else "on_auto_blinker"
    return None

  def _step(self, sm, DH, NB, ALC, driver_cs, now_ns: int) -> None:
    CS = sm["carState"]
    cruise = self._cruise(sm, now_ns)
    if self.side is not None:
      why = self._end_reason(sm, CS, driver_cs, NB, ALC, DH, cruise)
      if why:
        self._end(why)
        return
      if cruise == CRUISE_BRAKE_WAIT and self.cruise_prev != CRUISE_BRAKE_WAIT:
        self.reason = "brake_wait"
      elif cruise == CRUISE_ON and self.cruise_prev == CRUISE_BRAKE_WAIT:
        self.reason = "brake_wait_resumed"
      self.cruise_prev = cruise
      self.frames += 1
      self.send_turn = self.frames % self.repulse != 0
      return
    if self.ended:
      return  # no start in the frame it ended
    if self.lock_side is not None:
      if self._same_blinker(self.lock_side, driver_cs, NB)[0]:
        return
      self.lock_side, self.reason = None, "unlocked"
    start = self._start(sm, CS, driver_cs, NB, ALC, DH, cruise, now_ns)
    if start is not None:
      self.side, self.reason = start
      self.frames, self.send_turn, self.cruise_prev = 1, True, cruise
      self.lock_side = None

  def _end(self, why: str) -> None:
    side = self.side
    self.side, self.send_turn, self.frames, self.cruise_prev = None, False, 0, None
    self.clear_pending = self.ended = True
    self.reason = why
    if why in LOCKING:
      self.lock_side = side

  def _fail(self) -> None:
    if not self.failed:
      self.failed = True
      cloudlog.exception("kova_laneturn: failed, ended (cleared)")
    if self.side is not None:
      self._end("error")
    self.setting = False

  def _publish(self, kova_meta) -> None:
    if kova_meta is not None:
      state = "clearing" if self.ended else "active" if self.side is not None else "locked" if self.lock_side is not None else "off"
      try:
        kova_meta.laneTurnDirection = "left" if self.side == LEFT else "right" if self.side == RIGHT else "none"
        kova_meta.laneTurnState = state
        kova_meta.laneTurnReason = self.reason
        kova_meta.laneTurnProb = self.prob if math.isfinite(self.prob) else 0.0
      except Exception:
        self._fail()
    self.ended = False
