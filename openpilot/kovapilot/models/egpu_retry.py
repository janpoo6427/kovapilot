"""KOVA kova_egpuretry_1219: is a failed big (eGPU) model load worth another try in this start - the kind of its error.

janpoo 12/19 11:18:02 (글 1583669710535397440) 'carrot 처럼 준비될 때까지 기다렸다가 다시 시도하는 것을 조사하고 kovapilot 에 반영해줘'.
The car that day (comma-f46cb144, 1b5ebab24, small model first on): 09:46:07 'MemoryError: Allocation of 728.47 MB failed on AMD.
Used: 16.00 MB' caused by 'RuntimeError: bulk IN short read: 0/8 bytes' (the USB link), and 10:46:51 'RuntimeError: no target for AMD'
caused by 'RuntimeError: PCIe link not up (LTSSM=0x00), custom firmware not ready'; both times the comma model drove the whole way.
carrot (ajouatom/openpilot carrot-wip 3f8d2fefa, the reference only - none of its code is here): selfdrive/modeld/helpers.py
USBGPU_TRANSIENT_INIT_TEXT / usbgpu_pcie_not_ready (the text anywhere in the exception, its causes and an ExceptionGroup's children)
and precompiled_model.py gpu_transport_failure (libusb / bulk transfer errors) are 'not ready yet', anything else is a real failure.

kind(exc) / kind_of_text(text) give one of
- NOT_READY: the PCIe link or the eGPU's firmware is not up yet (the state between USB enumeration and link-up);
- USB: a USB transfer to the eGPU failed (a short read, I/O error, timeout, no such device) - also when tinygrad reports it as a
  MemoryError or 'no target' on top;
- MEMORY: a MemoryError with neither of those under it - it may be a real lack of memory: only RETRY_MAX[MEMORY] more tries;
- None: anything else (a broken file, a wrong model, a tinygrad mismatch): no other try, as before.
Never raises. KOVA: 큰 모델 불러오기 실패가 '아직 준비 안 됨'인지 — 링크 안 섬(NOT_READY)·USB 전송 실패(USB)·메모리(MEMORY)·그 밖(None, 다시 안 함).

load_in_child(owner, bmp, spec, cam_w, cam_h): the tries themselves, for small_first.SmallFirst.big_model with the big model in its child
process (small_first.BIG_PROCESS): a load that failed with one of these kinds is tried again by a new child after RETRY_DELAYS_S[n - 1]
before the (n + 1)-th - the small model drives meanwhile, as while any big model loads; the hand-over rule (B) as it is. At most
RETRY_MAX more tries of each kind, no new try later than RETRY_WINDOW_S after the first child started, the eGPU's USB there before
each (RETRY_PRESENT_WAIT_S, else egpu_absent: the ignition cut its power), never two children at a time; modeld leaving the big model
(SmallFirst._stop_big) ends a wait and starts no new child. Any other error, a 60 s load, a slow pre-run: no other try, as before.
Its lines: cloudlog 'kova_egpuretry' (retry_wait, retry_stopped, retry_loaded) through log_lines.write (never raising).
KOVA: 링크·USB·메모리 실패면 5·10·20·30·45초 기다렸다 새 자식으로 다시(링크 5번·USB 3번·메모리 1번, 첫 시도에서 180초 안, eGPU USB 가 있어야),
그동안 작은 모델이 달리고 넘김 규칙은 그대로. 그 밖 오류·60초 넘음·가짜 입력 느림 = 지금처럼 다시 안 함.
"""
from __future__ import annotations

import re
import time

NOT_READY, USB, MEMORY = "not_ready", "usb", "memory"
KINDS = (NOT_READY, USB, MEMORY)

# ---- the tries (janpoo 12/19 11:18:02 'carrot 처럼 준비될 때까지 기다렸다가 다시 시도') - KOVA: 바꿀 때는 여기만 ---------------------
RETRY = True  # False: as e0da795ef (one child)
RETRY_DELAYS_S = (5., 10., 20., 30., 45.)  # the waits before the 2nd .. 6th try (carrot: 2 s at modeld start, 10/30/60 s in its recovery)
RETRY_MAX = {NOT_READY: 5, USB: 3, MEMORY: 1}  # more tries of each kind at most (KOVA: 종류별 더 해 보는 횟수)
RETRY_WINDOW_S = 180.  # no new try starts later than this after the first child started (KOVA: 첫 시도에서 3분 안에만)
RETRY_PRESENT_WAIT_S = 10.  # the eGPU's USB must be there within this before a new try (wait_for_chestnut's 10 s)
RETRY_POLL_S = 0.1  # how often the USB is looked at while waiting for it
RETRY_WHY_CHARS = 200  # the error's text kept in the line and the record
EVENT = "kova_egpuretry"

# carrot's USBGPU_TRANSIENT_INIT_TEXT (lower case) and ours: the custom firmware line of 12/19 10:46
NOT_READY_TEXT = (
  "pcie link not up",
  "custom firmware not ready",
  "pcie power off failed",
  "pcie power on failed",
  "usb bridge reset failed",
  "read(0xb450",
  "f0 out failed: -1",
  "amd:0 does not exist",
)
# carrot's gpu_transport_failure (libusb / bulk transfers) and the short read of 12/19 09:46
_USB_WHERE = r"(?:libusb_(?:control_transfer|bulk_transfer|interrupt_transfer|open|claim_interface)|bulk (?:out|in)(?: 0x[0-9a-f]+)?)"
_USB_WHAT = "|".join(("short read", "no such device", "input/output error", "operation timed out", "pipe error", "resource busy",
                      "system call interrupted"))
USB_RE = re.compile(_USB_WHERE + r"(?: failed)?:? (?:" + _USB_WHAT + ")", re.IGNORECASE)
MEMORY_RE = re.compile(r"(?:^|\W)MemoryError(?:\W|$)")


def kind_of_text(text: str | None) -> str | None:
  """The kind in a text (an exception's message or a whole traceback). KOVA: 글에서 종류."""
  try:
    if not text:
      return None
    low = text.lower()
    if any(marker in low for marker in NOT_READY_TEXT):
      return NOT_READY
    if USB_RE.search(text):
      return USB
    if MEMORY_RE.search(text):
      return MEMORY
  except Exception:
    pass
  return None


def _chain(exc: BaseException) -> list[BaseException]:
  """exc, its causes and contexts and an ExceptionGroup's children, each once."""
  out: list[BaseException] = []
  pending, seen = [exc], set()
  while pending and len(out) < 64:
    cur = pending.pop()
    if not isinstance(cur, BaseException) or id(cur) in seen:
      continue
    seen.add(id(cur))
    out.append(cur)
    pending.extend(c for c in getattr(cur, "exceptions", ()) if isinstance(c, BaseException))
    if cur.__cause__ is not None:
      pending.append(cur.__cause__)
    if cur.__context__ is not None:
      pending.append(cur.__context__)
  return out


def kind(exc: BaseException | None) -> str | None:
  """The kind of a load's exception, looking at all it carries: NOT_READY before USB before MEMORY. KOVA: 예외에서 종류."""
  try:
    if exc is None:
      return None
    chain = _chain(exc)
    found = [kind_of_text(f"{type(e).__name__}: {e}") for e in chain]
    for k in (NOT_READY, USB):
      if k in found:
        return k
    if any(isinstance(e, MemoryError) for e in chain) or MEMORY in found:
      return MEMORY
  except Exception:
    pass
  return None


# ---- the tries ------------------------------------------------------------------------------------------------------------------
def cloudlog_line(phase: str, fields: dict) -> None:
  """A kova_egpuretry line (error: logmessaged keeps it in the qlog too, as kova_smallfirst's); never raises (log_lines)."""
  from openpilot.common.swaglog import cloudlog
  from openpilot.kovapilot.models import log_lines
  log_lines.write(cloudlog, EVENT, phase, fields, error=True)


def _line(owner, phase: str, fields: dict) -> None:
  try:
    (getattr(owner, "retry_line", None) or cloudlog_line)(phase, fields)
  except Exception:
    pass


def load_in_child(owner, bmp, spec: str, cam_w: int, cam_h: int):
  """The child's load for owner (small_first.SmallFirst: clock, t0, timeout, models, _cancel, _sleep, _present; it keeps proc, retry
  and _extend_until up to date here), tried again after a wait while the eGPU is not ready yet; one child at a time, each load at most
  owner.timeout. The proxy back, or the last failure raised when there is no other try (its line: retry_stopped).
  KOVA: 자식으로 불러오기 — 아직 준비 안 된 실패면 기다렸다 새 자식(한 번에 하나), 끝까지 안 되면 마지막 실패를 던짐."""
  clock = owner.clock
  t_first = clock()
  tries, more = 0, dict.fromkeys(RETRY_MAX, 0)
  while True:
    if owner._cancel.is_set():
      raise RuntimeError("the big model was left before its next try")
    tries += 1
    try:
      owner.proc = bmp.BigProcess(spec, cam_w, cam_h)
      owner.proc.start()
      if owner._cancel.is_set():  # modeld left the big model while this child started
        owner.proc.stop("cancelled")
      model = owner.proc.wait_loaded(owner.timeout)
      if owner._cancel.is_set():  # ... or while it loaded (the watcher's limit): not kept
        owner.proc.stop("cancelled")
        raise RuntimeError("the big model was left while it loaded")
    except Exception as e:
      kind_, why = getattr(e, "kova_retry", None), getattr(e, "kova_why", None) or f"{type(e).__name__}: {e}"
      why = str(why)[:RETRY_WHY_CHARS]
      owner.retry = {"tries": tries, "kind": kind_, "why": why}
      stop = _stop_reason(owner, kind_, tries, more, t_first)
      if stop is None:
        delay = RETRY_DELAYS_S[tries - 1]
        owner._extend_until = time.monotonic() + delay + RETRY_PRESENT_WAIT_S + owner.timeout + 5.
        _line(owner, "retry_wait", {"try": tries, "kind": kind_, "why": why, "delay_s": delay, "t_s": round(clock() - owner.t0, 2)})
        stop = _wait(owner, delay)
      if stop is not None:
        owner.retry["stop"] = stop
        owner._extend_until = None
        if stop == "egpu_absent" and owner.models is not None:
          owner.models.big_failure = "egpu_absent"
        _line(owner, "retry_stopped", {"try": tries, "kind": kind_, "why": why, "stop": stop, "t_s": round(clock() - owner.t0, 2)})
        raise e
      more[kind_] += 1
      continue
    owner._extend_until = None
    if tries > 1:
      owner.retry = {"tries": tries, "kind": owner.retry.get("kind") if owner.retry else None, "loaded": True}
      _line(owner, "retry_loaded", {"try": tries, "t_s": round(clock() - owner.t0, 2), "after_first_s": round(clock() - t_first, 2)})
    return model


def _stop_reason(owner, kind_, tries: int, more: dict, t_first: float) -> str | None:
  """Why there is no other try after this failure, None when there is one. KOVA: 다시 안 하는 까닭."""
  if not RETRY:
    return "off"
  if owner._cancel.is_set():
    return "cancelled"
  if kind_ not in RETRY_MAX:
    return "not_retryable"
  if more[kind_] >= RETRY_MAX[kind_] or tries > len(RETRY_DELAYS_S):
    return "tries"
  if owner.clock() - t_first + RETRY_DELAYS_S[tries - 1] > RETRY_WINDOW_S:
    return "window"
  return None


def _wait(owner, delay: float) -> str | None:
  """The wait before a new try (cancellable), the last child gone (its STOP, SIGTERM, SIGKILL), then the eGPU's USB there (at most
  RETRY_PRESENT_WAIT_S). None: go on; else why not. KOVA: 기다림 뒤 앞 자식 끝남·eGPU USB 있어야 새 시도."""
  if owner._sleep(delay):
    return "cancelled"
  proc = owner.proc
  if proc is not None and getattr(proc, "proc", True) is not None:
    from openpilot.kovapilot.models import big_model_proc
    if not proc.exited.wait(3 * big_model_proc.STOP_WAIT_S):
      return "child_alive"
  present = owner._present
  if present is None:
    from openpilot.selfdrive.modeld.helpers import chestnut_present as present
  polls = int(round(RETRY_PRESENT_WAIT_S / RETRY_POLL_S))
  for i in range(polls + 1):
    try:
      there = bool(present())
    except Exception:
      there = False
    if there:
      return None
    if i == polls:
      break
    if owner._sleep(RETRY_POLL_S):
      return "cancelled"
  return "egpu_absent"
