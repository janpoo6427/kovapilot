"""The gateway's own msgq subscriptions made and read in one parked thread that blocks SIGUSR2.

KOVA kova_gwlight2_1222 (janpoo6427 12/22 20:56:01 '게이트웨이는 데이터의 판단에 문제가 되지 않는 선에서 더 줄일 수는 없나?'):
msgq wakes the thread that registered a subscriber on every message sent to it (msgq.cc msgq_msg_send -> thread_signal:
tkill(that thread, SIGUSR2)), so that a blocking poll or receive in that thread returns at once. A subscriber registers in the
thread that makes it, and again in the thread that next reads it after a new publisher of that service started (msgq_init_publisher
drops every reader; on a comma card, modeld and the others start after the gateway at each ignition). The gateway reads its
subscriptions (the telemetry SubMaster, the registration watch's) only with SubMaster.update(0) - a poll with timeout 0 and
non-blocking receives, which read the queue whether a signal came or not - so the signal only interrupted the gateway's event loop
thread: about 560 a second for the telemetry services and 300 for the registration watch (drive 0000084f), all the CPU of a
gateway with no phone (worker: 6.5 ms a second, the event loop running no Python at all in that time).
Here both the making and every update(0) run in one parked thread that blocks SIGUSR2 (the caller waits for it, as it waited for
its own update), so every registration is that thread's: the signal stays pending there (a blocked signal is kept once, the next
ones of its kind are dropped) and wakes nobody. The same calls on the same queues, one at a time - every message read and every
value worked out from them is the same; only the wake-up is gone. The event loop, its worker threads, the processes they start and
every other thread keep their signal mask. A read that waits (update with a timeout above 0) is done by the caller itself, as before
(its signal must reach it).
KOVA: 게이트웨이 구독은 SIGUSR2 를 막은 쉬는 실에서 만들고 그 실에서 update(0) 함(부르는 쪽은 기다림) — 메시지마다 이벤트 고리를 깨우던
신호만 없어지고 읽는 메시지·값은 그대로. 기다려 읽기(시간 > 0)는 부르는 쪽에서 그대로.
"""
import os
import queue
import signal
import threading
from collections.abc import Callable
from typing import Any

WAIT_SECONDS = 10.0  # one job at a time; past this the caller does it itself (as before)


class _Parked:
  def __init__(self) -> None:
    self.pid = os.getpid()
    self.jobs: queue.SimpleQueue = queue.SimpleQueue()
    self.ident: int | None = None
    started = threading.Event()
    threading.Thread(target=self._run, args=(started,), name="kova-gateway-quiet", daemon=True).start()
    started.wait(WAIT_SECONDS)

  def _run(self, started: threading.Event) -> None:
    signal.pthread_sigmask(signal.SIG_BLOCK, {signal.SIGUSR2})
    self.ident = threading.get_ident()
    started.set()
    while True:
      job, box, done = self.jobs.get()
      try:
        box.append((True, job()))
      except BaseException as error:  # handed to the caller as raised
        box.append((False, error))
      done.set()

  def run(self, job: Callable[[], Any]) -> tuple[bool, Any]:
    """(True, what job() returned) - raising what it raised - or (False, None) when it was not done within WAIT_SECONDS."""
    if threading.get_ident() == self.ident:
      return True, job()
    box: list[tuple[bool, Any]] = []
    done = threading.Event()
    self.jobs.put((job, box, done))
    if not done.wait(WAIT_SECONDS):
      return False, None
    ok, value = box[0]
    if not ok:
      raise value
    return True, value


_parked: _Parked | None = None
_parked_lock = threading.Lock()


def _helper() -> _Parked:
  global _parked
  with _parked_lock:
    if _parked is None or _parked.pid != os.getpid():  # a forked child has no thread of its parent's
      _parked = _Parked()
    return _parked


def available() -> bool:
  return hasattr(signal, "pthread_sigmask") and hasattr(signal, "SIGUSR2")


def _quiet_update(parked: _Parked, update: Callable[..., Any]) -> Callable[..., Any]:
  def quiet_update(timeout: int = 100):
    if timeout != 0:
      return update(timeout)  # a read that waits stays with its caller (its signal must reach it)
    done, value = parked.run(lambda: update(0))
    return value if done else update(0)
  return quiet_update


def quiet(make: Callable[..., Any]) -> Callable[..., Any]:
  """make(*args, **kwargs) run in the parked thread, its update(0) too - quiet(SubMaster)(services) is that SubMaster, read as
  any other. Without a way to block the signal in one thread (pthread_sigmask) it is made and read by the caller, as before."""
  def made(*args, **kwargs):
    if not available():
      return make(*args, **kwargs)
    parked = _helper()
    done, value = parked.run(lambda: make(*args, **kwargs))
    if not done:
      return make(*args, **kwargs)
    update = getattr(value, "update", None)
    if callable(update):
      try:
        value.update = _quiet_update(parked, update)
      except (AttributeError, TypeError):
        pass  # an object that takes no attribute: read by its caller, as before
    return value
  return made
