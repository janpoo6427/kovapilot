"""KOVA kova_egpuretry_1219: the big (eGPU) model tried again while the eGPU is not ready yet (small_first.RETRY, egpu_retry).

janpoo 12/19 11:18:02 (글 1583669710535397440) 'carrot 처럼 준비될 때까지 기다렸다가 다시 시도하는 것을 조사하고 kovapilot 에 반영해줘'.
The car's two failures of that morning (comma-f46cb144, swaglog 0000093075 09:46:07 and 0000093100 10:46:51) as the kinds; then the
tries with a clock of the test's own (no real wait for the delays): waits, limits by kind, the window, the eGPU gone (ignition off),
modeld leaving the big model while waiting, off; the watcher's longer wait while a try is pending; the record's loadDetail; real child
processes that fail like the car twice and then load.
KOVA: 12/19 차의 두 실패 종류 · 시험 시계로(진짜로 안 기다림) 기다림·종류별 횟수·3분·eGPU 사라짐(시동 끔)·기다리는 중 놓음·끔 ·
지켜보는 실이 더 기다림 · 기록 loadDetail · 진짜 자식이 차처럼 두 번 실패한 뒤 불러옴.
"""
import ast
import json
import logging
import os
import threading
import time
from pathlib import Path

import pytest

from openpilot.kovapilot.models import big_model_proc as bmp
from openpilot.kovapilot.models import egpu_retry as er
from openpilot.kovapilot.models import small_first as sf
from openpilot.kovapilot.vehicle import model_provenance as mp

FLAKY = "openpilot.kovapilot.tests.egpu_retry_fakes_1219:FlakyBig"
W, H = 1344, 760


def _link_error():
  try:
    raise RuntimeError("PCIe link not up (LTSSM=0x00), custom firmware not ready")
  except RuntimeError as e:
    try:
      raise RuntimeError("no target for AMD: set its arch in DEV, or open it") from e
    except RuntimeError as outer:
      return outer


def _usb_memory_error():
  try:
    raise RuntimeError("bulk IN short read: 0/8 bytes")
  except RuntimeError as e:
    try:
      raise MemoryError("Allocation of 728.47 MB failed on AMD. Used: 16.00 MB") from e
    except MemoryError as outer:
      return outer


def _group_error():
  return ExceptionGroup("no AMD interface", [OSError("kfd: no such file"), RuntimeError("PCIe link not up (LTSSM=0x00)")])


# ---- the kinds ------------------------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("make, want", [
  (_link_error, er.NOT_READY),  # 12/19 10:46:51
  (_usb_memory_error, er.USB),  # 12/19 09:46:07
  (_group_error, er.NOT_READY),  # tinygrad's interfaces tried together
  (lambda: MemoryError("Allocation of 728.47 MB failed on AMD. Used: 16.00 MB"), er.MEMORY),
  (lambda: RuntimeError("bulk OUT 0x02 failed: Input/Output Error"), er.USB),  # carrot's
  (lambda: RuntimeError("libusb_open: No such device (it may have been disconnected)"), er.USB),
  (lambda: RuntimeError("no target for AMD: set its arch in DEV, or open it"), None),  # alone: nothing under it
  (lambda: FileNotFoundError("big_driving_tinygrad.pkl"), None),
  (lambda: AttributeError("Can't get attribute 'CustomFunction'"), None),  # another tinygrad's pkl
  (lambda: TimeoutError("the big model process did not answer LOADED 0 in 60.000 s"), None),
])
def test_kinds_of_the_cars_errors(make, want):
  assert er.kind(make()) == want


def test_kind_of_the_cars_traceback_texts():
  # the last lines of the child's tb as the car logged them (swaglog 0000093075 / 0000093100)
  cause = "\n\nThe above exception was the direct cause of the following exception:\n\n"
  link = "RuntimeError: PCIe link not up (LTSSM=0x00), custom firmware not ready" + cause + \
    "RuntimeError: no target for AMD: set its arch in DEV, or open it\n"
  usb = "RuntimeError: bulk IN short read: 0/8 bytes" + cause + "MemoryError: Allocation of 728.47 MB failed on AMD. Used: 16.00 MB\n"
  assert er.kind_of_text(link) == er.NOT_READY
  assert er.kind_of_text(usb) == er.USB
  assert er.kind_of_text("MemoryError: Allocation of 728.47 MB failed on AMD. Used: 16.00 MB") == er.MEMORY
  assert er.kind_of_text("RuntimeError: no target for AMD: set its arch in DEV, or open it") is None


@pytest.mark.parametrize("bad", [None, "", 5, object()])
def test_kinds_never_raise(bad):
  assert er.kind(bad) is None
  assert er.kind_of_text(bad) is None


def test_a_cycle_of_causes_ends():
  a, b = RuntimeError("a"), RuntimeError("PCIe link not up")
  a.__cause__, b.__cause__ = b, a
  assert er.kind(a) == er.NOT_READY


# ---- the tries, on the test's clock ---------------------------------------------------------------------------------------------
class Clock:
  def __init__(self):
    self.t = 1000.
    self.slept: list[float] = []
    self.on_sleep = None

  def __call__(self) -> float:
    return self.t


class FakeProc:
  def __init__(self, maker, outcome):
    self.maker, self.outcome = maker, outcome
    self.proc = object()
    self.exited = threading.Event()
    self.stopped = None

  def start(self):
    self.maker.started += 1

  def wait_loaded(self, timeout):
    self.maker.clock.t += self.maker.load_s
    if self.outcome == "ok":
      return "proxy"
    self.exited.set()  # wait_loaded stopped it
    kind, why = self.outcome
    err = RuntimeError(f"the big model process failed to load: {why}")
    err.kova_retry, err.kova_why = kind, why
    raise err

  def stop(self, reason):
    self.stopped = reason
    self.exited.set()


class FakeBmp:
  """big_model_proc as SmallFirst uses it: BigProcess(spec, w, h) with outcomes in order ('ok' or (kind, why))."""
  STOP_WAIT_S = bmp.STOP_WAIT_S

  def __init__(self, clock, outcomes, load_s=0.):
    self.clock, self.outcomes, self.load_s = clock, list(outcomes), load_s
    self.started = 0
    self.procs: list[FakeProc] = []

  def BigProcess(self, spec, w, h):
    p = FakeProc(self, self.outcomes.pop(0) if self.outcomes else "ok")
    self.procs.append(p)
    return p


class Models:
  big_failure = "load_failed"

  def __init__(self):
    self.calls = []

  def big_end(self, model, timed_out, path):
    self.calls.append(("big_end", model, timed_out))

  def big_detail(self, detail):
    self.calls.append(("big_detail", dict(detail)))


LINK = (er.NOT_READY, "RuntimeError: no target for AMD: set its arch in DEV, or open it")
USBE = (er.USB, "MemoryError: Allocation of 728.47 MB failed on AMD. Used: 16.00 MB")
MEM = (er.MEMORY, "MemoryError: Allocation of 728.47 MB failed on AMD. Used: 16.00 MB")
OTHER = (None, "RuntimeError: the model file is broken")


def _small_first(clock, present=lambda: True, models=None):
  lines = []
  s = sf.SmallFirst(True, models=models, clock=clock, retry_line=lambda phase, f: lines.append((phase, dict(f))), present=present,
                    sleep=None)

  def sleep(seconds):
    clock.slept.append(seconds)
    clock.t += seconds
    if clock.on_sleep is not None:
      clock.on_sleep(s)
    return s._cancel.is_set()
  s._sleep = sleep
  return s, lines


def _run(s, fake):
  return s._big_in_child(fake, "x:Y", W, H)


def test_link_not_ready_twice_then_it_loads():
  clock = Clock()
  fake = FakeBmp(clock, [LINK, LINK, "ok"], load_s=5.)
  s, lines = _small_first(clock)
  t0 = time.monotonic()
  assert _run(s, fake) == "proxy"
  assert time.monotonic() - t0 < 1.  # no real wait
  assert fake.started == 3 and clock.slept == [5., 10.]
  assert [p for p, _ in lines] == ["retry_wait", "retry_wait", "retry_loaded"]
  assert lines[0][1]["kind"] == er.NOT_READY and lines[0][1]["delay_s"] == 5. and "no target for AMD" in lines[0][1]["why"]
  assert lines[2][1]["try"] == 3 and lines[2][1]["after_first_s"] == 5. * 3 + 5. + 10.
  assert s.retry == {"tries": 3, "kind": er.NOT_READY, "loaded": True}
  assert s._extend_until is None


def test_link_never_ready_stops_after_five_more_tries():
  clock = Clock()
  fake = FakeBmp(clock, [LINK] * 10)
  s, lines = _small_first(clock)
  with pytest.raises(RuntimeError, match="no target for AMD"):
    _run(s, fake)
  assert fake.started == 6 and clock.slept == list(er.RETRY_DELAYS_S) and sum(clock.slept) == 110.
  assert lines[-1] == ("retry_stopped", {"try": 6, "kind": er.NOT_READY, "why": LINK[1], "stop": "tries", "t_s": 110.})
  assert s.retry["stop"] == "tries" and s.retry["tries"] == 6


@pytest.mark.parametrize("outcome, tries, slept", [(USBE, 4, [5., 10., 20.]), (MEM, 2, [5.]), (OTHER, 1, [])])
def test_each_kind_its_own_number_of_tries(outcome, tries, slept):
  clock = Clock()
  fake = FakeBmp(clock, [outcome] * 10)
  s, _lines = _small_first(clock)
  with pytest.raises(RuntimeError):
    _run(s, fake)
  assert fake.started == tries and clock.slept == slept
  assert s.retry["stop"] == ("not_retryable" if outcome is OTHER else "tries")


def test_a_memory_error_then_the_link_counts_each_kind_apart():
  clock = Clock()
  fake = FakeBmp(clock, [MEM, LINK, LINK, MEM, "ok"])
  s, _ = _small_first(clock)
  with pytest.raises(RuntimeError, match=r"728\.47"):
    _run(s, fake)  # the second MemoryError: its one more try was used
  assert fake.started == 4 and clock.slept == [5., 10., 20.]


def test_no_new_try_after_the_window():
  clock = Clock()
  fake = FakeBmp(clock, [LINK] * 10, load_s=50.)  # each child 50 s before it fails
  s, lines = _small_first(clock)
  with pytest.raises(RuntimeError):
    _run(s, fake)
  # 50 + 5 + 50 + 10 + 50 = 165 s, then 20 s more would start the 4th past 180 s
  assert fake.started == 3 and clock.slept == [5., 10.] and lines[-1][1]["stop"] == "window"


def test_the_egpu_gone_while_waiting_stops_the_tries():
  """The ignition off cuts the eGPU's power: its USB is gone - no new child (egpu_absent in the record's failure)."""
  clock = Clock()
  fake = FakeBmp(clock, [LINK, "ok"])
  models = Models()
  s, lines = _small_first(clock, present=lambda: False, models=models)
  with pytest.raises(RuntimeError):
    _run(s, fake)
  assert fake.started == 1 and clock.slept[0] == 5. and abs(sum(clock.slept[1:]) - er.RETRY_PRESENT_WAIT_S) < 1e-6
  assert lines[-1][1]["stop"] == "egpu_absent" and models.big_failure == "egpu_absent"


def test_the_egpu_back_within_its_wait_goes_on():
  clock = Clock()
  fake = FakeBmp(clock, [LINK, "ok"])
  seen = iter([False, False, True])
  s, _ = _small_first(clock, present=lambda: next(seen))
  assert _run(s, fake) == "proxy" and fake.started == 2 and clock.slept == [5., er.RETRY_POLL_S, er.RETRY_POLL_S]


def test_modeld_leaves_the_big_model_while_waiting_no_new_child():
  """modeld's watcher gives up (_stop_big) during the wait: the wait ends, no new child (modeld itself ends at the ignition off)."""
  clock = Clock()
  fake = FakeBmp(clock, [LINK, "ok"])
  s, lines = _small_first(clock)
  clock.on_sleep = lambda me: me._stop_big("load_timeout")
  with pytest.raises(RuntimeError):
    _run(s, fake)
  assert fake.started == 1 and lines[-1][1]["stop"] == "cancelled"


def test_left_while_a_child_loads_it_is_not_kept(monkeypatch):
  clock = Clock()
  fake = FakeBmp(clock, ["ok"])
  s, _ = _small_first(clock)
  orig = FakeProc.wait_loaded

  def loaded_then_left(self, timeout):
    s._cancel.set()  # modeld's watcher gave up while this child loaded
    return orig(self, timeout)
  monkeypatch.setattr(FakeProc, "wait_loaded", loaded_then_left)
  with pytest.raises(RuntimeError, match="left"):
    _run(s, fake)
  assert fake.started == 1 and fake.procs[0].stopped == "cancelled"


def test_off_one_try_as_before(monkeypatch):
  monkeypatch.setattr(er, "RETRY", False)
  clock = Clock()
  fake = FakeBmp(clock, [LINK, "ok"])
  s, lines = _small_first(clock)
  with pytest.raises(RuntimeError):
    _run(s, fake)
  assert fake.started == 1 and clock.slept == [] and lines[-1][1]["stop"] == "off"


def test_the_first_try_loading_leaves_no_trace():
  clock = Clock()
  fake = FakeBmp(clock, ["ok"])
  s, lines = _small_first(clock)
  assert _run(s, fake) == "proxy" and lines == [] and s.retry is None and clock.slept == []


# ---- the watcher -----------------------------------------------------------------------------------------------------------------
def test_the_watcher_waits_longer_only_while_a_try_is_pending():
  s = sf.SmallFirst(True, log_line=lambda p, f: None, timeout=0.05)
  release = threading.Event()

  def loader_body():
    s._extend_until = time.monotonic() + 5.
    release.wait(5.)
    s._extend_until = None
  loader = threading.Thread(target=loader_body, daemon=True)
  loader.start()
  threading.Timer(0.3, release.set).start()
  t0 = time.monotonic()
  s._join_loader(loader)
  assert not loader.is_alive() and 0.25 < time.monotonic() - t0 < 3.
  # nothing pending: the stock join
  stuck = threading.Event()
  loader2 = threading.Thread(target=stuck.wait, args=(5.,), daemon=True)
  loader2.start()
  t0 = time.monotonic()
  s._join_loader(loader2)
  assert loader2.is_alive() and time.monotonic() - t0 < 1.
  stuck.set()


def test_the_watcher_records_how_the_tries_went():
  models = Models()
  s = sf.SmallFirst(True, models=models, log_line=lambda p, f: lines.append((p, f)))
  lines = []
  s.retry = {"tries": 6, "kind": er.NOT_READY, "why": LINK[1], "stop": "tries"}
  loader = threading.Thread(target=lambda: None)
  loader.start()
  s._watch(loader, lambda: None, "big.pkl")
  assert s.result[0] is None and s.result[2] == "load_failed"
  assert ("big_end", None, False) in models.calls and ("big_detail", s.retry) in models.calls
  s._loaded()
  failed = [f for p, f in lines if p == "big_failed"][0]
  assert failed["reason"] == "load_failed" and failed["retry"]["tries"] == 6 and failed["retry"]["stop"] == "tries"


# ---- the record ------------------------------------------------------------------------------------------------------------------
class Params:
  def __init__(self):
    self.values = {}

  def put(self, key, value):
    self.values[key] = value


def test_the_record_says_why_the_big_model_is_not_there():
  params = Params()
  prov = mp.ModelProvenance(params, pid=1, start_time=lambda pid: 7, hash_in_thread=False)
  prov.begin_load(mp.BIG, "big_driving_tinygrad.pkl")
  prov.failed(mp.BIG, "load_failed")
  prov.big_detail({"tries": 6, "kind": er.NOT_READY, "why": LINK[1], "stop": "tries", "junk": {"no": 1}})
  big = params.values[mp.PARAM]["big"]
  assert big["state"] == "failed" and big["failure"] == "load_failed"
  assert big["loadDetail"] == {"tries": 6, "kind": er.NOT_READY, "why": LINK[1], "stop": "tries"}
  prov.begin_load(mp.BIG, "big_driving_tinygrad.pkl")  # the next load's own
  assert "loadDetail" not in params.values[mp.PARAM]["big"]


def test_the_model_choice_passes_it_on():
  from openpilot.kovapilot.addon import modeld as kova
  got = []
  choice = kova.ModelChoice.__new__(kova.ModelChoice)
  choice.provenance = type("P", (), {"big_detail": lambda self, d: got.append(d)})()
  choice.big_detail({"tries": 2, "kind": er.USB, "loaded": True})
  assert got == [{"tries": 2, "kind": er.USB, "loaded": True}]


# ---- real child processes --------------------------------------------------------------------------------------------------------
@pytest.fixture
def flaky(tmp_path, monkeypatch):
  monkeypatch.setattr(bmp, "PIDFILE", str(tmp_path / "child.json"))
  monkeypatch.setenv("KOVA_FLAKY_COUNT", str(tmp_path / "count"))
  return tmp_path / "count"


def _real(clock_lines):
  s = sf.SmallFirst(True, retry_line=lambda p, f: clock_lines.append((p, dict(f))), present=lambda: True, timeout=30.)
  slept = []
  s._sleep = lambda seconds: slept.append(seconds) or s._cancel.is_set()  # the delays not waited for
  return s, slept


def test_real_children_fail_like_the_car_twice_then_load(flaky, monkeypatch):
  from openpilot.kovapilot.tests.egpu_retry_fakes_1219 import FlakyBig
  monkeypatch.setenv("KOVA_FLAKY_FAILS", "2")
  monkeypatch.setenv("KOVA_FLAKY_KIND", "link")
  lines = []
  s, slept = _real(lines)
  proxy = s.big_model(FlakyBig, W, H)
  try:
    assert hasattr(proxy, "kova_child") and flaky.read_text() == "3"
    assert slept == [5., 10.] and [p for p, _ in lines] == ["retry_wait", "retry_wait", "retry_loaded"]
    assert lines[0][1]["kind"] == er.NOT_READY  # judged in the child, from the cause under 'no target for AMD'
    assert s.retry == {"tries": 3, "kind": er.NOT_READY, "loaded": True}
  finally:
    s._stop_big("test")
    assert s.proc.exited.wait(5)


@pytest.mark.parametrize("kind, want, tries", [("usb", er.USB, 4), ("memory", er.MEMORY, 2), ("other", None, 1)])
def test_real_children_that_never_load(flaky, monkeypatch, kind, want, tries):
  from openpilot.kovapilot.tests.egpu_retry_fakes_1219 import FlakyBig
  monkeypatch.setenv("KOVA_FLAKY_FAILS", "99")
  monkeypatch.setenv("KOVA_FLAKY_KIND", kind)
  lines = []
  s, _slept = _real(lines)
  with pytest.raises(RuntimeError, match="failed to load"):
    s.big_model(FlakyBig, W, H)
  assert flaky.read_text() == str(tries) and s.retry["kind"] == want and s.retry["tries"] == tries
  assert s.retry["stop"] == ("not_retryable" if want is None else "tries")
  assert s.proc.exited.wait(5) and not os.path.exists(bmp.PIDFILE)


# ---- the lines through the real cloudlog (as test_kova_log_lines_1218: no line writer swapped out) ------------------------------
class _Catch(logging.Handler):
  def __init__(self):
    super().__init__(logging.DEBUG)
    self.records = []

  def emit(self, record):
    self.records.append(record)

  def lines(self, event):
    return [dict(r.msg) for r in list(self.records) if isinstance(r.msg, dict) and r.msg.get("event") == event]


def _phases_in_source() -> set[str]:
  """The phases egpu_retry writes: the second argument of each _line(owner, "<phase>", ...) in its source."""
  tree = ast.parse(Path(er.__file__).read_text(encoding="utf-8"))
  return {n.args[1].value for n in ast.walk(tree) if isinstance(n, ast.Call) and isinstance(n.func, ast.Name) and n.func.id == "_line"
          and len(n.args) > 1 and isinstance(n.args[1], ast.Constant)}


def test_every_retry_line_through_the_real_cloudlog():
  from openpilot.common.logging_extra import SwagLogFileFormatter
  from openpilot.common.swaglog import cloudlog
  catch = _Catch()
  cloudlog.addHandler(catch)
  try:
    clock = Clock()
    s, _ = _small_first(clock)
    s.retry_line = None  # the default writer
    assert _run(s, FakeBmp(clock, [LINK, "ok"])) == "proxy"
    s2, _ = _small_first(clock)
    s2.retry_line = None
    with pytest.raises(RuntimeError):
      _run(s2, FakeBmp(clock, [OTHER]))
  finally:
    cloudlog.removeHandler(catch)
  lines = catch.lines(er.EVENT)
  assert {ln["phase"] for ln in lines} == _phases_in_source() == {"retry_wait", "retry_loaded", "retry_stopped"}
  fmt = SwagLogFileFormatter(cloudlog)
  for r in [r for r in catch.records if isinstance(r.msg, dict) and r.msg.get("event") == er.EVENT]:
    assert r.levelno == logging.ERROR and r.msg["error"] is True and "log_failed" not in r.msg, r.msg
    assert json.loads(fmt.format(r))["msg"]["event$s"] == er.EVENT
