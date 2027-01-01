"""kova_panda_prereset (janpoo 12/30 21:21:50 '스스로 판단하고 적용', plan 1587814009782931487, kova_bootwake_1230).

pandad.py reads the panda health before it resets the panda (the heartbeat lost check). Every start now logs that
health as one event, kova_panda_prereset, with the fields in KOVA_PRERESET_FIELDS; a failure in it never changes the
flow. pandad.py is loaded from its file against stand-ins for the panda package, the log, Params and HARDWARE, and the
loop stops at its first event (pandad.flash_and_connect), before any panda reset."""
import hashlib
import importlib.util
import sys
import types
from pathlib import Path
from types import SimpleNamespace

import pytest

PANDAD = Path(__file__).resolve().parents[2] / "selfdrive" / "pandad" / "pandad.py"
TAG = "KOVA kova_bootwake_1230"
STOCK_SHA256 = "b4a845934d813aaf40ac9b59c7bd1d954635e70b342ab9dc1923129abba641be"  # pandad.py at eb3a08ba1
FIELDS = ("uptime", "power_save_enabled", "safety_mode", "ignition_line", "ignition_can", "heartbeat_lost",
          "som_reset_triggered", "fault_status", "faults")
# Panda.health() of the panda firmware in use (kovapilot-panda python/__init__.py): a panda awake 9 hours, device off
HEALTH = {
  "uptime": 32400, "voltage": 12250, "current": 0, "safety_tx_blocked": 0, "safety_rx_invalid": 0, "tx_buffer_overflow": 0,
  "rx_buffer_overflow": 0, "faults": 0, "ignition_line": False, "ignition_can": False, "controls_allowed": False,
  "car_harness_status": 1, "safety_mode": 0, "safety_param": 0, "fault_status": 0, "power_save_enabled": True,
  "heartbeat_lost": False, "alternative_experience": 0, "interrupt_load": 0.01, "fan_power": 0,
  "safety_rx_checks_invalid": False, "spi_error_count": 0, "sbu1_voltage_mV": 1800, "sbu2_voltage_mV": 1800,
  "som_reset_triggered": False, "nmi_reset": False, "hardfault_reset": False, "heartbeat_disabled": False,
  "sound_output_level": 0, "temperature": 25.0,
}


class Stop(BaseException):
  """ends pandad.main() at its loop (pandad.flash_and_connect), before any panda reset"""


class FakeLog:
  def __init__(self, fail=False):
    self.events, self.fail = [], fail

  def event(self, name, **kw):
    if self.fail and name == "kova_panda_prereset":
      raise RuntimeError("log failed")
    self.events.append((name, kw))
    if name == "pandad.flash_and_connect":
      raise Stop

  def exception(self, msg, *args, **kw):
    self.events.append(("exception", {"msg": msg}))

  def info(self, *args, **kw):
    pass

  def warning(self, *args, **kw):
    pass


def load_pandad(monkeypatch, healths, calls):
  class FakePanda:
    def __init__(self, serial=None, cli=True):
      self.serial = serial

    @staticmethod
    def list():
      return list(healths)

    def __enter__(self):
      return self

    def __exit__(self, *args):
      return False

    def health(self):
      calls.append(("health", self.serial))
      return dict(healths[self.serial])

    def is_internal(self):
      return True

  panda = types.ModuleType("panda")
  panda.Panda, panda.PandaDFU = FakePanda, object
  monkeypatch.setitem(sys.modules, "panda", panda)
  spec = importlib.util.spec_from_file_location("kova_pandad_under_test", PANDAD)
  mod = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(mod)
  return mod


def run_main(monkeypatch, healths, fail=False):
  calls, puts = [], []
  mod = load_pandad(monkeypatch, healths, calls)
  log = FakeLog(fail)
  monkeypatch.setattr(mod, "cloudlog", log)
  monkeypatch.setattr(mod, "Params", lambda: SimpleNamespace(put_bool=lambda k, v, block=False: puts.append((k, v, block))))
  monkeypatch.setattr(mod, "HARDWARE", SimpleNamespace(reset_internal_panda=lambda: calls.append(("reset",))))
  monkeypatch.setattr(mod, "signal", SimpleNamespace(signal=lambda *args: None, SIGINT=2))
  with pytest.raises(Stop):
    mod.main()
  return log.events, puts, calls


def strip(text):
  # take out every block from a '# KOVA kova_bootwake_1230' line to its '# KOVA kova_bootwake_1230 end' line
  out, skip = [], False
  for line in text.splitlines(keepends=True):
    if line.strip().startswith(f"# {TAG}") and line.strip() != f"# {TAG} end":
      skip = True
    if not skip:
      out.append(line)
    if line.strip() == f"# {TAG} end":
      skip = False
  return "".join(out)


def test_only_the_kova_blocks_changed(monkeypatch):
  text = PANDAD.read_text()
  assert text.count(f"# {TAG} end") == 2
  assert hashlib.sha256(strip(text).encode()).hexdigest() == STOCK_SHA256
  assert load_pandad(monkeypatch, {}, []).KOVA_PRERESET_FIELDS == FIELDS
  assert set(FIELDS) <= set(HEALTH)


def test_the_event_has_the_health_fields(monkeypatch):
  events, puts, calls = run_main(monkeypatch, {"p1": HEALTH})
  assert events == [("kova_panda_prereset", {k: HEALTH[k] for k in FIELDS}), ("pandad.flash_and_connect", {"count": 0})]
  assert puts == []
  assert calls == [("health", "p1")]  # read once, no panda reset before the event


def test_the_heartbeat_lost_flow_is_the_same(monkeypatch):
  health = dict(HEALTH, heartbeat_lost=True, safety_mode=0, uptime=4)
  events, puts, _calls = run_main(monkeypatch, {"p1": health})
  assert [name for name, _ in events] == ["kova_panda_prereset", "heartbeat lost", "pandad.flash_and_connect"]
  assert events[0][1]["heartbeat_lost"] is True
  assert events[1][1] == {"deviceState": health}
  assert puts == [("PandaHeartbeatLost", True, True)]


def test_a_field_the_panda_does_not_send_is_left_out(monkeypatch):
  health = {k: v for k, v in HEALTH.items() if k not in ("som_reset_triggered", "fault_status")}
  events, _puts, _calls = run_main(monkeypatch, {"p1": health})
  assert events[0] == ("kova_panda_prereset", {k: health[k] for k in FIELDS if k in health})
  assert len(events[0][1]) == len(FIELDS) - 2


def test_a_log_failure_changes_nothing(monkeypatch):
  health = dict(HEALTH, heartbeat_lost=True)
  ok_events, ok_puts, ok_calls = run_main(monkeypatch, {"p1": health})
  events, puts, calls = run_main(monkeypatch, {"p1": health}, fail=True)
  assert events == ok_events[1:]  # all but the event itself, no exception logged
  assert (puts, calls) == (ok_puts, ok_calls)


def test_every_panda_once_before_the_loop(monkeypatch):
  events, _puts, calls = run_main(monkeypatch, {"p1": HEALTH, "p2": dict(HEALTH, uptime=12)})
  assert [name for name, _ in events] == ["kova_panda_prereset", "kova_panda_prereset", "pandad.flash_and_connect"]
  assert [kw["uptime"] for _, kw in events[:2]] == [32400, 12]
  assert calls == [("health", "p1"), ("health", "p2")]
