"""KOVA kova_seltosrestart_1225 (janpoo 12/25 11:40:46 글 1585849761783881819 '첫 시동때 체크를 해서 재시동이 필요하면 체크 후에 경고나 오류
메시지 대신에 차를 restart 하라는 영어 메시지가 보여주면 좋겠는데?', 11:52:27 글 1585852700082311251 '추천대로' — 정할 것 9 A·10 A·11 A): the
start that newly kept the OBD multiplexing skip shows "Restart the Car" where "Getting Ready" is.

- card (kovapilot/addon/card.py _kova_obd_mux_restart, first in _kova_start, before CarParams): a start that kept the skip puts the record
  again with restartCar True; a start that kept a record with it puts it again without it (also with the fault again); every other start
  (none kept, a kept one without it, a cleared one, a card given its CI) adds no Params call; a failed write raises nothing; _kova_get_car
  adds no Params call and its kova_obd_mux event keeps its fields and order
- selfdrived (engagement/restart_car.py, read once in _kova_init): True only for card's record with restartCar True (no key, another shape,
  the tests' params library without the key: False); the alerts: commaPreparing only, a copy saying "Restart the Car" (one line), size,
  status, priority, sound, visual, time and alert type as they are, every other alert the same object; on the comma screen in the Korean
  UI it stays English (no "Restart the Car" in any app_*.po or app.pot)
- the real card's starts one after another (a store of its own here; test_obd_mux_skip_1224 untouched): 1st True -> 2nd False -> again
  False, both kinds of the 2nd start (no fault / the fault again); the field is written before CarParams
- the selfdrived side does not import card's addon (opendbc native, hyundai radar_scc_moved)
KOVA kova_seltosrestart_1225: 저장한 시동만 "Restart the Car" · 다음 시동 칸 뺌 · 그 밖 Params 0 · 다른 알림 그대로 · 영어 그대로."""
import json
import os
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

import pytest
from opendbc.car import car_helpers, structs
from opendbc.car.hyundai.radar_scc_moved import car_fw_table
from opendbc.car.hyundai.tests.test_radar_scc_seltosfw_1224 import CHEOL_SHA256, changed, cheol_fw
from opendbc.car.vin import VIN_UNKNOWN

from openpilot.cereal import log, messaging
from openpilot.kovapilot.addon import card as A
from openpilot.kovapilot.addon import alert_renderer as AR
from openpilot.kovapilot.engagement import restart_car as R
from openpilot.kovapilot.tests.test_kova_params_d9a_1216 import Selfdrived, comma, korean, shown
from openpilot.kovapilot.tests.test_obd_mux_skip_1224 import KEPT, SM, Params, bare, cp, fake_get_car
from openpilot.kovapilot.tests.test_radar_scc_check_1207 import can_fingerprint, device
from openpilot.kovapilot.tests.test_radar_scc_check_seltos_1220 import SELTOS, BlockingParams
from openpilot.selfdrive.car import card
from openpilot.selfdrive.selfdrived import selfdrived as selfdrived_module
from openpilot.selfdrive.selfdrived.events import EVENT_NAME, EVENTS, ET, Alert, AlertSize, AlertStatus, AudibleAlert, Events, Priority
from openpilot.selfdrive.ui.translations.potools import parse_po
from openpilot.system.ui.lib import multilang as multilang_module
from openpilot.system.ui.lib.multilang import TRANSLATIONS_DIR, load_translations

assert device and korean  # the card fixture of test_radar_scc_check_1207, the Korean UI of test_kova_params_d9a_1216
EN = log.OnroadEvent.EventName
OP = Path(card.__file__).parents[2]
KEY = A.OBD_MUX_SKIP_PARAM
FIELD = "restartCar"
TEXT = "Restart the Car"
FAULT = "interruptRateCan2"
PREPARING = "commaPreparing/permanent"
WITH = {**KEPT, FIELD: True}


@pytest.fixture
def events(monkeypatch):
  """card's kova_obd_mux and kova_obd_mux_restart events, in order (its other cloudlog events dropped here)."""
  out = []

  def event(name, *args, **kw):
    if name in ("kova_obd_mux", "kova_obd_mux_restart"):
      out.append((name, kw))
  monkeypatch.setattr(A.cloudlog, "event", event)
  return out


def restarts(events):
  return [kw for name, kw in events if name == "kova_obd_mux_restart"]


# ***** names *****

def test_the_names_and_the_defaults():
  assert (R.OBD_MUX_SKIP_PARAM, R.OBD_MUX_SKIP_VERSION) == (A.OBD_MUX_SKIP_PARAM, A.OBD_MUX_SKIP_VERSION) == ("KovaObdMuxSkip", 1)
  assert (R.RESTART_CAR_FIELD, R.RESTART_CAR_TEXT, A.RESTART_CAR_FIELD) == (FIELD, TEXT, FIELD)
  assert R.PREPARING_ALERT_PREFIX == f"{EVENT_NAME[EN.commaPreparing]}/" and set(EVENTS[EN.commaPreparing]) == {ET.PERMANENT}
  assert object.__new__(card.Car).obd_mux_saved is False and object.__new__(card.Car).obd_mux_skip is None
  assert object.__new__(selfdrived_module.SelfdriveD).restart_car is False
  # the event table, its translation and the .po stay: "Getting Ready" (EVENTS) and its Korean text
  assert EVENTS[EN.commaPreparing][ET.PERMANENT].alert_text_1 == "Getting Ready"
  assert AR.TRANSLATED_ALERT_EVENTS["commaPreparing"] == ("Getting Ready",)


# ***** card *****

def test_a_saving_start_puts_the_field_in(events):
  params, sm = Params(), SM([])
  get_car, seen = fake_get_car(sm, [(cp(), [FAULT])])
  c = bare(params, sm)
  c._kova_get_car(get_car, "recv", "send", "obd", True, False, None)
  # _kova_get_car itself: the calls and the event as before (no Params call added, the event's fields in their order)
  assert params.calls == [("put", KEY, KEPT)] and seen == [{"kova_radar_scc_moved": False}] and c.obd_mux_saved is True
  assert [name for name, _ in events] == ["kova_obd_mux"]
  assert list(events[0][1]) == ["kept", "obdMux", "faults", "faultAgain", "cleared", "measure", "saved", "car", "table"]
  c._kova_obd_mux_restart()
  assert params.calls == [("put", KEY, KEPT), ("put", KEY, WITH)]
  assert params.calls[0][2] == KEPT and FIELD not in params.calls[0][2]  # the record of the keep is not changed in place
  assert params.values[KEY] == WITH and R.restart_car_needed(params) is True
  assert A.read_obd_mux_skip(params) == WITH  # card reads it as the kept skip (version 1): the next start uses it
  assert restarts(events) == [{"restartCar": "set", "ok": True}]


@pytest.mark.parametrize("after", [[], [FAULT]], ids=["no_fault", "fault_again"])
def test_a_kept_start_with_the_field_takes_it_out(events, after):
  params, sm = Params(dict(WITH)), SM([])
  get_car, seen = fake_get_car(sm, [(cp(cheol_fw(order=list(reversed(range(10))))), after)])
  c = bare(params, sm)
  c._kova_get_car(get_car)
  assert params.calls == [] and seen == [{"kova_radar_scc_moved": False, "kova_obd_off": True}] and c.obd_mux_saved is False
  c._kova_obd_mux_restart()
  assert params.calls == [("put", KEY, KEPT)] and params.values[KEY] == KEPT and R.restart_car_needed(params) is False
  assert restarts(events) == [{"restartCar": "cleared", "ok": True}]
  assert events[0][1]["faultAgain"] is (FAULT in after) and events[0][1]["kept"] is True


@pytest.mark.parametrize("kept, before, first, second, calls", [
  (None, [FAULT], cp(), None, []),  # none kept, nothing kept (the fault before get_car)
  (None, [], cp(vin="KNAZZZZZZZZ000001"), None, []),  # none kept, nothing kept (a VIN answered)
  (KEPT, [], cp(), None, []),  # a kept one without the field
  (KEPT, [], cp(brand="mock", fingerprint="MOCK"), cp(vin="KNAZZZZZZZZ000001"), [("remove", KEY)]),  # cleared, nothing kept again
  (WITH, [], cp(brand="mock", fingerprint="MOCK"), cp(vin="KNAZZZZZZZZ000001"), [("remove", KEY)]),  # cleared (it had the field)
], ids=["none_fault_before", "none_vin", "kept_without", "cleared", "cleared_with_field"])
def test_no_params_call_otherwise(events, kept, before, first, second, calls):
  params, sm = Params(None if kept is None else dict(kept)), SM(before)
  results = [(first, [FAULT] if kept is None else [])] + ([] if second is None else [(second, [])])
  get_car, _ = fake_get_car(sm, results)
  c = bare(params, sm)
  c._kova_get_car(get_car)
  assert params.calls == calls and c.obd_mux_saved is False
  c._kova_obd_mux_restart()
  assert params.calls == calls and restarts(events) == []
  assert R.restart_car_needed(params) is False


def test_a_card_given_its_CI_makes_no_call(events):
  params = Params(dict(WITH))  # a record with the field, but this card did not ask get_car (tests, replays)
  c = bare(params, SM([]))
  c._kova_obd_mux_restart()
  assert params.calls == [] and restarts(events) == []


def test_a_cleared_start_that_keeps_again_puts_the_field_in(events):
  params, sm = Params(dict(WITH)), SM([])
  second = cp(changed(1, 7, "f100" + "11" * 8))
  get_car, _ = fake_get_car(sm, [(cp(changed(1, 7, "f100" + "00" * 8)), []), (second, [FAULT])])
  c = bare(params, sm)
  c._kova_get_car(get_car)
  new = car_fw_table(second.carFw)
  record = {**KEPT, "fw": new.sha256, "fwCount": new.count}
  assert params.calls == [("remove", KEY), ("put", KEY, record)] and c.obd_mux_saved is True and c.obd_mux_skip is None
  c._kova_obd_mux_restart()
  assert params.calls[2:] == [("put", KEY, {**record, FIELD: True})] and R.restart_car_needed(params) is True
  assert restarts(events) == [{"restartCar": "set", "ok": True}]


class FailingPut(Params):
  fail = False

  def put(self, key, value, block=False):
    if self.fail:
      raise OSError("cannot write")
    super().put(key, value, block)


@pytest.mark.parametrize("kept", [None, WITH], ids=["set", "cleared"])
def test_a_failed_write_raises_nothing(events, kept):
  params, sm = FailingPut(None if kept is None else dict(kept)), SM([])
  get_car, _ = fake_get_car(sm, [(cp(), [FAULT] if kept is None else [])])
  c = bare(params, sm)
  c._kova_get_car(get_car)
  params.fail = True
  with mock.patch.object(A.cloudlog, "exception") as exception:
    c._kova_obd_mux_restart()
  assert exception.call_count == 1
  assert restarts(events) == [{"restartCar": "set" if kept is None else "cleared", "ok": False}]
  assert params.values[KEY] == (KEPT if kept is None else WITH)  # the record as it was


def test_the_wiring():
  addon = (OP / "kovapilot/addon/card.py").read_text()
  start = addon[addon.index("  def _kova_start(self, decode_radar"):addon.index("  def _kova_cruise_start(self)")]
  body = start[start.index('"""', start.index('"""') + 3) + 3:]
  assert [line.strip() for line in body.splitlines() if line.strip() and not line.strip().startswith("#")][0] == \
    "self._kova_obd_mux_restart()"  # first in _kova_start
  get_car = addon[addon.index("  def _kova_get_car(self, get_car"):addon.index("  def _kova_panda_faults(")]
  assert get_car.count("self.params") == 1  # read_obd_mux_skip only: no Params call added
  stock = (OP / "selfdrive/car/card.py").read_text()
  assert stock.index("self._kova_start(decode_radar)") < stock.index('self.params.put("CarParams", cp_bytes, block=True)')
  assert "restart_car" not in stock and "kova_seltosrestart_1225" not in stock  # the stock card: no new line
  sd = (OP / "kovapilot/addon/selfdrived.py").read_text()
  init = sd[sd.index("  def _kova_init(self) -> None:"):sd.index("  def _kova_small_first_loading(")]
  assert init.count("self.restart_car = restart_car_needed(self.params)") == 1 and sd.count("restart_car_needed(") == 1
  quiet = sd[sd.index("  def _kova_quiet_alerts(self"):sd.index("  def _kova_selfdrive_state(self)")]
  assert "if self.restart_car:\n      alerts = restart_car_alerts(alerts)\n    return alerts\n" in quiet
  stock_sd = (OP / "selfdrive/selfdrived/selfdrived.py").read_text()
  assert "restart_car" not in stock_sd and "Restart the Car" not in stock_sd


# ***** the real card's starts one after another (a store of its own) *****

STORE: dict = {}
PUTS: list = []
CALLS: list = []


class StoreParams(BlockingParams):
  """the prefix's Params; the new key kept here (the tests' 12/07 params library has no such key); every put written down in order."""

  def get(self, key, *args, **kwargs):
    if key == KEY:
      CALLS.append(("get", key))
      return STORE.get(key)
    return super().get(key, *args, **kwargs)

  def put(self, key, dat, block=True):
    PUTS.append((key, isinstance(dat, dict) and dat.get(FIELD) is True))
    if key == KEY:
      CALLS.append(("put", key))
      STORE[key] = dat
      return
    super().put(key, dat, block=True)

  def remove(self, key):
    if key == KEY:
      CALLS.append(("remove", key))
      STORE.pop(key, None)
      return
    super().remove(key)


def start(monkeypatch, car_fw, afters, before=()):
  sm = SM(before)
  afters = list(afters)

  def get_car(can_recv, can_send, obd, alpha_long, is_release, cached_params=None, **kwargs):
    sm.faults = afters.pop(0)
    with mock.patch.object(car_helpers, "fingerprint", return_value=(SELTOS, can_fingerprint(), VIN_UNKNOWN, list(car_fw),
                                                                     structs.CarParams.FingerprintSource.fw, True)):
      return car_helpers.get_car(can_recv, can_send, obd, alpha_long, is_release, cached_params, **kwargs)

  monkeypatch.setattr(messaging, "SubMaster", lambda *args, **kwargs: sm)
  monkeypatch.setattr(card, "get_car", get_car)
  monkeypatch.setattr(card, "Params", StoreParams)
  PUTS.clear()
  c = card.Car()
  return c, R.restart_car_needed(StoreParams())  # what selfdrived reads at this start (after CarParams)


@pytest.mark.parametrize("second", [[], [FAULT]], ids=["assume", "again"])
def test_the_starts_of_the_real_card(device, monkeypatch, events, second):
  STORE.clear()
  # 1: OBD multiplexing on, the fault during it -> kept, the field in before CarParams -> "Restart the Car"
  c, restart = start(monkeypatch, cheol_fw(), [[FAULT]])
  assert restart is True and STORE[KEY][FIELD] is True and STORE[KEY]["fw"] == CHEOL_SHA256
  keys = [key for key, _ in PUTS]
  assert PUTS[keys.index(KEY):keys.index(KEY) + 2] == [(KEY, False), (KEY, True)]  # the keep, then the field
  assert keys.index(KEY) + 1 < keys.index("CarParams")  # the field before CarParams
  assert c.obd_mux_skip is None and c.obd_mux_saved is True
  # 2: without OBD multiplexing (no fault / the fault again) -> kept, the field out before CarParams -> "Getting Ready" (11 A)
  c, restart = start(monkeypatch, cheol_fw(), [second])
  keys = [key for key, _ in PUTS]
  assert restart is False and FIELD not in STORE[KEY] and STORE[KEY]["fw"] == CHEOL_SHA256
  assert keys.count(KEY) == 1 and keys.index(KEY) < keys.index("CarParams")
  # 3: again -> kept, no field -> no write of the key
  c, restart = start(monkeypatch, cheol_fw(), [[FAULT]])
  assert restart is False and [key for key, _ in PUTS].count(KEY) == 0 and STORE[KEY]["fw"] == CHEOL_SHA256
  # 4: another table -> cleared (no fault) -> nothing, 5: as a start without one
  other = changed(1, 7, "f100" + "00" * 8)
  for afters in ([[], []], [[]]):
    c, restart = start(monkeypatch, other, afters)
    assert restart is False and KEY not in STORE and [key for key, _ in PUTS].count(KEY) == 0
  assert restarts(events) == [{"restartCar": "set", "ok": True}, {"restartCar": "cleared", "ok": True}]
  assert [kw["saved"] for name, kw in events if name == "kova_obd_mux"] == [True, False, False, False, False]
  STORE.clear()


def test_the_real_card_given_its_CI(device, monkeypatch, events):
  STORE.clear()
  STORE[KEY] = dict(WITH)
  with mock.patch.object(car_helpers, "fingerprint", return_value=(SELTOS, can_fingerprint(), VIN_UNKNOWN, cheol_fw(),
                                                                   structs.CarParams.FingerprintSource.fw, True)):
    CI = car_helpers.get_car(None, None, None, True, False, None)
  monkeypatch.setattr(card, "Params", StoreParams)
  CALLS.clear()
  card.Car(CI=CI)
  assert CALLS == [] and STORE[KEY] == WITH and restarts(events) == []
  STORE.clear()


# ***** selfdrived *****

@pytest.mark.parametrize("data, want", [
  (WITH, True),
  (KEPT, False), ({**KEPT, FIELD: False}, False), ({**KEPT, FIELD: 1}, False), ({**KEPT, FIELD: "true"}, False),
  ({**WITH, "version": 2}, False), ({**WITH, "fw": CHEOL_SHA256[:-1]}, False), ({**WITH, "fw": CHEOL_SHA256.upper()}, False),
  ({**WITH, "fwCount": 0}, False), ({**WITH, "fwCount": True}, False), ("x", False), ([], False), (None, False),
])
def test_read_the_field(data, want):
  params = Params(data)
  assert R.restart_car_needed(params) is want
  if want:  # card keeps it as its skip, so the next card start takes the field out
    assert A.read_obd_mux_skip(params) == data
  assert R.restart_car_needed(Params(WITH, raises=True)) is False  # a params library without the key (the tests' 12/07 one)
  assert R.restart_car_needed(SimpleNamespace(get=lambda key: (_ for _ in ()).throw(KeyError(key)))) is False


def alerts_of(*names, types=(ET.PERMANENT, ET.WARNING)):
  events = Events()
  for name in names:
    for et in types:
      if et in EVENTS[name]:
        assert isinstance(EVENTS[name][et], Alert)  # the ones here have fixed alerts (no callback)
    events.add(name)
  return events.create_alerts(list(types))


OTHERS = (EN.kovaSettingsNotApplied, EN.kovaSteerYield, EN.dashcamMode, EN.carUnrecognized, EN.startup)


def test_the_alerts_commaPreparing_only():
  alerts = alerts_of(EN.commaPreparing, *OTHERS)
  before = [(a.alert_type, a.alert_text_1, a.alert_text_2) for a in alerts]
  out = R.restart_car_alerts(alerts)
  assert len(out) == len(alerts) >= 4 and [a.alert_type for a in alerts].count(PREPARING) == 1
  original = EVENTS[EN.commaPreparing][ET.PERMANENT]
  for a, b in zip(alerts, out, strict=True):
    if a.alert_type == PREPARING:
      assert b is not a and a is original
      assert (b.alert_text_1, b.alert_text_2) == (TEXT, "")
      assert (b.alert_size, b.alert_status, b.priority, b.audible_alert) == \
        (AlertSize.small, AlertStatus.normal, Priority.LOWEST, AudibleAlert.none)
      assert (b.visual_alert, b.duration, b.creation_delay, b.alert_type, b.event_type) == \
        (a.visual_alert, a.duration, a.creation_delay, a.alert_type, a.event_type)
    else:
      assert b is a
  assert (original.alert_text_1, original.alert_text_2) == ("Getting Ready", "")  # the shared definition stays
  assert [(a.alert_type, a.alert_text_1, a.alert_text_2) for a in alerts] == before
  assert R.restart_car_alerts([]) == [] and R.restart_car_alerts(alerts_of(*OTHERS)) == alerts_of(*OTHERS)


def test_selfdrived_quiet_alerts():
  sd = object.__new__(selfdrived_module.SelfdriveD)  # no _kova_init: "Getting Ready" as it is
  alerts = alerts_of(EN.commaPreparing, EN.kovaSettingsNotApplied)
  assert sd._kova_quiet_alerts(alerts, False, False) is alerts
  sd.restart_car = True
  out = sd._kova_quiet_alerts(alerts, False, False)
  assert [(a.alert_type, a.alert_text_1) for a in out] == [(a.alert_type, TEXT if a.alert_type == PREPARING else a.alert_text_1)
                                                          for a in alerts]
  # with the quiet brake: the pedal disable keeps losing its sound, the text change as well
  brake = alerts_of(EN.commaPreparing, EN.pedalPressed, types=(ET.PERMANENT, ET.USER_DISABLE))
  out = sd._kova_quiet_alerts(brake, True, False)
  assert {a.alert_type: (a.alert_text_1, a.audible_alert) for a in out} == {
    PREPARING: (TEXT, AudibleAlert.none), "pedalPressed/userDisable": ("", AudibleAlert.none)}


def test_selfdrived_on_the_screen(tmp_path, korean):
  """SelfdriveD itself (test_kova_params_d9a_1216's harness: __init__'s state, _kova_init, SelfdriveD.step) on a comma whose record asks for a
  restart, and on one whose record does not: the selfdriveState sent and what the comma screen draws in the Korean UI."""
  rows = []
  for restart, record in ((True, WITH), (False, KEPT), (False, None)):
    p = comma(tmp_path / str(len(rows)), reserve=False)
    if record is not None:
      p.values[KEY] = dict(record)
    sd = Selfdrived(p)
    assert sd.sd.restart_car is restart
    ss, names = sd.step(EN.commaPreparing)
    assert "commaPreparing" in names and ss.alertType == PREPARING
    assert (ss.alertSize, ss.alertStatus, ss.alertSound) == (AlertSize.small, AlertStatus.normal, AudibleAlert.none)
    rows.append([ss.alertText1, ss.alertText2, str(ss.alertSize), str(ss.alertStatus), str(ss.alertSound), str(ss.alertHudVisual),
                 ss.enabled, ss.engageable])
    assert shown(ss) == (PREPARING, TEXT if restart else korean["Getting Ready"], "")
    # with a higher alert in the same step: that one is shown as it is (the text change is only in commaPreparing's entry)
    ss, _ = sd.step(EN.commaPreparing, EN.kovaSettingsNotApplied)
    assert shown(ss) == ("kovaSettingsNotApplied/permanent", korean["Settings Not Applied: Reboot"], "")
    assert sd.sd.AM.alerts[PREPARING].alert.alert_text_1 == (TEXT if restart else "Getting Ready")
    rows[-1].append(str(ss.alertSound))
  assert rows[0][:2] == [TEXT, ""] and rows[1][:2] == rows[2][:2] == ["Getting Ready", ""]
  assert rows[0][2:] == rows[1][2:] == rows[2][2:]  # size, status, sound, visual, state as they are
  assert korean["Getting Ready"] == "준비 중" and TEXT not in korean


def test_english_in_every_ui_language(monkeypatch):
  files = sorted(Path(str(TRANSLATIONS_DIR)).glob("app_*.po")) + [Path(str(TRANSLATIONS_DIR)) / "app.pot"]
  assert len(files) >= 14
  for f in files:
    _, entries = parse_po(f)
    assert TEXT not in {entry.msgid for entry in entries}, f.name
  _, pot = parse_po(Path(str(TRANSLATIONS_DIR)) / "app.pot")
  assert "Getting Ready" in {entry.msgid for entry in pot}
  for f in files:
    if f.suffix == ".po":
      translations, _ = load_translations(f)
      monkeypatch.setattr(multilang_module.multilang, "_translations", translations)
      assert AR.alert_texts(PREPARING, TEXT, "") == (TEXT, ""), f.name


def test_the_selfdrived_side_imports_no_card_addon():
  src = (OP / "kovapilot/engagement/restart_car.py").read_text()
  assert [line for line in src.splitlines() if line.startswith(("import ", "from "))] == ["import copy"]
  code = "\n".join([
    "import json, sys",
    "import openpilot.kovapilot.engagement.restart_car",
    "a = sorted(m for m in sys.modules if m.startswith(('opendbc', 'openpilot.kovapilot.addon')))",
    "import openpilot.kovapilot.addon.selfdrived",
    "b = sorted(m for m in sys.modules if m in ('openpilot.kovapilot.addon.card', 'opendbc.car.hyundai.radar_scc_moved'))",
    "print(json.dumps([a, b]))",
  ])
  out = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, check=True, env=dict(os.environ), cwd=str(OP.parent))
  alone, card_side = json.loads(out.stdout.strip().splitlines()[-1])
  assert alone == [] and card_side == []
