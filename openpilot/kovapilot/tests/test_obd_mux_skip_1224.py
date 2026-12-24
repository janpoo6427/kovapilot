"""KOVA kova_seltosobd_1224 (janpoo 12/24 22:13 '이제 vin 을 안물어볼거니까 오류가 안나지 않나 A로 하고싶긴래' — 정할 것 5 A, 부모 22:23
글 1585649013481410621): the OBD multiplexing skip in card (kovapilot/addon/card.py, selfdrive/car/card.py): measure, keep, use,
clear.

- keep only when all four hold at a start without a kept skip: ① panda 0 without interruptRateCan2 before get_car ② with it after
  ③ nothing from the OBD port side (VIN unknown, no carFw item on bus 1 with OBD multiplexing) ④ an ECU answer table (C안)
  — {version, fw, fwCount, car, why}; any one missing (also no pandaStates) keeps nothing
- a kept skip: get_car with kova_obd_off; the same table stays (interruptRateCan2 again: stays, logged); another table, none or a
  mock car clears it and asks get_car once more as it was (measured like a start without one)
- no kept skip: the get_car keywords as they were (kova_radar_scc_moved only)
- one cloudlog event kova_obd_mux per start
- 3 A is not in: interruptRateCan2 alone still leaves panda_safety_ready / has_control_authority False (as the base)
- the real card start (Params in a prefix, the new key kept by the test: the tests' 12/07 params library has no such key)
KOVA kova_seltosobd_1224: OBD 쪽 오류 잰 장치 — 넷 다 맞으면 저장 · 다음 시동 OBD 끔 · 표 다름/모름/mock 지우고 다시 · 3 A 없음."""
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

import pytest
from opendbc.car import car_helpers, structs
from opendbc.car.hyundai.radar_scc_moved import car_fw_table
from opendbc.car.hyundai.tests.test_radar_scc_seltosfw_1224 import CHEOL_SHA256, changed, cheol_fw
from opendbc.car.vin import VIN_UNKNOWN

from openpilot.cereal import messaging
from openpilot.kovapilot.addon import card as A
from openpilot.kovapilot.bridges import auto_engage_runtime as AER
from openpilot.kovapilot.tests.test_radar_scc_check_1207 import can_fingerprint, device
from openpilot.kovapilot.tests.test_radar_scc_check_seltos_1220 import SELTOS, BlockingParams
from openpilot.selfdrive.car import card

assert device  # the card fixture of test_radar_scc_check_1207 (Params in a prefix, messaging stubbed)
FAULT = "interruptRateCan2"
OP = Path(card.__file__).parents[2]
KEPT = {"version": 1, "fw": CHEOL_SHA256, "fwCount": 10, "car": SELTOS,
        "why": {"fault": FAULT, "before": True, "after": True, "noObdAnswer": True, "table": True}}


class Params:
  def __init__(self, kept=None, raises=False):
    self.values = {} if kept is None else {A.OBD_MUX_SKIP_PARAM: kept}
    self.calls = []
    self.raises = raises

  def get(self, key, **kwargs):
    if self.raises and key == A.OBD_MUX_SKIP_PARAM:
      raise RuntimeError("UnknownKeyName")
    return self.values.get(key)

  def put(self, key, value, block=False):
    self.calls.append(("put", key, value))
    self.values[key] = value

  def remove(self, key):
    self.calls.append(("remove", key))
    self.values.pop(key, None)


class SM:
  """card's SubMaster as far as _kova_panda_faults reads it: the newest pandaStates (None = none came)."""

  def __init__(self, faults=()):
    self.faults = None if faults is None else list(faults)
    self.updates = 0

  def update(self, timeout=0):
    self.updates += 1

  @property
  def seen(self):
    return {"pandaStates": self.faults is not None}

  def __getitem__(self, name):
    assert name == "pandaStates"
    return [SimpleNamespace(faults=list(self.faults or []))]


def cp(car_fw=None, vin=VIN_UNKNOWN, brand="hyundai", fingerprint=SELTOS):
  CP = structs.CarParams()
  CP.carFw = cheol_fw() if car_fw is None else car_fw
  CP.carVin, CP.brand, CP.carFingerprint = vin, brand, fingerprint
  return CP


def bare(params, sm):
  c = object.__new__(card.Car)
  c.params, c.sm = params, sm
  return c


def fake_get_car(sm, results):
  """get_car of starts: each call gives the next (CarParams, panda faults after it)."""
  seen, results = [], list(results)

  def get_car(*args, **kwargs):
    seen.append(kwargs)
    CP, after = results.pop(0)
    sm.faults = after
    return SimpleNamespace(CP=CP)
  return get_car, seen


@pytest.fixture
def events(monkeypatch):
  """the kova_obd_mux events (card's other cloudlog events dropped here)."""
  out = []
  monkeypatch.setattr(A.cloudlog, "event", lambda name, *args, **kw: out.append(kw) if name == "kova_obd_mux" else None)
  return out


def test_the_key_line():
  header = (OP / "common/params_keys.h").read_text()
  assert '{"KovaObdMuxSkip", {PERSISTENT, JSON}},' in header
  i = header.index('{"KovaObdMuxSkip"')
  assert "KOVA kova_seltosobd_1224" in header[header.rindex("//", 0, i) - 140:i]
  assert A.OBD_MUX_SKIP_PARAM == "KovaObdMuxSkip" and A.OBD_SIDE_FAULT == FAULT


@pytest.mark.parametrize("kept, ok", [
  (KEPT, True),
  ({**KEPT, "version": 2}, False), ({**KEPT, "fw": CHEOL_SHA256[:-1]}, False), ({**KEPT, "fw": CHEOL_SHA256.upper()}, False),
  ({**KEPT, "fwCount": 0}, False), ({**KEPT, "fwCount": True}, False), ({**KEPT, "fwCount": "10"}, False), ("x", False), (None, False),
])
def test_read_the_kept_skip(kept, ok):
  assert (A.read_obd_mux_skip(Params(kept)) == kept) if ok else A.read_obd_mux_skip(Params(kept)) is None
  assert A.read_obd_mux_skip(Params(KEPT, raises=True)) is None  # a params library without the key: as never measured


def test_a_start_without_one_keeps_it_when_all_four_hold(events):
  params, sm = Params(), SM([])
  get_car, seen = fake_get_car(sm, [(cp(), [FAULT])])
  c = bare(params, sm)
  CI = c._kova_get_car(get_car, "recv", "send", "obd", True, False, None)
  assert seen == [{"kova_radar_scc_moved": False}]  # the keywords as they were
  assert params.calls == [("put", A.OBD_MUX_SKIP_PARAM, KEPT)] and CI.CP.carFingerprint == SELTOS
  assert len(events) == 1
  ev = events[0]
  assert ev["kept"] is False and ev["obdMux"] == [True] and ev["faults"] == [[[], [FAULT]]] and ev["saved"] is True
  assert ev["measure"] == {"before": True, "after": True, "noObdAnswer": True, "table": True}
  assert ev["car"] == SELTOS and ev["table"] == [CHEOL_SHA256[:12], 10] and ev["cleared"] is None and ev["faultAgain"] is None


OBD_ITEM = structs.CarParams.CarFw(ecu="engine", fwVersion=b"\xf1\x00X", address=0x7e0, request=[b"\x22\xf1\x00"], brand="hyundai",
                                   bus=1, obdMultiplexing=True)


@pytest.mark.parametrize("before, after, CP, missing", [
  ([FAULT], [FAULT], cp(), "before"),
  (None, [FAULT], cp(), "before"),  # no pandaStates before get_car: unknown
  ([], [], cp(), "after"),
  ([], None, cp(), "after"),
  ([], ["relayMalfunction"], cp(), "after"),
  ([], [FAULT], cp(vin="KNAZZZZZZZZ000001"), "noObdAnswer"),
  ([], [FAULT], cp(cheol_fw() + [OBD_ITEM]), "noObdAnswer"),
  ([], [FAULT], cp([]), "table"),
], ids=["fault_before", "no_panda_before", "no_fault_after", "no_panda_after", "other_fault", "vin", "obd_item", "no_table"])
def test_any_one_missing_keeps_nothing(events, before, after, CP, missing):
  params, sm = Params(), SM(before)
  get_car, seen = fake_get_car(sm, [(CP, after)])
  bare(params, sm)._kova_get_car(get_car)
  assert params.calls == [] and len(seen) == 1 and seen[0] == {"kova_radar_scc_moved": False}
  measure = events[0]["measure"]
  assert not measure[missing] and all(v for k, v in measure.items() if k != missing) and not events[0]["saved"]


@pytest.mark.parametrize("after", [[], [FAULT]], ids=["no_fault", "fault_again"])
def test_a_kept_skip_stays_on_the_same_table(events, after):
  params, sm = Params(dict(KEPT)), SM([])
  get_car, seen = fake_get_car(sm, [(cp(cheol_fw(order=list(reversed(range(10))))), after)])  # the same answers in another order
  CI = bare(params, sm)._kova_get_car(get_car)
  assert seen == [{"kova_radar_scc_moved": False, "kova_obd_off": True}] and params.calls == [] and CI.CP.carFingerprint == SELTOS
  ev = events[0]
  assert ev["kept"] and ev["obdMux"] == [False] and ev["faultAgain"] is (FAULT in after) and ev["cleared"] is None
  assert ev["measure"] is None and not ev["saved"]


@pytest.mark.parametrize("CP, why", [
  (cp(changed(1, 7, "f100" + "00" * 8)), "table"),
  (cp([]), "noTable"),
  (cp(brand="mock", fingerprint="MOCK"), "mock"),
], ids=["other_table", "no_answers", "mock"])
def test_a_kept_skip_is_cleared_and_get_car_asked_again(events, CP, why):
  params, sm = Params(dict(KEPT)), SM([])
  second = cp(changed(1, 7, "f100" + "11" * 8))
  get_car, seen = fake_get_car(sm, [(CP, []), (second, [FAULT])])
  CI = bare(params, sm)._kova_get_car(get_car)
  assert seen == [{"kova_radar_scc_moved": False, "kova_obd_off": True}, {"kova_radar_scc_moved": False}]  # once more as it was
  assert CI.CP is second
  new = car_fw_table(second.carFw)
  assert params.calls[0] == ("remove", A.OBD_MUX_SKIP_PARAM)
  # measured like a start without one: no fault before it (the skipped one), the fault after it -> kept with the new table
  assert params.calls[1:] == [("put", A.OBD_MUX_SKIP_PARAM, {**KEPT, "fw": new.sha256, "fwCount": new.count})]
  ev = events[0]
  assert ev["cleared"] == why and ev["obdMux"] == [False, True] and ev["saved"] and ev["faults"] == [[[], []], [[], [FAULT]]]


def test_a_cleared_start_without_the_fault_keeps_nothing(events):
  params, sm = Params(dict(KEPT)), SM([])
  get_car, seen = fake_get_car(sm, [(cp(brand="mock", fingerprint="MOCK"), []), (cp(vin="KNAZZZZZZZZ000001"), [])])
  bare(params, sm)._kova_get_car(get_car)
  assert params.calls == [("remove", A.OBD_MUX_SKIP_PARAM)] and len(seen) == 2 and not events[0]["saved"]


def test_no_subMaster_is_unknown(events):
  params = Params()
  c = bare(params, SimpleNamespace())  # the tests' card (messaging stubbed)
  CI = c._kova_get_car(lambda *a, **k: SimpleNamespace(CP=cp()))
  assert CI.CP.carFingerprint == SELTOS and params.calls == [] and events[0]["faults"] == [[None, None]]


def test_the_wait_for_pandaStates_is_bounded():
  class Late(SM):
    def update(self, timeout=0):
      self.updates += 1
      if self.updates == 3:
        self.faults = []
  sm = Late(None)
  assert bare(Params(), sm)._kova_panda_faults(0.3) == [] and sm.updates == 3
  sm = SM(None)
  with mock.patch.object(A.time, "monotonic", side_effect=[0.0, 0.1, 0.2, 0.31, 0.4]):
    assert bare(Params(), sm)._kova_panda_faults(0.3) is None
  assert A.PANDA_STATES_WAIT_S == 0.3


def test_3A_is_not_in():
  assert not hasattr(AER, "IGNORED_PANDA_FAULTS")
  CP = SimpleNamespace(safetyConfigs=[SimpleNamespace(safetyModel=23, safetyParam=12)], alternativeExperience=0)

  def panda(faults):
    return SimpleNamespace(safetyRxChecksInvalid=False, faults=faults, safetyModel=23, safetyParam=12, alternativeExperience=0,
                           controlsAllowed=True)
  assert AER.panda_safety_ready(CP, [panda([])]) and AER.has_control_authority(CP, [panda([])])
  assert not AER.panda_safety_ready(CP, [panda([FAULT])]) and not AER.has_control_authority(CP, [panda([FAULT])])


def test_card_calls_it():
  src = Path(card.__file__).read_text()
  assert "self.CI = self._kova_get_car(get_car, *self.can_callbacks, obd_callback(self.params), alpha_long_allowed, is_release," in src
  assert "**self._kova_get_car_kwargs()" not in src
  assert object.__new__(card.Car).obd_mux_skip is None


# ***** the real card start *****

STORE: dict = {}


class SkipParams(BlockingParams):
  """the prefix's Params; the new key kept here (the tests' 12/07 params library has no such key)."""

  def get(self, key, *args, **kwargs):
    if key == A.OBD_MUX_SKIP_PARAM:
      return STORE.get(key)
    return super().get(key, *args, **kwargs)

  def put(self, key, dat, block=True):
    if key == A.OBD_MUX_SKIP_PARAM:
      STORE[key] = dat
      return
    super().put(key, dat, block=True)

  def remove(self, key):
    if key == A.OBD_MUX_SKIP_PARAM:
      STORE.pop(key, None)
      return
    super().remove(key)


def start(monkeypatch, car_fw, afters, before=()):
  sm = SM(before)
  seen, afters = [], list(afters)

  def get_car(can_recv, can_send, obd, alpha_long, is_release, cached_params=None, **kwargs):
    seen.append(kwargs)
    sm.faults = afters.pop(0)
    with mock.patch.object(car_helpers, "fingerprint", return_value=(SELTOS, can_fingerprint(), VIN_UNKNOWN, list(car_fw),
                                                                     structs.CarParams.FingerprintSource.fw, True)):
      return car_helpers.get_car(can_recv, can_send, obd, alpha_long, is_release, cached_params, **kwargs)

  monkeypatch.setattr(messaging, "SubMaster", lambda *args, **kwargs: sm)
  monkeypatch.setattr(card, "get_car", get_car)
  monkeypatch.setattr(card, "Params", SkipParams)
  c = card.Car()
  return c, seen


def test_the_starts_of_the_real_card(device, monkeypatch, events):
  STORE.clear()
  # 1: OBD multiplexing on, the fault comes during it -> kept
  c, seen = start(monkeypatch, cheol_fw(), [[FAULT]])
  assert [set(k) for k in seen] == [{"kova_radar_scc_moved"}] and STORE[A.OBD_MUX_SKIP_PARAM]["fw"] == CHEOL_SHA256
  assert c.CP.carFingerprint == SELTOS and c.obd_mux_skip is None
  # 2, 3: without OBD multiplexing, kept (also with the fault again)
  for after in ([], [FAULT]):
    c, seen = start(monkeypatch, cheol_fw(), [after])
    assert seen == [{"kova_radar_scc_moved": seen[0]["kova_radar_scc_moved"], "kova_obd_off": True}]
    assert STORE[A.OBD_MUX_SKIP_PARAM]["fw"] == CHEOL_SHA256 and c.CP.carFingerprint == SELTOS
  # 4: another table -> cleared, get_car again with OBD multiplexing (no fault) -> nothing kept
  other = changed(1, 7, "f100" + "00" * 8)
  c, seen = start(monkeypatch, other, [[], []])
  assert [("kova_obd_off" in k) for k in seen] == [True, False] and A.OBD_MUX_SKIP_PARAM not in STORE
  # 5: as a start without one again
  c, seen = start(monkeypatch, other, [[]])
  assert [set(k) for k in seen] == [{"kova_radar_scc_moved"}] and A.OBD_MUX_SKIP_PARAM not in STORE
  assert [e["kept"] for e in events] == [False, True, True, True, False]
  assert [e["saved"] for e in events] == [True, False, False, False, False]
  assert [e["faultAgain"] for e in events] == [None, False, True, None, None]
  assert [e["obdMux"] for e in events] == [[True], [False], [False], [False, True], [True]]
  STORE.clear()
