"""KOVA kova_seltos_engage_1220 (janpoo 2026-12-20 14:25 A, 14:41 A): the radar rewiring check on the Kia Seltos, kovapilot side
(vehicle/radar_scc_check.py, card), with opendbc hyundai/radar_scc_moved.py.

(1) The check at every CAN start of a Seltos (unconfirmed, this vehicle's stock or moved path): bus 0 only = stock, bus 2 only
    with FCA11 = moved, both / none / no FCA11 / panda's copies = the kept result stays (no write); the record keeps the car and
    the VIN; another VIN or another car's record is a change.
(2) card passes a Seltos record as it is (car, VIN, moved or stock) and get_car takes it only at a start of that vehicle:
    first start (no result) the Seltos rests openpilot longitudinal whatever the setting (no LONG, no radar disable at init),
    the next start of the same VIN takes the decided path (stock: as before with the setting; moved: the camera SCC path);
    another VIN, another car's record or the 12/07 True: rests again. Every other car is as without a Seltos record.
(3) What ends it on the paths it can take: the cancel button with openpilot longitudinal, the stock cruise going off, the moved
    radar lost (accFaulted), as on every Hyundai CAN car.
KOVA: 셀토스 시동마다 확인·VIN 묶음 기록·card 가 그대로 넘김·첫 시동 쉼·다음 시동 확인 길·다른 VIN/차 기록 쉼·다른 차 그대로·끝나는 사건.
"""
import copy
import itertools
from unittest import mock

import pytest
from opendbc.car import car_helpers, structs
from opendbc.car.hyundai import interface as hyundai_interface
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.radar_scc_moved import RadarSccKept
from opendbc.car.hyundai.tests.test_canfd_angle_capability import angle_fingerprint
from opendbc.car.hyundai.values import CAR, HyundaiFlags, HyundaiSafetyFlags
from opendbc.car.structs import car
from opendbc.car.vin import VIN_UNKNOWN

from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.kovapilot.tests.test_radar_scc_check_1207 import (CAR_MODE, COPIES, ELM327, JOINED, MOVED, NO_FCA, STOCK, FakeParams,
                                                                 can_fingerprint, device, packets, run)
from openpilot.kovapilot.vehicle import radar_scc_check as R
from openpilot.selfdrive.car import card
from openpilot.selfdrive.car.car_events import CarEvents

EventName = log.OnroadEvent.EventName
SELTOS = str(CAR.KIA_SELTOS)
VIN_A = "KNAZZZZZZZZ000001"  # made-up VINs (the VIN pattern, not a car)
VIN_B = "KNAZZZZZZZZ000002"
LONG = int(HyundaiSafetyFlags.LONG)
CAM = int(HyundaiSafetyFlags.CAMERA_SCC)
SOURCES = {"moved": MOVED, "stock": STOCK}
assert device  # the card fixture of test_radar_scc_check_1207 (Params in a prefix, messaging stubbed)


def seltos_cp(vin=VIN_A, alpha_long=False, kept=False, fp=None, candidate=SELTOS):
  """The CarParams get_car gives at a start of this car and VIN (the fingerprint as the 1207 tests: FCA11 on bus 2)."""
  return start_get_car(vin, candidate, fp)[0](lambda *a, **k: [], lambda m: None, lambda o: None, alpha_long, False,
                                              kova_radar_scc_moved=kept).CP


def start_get_car(vin, candidate=SELTOS, fp=None):
  """opendbc's get_car with the fingerprint (candidate, VIN) of one start; the keywords card gave it."""
  seen = []

  def get_car(can_recv, can_send, obd, alpha_long, is_release, cached_params=None, **kwargs):
    seen.append(kwargs)
    with mock.patch.object(car_helpers, "fingerprint", return_value=(candidate, copy.deepcopy(fp if fp is not None else can_fingerprint()),
                                                                     vin, [], structs.CarParams.FingerprintSource.fw, True)):
      return car_helpers.get_car(can_recv, can_send, obd, alpha_long, is_release, cached_params, **kwargs)
  return get_car, seen


def param(CP):
  return CP.safetyConfigs[-1].safetyParam & (LONG | CAM)


def radar_disables(CP):
  with mock.patch.object(hyundai_interface, "disable_ecu") as disable:
    CarInterface.init(CP, lambda *a, **k: [], lambda m: None)
  return disable.call_count


# ***** (1) the check on the Seltos *****

@pytest.mark.parametrize("sources,result", [
  (MOVED, "moved"), (STOCK, "stock"), (JOINED, "unchanged"), (NO_FCA, "unchanged"), ({}, "unchanged"), (COPIES, "unchanged"),
])
@pytest.mark.parametrize("path", ["unconfirmed", "stock", "moved"])
def test_judgement_table_on_every_seltos_path(sources, result, path):
  kept = {"unconfirmed": False, "stock": RadarSccKept(SELTOS, VIN_A, False), "moved": RadarSccKept(SELTOS, VIN_A, True)}[path]
  CP = seltos_cp(kept=kept)
  assert R.radar_scc_check_supported(CP)
  params = FakeParams()
  check = R.RadarSccCheck(CP, params)
  t = run(check, packets(0.0, 12.0, sources))
  assert check.result == result
  if result == "unchanged":
    assert t == R.WINDOW_NS and params.puts == [] and R.read_radar_scc_moved(params) is False
  else:
    assert R.SPAN_NS < t <= R.SPAN_NS + 20_000_000
    assert len(params.puts) == 1
    key, record = params.puts[0]
    # KOVA kova_seltosfw_1224 (janpoo 12/24 20:48:22 'C안으로해', 20:26:18 'VIN 앞으로도 쓰지마'): no VIN in the record; this start had
    # no ECU answers (carFw []), so no table either. was: record["vin"] == VIN_A, RadarSccKept(SELTOS, VIN_A, ...)
    assert key == R.PARAM and record["version"] == R.VERSION and record["car"] == SELTOS and "vin" not in record and "fw" not in record
    assert record["moved"] == (result == "moved")
    assert R.read_radar_scc_moved(params) == RadarSccKept(SELTOS, None, result == "moved")


def test_counts_only_after_panda_took_the_car_safety_mode_on_the_seltos():
  check = R.RadarSccCheck(seltos_cp(), FakeParams())
  t = run(check, packets(0.0, 5.0, JOINED) + packets(5.0, 15.0, MOVED), lambda t: ELM327 if t < 5_000_000_000 else CAR_MODE)
  assert check.result == "moved" and check.start_ns == 5_000_000_000 and 7_000_000_000 < t <= 7_020_000_000


@pytest.mark.parametrize("saved,vin,result,writes", [
  ({"version": 1, "car": SELTOS, "vin": VIN_A, "moved": True, "hz": {}}, VIN_A, "moved", 0),
  ({"version": 1, "car": SELTOS, "vin": VIN_A, "moved": False, "hz": {}}, VIN_A, "stock", 0),
  ({"version": 1, "car": SELTOS, "vin": VIN_A, "moved": False, "hz": {}}, VIN_A, "moved", 1),
  # KOVA kova_seltosfw_1224: the VIN is no change now (and these starts have no ECU answers: the kept table stays). was: 1, 1
  ({"version": 1, "car": SELTOS, "vin": VIN_A, "moved": True, "hz": {}}, VIN_B, "moved", 0),  # another VIN
  ({"version": 1, "car": SELTOS, "moved": True, "hz": {}}, VIN_A, "moved", 0),  # no VIN kept
  ({"version": 1, "car": "KIA_SORENTO", "moved": True, "hz": {}}, VIN_A, "moved", 1),  # another car
  (None, VIN_A, "stock", 1),
])
def test_kept_once_per_change_with_the_vin(saved, vin, result, writes):
  params = FakeParams(saved)
  check = R.RadarSccCheck(seltos_cp(vin), params)
  run(check, packets(0.0, 5.0, MOVED if result == "moved" else STOCK))
  assert check.result == result and len(params.puts) == writes
  # KOVA kova_seltosfw_1224: the record has no VIN and no table here (no ECU answers). was: RadarSccKept(SELTOS, vin, ...)
  assert R.read_radar_scc_moved(params) == RadarSccKept(SELTOS, None, result == "moved")


# KOVA kova_seltosfw_1224: card passes the kept table (none in these records), not the VIN. was: VIN_A, VIN_A, "", ""
@pytest.mark.parametrize("saved,value", [
  ({"version": 1, "car": SELTOS, "vin": VIN_A, "moved": True}, RadarSccKept(SELTOS, None, True)),
  ({"version": 1, "car": SELTOS, "vin": VIN_A, "moved": False}, RadarSccKept(SELTOS, None, False)),
  ({"version": 1, "car": SELTOS, "moved": True}, RadarSccKept(SELTOS, None, True)),
  ({"version": 1, "car": SELTOS, "vin": 7, "moved": True}, RadarSccKept(SELTOS, None, True)),
  ({"version": 1, "car": SELTOS, "vin": VIN_A, "moved": "yes"}, False),
  ({"version": 2, "car": SELTOS, "vin": VIN_A, "moved": True}, False),
  ({"version": 1, "car": ["KIA_SELTOS"], "moved": True}, True),  # not a car name: read as the 12/07 records were
  ({"version": 1, "car": "KIA_SORENTO", "moved": True}, True),
  ({"version": 1, "car": "KIA_SORENTO", "moved": False}, False),
])
def test_read_what_card_passes(saved, value):
  got = R.read_radar_scc_moved(FakeParams(saved))
  assert got == value and type(got) is type(value)


def test_checked_at_every_can_seltos_start_not_passive():
  for kept, alpha_long in itertools.product((False, RadarSccKept(SELTOS, VIN_A, False), RadarSccKept(SELTOS, VIN_A, True)), (False, True)):
    assert R.radar_scc_check_supported(seltos_cp(alpha_long=alpha_long, kept=kept))
  assert R.radar_scc_check_supported(seltos_cp(fp=can_fingerprint(fca=False)))  # a stock wiring can still be decided
  CP = seltos_cp()
  CP.passive = True
  assert not R.radar_scc_check_supported(CP)
  CP = seltos_cp()
  CP.dashcamOnly = True
  assert not R.radar_scc_check_supported(CP)


# ***** (2) card, get_car, the first and the next start *****

class BlockingParams(Params):
  def put(self, key, dat, block=True):
    super().put(key, dat, block=True)

def start(monkeypatch, device, vin, alpha_long, candidate=SELTOS):
  device.put_bool("AlphaLongitudinalEnabled", alpha_long, block=True)
  get_car, seen = start_get_car(vin, candidate)
  monkeypatch.setattr(card, "get_car", get_car)
  # card's Params writes are non-blocking (the next real start is minutes later); here the next start follows at once
  monkeypatch.setattr(card, "Params", BlockingParams)
  c = card.Car()
  return c, seen[-1]


def feed(c, sources, seconds=3.0):
  check = c.radar_scc_check
  for t, frames in packets(0.0, seconds, sources):
    if c.radar_scc_check is not None and c.radar_scc_check.update([(t, frames)], CAR_MODE):
      c.radar_scc_check = None
  return check


@pytest.mark.parametrize("alpha_long", [False, True])
@pytest.mark.parametrize("wiring", ["stock", "moved"])
def test_first_start_rests_the_next_start_takes_the_decided_path(device, monkeypatch, wiring, alpha_long):
  # first start: no result; openpilot longitudinal rests whatever the setting, the setting stays offered
  c, kw = start(monkeypatch, device, VIN_A, alpha_long)
  assert kw == {"kova_radar_scc_moved": False}
  assert not c.CP.openpilotLongitudinalControl and c.CP.pcmCruise and c.CP.alphaLongitudinalAvailable
  assert param(c.CP) == 0 and not c.CP.flags & HyundaiFlags.CAMERA_SCC and radar_disables(c.CP) == 0
  check = feed(c, SOURCES[wiring])
  assert check.result == wiring and check.writes == 1 and c.radar_scc_check is None
  # next start of the same vehicle. KOVA kova_seltosfw_1224 (janpoo 12/24 20:48:22 'C안으로해'): these starts have no ECU
  # answers (carFw []), so no table binds the record: it rests (the moved one with the receive hint, its window was clean).
  # was: RadarSccKept(SELTOS, VIN_A, ...), long == alpha_long, param | LONG, the radar disabled on stock with the setting
  c, kw = start(monkeypatch, device, VIN_A, alpha_long)
  assert kw == {"kova_radar_scc_moved": RadarSccKept(SELTOS, None, wiring == "moved")}
  assert not c.CP.openpilotLongitudinalControl and c.CP.pcmCruise
  assert bool(c.CP.flags & HyundaiFlags.CAMERA_SCC) == (wiring == "moved")
  assert param(c.CP) == (CAM if wiring == "moved" else 0)
  assert radar_disables(c.CP) == 0  # never on the moved path
  assert c.radar_scc_check is not None  # checked again (a wiring change turns it at the next start)
  check = feed(c, SOURCES[wiring])
  assert check.result == wiring and check.writes == 0
  # another vehicle with the same record: rests again. KOVA kova_seltosfw_1224: the VIN is no change (was: param 0, writes 1,
  # RadarSccKept(SELTOS, VIN_B, ...))
  c, kw = start(monkeypatch, device, VIN_B, alpha_long)
  assert kw == {"kova_radar_scc_moved": RadarSccKept(SELTOS, None, wiring == "moved")}
  assert not c.CP.openpilotLongitudinalControl and param(c.CP) == (CAM if wiring == "moved" else 0) and radar_disables(c.CP) == 0
  check = feed(c, SOURCES[wiring])
  assert check.writes == 0 and R.read_radar_scc_moved(c.params) == RadarSccKept(SELTOS, None, wiring == "moved")


def test_stock_with_openpilot_longitudinal_keeps_its_record_while_comma_has_the_radar_off(device, monkeypatch):
  # this vehicle decided stock; with the setting on comma disables the radar, so the next checks see nothing: the record stays
  device.put(R.PARAM, {"version": 1, "car": SELTOS, "vin": VIN_A, "moved": False, "hz": {}}, block=True)
  for _ in range(2):
    c, kw = start(monkeypatch, device, VIN_A, True)
    # KOVA kova_seltosfw_1224: no table in the record and none at these starts: rests. was: VIN_A, long, LONG, radar disabled
    assert kw == {"kova_radar_scc_moved": RadarSccKept(SELTOS, None, False)}
    assert not c.CP.openpilotLongitudinalControl and param(c.CP) == 0 and radar_disables(c.CP) == 0
    check = feed(c, {}, seconds=12.0)
    assert check.result == "unchanged" and check.writes == 0


@pytest.mark.parametrize("alpha_long", [False, True])
def test_another_cars_record_or_an_unknown_vin_is_no_check_of_this_seltos(device, monkeypatch, alpha_long):
  device.put(R.PARAM, {"version": 1, "car": "KIA_SORENTO", "moved": True, "hz": {}}, block=True)
  c, kw = start(monkeypatch, device, VIN_A, alpha_long)
  assert kw == {"kova_radar_scc_moved": True}  # the 12/07 value, as card passed it before
  assert not c.CP.openpilotLongitudinalControl and param(c.CP) == 0 and radar_disables(c.CP) == 0
  assert feed(c, MOVED).writes == 1  # the Seltos's own check replaces it
  for vin in (VIN_UNKNOWN, ""):
    device.put(R.PARAM, {"version": 1, "car": SELTOS, "vin": vin, "moved": True, "hz": {}}, block=True)
    c, kw = start(monkeypatch, device, vin, alpha_long)
    # KOVA kova_seltosfw_1224: card passes the kept table (none), not the VIN. was: RadarSccKept(SELTOS, vin, True)
    assert kw == {"kova_radar_scc_moved": RadarSccKept(SELTOS, None, True)}
    assert not c.CP.openpilotLongitudinalControl and not c.CP.flags & HyundaiFlags.CAMERA_SCC and param(c.CP) == 0


def test_a_seltos_record_changes_no_other_car():
  values = [R.read_radar_scc_moved(FakeParams({"version": 1, "car": SELTOS, "vin": VIN_A, "moved": moved, "hz": {}})) for moved in (True, False)]
  for platform, fp, alpha_long in itertools.product(sorted(map(str, CAR)), (can_fingerprint(), angle_fingerprint()), (False, True)):
    if platform == SELTOS:
      continue
    none = seltos_cp(VIN_A, alpha_long, False, fp, platform).to_bytes()
    for value in values:
      assert seltos_cp(VIN_A, alpha_long, value, fp, platform).to_bytes() == none, platform


# ***** (3) what ends it *****

def car_state(enabled=True, cancel=False, acc_faulted=False):
  CS = car.CarState.new_message()
  CS.gearShifter = "drive"
  CS.vEgo = 15.0
  CS.cruiseState.available = True
  CS.cruiseState.enabled = enabled
  CS.accFaulted = acc_faulted
  if cancel:
    be = CS.init("buttonEvents", 1)
    be[0].type = "cancel"
    be[0].pressed = True
  return CS.as_reader()


@pytest.mark.parametrize("alpha_long", [False, True])
@pytest.mark.parametrize("path", ["unconfirmed", "stock", "moved"])
def test_cancel_cruise_off_and_radar_lost_end_it(path, alpha_long):
  kept = {"unconfirmed": False, "stock": RadarSccKept(SELTOS, VIN_A, False), "moved": RadarSccKept(SELTOS, VIN_A, True)}[path]
  CP = seltos_cp(alpha_long=alpha_long, kept=kept)
  events = CarEvents(CP)
  CC = car.CarControl.new_message().as_reader()
  prev = car_state()
  names = events.update(car_state(cancel=True), prev, CC).names
  assert (EventName.buttonCancel in names) == CP.openpilotLongitudinalControl  # with openpilot longitudinal, as on every Hyundai
  names = events.update(car_state(enabled=False), prev, CC).names
  assert (EventName.pcmDisable in names) == CP.pcmCruise  # the stock cruise going off ends it
  assert EventName.accFaulted in events.update(car_state(acc_faulted=True), prev, CC).names
