"""KOVA kova_seltosfw_1224 (janpoo 2026-12-24 20:48:22 'C안으로해', 20:26:18 'VIN 앞으로도 쓰지마'): the Kia Seltos check, kovapilot
side (vehicle/radar_scc_check.py, card), with its record bound to the vehicle by the ECU answers (opendbc radar_scc_moved.py
car_fw_table) instead of the VIN.

- the record: fw (sha256) and fwCount of this start's carFw, no 'vin'; a change = moved / the car, or a known table that differs;
  no answers at a start keep the kept table (not overwritten with unknown); fw / fwCount read back, a malformed one = unknown.
- the starts (card + get_car): Cheol's record since 12/20 (moved, a clean window, a VIN of zeros, no table): the first start of
  the new code rests with the receive hint (as now), its check writes the table, the next start takes the moved path (openpilot
  longitudinal with the setting, CAMERA_SCC, panda param 8 + LONG, the 0.5 s radar watch) and keeps it; other answers (one byte,
  one ECU missing) rest with the hint until the check rewrote the table (an ECU missing once = two starts resting); the VIN
  changes nothing; the answers in another order are the same; a log reader of carParams gives the same table.
- the 12/07 cars and another car's start are as before.
KOVA: 셀토스 기록 = ECU 답 표(VIN 안 씀) · 옛 기록 → 첫 시동 쉼+수신 힌트 → 확인이 표 씀 → 다음 시동 콤마 가감속 · 다른 표·ECU 빠짐·모름.
"""
import copy
import itertools
from unittest import mock

import pytest
from opendbc.car import car_helpers, structs
from opendbc.car.hyundai.radar_scc_moved import FwTable, RadarSccKept, car_fw_table
from opendbc.car.hyundai.tests.test_radar_scc_seltosfw_1224 import CHEOL_FW, CHEOL_SHA256, changed, cheol_fw
from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.car.vin import VIN_UNKNOWN

from openpilot.cereal import log
from openpilot.kovapilot.tests.test_radar_scc_check_1207 import MOVED, STOCK, FakeParams, can_fingerprint, device, packets, run
from openpilot.kovapilot.tests.test_radar_scc_check_seltos_1220 import (CAM, LONG, SELTOS, VIN_A, VIN_B, BlockingParams, feed, param,
                                                                        radar_disables)
from openpilot.kovapilot.vehicle import radar_scc_check as R
from openpilot.selfdrive.car import card

assert device  # the card fixture of test_radar_scc_check_1207 (Params in a prefix, messaging stubbed)
VINS = (VIN_UNKNOWN, VIN_A, VIN_B)
TABLE = FwTable(CHEOL_SHA256, 10)
CLEAN_HZ = {"scc11": [0.0, 50.0], "scc12": [0.0, 50.0], "fca11": [0.0, 50.0]}
# Cheol's device KovaRadarSccCheck since 12/20 16:27 (parent 12/24 read-only copy): moved, a clean window, a VIN of zeros, no table
RECORD_1224 = {"version": 1, "car": SELTOS, "moved": True, "hz": CLEAN_HZ, "vin": VIN_UNKNOWN}


def bound(record, fw=TABLE):
  out = {k: v for k, v in record.items() if k != "vin"}
  return {**out, "fw": fw.sha256, "fwCount": fw.count}


def get_car_with(car_fw, vin, candidate, fp):
  """opendbc's get_car with the fingerprint of one start (candidate, VIN, its ECU answers); the keywords card gave it."""
  seen = []

  def get_car(can_recv, can_send, obd, alpha_long, is_release, cached_params=None, **kwargs):
    seen.append(kwargs)
    with mock.patch.object(car_helpers, "fingerprint", return_value=(candidate, copy.deepcopy(fp if fp is not None else can_fingerprint()),
                                                                     vin, list(car_fw), structs.CarParams.FingerprintSource.fw, True)):
      return car_helpers.get_car(can_recv, can_send, obd, alpha_long, is_release, cached_params, **kwargs)
  return get_car, seen


def cp_of(car_fw, vin=VIN_UNKNOWN, kept=False, alpha_long=False, candidate=SELTOS):
  return get_car_with(car_fw, vin, candidate, None)[0](lambda *a, **k: [], lambda m: None, lambda o: None, alpha_long, False,
                                                     kova_radar_scc_moved=kept).CP


def start(monkeypatch, device, car_fw, alpha_long, vin=VIN_UNKNOWN, candidate=SELTOS):
  device.put_bool("AlphaLongitudinalEnabled", alpha_long, block=True)
  get_car, seen = get_car_with(car_fw, vin, candidate, None)
  monkeypatch.setattr(card, "get_car", get_car)
  monkeypatch.setattr(card, "Params", BlockingParams)  # as test_radar_scc_check_seltos_1220: the next start follows at once
  c = card.Car()
  return c, seen[-1]["kova_radar_scc_moved"]


def assert_rests_with_hint(c):
  assert c.CP.flags & HyundaiFlags.CAMERA_SCC and param(c.CP) == CAM
  assert not c.CP.openpilotLongitudinalControl and c.CP.pcmCruise and c.CP.alphaLongitudinalAvailable
  assert radar_disables(c.CP) == 0


def assert_moved_path(c, alpha_long):
  assert c.CP.flags & HyundaiFlags.CAMERA_SCC and param(c.CP) == CAM | (LONG if alpha_long else 0)
  assert c.CP.openpilotLongitudinalControl == alpha_long and c.CP.pcmCruise == (not alpha_long)
  assert c.CP.alphaLongitudinalAvailable and radar_disables(c.CP) == 0
  assert (c.CI.CS.radar_signal_watch is not None) == alpha_long  # the 0.5 s radar watch with openpilot longitudinal


# ***** the record *****

@pytest.mark.parametrize("vin", VINS)
@pytest.mark.parametrize("sources,result", [(MOVED, "moved"), (STOCK, "stock")])
def test_the_record_keeps_the_table_not_the_vin(sources, result, vin):
  params = FakeParams()
  check = R.RadarSccCheck(cp_of(cheol_fw(), vin), params)
  run(check, packets(0.0, 5.0, sources))
  assert check.result == result and len(params.puts) == 1
  key, record = params.puts[0]
  assert key == R.PARAM and "vin" not in record
  assert record["fw"] == CHEOL_SHA256 and record["fwCount"] == 10
  assert set(record) == {"version", "car", "moved", "hz", "fw", "fwCount"} and record["moved"] == (result == "moved")
  got = R.read_radar_scc_moved(params)
  assert got == RadarSccKept(SELTOS, TABLE, result == "moved") and got.rx_clean == (result == "moved")


@pytest.mark.parametrize("saved,car_fw,writes,fw", [
  (bound(RECORD_1224), cheol_fw(), 0, TABLE),  # the same table: no write
  (bound(RECORD_1224), cheol_fw(order=range(9, -1, -1)), 0, TABLE),  # another order: the same table
  (bound(RECORD_1224), changed(2, 7, CHEOL_FW[2][7][:-2] + "21"), 1, None),  # another answer: a change
  (bound(RECORD_1224), cheol_fw(CHEOL_FW[:-1]), 1, None),  # an ECU missing: a change
  (bound(RECORD_1224), [], 0, TABLE),  # no answers: the kept table stays
  (RECORD_1224, cheol_fw(), 1, TABLE),  # the old record (a VIN, no table): the first check writes it
  (RECORD_1224, [], 0, None),  # ... not at a start without answers
  ({**bound(RECORD_1224), "moved": False}, [], 1, TABLE),  # the wiring changed without answers: the table goes with it
  (None, [], 1, None),
])
def test_once_per_change_of_the_table(saved, car_fw, writes, fw):
  params = FakeParams(saved)
  check = R.RadarSccCheck(cp_of(car_fw), params)
  run(check, packets(0.0, 5.0, MOVED))
  assert check.result == "moved" and len(params.puts) == writes
  kept = R.read_radar_scc_moved(params)
  if writes:
    record = params.puts[0][1]
    assert "vin" not in record
    want = car_fw_table(car_fw) or fw
    assert R.saved_fw(record) == want
    assert kept == RadarSccKept(SELTOS, want, True)
  else:
    assert kept == RadarSccKept(SELTOS, fw, True)


@pytest.mark.parametrize("fw,count,ok", [
  (CHEOL_SHA256, 10, True),
  (CHEOL_SHA256, 1, True),
  (CHEOL_SHA256.upper(), 10, False),
  (CHEOL_SHA256[:-1], 10, False),
  (CHEOL_SHA256 + "0", 10, False),
  ("z" * 64, 10, False),
  (7, 10, False),
  (None, 10, False),
  (CHEOL_SHA256, 0, False),
  (CHEOL_SHA256, -1, False),
  (CHEOL_SHA256, True, False),
  (CHEOL_SHA256, "10", False),
  (CHEOL_SHA256, 10.0, False),
  (CHEOL_SHA256, None, False),
])
def test_read_the_kept_table(fw, count, ok):
  saved = {"version": 1, "car": SELTOS, "moved": True, "hz": CLEAN_HZ, "fw": fw, "fwCount": count}
  want = FwTable(fw, count) if ok else None
  assert R.saved_fw(saved) == want
  got = R.read_radar_scc_moved(FakeParams(saved))
  assert got == RadarSccKept(SELTOS, want, True) and got.rx_clean
  assert R.saved_fw({k: v for k, v in saved.items() if k not in ("fw", "fwCount")}) is None
  assert R.saved_fw(None) is None and R.saved_fw("fw") is None


def test_a_log_reader_of_carparams_gives_the_same_table():
  CP = cp_of(cheol_fw(order=[5, 3, 1, 0, 2, 4, 9, 8, 6, 7]))
  assert car_fw_table(CP.carFw) == TABLE
  ev = log.Event.new_message()
  ev.carParams = CP
  with log.Event.from_bytes(ev.to_bytes()) as logged:  # the carParams event of an rlog
    assert car_fw_table(logged.carParams.carFw) == TABLE


# ***** the starts *****

@pytest.mark.parametrize("alpha_long", [False, True])
def test_cheols_record_rests_once_then_the_next_starts_take_the_moved_path(device, monkeypatch, alpha_long):
  device.put(R.PARAM, RECORD_1224, block=True)
  # the first start of this code: the old record has no table (rests, the receive hint as now)
  c, kw = start(monkeypatch, device, cheol_fw(), alpha_long)
  assert kw == RadarSccKept(SELTOS, None, True) and kw.rx_clean
  assert_rests_with_hint(c)
  check = feed(c, MOVED)
  assert check.result == "moved" and check.writes == 1
  assert R.read_saved(c.params) == bound(RECORD_1224)
  # the next starts (the answers in any order): this vehicle's moved path, no more writes
  for order in ([9, 8, 7, 6, 5, 4, 3, 2, 1, 0], None):
    c, kw = start(monkeypatch, device, cheol_fw(order=order), alpha_long)
    assert kw == RadarSccKept(SELTOS, TABLE, True)
    assert_moved_path(c, alpha_long)
    check = feed(c, MOVED)
    assert check.result == "moved" and check.writes == 0


@pytest.mark.parametrize("name", ["one_byte", "one_missing", "none"])
def test_other_answers_rest_until_the_check_rewrote_them(device, monkeypatch, name):
  other = {"one_byte": changed(1, 7, CHEOL_FW[1][7][:-2] + "21"), "one_missing": cheol_fw(CHEOL_FW[1:]), "none": []}[name]
  device.put(R.PARAM, bound(RECORD_1224), block=True)
  c, kw = start(monkeypatch, device, other, True)
  assert kw == RadarSccKept(SELTOS, TABLE, True)
  assert_rests_with_hint(c)
  check = feed(c, MOVED)
  if name == "none":
    # no answers: nothing to bind, the kept table stays, the next start with Cheol's answers is this vehicle's again
    assert check.writes == 0 and R.read_saved(c.params) == bound(RECORD_1224)
    c, _ = start(monkeypatch, device, cheol_fw(), True)
    assert_moved_path(c, True)
    return
  assert check.writes == 1 and R.saved_fw(R.read_saved(c.params)) == car_fw_table(other)
  c, _ = start(monkeypatch, device, other, True)
  assert_moved_path(c, True)


def test_an_ecu_missing_at_one_start_rests_that_start_and_the_next(device, monkeypatch):
  device.put(R.PARAM, bound(RECORD_1224), block=True)
  rests = []
  for answers in (cheol_fw(CHEOL_FW[:-1]), cheol_fw(), cheol_fw(), cheol_fw()):
    c, _ = start(monkeypatch, device, answers, True)
    rests.append(not c.CP.openpilotLongitudinalControl)
    feed(c, MOVED)
  assert rests == [True, True, False, False]


def test_no_answers_keep_the_table_through_a_wiring_change(device, monkeypatch):
  device.put(R.PARAM, bound(RECORD_1224), block=True)
  c, _ = start(monkeypatch, device, [], True)
  assert feed(c, STOCK).writes == 1
  saved = R.read_saved(c.params)
  assert saved["moved"] is False and R.saved_fw(saved) == TABLE and "vin" not in saved
  # this vehicle's stock check now: as before (openpilot longitudinal with the setting, the radar disabled)
  c, kw = start(monkeypatch, device, cheol_fw(), True)
  assert kw == RadarSccKept(SELTOS, TABLE, False)
  assert c.CP.openpilotLongitudinalControl and param(c.CP) == LONG and not c.CP.flags & HyundaiFlags.CAMERA_SCC
  assert radar_disables(c.CP) == 1


def test_the_vin_changes_nothing(device, monkeypatch):
  seen = []
  for vin in VINS:
    device.put(R.PARAM, RECORD_1224, block=True)
    steps = []
    for _ in range(2):
      c, kw = start(monkeypatch, device, cheol_fw(), True, vin)
      steps.append((kw, int(c.CP.flags), param(c.CP), c.CP.openpilotLongitudinalControl, feed(c, MOVED).writes))
    steps.append(R.read_saved(c.params))
    seen.append(steps)
  assert seen[0] == seen[1] == seen[2]
  assert [s[3] for s in seen[0][:2]] == [False, True] and "vin" not in seen[0][2]


def test_the_1207_cars_and_another_cars_start_as_before(device, monkeypatch):
  # a Sorento record: the 12/07 True as card passed it, and its check writes no table (not a bound car)
  device.put(R.PARAM, {"version": 1, "car": "KIA_SORENTO", "moved": True, "hz": CLEAN_HZ}, block=True)
  assert R.read_radar_scc_moved(device) is True
  params = FakeParams()
  check = R.RadarSccCheck(cp_of(cheol_fw(), candidate="KIA_SORENTO"), params)
  run(check, packets(0.0, 5.0, MOVED))
  assert check.result == "moved" and len(params.puts) == 1 and set(params.puts[0][1]) == {"version", "car", "moved", "hz"}
  # a Seltos record with a table at another car's start changes nothing
  for platform, alpha_long in itertools.product(("KIA_SORENTO", "HYUNDAI_SONATA", "KIA_CEED"), (False, True)):
    none = cp_of(cheol_fw(), alpha_long=alpha_long, candidate=platform).to_bytes()
    for kept in (RadarSccKept(SELTOS, TABLE, True, rx_clean=True), RadarSccKept(SELTOS, TABLE, False)):
      assert cp_of(cheol_fw(), alpha_long=alpha_long, kept=kept, candidate=platform).to_bytes() == none, platform
