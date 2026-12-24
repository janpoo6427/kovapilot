"""KOVA kova_seltos_buscache_1220 (janpoo 2026-12-20 17:22 '설정이나 vin 없이 각 버스를 읽어', 17:54 '확인되면 저장하고 다음
시동때도 써서 오류없이 시동되게 해야지. 만약 차량이 바꼈거나 재설치해서 CAN 오류가 난다면 다시 체크하면되고'), kovapilot side
(vehicle/radar_scc_check.py, card) with opendbc hyundai/radar_scc_moved.py SccRxHint.

- the record card passes tells whether its own decision window was a clean bus 2 pattern (clean_moved_window: SCC11/SCC12
  40-60 Hz on bus 2 and none on bus 0, FCA11 40-60 Hz on bus 2); a broken or other record is as before.
- a Seltos whose VIN is unknown: the first start (no record) reads bus 0 and its check writes the moved result; the next start
  reads bus 2 (camera SCC receive path only: no LONG, no radar disable, openpilot longitudinal rests, the setting stays).
- a wrong record (another car, a reinstall): the hint is taken, the check of that start writes the stock result once, the
  next start reads bus 0. An unclear wiring writes nothing. A known VIN that differs is another vehicle (as before); a VIN
  read later gets this vehicle's own record from the same check.
KOVA: VIN 모를 때 저장된 개조 확인값 = 다음 시동 수신 경로(버스 2)만, 틀리면 그 시동 확인이 고쳐 씀, 애매하면 안 씀.
"""
import pytest

from opendbc.car.hyundai.radar_scc_moved import RadarSccKept
from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.car.vin import VIN_UNKNOWN

from openpilot.kovapilot.tests.test_radar_scc_check_1207 import COPIES, JOINED, MOVED, NO_FCA, STOCK, FakeParams, device
from openpilot.kovapilot.tests.test_radar_scc_check_seltos_1220 import (CAM, LONG, SELTOS, VIN_A, VIN_B, feed, param, radar_disables,
                                                                        start)
from openpilot.kovapilot.vehicle import radar_scc_check as R

assert device  # the card fixture of test_radar_scc_check_1207 (Params in a prefix, messaging stubbed)
CLEAN_HZ = {"scc11": [0.0, 50.0], "scc12": [0.0, 50.0], "fca11": [0.0, 50.0]}
# the record a rewired Seltos with an unknown VIN kept on 12/20 (its device's KovaRadarSccCheck, read-only copy)
RECORD_1220 = {"version": 1, "car": SELTOS, "moved": True, "hz": CLEAN_HZ, "vin": VIN_UNKNOWN}


def rec(**hz):
  return {**RECORD_1220, "hz": {**CLEAN_HZ, **hz}}


@pytest.mark.parametrize("saved,clean", [
  (RECORD_1220, True),
  (rec(fca11=[3.0, 50.0]), True),  # FCA11 on bus 0 is not looked at (the observer's rule)
  (rec(fca11=[0.0, 40.0], scc11=[0.0, 60.0]), True),  # the band's ends
  (rec(scc11=[0, 50]), True),  # whole numbers are numbers too
  (rec(scc11=[0.5, 50.0]), False),  # one SCC11 frame on bus 0 in the window
  (rec(scc12=[0.5, 50.0]), False),
  (rec(scc11=[0.0, 39.5]), False),
  (rec(scc12=[0.0, 60.5]), False),
  (rec(fca11=[0.0, 39.5]), False),
  (rec(fca11=[0.0, 0.0]), False),
  (rec(scc11="0,50"), False),
  (rec(scc11=[False, True]), False),
  (rec(scc11=[0.0, 50.0, 1.0]), False),
  (rec(scc11=[None, 50.0]), False),
  (rec(scc11=[float("nan"), 50.0]), False),
  ({**RECORD_1220, "moved": False}, False),
  ({**RECORD_1220, "hz": {}}, False),
  ({**RECORD_1220, "hz": None}, False),
  ({k: v for k, v in RECORD_1220.items() if k != "hz"}, False),
  (None, False),
  ("moved", False),
])
def test_clean_moved_window(saved, clean):
  assert R.clean_moved_window(saved) is clean


def test_read_what_card_passes_with_rx_clean():
  value = R.read_radar_scc_moved(FakeParams(RECORD_1220))
  # KOVA kova_seltosfw_1224: the kept table (none in this record), not the VIN. was: RadarSccKept(SELTOS, VIN_UNKNOWN, True)
  assert value == RadarSccKept(SELTOS, None, True) and value.rx_clean
  for saved in ({**RECORD_1220, "hz": {}}, {**RECORD_1220, "moved": False}, rec(scc11=[0.5, 50.0])):
    value = R.read_radar_scc_moved(FakeParams(saved))
    assert isinstance(value, RadarSccKept) and not value.rx_clean
  # broken or other forms: as before (no record, or the 12/07 value)
  for saved in ({**RECORD_1220, "version": 2}, {**RECORD_1220, "moved": "true"}, "garbage", [1], None):
    assert R.read_radar_scc_moved(FakeParams(saved)) is False
  assert R.read_radar_scc_moved(FakeParams(raises=True)) is False
  assert R.read_radar_scc_moved(FakeParams({**RECORD_1220, "car": "KIA_SORENTO"})) is True


@pytest.mark.parametrize("alpha_long", [False, True])
def test_unknown_vin_first_start_decides_the_next_start_reads_bus_2(device, monkeypatch, alpha_long):
  # first start, no record: bus 0 (the CAN error of a rewired car), its check writes the moved result once
  c, kw = start(monkeypatch, device, VIN_UNKNOWN, alpha_long)
  assert kw == {"kova_radar_scc_moved": False}
  assert param(c.CP) == 0 and not c.CP.flags & HyundaiFlags.CAMERA_SCC and not c.CP.openpilotLongitudinalControl
  check = feed(c, MOVED)
  assert check.result == "moved" and check.writes == 1 and c.radar_scc_check is None
  # KOVA kova_seltosfw_1224: no "vin" in the record (and no ECU answers at these starts: no table). was: {**RECORD_1220, "hz": CLEAN_HZ}
  assert R.read_saved(c.params) == {**{k: v for k, v in RECORD_1220.items() if k != "vin"}, "hz": CLEAN_HZ}
  # next start, the VIN still unknown: the receive path only
  for _ in range(2):
    c, kw = start(monkeypatch, device, VIN_UNKNOWN, alpha_long)
    # KOVA kova_seltosfw_1224: was RadarSccKept(SELTOS, VIN_UNKNOWN, True)
    assert kw == {"kova_radar_scc_moved": RadarSccKept(SELTOS, None, True)} and kw["kova_radar_scc_moved"].rx_clean
    assert c.CP.flags & HyundaiFlags.CAMERA_SCC and param(c.CP) == CAM
    assert not c.CP.openpilotLongitudinalControl and c.CP.pcmCruise and c.CP.alphaLongitudinalAvailable
    assert radar_disables(c.CP) == 0
    check = feed(c, MOVED)
    assert check.result == "moved" and check.writes == 0 and c.radar_scc_check is None  # same record: no write, no retry


def test_a_wrong_record_shows_and_is_rewritten_at_that_start(device, monkeypatch):
  device.put(R.PARAM, RECORD_1220, block=True)
  c, _ = start(monkeypatch, device, VIN_UNKNOWN, True)
  assert param(c.CP) == CAM and not c.CP.openpilotLongitudinalControl  # the hint is taken (no LONG)
  check = feed(c, STOCK)  # but the radar is on bus 0 (another car, a reinstall)
  assert check.result == "stock" and check.writes == 1 and c.radar_scc_check is None
  # KOVA kova_seltosfw_1224: was RadarSccKept(SELTOS, VIN_UNKNOWN, False)
  assert R.read_radar_scc_moved(c.params) == RadarSccKept(SELTOS, None, False)
  c, kw = start(monkeypatch, device, VIN_UNKNOWN, True)
  assert not kw["kova_radar_scc_moved"].rx_clean
  assert param(c.CP) == 0 and not c.CP.flags & HyundaiFlags.CAMERA_SCC and not c.CP.openpilotLongitudinalControl


@pytest.mark.parametrize("sources", [JOINED, NO_FCA, COPIES, {}])
def test_an_unclear_wiring_writes_nothing(device, monkeypatch, sources):
  device.put(R.PARAM, RECORD_1220, block=True)
  c, _ = start(monkeypatch, device, VIN_UNKNOWN, False)
  check = feed(c, sources, seconds=12.0)
  assert check.result == "unchanged" and check.writes == 0
  assert R.read_saved(c.params) == RECORD_1220


def test_vins(device, monkeypatch):
  # measured with the VIN unknown, read now: the receive path at this start, its check then keeps this VIN
  device.put(R.PARAM, RECORD_1220, block=True)
  c, _ = start(monkeypatch, device, VIN_A, True)
  assert param(c.CP) == CAM and not c.CP.openpilotLongitudinalControl
  # KOVA kova_seltosfw_1224 (janpoo 12/24 20:48:22 'C안으로해'): a VIN read now is no change and these starts have no ECU answers
  # (no table): no write, the next starts keep the receive path only, another VIN too. was: writes 1, RadarSccKept(SELTOS,
  # VIN_A, True) with long and CAM|LONG, VIN_B param 0 without CAMERA_SCC
  assert feed(c, MOVED).writes == 0
  c, kw = start(monkeypatch, device, VIN_A, True)
  assert kw == {"kova_radar_scc_moved": RadarSccKept(SELTOS, None, True)}
  assert not c.CP.openpilotLongitudinalControl and param(c.CP) == CAM and not param(c.CP) & LONG
  # another known VIN: the same receive path
  c, _ = start(monkeypatch, device, VIN_B, True)
  assert param(c.CP) == CAM and c.CP.flags & HyundaiFlags.CAMERA_SCC and not c.CP.openpilotLongitudinalControl
  # this VIN's record at a start whose VIN read failed: the receive path only
  device.put(R.PARAM, {**RECORD_1220, "vin": VIN_A}, block=True)
  c, _ = start(monkeypatch, device, VIN_UNKNOWN, True)
  assert param(c.CP) == CAM and not c.CP.openpilotLongitudinalControl
