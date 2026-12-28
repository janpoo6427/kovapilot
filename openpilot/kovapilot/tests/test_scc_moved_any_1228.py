"""KOVA kova_palimoved_1228 (janpoo 2026-12-28 14:31:34 글 1586979908402544641 '1. A 2. B 3.A 배선 개조됨', 15:15:10 글 1586990878914912349
'A 근데 차량을 한정짓지마, 이후 더 많은 차량이 같은 구조일 수 잇어', 17:16:40 글 1587021454765989939 'A'): the kovapilot side of the
structure rule (opendbc radar_scc_moved.py BOUND_CARS) and the "Restart the Car" of a newly kept move (engagement/radar_restart.py).

- the cars checked: radar_scc_check follows opendbc's rule (every rule platform at its CAN starts; the 12/07 cars and the rest as before).
- a stock wired rule car (the Sonata, the Palisade) through card + get_car + the check, the setting on: the first start (no record) rests
  openpilot longitudinal (the radar on: the check sees SCC 50 Hz on bus 0 and keeps 'stock' with this start's table); the next start takes
  openpilot longitudinal (the radar disabled at init, before the car safety mode, so the check sees no radar SCC - comma's own sends only -
  and the record stays); the third start too: no start resting by turns.
- a moved rule car (the Palisade, the Seltos) and a 12/07 car (the Sorento): the first start's check keeps 'moved' -> "Restart the Car" at that
  start only; the next start (the record as it is) none; a 'stock' record, no change or no result: none.
- the ECU answer table flutter (measured, the behaviour as it is): starts T -> T' (one entry missing) -> T -> T and T -> no answers -> T -> T
  of the stock wired Sonata and Palisade and the moved Palisade: openpilot longitudinal per start, the kept table, "Restart the Car".
- selfdrived's reading: one read at its start, then one a second until this start's check wrote, at most 30 s after panda took the car
  safety mode (150 s without it), then none; a passive or another brand's start reads nothing; the time of one read; the alerts' text.
KOVA: 확인 대상 = opendbc 구조 규칙 · 순정 배선 규칙 차 셋째 시동까지 번갈아 쉼 0 · '옮겨짐' 새로 저장한 시동만 Restart · ECU 답 표 흔들림 표 · 읽기 횟수·시간.
"""
import ast
import copy
import itertools
import time
from pathlib import Path
from types import SimpleNamespace

import pytest
from opendbc.car.hyundai.radar_scc_moved import BOUND_CARS, car_fw_table, radar_scc_check_candidate
from opendbc.car.hyundai.tests.test_canfd_angle_capability import angle_fingerprint
from opendbc.car.hyundai.tests.test_hyundai_scc_moved_any_1228 import PALISADE_SHAPE, palisade_fw
from opendbc.car.hyundai.tests.test_radar_scc_moved_1207 import RANGE_A
from opendbc.car.hyundai.tests.test_radar_scc_seltosfw_1224 import CHEOL_FW, cheol_fw
from opendbc.car.hyundai.values import CAR
from opendbc.car.vin import VIN_UNKNOWN

from openpilot.cereal import log
from openpilot.kovapilot.engagement import radar_restart as RR
from openpilot.kovapilot.tests.test_radar_scc_check_1207 import (CAR_MODE, ELM327, FCA11, MOVED, SCC11, SCC12, STOCK, can_fingerprint, cp_of,
                                                                 device)
from openpilot.kovapilot.tests.test_radar_scc_check_seltos_1220 import BlockingParams, feed, radar_disables
from openpilot.kovapilot.tests.test_radar_scc_check_seltosfw_1224 import get_car_with
from openpilot.kovapilot.vehicle import radar_scc_check as R
from openpilot.selfdrive.car import card
from openpilot.selfdrive.selfdrived import selfdrived as selfdrived_module
from openpilot.selfdrive.selfdrived.events import EVENTS, ET, Alert, Events

assert device  # the card fixture of test_radar_scc_check_1207 (Params in a prefix, messaging stubbed)
EN = log.OnroadEvent.EventName
SONATA, PALISADE, SELTOS, SORENTO = str(CAR.HYUNDAI_SONATA), str(CAR.HYUNDAI_PALISADE), str(CAR.KIA_SELTOS), str(CAR.KIA_SORENTO)
# comma's own SCC11 / SCC12 / FCA11 with openpilot longitudinal (panda's echo of its sends, src 128): not counted
OWN = {(SCC11, 128): 50, (SCC12, 128): 50, (FCA11, 128): 50}
SM = {"pandaStates": CAR_MODE}
SM_ELM = {"pandaStates": ELM327}
STOCK_HZ = {"scc11": [50.0, 0.0], "scc12": [50.0, 0.0], "fca11": [50.0, 0.0]}
MOVED_HZ = {"scc11": [0.0, 50.0], "scc12": [0.0, 50.0], "fca11": [0.0, 50.0]}
STEPS = RR.CAR_MODE_STEPS + 2 * RR.READ_EVERY  # selfdrived steps of a start here: past its last read


def answers(car, name):
  """This start's ECU answers: T (10), T' (one entry missing, 9), none."""
  full = list(palisade_fw()) if car == PALISADE else cheol_fw()
  return {"T": full, "T'": (palisade_fw(entries=PALISADE_SHAPE[1:]) if car == PALISADE else cheol_fw(CHEOL_FW[1:])), "none": []}[name]


def label(car, saved):
  fw = R.saved_fw(saved)
  if fw is None:
    return None
  return next((name for name in ("T", "T'") if car_fw_table(answers(car, name)) == fw), fw.sha256[:8])


def a_start(monkeypatch, device, car, car_fw, wiring, alpha_long=True):
  """One start: card (get_car with this car and ECU answers), selfdrived's RadarRestart made at its start, the check fed with what the buses
  carry at that start (stock wired: the radar on bus 0 unless openpilot longitudinal disabled it at init; moved: the radar on bus 2), then the
  selfdrived steps of 32 s. The row: openpilot longitudinal, radar disables at init, the check result and writes, the kept table, restart,
  reading left."""
  device.put_bool("AlphaLongitudinalEnabled", alpha_long, block=True)
  get_car, _ = get_car_with(car_fw, VIN_UNKNOWN, car, None)
  monkeypatch.setattr(card, "get_car", get_car)
  monkeypatch.setattr(card, "Params", BlockingParams)  # as test_radar_scc_check_seltos_1220: the next start follows at once
  c = card.Car()
  restart = RR.RadarRestart(c.CP, device)
  long = c.CP.openpilotLongitudinalControl
  sources = MOVED if wiring == "moved" else (OWN if long else STOCK)
  check = feed(c, sources, seconds=10.5)
  shown = [restart.update(SM) for _ in range(STEPS)]
  assert shown == sorted(shown)  # once shown, to the end of the start
  return {"long": long, "radar_off": radar_disables(c.CP), "result": check.result, "writes": check.writes,
          "table": label(car, R.read_saved(device)), "restart": shown[-1], "reading": restart.reading}


def record(car, wiring, fw=None):
  out = {"version": 1, "car": car, "moved": wiring == "moved", "hz": MOVED_HZ if wiring == "moved" else STOCK_HZ}
  if fw is not None:
    out.update(fw=fw.sha256, fwCount=fw.count)
  return out


# ***** the cars checked *****

def test_the_cars_checked_follow_the_rule():
  for platform, fp, alpha_long in itertools.product(sorted(CAR, key=str), (can_fingerprint(), angle_fingerprint()), (False, True)):
    CP = cp_of(platform, fp, alpha_long)
    assert R.radar_scc_check_supported(CP) == (str(CP.safetyConfigs[-1].safetyModel) == "hyundai" and not CP.passive and
                                               radar_scc_check_candidate(CP.flags, CP.carFingerprint)), platform
  checked = {str(p) for p in CAR if R.radar_scc_check_supported(cp_of(p))}
  assert BOUND_CARS <= checked and RANGE_A <= checked and checked == BOUND_CARS | RANGE_A
  assert R.BOUND_CARS is BOUND_CARS and RR.PARAM == R.PARAM and RR.VERSION == R.VERSION


# ***** a stock wired rule car: no start resting by turns *****

@pytest.mark.parametrize("car", [SONATA, PALISADE])
def test_a_stock_wired_rule_car_rests_once_then_takes_openpilot_longitudinal(device, monkeypatch, car):
  rows = [a_start(monkeypatch, device, car, answers(car, "T"), "stock") for _ in range(3)]
  assert [(r["long"], r["radar_off"], r["result"], r["writes"], r["table"], r["restart"]) for r in rows] == [
    (False, 0, "stock", 1, "T", False),       # no record: rests, the radar on, its check keeps 'stock' with this table
    (True, 1, "unchanged", 0, "T", False),    # this vehicle's stock check: openpilot longitudinal, the radar off -> no radar SCC seen
    (True, 1, "unchanged", 0, "T", False),    # the record as it is: openpilot longitudinal again
  ]
  assert not any(r["reading"] for r in rows)


@pytest.mark.parametrize("car", [SONATA, PALISADE])
def test_the_setting_off_keeps_the_record_and_rests_nothing_more(device, monkeypatch, car):
  rows = [a_start(monkeypatch, device, car, answers(car, "T"), "stock", alpha_long=False) for _ in range(3)]
  assert [(r["long"], r["result"], r["writes"], r["table"], r["restart"]) for r in rows] == \
    [(False, "stock", 1, "T", False)] + [(False, "stock", 0, "T", False)] * 2


# ***** "Restart the Car": the start that newly kept 'moved' only *****

@pytest.mark.parametrize("car", [PALISADE, SELTOS, SORENTO])
def test_restart_at_the_start_that_newly_kept_moved_only(device, monkeypatch, car):
  fw = answers(car, "T") if car != SORENTO else cheol_fw()
  rows = [a_start(monkeypatch, device, car, fw, "moved") for _ in range(3)]
  assert [(r["result"], r["writes"], r["restart"]) for r in rows] == [("moved", 1, True), ("moved", 0, False), ("moved", 0, False)]
  # the moved path from the next start (openpilot longitudinal with the setting, no radar disable)
  assert [(r["long"], r["radar_off"]) for r in rows] == [(False, 0), (True, 0), (True, 0)]
  assert rows[0]["table"] == (None if car == SORENTO else "T")  # a 12/07 record keeps no table


@pytest.mark.parametrize("sources,saved,restart", [
  (STOCK, None, False),                              # 'stock' newly kept: no restart
  (STOCK, "moved", False),                           # moved -> stock: no restart
  (MOVED, "stock", True),                            # stock -> moved: restart
  ({}, None, False), ({}, "moved", False),           # no result (nothing on the buses): the record as it is
  ({(SCC11, 0): 50, (SCC12, 0): 50, (SCC11, 2): 50, (SCC12, 2): 50, (FCA11, 2): 50}, "stock", False),  # both buses: no result
])
def test_no_restart_otherwise(device, monkeypatch, sources, saved, restart):
  fw = cheol_fw()
  if saved is not None:
    device.put(R.PARAM, record(SONATA, saved, car_fw_table(fw)), block=True)
  device.put_bool("AlphaLongitudinalEnabled", False, block=True)
  get_car, _ = get_car_with(fw, VIN_UNKNOWN, SONATA, None)
  monkeypatch.setattr(card, "get_car", get_car)
  monkeypatch.setattr(card, "Params", BlockingParams)
  c = card.Car()
  rr = RR.RadarRestart(c.CP, device)
  feed(c, sources, seconds=10.5)
  assert [rr.update(SM) for _ in range(STEPS)][-1] is restart


# ***** the ECU answer table flutter (measured: the behaviour as it is) *****

FLUTTER = {
  # (car, wiring, starts): [(openpilot longitudinal, the kept table after its check, "Restart the Car")] per start, the setting on
  (SONATA, "stock", ("T", "T'", "T", "T")): [(True, "T", False), (False, "T'", False), (False, "T", False), (True, "T", False)],
  (SONATA, "stock", ("T", "none", "T", "T")): [(True, "T", False), (False, "T", False), (True, "T", False), (True, "T", False)],
  (PALISADE, "stock", ("T", "T'", "T", "T")): [(True, "T", False), (False, "T'", False), (False, "T", False), (True, "T", False)],
  (PALISADE, "stock", ("T", "none", "T", "T")): [(True, "T", False), (False, "T", False), (True, "T", False), (True, "T", False)],
  (PALISADE, "moved", ("T", "T'", "T", "T")): [(True, "T", False), (False, "T'", True), (False, "T", True), (True, "T", False)],
  (PALISADE, "moved", ("T", "none", "T", "T")): [(True, "T", False), (False, "T", False), (True, "T", False), (True, "T", False)],
}


@pytest.mark.parametrize("key", list(FLUTTER), ids=lambda k: f"{k[0]}-{k[1]}-{'-'.join(k[2])}")
def test_the_ecu_answer_table_flutter(device, monkeypatch, key):
  car, wiring, starts = key
  device.put(R.PARAM, record(car, wiring, car_fw_table(answers(car, "T"))), block=True)  # its check kept T (the state before)
  rows = [a_start(monkeypatch, device, car, answers(car, name), wiring) for name in starts]
  assert [(r["long"], r["table"], r["restart"]) for r in rows] == FLUTTER[key]


# ***** selfdrived's reading *****

class CountingParams:
  def __init__(self, data=None):
    self.data, self.gets = data, 0

  def get(self, key, **kwargs):
    self.gets += 1
    return copy.deepcopy(self.data) if key == RR.PARAM else None


def test_reads_once_a_second_until_the_record_changed_or_30_s_after_the_car_mode():
  CP = cp_of(CAR.HYUNDAI_SONATA, alpha_long=True)
  # no change: at its start, then steps 100 .. 3100 (the car mode seen at the first read), then never
  p = CountingParams(record(SONATA, "stock"))
  rr = RR.RadarRestart(CP, p)
  assert p.gets == 1
  assert not any(rr.update(SM) for _ in range(10 * RR.CAR_MODE_STEPS)) and p.gets == 1 + 31 == rr.reads and not rr.reading
  # without the car mode: 150 s
  p = CountingParams(None)
  rr = RR.RadarRestart(CP, p)
  assert not any(rr.update(SM_ELM) for _ in range(2 * RR.NO_CAR_MODE_STEPS)) and p.gets == 1 + 150 and not rr.reading
  # the record changed between two reads: the next read sees it and is the last
  p = CountingParams(None)
  rr = RR.RadarRestart(CP, p)
  shown = []
  for step in range(1, 1000):
    if step == 250:
      p.data = record(SONATA, "moved")
    shown.append(rr.update(SM))
  assert p.gets == 1 + 3 and shown.index(True) == 299 and all(shown[299:]) and not rr.reading
  # another car's 'moved' (a record of another platform): no restart
  p = CountingParams(None)
  rr = RR.RadarRestart(CP, p)
  p.data = record(SELTOS, "moved")
  assert not any(rr.update(SM) for _ in range(500)) and p.gets == 2


def test_no_reading_on_a_passive_or_another_brands_start():
  CP = cp_of(CAR.HYUNDAI_SONATA)
  CP.passive = True
  for cp in (CP, SimpleNamespace(carFingerprint="TOYOTA_RAV4", brand="toyota", passive=False,
                                 safetyConfigs=[SimpleNamespace(safetyModel="toyota")])):
    p = CountingParams(record(SONATA, "moved"))
    rr = RR.RadarRestart(cp, p)
    assert not any(rr.update(SM) for _ in range(1000)) and p.gets == 0 and rr.reads == 0


def test_the_time_of_one_read(device):
  device.put(R.PARAM, record(PALISADE, "moved", car_fw_table(palisade_fw())), block=True)
  times = []
  for _ in range(300):
    t0 = time.perf_counter()
    assert RR.read_record(device)["moved"] is True
    times.append(time.perf_counter() - t0)
  times.sort()
  print(f"kova_palimoved_1228 read_record: median {times[150] * 1e6:.0f} us, max {times[-1] * 1e6:.0f} us (300 reads)")
  assert times[150] < 1e-3  # one read a second at most, far under a 10 ms selfdrived step


# ***** the alerts *****

def alerts_of(*names, types=(ET.PERMANENT,)):
  events = Events()
  for name in names:
    for et in types:
      if et in EVENTS[name]:
        assert isinstance(EVENTS[name][et], Alert)  # fixed alerts (no callback)
    events.add(name)
  return events.create_alerts(list(types))


def test_the_alerts_canError_and_commaPreparing_only():
  types = (ET.PERMANENT, ET.NO_ENTRY, ET.IMMEDIATE_DISABLE)
  alerts = alerts_of(EN.canError, EN.commaPreparing, EN.kovaSettingsNotApplied, EN.startup, types=types)
  before = [(a.alert_type, a.alert_text_1, a.alert_text_2) for a in alerts]
  out = RR.restart_alerts(alerts)
  assert len(out) == len(alerts) and {a.alert_type.split("/")[0] for a in alerts} >= {"canError", "commaPreparing"}
  for a, b in zip(alerts, out, strict=True):
    if a.alert_type.split("/")[0] in ("canError", "commaPreparing"):
      assert b is not a and RR.RESTART_TEXT in (b.alert_text_1, b.alert_text_2)
      assert {a.alert_text_1, a.alert_text_2} - {b.alert_text_1, b.alert_text_2} <= {"Unknown Vehicle Variant", "Getting Ready"}
      assert (b.alert_size, b.alert_status, b.priority, b.audible_alert, b.visual_alert, b.duration, b.creation_delay, b.alert_type,
              b.event_type) == (a.alert_size, a.alert_status, a.priority, a.audible_alert, a.visual_alert, a.duration, a.creation_delay,
                                a.alert_type, a.event_type)
    else:
      assert b is a
  assert [(a.alert_type, a.alert_text_1, a.alert_text_2) for a in alerts] == before  # the shared definitions stay
  assert EVENTS[EN.canError][ET.PERMANENT].alert_text_1 == "Unknown Vehicle Variant"


def test_selfdrived_alerts_of_a_restart_start():
  sd = object.__new__(selfdrived_module.SelfdriveD)  # no _kova_init: the alerts as they are
  alerts = alerts_of(EN.canError, EN.commaPreparing, EN.kovaSettingsNotApplied)
  assert sd._kova_quiet_alerts(alerts, False, False) is alerts
  sd.sm = SM
  sd.radar_restart = SimpleNamespace(update=lambda sm: sm is SM)
  out = sd._kova_quiet_alerts(alerts, False, False)
  assert [(a.alert_type, a.alert_text_1) for a in out] == [
    (a.alert_type, RR.RESTART_TEXT if a.alert_type in ("canError/permanent", "commaPreparing/permanent") else a.alert_text_1) for a in alerts]
  sd.radar_restart = SimpleNamespace(update=lambda sm: False)
  assert [a.alert_text_1 for a in sd._kova_quiet_alerts(alerts, False, False)] == [a.alert_text_1 for a in alerts]


def test_the_selfdrived_side_stays_light():
  tree = ast.parse(Path(RR.__file__).read_text())
  imported = {n.names[0].name for n in ast.walk(tree) if isinstance(n, ast.Import)} | \
             {n.module for n in ast.walk(tree) if isinstance(n, ast.ImportFrom)}
  assert imported == {"copy"}
