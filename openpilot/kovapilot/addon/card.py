"""KOVA addon for selfdrive/car/card.py: what card does for kovapilot, as a mixin of the stock Car class.

The stock card keeps `class Car(CarAddon)` and the calling lines marked # KOVA: the CarParams flags of this session after the
passive check (_kova_start), the set speed bridges after VCruiseHelper (_kova_cruise_start), the fast sends and the radar
check in state_update, the engage hook around initialize_v_cruise, the set speed syncs after the stock set speed
(_kova_cruise_update), the road limit sync and radar tracks publish (_kova_state_publish), the Tesla automatic cruise
entry before apply, and our settings in params_thread (_kova_params_pass). A Car made without __init__ (the tests) still finds
the class defaults below. Same code and order as when it was inside card.py.
KOVA: card 우리 몸통(믹스인) — 순정 card.py 는 가져오기 + 부르는 줄만.
"""
import os
import time

import openpilot.cereal.messaging as messaging
from openpilot.common.swaglog import cloudlog
from openpilot.kovapilot.bridges.cruise_accelerator_sync import CruiseAcceleratorSyncBridge
from openpilot.kovapilot.bridges.road_limit_sync import RoadLimitSyncBridge, read_road_limit_sync
from openpilot.kovapilot.longitudinal.stock_plan import ROAD_LIMIT_NONE, road_limit_path  # KOVA kova_teslanavlimitimpl_1211
from openpilot.kovapilot.longitudinal.resume_set_speed import ResumeSetSpeed
from openpilot.kovapilot.config.cruise_sync_settings import publish_applied_cruise_sync, read_cruise_sync_settings
from openpilot.kovapilot.config.kova_params import CATALOG_PATH, KovaParamsStore, ParamsKovaParamsBackend
from openpilot.kovapilot.config.kova_params_cache import CachedKovaValues, OnceValues, file_stamp  # KOVA kova_cardlight_1225: + file_stamp
from openpilot.kovapilot.vehicle.always_lateral import apply_always_on_lateral, apply_canfd_lateral_departure, read_always_on_steering
from openpilot.kovapilot.vehicle.can_main_steer import apply_can_main_steer  # KOVA kova_canmain_1209
from openpilot.kovapilot.lateral.lane_departure_haptic import apply_lane_departure_haptic, read_lane_departure_haptic
from openpilot.kovapilot.vehicle.cluster_car_icons import apply_cluster_car_icons  # KOVA kova_caricons_1223b
from openpilot.kovapilot.vehicle.steer_stock_info import apply_steer_stock_info  # KOVA kova_stockinfo_1209
from openpilot.kovapilot.vehicle.pedal_resume import apply_pedal_resume
from openpilot.kovapilot.vehicle.meb_long_delay import apply_meb_long_delay  # KOVA geniu 2026-12-21
# KOVA kova_paramstree2_1208: no stock MAIN/LFA sync or HDA road class setting to read (always on).
# KOVA kova_paramstree2_1208: 맞추기·일반도로 HDA 설정 읽기 없음(늘 켬).
from openpilot.kovapilot.vehicle.stock_hda_sync import apply_stock_hda_sync
from openpilot.kovapilot.vehicle.stock_hda_road import apply_stock_hands_off_clear, apply_stock_hda_road, read_stock_hands_off_clear
# KOVA kova_lfagreen3_1208: stock LFA green flag; kova_paramstree2_1208 (B): always on, no setting to read.
# KOVA kova_paramstree2_1208: 순정 LFA 켜기 비트 — 설정 없이 늘 켬.
from openpilot.kovapilot.vehicle.stock_lfa_green import apply_stock_lfa_green
from openpilot.kovapilot.config.auto_engage_settings import read_auto_cruise
from openpilot.kovapilot.config.auto_engage_settings import read_auto_cruise_no_lead_speed  # KOVA kova_lowspeedlead_1220
from openpilot.kovapilot.config.auto_engage_settings import read_auto_cruise_min_speed_lead  # KOVA kova_minspeed_1227
from openpilot.kovapilot.engagement.park_cancel_hold import DASHCAM_MODE_PARAM
from openpilot.kovapilot.vehicle.stock_auto_cruise import apply_stock_auto_cruise
from openpilot.kovapilot.vehicle.stock_auto_cruise import stock_auto_cruise_flag  # KOVA kova_engagesound_1220
from openpilot.kovapilot.bridges.auto_cruise_press import SERVICE as AUTO_CRUISE_PRESS_SERVICE, AutoCruisePresses  # KOVA kova_engagesound_1220
from openpilot.kovapilot.vehicle.auto_blinker import apply_auto_blinker, read_auto_blinker_mode
from openpilot.kovapilot.vehicle.auto_blinker import apply_adrv_blinker_hold  # KOVA kova_adrvhold2_1209
from openpilot.kovapilot.vehicle.auto_blinker import read_adrv_blinker_hold  # KOVA kova_adrvonly2_1210
from openpilot.kovapilot.vehicle.steer_torque_limit import apply_steer_torque_limit  # KOVA kova_latdelay_1219
from openpilot.kovapilot.longitudinal.car_stop_form import apply_car_stop_form  # KOVA kova_longsm4_1231
from openpilot.kovapilot.vehicle.stock_set_speed_tick import apply_set_speed_tick  # KOVA kova_teslatick_1219
from openpilot.kovapilot.vehicle.radar_scc_check import RadarSccCheck, radar_scc_check_supported, read_radar_scc_moved
from openpilot.selfdrive.pandad import can_list_to_can_capnp
from openpilot.selfdrive.car.radartracksd import publish_radar_tracks, radar_in_card
from opendbc.can import native as can_native
from opendbc.car.hyundai.radar_scc_moved import car_fw_table  # KOVA kova_seltosobd_1224: the ECU answer table (C안)
from opendbc.car.vin import VIN_UNKNOWN  # KOVA kova_seltosobd_1224
from openpilot.kovapilot.engagement.restart_car import RESTART_CAR_FIELD  # KOVA kova_seltosrestart_1225: the restart field of the record

REPLAY = "REPLAY" in os.environ

# KOVA kova_seltosobd_1224 (janpoo 12/24 22:13 'A로' — 정할 것 5 A): the OBD multiplexing skip. A start whose fingerprint
# (OBD multiplexing on) turned on panda 0's interruptRateCan2 (none before get_car, on after it), got nothing from the OBD port side
# (VIN unknown, no carFw item on bus 1 with OBD multiplexing) and an ECU answer table (C안 car_fw_table) keeps {table, count, why};
# the next starts ask get_car without OBD multiplexing (opendbc car_helpers/fw_versions kova_obd_off). A kept start whose table
# differs or that finds no car (mock) clears it and asks get_car once more as it was. No kept skip: get_car as it was.
# KOVA: OBD 쪽 오류(interruptRateCan2)를 잰 장치는 다음 시동부터 OBD 다중화를 안 씀 — 표가 다르거나 차를 못 알아보면 지우고 그 시동은 다시.
OBD_MUX_SKIP_PARAM = "KovaObdMuxSkip"
OBD_MUX_SKIP_VERSION = 1
OBD_SIDE_FAULT = "interruptRateCan2"  # panda 0 FaultType (FDCAN2 = panda bus 1)
PANDA_STATES_WAIT_S = 0.3  # the newest pandaStates before get_car (10 Hz): at most this long, then unknown (no keep)


def read_obd_mux_skip(params) -> dict | None:
  """The kept skip, or None (never measured, cleared, a params library without the key, or not one this version wrote)."""
  try:
    data = params.get(OBD_MUX_SKIP_PARAM)
  except Exception:  # a params library without the key: as never measured
    return None
  if not isinstance(data, dict) or data.get("version") != OBD_MUX_SKIP_VERSION:
    return None
  fw, count = data.get("fw"), data.get("fwCount")
  if not (isinstance(fw, str) and len(fw) == 64 and all(c in "0123456789abcdef" for c in fw)):
    return None
  if not (isinstance(count, int) and not isinstance(count, bool) and count > 0):
    return None
  return data


def obd_side_answers(CP) -> int:
  """carFw items from the OBD port side: bus % 4 == 1 with OBD multiplexing (opendbc fw_versions.kova_obd_port)."""
  return sum(1 for f in CP.carFw if f.bus % 4 == 1 and f.obdMultiplexing)


def obd_mux_measure(faults_before, faults_after, CP):
  """The four of one fingerprint with OBD multiplexing, all needed to keep the skip: ① no interruptRateCan2 before get_car ② it after
  ③ nothing from the OBD port side (VIN unknown, no OBD side carFw item) ④ an ECU answer table. faults_* = panda 0 fault names, None
  = no pandaStates (unknown: not held). Returns ({before, after, noObdAnswer, table}, the table or None).
  KOVA: 넷 — ① get_car 전 오류 없음 ② 뒤 있음 ③ OBD 쪽 답 0(VIN 모름·OBD 쪽 carFw 0) ④ ECU 표 있음."""
  table = car_fw_table(CP.carFw)
  measure = {"before": faults_before is not None and OBD_SIDE_FAULT not in faults_before,
             "after": faults_after is not None and OBD_SIDE_FAULT in faults_after,
             "noObdAnswer": CP.carVin == VIN_UNKNOWN and obd_side_answers(CP) == 0,
             "table": table is not None}
  return measure, table


def _same_values(a: dict, b: dict) -> bool:
  """KOVA kova_cardlight_1225: the same saved values, each of the same type too (1, 1.0 and True differ: the condition code reads
  str(value)); a value that is not a plain number, text or None counts as changed. KOVA: 같은 값·같은 형(1·1.0·True 는 다름)."""
  if a.keys() != b.keys():
    return False
  for key, value in a.items():
    other = b[key]
    if type(value) is not type(other) or type(value) not in (int, float, bool, str, type(None)) or value != other:
      return False
  return True


class CarAddon:
  # KOVA kova_cpu50impl_1202: __init__ sets these (radartracksd decodes the radar unless this card does); a Car made without
  # __init__ keeps the earlier behaviour: the radar here, radarTracks on self.pm
  decode_radar: bool = True
  radar_pm: messaging.PubMaster | None = None
  # KOVA kova_limitsync_1203: the road speed limit sync (navigation.road_speed_limit_sync); a Car made without __init__ has none
  road_limit_sync: RoadLimitSyncBridge | None = None
  road_limit_sync_mode: int = 0
  # KOVA kova_cpuopt4_1207: _cruise_inputs_valid of this step (SubMaster.frame, can_rcv_valid), its CS and value
  _inputs_valid_step: tuple | None = None
  _inputs_valid_cs = None
  _inputs_valid = False
  # KOVA kova_sorentolongimpl_1207: the radar rewiring check of this start (radar_scc_check.py); a Car made without __init__
  # has none
  radar_scc_check: RadarSccCheck | None = None
  # KOVA kova_engagesound_1220 (janpoo 12/20 13:47:22 A): comma's and the driver's press times on the stock automatic cruise path and their
  # publisher (_kova_start); a Car made without __init__ and every other car have none. KOVA: 순정 자동 크루즈 길만 누름 시각·보내기
  auto_cruise_presses: AutoCruisePresses | None = None
  auto_cruise_press_pm: messaging.PubMaster | None = None
  # KOVA kova_seltosobd_1224 (janpoo 12/24 22:13 'A로' — 정할 것 5 A): the kept OBD multiplexing skip of this start
  # (_kova_get_car reads it); a Car made without __init__ has none
  obd_mux_skip: dict | None = None
  # KOVA kova_cardlight_1225 (janpoo 12/25 21:31:11 'A'): the last answer of read_cruise_sync_settings in the 0.1 s pass with what it was
  # worked out from (catalog stamp, saved values, answer) - _cruise_sync_values; a Car made without __init__ has none
  _cruise_sync_read: tuple | None = None
  # KOVA kova_seltosrestart_1225 (janpoo 12/25 11:52:27 '추천대로' — 정할 것 9 A·11 A): this start kept the skip (_kova_get_car), read by
  # _kova_obd_mux_restart; a Car made without __init__ (also one given its CI) has not. KOVA kova_seltosrestart_1225: 이 시동에 저장했나
  obd_mux_saved: bool = False

  def _kova_get_car_kwargs(self) -> dict:
    # KOVA kova_sorentolongimpl_1207 (janpoo 12/07 14:04:50, 15:11:13): the radar rewiring an earlier start's check found
    # (radar_scc_check.py); the Hyundai interface takes it only on the cars it is for (opendbc hyundai/radar_scc_moved.py)
    # KOVA: 앞 시동의 확인값(레이더가 버스 2)을 get_car에 넘김, 그 차가 아니면 인터페이스가 안 씀.
    kwargs = dict(kova_radar_scc_moved=read_radar_scc_moved(self.params))  # noqa: C408  (the get_car keyword as it was)
    # KOVA kova_seltosobd_1224 (janpoo 12/24 22:13 'A로' — 정할 것 5 A): with a kept OBD multiplexing skip get_car
    # goes without OBD multiplexing; without one the keywords as they were. KOVA: 저장값이 있으면 OBD 끔 인자, 없으면 그대로.
    if self.obd_mux_skip is not None:
      kwargs["kova_obd_off"] = True
    return kwargs

  def _kova_get_car(self, get_car, *args):
    """KOVA kova_seltosobd_1224 (janpoo 12/24 22:13 'A로' — 정할 것 5 A): card's get_car (args as card gives them) with
    the keywords of earlier starts, then the OBD multiplexing skip: none kept -> this fingerprint is measured (obd_mux_measure) and
    kept when all four hold; one kept -> it stays when this start's ECU table is the kept one (interruptRateCan2 again: logged only),
    else (another table, none, mock) it is cleared and get_car is asked once more as it was (measured like a start without one).
    One cloudlog event kova_obd_mux per start. KOVA: get_car + OBD 다중화 건너뜀 잼·저장·둠·지움, 시동마다 기록 한 줄."""
    self.obd_mux_skip = kept = read_obd_mux_skip(self.params)
    self.obd_mux_saved = False  # KOVA kova_seltosrestart_1225: kept at this start (_kova_obd_mux_restart)
    event = {"kept": kept is not None, "obdMux": [kept is None], "faults": [], "faultAgain": None, "cleared": None, "measure": None,
             "saved": False}
    before = self._kova_panda_faults(PANDA_STATES_WAIT_S)
    CI = get_car(*args, **self._kova_get_car_kwargs())
    after = self._kova_panda_faults()
    event["faults"].append([before, after])
    if kept is not None:
      table = car_fw_table(CI.CP.carFw)
      if CI.CP.brand != "mock" and table is not None and [table.sha256, table.count] == [kept["fw"], kept["fwCount"]]:
        event["faultAgain"] = after is not None and OBD_SIDE_FAULT in after
        self._kova_obd_mux_log(event, CI.CP, table)
        return CI
      event["cleared"] = "mock" if CI.CP.brand == "mock" else ("noTable" if table is None else "table")
      self._kova_obd_mux_clear()
      self.obd_mux_skip = None
      before = after
      CI = get_car(*args, **self._kova_get_car_kwargs())
      after = self._kova_panda_faults()
      event["obdMux"].append(True)
      event["faults"].append([before, after])
    measure, table = obd_mux_measure(before, after, CI.CP)
    event["measure"] = measure
    if all(measure.values()):
      event["saved"] = self._kova_obd_mux_keep(table, CI.CP, measure)
      self.obd_mux_saved = event["saved"]  # KOVA kova_seltosrestart_1225
    self._kova_obd_mux_log(event, CI.CP, table)
    return CI

  def _kova_panda_faults(self, wait_s: float = 0.) -> list[str] | None:
    """KOVA kova_seltosobd_1224: panda 0's fault names of the newest pandaStates card's SubMaster holds (waiting up to wait_s for
    one, 10 Hz), or None: none came, or no SubMaster to read (the tests' card). KOVA: 판다 0 오류 이름(못 받으면 None)."""
    try:
      deadline = time.monotonic() + wait_s
      self.sm.update(0)
      while not self.sm.seen['pandaStates'] and time.monotonic() < deadline:
        self.sm.update(max(1, int((deadline - time.monotonic()) * 1000)))
      pandas = self.sm['pandaStates']
      if not self.sm.seen['pandaStates'] or len(pandas) == 0:
        return None
      return sorted(str(fault) for fault in pandas[0].faults)
    except Exception:
      return None

  def _kova_obd_mux_keep(self, table, CP, measure) -> bool:
    """KOVA kova_seltosobd_1224: keep the skip of this start: the ECU table, its count, and why (the fault, the four)."""
    record = {"version": OBD_MUX_SKIP_VERSION, "fw": table.sha256, "fwCount": table.count, "car": str(CP.carFingerprint),
              "why": {"fault": OBD_SIDE_FAULT, **measure}}
    try:
      self.params.put(OBD_MUX_SKIP_PARAM, record, block=True)
      return True
    except Exception:
      cloudlog.exception("kova_obd_mux: keep failed")
      return False

  def _kova_obd_mux_clear(self) -> None:
    try:
      self.params.remove(OBD_MUX_SKIP_PARAM)
    except Exception:
      cloudlog.exception("kova_obd_mux: clear failed")

  def _kova_obd_mux_log(self, event, CP, table) -> None:
    # KOVA kova_seltosobd_1224: one line per start in the car logs (kept or not, OBD multiplexing used, the measure, why cleared)
    cloudlog.event("kova_obd_mux", **event, car=str(CP.carFingerprint), table=None if table is None else [table.sha256[:12], table.count])

  def _kova_obd_mux_restart(self) -> None:
    """KOVA kova_seltosrestart_1225 (janpoo 12/25 11:40:46 글 1585849761783881819, 11:52:27 '추천대로' — 정할 것 9 A·10 A·11 A): at the top
    of _kova_start, before CarParams (so before selfdrived reads the record): a start that kept the skip puts the record again with
    RESTART_CAR_FIELD True (at that start the fault stays: selfdrived shows "Restart the Car" where "Getting Ready" is,
    engagement/restart_car.py); a start that kept a record with the field puts it again without it (the restart came: "Getting Ready"
    as before, also with the fault again). Every other start (none kept, a kept one without the field, a cleared one, a card given its
    CI) makes no Params call. A failed write is only logged (the start goes on); one cloudlog event when the field is put in or taken out.
    KOVA: 저장한 시동 = 기록에 재시동 칸 더함 · 칸 있는 기록을 둔 시동 = 칸 뺌 · 그 밖 Params 0 · 실패는 기록만."""
    kept = self.obd_mux_skip
    if self.obd_mux_saved:
      action = "set"
      record = read_obd_mux_skip(self.params)
      new = None if record is None else {**record, RESTART_CAR_FIELD: True}
    elif kept is not None and RESTART_CAR_FIELD in kept:
      action = "cleared"
      new = {key: value for key, value in kept.items() if key != RESTART_CAR_FIELD}
    else:
      return
    ok = False
    if new is not None:
      try:
        self.params.put(OBD_MUX_SKIP_PARAM, new, block=True)
        ok = True
      except Exception:
        cloudlog.exception("kova_obd_mux: restart field failed")
    cloudlog.event("kova_obd_mux_restart", restartCar=action, ok=ok)

  def _kova_dashcam_mode(self) -> bool:
    # KOVA kova_cancel5sfix_1204: also the dashcam mode the driver chose with cancel held 5 s in Park (park_cancel_hold.py)
    return self.params.get_bool(DASHCAM_MODE_PARAM)

  def _kova_start(self, decode_radar: bool | None) -> None:
    """The CarParams of this session, right after the passive check (as it was in card.__init__)."""
    # KOVA kova_seltosrestart_1225 (정할 것 9 A·11 A): first, before CarParams - the restart field of the OBD multiplexing skip record
    # KOVA kova_seltosrestart_1225: CarParams 보다 먼저 — 저장한 시동은 재시동 칸을 넣고, 칸 있는 기록을 둔 시동은 뺌
    self._kova_obd_mux_restart()
    # KOVA kova_cpu50impl_1202: the radar is decoded by radartracksd from CarParams; card keeps it (RI made above, from the
    # CarParams before the change) only for a passive car, whose radar bus came from the safety configs just replaced
    self.decode_radar = radar_in_card(self.CP) if decode_radar is None else decode_radar
    if self.decode_radar:
      self.radar_pm = messaging.PubMaster(['radarTracks'])
    cloudlog.event("card_radar", in_card=self.decode_radar, can_backend=can_native.BACKEND)

    # KOVA geniu 2026-12-21, 12-22: VW MEB longitudinal actuator delay 0.3 s and radar delay 0 s like comma 1.0 (opendbc carrot 0.5, 0.8),
    # before CarParams is written for modeld, the planner and radard. KOVA: MEB 종방향 지연 0.3초·레이더 지연 0초(콤마 1.0).
    apply_meb_long_delay(self.CP)

    # always-on lateral (steering.always_on) is chosen once per session, before pandad sets panda safety
    apply_always_on_lateral(self.CP, read_always_on_steering(KovaParamsStore(ParamsKovaParamsBackend(self.params))))
    # KOVA kova_canmain_1209 (janpoo 12/09 20:40 'can 은 main 을 켜는 것 자체가 조향', 21:01 승인 ①B·②A): on a Hyundai/Kia
    # CAN car with stock longitudinal the cruise MAIN is the steering switch, always on for the supported cars (no setting), also
    # chosen once per session. KOVA kova_canmain_1209: CAN 차 MAIN 조향 비트(지원 차면 늘 켬, 설정 없음, 시동마다 한 번).
    # KOVA kova_canmain2_1210 (janpoo 12/10 09:29, 09:42 승인 ①A·②A): openpilot longitudinal CAN too, and before the pedal resume
    # flag (vehicle/pedal_resume.py takes those cars with this flag). KOVA kova_canmain2_1210: openpilot 종방향 CAN 도, 페달 비트보다 먼저.
    apply_can_main_steer(self.CP)
    # automatic cruise (engagement.auto_cruise) panda flags, also chosen once per session: pedal resume with openpilot
    # longitudinal, the SET/MAIN press copies with stock longitudinal
    auto_cruise = read_auto_cruise(self.params)
    apply_pedal_resume(self.CP, auto_cruise)
    apply_stock_auto_cruise(self.CP, auto_cruise)
    # KOVA kova_engagesound_1220 (janpoo 12/20 13:47:22 A): with the stock automatic cruise flag card sends comma's and the driver's press
    # times (kovaAutoCruisePress) for the engage sound of selfdrived; no other car sends it. KOVA: 그 비트가 있을 때만 누름 시각을 보냄.
    if stock_auto_cruise_flag(self.CP):
      self.auto_cruise_presses = AutoCruisePresses()
      self.auto_cruise_press_pm = messaging.PubMaster([AUTO_CRUISE_PRESS_SERVICE])
    apply_canfd_lateral_departure(self.CP, auto_cruise)
    # KOVA kova_paramstree2_1208 (janpoo 12/08 13:33·15:46): the stock camera MAIN/LFA sync and the stock HDA road class panda
    # flags are always on, no setting - the car and start decide as with both saved on before (supported car, openpilot longitudinal).
    # KOVA kova_paramstree2_1208: 순정 MAIN·LFA 맞추기·일반도로 HDA 늘 켬(설정 없음, 지원 차·종방향 판단은 그대로).
    apply_stock_hda_sync(self.CP, True)
    apply_stock_hda_road(self.CP, True)
    # stock hands-off warning (steering.stock_hands_off_clear), also chosen once per session
    apply_stock_hands_off_clear(self.CP, read_stock_hands_off_clear(KovaParamsStore(ParamsKovaParamsBackend(self.params))))
    # KOVA kova_lfagreen3_1208 (janpoo 12/08 13:21·13:33·13:37·14:27): stock LFA green while openpilot steers, also chosen once
    # per session. KOVA kova_paramstree2_1208 (janpoo 12/08 15:54·16:18 B): always on, no setting - the car decides as with it saved
    # on before (CAN FD angle steering). KOVA kova_paramstree2_1208: 순정 LFA 켜기 설정 없이 늘 켬(지원 차 판단은 그대로).
    apply_stock_lfa_green(self.CP, True)
    # KOVA kova_ldwvib_1209 (janpoo 12/09 07:29·08:08 '1. A 2. 30 3. A'): the lane departure haptic flag
    # (engagement.lane_departure_haptic, default off), also chosen once per session: CAN FD angle steering with the camera CCNC_0x162.
    # KOVA kova_ldwvib_1209: 차선 이탈 진동 비트(설정 켬 ∧ 지원 차, 시동마다 한 번 — 다음 시동부터).
    apply_lane_departure_haptic(self.CP, read_lane_departure_haptic(KovaParamsStore(ParamsKovaParamsBackend(self.params))))
    # KOVA kova_stockinfo_1209 (janpoo 12/09 09:17·12:18 'A'·13:29 'master-jh, 실험실 없이 바로'): keep the stock camera info while
    # openpilot steers, always on for the supported cars (no setting, no switch), also chosen once per session: panda keeps the
    # car 0x4B9 from the camera while openpilot steers and the car code restarts the camera cruise when its lane change assist
    # stays off. KOVA kova_stockinfo_1209: 조향 중 순정 정보 비트(지원 차면 늘 켬, 설정 없음, 시동마다 한 번 — 다음 시동부터).
    apply_steer_stock_info(self.CP, True)
    # automatic turn signal (steering.auto_blinker) panda flag, also chosen once per session
    apply_auto_blinker(self.CP, read_auto_blinker_mode(self.params))
    # KOVA kova_adrvhold2_1209 (janpoo 12/09 23:24 ㉠A·㉡A·㉢A): the driver's turn signal hold by the camera ADRV_0x1ea, also
    # chosen once per session and only with the turn signal flag above. KOVA kova_adrvonly2_1210 (janpoo 12/10 10:11·10:17 '가') 3:
    # no switch - asked with the automatic turn signal running 2 on this car (the start fingerprint showed the camera 0x1EA).
    # KOVA kova_adrvonly2_1210: 운전자 깜빡이 0x1EA 유지 비트(자동 방향지시등 실제 값 2 ∧ 위 깜빡이 비트 ∧ 지원 차, 시동마다 한 번 — 다음 시동부터).
    apply_adrv_blinker_hold(self.CP, read_adrv_blinker_hold(self.params, self.CP))
    # KOVA kova_caricons_1223b (janpoo 12/23 14:55:38 글 1585174023539789946 'D', 15:56:39 글 1585189378257461290 '사용자 설정없이'):
    # the cluster white box as a white car, always on for the supported cars (no setting, no switch), also chosen once per session:
    # Hyundai/Kia CAN FD angle steering with the camera CCNC_0x162 (panda flag 8192, only the white box 2 -> 4, gray 1 as is).
    # KOVA kova_caricons_1223b: 계기판 흰 네모→흰 승용 비트(지원 차면 늘 켬, 설정 없음, 시동마다 한 번).
    apply_cluster_car_icons(self.CP)
    # KOVA kova_latdelay_1219 (janpoo 12/19 09:14:24 '3.A', 09:19 받음): the steering torque limit (steering.torque_limit) bit, also
    # chosen once per session, on the CAN cars of the 255 list only; the opendbc car controller reads it at update.
    # KOVA kova_latdelay_1219: 조향 힘 한도 비트(255 목록 CAN 차만, 시동마다 한 번 — 다음 시동부터), carcontroller 는 update 때 읽음.
    apply_steer_torque_limit(self.CP, self.params)
    # KOVA kova_longsm4_1231 (janpoo 12/31 23:05:20, the parent's decision '정한 것' 3, 4): the CAN-FD SCC stop form bit, also chosen once per
    # session, on the Hyundai/Kia CAN-FD radar cars with openpilot longitudinal only; the opendbc car controller reads it at update, controlsd
    # from CarParams. KOVA kova_longdef1_0101 (janpoo 01/01 11:51:21 message 1588389137247903807): no setting - always on those cars.
    # KOVA: 정차 칸 꼴 비트(대상 차면 늘 켬 — 설정 없음, 시동마다 한 번).
    apply_car_stop_form(self.CP)
    # KOVA kova_teslatick_1219 (janpoo 12/19 17:19:10 '1. A', 17:27:18 '추천대로 진행해봐'): the Tesla accelerator sync wheel tick bit, also
    # chosen once per session (cruise.accelerator_sync on and DisengageOnAccelerator off, the Model Y HW4.5 with openpilot longitudinal),
    # after the Hyundai flags (the same bit means the Hyundai stock HDA sync there). KOVA kova_teslatick_1219: 테슬라 휠 올림 비트(시동마다 한 번).
    sync_on = read_cruise_sync_settings(KovaParamsStore(ParamsKovaParamsBackend(self.params)))[0]
    apply_set_speed_tick(self.CP, sync_on and not self.params.get_bool("DisengageOnAccelerator"))
    # KOVA kova_sorentolongimpl_1207: the radar rewiring check of this start, on the cars it is for (decision 1 A)
    self.radar_scc_check = RadarSccCheck(self.CP, self.params) if radar_scc_check_supported(self.CP) else None

  def _kova_cruise_start(self) -> None:
    """The set speed bridges, right after the stock VCruiseHelper (as it was in card.__init__)."""
    self.cruise_accelerator_sync = CruiseAcceleratorSyncBridge(self.v_cruise_helper)
    self.resume_set_speed = ResumeSetSpeed()
    # KOVA kova_limitsync_1203: the set speed follows the road speed limit (kovaNavigation from navcamd, read without
    # waiting); only where KOVA owns the set speed. The setting is read with the others every 0.1 s, so it applies at once.
    # KOVA kova_teslanavlimitimpl_1211 (janpoo 12/11 08:28:36, 09:13:08): also where the car keeps the set speed and openpilot
    # longitudinal runs (Tesla TACC): the comma target only (stock_plan.road_limit_path). KOVA: 테슬라도 — 목표만, TACC 그대로.
    limit_path = road_limit_path(self.CP)
    self.road_limit_sync = (RoadLimitSyncBridge(self.v_cruise_helper, path=limit_path)
                            if limit_path != ROAD_LIMIT_NONE else None)
    # read every 0.1 s by params_thread: the catalog and the saved values again only when their files changed (kova_cpu50_1202)
    self.kova_params = CachedKovaValues(self.params)
    self._read_cruise_sync_settings(starting=True)
    self._read_road_limit_sync()
    if not REPLAY:
      try:
        publish_applied_cruise_sync(self.cruise_sync_settings[0])
      except OSError:
        cloudlog.warning("Unable to report the applied cruise sync setting")

  def _kova_fast_sends(self, can_list) -> None:
    # KOVA kova_clusflash_1201: frames that must follow a stock frame at once (Hyundai CAN-FD camera MDPS mirror, panda passes
    # it only while it matches the newest or the one before stock frame) go out now, before the rest of this step. Same
    # conditions as controls_update below, from the last step.
    # KOVA: 바로 보내야 하는 프레임(현대 CAN-FD 카메라 쪽 MDPS 사본)은 받자마자 보냄(걸음 끝에 보내면 늦어 판다가 거절).
    fast_sends_fn = getattr(self.CI, 'fast_sends', None)
    if fast_sends_fn is not None and not self.CP.passive and self.initialized_prev and self.sm.all_alive(['carControl']):
      fast_sends = fast_sends_fn(can_list)
      if fast_sends:
        self.pm.send('sendcan', can_list_to_can_capnp(fast_sends, msgtype='sendcan', valid=self.CS_prev.canValid))

  def _kova_radar_check(self, can_list) -> None:
    # KOVA kova_sorentolongimpl_1207: the radar rewiring check counts this step's frames until it decided or its 10 s after
    # panda took the car safety mode are over; then card drops it. KOVA: 레이더 개조 확인(시동마다 처음 10초만).
    if self.radar_scc_check is not None and self.radar_scc_check.update(can_list, self.sm['pandaStates']):
      self.radar_scc_check = None

  def _kova_engage(self, kept_kph) -> None:
    # KOVA: brake release, accelerator and RES set the speed like carrot (janpoo 11/30 19:09); kept_kph = the set speed before
    # this step (kept while disengaged), read before the stock initialize_v_cruise
    self.resume_set_speed.initialize(self.CS_prev, self.v_cruise_helper, kept_kph=kept_kph,
                                     accelerator_alone=self.cruise_accelerator_sync.accelerator_alone(self.CS_prev),
                                     is_metric=self.is_metric)

  def _kova_cruise_update(self, CS, can_rcv_valid: bool) -> None:
    """After the stock set speed of this step: the resume set speed, the two set speed syncs, then the set speed numbers of
    carState again (the planner's wheel speed number; the road limit target where the car keeps the set speed), then the automatic
    cruise press times (kova_engagesound_1220)."""
    CC = self.sm['carControl']
    is_metric = self.is_metric
    self.resume_set_speed.update(CS)

    self._update_cruise_accelerator_sync(CS, CC, can_rcv_valid, is_metric)
    self._update_road_limit_sync(CS, CC, can_rcv_valid, is_metric)

    CS.vCruise = float(self.v_cruise_helper.planner_v_cruise_kph)
    CS.vCruiseCluster = float(self.v_cruise_helper.v_cruise_cluster_kph)
    # KOVA kova_teslatick_1219 (janpoo 12/19 17:27:18): the Tesla accelerator sync target above the TACC number, before the road limit
    # target (which may lower both again). KOVA kova_teslatick_1219: 테슬라 악셀 동기화 목표(TACC 위) — 도로 제한 낮춤 앞.
    self.cruise_accelerator_sync.apply_tesla_target(CS)
    # KOVA kova_teslanavlimitimpl_1211 (janpoo 12/11 08:28:36, 09:13:08 '1. B'): where the car keeps the set speed (Tesla TACC),
    # the road limit target only in the planner's cruise speed and the comma screen. KOVA: 테슬라 = 계획기·콤마 화면만 목표.
    if self.road_limit_sync is not None:
      self.road_limit_sync.apply_target(CS)
      # KOVA kova_teslatick_1219: a road limit target (below the TACC number) owns the comma target, the accelerator sync target goes
      # KOVA kova_teslatick_1219: 도로 제한 목표가 있으면 테슬라 동기화 목표는 버림(다른 차는 목표가 없어 바뀜 0)
      # KOVA kova_teslalimitaccel_1220 (janpoo 12/20 20:09:39 'A'): a press over it raised the road limit target this step instead (at or
      # under TACC that is the comma target and nothing is held; over TACC no road limit target is left and the held target stays)
      # KOVA kova_teslalimitaccel_1220: 누름은 제한 목표를 올림(TACC 밑 = 콤마 목표·든 것 없음, 위 = 제한 목표 없음·든 목표 그대로)
      if self.road_limit_sync.target_kph is not None:
        self.cruise_accelerator_sync.drop_tesla_target()
    self._kova_auto_cruise_presses(CS)  # KOVA kova_engagesound_1220

  def _kova_auto_cruise_presses(self, CS) -> None:
    """KOVA kova_engagesound_1220 (janpoo 12/20 13:47:22 A): after this step's CI.update (before carState and apply), comma's last
    automatic cruise press (the controller's press_frame changed in the last apply) and the driver's own press of this update; sent
    when one changed, before carState (bridges/auto_cruise_press.py). KOVA: 바뀜 때만 보냄(carState 앞)."""
    if self.auto_cruise_presses is None or self.auto_cruise_press_pm is None:
      return
    now_ns = getattr(self, 'can_log_mono_time', 0) if REPLAY else time.monotonic_ns()
    if self.auto_cruise_presses.update(self.CI, CS, now_ns):
      self.auto_cruise_press_pm.send(AUTO_CRUISE_PRESS_SERVICE, self.auto_cruise_presses.message())

  def _cruise_inputs_valid(self, CS, can_rcv_valid: bool) -> bool:
    """CAN, card and selfdrived as the set speed syncs need them: fresh, valid and no disable event."""
    # KOVA kova_cpuopt4_1207 (janpoo 12/07 10:17:31): both syncs ask in the same step with the same CS; worked out once per
    # step (SubMaster.frame counts the steps), the same value. A stand-in SubMaster without frame asks every time.
    # KOVA: 두 동기화가 한 걸음에 같은 것을 물어 한 번만 셈(값 그대로).
    frame = getattr(self.sm, 'frame', None)
    if frame is not None and self._inputs_valid_step == (frame, can_rcv_valid) and self._inputs_valid_cs is CS:
      return self._inputs_valid
    valid = (can_rcv_valid and CS.canValid and not self.CP.passive and self.initialized_prev and
             self.sm.all_checks(['carControl', 'onroadEvents']) and
             not any(e.userDisable or e.softDisable or e.immediateDisable for e in self.sm['onroadEvents']))
    if frame is not None:
      self._inputs_valid_step, self._inputs_valid_cs, self._inputs_valid = (frame, can_rcv_valid), CS, valid
    return valid

  def _update_cruise_accelerator_sync(self, CS, CC, can_rcv_valid: bool, is_metric: bool):
    enabled, stock_shadow, disengage_on_accelerator = self.cruise_sync_settings
    inputs_valid = (enabled or stock_shadow) and self._cruise_inputs_valid(CS, can_rcv_valid)
    stock_target_kph = self.cruise_accelerator_sync.update(
      CS, CC, inputs_valid=inputs_valid, cruise_engaged=CC.enabled and self.CC_prev.enabled,
      enabled=enabled, stock_shadow=stock_shadow, disengage_on_accelerator=disengage_on_accelerator, is_metric=is_metric,
      tick=getattr(getattr(self.CI, "CC", None), "set_speed_tick", None),  # KOVA kova_teslatick_1219: the Tesla wheel tick state
      # KOVA kova_teslalimitaccel_1220 (janpoo 12/20 20:09:39 'A'): last step's road limit target (Tesla: the comma target under TACC)
      limit_kph=self.road_limit_sync.target_kph if self.road_limit_sync is not None else None,
    )
    if stock_target_kph is not None:
      cloudlog.event('cruise_accelerator_sync_stock_shadow', target_kph=stock_target_kph,
                     stock_set_kph=self.v_cruise_helper.v_cruise_kph,
                     stock_cluster_set_kph=self.v_cruise_helper.v_cruise_cluster_kph)

  def _update_road_limit_sync(self, CS, CC, can_rcv_valid: bool, is_metric: bool):
    if self.road_limit_sync is None:
      return
    mode = self.road_limit_sync_mode
    now_ns = getattr(self, 'can_log_mono_time', 0) if REPLAY else time.monotonic_ns()
    self.road_limit_sync.update(CS, CC, mode=mode, now_ns=now_ns,
                                inputs_valid=bool(mode) and self._cruise_inputs_valid(CS, can_rcv_valid),
                                engaging=CC.enabled and not self.CC_prev.enabled, start=self.resume_set_speed.last_start,
                                held_buttons=self.cruise_accelerator_sync.held_buttons, is_metric=is_metric,
                                # KOVA kova_teslalimitaccel_1220: the Tesla sync's speed over the comma target raises it (the driver's)
                                accel_kph=self.cruise_accelerator_sync.tesla_limit_press_kph)

  def _kova_state_publish(self, RD):
    """After carState: the road limit sync state, then the radar tracks on the radar publisher (radartracksd sends them unless
    card decodes the radar; a Car made without __init__ sends them on self.pm, as before). Returns None: the stock block after it
    (radarTracks on self.pm, which card no longer publishes) is left as it is and does not run."""
    if self.road_limit_sync is not None:
      # KOVA kova_speedfix_1204 (janpoo 12/04 09:04): the sync state of this step; plannerd lets the road speed limit profile
      # slow the car only while it says sync 2 follows the limit (bridges/road_limit_sync.py RoadLimitFollow)
      self.pm.send('kovaRoadLimitSync', self.road_limit_sync.message(self.road_limit_sync_mode))

    if RD is not None:
      publish_radar_tracks(self.radar_pm if self.radar_pm is not None else self.pm, RD)
    return None

  def _kova_params_pass(self) -> None:
    """Our settings, read in params_thread after the stock two (every 0.1 s)."""
    sync_before = self.cruise_sync_settings[0]
    # KOVA kova_cpuopt4_1207 (janpoo 12/07 10:17:31): the saved settings read once for the three readers of this pass
    # (each read the KovaParams file again), the same values or the same error. KOVA: 한 바퀴에 설정 파일 한 번.
    store = OnceValues(self.kova_params)
    self._read_cruise_sync_settings(store=store)
    if self.cruise_sync_settings[0] != sync_before and not REPLAY:
      # the value card uses now, for the gateway (KovaLink applied / applying), only when it changes
      try:
        publish_applied_cruise_sync(self.cruise_sync_settings[0])
      except OSError:
        cloudlog.warning("Unable to report the applied cruise sync setting")
    self._read_road_limit_sync(store)
    self._update_stock_auto_cruise(store)

  def _update_auto_cruise_entry(self):
    # KOVA kova_teslaautocruiseimpl_1211 (janpoo 12/11 21:58:21 '1. A 2. A 3. A', 22:02:10, plan 22:05:50): the Tesla HW4.5 automatic cruise presses the
    # wheel only while openpilot could engage (no noEntry, softDisable or immediateDisable event now), else controlsd would cancel the
    # TACC it turned on at once (press and cancel again and again). Cars without it are not touched.
    # KOVA kova_teslaautocruiseimpl_1211: 테슬라 자동 크루즈 = 콤마가 켜질 수 있을 때만 누름(진입 막힘이 있으면 켜자마자 콤마가 취소), 다른 차 손 0
    controller = getattr(self.CI, "CC", None)
    if controller is not None and hasattr(controller, "auto_cruise_entry_blocked"):
      controller.auto_cruise_entry_blocked = any(e.noEntry or e.softDisable or e.immediateDisable for e in self.sm['onroadEvents'])

  def _update_stock_auto_cruise(self, store=None):
    # automatic cruise with stock longitudinal: turning the setting off (or DisengageOnAccelerator on) stops the presses
    # at once, the panda flag stays until the next start
    controller = getattr(self.CI, "CC", None)
    if controller is not None and hasattr(controller, "stock_auto_cruise_allowed"):
      controller.stock_auto_cruise_allowed = read_auto_cruise(self.params, store) and not self.cruise_sync_settings[2]
    # KOVA kova_lowspeedlead_1220 (janpoo 12/20 17:26:50 '승인'): the setting '앞차 없이 켜는 속도' for the Tesla and the Hyundai/Kia stock
    # longitudinal automatic cruise (the controllers that have it). KOVA: 앞차 없이 켜는 속도를 컨트롤러에(있는 차만, 0.1 s 마다)
    if controller is not None and hasattr(controller, "auto_cruise_no_lead_min_kph"):
      controller.auto_cruise_no_lead_min_kph = read_auto_cruise_no_lead_speed(self.params, store)
    # KOVA kova_minspeed_1227 (janpoo 12/27 14:47:03 '2. A'): '앞차 있어도 최저 속도 지킴' to the same controllers (0.1 s, off = as before)
    # KOVA kova_minspeed_1227: 앞차 있어도 최저 속도 지킴을 같은 컨트롤러에(있는 차만, 0.1 s 마다)
    if controller is not None and hasattr(controller, "auto_cruise_min_speed_lead"):
      controller.auto_cruise_min_speed_lead = read_auto_cruise_min_speed_lead(self.params, store)
    # KOVA kova_teslatick_1219: the Tesla wheel tick stops at once when the accelerator sync is turned off (the panda flag stays until
    # the next start). KOVA kova_teslatick_1219: 악셀 동기화 끄면 휠 올림 곧바로 멈춤.
    if controller is not None and hasattr(controller, "stock_set_speed_tick_allowed"):
      controller.stock_set_speed_tick_allowed = self.cruise_sync_settings[0] and not self.cruise_sync_settings[2]

  def _read_cruise_sync_settings(self, *, starting: bool = False, store=None):
    # KOVA kova_cardlight_1225: the pass (store = its OnceValues) through _cruise_sync_values; the start and a call without a store as before
    enabled, stock_shadow = read_cruise_sync_settings(self.kova_params) if store is None else self._cruise_sync_values(store)
    if not starting and enabled != self.cruise_sync_settings[0] and self._accelerator_pressed():
      # KOVA kova_settingsapply_1203 (janpoo 12/03 21:50): cruise.accelerator_sync applies while driving (until then it
      # was taken at the card start, 7f0389c55, with no panda flag or other reason found), but not in the middle of an
      # accelerator press the sync may be following: the new value from the release on
      enabled = self.cruise_sync_settings[0]
    self.cruise_sync_settings = enabled, stock_shadow, self.params.get_bool("DisengageOnAccelerator")

  def _cruise_sync_values(self, store) -> tuple[bool, bool]:
    """KOVA kova_cardlight_1225 (janpoo 12/25 21:31:11 'A'): read_cruise_sync_settings(store) of this pass. It is worked out from the
    saved values and the catalog only (the stock ACC sync diagnostics under the labs condition, setting_conditions), so with the same
    values (each of the same type) and the same catalog file (inode, modification time, size: the stamp bundled_setting reads it again
    by) it is the answer of the last pass, the one read_cruise_sync_settings gives again (worker replay: about 44 of the 187 us pass).
    Other values, another catalog, a catalog that cannot be seen or values that cannot be read (another schemaVersion, a value out of
    range: the error) - asked as before. The saved settings are still read every pass (OnceValues), and the accelerator press hold and
    DisengageOnAccelerator after this stay every pass (_read_cruise_sync_settings).
    KOVA: 저장 값(형까지)·카탈로그 도장이 지난 바퀴와 같으면 지난 답(같은 값), 그 밖은 지금처럼 다시 — 설정 읽기·페달 미룸·DisengageOnAccelerator 는 매 바퀴."""
    try:
      values = store.values()
    except Exception:  # read_cruise_sync_settings handles it as before
      values = None
    stamp = file_stamp(CATALOG_PATH) if values is not None else None
    last = self._cruise_sync_read
    if stamp is not None and last is not None and last[0] == stamp and _same_values(last[1], values):
      return last[2]
    answer = read_cruise_sync_settings(store)
    self._cruise_sync_read = (stamp, values, answer) if stamp is not None else None
    return answer

  def _read_road_limit_sync(self, store=None):
    self.road_limit_sync_mode = (read_road_limit_sync(self.kova_params if store is None else store)
                                 if self.road_limit_sync is not None else 0)

  def _accelerator_pressed(self) -> bool:
    CS = getattr(self, "CS_prev", None)
    return bool(CS is not None and CS.gasPressed)
