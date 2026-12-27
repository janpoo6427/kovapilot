"""KOVA kova_teslatick_1219 (janpoo 12/19 17:19:10 '1. A' 글 1583760594555904041, 17:27:18 '추천대로 진행해봐' 글 1583762639761444874 = plan
1583761776565293089 ①-⑦ 'up only'): the kovapilot side of the Tesla accelerator sync wheel tick. New tests only.
- the condition openpilotCruiseSpeedOwner: the Tesla Model Y HW4.5 takes the openpilot longitudinal state (on: met; off: unmet, saved:
  pending restart, release branch: unsupported), the other Teslas stay unsupported; acceleratorDisengagementOff as before
- card's flag (apply_set_speed_tick): the HW4.5 with openpilot longitudinal and the setting on sets 4096 only, off clears it; stock TACC,
  other Teslas and every other car untouched (a Hyundai CAN FD car keeps its stock HDA sync bit)
- the bridge in card.Car.state_update (fake CAN): TACC 60, the accelerator to 75 -> the target follows from 150 ms and at the release,
  carState.vCruise and vCruiseCluster = 75 while the TACC number climbs (hudControl.setSpeed), the TACC number moving toward it does not
  end the press, released at TACC 75, a step of 5 past it keeps following; released by the brake, TACC off, openpilot off, the setting
  off, not Drive, the TACC number down and the car controller's release_count; the road limit target below TACC owns the comma target
- other cars the same (the core): every Hyundai/Kia/Genesis platform x 2,000 random steps - the bridge's return, VCruiseHelper's numbers
  and carState.vCruise/vCruiseCluster as the d9d3d310a bridge (OldBridge below, its code as it was)
KOVA kova_teslatick_1219: 악셀 동기화 휠 올림 kovapilot 쪽 새 시험 — 설정 조건(HW4.5 = 콤마 종방향 상태, 그 밖 테슬라 지원 안 함)·card 비트·
다리(목표 듦·풂·TACC 올라감은 우리 것·+5 넘음·도로 제한 우선)·현대·기아 모든 플랫폼 x 무작위 2,000 걸음 옛 다리와 같음."""
import itertools
import random
from types import SimpleNamespace

import pytest

from opendbc.car.structs import car
from opendbc.car.tesla.stock_set_speed_tick import TICK_FLAG
from opendbc.car.tesla.tests.test_gen2_layout import gen1_fingerprint, gen2_fingerprint, get_params
from opendbc.car.tesla.values import CAR
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from openpilot.common.constants import CV
from openpilot.kovapilot.bridges.cruise_accelerator_sync import CRUISE_BUTTONS, CruiseAcceleratorSyncBridge, stopped_or_braking
from openpilot.kovapilot.bridges.road_limit_sync import RoadLimitSyncBridge
from openpilot.kovapilot.config import setting_conditions as sc
from openpilot.kovapilot.display.set_speed_display import set_speed_kph
from openpilot.kovapilot.longitudinal.cluster_speed import cluster_speed
from openpilot.kovapilot.longitudinal.cruise_accelerator_sync import CruiseAcceleratorSync
from openpilot.kovapilot.longitudinal.stock_plan import road_limit_path
from openpilot.kovapilot.tests.test_road_limit_sync import NAV_NS, STEP_NS, Card, navigation_reader
from openpilot.kovapilot.vehicle.stock_hda_sync import apply_stock_hda_sync
from openpilot.kovapilot.vehicle.stock_set_speed_tick import apply_set_speed_tick, set_speed_tick_available, set_speed_tick_car
from openpilot.selfdrive.car.cruise import IMPERIAL_INCREMENT, V_CRUISE_MAX, VCruiseHelper

GearShifter = car.CarState.GearShifter
ALWAYS_ON, AUTO = ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL, ALTERNATIVE_EXPERIENCE.STOCK_AUTO_CRUISE


def hw45(alpha=True, alt_exp=TICK_FLAG | ALWAYS_ON | AUTO):
  cp = get_params(CAR.TESLA_MODEL_Y_HW45, gen2_fingerprint(), alpha)
  cp.alternativeExperience = alt_exp
  return cp


def states(cp, release=False, saved=False, disengage=False):
  return sc.condition_states(sc.car_facts(cp), release_branch=release, longitudinal_saved=saved, disengage_on_accelerator=disengage)


# ---- the condition ----------------------------------------------------------------------------------------------------------
def test_the_hw45_takes_the_openpilot_longitudinal_state():
  for alpha, saved, release in itertools.product((False, True), (False, True), (False, True)):
    s = states(hw45(alpha), release=release, saved=saved)
    assert s["openpilotCruiseSpeedOwner"] == s[sc.LONGITUDINAL], (alpha, saved, release)
  assert states(hw45(True))["openpilotCruiseSpeedOwner"] == sc.MET
  assert states(hw45(False))["openpilotCruiseSpeedOwner"] == sc.UNMET
  assert states(hw45(False), saved=True)["openpilotCruiseSpeedOwner"] == sc.PENDING_RESTART
  assert states(hw45(True), disengage=True)["acceleratorDisengagementOff"] == sc.UNMET


def test_other_teslas_stay_unsupported():
  cps = [get_params(platform, gen1_fingerprint(), alpha) for platform in (CAR.TESLA_MODEL_Y, CAR.TESLA_MODEL_3) for alpha in (False, True)]
  if hasattr(CAR, "TESLA_MODEL_Y_L"):
    cps += [get_params(CAR.TESLA_MODEL_Y_L, gen2_fingerprint(), alpha) for alpha in (False, True)]
  no_vehicle_bus = gen2_fingerprint()
  del no_vehicle_bus[1][0x3F5]
  cps += [get_params(CAR.TESLA_MODEL_Y_HW45, no_vehicle_bus, alpha) for alpha in (False, True)]  # dashcam only
  for cp in cps:
    s = states(cp)
    longitudinal = sc.car_facts(cp).longitudinal
    usable = bool(longitudinal and longitudinal[0])
    # unsupported as before; a CarParams that cannot be used (the dashcam HW4.5 without the vehicle bus): unknown as before
    assert s["openpilotCruiseSpeedOwner"] == (sc.UNSUPPORTED if usable else sc.UNKNOWN), cp.carFingerprint
    assert not set_speed_tick_car(cp)


# ---- card's flag ------------------------------------------------------------------------------------------------------------
def test_the_flag_on_the_hw45_only():
  cp = hw45(True, alt_exp=ALWAYS_ON | AUTO)
  assert set_speed_tick_available(cp)
  assert apply_set_speed_tick(cp, True) and cp.alternativeExperience == ALWAYS_ON | AUTO | TICK_FLAG
  assert not apply_set_speed_tick(cp, False) and cp.alternativeExperience == ALWAYS_ON | AUTO
  cp = hw45(False, alt_exp=ALWAYS_ON)  # stock TACC
  assert not set_speed_tick_available(cp) and set_speed_tick_car(cp)
  assert not apply_set_speed_tick(cp, True) and cp.alternativeExperience == ALWAYS_ON
  for platform in (CAR.TESLA_MODEL_Y, CAR.TESLA_MODEL_3):
    cp = get_params(platform, gen1_fingerprint(), True)
    cp.alternativeExperience = TICK_FLAG  # whatever set it: not touched
    assert not apply_set_speed_tick(cp, False) and cp.alternativeExperience == TICK_FLAG


def test_a_hyundai_canfd_car_keeps_its_stock_hda_sync_bit():
  from openpilot.kovapilot.tests import test_lane_departure_haptic_1209 as ldw09
  for cp in (ldw09._ioniq9_cp(True), ldw09._ioniq9_cp(False), ldw09._sorento_cp(), ldw09._cp(), ldw09._cp(flags=ldw09.ANGLE)):
    apply_stock_hda_sync(cp, True)
    before = int(cp.alternativeExperience)
    for requested in (True, False):
      assert not apply_set_speed_tick(cp, requested)
      assert int(cp.alternativeExperience) == before


# ---- the bridge in card -----------------------------------------------------------------------------------------------------
class TickCard(Card):
  """card.Car.state_update on the HW4.5 CarParams with the tick flag (PCM cruise, the TACC number in cruiseState.speed and speedCluster
  as the car interface fills them), the accelerator sync on, the car controller's tick state in CI.CC."""

  def __init__(self, monkeypatch, *, cp=None, road_limit_mode=0):
    super().__init__(monkeypatch, mode=road_limit_mode)
    instance = self.car
    instance.CP = cp if cp is not None else hw45()
    instance.v_cruise_helper = VCruiseHelper(instance.CP)
    instance.cruise_accelerator_sync = CruiseAcceleratorSyncBridge(instance.v_cruise_helper)
    instance.road_limit_sync = RoadLimitSyncBridge(instance.v_cruise_helper, subscribe=False, path=road_limit_path(instance.CP))
    instance.cruise_sync_settings = (True, False, False)
    self.tacc = 60.0
    self.tick = SimpleNamespace(release_count=0)

  def step(self, speed_kph=60.0, *, enabled=True, buttons=(), brake=False, gas=False, main=True, cluster_ratio=1.0, tacc_on=True,
           gear=GearShifter.drive):
    if self.limit is not None and self.now >= self.next_nav_ns:
      self.car.road_limit_sync.receive(navigation_reader(self.limit), self.now)
    if self.now >= self.next_nav_ns:
      self.next_nav_ns += NAV_NS
    self.car.sm["carControl"] = car.CarControl(enabled=enabled, longActive=enabled and not gas)
    speed = max(self.tacc * CV.KPH_TO_MS, 1e-3)
    state = car.CarState(canValid=True, gasPressed=gas, brakePressed=brake, vEgo=speed_kph * CV.KPH_TO_MS,
                         vEgoCluster=speed_kph * CV.KPH_TO_MS, standstill=speed_kph == 0, gearShifter=gear,
                         cruiseState={"available": main, "enabled": tacc_on, "speed": speed, "speedCluster": speed},
                         buttonEvents=[{"type": kind, "pressed": pressed} for kind, pressed in buttons])
    self.car.CI = SimpleNamespace(update=lambda _: state, CC=SimpleNamespace(set_speed_tick=self.tick))
    out = self.car.state_update()[0]
    self.car.CC_prev = self.car.sm["carControl"]
    self.car.CS_prev = out
    self.now += STEP_NS
    return out

  def ramp(self, start, end, seconds, **kw):
    out = None
    n = round(seconds * 100)
    for i in range(n):
      out = self.step(start + (end - start) * (i + 1) / n, **kw)
    return out

  @property
  def held(self):
    return self.car.cruise_accelerator_sync.tesla_target_kph


def engaged(monkeypatch, **kw):
  drive = TickCard(monkeypatch, **kw)
  drive.step(enabled=False)
  drive.run(0.5)
  return drive


def targets(out):
  """carState.vCruise (the planner) and vCruiseCluster (hudControl.setSpeed: what the car controller raises the TACC number toward)"""
  return round(out.vCruise, 3), round(out.vCruiseCluster, 3)


def comma_screen(drive, out):
  """the set speed number the comma screen draws (kova_teslasetnum_1219: on a Tesla with TACC on the TACC number)"""
  return round(set_speed_kph(out, drive.car.CP), 3)


def test_the_target_follows_the_press_and_holds_above_the_tacc_number(monkeypatch):
  drive = engaged(monkeypatch)
  out = drive.ramp(60.0, 75.0, 3.0, gas=True)
  assert drive.held == 75.0 and targets(out) == (75.0, 75.0)  # from 150 ms on while pressed
  out = drive.step(75.0)  # released
  assert drive.held == 75.0 and targets(out) == (75.0, 75.0)
  assert drive.car.v_cruise_helper.v_cruise_kph == pytest.approx(60.0)  # the TACC number untouched
  for tacc in range(61, 75):  # the car raises it tick by tick
    drive.tacc = float(tacc)
    out = drive.run(0.6, speed_kph=75.0)
    assert drive.held == 75.0 and targets(out) == (75.0, 75.0), tacc
    assert comma_screen(drive, out) == float(tacc)  # the comma screen = the car screen = the TACC number (6688ea9ec)
  drive.tacc = 75.0
  out = drive.step(75.0)
  assert drive.held is None and targets(out) == (75.0, 75.0)
  out = drive.run(5.0, speed_kph=75.0)
  assert drive.held is None and targets(out) == (75.0, 75.0)


def test_the_tacc_number_climbing_does_not_end_the_press(monkeypatch):
  drive = engaged(monkeypatch)
  drive.ramp(60.0, 70.0, 2.0, gas=True)
  assert drive.held == 70.0
  for i in range(10):  # still pressed and faster, the car follows our ticks meanwhile
    drive.tacc = 61.0 + i
    drive.ramp(70.0 + i, 71.0 + i, 0.6, gas=True)
  assert drive.held == 80.0
  out = drive.step(80.0)
  assert targets(out) == (80.0, 80.0)


def test_a_step_of_5_past_the_target_keeps_following(monkeypatch):
  drive = engaged(monkeypatch)
  drive.ramp(60.0, 73.0, 2.0, gas=True)
  assert drive.held == 73.0
  drive.tacc = 75.0  # +5 steps: 65, 70, 75
  drive.step(73.0, gas=True)
  assert drive.held is None
  drive.ramp(73.0, 80.0, 1.0, gas=True)
  assert drive.held == 80.0  # the press goes on above the TACC number


@pytest.mark.parametrize("kind", ["brake", "tacc_off", "openpilot_off", "setting_off", "gear", "tacc_down", "controller", "disengage"])
def test_released(monkeypatch, kind):
  drive = engaged(monkeypatch)
  drive.ramp(60.0, 75.0, 2.0, gas=True)
  drive.step(75.0)
  assert drive.held == 75.0
  kw = {}
  if kind == "brake":
    kw["brake"] = True
  elif kind == "tacc_off":
    kw["tacc_on"] = False
  elif kind == "openpilot_off":
    kw["enabled"] = False
  elif kind == "setting_off":
    drive.car.cruise_sync_settings = (False, False, False)
  elif kind == "gear":
    kw["gear"] = GearShifter.neutral
  elif kind == "tacc_down":
    drive.tacc = 59.0  # the driver's wheel down
  elif kind == "controller":
    drive.tick.release_count += 1  # given up, or the driver's wheel seen by the car controller
  elif kind == "disengage":
    drive.car.cruise_sync_settings = (True, False, True)
  out = drive.step(75.0, **kw)
  assert drive.held is None, kind
  if kind not in ("tacc_off",):
    assert out.vCruise == pytest.approx(drive.tacc, abs=1e-3), kind
  drive.car.cruise_sync_settings = (True, False, False)
  out = drive.run(2.0, speed_kph=75.0)
  assert drive.held is None and out.vCruise == pytest.approx(drive.tacc, abs=1e-3), kind  # not again without a new press


def test_the_road_limit_target_owns_the_comma_target(monkeypatch):
  drive = TickCard(monkeypatch, road_limit_mode=1)
  drive.tacc = 84.0
  drive.limit = 69
  drive.step(84.0, enabled=False)
  out = drive.run(3.5, speed_kph=84.0)
  assert targets(out) == (69.0, 69.0)  # the road limit target (12/11)
  drive.ramp(84.0, 95.0, 2.0, gas=True)
  out = drive.step(95.0)
  # KOVA 12/20 장푸님 A(20:09:39 글 1584165886271553700, kova_teslalimitaccel_1220): 제한 목표 밑 누름 = 밟은 속도까지(TACC 위면 휠 올림), 그 제한 동안 유지
  assert targets(out) == (95.0, 95.0)  # the press over the road limit target: up to 95 (over the TACC number: the wheel tick target)
  assert drive.held == 95.0  # held for the ticks (no road limit target is left to drop it)
  drive.limit = None
  out = drive.run(2.0, speed_kph=90.0)
  assert drive.held == 95.0


# ---- other cars the same ----------------------------------------------------------------------------------------------------
class OldBridge:
  """d9d3d310a bridges/cruise_accelerator_sync.py CruiseAcceleratorSyncBridge.update, the code as it was (for the comparison)."""

  def __init__(self, cruise):
    self.cruise = cruise
    self.policy = CruiseAcceleratorSync()
    self.held_buttons = set()
    self.press_without_buttons = False
    self.gas_prev = False
    self.engaged_prev = False
    self.engaged_on_press = False

  def update(self, CS, CC, *, inputs_valid, cruise_engaged, enabled, stock_shadow, disengage_on_accelerator, is_metric):
    stock = self.cruise.CP.pcmCruise
    manual_input = bool(self.held_buttons)
    for button in CS.buttonEvents:
      button_type = button.type.raw
      if button_type in CRUISE_BUTTONS:
        manual_input = True
        if button.pressed:
          self.held_buttons.add(button_type)
        else:
          self.held_buttons.discard(button_type)
    if CS.gasPressed and not self.gas_prev:
      self.press_without_buttons = not manual_input
    elif not CS.gasPressed or manual_input:
      self.press_without_buttons = False
    if not CS.gasPressed or not cruise_engaged or manual_input:
      self.engaged_on_press = False
    elif not self.engaged_prev and not stock:
      self.engaged_on_press = True
    self.gas_prev = CS.gasPressed
    self.engaged_prev = cruise_engaged
    if self.engaged_on_press:
      self.policy.allow_held_press()
    if stock:
      mode_allowed = stock_shadow and CS.cruiseState.enabled and not CC.cruiseControl.cancel
    else:
      mode_allowed = enabled and self.cruise.CP.openpilotLongitudinalControl
    eligible = (mode_allowed and inputs_valid and cruise_engaged and not disengage_on_accelerator and
                CS.cruiseState.available and not stopped_or_braking(CS) and not CS.accFaulted and
                not (manual_input or CS.buttonEnable or CC.cruiseControl.resume))
    step_kph = 1.0 if is_metric else CV.MPH_TO_KPH
    target_kph = self.policy.update(
      eligible=eligible, can_arm=stock or CC.longActive, pressed=CS.gasPressed, speed_kph=CS.vEgo * CV.MS_TO_KPH,
      release_speed_kph=(CS.vEgoCluster if stock else cluster_speed(CS)) * CV.MS_TO_KPH,
      set_speed_kph=self.cruise.v_cruise_cluster_kph if stock else self.cruise.v_cruise_kph,
      step_kph=step_kph, max_speed_kph=V_CRUISE_MAX)
    if target_kph is not None:
      if stock:
        return target_kph
      if not is_metric:
        target_kph = round(target_kph * CV.KPH_TO_MPH) * IMPERIAL_INCREMENT
      target_kph = round(target_kph, 1)
      if target_kph > self.cruise.v_cruise_kph:
        self.cruise.v_cruise_kph = self.cruise.v_cruise_cluster_kph = target_kph
        self.policy.follow_setpoint(self.cruise.v_cruise_kph, step_kph)
    return None


def hyundai_cps():
  from opendbc.car.hyundai.interface import CarInterface
  from opendbc.car.hyundai.values import CAR as HYUNDAI
  cps = []
  for platform in HYUNDAI:
    for oplong in (False, True):
      cp = CarInterface.get_non_essential_params(str(platform))
      cp.openpilotLongitudinalControl = oplong
      cp.pcmCruise = not oplong
      cp.alternativeExperience = ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC  # the same bit as the Tesla flag: still the old path
      cps.append(cp)
  return cps


def test_every_hyundai_kia_platform_the_same(monkeypatch):
  cps = hyundai_cps()
  assert len(cps) >= 100
  buttons = list(CRUISE_BUTTONS) + [car.CarState.ButtonEvent.Type.unknown]
  for n, cp in enumerate(cps):
    rnd = random.Random(1219 + n)
    new_helper, old_helper = VCruiseHelper(cp), VCruiseHelper(cp)
    new, old = CruiseAcceleratorSyncBridge(new_helper), OldBridge(old_helper)
    assert not new.tesla_tick
    speed = 60.0
    for _ in range(2000):
      speed = min(max(speed + rnd.uniform(-2.0, 2.5), 0.0), 150.0)
      events = [{"type": rnd.choice(buttons), "pressed": rnd.random() < 0.5}] if rnd.random() < 0.03 else []
      CS = car.CarState(canValid=True, gasPressed=rnd.random() < 0.3, brakePressed=rnd.random() < 0.03, vEgo=speed * CV.KPH_TO_MS,
                        vEgoCluster=speed * 1.02 * CV.KPH_TO_MS, standstill=speed < 0.1, gearShifter=GearShifter.drive,
                        cruiseState={"available": rnd.random() < 0.95, "enabled": rnd.random() < 0.8,
                                     "speed": rnd.choice((0.0, 50.0, 80.0, 100.0)) * CV.KPH_TO_MS,
                                     "speedCluster": rnd.choice((0.0, 50.0, 80.0, 100.0)) * CV.KPH_TO_MS},
                        buttonEvents=events)
      CC = car.CarControl(enabled=rnd.random() < 0.9, longActive=rnd.random() < 0.8,
                          cruiseControl={"cancel": rnd.random() < 0.02, "resume": rnd.random() < 0.02})
      kw = {"inputs_valid": rnd.random() < 0.95, "cruise_engaged": rnd.random() < 0.9, "enabled": rnd.random() < 0.7,
            "stock_shadow": rnd.random() < 0.5, "disengage_on_accelerator": rnd.random() < 0.1, "is_metric": rnd.random() < 0.8}
      for helper in (new_helper, old_helper):
        helper.update_v_cruise(CS, CC.enabled, kw["is_metric"])
      a = new.update(CS, CC, tick=SimpleNamespace(release_count=rnd.randint(0, 3)), **kw)
      b = old.update(CS, CC, **kw)
      assert a == b
      assert (new_helper.v_cruise_kph, new_helper.v_cruise_cluster_kph) == (old_helper.v_cruise_kph, old_helper.v_cruise_cluster_kph)
      # card writes both into carState (float32), the new bridge then applies its (absent) Tesla target
      out_new = car.CarState(vCruise=float(new_helper.planner_v_cruise_kph), vCruiseCluster=float(new_helper.v_cruise_cluster_kph))
      out_old = car.CarState(vCruise=float(old_helper.planner_v_cruise_kph), vCruiseCluster=float(old_helper.v_cruise_cluster_kph))
      new.apply_tesla_target(out_new)
      new.drop_tesla_target()
      assert (out_new.vCruise, out_new.vCruiseCluster) == (out_old.vCruise, out_old.vCruiseCluster)
      assert new.tesla_target_kph is None


# ---- what KovaLink shows on the HW4.5: only the accelerator sync condition and its row moved (test_tesla_nudge_judged_1212 pins) ----------
OLD_JUDGE_1212 = {"tesla_hw45": "6c2e0e9382509419", "tesla_hw45_long": "da1b13ceb67887af"}  # its BASE_JUDGE before kova_teslatick_1219
SYNC = "cruise.accelerator_sync"


@pytest.mark.parametrize("name", sorted(OLD_JUDGE_1212))
def test_kovalink_shows_the_base_but_the_sync_row(monkeypatch, name):
  import dataclasses
  import hashlib
  import json
  from openpilot.kovapilot.tests import test_tesla_nudge_judged_1212 as nudge
  from openpilot.kovapilot.tests.test_tesla_auto_lane_change_1212 import judge
  cp = nudge.JUDGE_CARS[name]()
  new = judge(cp)
  real = sc.car_facts
  monkeypatch.setattr(sc, "car_facts", lambda c: dataclasses.replace(real(c), set_speed_tick=False))
  base = judge(cp)  # the wheel tick fact off = the d9d3d310a condition
  monkeypatch.setattr(sc, "car_facts", real)
  got = hashlib.sha256(json.dumps(nudge._without_new_1215(base), sort_keys=True, default=str).encode()).hexdigest()[:16]
  assert got == OLD_JUDGE_1212[name]
  for saved in (False, True):
    (states, result), (b_states, b_result) = new[saved], base[saved]
    assert {k for k in states if states[k] != b_states[k]} == {"openpilotCruiseSpeedOwner"}, saved
    assert states["openpilotCruiseSpeedOwner"] == states[sc.LONGITUDINAL] and b_states["openpilotCruiseSpeedOwner"] == sc.UNSUPPORTED
    assert {k for k in result if result[k] != b_result[k]} == {SYNC}, saved
    assert b_result[SYNC]["visibility"] == sc.UNSUPPORTED != result[SYNC]["visibility"]
