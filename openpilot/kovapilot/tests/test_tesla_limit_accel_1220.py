"""KOVA kova_teslalimitaccel_1220 (janpoo 12/20 19:45:23 글 1584159780568829993 '켜진 상태에서 악셀로 올려도 휠 올림 안 됨', 20:09:39 'A' 글
1584165886271553700, 20:22:58 '진행해' 글 1584169235683344635 = plan 20:19:34 글 1584168380980531212): the Tesla accelerator sync under a road
limit target follows the Hyundai/Kia rule (12/08 20:11:50 '운전자가 제한 속도이상으로 올리면 그냥 유지', 12/11 08:28:36 '같은 로직과 기준').
New tests only. card.Car.state_update on the HW4.5 (test_tesla_set_speed_tick_1219.TickCard) + the opendbc wheel tick controller
(TeslaSetSpeedTick, an idle page 1 frame every 0.1 s, hudControl.setSpeed = carState.vCruiseCluster as controlsd) + a mock car (the TACC
number +1 or +5 0.29 s after a tick while TACC is on):
1 limit 60, TACC 75: pressed to 70 and released -> comma 70, TACC 75, no tick; 70 while that limit lasts (60 s)
2 pressed to 80 -> the ticks raise TACC to 80 (mock car +1 and +5), comma = TACC, not lowered while that limit lasts
3 brake -> TACC standby -> engaged again (the same limit): 1 stays 70, 2 follows the TACC number
4 a different limit held 3 s syncs again and drops a held Tesla target; under 3 s nothing changes
5 no limit, the road limit sync off, the accelerator sync off, no flag = the ff433e067 code step by step (targets, ticks, TACC)
6 Hyundai/Kia (the accelerator sync and the road limit sync) = the ff433e067 code step by step
7 the driver's wheel under a limit = the ff433e067 code (the comma target moves as much)
8 2,000 random segments (seed 1220): a step where old != new comes only after a press over the comma target under a road limit target
  on the tick path; the stop conditions (the driver's wheel, brake, TACC off, openpilot off, not Drive) send no tick in the new code
9 the three descriptions (navigation.road_speed_limit_lower, engagement.auto_cruise, cruise.accelerator_sync)
KOVA kova_teslalimitaccel_1220: 테슬라 도로 제한 목표 밑 악셀 동기화 = 현대·기아 규칙 — 밟은 속도까지 콤마 목표(TACC 위면 휠 올림), 그 제한 동안 유지."""
import json
import random
from dataclasses import dataclass
from types import SimpleNamespace

import pytest

from opendbc.car.structs import car
from opendbc.car.tesla import stock_set_speed_tick as sst
from opendbc.car.tesla.stock_set_speed_tick import TICK_FLAG, TeslaSetSpeedTick
from openpilot.common.constants import CV
from openpilot.kovapilot.bridges.cruise_accelerator_sync import CRUISE_BUTTONS, CruiseAcceleratorSyncBridge, stopped_or_braking
from openpilot.kovapilot.config.kova_params import CATALOG_PATH
from openpilot.kovapilot.longitudinal.cluster_speed import cluster_speed
from openpilot.kovapilot.longitudinal.road_limit_sync import (BACK_UP_REACH_KPH, SET_EPS_KPH, RoadLimitTarget, _following, limit_number,
                                                             limit_set_kph)
from openpilot.kovapilot.tests import test_tesla_set_speed_tick_1219 as t19
from openpilot.selfdrive.car.cruise import IMPERIAL_INCREMENT, V_CRUISE_MAX, V_CRUISE_MIN

GearShifter = car.CarState.GearShifter
ENABLED, OVERRIDE, STANDBY = sst.ENABLED, sst.OVERRIDE, 1
ANSWER = 29  # the mock car takes a tick 0.29 s later (kova_teslatick_1219 mock)
targets = t19.targets


# ---- the ff433e067 code, as it was (the comparison) ------------------------------------------------------------------------
class OldBridge(CruiseAcceleratorSyncBridge):
  """ff433e067 bridges/cruise_accelerator_sync.py CruiseAcceleratorSyncBridge.update, the code as it was; _tesla_follow, apply_tesla_target,
  drop_tesla_target and accelerator_alone did not change. limit_kph is not looked at and nothing goes to the road limit target."""

  def update(self, CS, CC, *, inputs_valid, cruise_engaged, enabled, stock_shadow, disengage_on_accelerator, is_metric, tick=None,
             limit_kph=None):
    stock = self.cruise.CP.pcmCruise
    tesla_tick = stock and self.tesla_tick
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
    if tesla_tick:
      mode_allowed = enabled and CS.cruiseState.enabled and not CC.cruiseControl.cancel
    elif stock:
      mode_allowed = stock_shadow and CS.cruiseState.enabled and not CC.cruiseControl.cancel
    else:
      mode_allowed = enabled and self.cruise.CP.openpilotLongitudinalControl
    eligible = (mode_allowed and inputs_valid and cruise_engaged and not disengage_on_accelerator and
                CS.cruiseState.available and not stopped_or_braking(CS) and not CS.accFaulted and
                not (manual_input or CS.buttonEnable or CC.cruiseControl.resume))
    step_kph = 1.0 if is_metric else CV.MPH_TO_KPH
    set_speed_kph = self.cruise.v_cruise_cluster_kph if stock else self.cruise.v_cruise_kph
    if tesla_tick:
      set_speed_kph = self._tesla_follow(CS, eligible, set_speed_kph, step_kph, tick)
    target_kph = self.policy.update(
      eligible=eligible, can_arm=stock or CC.longActive, pressed=CS.gasPressed, speed_kph=CS.vEgo * CV.MS_TO_KPH,
      release_speed_kph=(CS.vEgoCluster if stock else cluster_speed(CS)) * CV.MS_TO_KPH, set_speed_kph=set_speed_kph,
      step_kph=step_kph, max_speed_kph=V_CRUISE_MAX)
    if target_kph is not None:
      if tesla_tick:
        self.tesla_target_kph = target_kph
        self.policy.follow_setpoint(target_kph, step_kph)
        return None
      if stock:
        return target_kph
      if not is_metric:
        target_kph = round(target_kph * CV.KPH_TO_MPH) * IMPERIAL_INCREMENT
      target_kph = round(target_kph, 1)
      if target_kph > self.cruise.v_cruise_kph:
        self.cruise.v_cruise_kph = self.cruise.v_cruise_cluster_kph = target_kph
        self.policy.follow_setpoint(self.cruise.v_cruise_kph, step_kph)
    return None


@dataclass
class OldTarget(RoadLimitTarget):
  """ff433e067 longitudinal/road_limit_sync.py RoadLimitTarget.target, the code as it was (set_speed did not change); accel_kph is not
  looked at."""

  def target(self, sync, *, now_ns, mode, limit_kph, is_metric, engaged, driving, buttons, set_kph, speed_kph, accel_kph=None):
    if engaged and self.cap_kph is not None and self.number_prev_kph is not None:
      moved = set_kph - self.number_prev_kph
      if abs(moved) > SET_EPS_KPH:
        self.cap_kph = max(self.cap_kph + moved, float(V_CRUISE_MIN))
    current = set_kph if self.cap_kph is None else min(self.cap_kph, set_kph)
    lowered = sync.update(now_ns=now_ns, mode=mode, limit_kph=limit_kph, is_metric=is_metric, engaged=engaged, driving=driving,
                          buttons=buttons, set_kph=current)
    number = limit_number(limit_kph, is_metric)
    if lowered is not None:
      self.cap_kph = lowered
    elif (self.cap_kph is not None and number is not None and
          _following(sync, now_ns=now_ns, mode=mode, number=number, driving=driving, buttons=buttons)):
      limit_set = limit_set_kph(number, is_metric)
      back = min(set_kph, limit_set)
      if back > current + SET_EPS_KPH and limit_set <= speed_kph + BACK_UP_REACH_KPH:
        self.cap_kph = sync.set_prev_kph = back
    if engaged and self.cap_kph is not None and self.cap_kph >= set_kph - SET_EPS_KPH:
      self.cap_kph = None
    self.number_prev_kph = set_kph if engaged else None
    return min(self.cap_kph, set_kph) if engaged and self.cap_kph is not None else None


# ---- card + the wheel tick controller + a mock car ------------------------------------------------------------------------
class Sim:
  def __init__(self, monkeypatch, *, old=False, step_up=1, cp=None, road_limit_mode=1, tacc=75.0):
    self.drive = t19.TickCard(monkeypatch, cp=cp, road_limit_mode=road_limit_mode)
    instance = self.drive.car
    self.old = old
    if old:
      instance.cruise_accelerator_sync = OldBridge(instance.v_cruise_helper)
      instance.road_limit_sync.target = OldTarget()
    self.tick = self.drive.tick = TeslaSetSpeedTick()
    self.drive.tacc = tacc
    self.step_up = step_up
    self.frame = 0
    self.pending: list[tuple[int, int]] = []
    self.sent: list[int] = []

  def step(self, speed_kph, *, enabled=True, brake=False, gas=False, tacc_on=True, gear=GearShifter.drive, wheel=0):
    drive = self.drive
    while self.pending and self.pending[0][0] <= self.frame:
      up = self.pending.pop(0)[1]
      if tacc_on:
        drive.tacc = min(drive.tacc + up, 150.0)
    if wheel:
      drive.tacc = max(drive.tacc + wheel, 25.0)  # the driver's wheel: the car takes it at once
    out = drive.step(speed_kph, enabled=enabled, brake=brake, gas=gas, tacc_on=tacc_on, gear=gear)
    if self.old and type(self.drive.car.road_limit_sync.target) is RoadLimitTarget:
      self.drive.car.road_limit_sync.target = OldTarget()  # the bridge made a fresh one (the setting off and on)
    CC = car.CarControl(enabled=enabled)
    CC.hudControl.setSpeed = float(out.vCruiseCluster) * CV.KPH_TO_MS  # controlsd
    frames = []
    if wheel:
      frames.append((sst.SWC_ADDR, sst.UP_FRAME, sst.CANBUS.vehicle))  # a real page 1 frame that is not the idle form
    elif self.frame % 10 == 0:
      frames.append((sst.SWC_ADDR, sst.IDLE_FRAME, sst.CANBUS.vehicle))
    self.tick.observe([(0, frames)])
    state = SimpleNamespace(out=out, gen2_tacc_engaged=tacc_on, gen2_cruise_state=(OVERRIDE if gas else ENABLED) if tacc_on else STANDBY,
                            autopark=False, gen2_swc_driver_age=1_000_000)
    settings = drive.car.cruise_sync_settings
    sent = self.tick.update(self.frame, CC, state, settings[0] and not settings[2], None)
    if sent is not None:
      self.sent.append(self.frame)
      self.pending.append((self.frame + ANSWER, self.step_up))
    self.frame += 1
    return out, sent

  def run(self, seconds, speed_kph, **kw):
    out = None
    for _ in range(max(round(seconds * 100), 1)):
      out = self.step(speed_kph, **kw)[0]
    return out

  def ramp(self, start, end, seconds, **kw):
    out = None
    n = max(round(seconds * 100), 1)
    for i in range(n):
      out = self.step(start + (end - start) * (i + 1) / n, **kw)[0]
    return out

  @property
  def press_kph(self):
    return self.drive.car.cruise_accelerator_sync.tesla_limit_press_kph


def snapshot(sim, out, sent):
  return (round(float(out.vCruise), 3), round(float(out.vCruiseCluster), 3), sent, sim.drive.tacc, sim.drive.held)


def limited(monkeypatch, *, limit=60, speed=60.0, **kw):
  """limit 60, TACC 75 at 60 km/h: after the limit held 3 s the road limit target is the comma target (12/11)"""
  sim = Sim(monkeypatch, **kw)
  sim.drive.limit = limit
  sim.step(speed, enabled=False)
  out = sim.run(3.5, speed)
  assert targets(out) == (float(limit), float(limit)) and sim.drive.tacc == 75.0 and sim.sent == []
  return sim


# ---- 1 under the TACC number: the comma target only --------------------------------------------------------------------------
def test_1_pressed_under_tacc_the_comma_target_only(monkeypatch):
  sim = limited(monkeypatch)
  sim.ramp(60.0, 70.0, 3.0, gas=True)
  out = sim.run(0.01, 70.0)  # released
  assert targets(out) == (70.0, 70.0) and sim.drive.tacc == 75.0 and sim.sent == [] and sim.drive.held is None
  for _ in range(60):  # the same limit for a minute
    out = sim.run(1.0, 70.0)
    assert targets(out) == (70.0, 70.0) and sim.drive.tacc == 75.0
  assert sim.sent == []


# ---- 2 over the TACC number: the ticks -------------------------------------------------------------------------------------
@pytest.mark.parametrize("step_up, ticks", [(1, 5), (5, 1)])
def test_2_pressed_over_tacc_the_ticks_raise_it(monkeypatch, step_up, ticks):
  sim = limited(monkeypatch, step_up=step_up)
  held = []
  for i in range(300):
    sim.step(60.0 + 20.0 * (i + 1) / 300, gas=True)
    held.append(sim.drive.held)
  assert any(h is not None for h in held)  # over TACC + 0.5 while pressed: the held target (the ticks)
  sim.run(0.01, 80.0)
  out = sim.run(10.0, 80.0)
  assert sim.drive.tacc == 80.0 and targets(out) == (80.0, 80.0) and sim.drive.held is None
  assert len(sim.sent) == ticks
  for _ in range(60):  # not lowered while that limit lasts
    out = sim.run(1.0, 80.0)
    assert targets(out) == (80.0, 80.0) and sim.drive.tacc == 80.0
  assert len(sim.sent) == ticks


# ---- 3 brake, TACC standby and engaged again under the same limit ------------------------------------------------------------
@pytest.mark.parametrize("pressed_to, tacc, comma", [(70.0, 75.0, 70.0), (80.0, 80.0, 80.0)])
def test_3_brake_and_engaged_again_keep_it(monkeypatch, pressed_to, tacc, comma):
  sim = limited(monkeypatch)
  sim.ramp(60.0, pressed_to, 3.0, gas=True)
  sim.run(10.0, pressed_to)
  assert sim.drive.tacc == tacc
  sim.run(1.0, pressed_to - 5, brake=True, enabled=False, tacc_on=False)  # TACC standby, openpilot off
  sim.run(2.0, pressed_to - 5, enabled=False, tacc_on=False)
  sent = len(sim.sent)
  out = sim.run(10.0, pressed_to - 5)  # TACC on again at its number
  assert sim.drive.tacc == tacc and targets(out) == (comma, comma) and len(sim.sent) == sent


# ---- 4 a different limit ----------------------------------------------------------------------------------------------------
def test_4_a_different_limit_held_3_s_syncs_again(monkeypatch):
  sim = limited(monkeypatch)
  sim.ramp(60.0, 70.0, 3.0, gas=True)
  sim.run(1.0, 70.0)
  sim.drive.limit = 50
  out = sim.run(2.5, 70.0)
  assert targets(out) == (70.0, 70.0)  # under 3 s: as it was
  out = sim.run(1.0, 70.0)
  assert targets(out) == (50.0, 50.0) and sim.drive.tacc == 75.0  # held 3 s: synced to it (the Hyundai/Kia rule)


def test_4_a_lowered_new_limit_drops_the_held_tesla_target(monkeypatch):
  drive = t19.TickCard(monkeypatch, road_limit_mode=1)  # no mock car: the TACC number stays, the target stays held
  drive.tacc, drive.limit = 75.0, 60
  drive.step(60.0, enabled=False)
  out = drive.run(3.5, speed_kph=60.0)
  assert targets(out) == (60.0, 60.0)
  drive.ramp(60.0, 80.0, 3.0, gas=True)
  out = drive.step(80.0)
  assert drive.held == 80.0 and targets(out) == (80.0, 80.0)
  drive.limit = 50
  out = drive.run(2.5, speed_kph=80.0)
  assert drive.held == 80.0 and targets(out) == (80.0, 80.0)  # under 3 s: kept
  out = drive.run(1.0, speed_kph=80.0)
  assert drive.held is None and targets(out) == (50.0, 50.0)  # the new road limit target drops it (as before)


# ---- 5 the cases that stay as before (step by step with the ff433e067 code) -------------------------------------------------
SCRIPT = (
  (0.01, 60, 60, {"enabled": False}), (3.5, 60, 60, {}),
  (3.0, 60, 70, {"gas": True}), (2.0, 70, 70, {}),
  (3.0, 70, 85, {"gas": True}), (8.0, 85, 85, {}),
  (1.0, 85, 70, {"brake": True, "enabled": False, "tacc_on": False}), (1.0, 70, 70, {"enabled": False, "tacc_on": False}),
  (4.0, 70, 70, {}), (0.01, 70, 70, {"wheel": 1}), (2.0, 70, 70, {}), (0.01, 70, 70, {"wheel": -1}), (2.0, 70, 70, {}),
  (2.0, 70, 95, {"gas": True}), (0.5, 95, 95, {"gear": GearShifter.neutral}), (5.0, 95, 95, {}),
  (2.0, 95, 75, {"gas": True}), (3.0, 75, 75, {}), (3.0, 75, 0, {"brake": True}), (2.0, 0, 30, {}),
)


def scripted(sim, script=SCRIPT, limits=None):
  rows = []
  for n, (seconds, start, end, kw) in enumerate(script):
    if limits is not None:
      sim.drive.limit = limits[n % len(limits)]
    steps = max(round(seconds * 100), 1)
    for i in range(steps):
      speed = start + (end - start) * (i + 1) / steps
      out, sent = sim.step(speed, **{**kw, "wheel": kw.get("wheel", 0) if i == 0 else 0})
      rows.append(snapshot(sim, out, sent))
  return rows


def case_sims(monkeypatch, case, old, step_up):
  kw = {"old": old, "step_up": step_up}
  if case == "sync_off":
    kw["road_limit_mode"] = 0
  if case == "no_flag":
    kw["cp"] = t19.hw45(alt_exp=t19.ALWAYS_ON | t19.AUTO)
  sim = Sim(monkeypatch, **kw)
  if case == "setting_off":
    sim.drive.car.cruise_sync_settings = (False, False, False)
  return sim


@pytest.mark.parametrize("step_up", [1, 5])
@pytest.mark.parametrize("case", ["no_limit", "sync_off", "setting_off", "no_flag"])
def test_5_no_limit_sync_off_setting_off_no_flag_as_before(monkeypatch, case, step_up):
  limits = None if case == "no_limit" else (60, 60, 60, 50, 60, 70)
  got, sims = [], []
  for old in (False, True):  # one after the other: each card reads its own clock (Card patches card.time to the newest)
    sims.append(case_sims(monkeypatch, case, old, step_up))
    got.append(scripted(sims[-1], limits=limits))
  assert got[0] == got[1], case
  assert len(got[0]) > 4000
  if case == "no_limit":
    assert sims[0].sent, "the ticks of the TACC path ran"


def test_5_lockstep_no_limit_every_step(monkeypatch):
  """the same as above in lockstep (both bridges see the same clock step by step)"""
  new, old = Sim(monkeypatch), Sim(monkeypatch, old=True)
  for seconds, start, end, kw in SCRIPT:
    steps = max(round(seconds * 100), 1)
    for i in range(steps):
      speed = start + (end - start) * (i + 1) / steps
      step_kw = {**kw, "wheel": kw.get("wheel", 0) if i == 0 else 0}
      a, b = new.step(speed, **step_kw), old.step(speed, **step_kw)
      assert snapshot(new, *a) == snapshot(old, *b)
      assert new.press_kph is None


# ---- 6 Hyundai/Kia the same ---------------------------------------------------------------------------------------------
def test_6_hyundai_kia_accelerator_and_road_limit_sync_as_before(monkeypatch):
  cps = t19.hyundai_cps()
  picked = [cp for n, cp in enumerate(cps) if n % 29 in (0, 1)]
  assert len(picked) >= 10 and any(cp.openpilotLongitudinalControl for cp in picked) and any(cp.pcmCruise for cp in picked)
  buttons = list(CRUISE_BUTTONS)
  for n, cp in enumerate(picked):
    rnd = random.Random(1220 + n)
    new = t19.TickCard(monkeypatch, cp=cp, road_limit_mode=1)
    old = t19.TickCard(monkeypatch, cp=cp, road_limit_mode=1)
    old.car.cruise_accelerator_sync = OldBridge(old.car.v_cruise_helper)
    old.car.road_limit_sync.target = OldTarget()
    speed, limit = 60.0, 60
    for drive in (new, old):
      drive.tacc, drive.limit = 80.0, limit
    for step in range(2000):
      gas = rnd.random() < 0.3
      speed = min(max(speed + (rnd.uniform(-0.1, 0.4) if gas else rnd.uniform(-0.3, 0.2)), 0.0), 140.0)
      if rnd.random() < 0.003:
        limit = rnd.choice((None, 50, 60, 70, 90))
      kw = {"gas": gas, "brake": rnd.random() < 0.01, "enabled": rnd.random() < 0.98,
            "buttons": ((rnd.choice(buttons), rnd.random() < 0.5),) if rnd.random() < 0.01 else ()}
      outs = []
      for drive in (new, old):
        drive.limit = limit
        out = drive.step(speed, **kw)
        if type(drive.car.road_limit_sync.target) is RoadLimitTarget and drive is old:
          drive.car.road_limit_sync.target = OldTarget()
        outs.append((round(float(out.vCruise), 3), round(float(out.vCruiseCluster), 3), drive.car.v_cruise_helper.v_cruise_kph,
                     drive.car.v_cruise_helper.v_cruise_cluster_kph, drive.car.road_limit_sync.target_kph))
      assert outs[0] == outs[1], (cp.carFingerprint, step)
      assert new.car.cruise_accelerator_sync.tesla_limit_press_kph is None


# ---- 7 the driver's wheel under a limit ----------------------------------------------------------------------------------
def test_7_the_drivers_wheel_under_a_limit_as_before(monkeypatch):
  new = limited(monkeypatch)
  old = limited(monkeypatch, old=True)
  rows = [[], []]
  for wheel in (1, 1, -1, 1, -2):
    for i in range(150):
      for k, sim in enumerate((new, old)):
        out, sent = sim.step(60.0, wheel=wheel if i == 0 else 0)
        rows[k].append(snapshot(sim, out, sent))
  assert rows[0] == rows[1]
  assert rows[0][-1][:2] == (60.0, 60.0) and new.drive.tacc == 75.0  # 60 +1 +1 -1 +1 -2 (the comma target moves as much)
  assert rows[0][149][:2] == (61.0, 61.0) and new.sent == []


# ---- 8 random segments ------------------------------------------------------------------------------------------------------
def test_8_random_segments_differ_only_after_a_press_over_the_limit_target(monkeypatch):
  rnd = random.Random(1220)
  segments = steps = episodes = pressed_over = differing = 0
  stop_steps = 0
  while segments < 2000:
    episodes += 1
    tacc, step_up, limit = float(rnd.choice((60, 70, 75, 80, 90))), rnd.choice((1, 5)), rnd.choice((50, 60, 70))
    new, old = Sim(monkeypatch, step_up=step_up, tacc=tacc), Sim(monkeypatch, old=True, step_up=step_up, tacc=tacc)
    speed, explained, start_limit = float(limit), False, limit
    warm = [{"enabled": False}] + [{}] * 350
    plan = []
    for _ in range(rnd.randint(20, 60)):
      segments += 1
      kw = {"gas": rnd.random() < 0.35, "brake": rnd.random() < 0.05, "tacc_on": rnd.random() < 0.96, "enabled": rnd.random() < 0.96,
            "gear": GearShifter.drive if rnd.random() < 0.97 else GearShifter.neutral}
      if not kw["tacc_on"]:
        kw["enabled"] = False
      wheel = rnd.choice((1, -1)) if rnd.random() < 0.04 else 0
      if rnd.random() < 0.05:
        limit = rnd.choice((None, 50, 60, 70, 90))
      setting = rnd.random() < 0.97
      for i in range(rnd.randint(5, 60)):
        plan.append((kw, wheel if i == 0 else 0, limit, setting))
    for kw, wheel, limit_now, setting in [(w, 0, start_limit, True) for w in warm] + plan:
      gas, brake = kw.get("gas", False), kw.get("brake", False)
      speed = min(max(speed + (rnd.uniform(0.0, 0.25) if gas else rnd.uniform(-0.12, 0.08)) - (0.3 if brake else 0.0), 0.0), 140.0)
      rows = []
      for sim in (new, old):
        sim.drive.limit = limit_now
        sim.drive.car.cruise_sync_settings = (setting, False, False)
        out, sent = sim.step(speed, wheel=wheel, **kw)
        rows.append(snapshot(sim, out, sent))
      steps += 1
      if new.press_kph is not None:
        explained = True
        pressed_over += 1
      if rows[0] != rows[1]:
        assert explained, (episodes, steps, rows)
        differing += 1
      stopped = (wheel or brake or not kw.get("tacc_on", True) or not kw.get("enabled", True) or
                 kw.get("gear", GearShifter.drive) != GearShifter.drive)
      if stopped:
        stop_steps += 1
        assert rows[0][2] is None, (episodes, steps)  # no tick on a stop condition
  assert segments >= 2000 and steps > 50_000 and episodes >= 40
  assert pressed_over > 100 and differing > 1000 and stop_steps > 5000, (pressed_over, differing, stop_steps)
  print(f"test_8 segments={segments} steps={steps} episodes={episodes} pressed_over={pressed_over} differing={differing} stop_steps={stop_steps}")


# ---- 9 the descriptions ---------------------------------------------------------------------------------------------------
def test_9_the_three_descriptions():
  settings = {s["key"]: s for s in json.loads(CATALOG_PATH.read_text(encoding="utf-8"))["settings"]}
  limit, auto, sync = (settings[k]["description"] for k in ("navigation.road_speed_limit_lower", "engagement.auto_cruise",
                                                            "cruise.accelerator_sync"))
  assert "크루즈 악셀 동기화를 켠 채 시동했으면(휠 올림) 악셀로 콤마 목표보다 빠르게 가속한 뒤 페달을 놓으면 콤마 목표를 그 속도까지" in limit["ko"]
  assert "(TACC 보다 빠르면 휠 올림으로 TACC 도 그 속도까지), 그 제한이 이어지는 동안 다시 낮추지 않습니다." in limit["ko"]
  assert "accelerating above the comma target and releasing the pedal raises the comma target to that speed" in limit["en"]
  assert "(above the TACC number the wheel tick raises TACC to it too), and it is not lowered again while that limit lasts." in limit["en"]
  # KOVA kova_autocruisetext_1220 (janpoo 12/20 21:28:15 'A'): the release as the code (kova_teslaliftfix_1214) - '밟는 순간' -> '떼면'
  assert "TACC가 대기(회색)일 때 가속 페달을 떼면" in auto["ko"] and "시속 25 km를 넘을 때" not in auto["ko"]
  assert "'앞차 없이 켜는 속도'(기본 시속 25 km) 밑에서는 콤마가 앞차를 볼 때만" in auto["ko"]
  assert "standby (gray) in Drive, comma sends" in auto["en"] and "above 25 km/h" not in auto["en"]
  assert "below 'Speed to start without a lead', default 25 km/h, only while comma sees a car ahead" in auto["en"]
  assert "테슬라에서는 켜는 것만 다음 시동부터이고, 끄는 것은 바로 적용됩니다." in sync["ko"] and "켬은 다음 시동부터" not in sync["ko"]
  assert "On the Tesla only turning it on waits for the next start; turning it off applies at once." in sync["en"]
  assert "turning it on applies from the next start" not in sync["en"]
  assert sync["ko"].endswith("주행 중에도 바로 적용됩니다(가속 페달을 밟고 있으면 놓은 뒤부터).")  # the last sentence as before


def test_9_the_flag_and_the_bridge_defaults():
  """the new keyword arguments default to the old behaviour: no limit_kph, no accel_kph"""
  cp = t19.hw45()
  assert cp.alternativeExperience & TICK_FLAG
  bridge = CruiseAcceleratorSyncBridge(t19.VCruiseHelper(cp))
  assert bridge.tesla_tick and bridge.tesla_limit_press_kph is None
