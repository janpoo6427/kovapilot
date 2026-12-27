"""KOVA kova_engagesound_1220 (janpoo 12/20 13:47:22 '처음 켜질 때는 소리나게 A로 반영해줘' 글 1584069680132399127, 14:14:39 '꺼질때도
소리도 현대기아처럼' 글 1584076547747348533): one rule of the engage sound on every car, and the Tesla brake end as on Hyundai/Kia.

- the first engagement of this ignition plays the engage sound on every path (the comma longitudinal automatic start too, before quiet)
- later, comma engaging by itself is quiet: the pedal resume (brake release, accelerator) as before, and on the stock automatic cruise
  path (Tesla wheel press, Hyundai/Kia SET press copies) the car's cruise coming on (pcmEnable) within 1.0 s after comma's press
- the driver's own press keeps the sound: in the same step, or (stock path) a driver press between comma's press and the engagement
- 1.01 s after comma's press, or a pcmEnable without comma's press, keeps the sound
- Tesla stock automatic cruise: the brake alone ending TACC plays no sound (pedalPressed, pcmDisable or both), the alerts are shown;
  a fault in the same step, the cancel button, or the automatic cruise off keep the sound
- Hyundai/Kia disengage sounds stay as before (comma longitudinal and stock longitudinal)
- random steps: only the sounds of those cells change - engagement, state, alert types and texts are the same as before
KOVA: 모든 차 한 규칙(시동 뒤 첫 켜짐 소리·그 뒤 콤마 다시 켬 조용·운전자 누름 소리) + 테슬라 브레이크 꺼짐 소리 뺌(화면 알림 그대로).
"""
import random
from types import SimpleNamespace

import pytest
from opendbc.car.hyundai.interface import CarInterface as HyundaiInterface
from opendbc.car.hyundai.tests.test_canfd_angle_capability import angle_fingerprint
from opendbc.car.hyundai.values import CAR as HYUNDAI
from opendbc.car.structs import car
from opendbc.car.tesla.stock_auto_cruise import IDLE_FRAME, PRESS_FRAME, TeslaAutoCruise
from opendbc.car.tesla.tests.test_gen2_layout import gen2_fingerprint, get_params
from opendbc.car.tesla.values import CAR as TESLA

from openpilot.cereal import custom, log
from openpilot.cereal.services import SERVICE_LIST
from openpilot.kovapilot.addon.card import CarAddon
from openpilot.kovapilot.bridges import auto_engage_runtime as runtime_module
from openpilot.kovapilot.bridges.auto_cruise_press import SERVICE, AutoCruisePresses, AutoCruisePressReader, driver_pressed
from openpilot.kovapilot.bridges.auto_engage_runtime import (PEDAL_PRESSED, QUIET_BRAKE_ALERT_TYPES, QUIET_ENGAGE_ALERT_TYPES,
                                                             QUIET_STOCK_ENGAGE_ALERT_TYPES, QUIET_TESLA_BRAKE_ALERT_TYPES,
                                                             AutoEngageRuntime)
from openpilot.kovapilot.config import auto_engage_settings
from openpilot.kovapilot.config.kova_params import AUTO_CRUISE_KEY
from openpilot.kovapilot.tests.test_auto_engage import DRIVE_WAIT_STEPS, Inputs, SelfdriveStep
from openpilot.kovapilot.tests.test_auto_engage_brake_sound import Drive
from openpilot.kovapilot.tests.test_pedal_resume import SETTLE_NS
from openpilot.kovapilot.vehicle.stock_auto_cruise import apply_stock_auto_cruise
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.selfdrive.selfdrived.events import ET, EVENTS, AudibleAlert, Events

EventName = log.OnroadEvent.EventName
ButtonType = car.CarState.ButtonEvent.Type
STEP_NS = 100_000_000
S = 1_000_000_000


def tesla_cp(alpha_long=False):
  cp = get_params(TESLA.TESLA_MODEL_Y_HW45, gen2_fingerprint(), alpha_long)
  assert apply_stock_auto_cruise(cp, True)
  return cp


def hyundai_stock_cp():
  cp = HyundaiInterface.get_params(HYUNDAI.HYUNDAI_IONIQ_9, angle_fingerprint(), [], False, False, False)
  assert apply_stock_auto_cruise(cp, True)
  return cp


class Stock:
  """One selfdrived step chain with the real state machine and alerts (test_auto_engage_brake_sound.Drive) on the stock automatic
  cruise path of a CarParams; card's press times come in through the reader (receive), the car events are given per step."""

  def __init__(self, monkeypatch, tmp_path, cp, *, auto_cruise=True):
    monkeypatch.setattr(auto_engage_settings, "status_path", lambda: tmp_path / "auto-engage.json")
    params = SimpleNamespace(get=lambda key, **kwargs: 40 if key == "InitialCruiseSpeedKph" else {
      "schemaVersion": 1, "revision": 0, "values": {AUTO_CRUISE_KEY: int(auto_cruise)},
    })
    pandas = [log.PandaState.new_message(safetyModel=str(c.safetyModel), safetyParam=int(c.safetyParam), controlsAllowed=True,
                                         alternativeExperience=int(cp.alternativeExperience)) for c in cp.safetyConfigs]
    sm = Inputs(
      deviceState=log.DeviceState.new_message(started=True, startedMonoTime=1_000_000_000),
      pandaStates=pandas,
      driverMonitoringState=log.DriverMonitoringState.new_message(),
      kovaDriverMonitoring=custom.KovaDriverMonitoring.new_message(),
      longitudinalPlan=log.LongitudinalPlan.new_message(),
      carControl=car.CarControl.new_message(),
      modelV2=log.ModelDataV2.new_message(),
      radarState=log.RadarState.new_message(),
    )
    sm.valid = dict.fromkeys(sm, True)
    sm.alive = dict.fromkeys(sm, True)
    sm.logMonoTime = {}
    sm.updated = {"pandaStates": False}
    sm.all_checks = lambda services=None: True
    sm.frame = 0
    self.sm = sm
    self.rt = SelfdriveStep(monkeypatch, cp, params, sm)
    sd = self.sd = self.rt.sd
    del sd.update_alerts  # the real alerts
    sd.AM = AlertManager()
    sd.personality = log.LongitudinalPersonality.standard
    sd.is_metric = True
    sd.disengage_on_accelerator = False
    sd.always_lateral = None
    sd.auto_cruise_press = AutoCruisePressReader(subscribe=False)
    self.cs = self.rt.cs
    self.cs.gearShifter = "drive"
    self.cs.standstill = False
    self.cs.vEgo = self.cs.vEgoCluster = 20.0
    for _ in range(int(SETTLE_NS / STEP_NS) + 1):
      self.step()
    assert sd.auto_engage.stock and not sd.enabled

  def step(self, *event_names):
    self.sm.frame += 10
    self.rt.now_ns += STEP_NS
    self.sd.events = Events()
    for name in event_names:
      self.sd.events.add(name)
    self.sm.logMonoTime.update(dict.fromkeys(self.sm, self.rt.now_ns))
    self.sd.step()
    return self.sd.enabled

  def sound(self):
    return self.sd.AM.current_alert.audible_alert

  def presses(self, comma_ago_s=None, driver_ago_s=None):
    """card's times as seen at the next step (seconds before it, None: none)"""
    now = self.rt.now_ns + STEP_NS
    self.sd.auto_cruise_press.receive(0 if comma_ago_s is None else now - int(comma_ago_s * S),
                                      0 if driver_ago_s is None else now - int(driver_ago_s * S))

  def engage(self, *events, comma_ago_s=None, driver_ago_s=None, buttons=()):
    self.presses(comma_ago_s, driver_ago_s)
    self.cs.buttonEvents = [car.CarState.ButtonEvent(type=b, pressed=False) for b in buttons]
    assert self.step(EventName.pcmEnable, *events)
    self.cs.buttonEvents = []
    sound = self.sound()
    for _ in range(3):  # the engage alert runs out
      assert self.step()
    return sound

  def brake(self, *events):
    self.cs.brakePressed = True
    assert not self.step(*events)
    sound, alert_type = self.sound(), self.sd.AM.current_alert.alert_type
    self.cs.brakePressed = False
    for _ in range(3):
      assert not self.step()
    return sound, alert_type


@pytest.fixture(params=["tesla", "tesla_long", "hyundai_stock"])
def stock(request, monkeypatch, tmp_path):
  cp = {"tesla": lambda: tesla_cp(False), "tesla_long": lambda: tesla_cp(True), "hyundai_stock": hyundai_stock_cp}[request.param]()
  return Stock(monkeypatch, tmp_path, cp)


def _engaged_once(d):
  """the first engagement of this ignition (the driver's: no comma press), then the brake ends it"""
  assert d.engage() == AudibleAlert.engage
  d.brake(EventName.pedalPressed, EventName.pcmDisable)


# ① the first engagement of this ignition plays the engage sound

def test_first_comma_longitudinal_automatic_start_plays_the_engage_sound(monkeypatch, tmp_path):
  d = Drive(monkeypatch, tmp_path, engage=False, gear="park")
  d.cs.gearShifter = "drive"
  d.cs.standstill = False
  d.cs.vEgo = d.cs.vEgoCluster = 15.0
  for _ in range(DRIVE_WAIT_STEPS):
    d.step()
  for _ in range(11):
    assert not d.step()
  d.cs.gasPressed = True
  assert d.step()
  assert d.sound() == AudibleAlert.engage
  # the next re-engagement of this ignition by itself is quiet again
  d.cs.gasPressed = False
  for _ in range(3):
    assert d.step()
  sounds, _ = d.brake()
  assert sounds == [AudibleAlert.none] * len(sounds)
  d.cs.brakePressed = False
  assert d.step()
  assert d.sound() == AudibleAlert.none


def test_first_stock_engagement_after_comma_press_plays_the_engage_sound(stock):
  assert stock.engage(comma_ago_s=0.3) == AudibleAlert.engage


def test_a_new_ignition_plays_the_first_engage_sound_again(stock):
  _engaged_once(stock)
  assert stock.engage(comma_ago_s=0.3) == AudibleAlert.none
  stock.brake(EventName.pedalPressed)
  stock.sm["deviceState"] = log.DeviceState.new_message(started=True, startedMonoTime=stock.rt.now_ns)  # the next ignition
  for _ in range(15):  # comma getting ready again (1 s)
    stock.step()
  assert stock.engage(comma_ago_s=0.3) == AudibleAlert.engage


# ② later, comma engaging by itself is quiet

def test_comma_longitudinal_pedal_resume_stays_quiet(monkeypatch, tmp_path):
  d = Drive(monkeypatch, tmp_path)  # the driver's MAIN engaged first
  d.brake()
  d.cs.brakePressed = False
  assert d.step()
  assert d.sound() == AudibleAlert.none


@pytest.mark.parametrize("ago", [0.0, 0.07, 0.3, 1.0])
def test_stock_engagement_within_a_second_of_comma_press_is_quiet(stock, ago):
  _engaged_once(stock)
  assert stock.engage(comma_ago_s=ago) == AudibleAlert.none
  assert stock.sd.enabled


def test_quiet_stock_engagement_keeps_everything_but_the_sound(stock):
  _engaged_once(stock)
  stock.presses(comma_ago_s=0.3)
  assert stock.step(EventName.pcmEnable)
  alert = stock.sd.AM.current_alert
  assert alert.alert_type == f"pcmEnable/{ET.ENABLE}" and alert.audible_alert == AudibleAlert.none
  assert EVENTS[EventName.pcmEnable][ET.ENABLE].audible_alert == AudibleAlert.engage  # the shared definition stays


# ③ the driver's own press keeps the sound

def test_driver_press_between_comma_press_and_engagement_keeps_the_sound(stock):
  _engaged_once(stock)
  assert stock.engage(comma_ago_s=0.5, driver_ago_s=0.2) == AudibleAlert.engage


def test_driver_press_at_the_comma_press_step_keeps_the_sound(stock):
  _engaged_once(stock)
  assert stock.engage(comma_ago_s=0.3, driver_ago_s=0.3) == AudibleAlert.engage


@pytest.mark.parametrize("button", [ButtonType.accelCruise, ButtonType.decelCruise, ButtonType.mainCruise, ButtonType.cancel])
def test_driver_button_in_the_same_step_keeps_the_sound(stock, button):
  _engaged_once(stock)
  assert stock.engage(comma_ago_s=0.3, buttons=(button,)) == AudibleAlert.engage


def test_another_enable_in_the_same_step_keeps_the_sound(stock):
  _engaged_once(stock)
  assert stock.engage(EventName.buttonEnable, comma_ago_s=0.3) == AudibleAlert.engage


def test_driver_press_before_comma_press_does_not_count(stock):
  _engaged_once(stock)
  assert stock.engage(comma_ago_s=0.3, driver_ago_s=1.5) == AudibleAlert.none


@pytest.mark.parametrize("button", [ButtonType.accelCruise, ButtonType.decelCruise])
def test_comma_longitudinal_driver_set_keeps_the_sound(monkeypatch, tmp_path, button):
  d = Drive(monkeypatch, tmp_path)
  d.brake()
  d.cs.brakePressed = False
  d.cs.buttonEvents = [car.CarState.ButtonEvent(type=button, pressed=False)]
  assert d.step(EventName.buttonEnable)
  assert d.sound() == AudibleAlert.engage


# ④ too late, or no comma press

@pytest.mark.parametrize("ago", [1.01, 2.0, 30.0])
def test_engagement_more_than_a_second_after_comma_press_keeps_the_sound(stock, ago):
  _engaged_once(stock)
  assert stock.engage(comma_ago_s=ago) == AudibleAlert.engage


def test_pcm_enable_without_comma_press_keeps_the_sound(stock):
  _engaged_once(stock)
  assert stock.engage() == AudibleAlert.engage


def test_comma_press_time_in_the_future_keeps_the_sound(stock):
  _engaged_once(stock)
  assert stock.engage(comma_ago_s=-0.2) == AudibleAlert.engage


# ⑤ Tesla: the brake ending TACC is quiet with the automatic cruise on

@pytest.mark.parametrize("alpha_long", [False, True])
@pytest.mark.parametrize("events", [(EventName.pedalPressed,), (EventName.pcmDisable,), (EventName.pedalPressed, EventName.pcmDisable)])
def test_tesla_brake_end_is_quiet_and_shown(monkeypatch, tmp_path, alpha_long, events):
  d = Stock(monkeypatch, tmp_path, tesla_cp(alpha_long))
  assert d.engage() == AudibleAlert.engage
  sound, alert_type = d.brake(*events)
  assert sound == AudibleAlert.none
  assert alert_type in QUIET_TESLA_BRAKE_ALERT_TYPES  # the same alert is shown, only without its sound


@pytest.mark.parametrize("fault", [EventName.canError, EventName.lowMemory])
def test_tesla_brake_end_with_a_fault_keeps_the_sound(monkeypatch, tmp_path, fault):
  d = Stock(monkeypatch, tmp_path, tesla_cp())
  d.engage()
  sound, _ = d.brake(EventName.pedalPressed, EventName.pcmDisable, fault)
  assert sound != AudibleAlert.none


def test_tesla_cancel_keeps_the_sound(monkeypatch, tmp_path):
  d = Stock(monkeypatch, tmp_path, tesla_cp())
  d.engage()
  assert not d.step(EventName.buttonCancel)
  assert d.sound() == AudibleAlert.disengage


def test_tesla_pcm_disable_without_the_brake_keeps_the_sound(monkeypatch, tmp_path):
  d = Stock(monkeypatch, tmp_path, tesla_cp())
  d.engage()
  assert not d.step(EventName.pcmDisable)
  assert d.sound() == AudibleAlert.disengage


def test_tesla_brake_with_the_automatic_cruise_off_keeps_the_sound(monkeypatch, tmp_path):
  d = Stock(monkeypatch, tmp_path, tesla_cp(), auto_cruise=False)
  d.engage()
  sound, _ = d.brake(EventName.pedalPressed, EventName.pcmDisable)
  assert sound == AudibleAlert.disengage


def test_tesla_brake_with_disengage_on_accelerator_keeps_the_sound(monkeypatch, tmp_path):
  d = Stock(monkeypatch, tmp_path, tesla_cp())
  d.sd.disengage_on_accelerator = True  # card lets no press go then
  d.engage()
  sound, _ = d.brake(EventName.pedalPressed)
  assert sound == AudibleAlert.disengage


def test_tesla_brake_lists():
  assert QUIET_TESLA_BRAKE_ALERT_TYPES == QUIET_BRAKE_ALERT_TYPES | {f"pcmDisable/{ET.USER_DISABLE}"}
  assert QUIET_STOCK_ENGAGE_ALERT_TYPES == {f"pcmEnable/{ET.ENABLE}"}
  assert QUIET_ENGAGE_ALERT_TYPES == {f"buttonEnable/{ET.ENABLE}"}


# ⑥ Hyundai/Kia disengage sounds stay

def test_hyundai_stock_longitudinal_brake_end_keeps_the_sound(monkeypatch, tmp_path):
  d = Stock(monkeypatch, tmp_path, hyundai_stock_cp())
  d.engage()
  for events in ((EventName.pedalPressed,), (EventName.pcmDisable,), (EventName.pedalPressed, EventName.pcmDisable)):
    sound, _ = d.brake(*events)
    assert sound == AudibleAlert.disengage
    d.engage(comma_ago_s=0.3)


def test_hyundai_comma_longitudinal_brake_end_as_before(monkeypatch, tmp_path):
  d = Drive(monkeypatch, tmp_path)
  sounds, _ = d.brake()
  assert sounds == [AudibleAlert.none] * len(sounds)  # pedalPressed alone: quiet (janpoo 11/28)
  d.cs.brakePressed = False
  assert d.step()
  for _ in range(3):
    d.step()
  # with pcmDisable in the same step: the sound stays, as before (only pedalPressed is quiet there)
  d.cs.brakePressed = True
  assert not d.step(EventName.pedalPressed, EventName.pcmDisable)
  assert d.sound() == AudibleAlert.disengage


def test_hyundai_lists_unchanged():
  r = AutoEngageRuntime(hyundai_stock_cp(), None)
  assert r.stock and not r.tesla_stock and r.brake_alert_types == QUIET_BRAKE_ALERT_TYPES
  assert r.engage_alert_types == QUIET_STOCK_ENGAGE_ALERT_TYPES
  t = AutoEngageRuntime(tesla_cp(), None)
  assert t.stock and t.tesla_stock and t.brake_alert_types == QUIET_TESLA_BRAKE_ALERT_TYPES


# card: the press times

class _Presser(SimpleNamespace):
  pass


def test_card_times_comma_press_the_step_after_it_and_driver_presses():
  presser = _Presser(press_frame=None)
  CI = SimpleNamespace(CC=SimpleNamespace(stock_auto_cruise=presser), CS=SimpleNamespace())
  cs = car.CarState.new_message()
  p = AutoCruisePresses()
  assert not p.update(CI, cs, 1 * S)
  presser.press_frame = 100
  assert p.update(CI, cs, 2 * S) and (p.comma_ns, p.driver_ns) == (2 * S, 0)
  assert not p.update(CI, cs, 3 * S)  # the same press
  cs.buttonEvents = [car.CarState.ButtonEvent(type=ButtonType.decelCruise, pressed=False)]
  assert p.update(CI, cs, 4 * S) and (p.comma_ns, p.driver_ns) == (2 * S, 4 * S)
  msg = p.message()
  assert msg.which() == SERVICE and msg.kovaAutoCruisePress.commaPressNanos == 2 * S and msg.kovaAutoCruisePress.driverPressNanos == 4 * S
  assert SERVICE_LIST[SERVICE].should_log and SERVICE_LIST[SERVICE].decimation == 1


def test_card_tesla_driver_wheel_frames():
  ac = TeslaAutoCruise()
  cs = car.CarState.new_message()
  carstate = SimpleNamespace(gen2_swc_driver_age=50)
  ac.page1_frame = IDLE_FRAME
  assert not driver_pressed(cs, carstate, ac)
  ac.page1_frame = PRESS_FRAME  # a real press frame on bus 1 (ours come back as src 129, never here)
  assert driver_pressed(cs, carstate, ac)
  ac.page1_frame = bytes.fromhex("2955000100003100")  # a wheel tick
  assert driver_pressed(cs, carstate, ac)
  ac.page1_frame = None
  assert not driver_pressed(cs, carstate, ac)
  carstate.gen2_swc_driver_age = 0
  assert driver_pressed(cs, carstate, ac)


def test_card_sends_only_on_the_stock_automatic_cruise_path():
  sent = []
  car_ = SimpleNamespace(auto_cruise_presses=None, auto_cruise_press_pm=None, CI=SimpleNamespace(CC=None))
  CarAddon._kova_auto_cruise_presses(car_, car.CarState.new_message())  # every other car: nothing
  presser = _Presser(press_frame=None)
  car_.CI = SimpleNamespace(CC=SimpleNamespace(auto_cruise=presser), CS=SimpleNamespace(gen2_swc_driver_age=99))
  car_.auto_cruise_presses = AutoCruisePresses()
  car_.auto_cruise_press_pm = SimpleNamespace(send=lambda service, msg: sent.append((service, msg.kovaAutoCruisePress.commaPressNanos)))
  CarAddon._kova_auto_cruise_presses(car_, car.CarState.new_message())
  assert sent == []
  presser.press_frame = 7
  CarAddon._kova_auto_cruise_presses(car_, car.CarState.new_message())
  CarAddon._kova_auto_cruise_presses(car_, car.CarState.new_message())
  assert len(sent) == 1 and sent[0][0] == SERVICE and sent[0][1] > 0


def test_reader_without_socket():
  r = AutoCruisePressReader(subscribe=False)
  r.poll()
  assert r.times == (0, 0)
  r.receive(5, 3)
  r.poll()
  assert r.times == (5, 3)


# ⑦ only the sounds change: random steps, before (32730c545's two judgements, below) and now

def _old_quiet_brake(self, cs, events, *, was_enabled, enabled):
  # 32730c545 AutoEngageRuntime.quiet_brake_disengage
  if not (self.resumes_on_pedal and was_enabled and not enabled and cs.brakePressed):
    return False
  if events.contains(ET.IMMEDIATE_DISABLE) or events.contains(ET.SOFT_DISABLE):
    return False
  disables = {name for name in events.names if ET.USER_DISABLE in EVENTS.get(name, {})}
  return disables == {PEDAL_PRESSED}


def _old_quiet_engage(self, *, driver_enable, was_enabled, enabled):
  # 32730c545 AutoEngageRuntime.quiet_automatic_engage (the stock path had none)
  return self.automatic_request and not driver_enable and not was_enabled and enabled


def _random_run(monkeypatch, tmp_path, kind, seed, old, steps=2000):
  if old:
    monkeypatch.setattr(runtime_module.AutoEngageRuntime, "quiet_brake_disengage", _old_quiet_brake)
    monkeypatch.setattr(runtime_module.AutoEngageRuntime, "quiet_automatic_engage", _old_quiet_engage)
    monkeypatch.setattr(runtime_module.AutoEngageRuntime, "quiet_stock_engage", lambda self, *args, **kwargs: False)
  rng = random.Random(seed)
  if kind == "hyundai_long":
    d = Drive(monkeypatch, tmp_path / ("old" if old else "new"))
  else:
    d = Stock(monkeypatch, tmp_path / ("old" if old else "new"), tesla_cp() if kind == "tesla" else hyundai_stock_cp())
  rows = []
  made = []
  orig = d.sd._kova_quiet_alerts
  d.sd._kova_quiet_alerts = lambda alerts, qb, qe: made.append(orig(alerts, qb, qe)) or made[-1]
  for _ in range(steps):
    r = rng.random()
    events = []
    d.cs.buttonEvents = []
    d.cs.gasPressed = False
    if r < 0.08:
      d.cs.brakePressed = True
      events.append(EventName.pedalPressed)
      if kind != "hyundai_long" and rng.random() < 0.5:
        events.append(EventName.pcmDisable)
      if rng.random() < 0.1 and kind != "hyundai_long":  # a fault in the same step (the comma longitudinal start would lock)
        events.append(rng.choice([EventName.canError, EventName.lowMemory]))
    else:
      d.cs.brakePressed = False
    if 0.08 <= r < 0.16:
      if kind == "hyundai_long":
        if rng.random() < 0.5:
          d.cs.gasPressed = True
        else:
          d.cs.buttonEvents = [car.CarState.ButtonEvent(type=ButtonType.decelCruise, pressed=False)]
          events.append(EventName.buttonEnable)
      else:
        now = d.rt.now_ns + STEP_NS
        comma = now - int(rng.uniform(-0.1, 1.5) * S) if rng.random() < 0.8 else 0
        driver = now - int(rng.uniform(0.0, 2.0) * S) if rng.random() < 0.3 else 0
        d.sd.auto_cruise_press.receive(comma, driver)
        events.append(EventName.pcmEnable)
        if rng.random() < 0.1:
          d.cs.buttonEvents = [car.CarState.ButtonEvent(type=ButtonType.decelCruise, pressed=False)]
    elif 0.16 <= r < 0.18:
      d.cs.buttonEvents = [car.CarState.ButtonEvent(type=ButtonType.cancel, pressed=True)]
      events.append(EventName.buttonCancel)
    was = d.sd.enabled
    made.clear()
    d.step(*events)
    alerts = [(a.alert_type, a.alert_text_1, a.alert_text_2, int(a.audible_alert)) for a in (made[-1] if made else [])]
    rows.append((was, bool(d.sd.enabled), str(d.sd.state_machine.state), alerts, bool(d.cs.brakePressed)))
  monkeypatch.undo()
  return rows


@pytest.mark.parametrize("kind", ["tesla", "hyundai_stock", "hyundai_long"])
def test_random_steps_only_the_sounds_change(monkeypatch, tmp_path, kind):
  old = _random_run(monkeypatch, tmp_path, kind, 1220, True)
  new = _random_run(monkeypatch, tmp_path, kind, 1220, False)
  assert len(old) == len(new) == 2000
  changed = {"engage": 0, "brake": 0}
  engagements = 0
  for o, n in zip(old, new, strict=True):
    assert o[:3] == n[:3]  # engagement and state
    assert [a[:3] for a in o[3]] == [a[:3] for a in n[3]]  # alert types and texts
    engagements += (not o[0] and o[1])
    if [a[3] for a in o[3]] != [a[3] for a in n[3]]:
      diff = [(a[0], a[3], b[3]) for a, b in zip(o[3], n[3], strict=True) if a[3] != b[3]]
      if not o[0] and o[1]:  # an engagement: only its engage sound, either way
        assert all(t in (f"buttonEnable/{ET.ENABLE}", f"pcmEnable/{ET.ENABLE}") and
                   {x, y} == {int(AudibleAlert.engage), int(AudibleAlert.none)} for t, x, y in diff), diff
        changed["engage"] += 1
      else:  # the Tesla brake end: those sounds left out
        assert kind == "tesla" and o[0] and not o[1] and o[4], diff
        assert all(t in QUIET_TESLA_BRAKE_ALERT_TYPES and y == int(AudibleAlert.none) for t, _, y in diff), diff
        changed["brake"] += 1
  assert engagements > 20
  if kind == "tesla":
    assert changed["engage"] > 0 and changed["brake"] > 0
  elif kind == "hyundai_stock":
    assert changed["engage"] > 0 and changed["brake"] == 0
  else:
    assert changed == {"engage": 0, "brake": 0}  # the driver's MAIN engaged first: the comma longitudinal sounds as before
