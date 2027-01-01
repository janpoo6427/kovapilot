"""KOVA kova_fcabeep_1230 (janpoo 12/30 18:08:22 글 1587759242549403780 '18:06 쯤에는 계기판에 전방 추돌 경보는 뜬것 같은데 경고음이 없었어 이것도
같이 봐줘', 21:24:43 글 1587808656353796249 'A' — 계획 ③): on the IONIQ 9 only, the car's front camera collision warning (carState.stockFcw, with
valid CAN) adds comma's own fcw in selfdrived right after the planner / model FCW (kovapilot/addon/selfdrived.py _kova_stock_fca,
kovapilot/vehicle/stock_fca_beep.py): 'BRAKE!' / 'Risk of Collision', VisualAlert.fcw, AudibleAlert.warningSoft, the same alert object and
the same timeline as comma's FCW, one fcw a step (with comma's FCW in the same step: one alert, one sound). Other cars with stockFcw (Hyundai
CAN, other CAN-FD, other brands) add nothing; the stock stockFcw event stays without an alert; the fcw event has no other event type
(no disengage, no-entry or state change).
KOVA kova_fcabeep_1230: 아이오닉 9 ∧ stockFcw(CAN 유효) → 콤마 fcw 하나('BRAKE!'·warningSoft, 콤마 FCW 와 같은 꼴·같은 길이), 콤마 FCW 와 같은
걸음이면 하나 · 다른 차 stockFcw → 지금과 같음(소리 0) · 소리·화면 말고 바뀌는 것 0."""
from pathlib import Path

import pytest
from opendbc.car.structs import car

from openpilot.cereal import log
from openpilot.kovapilot.vehicle.stock_fca_beep import stock_fca_beep_car, stock_fca_fcw
from openpilot.selfdrive.selfdrived import selfdrived
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.selfdrive.selfdrived.events import ET, EVENTS, Events

EN = log.OnroadEvent.EventName
VisualAlert = car.CarControl.HUDControl.VisualAlert
AudibleAlert = log.SelfdriveState.AudibleAlert
IONIQ_9 = "HYUNDAI_IONIQ_9"
OTHER_CARS = ("HYUNDAI_IONIQ_5", "HYUNDAI_IONIQ_6", "KIA_EV9", "KIA_EV6", "GENESIS_GV70_1ST_GEN", "KIA_SORENTO_4TH_GEN", "HYUNDAI_SONATA",
              "HYUNDAI_PALISADE", "KIA_SELTOS", "TOYOTA_RAV4", "HONDA_CIVIC", "VOLKSWAGEN_ID4_MK1", "TESLA_MODEL_Y", "MOCK", "")
OP = Path(__file__).resolve().parents[2]


def cp(fingerprint):
  return car.CarParams.new_message(carFingerprint=fingerprint).as_reader()


def cs(stock_fcw=True, can_valid=True):
  return car.CarState.new_message(stockFcw=stock_fcw, canValid=can_valid).as_reader()


def standin(fingerprint=IONIQ_9):
  """A SelfdriveD made without __init__ (as the old tests make it) with the car and the step's events."""
  sd = object.__new__(selfdrived.SelfdriveD)
  sd.CP, sd.events = cp(fingerprint), Events()
  return sd


def timeline(stock, comma, fingerprint=IONIQ_9):
  """selfdrived per 100 Hz step: clear, comma's own fcw (planner / model) when `comma` has the step, then _kova_stock_fca with stockFcw when
  `stock` has it, then the alerts (permanent) through the alert manager. [(step, text1, text2, visual, audible, alert_type)] of the steps with
  an alert, and the fcw count per step."""
  sd, am = standin(fingerprint), AlertManager()
  out, counts = [], []
  for frame in range(600):
    sd.events.clear()
    if frame in comma:
      sd.events.add(EN.fcw)
    sd._kova_stock_fca(cs(frame in stock))
    counts.append(sd.events.names.count(EN.fcw))
    am.add_many(frame, sd.events.create_alerts([ET.PERMANENT], []))
    am.process_alerts(frame, set())
    a = am.current_alert
    if a.alert_text_1:
      out.append((frame, a.alert_text_1, a.alert_text_2, a.visual_alert, a.audible_alert, a.alert_type))
  return out, counts


ONE_SECOND = set(range(50, 150))  # 18:07:28.52~29.47 꼴: about 1.0 s of stockFcw from step 50


class TestTheCar:
  def test_ioniq9_alone(self):
    assert stock_fca_beep_car(cp(IONIQ_9))
    for name in OTHER_CARS:
      assert not stock_fca_beep_car(cp(name)), name
    assert not stock_fca_beep_car(None)

  @pytest.mark.parametrize("stock_fcw, can_valid, want", [(True, True, True), (True, False, False), (False, True, False), (False, False, False)])
  def test_warning_with_valid_can(self, stock_fcw, can_valid, want):
    assert stock_fca_fcw(cp(IONIQ_9), cs(stock_fcw, can_valid)) is want

  @pytest.mark.parametrize("name", OTHER_CARS)
  def test_other_cars_never(self, name):
    assert stock_fca_fcw(cp(name), cs(True, True)) is False


class TestSelfdrived:
  def test_the_hook_adds_comma_fcw(self):
    sd = standin()
    sd._kova_stock_fca(cs())
    assert sd.events.names == [EN.fcw]
    alerts = sd.events.create_alerts([ET.PERMANENT], [])
    assert len(alerts) == 1
    a = alerts[0]
    assert a is EVENTS[EN.fcw][ET.PERMANENT]  # the very alert of comma's FCW
    assert (a.alert_text_1, a.alert_text_2) == ("BRAKE!", "Risk of Collision")
    assert a.visual_alert == VisualAlert.fcw
    assert a.audible_alert == AudibleAlert.warningSoft
    assert a.duration == 200  # 2 s
    assert a.alert_type == "fcw/permanent"

  def test_no_warning_or_no_valid_can_nothing(self):
    for state in (cs(False, True), cs(True, False), cs(False, False)):
      sd = standin()
      sd._kova_stock_fca(state)
      assert sd.events.names == []

  @pytest.mark.parametrize("name", OTHER_CARS)
  def test_other_cars_nothing(self, name):
    sd = standin(name)
    sd._kova_stock_fca(cs())
    assert sd.events.names == []

  def test_same_step_as_comma_fcw_is_one(self):
    sd = standin()
    sd.events.add(EN.fcw)  # comma's own (planner / model) FCW of this step
    sd._kova_stock_fca(cs())
    assert sd.events.names == [EN.fcw]
    assert len(sd.events.create_alerts([ET.PERMANENT], [])) == 1

  def test_one_second_warning_is_comma_fcw_timeline(self):
    stock, counts = timeline(ONE_SECOND, set())
    comma, _ = timeline(set(), ONE_SECOND)
    both, counts_both = timeline(ONE_SECOND, ONE_SECOND)
    assert stock == comma == both  # the same alert, the same steps
    assert max(counts) == 1 and max(counts_both) == 1  # one fcw a step
    steps = [s for s, *_ in stock]
    assert steps[0] == 50  # the step the warning comes (inside 1 s)
    assert steps == list(range(steps[0], steps[-1] + 1))  # one alert, no gap
    assert steps[-1] - steps[0] + 1 >= 200  # at least 2 s
    assert {(t1, t2, v, s, at) for _, t1, t2, v, s, at in stock} == {("BRAKE!", "Risk of Collision", VisualAlert.fcw, AudibleAlert.warningSoft,
                                                                        "fcw/permanent")}

  def test_long_warning_lasts_like_comma_fcw(self):
    long = set(range(50, 450))  # 4 s
    assert timeline(long, set()) == timeline(set(), long)

  def test_other_car_no_alert(self):
    stock, counts = timeline(ONE_SECOND, set(), "HYUNDAI_SONATA")
    assert stock == [] and max(counts) == 0

  def test_no_other_effects(self):
    # the fcw event is a permanent alert only (no disengage, no-entry, soft disable or enable); stockFcw stays an event without an alert
    assert set(EVENTS[EN.fcw]) == {ET.PERMANENT}
    assert EVENTS[EN.stockFcw] == {}

  def test_called_right_after_comma_fcw(self):
    src = (OP / "selfdrive/selfdrived/selfdrived.py").read_text().splitlines()
    i = next(n for n, line in enumerate(src) if line.strip() == "self.events.add(EventName.fcw)")
    assert src[i - 1].strip() == "if (planner_fcw or model_fcw) and not self.CP.notCar:"
    assert src[i + 1].strip().startswith("self._kova_stock_fca(CS)  # KOVA kova_fcabeep_1230")
    assert src[i + 2].strip().startswith("self._kova_lead_go()")
    assert sum("_kova_stock_fca" in line for line in src) == 1
