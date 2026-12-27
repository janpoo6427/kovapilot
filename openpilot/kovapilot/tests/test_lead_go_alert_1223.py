"""KOVA kova_leadalert_1223 (janpoo 12/23 19:02:35 글 1585236171456389151 '콤마의 선행차 출발 알림은 선행차 따라 내 차도 출발해야하는데
못했을 때만 표시해주자' · 19:21:14 글 1585240863934517249 'B'): selfdrived no longer sounds 'Departing After Lead Car' (kovaLeadGo)
and gives 'Lead Car Departed' (kovaLeadDeparted) once per stop only when the planner's lead go state (kovaLongitudinalPlan.kovaLeadGo)
stayed the same 1 or 2 for 3.0 s with the car under MOVED_SPEED all that time (kovapilot/bridges/lead_go_alert.py, called from
kovapilot/addon/selfdrived.py _kova_lead_go). The planner, its states and every acceleration and stop are as they were (the old tests
count the planner's sounds with lead_go_event, which is unchanged); a SelfdriveD made without __init__ alerts as before.
KOVA: 따라 출발 소리 0 · '앞차 출발' 은 떠남 칸(1·2)이 같은 값으로 3.0초 이어지고 그동안 초속 0.3 m 밑일 때만 정차마다 한 번.
"""
import random
from pathlib import Path

import pytest
from opendbc.car.structs import car

from openpilot.cereal import custom, log
from openpilot.kovapilot.bridges import lead_go_alert as la
from openpilot.kovapilot.bridges.lead_go_alert import LEAD_DEPARTED_WAIT_NS, LeadDepartedAlert
from openpilot.kovapilot.longitudinal import launch_profile as lp
from openpilot.kovapilot.longitudinal.launch_profile import MOVED_SPEED, LeadGoState, lead_go_event
from openpilot.kovapilot.tests import test_lead_go_1207 as lg
from openpilot.selfdrive.selfdrived import selfdrived
from openpilot.selfdrive.selfdrived.events import ET, EVENTS, Events

EN = log.OnroadEvent.EventName
NONE, DEPARTED, FOLLOWING = LeadGoState.none, LeadGoState.departed, LeadGoState.following
ALERTS = (EN.kovaLeadDeparted, EN.kovaLeadGo)
STEP_NS = 10_000_000  # selfdrived at 100 Hz, one step per carState
WAIT = LEAD_DEPARTED_WAIT_NS // STEP_NS  # 300 steps
T0 = 7_000_000_000
OP = Path(__file__).resolve().parents[2]


def steps(*parts):
  """Per selfdrived step: (kovaLeadGo, vEgo) from parts (seconds, state, v) - v a number or a function of the time in that part."""
  out = []
  for seconds, state, v in parts:
    for i in range(int(round(seconds * 100))):
      out.append((int(state), float(v(i * 0.01) if callable(v) else v)))
  return out


def rule_sounds(seq):
  """The rule alone, as selfdrived calls it: [(step, event)]; came in = lead_go_event of the step before and this one."""
  rule, prev, out = LeadDepartedAlert(), NONE, []
  for i, (state, v) in enumerate(seq):
    if (e := rule.update(state, lead_go_event(prev, state) is not None, v, T0 + i * STEP_NS)) is not None:
      out.append((i, e))
    prev = state
  return out


class PlanSM(dict):
  def __init__(self):
    super().__init__(kovaLongitudinalPlan=custom.KovaLongitudinalPlan.new_message().as_reader())


class CarStateEvent:
  """What data_sample hands _kova_car_state_mono: the carState event (its logMonoTime and carState)."""

  def __init__(self, t_ns, v):
    self.logMonoTime = t_ns
    self.carState = car.CarState.new_message(vEgo=v).as_reader()


def standin(rule=True):
  """A SelfdriveD made without __init__ (as the old tests make it); with `rule` the rule as _kova_init makes it."""
  sd = object.__new__(selfdrived.SelfdriveD)
  sd.sm, sd.events = PlanSM(), Events()
  if rule:
    sd.lead_departed = LeadDepartedAlert()
  return sd


def selfdrived_sounds(seq, *, plan_every=1, rule=True):
  """SelfdriveD per step: data_sample's carState (_kova_car_state_mono), then update_events' _kova_lead_go; the plan comes every
  `plan_every` steps (5 = 20 Hz: the value of that step, the same for the steps in between). [(step, event)] of the two alerts."""
  sd, out = standin(rule), []
  for i, (state, v) in enumerate(seq):
    if i % plan_every == 0:
      plan = custom.KovaLongitudinalPlan.new_message()
      plan.kovaLeadGo = state
      sd.sm["kovaLongitudinalPlan"] = plan.as_reader()
    sd._kova_car_state_mono(CarStateEvent(T0 + i * STEP_NS, v))
    sd.events.clear()
    sd._kova_lead_go()
    out += [(i, e) for e in sd.events.names if e in ALERTS]
  return out


def sounds(seq):
  """The selfdrived path; the rule alone gives the same."""
  got = selfdrived_sounds(seq)
  assert got == rule_sounds(seq)
  return got


def old_sounds(seq):
  """Before: the alert of lead_go_event at each change to 1 or 2."""
  prev, out = NONE, []
  for i, (state, _) in enumerate(seq):
    if (e := lead_go_event(prev, state)) is not None:
      out.append((i, e))
    prev = state
  return out


def reference(seq):
  """The rule from its words, apart from the code: a stretch of the same 1 or 2 with v under MOVED_SPEED, 3.0 s on in that stretch,
  not yet in this stop (since v was last at MOVED_SPEED)."""
  out, start, alerted = [], None, False
  for i, (state, v) in enumerate(seq):
    if v >= MOVED_SPEED:
      start, alerted = None, False
      continue
    if state not in (DEPARTED, FOLLOWING):
      start = None
      continue
    if start is None or seq[i - 1][0] != state or seq[i - 1][1] >= MOVED_SPEED:
      start = i
    if not alerted and i - start >= WAIT:
      out.append((i, EN.kovaLeadDeparted))
      alerted = True
  return out


def ramp(t0, a=0.5):
  """Standing until t0 s into the part, then rising at a m/s^2."""
  return lambda t: max(0.0, (t - t0) * a)


def rolls_at(t0):
  """Standing until t0 s into the part, at MOVED_SPEED from then and rising at 1 m/s^2."""
  return lambda t: 0.0 if t < t0 - 1e-9 else MOVED_SPEED + (t - t0)


def creep(t):
  """0.1 .. 0.29 m/s, under MOVED_SPEED all the time."""
  return 0.1 + 0.19 * (t % 1.0)


STAND = 0.0
K = 100  # the state comes in at step 100 (1.0 s of 0 first)


# --- the constants and the definitions ----------------------------------------------------------------------------------------

def test_the_wait_and_the_speed():
  assert LEAD_DEPARTED_WAIT_NS == 3_000_000_000 and WAIT == 300
  assert la.MOVED_SPEED is lp.MOVED_SPEED and MOVED_SPEED == 0.3  # launch_profile's (the speed a stop is over at), no new number
  assert la.LEAD_GO_STATES == (DEPARTED, FOLLOWING)
  # the two alerts as defined (kova_leadgo_1207), kovaLeadGo unused: still defined, its number 114 and text as they were
  assert EN.schema.enumerants["kovaLeadDeparted"] == 113 and EN.schema.enumerants["kovaLeadGo"] == 114
  assert list(EVENTS[EN.kovaLeadDeparted]) == [ET.WARNING] and list(EVENTS[EN.kovaLeadGo]) == [ET.WARNING]
  assert EVENTS[EN.kovaLeadDeparted][ET.WARNING].alert_text_1 == "Lead Car Departed"
  assert EVENTS[EN.kovaLeadGo][ET.WARNING].alert_text_1 == "Departing After Lead Car"


# --- (a) following that rolls within 3 s: no sound ----------------------------------------------------------------------------

@pytest.mark.parametrize("roll_at", [0.0, 0.4, 1.5, 2.5, 2.99])
def test_a_following_that_rolls_within_3_s_sounds_nothing(roll_at):
  seq = steps((1.0, NONE, STAND), (8.0, FOLLOWING, rolls_at(roll_at)))
  at = K + int(round(roll_at * 100))
  assert seq[at][1] >= MOVED_SPEED and all(v < MOVED_SPEED for _, v in seq[:at])  # at MOVED_SPEED from roll_at on
  assert sounds(seq) == []
  assert old_sounds(seq) == [(K, EN.kovaLeadGo)]  # before: 'Departing After Lead Car' as it came in
  # standing still in the step of 3.0 s: the sound then (the wheels 0.01 s later)
  assert sounds(steps((1.0, NONE, STAND), (8.0, FOLLOWING, rolls_at(3.01)))) == [(K + WAIT, EN.kovaLeadDeparted)]
  assert sounds(steps((1.0, NONE, STAND), (8.0, FOLLOWING, rolls_at(3.0)))) == []


# --- (b) following, standing all 3.0 s: one 'Lead Car Departed' at 3.0 s, none at 2.99 s --------------------------------------

def test_b_following_standing_3_s_alerts_once_at_3_s():
  assert sounds(steps((1.0, NONE, STAND), (10.0, FOLLOWING, STAND))) == [(K + WAIT, EN.kovaLeadDeparted)]
  assert sounds(steps((1.0, NONE, STAND), (3.0, FOLLOWING, STAND), (3.0, NONE, STAND))) == []  # its last step 2.99 s in
  assert sounds(steps((1.0, NONE, STAND), (3.01, FOLLOWING, STAND), (3.0, NONE, STAND))) == [(K + WAIT, EN.kovaLeadDeparted)]
  assert sounds(steps((1.0, NONE, STAND), (5.0, FOLLOWING, STAND), (5.0, FOLLOWING, ramp(0.0)))) == [(K + WAIT, EN.kovaLeadDeparted)]


# --- (c) the alert only: 3.0 s later; the accelerator within 3 s: no sound -----------------------------------------------------

def test_c_the_alert_only_waits_3_s_and_the_accelerator_sounds_nothing():
  assert sounds(steps((1.0, NONE, STAND), (10.0, DEPARTED, STAND))) == [(K + WAIT, EN.kovaLeadDeparted)]
  assert old_sounds(steps((1.0, NONE, STAND), (10.0, DEPARTED, STAND))) == [(K, EN.kovaLeadDeparted)]  # before: at once
  # the accelerator at 2.0 s: the car moves (the state as the planner keeps it for a step or two, then 0) - no sound
  assert sounds(steps((1.0, NONE, STAND), (2.0, DEPARTED, STAND), (0.1, DEPARTED, ramp(0.0, 4.0)), (5.0, NONE, 1.0))) == []
  assert sounds(steps((1.0, NONE, STAND), (2.0, DEPARTED, STAND), (6.0, DEPARTED, ramp(0.0, 1.0)))) == []
  # the accelerator ends the launch state first (0), the car moves after it: no sound
  assert sounds(steps((1.0, NONE, STAND), (2.5, DEPARTED, STAND), (0.5, NONE, STAND), (5.0, NONE, 2.0))) == []


# --- (d) 1 then 2: from the 2 -------------------------------------------------------------------------------------------------

def test_d_one_then_two_counts_from_the_two():
  two = K + 200
  # 2 s of the alert only, then following: the car rolls 1.6 s after the 2 - no sound (the 1 alone would have at K + 300)
  assert sounds(steps((1.0, NONE, STAND), (2.0, DEPARTED, STAND), (8.0, FOLLOWING, rolls_at(1.6)))) == []
  # the car still stands: one, 3.0 s after the 2
  assert sounds(steps((1.0, NONE, STAND), (2.0, DEPARTED, STAND), (8.0, FOLLOWING, STAND))) == [(two + WAIT, EN.kovaLeadDeparted)]
  # before: two sounds, at the 1 and at the 2
  assert old_sounds(steps((1.0, NONE, STAND), (2.0, DEPARTED, STAND), (8.0, FOLLOWING, STAND))) == \
    [(K, EN.kovaLeadDeparted), (two, EN.kovaLeadGo)]
  # 2 then 1 starts over too
  assert sounds(steps((1.0, NONE, STAND), (2.0, FOLLOWING, STAND), (8.0, DEPARTED, STAND))) == [(two + WAIT, EN.kovaLeadDeparted)]


# --- (e) once per stop; a new stop alerts again --------------------------------------------------------------------------------

def test_e_once_per_stop_and_again_after_moving():
  # the alert only for 3.5 s (the sound at 3.0 s), then following, still standing: no second sound in this stop
  first = steps((1.0, NONE, STAND), (3.5, DEPARTED, STAND), (6.0, FOLLOWING, STAND), (1.0, NONE, STAND))
  assert sounds(first) == [(K + WAIT, EN.kovaLeadDeparted)]
  # the car moves (a stop is over at MOVED_SPEED), stands again and the same happens: one more
  again = first + steps((2.0, NONE, 1.0), (1.0, NONE, STAND), (3.5, DEPARTED, STAND))
  k2 = len(first) + 300
  assert sounds(again) == [(K + WAIT, EN.kovaLeadDeparted), (k2 + WAIT, EN.kovaLeadDeparted)]
  # rolling under MOVED_SPEED is no new stop
  creep = first + steps((2.0, NONE, 0.29), (1.0, NONE, STAND), (3.5, DEPARTED, STAND))
  assert sounds(creep) == [(K + WAIT, EN.kovaLeadDeparted)]


# --- (f) 0 before the 3 s (off, a car coming in): no sound ---------------------------------------------------------------------

@pytest.mark.parametrize("state", [DEPARTED, FOLLOWING])
def test_f_zero_before_3_s_sounds_nothing(state):
  assert sounds(steps((1.0, NONE, STAND), (2.9, state, STAND), (5.0, NONE, STAND))) == []
  assert sounds(steps((1.0, NONE, STAND), (1.0, state, STAND), (0.05, NONE, STAND), (2.9, state, STAND), (2.0, NONE, STAND))) == []
  # a 0 starts the clock over: the same state later in the same stop (not yet alerted) counts from its return
  back = K + 100 + 5
  assert sounds(steps((1.0, NONE, STAND), (1.0, state, STAND), (0.05, NONE, STAND), (5.0, state, STAND))) == \
    [(back + WAIT, EN.kovaLeadDeparted)]


# --- (g) the plan at 20 Hz (the same value 5 steps), selfdrived at 100 Hz: the same answer -------------------------------------

def test_g_the_plan_at_20_hz_gives_the_same():
  rnd = random.Random(1223)
  scenes = 0
  for _ in range(300):
    parts = []
    for _ in range(rnd.randint(2, 7)):
      seconds = rnd.randint(1, 90) * 0.05  # whole plan frames
      parts.append((seconds, rnd.choice((NONE, DEPARTED, FOLLOWING, FOLLOWING)), rnd.choice((0.0, 0.0, 0.1, 0.29, 0.3, 1.0))))
    seq = steps(*parts)
    want = reference(seq)
    assert selfdrived_sounds(seq) == selfdrived_sounds(seq, plan_every=5) == rule_sounds(seq) == want
    scenes += bool(want)
  assert scenes > 30


# --- (h) creeping under MOVED_SPEED is standing ---------------------------------------------------------------------------------

@pytest.mark.parametrize("state", [DEPARTED, FOLLOWING])
def test_h_creeping_counts_as_standing_and_0_3_ends_it(state):
  assert sounds(steps((1.0, NONE, STAND), (5.0, state, creep))) == [(K + WAIT, EN.kovaLeadDeparted)]
  assert sounds(steps((1.0, NONE, STAND), (2.9, state, 0.2), (5.0, state, 0.3))) == []
  assert sounds(steps((1.0, NONE, STAND), (2.9, state, 0.2), (0.01, state, 0.3), (2.0, state, STAND))) == []  # 2.0 s since
  assert sounds(steps((1.0, NONE, STAND), (2.9, state, 0.2), (0.01, state, 0.3), (4.0, state, STAND))) == \
    [(K + 291 + WAIT, EN.kovaLeadDeparted)]  # standing again: from then


# --- (i) the 1207 scene through the real planner (LaunchProfile states, closed loop) --------------------------------------------

def as_selfdrived(rows):
  """The planner frames (20 Hz) as selfdrived steps (100 Hz): each frame's kovaLeadGo and speed 5 steps."""
  return [(int(r["lg"]), float(r["v"])) for r in rows for _ in range(5)]


def roll_step(seq, start):
  return next((i for i in range(start, len(seq)) if seq[i][1] >= MOVED_SPEED), None)


@pytest.mark.parametrize("level", lg.LEVELS)
def test_i_the_scene_following_rolls_and_sounds_nothing(level):
  rows = lg.drive(level, seconds=14.0, closed=True)
  seq = as_selfdrived(rows)
  k = next(i for i, s in enumerate(seq) if s[0] == FOLLOWING)
  rolled = roll_step(seq, k)
  assert rolled is not None and rolled - k < WAIT  # the wheels roll (0.3 m/s) within 3 s of following
  assert sounds(seq) == []
  assert old_sounds(seq) == [(k, EN.kovaLeadGo)]


@pytest.mark.parametrize("level", lg.LEVELS)
def test_i_the_scene_model_stop_alerts_3_s_after_the_alert_only(level):
  rows = lg.drive(level, seconds=14.0, closed=True, model=lambda t, v: (True, 0.02, 3.0))  # the path never goes (3 m/s: not over)
  seq = as_selfdrived(rows)
  k = next(i for i, s in enumerate(seq) if s[0] == DEPARTED)
  assert all(s == (DEPARTED, 0.0) for s in seq[k:])  # standing, the alert only to the end
  assert old_sounds(seq) == [(k, EN.kovaLeadDeparted)]
  assert sounds(seq) == [(k + WAIT, EN.kovaLeadDeparted)]


# --- (j) SelfdriveD: kovaLeadGo never, kovaLeadDeparted in its step -------------------------------------------------------------

def test_j_selfdrived_adds_only_lead_departed_in_its_step():
  seq = steps((1.0, NONE, STAND), (2.0, DEPARTED, STAND), (6.0, FOLLOWING, STAND))
  got = selfdrived_sounds(seq, plan_every=5)
  assert got == [(K + 200 + WAIT, EN.kovaLeadDeparted)] and all(e != EN.kovaLeadGo for _, e in got)
  # step by step: the carState of each step (its time and speed) through data_sample's _kova_car_state_mono
  sd = standin()
  plan = custom.KovaLongitudinalPlan.new_message(kovaLeadGo=int(FOLLOWING)).as_reader()
  sd.sm["kovaLongitudinalPlan"] = plan
  names = []
  for i in range(WAIT + 1):
    sd._kova_car_state_mono(CarStateEvent(T0 + i * STEP_NS, 0.0) if i != 5 else None)  # one step without a new carState
    assert sd.car_state_mono == T0 + (i if i != 5 else 4) * STEP_NS and sd.car_state_v_ego == 0.0
    sd.events.clear()
    sd._kova_lead_go()
    names.append(list(sd.events.names))
  assert names[:WAIT] == [[]] * WAIT and names[WAIT] == [EN.kovaLeadDeparted]
  assert sd.lead_go_prev == FOLLOWING
  # the speed of the same carState counts: a carState at MOVED_SPEED ends it
  sd = standin()
  sd.sm["kovaLongitudinalPlan"] = plan
  for i in range(WAIT + 200):
    sd._kova_car_state_mono(CarStateEvent(T0 + i * STEP_NS, 0.3 if i == 150 else 0.0))
    sd.events.clear()
    sd._kova_lead_go()
    assert (EN.kovaLeadDeparted in sd.events.names) == (i == 151 + WAIT)  # from the step after, not at 3.0 s from the start
    assert sd.car_state_v_ego == pytest.approx(0.3 if i == 150 else 0.0)  # float32 0.3 (0.30000001) is at MOVED_SPEED


# --- (k) a SelfdriveD made without __init__ (no rule): the alerts as before -----------------------------------------------------

def test_k_without_init_the_alerts_as_before():
  assert selfdrived.SelfdriveD.lead_departed is None and selfdrived.SelfdriveD.car_state_v_ego == 0.0  # the class defaults
  seq = steps((1.0, NONE, STAND), (2.0, DEPARTED, STAND), (4.0, FOLLOWING, STAND), (1.0, NONE, 1.0), (2.0, DEPARTED, STAND))
  want = [(K, EN.kovaLeadDeparted), (K + 200, EN.kovaLeadGo), (K + 700, EN.kovaLeadDeparted)]
  assert old_sounds(seq) == want
  assert selfdrived_sounds(seq, rule=False) == selfdrived_sounds(seq, rule=False, plan_every=5) == want


# --- the wiring: our files only (the stock selfdrived.py as it was) -------------------------------------------------------------

def test_wiring():
  stock = (OP / "selfdrive/selfdrived/selfdrived.py").read_text()
  addon = (OP / "kovapilot/addon/selfdrived.py").read_text()
  events_src = stock[stock.index("  def update_events(self, CS):"):stock.index("  def data_sample(self):")]
  assert events_src.count("self._kova_lead_go()  # KOVA kova_leadgo_1207") == 1
  assert "self._kova_car_state_mono(_car_state)  # KOVA" in stock[stock.index("  def data_sample(self):"):]
  assert "lead_departed" not in stock and "LeadDepartedAlert" not in stock and "kova_leadalert_1223" not in stock
  init = addon[addon.index("  def _kova_init(self) -> None:"):addon.index("  def _kova_small_first_loading(")]
  assert init.count("self.lead_departed = LeadDepartedAlert()") == 1
  lead_go = addon[addon.index("  def _kova_lead_go(self) -> None:"):addon.index("  def update_dashcam_hold(self, CS)")]
  assert "lead_go_alert = lead_go_event(self.lead_go_prev, lead_go)" in lead_go
  assert "self.lead_departed.update(lead_go, lead_go_alert is not None, self.car_state_v_ego, self.car_state_mono)" in lead_go
  mono = addon[addon.index("  def _kova_car_state_mono(self, car_state_msg) -> None:"):addon.index("  def _kova_panda_steps(")]
  assert "self.car_state_v_ego = car_state_msg.carState.vEgo" in mono
