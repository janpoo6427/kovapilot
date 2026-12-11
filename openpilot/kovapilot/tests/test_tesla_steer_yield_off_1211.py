"""KOVA kova_teslasoftovimpl_1211 5차 (janpoo 12/11 20:37:45 'A / 핸들을 잡고 운전을 하는 경우가 꽤 많을 것 같아 안보여주는게 낫겠엉',
글 1580911468432457910): the "Yielding Steering" alert ('핸들 양보 중') is off — one switch, steer_yield.STEER_YIELD_ALERT_SHOWN.

Off: never in the events, the alert list or on the screen — a Tesla HW4.5 pause over 3 s, always-on steering alone, the driver pressing
again, the hold after (2) of 3차 — and everything else as on 717f37e60: the events but kovaSteerYield, the engaged and override state, the
sound, every other alert; the car controller (CarControl, our CAN frames with 0x488), carState, DesireHelper and AutoLaneChange pinned to
sha256 digests taken on 717f37e60 with these very scene functions (5차 s5/golden5.py). The switch on is the 717f37e60 rule (more than
3.0 s, the same digests). Other cars as they were.
KOVA kova_teslasoftovimpl_1211 5차: '핸들 양보 중' 끔 — 쉼 3초 넘음·항시 조향만·다시 누름·② 뒤 붙듦 어느 때도 이벤트·알림 목록에 0 · 그 밖
(이벤트·켜짐/덮어쓰기 상태·소리·다른 알림·carControl·0x488·carState·DesireHelper·AutoLaneChange)은 717f37e60 과 같음(sha256) · 켜면 717f37e60 규칙
(3.0초 넘음)대로 뜸 · 다른 차 그대로.
"""
import hashlib
import json

import pytest

from opendbc.car.tesla.tests.test_tesla_hw45_steer_pause_1211 import CLEAR
from openpilot.cereal import log
from openpilot.kovapilot.bridges import steer_yield as SY
from openpilot.kovapilot.lateral.auto_lane_change import MODE_AUTO, MODE_NUDGE, AutoLaneChange
from openpilot.kovapilot.tests.test_auto_lane_change import car_params, random_world, run_sequence
from openpilot.kovapilot.tests.test_tesla_steer_hold_1211 import HoldLane
from openpilot.kovapilot.tests.test_tesla_steer_yield_1211 import (BASE_DIGESTS, LEFT_HOLD, RIGHT_HARD, RIGHT_NUDGE, YIELD, AlertRun,
                                                                   _digest)
from openpilot.selfdrive.selfdrived import selfdrived as selfdrived_module

EN = log.OnroadEvent.EventName
ALERT_SCENES = ("engaged", "engaged_pressed", "always_on_alone", "press_again", "pause_end", "steering_end", "lane_change", "pattern",
                "other_car")
CAR_SCENES = ("pause_4s", "press_again", "hold_after_2", "same_side_pause", "nudge_no_pause")
# 717f37e60 (the alert on), these scene functions (kova_teslasoftovimpl_1211 5차 s5/golden5.py): sha256 first 16 hex digits.
# alert: (everything but the alert shown = the events without kovaSteerYield, state, enabled, alert types, sound; every field)
# car: (CarControl, our CAN frames, carState, the pause, DesireHelper and AutoLaneChange of every step; the alert shown of every step)
BASE_717F = {
  "alert": {
    "engaged": ["f9e5507d45f732ac", "dc5e296b61984cdd"], "engaged_pressed": ["6472071a21de24c9", "5b82bbf978e42785"],
    "always_on_alone": ["8d30c8b13f7bd1e8", "71746b304232065e"], "press_again": ["554d618912984671", "4d08167ed892a13a"],
    "pause_end": ["5bd6b84ffcc6dce1", "c84d8d03b53213c2"], "steering_end": ["5bd6b84ffcc6dce1", "c84d8d03b53213c2"],
    "lane_change": ["44e5d71b5dae398d", "ccb13ea068e4fba4"], "pattern": ["f93f0223d7fc3221", "a9b42ffc6cf3f750"],
    "other_car": ["2d6cef6995de687f", "d72d1dee00a32c60"],
    "car_pause_4s": ["0b3e332c86cc9c50", "0ce5b7469bf9a777"], "car_press_again": ["69d803df29393e02", "1488517f18938e14"],
    "car_hold_after_2": ["c1534909ecd2c9e9", "f1cf63801579963f"], "car_same_side_pause": ["bcf804110370cbd6", "9377848bdb55d628"],
    "car_nudge_no_pause": ["0f5c1912efa6c8a4", "855964c7815e9739"],
  },
  "car": {
    "pause_4s": ["cef98a3649cb84e1", "4abb3a221a925e3e"], "press_again": ["2bee1e972713f500", "3b26fb9d53fbad43"],
    "hold_after_2": ["3676ab8f5a34134a", "86e0d439d67f6e5a"], "same_side_pause": ["41e10f75b675bac2", "7a19641059e20e99"],
    "nudge_no_pause": ["8faf110c9bbc981e", "fd769621468b35d5"],
  },
}


def _sha(obj):
  return hashlib.sha256(json.dumps(obj).encode()).hexdigest()[:16]


class AlertRec(AlertRun):
  """3차 AlertRun (selfdrived's steer_yield step, the state machine, SelfdriveD.update_alerts) keeping every step's whole outcome."""

  def step(self, paused, lat_active=True, pressed=False, extra=()):
    super().step(paused, lat_active, pressed, extra)
    sd = self.sd
    a = sd.AM.current_alert
    in_am = any(k.split("/", 1)[0] == SY.STEER_YIELD_EVENT and v.active(sd.sm.frame - 1) for k, v in sd.AM.alerts.items())
    return [sorted(int(n) for n in sd.events.names), str(sd.state_machine.state), bool(sd.enabled),
            [str(t) for t in sd.state_machine.current_alert_types], a.alert_type, a.alert_text_1, a.alert_text_2, str(a.alert_size),
            str(a.alert_status), str(a.audible_alert), str(a.visual_alert), int(a.priority), in_am]


def rest(row):
  """everything but the alert shown: the events without kovaSteerYield, state, enabled, alert types, the sound"""
  return [[n for n in row[0] if n != EN.kovaSteerYield]] + row[1:4] + [row[9]]


def alert_rows(name, car=None):
  run = AlertRec(engaged=name != "always_on_alone")
  rows = []
  if car is not None:  # selfdrived over a car scene: its pause, the step before's latActive, steeringPressed
    lat_prev = True
    for (pause, _), (lat, _, _, pressed, _) in zip(car.steps, car.rec, strict=True):
      rows.append(run.step(pause, lat_active=lat_prev, pressed=pressed))
      lat_prev = lat
  elif name in ("engaged", "always_on_alone"):
    rows += run.steps(500, True)
  elif name == "engaged_pressed":
    rows += run.steps(500, True, pressed=True)
  elif name == "press_again":
    rows += run.steps(301, True, pressed=True)
    for _ in range(5):
      rows += run.steps(3, True) + run.steps(40, True, pressed=True)
  elif name == "pause_end":
    rows += run.steps(400, True) + run.steps(3, False) + run.steps(301, True)
  elif name == "steering_end":
    rows += run.steps(400, True) + run.steps(3, True, lat_active=False) + run.steps(301, True)
  elif name == "lane_change":
    rows += run.steps(301, True, pressed=True)
    for event in (EN.laneChange, EN.preLaneChangeLeft, EN.preLaneChangeRight, EN.laneChangeBlocked):
      rows += run.steps(50, True, pressed=True, extra=(event,)) + run.steps(5, True, pressed=True)
  elif name == "pattern":
    for i in range(900):
      rows.append(run.step(i > 100, pressed=(i // 70) % 3 != 2))
  elif name == "other_car":  # carState.kovaSteerPause is false on every other car
    for lat in (True, False):
      rows += run.steps(600, False, lat_active=lat, pressed=True) + run.steps(300, False, lat_active=lat)
  return rows


class RecLane(HoldLane):
  """4차 HoldLane (modeld AutoLaneChange + DesireHelper -> CarControl.kovaSteerHold -> the Tesla carstate and car controller) keeping
  every car step's CarControl (latActive, kovaSteerHold), our CAN frames, steeringPressed and the whole carState, and every model row."""

  def frames(self, n, epas=CLEAR):
    CI = self.car.h.CI
    if not hasattr(self, "rec"):
      self.rec, self.rows = [], []
      apply = CI.apply

      def recording_apply(CC, t):
        out = apply(CC, t)
        self.rec.append((bool(CC.latActive), bool(CC.kovaSteerHold), [[int(a), bytes(d).hex(), int(b)] for a, d, b in out[1]],
                         bool(CI.CS.out.steeringPressed), repr(CI.CS.out)))
        return out
      CI.apply = recording_apply
    rows = super().frames(n, epas)
    self.rows += rows
    return rows


def car_scene(name):
  t = RecLane()
  if name == "pause_4s":  # a hard hold for 4 s without a lane change, then letting go
    t.seconds(4.0, RIGHT_HARD)
    t.seconds(2.0)
  elif name == "press_again":  # hard, a hand on the wheel, hard again, letting go
    t.seconds(3.5, RIGHT_HARD)
    t.seconds(1.0, LEFT_HOLD)
    t.seconds(1.0, RIGHT_HARD)
    t.seconds(2.0)
  elif name == "hold_after_2":  # (2) then the hold until the model ends the lane change (4차)
    t.start_right()
    t.end_against()
    t.seconds(4.0)
    t.lane_change_prob = 0.01
    t.seconds(2.0)
  elif name == "same_side_pause":  # (1): the pause toward the lane change for 3.5 s, then the model ends it
    t.start_right()
    t.seconds(3.5, RIGHT_HARD)
    t.seconds(1.5)
    t.lane_change_prob = 0.0
    t.seconds(1.0)
  elif name == "nudge_no_pause":
    t.blinker("right")
    t.frames(6)
    t.frames(4, RIGHT_NUDGE)
    t.seconds(1.0)
    t.lane_change_prob = 0.9
    t.seconds(1.0)
    t.lane_change_prob = 0.0
    t.seconds(1.0)
  return t


def car_rest(t):
  model = [[int(r.state), int(r.direction), int(r.desire), r.pause, r.hold, r.car_pause, sorted(r.types), r.disengage] for r in t.rows]
  return [[lat, hold, sent, pressed, cs] for lat, hold, sent, pressed, cs in t.rec] + model + [p for p, _ in t.steps]


def digests():
  """every scene with the code as it is: {"alert": {scene: [rest, all]}, "car": {scene: [rest, shown]}}"""
  out = {"alert": {}, "car": {}}
  for name in ALERT_SCENES:
    rows = alert_rows(name)
    out["alert"][name] = [_sha([rest(r) for r in rows]), _sha(rows)]
  for name in CAR_SCENES:
    t = car_scene(name)
    out["car"][name] = [_sha(car_rest(t)), _sha([s for _, s in t.steps])]
    rows = alert_rows(name, car=t)
    out["alert"]["car_" + name] = [_sha([rest(r) for r in rows]), _sha(rows)]
  return out


@pytest.fixture
def alert_on(monkeypatch):
  monkeypatch.setattr(SY, "STEER_YIELD_ALERT_SHOWN", True)


def test_one_switch_off():
  assert SY.STEER_YIELD_ALERT_SHOWN is False
  assert selfdrived_module.steer_yield_alert is SY.steer_yield_alert  # selfdrived adds kovaSteerYield only through it
  frames = 0
  for _ in range(2000):
    frames = SY.steer_yield_frames(frames, True, True)
    assert not SY.steer_yield_alert(frames)
  assert SY.STEER_YIELD_ALERT_FRAMES == 300 and SY.STEER_YIELD_EVENT == "kovaSteerYield"


def test_switch_on_is_the_717f37e60_rule(alert_on):
  assert [n for n in range(2000) if SY.steer_yield_alert(n)] == list(range(301, 2000))
  rows = alert_rows("engaged")
  assert [EN.kovaSteerYield in r[0] for r in rows] == [False] * 300 + [True] * 200
  assert all(r[4] == YIELD for r in rows[300:])


@pytest.mark.parametrize("name", ALERT_SCENES)
def test_never_in_the_events_or_the_alerts(name):
  for r in alert_rows(name):
    assert EN.kovaSteerYield not in r[0] and r[4] != YIELD and not r[12]


@pytest.mark.parametrize("name", CAR_SCENES)
def test_never_through_a_tesla_pause_or_the_hold(name):
  t = car_scene(name)
  assert not any(s for _, s in t.steps)
  for r in alert_rows(name, car=t):
    assert EN.kovaSteerYield not in r[0] and r[4] != YIELD and not r[12]


@pytest.mark.parametrize("name", ALERT_SCENES + tuple("car_" + n for n in CAR_SCENES))
def test_everything_else_as_with_the_alert_on(name, monkeypatch):
  def rows():
    if name.startswith("car_"):
      return alert_rows(name[4:], car=car_scene(name[4:]))
    return alert_rows(name)
  off = rows()
  monkeypatch.setattr(SY, "STEER_YIELD_ALERT_SHOWN", True)
  on = rows()
  assert len(off) == len(on)
  for i, (a, b) in enumerate(zip(off, on, strict=True)):
    assert rest(a) == rest(b), i  # the events but kovaSteerYield, the engaged and override state, the alert types, the sound
    if b[4] == YIELD:  # where it was shown: nothing in its place (no text, no sound)
      assert a[5] == a[6] == "" and a[9] == b[9], i
    else:
      assert a[4:12] == b[4:12], i  # every other alert as it was


def test_the_scenes_reach_over_3_s(alert_on):
  # with the switch on these scenes show it (the pause with comma steering over 3.0 s), so off is a real difference
  for name in ("pause_4s", "press_again", "hold_after_2", "same_side_pause"):
    assert any(s for _, s in car_scene(name).steps), name
  assert not any(s for _, s in car_scene("nudge_no_pause").steps)
  for name in ALERT_SCENES:
    assert any(r[4] == YIELD for r in alert_rows(name)) == (name != "other_car"), name


def test_as_717f37e60_off():
  got = digests()
  for kind, scenes in BASE_717F.items():
    for name, (base_rest, _) in scenes.items():
      assert got[kind][name][0] == base_rest, (kind, name)
  assert sorted(got["alert"]) == sorted(BASE_717F["alert"]) and sorted(got["car"]) == sorted(BASE_717F["car"])


def test_as_717f37e60_on(alert_on):
  assert digests() == {kind: {name: list(v) for name, v in scenes.items()} for kind, scenes in BASE_717F.items()}


@pytest.mark.parametrize("seed", range(5))
@pytest.mark.parametrize("name,cp,mode", [("hyundai_bsm_auto", lambda: car_params(True), MODE_AUTO),
                                          ("hyundai_bsm_nudge", lambda: car_params(True), MODE_NUDGE),
                                          ("tesla_nudge", lambda: car_params(False, "tesla"), MODE_NUDGE)])
def test_lane_changes_as_the_base(seed, name, cp, mode):
  # 3차 base digests (ee4486eb2 = 717f37e60 for these): DesireHelper + AutoLaneChange of every frame, the alert off
  assert _digest(run_sequence(random_world(seed), AutoLaneChange(cp(), mode=mode), check=False)) == BASE_DIGESTS[(seed, name)]
