"""KOVA kova_modelyl_1218_int (비서실장님 safety review 12/18 09:34:29 글 1583281263740063846 REVIEW 2절, 부모 09:40 글 1583282721017303193): R2 -
the disengagement and resume matrix with the host chain, the Model Y L next to the HW4.5. The opendbc harness (opendbc car/tesla/tests/
test_kova_modelyl_r2_1218.py R2Car: synthetic CAN -> CarState -> CarController -> panda tesla.h libsafety debug build, an ANGLE probe at
5 Hz, the heartbeat and the 1 Hz tick) with the host of each step in between: CarEvents (only while CAN is valid) and the canError /
canBusMissing line of selfdrived -> the selfdrived state machine -> the always-on lateral runtime (bridges/always_lateral_runtime.py) ->
controlsd lat active (kovapilot addon _kova_lat_active with the runtime's active and driver_off) and the controlsd cancel line ->
CarController -> panda. Partial (not run): selfdrived's other event sources and its publish/transport, controlsd's longActive rule (here
enabled with openpilot longitudinal), the planner and the curvature to angle loop (the angle request is the measured angle), pandad.
- longitudinal off/on x always-on lateral off/on (the setting on = the card flag) x the brake, TACC off, the real wheel press then TACC
  off, the driver override pause and resume (met / not met), the fast override (EAC error 9), the EPS fault (EAC_FAULT) and each panda
  RX check message stopping.
- here: the Model Y L rows equal the HW4.5 rows; our frames are never refused by panda; the host NONE after each disengagement the host
  sees; always-on lateral keeps steering after the brake and TACC off; the pause and its resume (panda at the first qualifying frame,
  the host 1.0 s later).
- not asserted, reported (kova_modelyl_1218_int RESULT_INT R2): where only the host ends the steering and panda's lateral permission
  stays (the wheel cancel and the EPS fault with always-on lateral, the EPS fault until the heartbeat ends controls), the timing of the
  host canError against the panda tick. Synthetic only: the car's answers are assumed, no Y L log; EPS response not validated.
KOVA kova_modelyl_1218_int: R2 해제·재개 행렬(호스트 사슬 포함) — Y L 행 = HW4.5 행 · 우리 장 판다 거부 0 · 호스트가 보는 해제 뒤 NONE · 항시 조향은
브레이크·TACC 꺼짐 뒤 조향 유지 · 쉼·재개(판다 첫 장, 호스트 1.0 s 뒤).
호스트만 끄는 칸(휠 끔·EPS 고장 + 항시 조향 등)은 기대값으로 박지 않고 RESULT 에 적음."""
from types import SimpleNamespace

import pytest

from opendbc.car import structs
from opendbc.car.structs import car
from opendbc.car.tesla.tests.test_kova_modelyl_r2_1218 import (ANGLE, CONFIGS, ENGAGED_AT, EVENTS, HW45, NONE, YL, R2Car, case,
                                                               rows_hash)
from openpilot.cereal import log
from openpilot.kovapilot.addon.controlsd import ControlsAddon
from openpilot.kovapilot.bridges.always_lateral_runtime import AlwaysLateralRuntime
from openpilot.kovapilot.tests.test_tesla_always_lateral_1210 import SM
from openpilot.selfdrive.car.car_events import CarEvents
from openpilot.selfdrive.selfdrived.events import Events
from openpilot.selfdrive.selfdrived.state import StateMachine

EventName = log.OnroadEvent.EventName


class HostCar(R2Car):
  """R2Car with the host chain of one selfdrived + controlsd step in host()"""

  def __init__(self, candidate, long=False, always_on=False):
    super().__init__(candidate, long, always_on)
    self.CE, self.stm = CarEvents(self.CP), StateMachine()
    self.rt = AlwaysLateralRuntime(self.CP)
    self.sm = SM()
    self.cs_prev = structs.CarState()
    self.cc_prev = car.CarControl.new_message()
    self.host_rows: list[tuple] = []

  def host(self, cs):
    steering_engaged = self.enabled or self.rt.engaged  # kovapilot addon selfdrived _kova_car_event_args
    events = self.CE.update(cs, self.cs_prev, self.cc_prev, steering_engaged, self.enabled) if cs.canValid else Events()  # selfdrived.py:254
    if cs.canTimeout:  # selfdrived.py:366-369
      events.add(EventName.canBusMissing)
    elif not cs.canValid:
      events.add(EventName.canError)
    enabled, active = self.stm.update(events)
    self.rt.update(cs, self.sm, events, enabled)  # kovapilot addon selfdrived _kova_after_state
    sm = {"selfdriveState": SimpleNamespace(active=active),
          "kovaSelfdriveState": SimpleNamespace(alwaysOnLateralDriverOff=self.rt.driver_off, alwaysOnLateralActive=self.rt.active)}
    standstill = abs(cs.vEgo) <= max(self.CP.minSteerSpeed, 0.3) or cs.standstill
    lat_active = ControlsAddon._kova_lat_active(SimpleNamespace(sm=sm, CP=self.CP), cs, standstill)
    cancel = bool(cs.cruiseState.enabled and (not enabled or not self.CP.pcmCruise))  # controlsd.py:167
    long_active = bool(enabled and self.CP.openpilotLongitudinalControl)  # partial: controlsd's override rule not run
    cc = car.CarControl.new_message()
    cc.enabled, cc.latActive, cc.longActive = enabled, lat_active, long_active
    self.cs_prev, self.cc_prev = cs, cc
    self.host_rows.append((bool(enabled), bool(active), bool(self.rt.engaged), bool(self.rt.active), sorted(str(n) for n in events.names)))
    return bool(enabled), bool(lat_active), cancel, long_active


def off_step(car: HostCar, event: str) -> int:
  """frames from the event start to the step the host can see it: TACC off for the wheel press, the event start otherwise"""
  if event == "wheel":
    return next(i for i, r in enumerate(car.rows[ENGAGED_AT:]) if r.cruise != 2)
  return 0


def chain(candidate, long, always_on, event):
  c, s = case(HostCar, candidate, long, always_on, event)
  ev = c.rows[ENGAGED_AT:]
  off = off_step(c, event)
  s["off_step"] = off
  s["host_none_from_off"] = next((i for i, r in enumerate(ev[off:]) if any(t == NONE for t, _ in r.sent_488)), None)
  s["host_angle_after_off"] = sum(1 for r in ev[off:] for t, _ in r.sent_488 if t == ANGLE)
  s["rt_engaged_end"], s["rt_active_end"] = c.host_rows[-1][2], c.host_rows[-1][3]
  s["enabled_end"] = c.host_rows[-1][0]
  s["host_events_at_off"] = c.host_rows[ENGAGED_AT + off][4]
  return c, s


@pytest.mark.parametrize("event", EVENTS)
@pytest.mark.parametrize("long,always_on", CONFIGS)
def test_r2_host_chain_model_y_l_is_the_hw45(long, always_on, event):
  yl, s_yl = chain(YL, long, always_on, event)
  hw45, s_hw45 = chain(HW45, long, always_on, event)
  assert rows_hash(yl.rows) == rows_hash(hw45.rows)
  assert yl.host_rows == hw45.host_rows
  assert s_yl == s_hw45
  assert s_yl["blocked"] == 0  # nothing the car controller sent was refused by panda
  assert s_yl["eac_allow"] == [1]  # APS_eacAllow 1 (ALLOW) all along (current code, not changed)


@pytest.mark.parametrize("event", ("brake", "tacc_off", "wheel", "fast_override", "eps_fault"))
@pytest.mark.parametrize("long", (False, True))
def test_r2_host_none_after_disengagement(long, event):
  _, s = chain(YL, long, False, event)
  assert s["host_none_from_off"] is not None and s["host_none_from_off"] <= 1  # that update or the next (0x488 every 2nd update)
  assert s["host_angle_after_off"] == 0 and not s["enabled_end"]
  if event != "eps_fault":
    assert s["panda_effective_false"] is not None and s["probe_last"] is False


@pytest.mark.parametrize("event", ("brake", "tacc_off"))
@pytest.mark.parametrize("long", (False, True))
def test_r2_always_on_lateral_keeps_steering(long, event):
  _, s = chain(YL, long, True, event)
  assert s["host_none_from_off"] is None and s["host_types_after"] == [ANGLE]
  assert s["rt_engaged_end"] and s["rt_active_end"] and not s["enabled_end"]
  assert s["panda_effective_false"] is None and s["probes_ok"] == s["probes"] > 0


@pytest.mark.parametrize("event", ("wheel", "fast_override", "eps_fault"))
@pytest.mark.parametrize("long", (False, True))
def test_r2_always_on_lateral_ends(long, event):
  _, s = chain(YL, long, True, event)
  assert s["host_none_from_off"] is not None and s["host_none_from_off"] <= 1
  assert s["host_angle_after_off"] == 0 and not s["rt_engaged_end"]


@pytest.mark.parametrize("event", ("pause_met", "pause_hands"))
@pytest.mark.parametrize("long,always_on", CONFIGS)
def test_r2_pause_resumes(long, always_on, event):
  _, s = chain(YL, long, always_on, event)
  assert s["host_first_none"] <= 1 and s["panda_pause_first"] == 0
  assert s["panda_resume"] == 0                     # tesla.h: the first frame with hands-on < 3, EAC_AVAILABLE, |torque| < 0.5 Nm
  assert 99 <= s["host_pause_end"] <= 100           # carstate: held GEN2_PAUSE_RESUME_TIME (1.0 s)
  assert s["host_first_angle"] is not None and s["host_first_angle"] >= s["host_pause_end"]
  assert s["end"]["enabled"] and s["end"]["lat_active"] and s["end"]["controls_allowed"]


@pytest.mark.parametrize("event", ("pause_not_met_torque", "pause_not_met_eac"))
@pytest.mark.parametrize("long,always_on", CONFIGS)
def test_r2_pause_not_met_stays_paused(long, always_on, event):
  _, s = chain(YL, long, always_on, event)
  assert s["host_first_angle"] is None and s["panda_resume"] is None and s["probe_first_ok_after_release"] is None


@pytest.mark.parametrize("event", [e for e in EVENTS if e.startswith("rx_")])
@pytest.mark.parametrize("long,always_on", CONFIGS)
def test_r2_rx_message_stops_host_first(long, always_on, event):
  _, s = chain(YL, long, always_on, event)
  # the host parser marks CAN not valid (canError, immediate disable) before panda's 1 Hz tick sees the RX check lagging
  assert s["host_can_invalid_first"] is not None and s["host_none_from_off"] is not None
  assert s["host_none_from_off"] < s["panda_effective_false"] <= 200
  assert s["host_angle_after_off"] <= s["host_none_from_off"]
