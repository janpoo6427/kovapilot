"""KOVA kova_modelyl_1218 (장푸님 12/18 05:39:07 글 1583222031434915992 'YL 도 활성해줘', 05:50:10 글 1583224815521763551 'B'): the Tesla
Model Y L control path, kovapilot side. KOVA kova_modelyl_1218_b (장푸님 12/18 07:41:45 글 1583252893199372391 'YL도 Y와 같은 hw45 … Y에서
되는 기능은 모두 동일하게 허용'): the Model Y L features are the HW4.5's; kova_modelyl_1218 kept them off on it - those tests now show the
Model Y L = the HW4.5 (names kept).
- O3 always-on lateral, O5 the blind-spot lane change, O4 the automatic cruise and O6 the lane departure vibration are supported on the
  Model Y L as on the HW4.5 (the judgements card, modeld, selfdrived and KovaLink read); card's panda flags with every setting on: the
  HW4.5 ones; KovaLink: the conditions, settings and the openpilot longitudinal switch the same as the HW4.5.
- O3 with the panda flag on: the brake ending TACC keeps the steering on the Model Y L as on the HW4.5.
- O5 'Automatic' with the turn signal and the blind spot clear: the automatic start on the Model Y L as on the HW4.5.
- R1 (1) ENABLED -> STANDBY (2) ENABLED -> PRE_CANCEL -> STANDBY (3) the right wheel press then TACC off (4) openpilot off first (an
  immediate disable selfdrived adds, controlsMismatch), TACC stays: one chain at 100 Hz - opendbc CarState -> CarEvents -> selfdrived
  StateMachine -> controlsd lat active (the KOVA function)
  and the controlsd cancel line -> CarController -> panda tesla.h (rx of the same CAN, tx of every frame we send, the heartbeat from the
  state machine at the panda's 1 Hz check). Per condition: the 0x488 type and the first NONE, panda controls allowed and an ANGLE frame
  tried after, APS_eacAllow, the frames from TACC off (or openpilot off); the Model Y L and the HW4.5 with always-on lateral off alike, in
  (4) both send the stock cruise cancel 13. Not in the chain (partial): selfdrived's other event sources, controlsd's publish (its cancel
  line copied).
- kova_modelyl_1218_b: controlsd's curvature to angle (VehicleModel(CarParams) + LatControlAngle) with the Model Y L's own vehicle model.
KOVA kova_modelyl_1218_b: Y L kovapilot 쪽 = HW4.5 — 항시 조향·BSM 차선 변경·자동 크루즈·진동 지원·card 비트·KovaLink 칸·종방향 스위치 같음 ·
브레이크로 TACC 끝나도 조향 이어 잡음 · '자동' + 깜빡이 + 사각지대 빔 = 자동 시작 · R1 ①~④ 사슬 Y L·HW4.5 같음(④ 둘 다 13) ·
controlsd 굽음→각 = Y L 제원 모델. 시험 이름은 앞 일 그대로."""
from dataclasses import dataclass, field
from types import SimpleNamespace

import pytest

from opendbc.car import DT_CTRL, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.structs import CarParams
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.stock_auto_cruise import IDLE_FRAME, PRESS_FRAME, SWC_ADDR
from opendbc.car.tesla.tests.test_gen2_layout import gen2_fingerprint, merge
from opendbc.car.tesla.tests.test_tesla_hw45_auto_cruise_1211 import STEP_NS, SWITCH, Car
from opendbc.car.tesla.values import CANBUS, CAR
from opendbc.car.structs import car
from opendbc.car.vehicle_model import VehicleModel, calc_slip_factor
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from openpilot.cereal import log
from openpilot.kovapilot.addon.controlsd import ControlsAddon
from openpilot.kovapilot.config import setting_conditions as sc
from openpilot.kovapilot.config.kova_params import load_bundled_catalog
from openpilot.kovapilot.lateral.auto_lane_change import MODE_AUTO, AutoLaneChange, tesla_auto_lane_change_supported
from openpilot.kovapilot.lateral.lane_departure_haptic import apply_lane_departure_haptic, lane_departure_haptic_available
from openpilot.kovapilot.tests.test_tesla_always_lateral_1210 import ON, Drive
from openpilot.kovapilot.tests.test_tesla_auto_lane_change_1212 import TDrive
from openpilot.kovapilot.vehicle.always_lateral import always_on_lateral_supported, apply_always_on_lateral, tesla_always_on_lateral
from openpilot.kovapilot.vehicle.stock_auto_cruise import apply_stock_auto_cruise, stock_auto_cruise_available
from openpilot.selfdrive.car.car_events import CarEvents
from openpilot.selfdrive.controls.lib.latcontrol_angle import LatControlAngle
from openpilot.selfdrive.selfdrived.state import StateMachine

Ecu = CarParams.Ecu
LCS = log.LaneChangeState
HW45, YL = CAR.TESLA_MODEL_Y_HW45, CAR.TESLA_MODEL_Y_L
YL_FW = b"TeMYG4_Main_0.0.0 (92),Y4OC.E80.003.11.2"
TESLA_FLAGS = int(ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL | ALTERNATIVE_EXPERIENCE.STOCK_AUTO_CRUISE |
                  ALTERNATIVE_EXPERIENCE.LANE_DEPARTURE_HAPTIC)
BLOCKED_CONDITIONS = (sc.LONGITUDINAL, "independentLateralControl", "blindSpotMonitor", "autoCruiseCapable", "laneDepartureHaptic")
STANDBY, ENABLED, PRE_CANCEL = 1, 2, 7  # DI_cruiseState
STEERING_CONTROL, EAC_MONITOR, DAS_CONTROL = 0x488, 0x27D, 0x2B9
NONE, ANGLE = 0, 1


def params(candidate, alpha_long=False):
  car_fw = [CarParams.CarFw(ecu=Ecu.eps, address=0x730, brand="tesla", fwVersion=YL_FW)] if candidate == YL else []
  return CarInterface.get_params(candidate, gen2_fingerprint(), car_fw, alpha_long, False, False)


# ------------------------------------------------------------------ support, card flags, KovaLink
@pytest.mark.parametrize("alpha_long", [False, True])
def test_features_unsupported_on_the_model_y_l(alpha_long):
  # KOVA kova_modelyl_1218_b (장푸님 12/18 07:41:45 글 1583252893199372391): pinned every judgement unsupported on the Model Y L -> supported
  # as on the HW4.5 (the name stays). KOVA kova_modelyl_1218_b: 기대값 Y L 지원 안 함 → HW4.5 와 같이 지원
  yl, hw45 = params(YL, alpha_long), params(HW45, alpha_long)
  for judge in (tesla_always_on_lateral, always_on_lateral_supported, tesla_auto_lane_change_supported, stock_auto_cruise_available,
                lane_departure_haptic_available, sc.auto_cruise_capable, sc.blind_spot_monitor, sc.lane_departure_haptic_capable):
    assert judge(hw45), judge.__name__
    assert judge(yl), judge.__name__
  alc_yl, alc_hw45 = AutoLaneChange(yl, mode=MODE_AUTO), AutoLaneChange(hw45, mode=MODE_AUTO)
  assert (alc_yl.tesla_bsm, alc_yl.enabled, alc_yl.blindspot.supported) == (True, True, True)
  assert (alc_hw45.tesla_bsm, alc_hw45.enabled, alc_hw45.blindspot.supported) == (True, True, True)


@pytest.mark.parametrize("alpha_long", [False, True])
def test_card_sets_no_tesla_flag_on_the_model_y_l(alpha_long):
  # the three card lines that set the Tesla panda flags (kovapilot/addon/card.py _kova_start), every setting asked on
  # KOVA kova_modelyl_1218_b (장푸님 12/18 07:41:45 글 1583252893199372391): pinned none on the Model Y L -> the HW4.5's (the name stays)
  for candidate, expected in ((YL, TESLA_FLAGS), (HW45, TESLA_FLAGS)):
    CP = params(candidate, alpha_long)
    kova_before = CP.kovaFlags
    apply_always_on_lateral(CP, True)
    apply_stock_auto_cruise(CP, True)
    apply_lane_departure_haptic(CP, True)
    assert CP.alternativeExperience & TESLA_FLAGS == expected, candidate
    assert CP.kovaFlags == kova_before


def kovalink(CP):
  catalog = load_bundled_catalog()
  conditions = sc.condition_states(sc.car_facts(CP), release_branch=False, longitudinal_saved=False, disengage_on_accelerator=False)
  return conditions, sc.evaluate(catalog["settings"], {}, conditions, catalog.get("conditions"))


def test_kovalink_shows_the_blocked_features_unsupported():
  # KOVA kova_modelyl_1218_b (장푸님 12/18 07:41:45 글 1583252893199372391): pinned the five conditions and their settings unsupported on the
  # Model Y L -> every condition, setting visibility and the lane change 'Automatic' value the HW4.5's (the name stays).
  # KOVA kova_modelyl_1218_b: 기대값 Y L 다섯 조건·설정 지원 안 함 → 조건·설정 보임·'자동' 값 모두 HW4.5 와 같음
  (c_yl, s_yl), (c_hw45, s_hw45) = kovalink(params(YL)), kovalink(params(HW45))
  for condition in BLOCKED_CONDITIONS:
    assert c_yl[condition] == c_hw45[condition] != sc.UNSUPPORTED, condition
  # KOVA kova_teslatick_1219 (janpoo 12/19 17:27:18, the intended change): the accelerator sync wheel tick is on the HW4.5 only (its tick
  # form measured, the Model Y L stays unsupported) - that condition and its one setting differ, every other as before (expected values only).
  # KOVA kova_teslatick_1219: 악셀 동기화 휠 올림은 HW4.5 만(Y L 지원 안 함 그대로) — 그 조건·설정 하나만 다름, 그 밖 같음(기대값만)
  assert c_yl == {**c_hw45, "openpilotCruiseSpeedOwner": sc.UNSUPPORTED}
  assert c_hw45["openpilotCruiseSpeedOwner"] == c_hw45[sc.LONGITUDINAL]
  assert {k: v["visibility"] for k, v in s_yl.items()} == {**{k: v["visibility"] for k, v in s_hw45.items()},
                                                           "cruise.accelerator_sync": sc.UNSUPPORTED}
  for key in ("steering.always_on", "engagement.auto_cruise", "engagement.lane_departure_haptic"):
    assert s_yl[key]["visibility"] != sc.UNSUPPORTED, key
  # the lane change 'Automatic' value (the blind-spot lane change) is shown on both
  assert s_yl["steering.lane_change_mode"]["hiddenOptions"] == s_hw45["steering.lane_change_mode"]["hiddenOptions"] == []


def test_kovalink_longitudinal_switch_unsupported_on_the_model_y_l():
  # O1 in KovaLink: the openpilot longitudinal switch (gateway/native_longitudinal.py)
  # KOVA kova_modelyl_1218_b (장푸님 12/18 07:41:45 글 1583252893199372391): pinned unsupported and read only on the Model Y L -> available
  # and read-write as on the HW4.5 (the name stays). KOVA kova_modelyl_1218_b: 기대값 지원 안 함·읽기 전용 → HW4.5 와 같이 보임·쓰기
  from openpilot.kovapilot.gateway import native_longitudinal

  class Params:
    def __init__(self, raw):
      self.raw = raw

    def get(self, key):
      return self.raw if key == "CarParams" else None

    def get_bool(self, key):
      return False

  for candidate, supported in ((YL, True), (HW45, True)):
    p = Params(params(candidate).to_bytes())
    assert native_longitudinal.vehicle_capability(p) == (supported, False), candidate
    item = native_longitudinal.NativeLongitudinal(p, lambda p=p: native_longitudinal.vehicle_capability(p), lambda: True).setting()
    assert item["availability"] == ("available" if supported else "unsupported"), candidate
    assert item["access"] == ("readWrite" if supported else "readOnly"), candidate


# ------------------------------------------------------------------ O3, O5 with the inputs that turn them on
def test_o3_brake_ending_tacc_does_not_keep_steering():
  # KOVA kova_modelyl_1218_b (장푸님 12/18 07:41:45 글 1583252893199372391): pinned the Model Y L not keeping the steering -> kept as on the
  # HW4.5 (the name stays). KOVA kova_modelyl_1218_b: 기대값 Y L 조향 0 → HW4.5 와 같이 이어 잡음
  for candidate, kept in ((HW45, True), (YL, True)):
    CP = params(candidate)
    apply_always_on_lateral(CP, True)  # the setting on, as card applies it (kovapilot/addon/card.py _kova_start)
    d = Drive(CP)
    assert d.tacc_on() == []
    added = d.brake_ends_tacc()
    d.release_brake()
    assert (added == ON) == kept and d.steering == kept, candidate


class YLDrive(TDrive):
  """test_tesla_auto_lane_change_1212.TDrive with the Model Y L CarParams"""

  def __init__(self, mode=MODE_AUTO):
    self.personality = None
    super(TDrive, self).__init__(cp=params(YL), mode=mode, radar=False)
    self.cs.kovaSteerPause = False


def test_o5_no_automatic_start():
  # KOVA kova_modelyl_1218_b (장푸님 12/18 07:41:45 글 1583252893199372391): pinned no automatic start on the Model Y L -> it starts as the
  # HW4.5 (the name stays). KOVA kova_modelyl_1218_b: 기대값 Y L 자동 시작 0 → HW4.5 와 같이 시작
  hw45 = TDrive()
  hw45.lane_change_prob = 0.9
  hw45.blinker("left")
  hw45.seconds(2.0)
  assert hw45.dh.lane_change_state == LCS.laneChangeStarting and hw45.alc.active_auto  # positive control
  yl = YLDrive()
  yl.lane_change_prob = 0.9
  yl.blinker("left")
  yl.seconds(2.0)
  assert yl.dh.lane_change_state == LCS.laneChangeStarting and yl.alc.active_auto
  assert [state[0] for state in yl.states] == [state[0] for state in hw45.states]


# ------------------------------------------------------------------ R1 chain
@dataclass
class Row:
  step: int
  cruise: int
  enabled: bool
  lat_active: bool
  controls_allowed: bool
  sent_488: list = field(default_factory=list)   # (type, panda ok) of our 0x488 this step
  sent_27d: list = field(default_factory=list)   # (bytes, panda ok)
  sent_2b9: list = field(default_factory=list)   # (bytes, panda ok)


class Chain(Car):
  """The 1211 Car harness (100 Hz, the car's 0x3C2 idle frame every 0.1 s) driven through CarEvents, the selfdrived state machine, the
  controlsd lat active and cancel line, the car controller and panda (rx of the same CAN, tx of every frame we send, heartbeat)."""

  def __init__(self, candidate):
    from opendbc.safety.tests.libsafety import libsafety_py
    CP = params(candidate)
    super().__init__(CP)
    self.CP = self.CI.CP
    self.lib, self.safety = libsafety_py, libsafety_py.libsafety
    self.safety.set_safety_hooks(CarParams.SafetyModel.tesla, int(CP.safetyConfigs[0].safetyParam))
    self.safety.init_tests()
    self.safety.set_alternative_experience(int(CP.alternativeExperience))
    self.CE, self.stm = CarEvents(CP), StateMachine()
    self.enabled = False
    self.cs_prev = structs.CarState()
    self.cc_prev = car.CarControl.new_message()
    self.rows: list[Row] = []
    self.steps = 0

  def lat_active(self, cs, active: bool) -> bool:
    # controlsd.py:102-103 with the KOVA function (kovapilot/addon/controlsd.py _kova_lat_active), always-on lateral off
    sm = {"selfdriveState": SimpleNamespace(active=active),
          "kovaSelfdriveState": SimpleNamespace(alwaysOnLateralDriverOff=False, alwaysOnLateralActive=False)}
    standstill = abs(cs.vEgo) <= max(self.CP.minSteerSpeed, 0.3) or cs.standstill
    return ControlsAddon._kova_lat_active(SimpleNamespace(sm=sm, CP=self.CP), cs, standstill)

  def step(self, cruise: int, wheel: bool = False, extra_event=None) -> Row:
    frames = [self.status(self.frame % 2, 1)]
    if self.frame % 10 == 0:
      frames.append(CanData(SWC_ADDR, PRESS_FRAME if wheel else IDLE_FRAME, CANBUS.vehicle))
    values = merge({"EPAS3S_sysStatus": {"EPAS3S_torsionBarTorque": 0.0}}, self.values(cruise=cruise, kph=60.0))
    values = merge(values, {"ESP_B": {"ESP_wheelSpeedsQF": 1, "ESP_vehicleSpeed": 60.0}})  # panda reads its quality flag and speed
    all_frames = self.common(values, (SWITCH,)) + frames
    all_frames.append(self.doors())
    self.frame += 1
    self.t += STEP_NS
    self.safety.set_timer((self.t // 1000) % (1 << 32))
    for addr, dat, bus in all_frames:
      if bus < 128:
        self.safety.safety_rx_hook(self.lib.make_CANPacket(addr, bus, dat))
    cs = self.CI.update([(self.t, all_frames)])
    events = self.CE.update(cs, self.cs_prev, self.cc_prev, self.enabled, self.enabled)
    if extra_event is not None:
      events.add(extra_event)  # an event selfdrived adds from another source (partial: selfdrived itself is not run)
    self.enabled, active = self.stm.update(events)
    CC = car.CarControl.new_message()
    CC.enabled = self.enabled
    CC.latActive = self.lat_active(cs, active)
    CC.actuators.steeringAngleDeg = float(cs.steeringAngleDeg)
    CC.cruiseControl.cancel = cs.cruiseState.enabled and (not CC.enabled or not self.CP.pcmCruise)  # controlsd.py:167
    _, sends = self.CI.apply(CC.as_reader(), self.t)
    # pandad sends the heartbeat with selfdriveState.enabled (pandad.cc:365), panda checks it at 1 Hz (main.c:163-198)
    self.safety.safety_heartbeat(self.enabled)
    if self.steps % 100 == 99:
      self.safety.safety_heartbeat_check()
    row = Row(self.steps, cruise, self.enabled, CC.latActive, False)
    for addr, dat, bus in sends:
      ok = bool(self.safety.safety_tx_hook(self.lib.make_CANPacket(addr, bus, dat)))
      if addr == STEERING_CONTROL:
        row.sent_488.append((dat[2] >> 5, ok))
      elif addr == EAC_MONITOR:
        row.sent_27d.append((dat[0] & 0x03, ok))  # APS_eacAllow 0|2@1+ (1 ALLOW)
      elif addr == DAS_CONTROL:
        row.sent_2b9.append((bytes(dat), ok))
    row.controls_allowed = bool(self.safety.get_controls_allowed())
    self.rows.append(row)
    self.cs_prev, self.cc_prev = cs, CC
    self.steps += 1
    return row

  def run(self, seconds: float, cruise: int, **kw) -> list[Row]:
    return [self.step(cruise, **kw) for _ in range(int(round(seconds * 100)))]

  def try_angle(self) -> bool:
    """an ANGLE frame at the measured angle into panda now (not from the car controller)"""
    packer = self.CI.CC.packer
    addr, dat, bus = packer.make_can_msg("DAS_steeringControl", CANBUS.party, {"DAS_steeringAngleRequest": 0.0, "DAS_steeringControlType": 1,
                                                                              "DAS_steeringControlCounter": self.frame % 16})
    return bool(self.safety.safety_tx_hook(self.lib.make_CANPacket(addr, bus, dat)))

  def engage(self) -> None:
    self.run(1.0, STANDBY)
    rows = self.run(2.0, ENABLED)
    assert rows[-1].enabled and rows[-1].lat_active and rows[-1].controls_allowed
    assert rows[-1].sent_488 == [] or rows[-1].sent_488 == [(ANGLE, True)]
    assert any(r.sent_488 == [(ANGLE, True)] for r in rows[-10:])


def first(rows, pred):
  return next((i for i, r in enumerate(rows) if pred(r)), None)


def r1_case(candidate, case):
  """returns a summary: frames from TACC off (cases 1-3) or openpilot off (case 4) to the host's first NONE (B) and panda's controls
  allowed false (C), the ANGLE tried after, APS_eacAllow, the 0x2B9 frames"""
  c = Chain(candidate)
  c.engage()
  start = len(c.rows)
  if case == 1:
    c.run(1.0, STANDBY)
  elif case == 2:
    c.run(0.3, PRE_CANCEL)
    c.run(1.0, STANDBY)
  elif case == 3:
    c.run(0.2, ENABLED, wheel=True)  # the press on bus 1 (0x3C2 page 1 right pressed 2), TACC still on
    c.run(0.06, ENABLED)             # released, TACC still on (the report's press 135.97 s, TACC off 136.23 s)
    c.run(1.0, STANDBY)
  elif case == 4:
    # openpilot disengages first (an immediate disable selfdrived adds, here controlsMismatch), TACC stays ENABLED
    c.step(ENABLED, extra_event=log.OnroadEvent.EventName.controlsMismatch)
    c.run(5.0, ENABLED)
  rows = c.rows[start:]
  pre = c.rows[start - 50:start]  # the last 0.5 s of openpilot steering before the case
  if case in (1, 2, 3):
    off = first(rows, lambda r: r.cruise not in (ENABLED, PRE_CANCEL))
  else:
    off = first(rows, lambda r: not r.enabled)
  assert off is not None
  host_none = first(rows[off:], lambda r: any(t == NONE for t, _ in r.sent_488))
  panda_off = first(rows[off:], lambda r: not r.controls_allowed)
  return SimpleNamespace(
    off=off, B=host_none, C=panda_off, angle_after=c.try_angle(), rows=rows,
    types_before={t for r in pre + rows[:off] for t, _ in r.sent_488}, types_after={t for r in rows[off:] for t, _ in r.sent_488},
    blocked=sum(not ok for r in c.rows for _, ok in r.sent_488 + r.sent_27d + r.sent_2b9),
    eac={(value, ok) for r in c.rows for value, ok in r.sent_27d},
    n_2b9=sum(len(r.sent_2b9) for r in c.rows), enabled_after=any(r.enabled for r in rows[off:]),
    allowed_after=[r.controls_allowed for r in rows[off:]])


@pytest.mark.parametrize("case", [1, 2, 3])
@pytest.mark.parametrize("candidate", [YL, HW45])
def test_r1_tacc_off(candidate, case):
  s = r1_case(candidate, case)
  assert s.types_after == {NONE} and not s.enabled_after
  assert s.B is not None and s.B <= 1      # the first NONE in the update TACC is off or the next (0x488 every 2nd update)
  assert s.C == 0                          # panda: the same DI_state frame
  assert not any(s.allowed_after)
  assert s.angle_after is False            # an ANGLE frame after is blocked
  assert s.blocked == 0                    # nothing the car controller sent was blocked
  assert s.eac == {(1, True)}              # APS_eacAllow 1 (ALLOW) all along (current code, not changed)
  if case == 2:
    assert all(r.lat_active for r in s.rows[:s.off])  # PRE_CANCEL counts as engaged on both sides
  if candidate == YL:
    assert s.n_2b9 == 0
  else:
    assert s.n_2b9 == 0  # nothing to cancel: TACC was off when openpilot was


@pytest.mark.parametrize("candidate", [YL, HW45])
def test_r1_openpilot_off_first_tacc_stays(candidate):
  s = r1_case(candidate, 4)
  assert s.types_before >= {ANGLE} and s.types_after == {NONE}
  assert s.B is not None and s.B <= 1
  # panda keeps controls allowed with TACC on until the heartbeat check ends them (third 1 Hz check, 2-3 s)
  assert s.C is not None and 150 <= s.C <= 300
  assert all(s.allowed_after[:s.C]) and not any(s.allowed_after[s.C:])
  assert s.angle_after is False
  assert s.eac == {(1, True)}
  # KOVA kova_modelyl_1218_b (장푸님 12/18 07:41:45 글 1583252893199372391): pinned no 0x2B9 on the Model Y L (TACC stays) -> the stock
  # cruise cancel 13 as on the HW4.5, the same frames. KOVA kova_modelyl_1218_b: 기대값 Y L 0x2B9 0 → HW4.5 와 같이 13(같은 장 수)
  assert s.n_2b9 > 0                       # the cancel 13 once openpilot is off, the Model Y L and the HW4.5 alike
  assert s.n_2b9 == r1_case(HW45 if candidate == YL else YL, 4).n_2b9


# ------------------------------------------------------------------ KOVA kova_modelyl_1218_b: controlsd's curvature to angle
@pytest.mark.parametrize("kph", [10, 30, 50, 70, 90, 110, 130])
def test_controlsd_angle_with_the_model_y_l_vehicle_model(kph):
  """KOVA kova_modelyl_1218_b (장푸님 12/18 07:11:12 글 1583245208575807642·07:25:42 글 1583248854281887806 'B'): controlsd turns the
  desired curvature into the steering wheel angle with VehicleModel(CarParams) and paramsd's values (CarParams.steerRatio and stiffness
  1.0 at the start) in LatControlAngle; on the Model Y L that is its own vehicle model (3.040 m; the steer ratio 14.0 since
  kova_modelyl_1218_ilufix, the HW4.5 value - was 13.31): the HW4.5 control-path angle times the wheelbase ratio (3.040 / 2.890, +5.2 %)
  at low speed, a little less at speed by the slip factor (computed from the two vehicle models). The car controller then limits it with
  the Gen2 limits (opendbc test_kova_modelyl_1218, test_kova_modelyl_sr14_1218). KOVA kova_modelyl_1218_b: controlsd 굽음 → 핸들 각 = Y L
  제원 모델(ilufix 조향비 14.0: 저속 HW4.5 각 x 축거 비 +5.2 %, 빠르면 미끄럼 계수만큼 조금 덜 — 전 13.31 은 저속 HW4.5 와 같음)."""
  v = kph / 3.6
  curvature = 1.0 / v ** 2  # 1 m/s^2 lateral acceleration
  angle = {}
  for candidate in (YL, HW45):
    CP = params(candidate)
    VM = VehicleModel(CP)
    VM.update_params(1.0, CP.steerRatio)  # controlsd.py:80-83 with paramsd's start values
    CS = car.CarState.new_message(vEgo=v, steeringAngleDeg=0.0)
    _, angle[candidate], _ = LatControlAngle(CP, None, DT_CTRL).update(True, CS, VM, SimpleNamespace(roll=0.0, angleOffsetDeg=0.0), False,
                                                                      curvature, False, 0.0)
  yl, hw45 = params(YL), params(HW45)
  sf_yl, sf_hw45 = calc_slip_factor(VehicleModel(yl)), calc_slip_factor(VehicleModel(hw45))
  expected = (yl.steerRatio * yl.wheelbase) / (hw45.steerRatio * hw45.wheelbase) * (1 - sf_yl * v ** 2) / (1 - sf_hw45 * v ** 2)
  assert angle[YL] / angle[HW45] == pytest.approx(expected, rel=1e-9)
  assert angle[YL] != 0.0
  # KOVA kova_modelyl_1218_ilufix (장푸님 12/18 12:44:04 '1. B'): the steer ratio 14.0 = the HW4.5 one, so the angle is the HW4.5 one times the
  # wheelbase ratio (was about the same with 13.31: -0.016 % at 10 km/h) / 조향비 14.0 이면 HW4.5 각 x 축거 비(전 13.31 은 거의 같음)
  assert abs(angle[YL] / angle[HW45] / (yl.wheelbase / hw45.wheelbase) - 1) < (0.0005 if kph <= 10 else 0.03)  # 10 km/h -0.022 %, 130 -2.1 %
