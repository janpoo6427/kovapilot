"""KOVA kova_lowspeedsteer_1222 (janpoo 12/22 10:13:45 'D로 하고 실험실 기능으로 넣어줘', 11:27:10 '1. A 2. A 3.A'): the labs switch
steering.low_speed_curvature (kovapilot/lateral/low_speed_curvature.py, modeld's kova.LowSpeedCurvature).

1 off (the default), the labs switch off, a torque steering car, a dashcam car, notCar, no 'action' in the model output, at or above
  2.5 m/s: apply returns the action it was given (is)
2 on, 0.3 < v < 2.5: the one-frame sum of kova_rampslow_1222 s/smooth.py 'A+거리0.5m' (within 1e-9), the acceleration and the stop
  of the action given, prev_action and the action given unchanged
3 at or below 0.3 m/s: the same object (stock holds the last curvature)
4 at 2.5 m/s no step: the curvature at 2.5 - eps differs from the stock one at 2.5 by the order of eps
5 decision 1 A: on to off and off to on while steering below 9 km/h wait; taken on a frame without lateral control or at or above
  2.5 m/s; read on the first frame and every 20 frames only
6 a read that fails runs off (taken by the same rule), logged once; an error in the sum leaves the frame as given, logged once
7 the definition, the off value row 'off' in KovaLink, angleSteering met on an angle steering car and unsupported on a torque
  steering car or a dashcam car (every platform), unknown without CarParams; kovaweb lists it on an angle steering car only
8 modeld: made right after LaneCurvature, applied right after get_action_from_model and before prev_action = action (source order)
9 time: 100,000 applies off and on (us per frame printed, no judgement)
KOVA: 실험실 '저속에서 필요한 만큼 꺾기' 시험(같은 객체, 식, 이음, 정할 것 1 A, 실패, 정의, modeld 줄 차례, 시간).
"""
import functools
import math
import time
from pathlib import Path

import numpy as np
import pytest

import openpilot.cereal.messaging as messaging
from opendbc.car.car_helpers import interfaces
from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.kovapilot.config import kova_params_cache, setting_conditions as sc
from openpilot.kovapilot.config.kova_params import bundled_setting
from openpilot.kovapilot.lateral import low_speed_curvature as lsc
from openpilot.kovapilot.lateral.low_speed_curvature import (DIST, FLOOR, LOW_SPEED, LOW_SPEED_CURVATURE_KEY, MIN_SPEED, READ_EVERY,
                                                              TAU_MAX, LowSpeedCurvature, low_speed_curvature, read_low_speed_curvature,
                                                              running_low_speed_curvature)
from openpilot.kovapilot.tests.test_gateway_apply_states import car_params
from openpilot.kovapilot.tests.test_lateral_delay_1219 import FakeParams

KEY = LOW_SPEED_CURVATURE_KEY
MODELD = Path(lsc.__file__).parents[2] / "selfdrive/modeld/modeld.py"
ANGLE = car.CarParams.SteerControlType.angle
TORQUE = car.CarParams.SteerControlType.torque
ON = {"labs.enabled": 1, KEY: 1}
ANGLE_RAW = car_params(long=True)  # the Hyundai/Kia CAN FD angle steering car of the gateway tests


@functools.cache
def _stock() -> dict:
  """modeld.py's own get_action_from_model and its constants, run from the copy's source: modeld imports the new tinygrad
  (tinygrad.codegen.compile), which the test environment has not, so importing modeld fails there (as for the base's modeld tests)."""
  import ast
  from openpilot.selfdrive.controls.lib import drive_helpers
  from openpilot.selfdrive.modeld.constants import ModelConstants, Plan
  names = {"LAT_SMOOTH_SECONDS", "LONG_SMOOTH_SECONDS", "MIN_LAT_CONTROL_SPEED"}
  body = [n for n in ast.parse(MODELD.read_text(encoding="utf-8")).body
          if (isinstance(n, ast.Assign) and len(n.targets) == 1 and getattr(n.targets[0], "id", None) in names)
          or (isinstance(n, ast.FunctionDef) and n.name == "get_action_from_model")]
  assert len(body) == 4
  ns = {"np": np, "log": log, "ModelConstants": ModelConstants, "Plan": Plan, "smooth_value": drive_helpers.smooth_value,
        "should_stop": drive_helpers.should_stop, "get_accel_from_plan": drive_helpers.get_accel_from_plan,
        "get_curvature_from_plan": drive_helpers.get_curvature_from_plan}
  exec(compile(ast.Module(body=body, type_ignores=[]), str(MODELD), "exec"), ns)
  return ns


@functools.cache
def _raw(name="KIA_SORENTO") -> bytes:
  """The CarParams bytes of a platform (as card puts them)."""
  return interfaces[name].get_non_essential_params(name).to_bytes()


def _reader(raw):
  return messaging.log_from_bytes(raw, car.CarParams)


@pytest.fixture(autouse=True)
def _fresh_cache(monkeypatch):
  monkeypatch.setattr(kova_params_cache, "_shared", None)


def _action(curvature=-0.008, accel=0.42, stop=False):
  return log.ModelDataV2.Action(desiredCurvature=curvature, desiredAcceleration=accel, shouldStop=stop)


def _out(a_lat=-0.05, accel=0.42):
  return {"action": np.array([[a_lat, accel]], dtype=np.float32), "plan": None}


def _made(raw=ANGLE_RAW, values=ON, cp=None):
  """LowSpeedCurvature on that car with those saved values, after one frame without lateral control (the switch taken)."""
  ls = LowSpeedCurvature(_reader(raw) if cp is None else cp, FakeParams(raw, values))
  ls.apply(_action(), _out(), _action(), 1.5, False)
  return ls


def _rampslow_one_frame(a_lat, prev, v):
  """kova_rampslow_1222 s/smooth.py 'A+거리0.5m' for one frame after prev: seq(a_lat / max(1.0, v)**2, tau_dist(0.5))."""
  raw = a_lat / np.maximum(1.0, v) ** 2
  ta = float(np.clip(0.5 / np.maximum(v, 0.3) - 0.5 / 2.5, 0, 2.0))
  al = 1.0 if ta <= 0 else 1 - np.exp(-0.05 / ta)
  return al * raw + (1 - al) * prev


def _lowstop_c_one_frame(a_lat, prev, v):
  """kova_lowstop_1222 s/ana.py 'C (<= 2x stock)' (kova_lowstopc_1222, janpoo 12/22 19:14:08 'C') for one frame after prev: the
  'A+거리0.5m' smoothing above with raw = a_lat * min(1 / max(1.0, v)**2, 2 / 6.25)."""
  raw = a_lat * min(1.0 / np.maximum(1.0, v) ** 2, 2.0 / 6.25)
  ta = float(np.clip(0.5 / np.maximum(v, 0.3) - 0.5 / 2.5, 0, 2.0))
  al = 1.0 if ta <= 0 else 1 - np.exp(-0.05 / ta)
  return al * raw + (1 - al) * prev


def _lowstop15_one_frame(a_lat, prev, v):
  """kova_lowstopcheck_1223 'C1.5' (kova_lowstop15_1223, janpoo 12/23 09:21:56 '1.5배') for one frame after prev: the 'A+거리0.5m'
  smoothing above with raw = a_lat * min(1 / max(1.0, v)**2, 1.5 / 6.25)."""
  raw = a_lat * min(1.0 / np.maximum(1.0, v) ** 2, 1.5 / 6.25)
  ta = float(np.clip(0.5 / np.maximum(v, 0.3) - 0.5 / 2.5, 0, 2.0))
  al = 1.0 if ta <= 0 else 1 - np.exp(-0.05 / ta)
  return al * raw + (1 - al) * prev


class FakeLog:
  def __init__(self):
    self.lines = []

  def exception(self, text, *a, **k):
    self.lines.append(("exception", text))

  def info(self, text, *a, **k):
    self.lines.append(("info", text))


# ---- 1 the same object ---------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("case", ["nothing saved", "saved 0", "labs off", "torque", "dashcam", "notCar", "no action", "at 2.5 m/s",
                                  "above 2.5 m/s"])
def test_1_off_and_out_of_range_give_the_action_itself(case):
  raw, values, cp = ANGLE_RAW, dict(ON), None
  if case == "nothing saved":
    values = {"labs.enabled": 1}
  elif case == "saved 0":
    values[KEY] = 0
  elif case == "labs off":
    values["labs.enabled"] = 0
  elif case == "torque":
    raw = _raw("KIA_SORENTO")
    assert _reader(raw).steerControlType == TORQUE
  elif case in ("dashcam", "notCar"):
    cp = _reader(raw).as_builder()
    setattr(cp, "dashcamOnly" if case == "dashcam" else "notCar", True)
  ls = _made(raw, values, cp)
  v = {"at 2.5 m/s": LOW_SPEED, "above 2.5 m/s": 4.0}.get(case, 1.5)
  out = {"plan": None} if case == "no action" else _out()
  for i in range(3 * READ_EVERY):
    action, prev = _action(), _action(-0.002)
    assert ls.apply(action, out, prev, v, i % 3 != 0) is action, (case, i)
  assert ls.active == (case in ("no action", "at 2.5 m/s", "above 2.5 m/s")), case  # on there, the output is still the stock one


# ---- 2 the sum ---------------------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("v", [0.31, 0.5, 0.8, 1.0, 1.3, 1.7, 2.0, 2.3, 2.49])
@pytest.mark.parametrize("a_lat, prev_c", [(-0.05, -0.008), (0.02, 0.011), (-0.11, 0.0)])
def test_2_on_below_9_kmh_is_the_rampslow_sum(v, a_lat, prev_c):
  ls = _made()
  assert ls.active
  out = _out(a_lat, 0.37)
  a = float(out["action"][0, 0])
  action, prev = _action(-0.0031, 0.37, True), _action(prev_c, -0.2, False)
  before = (action.desiredCurvature, action.desiredAcceleration, action.shouldStop, prev.desiredCurvature, prev.desiredAcceleration)
  got = ls.apply(action, out, prev, v, True)
  assert got is not action and isinstance(got, type(action))
  want = _lowstop15_one_frame(a, prev.desiredCurvature, v)
  assert abs(low_speed_curvature(a, prev.desiredCurvature, v) - want) < 1e-9
  assert got.desiredCurvature == float(np.float32(low_speed_curvature(a, prev.desiredCurvature, v)))  # the Float32 field
  assert got.desiredAcceleration == action.desiredAcceleration and got.shouldStop == action.shouldStop
  assert (action.desiredCurvature, action.desiredAcceleration, action.shouldStop, prev.desiredCurvature,
          prev.desiredAcceleration) == before
  # the parts: the floor, the smoothing time
  tau = min(max(DIST / max(v, MIN_SPEED) - DIST / LOW_SPEED, 0.0), TAU_MAX)
  assert 0.0 < tau < TAU_MAX and abs(FLOOR - LOW_SPEED / math.sqrt(1.5)) < 1e-12 and DIST == 0.5
  assert abs(tau - (0.5 / v - 0.2)) < 1e-12


def test_2_the_smoothing_times_of_the_description():
  # 0.4 s at 3 km/h, 0.1 s at 6 km/h, 0 from 9 km/h (kova_params.json description)
  for kph, want in ((3.0, 0.4), (6.0, 0.1), (9.0, 0.0)):
    v = kph / 3.6
    assert abs(max(DIST / max(v, MIN_SPEED) - DIST / LOW_SPEED, 0.0) - want) < 1e-9, kph


# ---- 3 at or below 0.3 m/s ---------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("v", [0.0, 0.1, 0.29, MIN_SPEED])
@pytest.mark.parametrize("lat", [True, False])
def test_3_at_or_below_0_3_ms_the_action_itself(v, lat):
  ls = _made()
  action = _action()
  assert ls.active and ls.apply(action, _out(), _action(-0.004), v, lat) is action


def test_3_the_constants_are_modelds():
  stock = _stock()
  assert MIN_SPEED == stock["MIN_LAT_CONTROL_SPEED"] == 0.3 and stock["LAT_SMOOTH_SECONDS"] == 0.0
  assert LOW_SPEED == 2.5 and READ_EVERY == 20
  prev = _action(-0.004)
  for v in (0.0, 0.2, MIN_SPEED):  # stock holds the last curvature there (so apply gives that action back)
    assert stock["get_action_from_model"](_out(), prev, 0.27, 0.6, v).desiredCurvature == prev.desiredCurvature, v
  assert "    desired_curvature = model_output['action'][0,0] / (max(2.5, v_ego))**2\n" in MODELD.read_text(encoding="utf-8")


# ---- 4 no step at 9 km/h -----------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("a_lat, prev_c", [(-0.05, -0.008), (0.03, -0.02)])
def test_4_no_step_at_9_kmh(a_lat, prev_c):
  get_action_from_model = _stock()["get_action_from_model"]
  out = _out(a_lat)
  a = float(out["action"][0, 0])
  stock = get_action_from_model(out, _action(prev_c), 0.27, 0.6, LOW_SPEED)
  assert stock.desiredCurvature == float(np.float32(a / LOW_SPEED ** 2))  # the stock value at 2.5 m/s (no smoothing)
  slope = 2 * abs(a) / LOW_SPEED ** 3  # d(a / v**2)/dv at 2.5 m/s
  for eps in (1e-2, 1e-3, 1e-4, 1e-5):
    step = abs(low_speed_curvature(a, prev_c, LOW_SPEED - eps) - a / LOW_SPEED ** 2)
    assert abs(step / eps - slope) < 0.05 * slope, eps  # of the order of eps: no step
  ls = _made()
  action = _action()
  assert ls.apply(action, out, _action(prev_c), LOW_SPEED, True) is action  # at 2.5 m/s: the stock action itself


# ---- 5 decision 1 A and the reads ----------------------------------------------------------------------------------------
def test_5_a_change_waits_while_steering_below_9_kmh_and_it_is_read_every_second(monkeypatch):
  wanted, reads = {"on": True}, []

  def running(params, CP):
    reads.append(len(reads))
    return wanted["on"]
  monkeypatch.setattr(lsc, "running_low_speed_curvature", running)
  monkeypatch.setattr(lsc, "cloudlog", FakeLog())
  ls = LowSpeedCurvature(None, None)
  frames = []

  def step(v, lat):
    action = _action()
    on = ls.apply(action, _out(), _action(-0.004), v, lat) is not action
    frames.append(on)
    return on

  # steering below 9 km/h from the first frame: on is read, not taken
  assert not any(step(1.5, True) for _ in range(30)) and ls.wanted and not ls.active
  # a frame without lateral control takes it (and is computed: controlsd follows the car then)
  assert step(1.5, False) and ls.active
  assert all(step(1.2, True) for _ in range(5))
  # off is read at the next read frame (40) while steering below 9 km/h: still on until 9 km/h
  wanted["on"] = False
  assert all(step(1.5, True) for _ in range(20)) and not ls.wanted and ls.active
  assert not step(LOW_SPEED, True) and not ls.active  # at 2.5 m/s it is taken (the stock action there anyway)
  assert not any(step(1.5, True) for _ in range(10))
  # on again while steering below 9 km/h: waits; taken when the lateral control goes off
  wanted["on"] = True
  assert not any(step(1.5, True) for _ in range(25)) and ls.wanted and not ls.active
  assert step(2.0, False) and ls.active and step(2.0, True)
  # the reads: the first frame and every READ_EVERY frames, nothing else
  n = len(frames)
  assert len(reads) == ls.reads == math.ceil(n / READ_EVERY), (len(reads), n)
  assert [line for line in lsc.cloudlog.lines if line[0] == "info"] == [("info", "kova_low_speed_curvature: on"),
                                                                        ("info", "kova_low_speed_curvature: off"),
                                                                        ("info", "kova_low_speed_curvature: on")]


def test_5_the_real_reads_take_the_definitions_judgement():
  raw = ANGLE_RAW
  assert running_low_speed_curvature(FakeParams(raw, ON), _reader(raw)) is True
  assert running_low_speed_curvature(FakeParams(raw, {**ON, "labs.enabled": 0}), _reader(raw)) is False
  assert running_low_speed_curvature(FakeParams(raw, {"labs.enabled": 1}), _reader(raw)) is False
  assert running_low_speed_curvature(FakeParams(_raw("KIA_SORENTO"), ON), _reader(_raw("KIA_SORENTO"))) is False
  for saved, want in ((0, 0), (1, 1), (2, 0), (True, 0), (1.0, 0), ("1", 0), (None, 0)):
    kova_params_cache._shared = None
    assert read_low_speed_curvature(FakeParams(raw, {KEY: saved})) == want, saved
  kova_params_cache._shared = None
  assert read_low_speed_curvature(FakeParams(raw, broken=True)) == 0
  kova_params_cache._shared = None
  assert read_low_speed_curvature(FakeParams(raw, {})) == 0


# ---- 6 failures --------------------------------------------------------------------------------------------------------------
def test_6_a_read_that_fails_runs_off_by_the_same_rule_logged_once(monkeypatch):
  state = {"fail": False}

  def running(params, CP):
    if state["fail"]:
      raise RuntimeError("the store is broken")
    return True
  monkeypatch.setattr(lsc, "running_low_speed_curvature", running)
  monkeypatch.setattr(lsc, "cloudlog", FakeLog())
  ls = LowSpeedCurvature(None, None)
  ls.apply(_action(), _out(), _action(), 1.5, False)
  assert ls.active
  state["fail"] = True
  for _ in range(3 * READ_EVERY):  # steering below 9 km/h: off waits
    action = _action()
    assert ls.apply(action, _out(), _action(), 1.5, True) is not action
  assert not ls.wanted and ls.active
  action = _action()
  assert ls.apply(action, _out(), _action(), 1.5, False) is action and not ls.active  # taken without lateral control
  assert [line for line in lsc.cloudlog.lines if line[0] == "exception"] == [
    ("exception", "kova_low_speed_curvature: the setting could not be read, runs off")]


class RaisingParams:
  """Params whose every read raises (a store that cannot be reached)."""

  def get(self, *a, **k):
    raise OSError("no params")

  def get_bool(self, *a, **k):
    raise OSError("no params")


def test_6_a_broken_store_and_unreadable_params_run_off():
  for params in (FakeParams(ANGLE_RAW, broken=True), RaisingParams()):
    kova_params_cache._shared = None
    ls = LowSpeedCurvature(_reader(ANGLE_RAW), params)
    for lat in (False, True, False):
      action = _action()
      assert ls.apply(action, _out(), _action(), 1.5, lat) is action
    assert not ls.active


@pytest.mark.parametrize("bad", ["a string", np.array([[np.nan, 0.1]], dtype=np.float32), np.zeros((0,), dtype=np.float32), None])
def test_6_an_error_in_the_sum_leaves_the_frame_as_given_logged_once(monkeypatch, bad):
  ls = _made()
  monkeypatch.setattr(lsc, "cloudlog", FakeLog())
  for _ in range(3):
    action = _action()
    assert ls.apply(action, {"action": bad}, _action(), 1.5, True) is action
  action = _action()
  assert ls.apply(action, _out(), _action(), 1.5, True) is not action  # the next good frame as before
  logged = [line for line in lsc.cloudlog.lines if line[0] == "exception"]
  if isinstance(bad, np.ndarray) and bad.size:
    assert logged == []  # NaN: not finite, the action given (no error)
  else:
    assert logged == [("exception", "kova_low_speed_curvature: failed, this frame as stock")]
  action = _action()
  assert ls.apply(action, _out(), None, 1.5, True) is action  # no prev_action: an error too, not logged again


# ---- 7 the definition, the link row, the condition -----------------------------------------------------------------------
def test_7_the_definition():
  s = bundled_setting(KEY)
  assert (s["groupId"], s["order"], s["type"], s["control"], s["options"], s["defaultValue"], s["offValue"]) == \
    ("labs", 104, "enum", "switch", [0, 1], 0, 0)
  assert s["statusTitle"] == {"ko": "저속 꺾기", "en": "Low-speed steer"}
  assert s["title"] == {"ko": "저속에서 필요한 만큼 꺾기", "en": "Steer as much as needed at low speed"}
  assert s["optionTitles"] == {"0": {"ko": "끔", "en": "Off"}, "1": {"ko": "켬", "en": "On"}}
  assert s["readers"] == ["openpilot.kovapilot.lateral.low_speed_curvature"]
  assert s["dependencies"] == [
    {"setting": "labs.enabled", "equals": 1, "title": {"ko": "실험실 기능 '켬'", "en": "Labs features 'On'"}},
    {"condition": "angleSteering", "title": {"ko": "각도 조향 차", "en": "Angle steering car"}}]
  assert (s["access"], s["risk"], s["applyPolicy"], s["applyTiming"], s["savePolicy"], s["availability"]) == \
    ("readWrite", "control", "immediate", "immediate", "anytime", "available")
  assert sc.parent_of(s) == "labs.enabled"
  for text in ("시속 9 km 밑에서도 모델이 원하는 만큼 조향합니다.", "시속 3 km 0.4초, 6 km 0.1초, 9 km 부터 0", "차에서는 아직 확인 전입니다."):
    assert text in s["description"]["ko"], text
  assert "9 km/h" in s["description"]["en"] and "Not checked on a car yet." in s["description"]["en"]


def test_7_the_off_value_row_is_off_in_kovalink():
  from openpilot.kovapilot.gateway import runtime_states
  s = bundled_setting(KEY)
  row = {**s, "availability": "available", "applyStatus": "available", "applyState": "applied",
         "dependencies": [{**d, "state": "met"} for d in s["dependencies"]]}
  assert runtime_states.row_state({**row, "value": 0, "appliedValue": 0}) == "off"
  assert runtime_states.row_state({**row, "value": 1, "appliedValue": 1}) == "active"
  rows = [{**row, "value": 0}]
  runtime_states.add_runtime_states(rows)
  assert rows[0]["runtimeStates"] == [{"title": s["statusTitle"], "state": "off"}]


def test_7_angle_steering_met_on_angle_cars_only():
  angle, torque = _reader(ANGLE_RAW), _reader(_raw("KIA_SORENTO"))
  assert angle.steerControlType == ANGLE and torque.steerControlType == TORQUE
  assert sc.facts(angle, None)["angleSteering"] == sc.MET and sc.facts(torque, None)["angleSteering"] == sc.UNSUPPORTED
  assert sc.facts(angle, None)["torqueSteering"] == sc.UNSUPPORTED and sc.facts(torque, None)["torqueSteering"] == sc.MET
  for field in ("dashcamOnly", "notCar", "passive"):
    cp = angle.as_builder()
    setattr(cp, field, True)
    assert sc.angle_steering(cp) is False and sc.facts(cp, None)["angleSteering"] == sc.UNSUPPORTED, field
  none = sc.condition_states(None, release_branch=False, longitudinal_saved=False, disengage_on_accelerator=False)
  assert none["angleSteering"] == sc.UNKNOWN
  # the judgement: hidden with the labs switch off, not supported on a torque car, the car runs the off value
  s = bundled_setting(KEY)
  assert sc.car_effective(s, ON, angle) == 1 and sc.car_effective(s, {**ON, "labs.enabled": 0}, angle) == 0
  assert sc.car_effective(s, ON, torque) == 0
  judged = sc.evaluate([s], {**ON, "labs.enabled": 0}, sc.facts(angle, None))[KEY]
  assert judged["visibility"] == sc.CONDITION_HIDDEN and judged["effective"] == 0
  judged = sc.evaluate([s], ON, sc.facts(torque, None), load_conditions())[KEY]
  assert judged["visibility"] == sc.UNSUPPORTED and "각도 조향 차만" in judged["guide"]["ko"]


def load_conditions():
  from openpilot.kovapilot.config.kova_params import load_bundled_catalog
  return load_bundled_catalog()["conditions"]


def test_7_every_platform_angle_steering_is_its_steer_control_type():
  from opendbc.car.values import PLATFORMS
  angle = 0
  for name in sorted(PLATFORMS):
    cp = _reader(_raw(name))
    want = cp.steerControlType == ANGLE and not (cp.dashcamOnly or cp.notCar or cp.passive)
    angle += want
    assert bool(sc.angle_steering(cp)) == want, name
    assert sc.facts(cp, None)["angleSteering"] == (sc.MET if want else sc.UNSUPPORTED), name
  assert angle >= 1


def test_7_kovaweb_lists_it_on_an_angle_steering_car_only():
  from openpilot.kovapilot.tests.test_kovaweb_unsupported_1219 import _sorento, _world

  def listed(raw):
    return {item["key"] for item in _world(raw)[3].document()["settings"]}
  assert KEY in listed(car_params(long=True)) and KEY in listed(car_params(long=False)) and KEY in listed(None)
  assert KEY not in listed(_sorento())


# ---- 8 modeld --------------------------------------------------------------------------------------------------------------
def test_8_modeld_applies_it_right_after_the_model_action():
  src = MODELD.read_text(encoding="utf-8")
  head, main = src.split("def main(demo=False):", 1)
  assert "low_speed_curvature" not in head and "LowSpeedCurvature" not in head  # no new import in modeld (kova has it)
  lane = "  kova_curvature = kova.LaneCurvature(CP)  # KOVA lane centering, lane guard, curve assist, return, settle\n"
  low = "  kova_low_speed = kova.LowSpeedCurvature(CP, params)  # KOVA kova_lowspeedsteer_1222"
  assert lane + low in main and main.count("kova.LowSpeedCurvature(") == 1
  d = main.index("      if not sm['carControl'].latActive:\n        prev_action.desiredCurvature = sm['controlsState'].curvature\n")
  a = main.index("      action = get_action_from_model(model_output, prev_action, lat_action_t, long_action_t, v_ego)\n")
  b = main.index("      action = kova_low_speed.apply(action, model_output, prev_action, v_ego, sm['carControl'].latActive)  # KOVA")
  c = main.index("      prev_action = action\n")
  assert d < a < b < c and len(main[a:c].splitlines()) == 2 and src.count("kova_low_speed.apply(") == 1
  # the stock lines it leaves: the floor, the smoothing, the hold speed, the model input
  assert "    desired_curvature = model_output['action'][0,0] / (max(2.5, v_ego))**2\n" in head
  assert "LAT_SMOOTH_SECONDS = 0.0\n" in head and "MIN_LAT_CONTROL_SPEED = 0.3\n" in head
  assert "      'action_t': np.array([lat_action_t, long_action_t], dtype=np.float32),\n" in main
  from openpilot.kovapilot.addon import modeld as kova
  assert kova.LowSpeedCurvature is LowSpeedCurvature


# ---- 9 time ------------------------------------------------------------------------------------------------------------------
def test_9_time_per_frame():
  out, prev = _out(), _action(-0.004)
  n = 100_000
  for name, values in (("off", {"labs.enabled": 1}), ("on", ON)):
    kova_params_cache._shared = None
    ls = _made(values=values)
    action = _action()
    t0 = time.perf_counter()
    for _ in range(n):
      ls.apply(action, out, prev, 1.5, True)
    us = (time.perf_counter() - t0) / n * 1e6
    print(f"kova_lowspeedsteer_1222 time {name}: {us:.2f} us per frame ({n} frames, {ls.reads} reads)")
    assert ls.active == (name == "on") and math.isfinite(us)
