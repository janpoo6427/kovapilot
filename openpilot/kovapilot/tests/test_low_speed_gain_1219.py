"""KOVA kova_lowsteer_1219 (janpoo 12/19 16:38:45 '추천대로 수정해보고 다시 주행 후 로그분석을 해보자', 16:39:21 '다른 차량도 조향감이
이상해질까봐'): steering.low_speed_gain - the low speed feedback strength of the torque controller (100/90/75/60 %).

(가) 100 (default/off), a read failure, an odd value, an angle steering car, an unknown car, no CarParams: the PID gets the two stock
    lists themselves (is), the controller output is the stock one byte for byte.
(나) 90/75/60: the gain ratio is f up to 30 km/h, rises monotonically f -> 1 from 30 to 55 km/h; the table points from 55 km/h hold
    the stock floats, from 30 m/s the gain and the output are the stock bytes, between 55 km/h and 30 m/s the gain is within 2 ulp
    of the stock one (np.interp on a segment that starts at 55 km/h instead of 15 m/s); table values = stock gain x g.
(다) only p changes: f, d, the limits, steer_max and (unclipped) i are the stock ones.
(라) every torque steering platform that runs latcontrol_torque, nothing saved: the stock lists and 200 random inputs byte for byte as
    the stock PID; an angle steering car never runs it (controlsd) and reads 100 even with 75 saved.
(마) the definition: the off value row is 'off' in KovaLink, kovaweb does not list it on an angle steering car.
KOVA kova_lowsteer_1219: 저속 조향 세기 — 기본·실패 = 원래 목록 그대로·바이트 같음, 90/75/60 = 30 km/h 밑 f·55 km/h 위 원래, p 만 바뀜, 모든 토크 차 같음.
"""
import functools
import struct

import numpy as np
import pytest

import openpilot.cereal.messaging as messaging
import openpilot.common.params as params_module
from opendbc.car.car_helpers import interfaces
from opendbc.car.structs import car
from opendbc.car.values import PLATFORMS
from opendbc.car.vehicle_model import VehicleModel
from openpilot.cereal import log
from openpilot.common.pid import PIDController
from openpilot.common.realtime import DT_CTRL
from openpilot.kovapilot.config import kova_params_cache, setting_conditions as sc
from openpilot.kovapilot.config.kova_params import bundled_setting
from openpilot.kovapilot.lateral import low_speed_gain as lsg
from openpilot.kovapilot.lateral.low_speed_gain import (DEFAULT, FULL_SPEED, LOW_SPEED, LOW_SPEED_GAIN_KEY, STEP, VALUES,
                                                        low_speed_kp_table, read_low_speed_gain, running_low_speed_gain, strength)
from openpilot.kovapilot.tests.test_gateway_apply_states import car_params
from openpilot.kovapilot.tests.test_lateral_delay_1219 import FakeParams
from openpilot.selfdrive.controls.lib.latcontrol_torque import INTERP_SPEEDS, KI, KP_INTERP, LatControlTorque

SCALED = (90, 75, 60)
ODD = (47, 0, 101, 120, -5, 75.0, "75", True, None, [75])
ANGLE = car.CarParams.SteerControlType.angle
TORQUE = car.CarParams.SteerControlType.torque


@functools.cache
def _cp(name="KIA_SORENTO") -> bytes:
  """The CarParams bytes of a platform (as card puts them; written once)."""
  return interfaces[name].get_non_essential_params(name).to_bytes()


def _reader(raw):
  return messaging.log_from_bytes(raw, car.CarParams)


@pytest.fixture(autouse=True)
def _fresh_cache(monkeypatch):
  monkeypatch.setattr(kova_params_cache, "_shared", None)


def _saved(monkeypatch, raw, values=None, broken=False):
  """What Params() gives the reader (kova_values(None) makes its own Params)."""
  fake = FakeParams(raw, values, broken=broken)
  monkeypatch.setattr(params_module, "Params", lambda *a, **k: fake)
  kova_params_cache._shared = None
  return fake


def _controllers(raw):
  """(the controller as controlsd makes it, the same controller with the stock PID line of c9b0fde84 :45-46, VM)."""
  reader = _reader(raw)
  lac = LatControlTorque(reader, interfaces[reader.carFingerprint](reader), DT_CTRL)
  ref = LatControlTorque(reader, interfaces[reader.carFingerprint](reader), DT_CTRL)
  ref.pid = PIDController([INTERP_SPEEDS, KP_INTERP], KI, rate=1/ref.dt)
  ref.update_limits()
  return lac, ref, VehicleModel(reader)


def _inputs(n, seed, v_lo=0.0, v_hi=40.0):
  rng = np.random.default_rng(seed)
  out = []
  for _ in range(n):
    r = rng.random(8)
    u = rng.uniform(-1.0, 1.0, 4)
    g = rng.normal(0.0, 1.0, 2)
    out.append({"v": float(v_lo + (v_hi - v_lo) * r[0]), "angle": float(450 * u[0] if r[1] < 0.2 else 15 * g[0]),
                "curv": float(0.2 * u[1] if r[2] < 0.2 else 0.02 * g[1]), "pressed": bool(r[3] < 0.15), "active": bool(r[4] < 0.85),
                "roll": float(0.08 * u[2]), "offset": float(2 * u[3]), "delay": float(0.1 + 0.5 * r[5]), "limited": bool(r[6] < 0.1),
                "climited": bool(r[7] < 0.1)})
  return out


def _step(lac, VM, x):
  CS = car.CarState.new_message(vEgo=x["v"], steeringAngleDeg=x["angle"], steeringPressed=x["pressed"])
  lp = log.VehicleParameters.new_message(angleOffsetDeg=x["offset"], roll=x["roll"])
  torque, angle, pid_log = lac.update(x["active"], CS, VM, lp, x["limited"], x["curv"], x["climited"], x["delay"])
  return struct.pack("<dd", torque, angle) + pid_log.to_bytes()


def _same_lists(table):
  return table[0] is INTERP_SPEEDS and table[1] is KP_INTERP


# ---- (가) the default and every failure: the stock lists themselves ------------------------------------------------------
def test_the_definition():
  setting = bundled_setting(LOW_SPEED_GAIN_KEY)
  assert setting["options"] == list(VALUES) and setting["offValue"] == setting["defaultValue"] == DEFAULT == 100
  assert setting["applyTiming"] == "reboot" and [d["condition"] for d in setting["dependencies"]] == ["torqueSteering"]
  assert setting["statusTitle"]["ko"] == setting["title"]["ko"] == "저속 조향 세기"
  assert setting["readers"] == ["openpilot.kovapilot.lateral.low_speed_gain"]
  assert [setting["optionTitles"][str(v)]["ko"] for v in VALUES] == ["100% (기본)", "90%", "75%", "60%"]


@pytest.mark.parametrize("case", ["nothing saved", "100", "broken store", *[f"odd {v!r}" for v in ODD]])
def test_default_and_failures_give_the_stock_lists_and_bytes(monkeypatch, case):
  cp = _cp()
  if case == "broken store":
    _saved(monkeypatch, cp, broken=True)
  elif case.startswith("odd"):
    _saved(monkeypatch, cp, {LOW_SPEED_GAIN_KEY: ODD[[f"odd {v!r}" for v in ODD].index(case)]})
  else:
    _saved(monkeypatch, cp, {} if case == "nothing saved" else {LOW_SPEED_GAIN_KEY: 100})
  assert running_low_speed_gain(None, _reader(cp)) == 100
  assert _same_lists(low_speed_kp_table(_reader(cp), INTERP_SPEEDS, KP_INTERP))
  lac, ref, VM = _controllers(cp)
  assert _same_lists(lac.pid._k_p)
  for x in _inputs(300, 7):
    assert _step(lac, VM, x) == _step(ref, VM, x)


def test_angle_unknown_no_cp_and_errors_give_the_stock_lists(monkeypatch):
  angle = messaging.log_from_bytes(car_params(long=True), car.CarParams)
  assert angle.steerControlType == ANGLE
  _saved(monkeypatch, _cp(), {LOW_SPEED_GAIN_KEY: 75})
  assert sc.facts(angle, None)["torqueSteering"] == sc.UNSUPPORTED
  assert running_low_speed_gain(None, angle) == 100 and _same_lists(low_speed_kp_table(angle, INTERP_SPEEDS, KP_INTERP))
  assert _same_lists(low_speed_kp_table(None, INTERP_SPEEDS, KP_INTERP))
  monkeypatch.setattr(sc, "facts", lambda CP, params: {**sc.condition_states(None, release_branch=False, longitudinal_saved=False,
                                                                             disengage_on_accelerator=False)})
  assert sc.facts(None, None)["torqueSteering"] == sc.UNKNOWN
  assert running_low_speed_gain(None, _reader(_cp())) == 100
  monkeypatch.undo()
  _saved(monkeypatch, _cp(), {LOW_SPEED_GAIN_KEY: 75})
  monkeypatch.setattr(lsg, "scaled_kp_table", lambda *a: 1 / 0)
  assert _same_lists(low_speed_kp_table(_reader(_cp()), INTERP_SPEEDS, KP_INTERP))
  monkeypatch.setattr(params_module, "Params", lambda *a, **k: 1 / 0)
  monkeypatch.setattr(lsg, "scaled_kp_table", lambda *a: [[1.0], [1.0]])
  assert running_low_speed_gain(None, _reader(_cp())) == 100
  assert read_low_speed_gain(type("S", (), {"values": lambda self: {LOW_SPEED_GAIN_KEY: 60}})()) == 60
  assert read_low_speed_gain(type("S", (), {"values": lambda self: {}})()) == 100


# ---- (나) 90/75/60 ------------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("value", SCALED)
def test_scaled_table(monkeypatch, value):
  f = value / 100
  _saved(monkeypatch, _cp(), {LOW_SPEED_GAIN_KEY: value})
  assert running_low_speed_gain(None, _reader(_cp())) == value
  speeds, values = low_speed_kp_table(_reader(_cp()), INTERP_SPEEDS, KP_INTERP)
  between = [LOW_SPEED + k * STEP for k in range(1, 14)]
  assert speeds == sorted({*map(float, INTERP_SPEEDS), LOW_SPEED, FULL_SPEED, *between}) and len(speeds) == len(set(speeds)) == 24
  assert max(between) < FULL_SPEED < LOW_SPEED + 14 * STEP
  for v, kp in zip(speeds, values, strict=True):
    stock = float(np.interp(v, INTERP_SPEEDS, KP_INTERP))
    assert kp == (stock if v >= FULL_SPEED else stock * strength(v, f)), v  # the table points: stock gain x g
  def stock_of(v):
    return np.interp(v, INTERP_SPEEDS, KP_INTERP)

  def new_of(v):
    return np.interp(v, speeds, values)
  low = np.linspace(0.0, LOW_SPEED, 4001)
  np.testing.assert_allclose(new_of(low) / stock_of(low), f, rtol=1e-9)
  mid = np.linspace(LOW_SPEED, FULL_SPEED, 4001)
  ratio = new_of(mid) / stock_of(mid)
  assert abs(ratio[0] - f) < 1e-12 and ratio[-1] == 1.0 and np.all(np.diff(ratio) >= -1e-12)
  high = np.linspace(30.0, 45.0, 3001)
  assert np.array_equal(new_of(high), stock_of(high))  # from 30 m/s: the stock bytes
  band = np.linspace(FULL_SPEED, 30.0, 20001)
  diff = np.abs(new_of(band) - stock_of(band))
  assert np.all(diff <= 2 * np.spacing(stock_of(band)))  # 55 km/h .. 30 m/s: within 2 ulp of the stock gain (1.5 % of speeds differ)
  # the controller from 55 km/h: same as the stock one (bytes from 30 m/s, within 1e-12 between)
  lac, ref, VM = _controllers(_cp())
  for x in _inputs(400, 11, v_lo=FULL_SPEED, v_hi=40.0):
    a, b = _step(lac, VM, x), _step(ref, VM, x)
    if x["v"] >= 30.0:
      assert a == b, x
    else:
      ta, tb = struct.unpack("<d", a[:8])[0], struct.unpack("<d", b[:8])[0]
      assert abs(ta - tb) <= 1e-12 * max(1.0, abs(tb)), x


# ---- (다) only p changes ------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("value", SCALED)
def test_only_the_p_term_changes(monkeypatch, value):
  _saved(monkeypatch, _cp(), {LOW_SPEED_GAIN_KEY: value})
  clipped = 0
  for x in _inputs(100, 23, v_hi=FULL_SPEED):
    lac, ref, VM = _controllers(_cp())
    assert lac.steer_max == ref.steer_max and (lac.pid.pos_limit, lac.pid.neg_limit) == (ref.pid.pos_limit, ref.pid.neg_limit)
    x = {**x, "active": True}
    _, _, a = lac.update(True, car.CarState.new_message(vEgo=x["v"], steeringAngleDeg=x["angle"], steeringPressed=x["pressed"]), VM,
                         log.VehicleParameters.new_message(angleOffsetDeg=x["offset"], roll=x["roll"]), x["limited"], x["curv"],
                         x["climited"], x["delay"])
    _, _, b = ref.update(True, car.CarState.new_message(vEgo=x["v"], steeringAngleDeg=x["angle"], steeringPressed=x["pressed"]), VM,
                         log.VehicleParameters.new_message(angleOffsetDeg=x["offset"], roll=x["roll"]), x["limited"], x["curv"],
                         x["climited"], x["delay"])
    assert (a.f, a.d, a.error, a.desiredLateralAccel, a.actualLateralAccel) == (b.f, b.d, b.error, b.desiredLateralAccel, b.actualLateralAccel)
    assert lac.pid.p == lac.pid.k_p * b.error and ref.pid.p == ref.pid.k_p * b.error
    assert lac.pid.k_p == pytest.approx(ref.pid.k_p * strength(x["v"], value / 100), rel=0.02)
    unclipped = all(lim.pos_limit > c.p + c.i + c.f > lim.neg_limit for c, lim in ((lac.pid, lac.pid), (ref.pid, ref.pid)))
    if unclipped:
      assert lac.pid.i == ref.pid.i and a.saturated == b.saturated
    else:
      clipped += 1
  assert clipped < 100


# ---- (라) every other car ------------------------------------------------------------------------------------------------
def test_every_torque_platform_with_nothing_saved_is_the_stock_bytes(monkeypatch):
  runs = {"torque": 0, "pid": 0}
  steps = _inputs(200, 31)
  for name in sorted(PLATFORMS):
    cp = _cp(name)
    reader = _reader(cp)
    if reader.steerControlType != TORQUE:
      continue
    runs[reader.lateralTuning.which()] += 1
    if reader.lateralTuning.which() != "torque":
      continue  # controlsd makes LatControlPID: this setting is not read there
    _saved(monkeypatch, cp, {})
    lac, ref, VM = _controllers(cp)
    assert _same_lists(lac.pid._k_p), name
    for x in steps:
      assert _step(lac, VM, x) == _step(ref, VM, x), name
  assert runs["torque"] >= 100 and runs["pid"] >= 1, runs


def test_angle_steering_cars_never_run_it(monkeypatch):
  # controlsd.py:59-66: angle -> LatControlAngle, curvature -> LatControlCurvature, pid -> LatControlPID; only torque tuning runs it
  angle = [name for name in sorted(PLATFORMS) if _reader(_cp(name)).steerControlType == ANGLE]
  assert len(angle) >= 1
  for name in angle:
    reader = _reader(_cp(name))
    _saved(monkeypatch, _cp(name), {LOW_SPEED_GAIN_KEY: 75})
    assert running_low_speed_gain(None, reader) == 100 and _same_lists(low_speed_kp_table(reader, INTERP_SPEEDS, KP_INTERP)), name


# ---- (마) KovaLink row and kovaweb ----------------------------------------------------------------------------------------
def test_off_value_row_is_off_and_kovaweb_hides_it_on_an_angle_car():
  from openpilot.kovapilot.gateway import runtime_states
  from openpilot.kovapilot.tests.test_kovaweb_unsupported_1219 import _sorento, _world
  setting = bundled_setting(LOW_SPEED_GAIN_KEY)
  row = {**setting, "availability": "available", "applyStatus": "available", "applyState": "applied",
         "dependencies": [{**d, "state": "met"} for d in setting["dependencies"]]}
  assert runtime_states.row_state({**row, "value": 100, "appliedValue": 100}) == "off"
  assert all(runtime_states.row_state({**row, "value": v, "appliedValue": v}) == "active" for v in SCALED)
  rows = [{**row, "value": 100}]
  runtime_states.add_runtime_states(rows)
  assert rows[0]["runtimeStates"] == [{"title": setting["statusTitle"], "state": "off"}]
  def listed(raw):
    return {item["key"] for item in _world(raw)[3].document()["settings"]}
  assert LOW_SPEED_GAIN_KEY in listed(_sorento()) and LOW_SPEED_GAIN_KEY in listed(None)
  assert LOW_SPEED_GAIN_KEY not in listed(car_params(long=True)) and LOW_SPEED_GAIN_KEY not in listed(car_params(long=False))
