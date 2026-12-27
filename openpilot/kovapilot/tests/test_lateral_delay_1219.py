"""KOVA kova_latdelay_1219 ⓑ (janpoo 12/19 08:36:51 '2.A로 하고 토크 차량에서만 코바웹에서 보이게', 09:14:24 승인): steering.lateral_delay.

- Automatic (0), an angle steering car, the condition not known, a reading that fails or a value that is not an option: lagd sends
  the learned message itself (the same bytes).
- A torque steering car with 0.25..0.60 s: every sent message carries that lateralDelay, every other field as learned; the LiveDelay
  lagd caches is the learned message, and the next start restores the learned value.
(lagd main runs here with stand-ins for its sockets and Params: 1,201 frames, the LiveDelay cache at frame 1,200.)
KOVA kova_latdelay_1219: 조향 늦음 — 자동·각도 차·모름·읽기 실패·이상값 = 바이트 그대로, 토크 차 고정값 = 보내는 lateralDelay 만, LiveDelay 는 배운 그대로.
"""
from copy import deepcopy

import numpy as np
import pytest

from opendbc.car.hyundai.interface import CarInterface as HyundaiInterface
from opendbc.car.structs import car
import openpilot.cereal.messaging as messaging
from openpilot.cereal import log
from openpilot.kovapilot.config import kova_params_cache, setting_conditions as sc
from openpilot.kovapilot.config.kova_params import KOVA_PARAMS_KEY, bundled_setting
from openpilot.kovapilot.lateral.lateral_delay import (FIXED_VALUES, LATERAL_DELAY_KEY, LateralDelaySetting, read_lateral_delay,
                                                       running_lateral_delay)
from openpilot.kovapilot.tests.test_gateway_apply_states import car_params
from openpilot.selfdrive.locationd import lagd

FRAMES = 1201


class FakeParams:
  """Params with CarParams, the saved KovaParams and the LiveDelay cache (puts recorded)."""

  def __init__(self, cp_bytes, values=None, broken=False, live_delay=None):
    self.data = {"CarParams": cp_bytes, "CarParamsPrevRoute": cp_bytes, "LiveDelay": live_delay}
    self.kova = {"schemaVersion": 999} if broken else {"schemaVersion": 1, "revision": 1, "values": dict(values or {})}
    self.puts = []

  def get(self, key, *args, **kwargs):
    if key == KOVA_PARAMS_KEY:
      return deepcopy(self.kova)
    return self.data.get(key)

  def get_bool(self, key, *args, **kwargs):
    return False

  def put(self, key, value, *args, **kwargs):
    self.puts.append((key, value))
    self.data[key] = value

  def remove(self, key):
    self.data[key] = None


class Stop(Exception):
  pass


def _run_lagd(monkeypatch, params, frames=FRAMES):
  """lagd.main with stand-in sockets: (the sent bytes in order, the LiveDelay puts)."""
  sent = []

  class PubMaster:
    def __init__(self, services):
      assert services == ["lateralDelay"]

    def send(self, service, dat):
      assert service == "lateralDelay"
      sent.append(bytes(dat))

  class SubMaster:
    def __init__(self, services, poll=None):
      self.frame = -1
      self.updated = {}
      self.logMonoTime = {}

    def update(self, timeout=None):
      self.frame += 1
      if self.frame >= frames:
        raise Stop

    def all_checks(self):
      return False

  monkeypatch.setattr(lagd.messaging, "PubMaster", PubMaster)
  monkeypatch.setattr(lagd.messaging, "SubMaster", SubMaster)
  monkeypatch.setattr(lagd, "Params", lambda: params)
  monkeypatch.setattr(lagd, "config_realtime_process", lambda *args, **kwargs: None)
  monkeypatch.setattr(kova_params_cache, "_shared", None)
  with pytest.raises(Stop):
    lagd.main()
  return sent, [value for key, value in params.puts if key == "LiveDelay"]


SORENTO_RAW = HyundaiInterface.get_non_essential_params("KIA_SORENTO").to_bytes()


def _sorento():
  return messaging.log_from_bytes(SORENTO_RAW, car.CarParams)  # as lagd reads it (a builder written twice makes pycapnp warn)


def _delay(dat):
  with log.Event.from_bytes(dat) as event:
    return event.lateralDelay.lateralDelay, event.lateralDelay.to_dict()


@pytest.fixture(autouse=True)
def _fresh_cache(monkeypatch):
  monkeypatch.setattr(kova_params_cache, "_shared", None)


def test_the_setting_and_its_condition():
  setting = bundled_setting(LATERAL_DELAY_KEY)
  assert setting["options"] == [0, *FIXED_VALUES] and setting["offValue"] == setting["defaultValue"] == 0
  assert setting["applyTiming"] == "reboot" and [d["condition"] for d in setting["dependencies"]] == ["torqueSteering"]
  torque = sc.facts(_sorento(), None)["torqueSteering"]
  angle = sc.facts(messaging.log_from_bytes(car_params(long=True), car.CarParams), None)["torqueSteering"]
  assert (torque, angle) == (sc.MET, sc.UNSUPPORTED)
  assert sc.condition_states(None, release_branch=False, longitudinal_saved=False,
                             disengage_on_accelerator=False)["torqueSteering"] == sc.UNKNOWN


@pytest.mark.parametrize("value", FIXED_VALUES)
def test_a_torque_car_runs_the_fixed_value(value):
  cp = _sorento()
  assert running_lateral_delay(FakeParams(SORENTO_RAW, {LATERAL_DELAY_KEY: value}), cp) == pytest.approx(value / 100)
  assert read_lateral_delay(type("S", (), {"values": lambda self: {LATERAL_DELAY_KEY: value}})()) == value


def test_automatic_angle_unknown_broken_and_odd_values_run_automatic():
  cp = _sorento()
  assert running_lateral_delay(FakeParams(SORENTO_RAW, {}), cp) is None  # Automatic (default)
  assert running_lateral_delay(FakeParams(SORENTO_RAW, {LATERAL_DELAY_KEY: 0}), cp) is None
  angle_raw = car_params(long=True)
  angle = messaging.log_from_bytes(angle_raw, car.CarParams)
  assert running_lateral_delay(FakeParams(angle_raw, {LATERAL_DELAY_KEY: 45}), angle) is None
  assert running_lateral_delay(FakeParams(SORENTO_RAW, {LATERAL_DELAY_KEY: 45}, broken=True), cp) is None
  for odd in (47, 70, -5, 4.5, "45", True):
    assert running_lateral_delay(FakeParams(SORENTO_RAW, {LATERAL_DELAY_KEY: odd}), cp) is None, odd

  class Unknown:  # a CarParams whose steering type cannot be read: the condition unknown
    def __getattr__(self, name):
      raise AttributeError(name)
  assert running_lateral_delay(FakeParams(SORENTO_RAW, {LATERAL_DELAY_KEY: 45}), Unknown()) is None
  assert running_lateral_delay(FakeParams(SORENTO_RAW, {LATERAL_DELAY_KEY: 45}), None) is None


def test_sent_is_the_same_object_for_automatic():
  msg = lagd.LateralLagEstimator(_sorento(), 0.05).get_msg(True)
  dat = msg.to_bytes()
  assert LateralDelaySetting(None).sent(msg, dat) is dat


def test_sent_writes_a_copy_once_without_a_warning():
  import warnings
  msg = lagd.LateralLagEstimator(_sorento(), 0.05).get_msg(True)
  dat = msg.to_bytes()
  with warnings.catch_warnings():
    warnings.simplefilter("error")  # pycapnp warns when a builder is written twice
    sent = LateralDelaySetting(0.45).sent(msg, dat)
  assert msg.lateralDelay.lateralDelay == pytest.approx(0.3, abs=1e-6)  # the learned message itself is untouched
  assert len(sent) == len(dat)
  changed = [i for i, (a, b) in enumerate(zip(dat, sent, strict=True)) if a != b]
  assert changed and changed[-1] - changed[0] < 4  # only the 4 bytes of the float lateralDelay
  assert _delay(sent)[0] == pytest.approx(0.45, abs=1e-7)


@pytest.mark.parametrize("values,cp_kind", [({}, "torque"), ({LATERAL_DELAY_KEY: 0}, "torque"), ({LATERAL_DELAY_KEY: 45}, "angle"),
                                            ({LATERAL_DELAY_KEY: 45}, "broken"), ({LATERAL_DELAY_KEY: 47}, "torque")])
def test_lagd_sends_the_learned_bytes_without_a_fixed_value(monkeypatch, values, cp_kind):
  raw = car_params(long=True) if cp_kind == "angle" else SORENTO_RAW
  params = FakeParams(raw, values, broken=cp_kind == "broken")
  sent, live = _run_lagd(monkeypatch, params)
  assert len(sent) == len(range(0, FRAMES, 5)) and len(live) == 2  # frames 0 and 1200
  learned = _delay(sent[0])[0]
  assert all(_delay(dat)[0] == learned for dat in sent)
  assert live[-1] == sent[-1]  # the same bytes: the message sent at frame 1200 is the one cached


@pytest.mark.parametrize("value", (25, 45, 60))
def test_lagd_sends_the_fixed_value_and_caches_the_learned_message(monkeypatch, value):
  cp = _sorento()
  sent, live = _run_lagd(monkeypatch, FakeParams(SORENTO_RAW, {LATERAL_DELAY_KEY: value}))
  fixed = float(np.float32(value / 100))
  learned = cp.steerActuatorDelay + 0.2  # lagd's start value (nothing learned in this run)
  assert all(_delay(dat)[0] == pytest.approx(fixed, abs=1e-7) for dat in sent)
  delay, fields = _delay(live[-1])
  assert delay == pytest.approx(learned, abs=1e-6)
  # the sent message at frame 1200 is the cached one with the lateralDelay only changed
  _, sent_fields = _delay(sent[-1])
  assert {k: v for k, v in sent_fields.items() if k != "lateralDelay"} == {k: v for k, v in fields.items() if k != "lateralDelay"}
  with log.Event.from_bytes(sent[-1]) as a, log.Event.from_bytes(live[-1]) as b:
    assert a.logMonoTime == b.logMonoTime and a.valid == b.valid
  # the next start restores the learned value, never the fixed one
  restored = lagd.retrieve_initial_lag(FakeParams(SORENTO_RAW, live_delay=live[-1]), cp)
  assert restored is not None and restored[0] == pytest.approx(learned, abs=1e-6)
  sent2, _ = _run_lagd(monkeypatch, FakeParams(SORENTO_RAW, {}, live_delay=live[-1]))
  assert _delay(sent2[0])[0] == pytest.approx(learned, abs=1e-6)
