"""KOVA kova_latdelay_1219 ⓒ (janpoo 12/19 09:14:24 '3.A', 09:19 받음 글 1583639926506004717): steering.torque_limit on the kovapilot side.

- the setting and its condition steerTorqueLimitRaisable (the CAN cars of the 255 list whose panda limit is 384; unknown without CarParams);
- card sets one kovaFlags bit for 288/320/352/384 on such a car and none for 255, any other car or a reading that fails (other bits kept);
- (마) the torque controller limit is C / 255 with the bit (its PID limits and the saturation at the new limit), 1.0 and the stock
  output without it (opendbc's car side is in opendbc/car/hyundai/tests/test_kova_steer_limit_1219.py).
KOVA kova_latdelay_1219: 조향 힘 한도 — 설정·조건, card 비트(255 목록 CAN 차만), 토크 제어기 한계 C/255·새 한도에서만 포화, 비트 없으면 그대로.
"""
import random

import pytest

import openpilot.cereal.messaging as messaging
from opendbc.car.hyundai.interface import CarInterface as HyundaiInterface
from opendbc.car.hyundai.kova_steer_limit import ALL_BITS, LIMIT_BITS, RAISED_LIMITS
from opendbc.car.hyundai.values import CAR, HyundaiKovaFlags
from opendbc.car.structs import car
from opendbc.car.toyota.interface import CarInterface as ToyotaInterface
from opendbc.car.vehicle_model import VehicleModel
from openpilot.cereal import log
from openpilot.common.realtime import DT_CTRL
from openpilot.kovapilot.config import kova_params_cache, setting_conditions as sc
from openpilot.kovapilot.config.kova_params import bundled_setting
from openpilot.kovapilot.tests.test_gateway_apply_states import car_params
from openpilot.kovapilot.tests.test_lateral_delay_1219 import FakeParams
from openpilot.kovapilot.vehicle import steer_torque_limit
from openpilot.kovapilot.vehicle.steer_torque_limit import (STEER_TORQUE_LIMIT_KEY, apply_steer_torque_limit, read_steer_torque_limit,
                                                            running_steer_torque_limit, torque_steer_max)
from openpilot.selfdrive.controls.lib import latcontrol_torque
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque

LIST_255 = ("GENESIS_G80", "HYUNDAI_ELANTRA", "HYUNDAI_ELANTRA_GT_I30", "HYUNDAI_IONIQ", "HYUNDAI_IONIQ_EV_LTD", "HYUNDAI_SANTA_FE_PHEV_2022",
            "HYUNDAI_SONATA_LF", "KIA_FORTE", "KIA_NIRO_PHEV", "KIA_OPTIMA_H", "KIA_OPTIMA_H_G4_FL", "KIA_SORENTO")
RAISABLE = tuple(name for name in LIST_255 if name != "KIA_OPTIMA_H")  # KIA_OPTIMA_H: dashcam only in opendbc


def _hyundai(name):
  return HyundaiInterface.get_non_essential_params(name)


def _reader(cp):
  return messaging.log_from_bytes(cp.to_bytes(), car.CarParams)


@pytest.fixture(autouse=True)
def _fresh_cache(monkeypatch):
  monkeypatch.setattr(kova_params_cache, "_shared", None)


def test_the_setting_and_its_condition():
  setting = bundled_setting(STEER_TORQUE_LIMIT_KEY)
  assert setting["options"] == [255, *RAISED_LIMITS] and setting["offValue"] == setting["defaultValue"] == 255
  assert setting["applyTiming"] == "reboot" and [d["condition"] for d in setting["dependencies"]] == ["steerTorqueLimitRaisable"]
  for name in RAISABLE:
    assert sc.facts(_hyundai(name), None)["steerTorqueLimitRaisable"] == sc.MET, name
  others = {"HYUNDAI_SONATA (384)": _hyundai("HYUNDAI_SONATA"), "KIA_EV6 (CAN FD)": _hyundai("KIA_EV6"),
            "KIA_OPTIMA_H (dashcam)": _hyundai("KIA_OPTIMA_H"),
            "canfd angle": _reader_bytes(car_params(long=True)), "toyota": ToyotaInterface.get_non_essential_params("TOYOTA_COROLLA_TSS2")}
  for name, cp in others.items():
    assert sc.facts(cp, None)["steerTorqueLimitRaisable"] == sc.UNSUPPORTED, name
  assert sc.condition_states(None, release_branch=False, longitudinal_saved=False,
                             disengage_on_accelerator=False)["steerTorqueLimitRaisable"] == sc.UNKNOWN


def _reader_bytes(raw):
  return messaging.log_from_bytes(raw, car.CarParams)


@pytest.mark.parametrize("name", RAISABLE)
def test_card_sets_one_bit_on_the_255_list(name):
  for value in (255, *RAISED_LIMITS):
    cp = _hyundai(name)
    cp.kovaFlags = int(HyundaiKovaFlags.SPAS_BLINKER)  # another KOVA bit stays
    got = apply_steer_torque_limit(cp, FakeParams(cp.to_bytes(), {STEER_TORQUE_LIMIT_KEY: value}))
    bits = int(cp.kovaFlags) & ALL_BITS
    assert got == (None if value == 255 else value) and bits == (0 if value == 255 else int(LIMIT_BITS[value])), (name, value)
    assert int(cp.kovaFlags) & ~ALL_BITS == int(HyundaiKovaFlags.SPAS_BLINKER)
  cp = _hyundai(name)
  cp.kovaFlags = ALL_BITS  # left over: cleared when the store cannot be read
  assert apply_steer_torque_limit(cp, FakeParams(cp.to_bytes(), {STEER_TORQUE_LIMIT_KEY: 384}, broken=True)) is None
  assert int(cp.kovaFlags) & ALL_BITS == 0


def test_card_sets_no_bit_elsewhere():
  for cp in (_hyundai("HYUNDAI_SONATA"), _hyundai("KIA_EV6"), _hyundai("HYUNDAI_IONIQ_9"), _hyundai("KIA_OPTIMA_H")):
    assert apply_steer_torque_limit(cp, FakeParams(cp.to_bytes(), {STEER_TORQUE_LIMIT_KEY: 384})) is None
    assert int(cp.kovaFlags) & ALL_BITS == 0
  toyota = ToyotaInterface.get_non_essential_params("TOYOTA_COROLLA_TSS2")
  toyota.kovaFlags = ALL_BITS  # another brand's bits are never touched
  assert apply_steer_torque_limit(toyota, FakeParams(toyota.to_bytes(), {STEER_TORQUE_LIMIT_KEY: 384})) is None
  assert int(toyota.kovaFlags) == ALL_BITS


def test_readers_and_odd_values():
  cp = _hyundai("KIA_SORENTO")
  for odd in (300, 256, 0, 384.0, "384", True):
    assert running_steer_torque_limit(FakeParams(cp.to_bytes(), {STEER_TORQUE_LIMIT_KEY: odd}), cp) == 255, odd
  assert read_steer_torque_limit(type("S", (), {"values": lambda self: {STEER_TORQUE_LIMIT_KEY: 352}})()) == 352
  assert read_steer_torque_limit(type("S", (), {"values": lambda self: {}})()) == 255


# ---- (마) the torque controller -----------------------------------------------------------------------------------------
def _controller(cp):
  CI = HyundaiInterface(cp)
  reader = _reader(cp)
  return LatControlTorque(reader, CI, DT_CTRL), VehicleModel(reader)


def _run(lac, VM, curvatures):
  CS = car.CarState.new_message(vEgo=20.0, steeringAngleDeg=0.0, steeringPressed=False)
  params = log.VehicleParameters.new_message()
  out = []
  for curvature in curvatures:
    torque, _, pid_log = lac.update(True, CS, VM, params, False, curvature, False, 0.3)
    out.append((torque, bool(pid_log.saturated), pid_log.output))
  return out


@pytest.mark.parametrize("limit", RAISED_LIMITS)
def test_torque_controller_limit_is_the_new_limit_on_the_255_scale(limit):
  cp = _hyundai("KIA_SORENTO")
  from opendbc.car.hyundai.kova_steer_limit import set_limit_bits
  set_limit_bits(cp, limit)
  lac, VM = _controller(cp)
  assert lac.steer_max == pytest.approx(limit / 255) == torque_steer_max(_reader(cp))
  assert lac.pid.pos_limit == pytest.approx(lac.lateral_accel_from_torque(limit / 255, lac.torque_params))
  assert lac.pid.neg_limit == pytest.approx(lac.lateral_accel_from_torque(-limit / 255, lac.torque_params))
  out = _run(lac, VM, [0.02 * min(1.0, i / 200) for i in range(400)])  # a curve that grows: the output passes 1.0 on its way up
  top = max(abs(torque) for torque, _, _ in out)
  assert top == pytest.approx(limit / 255, abs=1e-3) and top <= limit / 255 + 1e-6
  first_top = next(i for i, (torque, _, _) in enumerate(out) if abs(torque) >= limit / 255 - 1e-3)
  assert not any(saturated for _, saturated, _ in out[:first_top])  # never saturated below the new limit (e.g. at 1.0)
  between = [saturated for torque, saturated, _ in out if 1.0 + 1e-3 < abs(torque) < limit / 255 - 1e-3]
  assert between and not any(between)
  assert out[-1][1]  # saturated at the new limit


def test_torque_controller_without_the_bit_is_stock(monkeypatch):
  for cp in (_hyundai("KIA_SORENTO"), _hyundai("HYUNDAI_SONATA")):
    lac, VM = _controller(cp)
    assert lac.steer_max == 1.0
    rnd = random.Random(1219)
    curvatures = [rnd.uniform(-0.02, 0.02) for _ in range(400)]
    got = _run(lac, VM, curvatures)
    with monkeypatch.context() as m:
      m.setattr(latcontrol_torque, "torque_steer_max", lambda CP, default=1.0: default)
      lac2, VM2 = _controller(cp)
      expected = _run(lac2, VM2, curvatures)
    assert got == expected
    assert max(abs(torque) for torque, _, _ in got) <= 1.0 + 1e-9
  # a car that cannot take it with the bits forced: 1.0
  forced = _hyundai("HYUNDAI_SONATA")
  forced.kovaFlags = ALL_BITS
  assert _controller(forced)[0].steer_max == 1.0 and steer_torque_limit.torque_steer_max(_reader(forced)) == 1.0
  sorento = _hyundai("KIA_SORENTO")
  assert int(sorento.kovaFlags) & ALL_BITS == 0 and _controller(sorento)[0].steer_max == 1.0
  assert all(str(name) in {str(p) for p in CAR} for name in LIST_255)
