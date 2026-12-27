"""KOVA kova_velfbc_1219 (janpoo 12/19 00:09:02 '추천대로 해줘' = C): carrotpilot's speed feedback in the stock longcontrol, the braking side
only, every car with Toyota (kovapilot/longitudinal/velocity_feedback.py).
KOVA: carrot 식 계획 속도 - 실제 속도 보탬(감속 쪽만) 시험 — 끔이면 e0da795ef 와 바이트까지 같음 · 양쪽(A안)이면 velfb_1218 A 와 같음 ·
KOVA: 차가 느리면 0·빠르면 KP x 차이 · pid 상태만 · 자름 · 낡은 계획 0 · ki 차 · 토요타 포함 전 차종 같은 KP."""
import math

import numpy as np
import pytest

from opendbc.car.car_helpers import interfaces
from opendbc.car.structs import car
from openpilot.common.pid import PIDController
from openpilot.common.realtime import DT_CTRL
from openpilot.kovapilot.addon.controlsd import ControlsAddon
from openpilot.kovapilot.longitudinal import velocity_feedback as vf
from openpilot.selfdrive.controls.lib.longcontrol import LongControl, LongCtrlState, long_control_state_trans

# one platform per kind: Hyundai CAN-FD, Hyundai CAN, Kia CAN-FD, Kia CAN, Genesis, Toyota, Honda Nidec/Bosch, GM, Ford CAN/CAN-FD,
# Tesla, VW, Subaru, Nissan
PLATFORMS = ["HYUNDAI_IONIQ_9", "HYUNDAI_SONATA", "KIA_EV6", "KIA_K5_2021", "GENESIS_GV70_1ST_GEN", "TOYOTA_RAV4_TSS2", "HONDA_CIVIC",
             "HONDA_CIVIC_BOSCH", "CHEVROLET_BOLT_EUV", "CHEVROLET_VOLT", "FORD_ESCAPE_MK4", "FORD_F_150_MK14", "TESLA_MODEL_3",
             "VOLKSWAGEN_GOLF_MK7", "SUBARU_OUTBACK", "NISSAN_LEAF"]
KI_PLATFORMS = ["HONDA_CIVIC", "CHEVROLET_BOLT_EUV", "FORD_ESCAPE_MK4"]


def car_params(name):
  return interfaces[name].get_non_essential_params(name)


def car_state(v_ego, a_ego=0.0, brake=False, standstill=False):
  CS = car.CarState(vEgo=float(v_ego), aEgo=float(a_ego), brakePressed=bool(brake))
  CS.cruiseState.standstill = bool(standstill)
  return CS


def same(a, b):
  """The same value, type and bytes (the sign of a zero too)."""
  return type(a) is type(b) and np.asarray(a).tobytes() == np.asarray(b).tobytes()


class OldLongControl:
  """LongControl.update of e0da795ef (before kova_velfbc_1219), word for word."""

  def __init__(self, CP):
    self.CP = CP
    self.long_control_state = LongCtrlState.off
    self.pid = PIDController(0.0, (CP.longitudinalTuning.kiBP, CP.longitudinalTuning.kiV), rate=1 / DT_CTRL)
    self.last_output_accel = 0.0

  def reset(self):
    self.pid.reset()

  def pid_output(self, CS, a_target):
    error = a_target - CS.aEgo
    return self.pid.update(error, speed=CS.vEgo,
                           feedforward=a_target)

  def update(self, active, CS, a_target, should_stop, accel_limits):
    self.pid.neg_limit = accel_limits[0]
    self.pid.pos_limit = accel_limits[1]

    self.long_control_state = long_control_state_trans(active, self.long_control_state, should_stop,
                                                       CS.brakePressed, CS.cruiseState.standstill)
    if self.long_control_state == LongCtrlState.off:
      self.reset()
      output_accel = 0.

    elif self.long_control_state == LongCtrlState.stopping:
      output_accel = self.last_output_accel
      if output_accel > self.CP.stopAccel:
        output_accel = min(output_accel, 0.0)
        output_accel -= 1.0 * DT_CTRL  # m/s^2/s while trying to stop
      self.reset()

    else:  # LongCtrlState.pid
      output_accel = self.pid_output(CS, a_target)

    self.last_output_accel = np.clip(output_accel, accel_limits[0], accel_limits[1])
    return self.last_output_accel


class ALongControl(OldLongControl):
  """kova_velfb_1218 A (both sides, never committed): the old pid output with KP x (plan speed now - vEgo) added to the PID's terms."""
  decel_only = False

  def __init__(self, CP):
    super().__init__(CP)
    self.kova_v_plan_now = None

  def pid_output(self, CS, a_target):
    output_accel = super().pid_output(CS, a_target)
    if self.kova_v_plan_now is None:
      return output_accel
    feedback = 1.0 * (self.kova_v_plan_now - CS.vEgo)
    if self.decel_only:
      feedback = min(feedback, 0.0)
    if not math.isfinite(feedback):
      return output_accel
    self.pid.p = self.pid.p + feedback
    return self.pid.p + self.pid.i + self.pid.d + self.pid.f


class CLongControl(ALongControl):
  """C: A with the feedback cut to the braking side, min(feedback, 0)."""
  decel_only = True


class FakePlan:
  def __init__(self, speeds):
    self.speeds = speeds


class FakeSM:
  def __init__(self, speeds, alive=True, valid=True):
    self.alive = {'longitudinalPlan': alive}
    self.valid = {'longitudinalPlan': valid}
    self.plan = FakePlan(speeds)

  def __getitem__(self, name):
    assert name == 'longitudinalPlan'
    return self.plan


def random_frames(rng, n):
  frames = []
  for _ in range(n):
    v_ego = float(rng.uniform(0.0, 40.0))
    frames.append({
      'active': bool(rng.random() < 0.85), 'CS': car_state(v_ego, rng.uniform(-4.0, 3.0), rng.random() < 0.05, rng.random() < 0.05),
      'a_target': float(rng.uniform(-4.0, 2.5)), 'should_stop': bool(rng.random() < 0.1),
      'limits': (float(rng.uniform(-4.0, -1.0)), float(rng.uniform(0.2, 2.5))),
      'v_plan': float(v_ego + rng.uniform(-3.0, 3.0)),
    })
  return frames


def run_new(LoC, f):
  LoC.kova_v_plan_now = f['v_plan']
  return LoC.update(f['active'], f['CS'], f['a_target'], f['should_stop'], f['limits'])


def run_ref(ref, f):
  if hasattr(ref, 'kova_v_plan_now'):
    ref.kova_v_plan_now = f['v_plan']
  return ref.update(f['active'], f['CS'], f['a_target'], f['should_stop'], f['limits'])


def assert_same_run(new, ref, frames):
  for f in frames:
    a_new, a_ref = run_new(new, f), run_ref(ref, f)
    assert same(a_new, a_ref)
    assert new.long_control_state == ref.long_control_state
    for k in ('p', 'i', 'f'):
      assert same(getattr(new.pid, k), getattr(ref.pid, k))


# ⓐ off: the e0da795ef output, byte for byte, on every platform kind (1000 random frames each, the plan speed set but not used)
@pytest.mark.parametrize("name", PLATFORMS)
def test_disabled_is_old_output(monkeypatch, name):
  monkeypatch.setattr(vf, "VEL_FEEDBACK_ENABLED", False)
  CP = car_params(name)
  assert_same_run(LongControl(CP), OldLongControl(CP), random_frames(np.random.default_rng(1219), 1000))
  assert vf.plan_speed_now(FakeSM([20.0] * 33)) is None


# ⓐ' both sides (DECEL_ONLY False): kova_velfb_1218 A, byte for byte
@pytest.mark.parametrize("name", PLATFORMS)
def test_both_sides_is_velfb_1218_a(monkeypatch, name):
  monkeypatch.setattr(vf, "VEL_FEEDBACK_DECEL_ONLY", False)
  CP = car_params(name)
  assert_same_run(LongControl(CP), ALongControl(CP), random_frames(np.random.default_rng(1218), 1000))


# C on random frames: the old output plus min(KP x (plan speed now - vEgo), 0) in the pid state, byte for byte
@pytest.mark.parametrize("name", PLATFORMS)
def test_braking_side_random(name):
  CP = car_params(name)
  frames = random_frames(np.random.default_rng(19), 1000)
  assert_same_run(LongControl(CP), CLongControl(CP), frames)
  LoC = LongControl(CP)
  for f in frames:
    run_new(LoC, f)
    assert LoC.pid.p <= 0.0  # kp 0: upAccelCmd is the feedback only, never above zero


def test_constants():
  assert vf.VEL_FEEDBACK_ENABLED is True
  assert vf.VEL_FEEDBACK_KP == 1.0
  assert vf.VEL_FEEDBACK_DECEL_ONLY is True


def engaged(cls, CP, v_ego=20.0):
  LoC = cls(CP)
  LoC.kova_v_plan_now = None
  LoC.update(True, car_state(v_ego), 0.0, False, (-3.5, 2.0))
  assert LoC.long_control_state == LongCtrlState.pid
  return LoC


# ⓑ pid state: the car slower than the plan (or on it) -> the old output, upAccelCmd 0; faster -> exactly KP x the difference more braking
@pytest.mark.parametrize("a_target", [-2.0, -0.5, 0.0, 0.8])
def test_braking_side_only(a_target):
  CP = car_params("HYUNDAI_IONIQ_9")
  for dv in (0.6, 3.0, 0.0, -0.6, -1.5):
    LoC, old = engaged(LongControl, CP), engaged(OldLongControl, CP)
    LoC.kova_v_plan_now = 20.0 + dv
    CS = car_state(20.0, a_target)
    out = LoC.update(True, CS, a_target, False, (-3.5, 2.0))
    ref = old.update(True, CS, a_target, False, (-3.5, 2.0))
    if dv >= 0.0:
      assert same(out, ref)
      assert LoC.pid.p == 0.0 and LoC.pid.p == old.pid.p  # controlsState.upAccelCmd
    else:
      fb = vf.VEL_FEEDBACK_KP * ((20.0 + dv) - CS.vEgo)
      assert LoC.pid.p == old.pid.p + fb  # controlsState.upAccelCmd = the feedback
      assert out == np.clip(old.pid.p + fb + old.pid.i + old.pid.d + old.pid.f, -3.5, 2.0)
      assert float(out) == pytest.approx(float(ref) + vf.VEL_FEEDBACK_KP * dv, abs=1e-9)
      assert out < ref


# ⓒ off and stopping: nothing added, the stopping ramp as it is (it starts from the last pid frame's output, as before)
def test_off_and_stopping_add_nothing():
  CP = car_params("HYUNDAI_IONIQ_9")
  LoC = LongControl(CP)
  LoC.kova_v_plan_now = 15.0
  assert LoC.update(False, car_state(20.0), -1.0, False, (-3.5, 2.0)) == 0.0
  assert LoC.long_control_state == LongCtrlState.off and LoC.pid.p == 0.0

  for sign in (1.0, -1.0):
    new, old = engaged(LongControl, CP, 5.0), engaged(OldLongControl, CP, 5.0)
    new.kova_v_plan_now = 5.0
    assert same(new.update(True, car_state(5.0, -0.3), -0.3, False, (-3.5, 2.0)), old.update(True, car_state(5.0, -0.3), -0.3, False, (-3.5, 2.0)))
    for i in range(300):
      CS = car_state(max(0.0, 2.0 - i * 0.01), -0.5)
      new.kova_v_plan_now = CS.vEgo + sign * 4.0  # a big speed error either way: must not reach the stopping output
      a_new = new.update(True, CS, -0.5, True, (-3.5, 2.0))
      a_old = old.update(True, CS, -0.5, True, (-3.5, 2.0))
      assert new.long_control_state == LongCtrlState.stopping
      assert same(a_new, a_old) and new.pid.p == 0.0
    assert a_new < -0.3  # the ramp went down


def test_stopping_starts_from_the_last_pid_output():
  CP = car_params("HYUNDAI_IONIQ_9")
  LoC = engaged(LongControl, CP, 3.0)
  LoC.kova_v_plan_now = 2.5  # the car 0.5 m/s faster than the plan: the last pid frame brakes 0.5 more
  last = LoC.update(True, car_state(3.0, -0.4), -0.4, False, (-3.5, 2.0))
  assert float(last) == pytest.approx(-0.9, abs=1e-9)
  out = LoC.update(True, car_state(2.9, -0.5), -0.5, True, (-3.5, 2.0))
  assert LoC.long_control_state == LongCtrlState.stopping and LoC.pid.p == 0.0
  expect = min(last, 0.0) - 1.0 * DT_CTRL if last > CP.stopAccel else last
  assert out == np.clip(expect, -3.5, 2.0)


# ⓓ never outside accel_limits (speed error +-30)
@pytest.mark.parametrize("name", PLATFORMS)
def test_inside_accel_limits(name):
  CP = car_params(name)
  LoC = LongControl(CP)
  rng = np.random.default_rng(18)
  for f in random_frames(rng, 1000):
    f['v_plan'] = f['CS'].vEgo + float(rng.uniform(-30.0, 30.0))
    a = run_new(LoC, f)
    assert f['limits'][0] <= a <= f['limits'][1]


# ⓔ no speeds, all zero (MPC reset), not alive, not valid, not finite -> None (nothing added), through the controlsd addon
@pytest.mark.parametrize("sm", [FakeSM([]), FakeSM([0.0] * 33), FakeSM([20.0] * 33, alive=False), FakeSM([20.0] * 33, valid=False),
                                FakeSM([math.nan] + [20.0] * 32), FakeSM([math.inf] * 33), FakeSM([-math.inf] * 33)])
def test_plan_not_usable(sm):
  assert vf.plan_speed_now(sm) is None
  CP = car_params("HYUNDAI_IONIQ_9")
  host = type("Host", (ControlsAddon,), {})()
  host.sm, host.LoC = sm, engaged(LongControl, CP)
  old = engaged(OldLongControl, CP)
  host._kova_velocity_plan()
  assert host.LoC.kova_v_plan_now is None
  CS = car_state(25.0, -1.0)  # the car faster than any plan: would brake more if a plan speed got through
  out = host.LoC.update(True, CS, -1.0, False, (-3.5, 2.0))
  assert same(out, old.update(True, CS, -1.0, False, (-3.5, 2.0))) and host.LoC.pid.p == 0.0


def test_plan_speed_now_is_speeds0():
  speeds = [18.5] + [18.0] * 32
  assert vf.plan_speed_now(FakeSM(speeds)) == 18.5
  host = type("Host", (ControlsAddon,), {})()
  host.sm, host.LoC = FakeSM(speeds), LongControl(car_params("KIA_EV6"))
  host._kova_velocity_plan()
  assert host.LoC.kova_v_plan_now == 18.5
  # a moving car on a stopping plan that is not all zero still counts
  assert vf.plan_speed_now(FakeSM([0.0] * 32 + [0.1])) == 0.0


# ⓕ cars with ki: the integral of the acceleration error is the same on and off, the output is the old one plus the feedback (<= 0)
@pytest.mark.parametrize("name", KI_PLATFORMS)
def test_ki_cars_integral_unchanged(monkeypatch, name):
  CP = car_params(name)
  assert max(CP.longitudinalTuning.kiV) > 0.0
  on = LongControl(CP)
  frames = random_frames(np.random.default_rng(7), 1000)
  outs_on, i_on = [], []
  for f in frames:
    f['active'], f['should_stop'] = True, False
    f['CS'].brakePressed, f['CS'].cruiseState.standstill = False, False
    f['limits'] = (-3.5, 2.0)
    f['a_target'] = float(np.clip(f['a_target'], -1.0, 1.0))
    f['v_plan'] = f['CS'].vEgo + float(np.clip(f['v_plan'] - f['CS'].vEgo, -0.5, 0.5))
    outs_on.append(float(run_new(on, f)))
    i_on.append(float(on.pid.i))
  monkeypatch.setattr(vf, "VEL_FEEDBACK_ENABLED", False)
  off = LongControl(CP)
  n_fast = 0
  for k, f in enumerate(frames):
    a_off = float(run_new(off, f))
    assert float(off.pid.i) == i_on[k]
    fb = min(vf.VEL_FEEDBACK_KP * (f['v_plan'] - f['CS'].vEgo), 0.0)
    expect = float(np.clip(off.pid.p + off.pid.i + off.pid.f + fb, -3.5, 2.0))
    assert outs_on[k] == pytest.approx(expect, abs=1e-9)
    assert outs_on[k] <= a_off + 1e-12
    assert a_off == pytest.approx(float(np.clip(off.pid.i + off.pid.f, -3.5, 2.0)), abs=1e-12)
    n_fast += fb < 0.0
  assert 300 < n_fast < 700  # both sides were tried


# ⓖ every platform kind (Hyundai CAN-FD/CAN, Kia, Genesis, Toyota, Honda, GM, Ford, Tesla, VW, Subaru, Nissan): the same KP, the braking side only
@pytest.mark.parametrize("name", PLATFORMS)
def test_same_kp_every_car(name):
  CP = car_params(name)
  for v_plan, expect in ((19.7, vf.VEL_FEEDBACK_KP * (19.7 - 20.0)), (20.4, 0.0)):
    LoC = engaged(LongControl, CP)
    LoC.reset()
    LoC.kova_v_plan_now = v_plan
    LoC.update(True, car_state(20.0, -0.2), -0.2, False, (-3.5, 2.0))
    assert float(LoC.pid.p) == pytest.approx(expect, abs=1e-12)
