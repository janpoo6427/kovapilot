"""KOVA kova_longsm4_1231 (janpoo 2026-12-31 23:05:20 message 1588196366163902517 -> the parent's decision 1588196963432529921 '정한 것' 3, 4,
7 - stage 4, the switch off by default): the setting cruise.car_stop_form, its cars, card's CarParams.kovaFlags bit, stop_go's 0 below the
form's entry speed (a, b and a plan below stopAccel as before) and controlsd's CarControl.kovaPlanJerk (with the bit only).
KOVA: 정차 칸 꼴 스위치 — 정의(기본 끔·다음 시동부터)·대상 차·card 비트·stop_go 시속 2.5 km 밑 0(구름·오르막·센 계획 그대로)·controlsd 계획 jerk(비트만)."""
import math
from types import SimpleNamespace

import pytest

from opendbc.car.hyundai.canfd_stop_form import ENTRY_SPEED
from opendbc.car.hyundai.values import HyundaiFlags, HyundaiKovaFlags
from opendbc.car.structs import car
from openpilot.kovapilot.addon.controlsd import ControlsAddon
from openpilot.kovapilot.config.kova_params import bundled_setting
from openpilot.kovapilot.longitudinal import car_stop_form as csf
from openpilot.kovapilot.longitudinal.stop_go import StopHold, apply_stop_go

LS = car.CarControl.Actuators.LongControlState
BIT = int(HyundaiKovaFlags.CANFD_STOP_FORM)


def cp(brand="hyundai", canfd=True, long=True, radar=True, bit=False):
  return SimpleNamespace(brand=brand, flags=int(HyundaiFlags.CANFD) if canfd else 0, openpilotLongitudinalControl=long,
                         radarUnavailable=not radar, kovaFlags=BIT if bit else 0, carFingerprint="HYUNDAI_IONIQ_9", stopAccel=-2.0)


def test_the_setting():
  # KOVA kova_longdef1_0101 (janpoo 01/01 11:51:21 message 1588389137247903807): no setting any more - the old key is out of the
  # catalog. KOVA: 설정 없음(옛 기대: 정의 기본 0·크루즈 177·다음 시동부터·읽는 곳·조건)
  with pytest.raises(KeyError):
    bundled_setting("cruise.car_stop_form")
  assert not hasattr(csf, "CAR_STOP_FORM_KEY")


def test_its_cars():
  assert csf.car_stop_form_car(cp())
  assert not csf.car_stop_form_car(cp(canfd=False))  # Hyundai / Kia CAN (the Sorento)
  assert not csf.car_stop_form_car(cp(long=False))
  assert not csf.car_stop_form_car(cp(radar=False))
  assert not csf.car_stop_form_car(cp(brand="tesla"))
  assert not csf.car_stop_form_car(None)


@pytest.mark.parametrize("on,car_ok,expect", [(True, True, True), (False, True, False), (True, False, False), (False, False, False)])
def test_card_sets_or_clears_the_bit(on, car_ok, expect):
  # KOVA kova_longdef1_0101: no setting - `on` and `expect` are the old switch and its old answer (the ids kept); now a car it is for always
  # gets the bit (what the switch on gave), another Hyundai has it cleared. KOVA: 설정 없음 — 대상 차면 늘 비트(옛 기대: 스위치 켬 ∧ 대상 차)
  assert expect == (on and car_ok)
  CP = cp(canfd=car_ok, bit=not car_ok)  # a bit left from before is cleared too
  CP.kovaFlags |= 4
  assert csf.apply_car_stop_form(CP) is car_ok
  assert bool(CP.kovaFlags & BIT) is car_ok
  assert CP.kovaFlags & 4  # the other bits kept
  assert csf.car_stop_form_on(CP) is car_ok


def test_other_brands_untouched():
  # KOVA kova_longdef1_0101: no setting to read (the old line patched it on). KOVA: 설정 읽기 0
  CP = cp(brand="tesla")
  CP.kovaFlags = 123
  assert csf.apply_car_stop_form(CP) is False
  assert CP.kovaFlags == 123
  assert csf.car_stop_form_on(cp(brand="tesla", bit=True)) is False


def test_reads_that_fail_are_off():
  # KOVA kova_longdef1_0101: no setting read - a CarParams that cannot be read gets no bit. KOVA: 못 읽으면 비트 없음(옛 기대: 못 읽은 설정 = 끔)
  assert csf.apply_car_stop_form(None) is False and csf.car_stop_form_car(object()) is False
  assert not hasattr(csf, "read_car_stop_form") and not hasattr(csf, "read_car_stop_form_saved")
  assert csf.car_stop_form_on(None) is False


def test_plan_jerk_now():
  assert csf.plan_jerk_now(SimpleNamespace(jerks=[1.5, 0.2])) == 1.5
  assert csf.plan_jerk_now(SimpleNamespace(jerks=[])) == 0.0
  assert csf.plan_jerk_now(SimpleNamespace(jerks=[math.nan])) == 0.0
  assert csf.plan_jerk_now(None) == 0.0


def run(hold, frames):
  """frames: (stopping, standstill, rolling_back, v_ego, a_target, output, pitch)"""
  return [hold.update(st, ss, rb, v, a, out, -2.0, p) for st, ss, rb, v, a, out, p in frames]


def approach(v0=2.0, accel=-0.8, n=320):
  """'stopping' from v0 to standing (accel m/s^2 a frame of 10 ms), then standing"""
  frames, v = [], v0
  for _ in range(n):
    v = max(0.0, v + accel * 0.01)
    frames.append((True, v == 0.0, False, v, -0.6, -0.9, 0.0))
  return frames


def test_without_the_bit_as_before():
  frames = approach() + [(True, False, False, 0.05, -0.6, -1.0, 0.0)] * 5 + [(False, False, False, 1.0, 0.3, 0.3, 0.0)] * 3 + approach()
  assert run(StopHold(True), frames) == run(StopHold(True, car_form=False), frames)
  assert run(StopHold(False, car_form=True), frames) == [f[5] for f in frames]  # not available: the output as it is


def test_zero_below_the_entry_speed():
  frames = approach()
  old, new = run(StopHold(True), frames), run(StopHold(True, car_form=True), frames)
  assert any(f[3] < ENTRY_SPEED and o < 0.0 for f, o in zip(frames, old, strict=True))  # before: min(plan, 0) there
  for f, o, n in zip(frames, old, new, strict=True):
    if f[3] < ENTRY_SPEED:
      assert n == 0.0
    else:
      assert n == o == -0.6


def test_strong_plan_rolling_and_uphill_as_before():
  frames = [(True, False, False, 0.5, -3.0, -1.0, 0.0)] * 10  # a plan below stopAccel (E1)
  assert run(StopHold(True, car_form=True), frames) == [-3.0] * 10
  frames = [(True, False, False, 0.5, -0.6, -0.7, 2.0)] * 10  # an uphill before the 0: the stock ramp (output)
  assert run(StopHold(True, car_form=True), frames) == [-0.7] * 10
  frames = [(True, True, False, 0.0, -0.6, -0.9, 0.0)] * 30 + [(True, False, False, 0.2, -0.6, -0.9, 0.0)] * 3  # rolls while held at 0
  new = run(StopHold(True, car_form=True), frames)
  assert new[25] == 0.0
  assert new[-3:] == [-2.0] * 3


def test_apply_stop_go_reads_the_bit():
  CS = SimpleNamespace(standstill=False, vEgo=0.4, kovaRollingBackward=False)
  for bit, expect in ((False, -0.6), (True, 0.0)):
    loc = SimpleNamespace(CP=cp(bit=bit), long_control_state=LS.stopping, kova_pitch_deg=0.0)
    assert apply_stop_go(loc, CS, -0.6, -0.9) == expect
  loc = SimpleNamespace(CP=cp(canfd=False, bit=True), long_control_state=LS.stopping, kova_pitch_deg=0.0)  # Hyundai CAN: no form
  assert apply_stop_go(loc, CS, -0.6, -0.9) == -0.6


def _cc_flags(bit, jerks):
  c = ControlsAddon()
  if bit is not None:
    c.kova_car_stop_form = bit
  c.sm = {"kovaSelfdriveState": SimpleNamespace(alwaysOnLateralEngaged=False),
          "kovaLongitudinalPlan": SimpleNamespace(kovaStoppedLeadBrake=False)}
  CC = car.CarControl.new_message()
  CC.longActive = True
  c._kova_cc_flags(CC, SimpleNamespace(jerks=jerks))
  return CC


def test_controlsd_plan_jerk_with_the_bit_only():
  assert _cc_flags(True, [1.25, 0.0]).kovaPlanJerk == pytest.approx(1.25)
  assert _cc_flags(False, [1.25, 0.0]).kovaPlanJerk == 0.0
  assert _cc_flags(None, [1.25, 0.0]).kovaPlanJerk == 0.0  # built without _kova_init: the class default (off)
  assert _cc_flags(True, []).kovaPlanJerk == 0.0
