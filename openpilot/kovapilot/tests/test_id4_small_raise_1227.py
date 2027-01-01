"""KOVA kova_id4smallraise_1227 (geniu 2026-12-27 'small 모델일 때 빈길 가속 켜줘'): a VW MEB climbs to the set speed on an open road while the
small driving model drives (longitudinal/free_accel.py); with the big model and on every other car as before."""
from itertools import pairwise

import pytest

from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.kovapilot.addon import plannerd as kova_plannerd
from openpilot.kovapilot.longitudinal import stock_plan
from openpilot.kovapilot.longitudinal.free_accel import CURVE_LAT_MPS2, RAISE_ACCEL, WAIT_S, SmallModelDrives, curve_ahead
from openpilot.kovapilot.tests.test_camera_runtime import planner_inputs
from openpilot.kovapilot.tests.test_free_road_raise import set_model
from openpilot.kovapilot.tests.test_id4_official_plan_1222 import FRAME_NS, ID4, IONIQ, car_params
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner

P = log.LongitudinalPersonality
LEAD = {"present": True, "radar": True, "dRel": 110.0, "vRel": 0.0, "vLead": 25.0, "vLeadK": 25.0, "aLeadK": 0.0, "aLeadTau": 1.5, "modelProb": 0.9}


def drive(fingerprint=ID4, *, small=True, seconds=60.0, v0=80 / 3.6, set_kph=100.0, personality=P.standard, model_accel=0.0,
          behind=5 / 3.6, change=None, **update):
  """The car follows the plan; the model sees its speed `behind` m/s too low and only holds it, as the small model on 12-27."""
  planner = LongitudinalPlanner(car_params(fingerprint), init_v=v0)
  v, rows = v0, []
  for i in range(int(seconds / 0.05)):
    sm = planner_inputs(vEgo=v, vCruise=set_kph)
    sm["selfdriveState"].personality = personality
    set_model(sm, v - behind, model_accel)
    now_small = small(i * 0.05) if callable(small) else small
    if change is not None:
      change(i * 0.05, sm)
    planner.update(sm, now_ns=i * FRAME_NS, small_model=now_small, **update)
    a = float(planner.output_a_target)
    v = max(v + a * 0.05, 0.0)
    rows.append((i * 0.05, v * 3.6, a))
  return rows


def test_small_model_climbs_to_the_set_speed():
  rows = drive()
  assert max(abs(a) for t, _, a in rows if t < WAIT_S) < 0.05
  assert max(a for _, _, a in rows) == pytest.approx(RAISE_ACCEL[P.standard], abs=0.02)
  assert next(t for t, v, _ in rows if v > 98.0) < 20.0
  assert max(v for _, v, _ in rows) < 100.5 and rows[-1][1] > 99.0
  assert max(abs(b[2] - a[2]) / 0.05 for a, b in pairwise(rows)) < 0.9  # m/s^3


def test_big_model_and_other_cars_as_before():
  assert max(v for _, v, _ in drive(small=False)) < 81.0  # comma 1.0: the model's own speed
  assert drive(IONIQ, small=True, seconds=10.0) == drive(IONIQ, small=False, seconds=10.0)


def test_switch_off(monkeypatch):
  monkeypatch.setattr(stock_plan, "MEB_SMALL_FREE_RAISE", False)
  assert max(v for _, v, _ in drive()) < 81.0


def test_only_meb():
  assert stock_plan.small_free_raise(car_params(ID4))
  for fingerprint in (IONIQ, "VOLKSWAGEN_GOLF_MK7", "TOYOTA_RAV4_TSS2"):
    assert not stock_plan.small_free_raise(car_params(fingerprint))


def test_handing_over_to_the_big_model_ends_it():
  rows = drive(small=lambda t: t < 8.0, v0=70 / 3.6, seconds=12.0)
  assert max(a for t, _, a in rows if 5.0 < t < 8.0) > 0.5 and max(abs(a) for t, _, a in rows if t > 8.1) < 0.05


@pytest.mark.parametrize("name", ["lead", "brake", "stop", "slowing"])
def test_the_hold_reasons_stay(name):
  def change(t, sm):
    if t < 8.0:
      return
    v = sm["carState"].vEgo
    if name == "lead":
      sm["radarState"].leadOne = LEAD
    else:
      set_model(sm, v, -0.6 if name == "brake" else 0.0, stop=name == "stop", drop_mps=3.0 if name == "slowing" else 0.0)
  rows = drive(v0=70 / 3.6, seconds=11.0, change=change)
  assert max(a for t, _, a in rows if 5.0 < t < 8.0) > 0.5
  assert max(a for t, _, a in rows if t > 8.1) < 0.05


def bend(sm, v, radius_m, *, from_s=0.0, sign=1.0):
  """The model holds its speed on a curve of radius_m that starts from_s ahead."""
  model = sm["modelV2"]
  model.orientationRate = {"x": [], "y": [], "z": [sign * v / radius_m if t >= from_s else 0.0 for t in model.position.t], "t": []}


@pytest.mark.parametrize("sign", [1.0, -1.0])
def test_no_raise_in_a_ramp(sign):
  # 000001dd 11:39:53: 49 km/h on 90 m at a set speed of 100, the model asks for 0
  rows = drive(v0=49 / 3.6, seconds=20.0, change=lambda t, sm: bend(sm, sm["modelV2"].velocity.x[0], 90.0, sign=sign))
  assert max(abs(a) for _, _, a in rows) < 0.05


def test_a_curve_ahead_ends_it():
  rows = drive(v0=60 / 3.6, seconds=12.0, change=lambda t, sm: bend(sm, sm["modelV2"].velocity.x[0], 90.0, from_s=6.0) if t > 6.0 else None)
  assert max(a for t, _, a in rows if 5.0 < t < 6.0) > 0.5 and max(a for t, _, a in rows if t > 6.1) < 0.05


def test_a_wide_curve_is_taken_up_to_its_speed():
  rows = drive(v0=60 / 3.6, seconds=60.0, change=lambda t, sm: bend(sm, sm["modelV2"].velocity.x[0], 480.0))  # a motorway bend
  assert 80.0 < rows[-1][1] < 98.0 and max((v / 3.6) ** 2 / 480.0 for _, v, _ in rows) <= CURVE_LAT_MPS2
  assert drive(change=lambda t, sm: bend(sm, sm["modelV2"].velocity.x[0], 1500.0))[-1][1] > 99.0


def test_no_path_is_no_open_road():
  assert curve_ahead(log.ModelDataV2.new_message(), 20.0, 27.0) and curve_ahead(None, 20.0, 27.0)


def approach(gap_m, v_lead_kph, v0_kph, set_kph, *, small):
  """A slower car seen gap_m ahead while the raise runs: the smallest gap and the strongest braking."""
  x_lead = [None]
  gaps, state = [], {"x": 0.0, "v": v0_kph / 3.6}

  def change(t, sm):
    state["x"] += sm["carState"].vEgo * 0.05
    if t < 6.0:
      return
    x_lead[0] = state["x"] + gap_m if x_lead[0] is None else x_lead[0] + v_lead_kph / 3.6 * 0.05
    d, vl = x_lead[0] - state["x"], v_lead_kph / 3.6
    gaps.append(d)
    if d < 100.0:
      sm["radarState"].leadOne = LEAD | {"dRel": max(d, 0.1), "vRel": vl - sm["carState"].vEgo, "vLead": vl, "vLeadK": vl}
  rows = drive(small=small, v0=v0_kph / 3.6, set_kph=set_kph, seconds=36.0, change=change)
  return min(gaps), min(a for _, _, a in rows)


@pytest.mark.parametrize("gap_m, v_lead, v0, set_speed", [(100.0, 80.0, 90.0, 100.0), (100.0, 50.0, 70.0, 100.0), (100.0, 0.0, 44.0, 60.0)])
def test_a_slower_car_ahead(gap_m, v_lead, v0, set_speed):
  gap, braking = approach(gap_m, v_lead, v0, set_speed, small=True)
  assert gap > 3.0 and braking > -3.0


def test_a_speed_cap_stays_the_limit():
  rows = drive(camera_speed_cap=20.0, camera_eligible=True, v0=60 / 3.6)
  assert max(v for _, v, _ in rows) < 73.0


def test_reads_the_running_model_ten_times_a_second():
  values, reads = [None], []
  s = SmallModelDrives(lambda: reads.append(1) or values[0])
  assert s.update(0) and s.update(FRAME_NS) and len(reads) == 1  # no eGPU, or the big model still loading
  values[0] = True
  assert s.update(99_000_000) and not s.update(100_000_000)
  values[0] = False  # fell back to the small model
  assert not s.update(150_000_000) and s.update(200_000_000) and len(reads) == 3


def test_plannerd_gives_the_running_model(monkeypatch):
  params = Params()
  monkeypatch.setattr(kova_plannerd, "param_stamp", lambda *a: None)
  monkeypatch.setattr(kova_plannerd, "read_profiles", lambda p: {})
  sm = planner_inputs(vEgo=20.0, vCruise=100.0)

  class SM(dict):
    logMonoTime = {"modelV2": 0}
  for fingerprint, active, small in ((ID4, True, False), (ID4, False, True), (ID4, None, True), (IONIQ, False, False)):
    if active is None:
      params.remove("ChestnutActive")
    else:
      params.put_bool("ChestnutActive", active, block=True)
    CP = car_params(fingerprint)
    CP.radarUnavailable = True
    assert next(kova_plannerd.plannerd_addon(CP, params, SM(sm)))["small_model"] is small
  params.remove("ChestnutActive")
