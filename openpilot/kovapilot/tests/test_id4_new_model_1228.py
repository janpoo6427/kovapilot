"""KOVA kova_id4newmodel_1228: the other model takes over while a VW MEB stands (models/small_first.py: at a standstill, so at a red light).
Freshly started it plans far ahead for its first second; that must not look like a green light, and a stop stays a stop for 2 s."""
import pytest

from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.addon import plannerd as kova_plannerd
from openpilot.kovapilot.bridges.launch_runtime import NEW_MODEL_NS, LaunchRuntime
from openpilot.kovapilot.longitudinal.free_accel import SmallModelDrives
from openpilot.kovapilot.tests import test_lead_go_1207 as scene
from openpilot.kovapilot.tests.test_camera_runtime import planner_inputs
from openpilot.kovapilot.tests.test_id4_impala_go_1223 import following, with_distance
from openpilot.kovapilot.tests.test_id4_official_plan_1222 import FRAME_NS, ID4, IONIQ, car_params

SWITCH = 3.0  # s
# modelV2.position.x[-1] (m) of the big model's first 1.7 s, every 0.1 s, the car standing in Park (000001e0, 2026-12-28)
FRESH = (140, 143, 121, 112, 117, 53, 49, 35, 29, 21, 15, 12, 9, 7, 5, 4, 3, 3)


def takes_over(*, green=1e9, stop=lambda dt: True):
  """Waiting at a red light, the other model from SWITCH on, the light green at `green`."""
  def model(t, v):
    dt = t - SWITCH
    path = 50.0 if t >= green else FRESH[min(int(dt / 0.1 + 1e-6), len(FRESH) - 1)] if dt >= 0 else 1.0
    go = dt >= 0 and not stop(dt)
    return not go, 0.5 if go else -0.1, path / 5.0  # the scene's speed plan goes end x 5 m in 10 s
  return model


@pytest.fixture
def meb(monkeypatch):
  def drive(*, seen=SWITCH + 0.1, **kwargs):
    def runtime():
      out = LaunchRuntime(lead_go_only=True)
      out.model_switched_ns = None if seen is None else int(scene.T0 + round(seen / DT_MDL) * scene.DT_NS)
      return out
    monkeypatch.setattr(scene, "LaunchRuntime", runtime)
    return scene.drive(lead=None, **kwargs)
  monkeypatch.setattr(scene, "set_model", with_distance(scene.set_model))
  return drive


def test_a_fresh_model_is_not_a_green_light(meb):
  assert following(meb(model=takes_over(), seen=None)) is not None  # what it would do, the switch not known
  rows = meb(model=takes_over())
  assert following(rows) is None and all(r["stop"] for r in rows)


def test_a_green_light_after_the_switch_still_starts_it(meb):
  rows = meb(model=takes_over(green=8.0), seconds=12.0)
  assert following(rows) * DT_MDL == pytest.approx(8.5, abs=0.11)
  assert not rows[-1]["stop"] and rows[-1]["a"] > 0.5


def test_a_stop_stays_a_stop_for_two_seconds(meb):
  blip = takes_over(stop=lambda dt: not 0.2 <= dt < 0.4)
  assert not all(r["stop"] for r in meb(model=blip, seen=None))
  rows = meb(model=blip)
  assert all(r["stop"] and r["a"] <= 0.0 for r in rows if r["t"] > SWITCH)
  rows = meb(model=takes_over(stop=lambda dt: dt < 0.2))  # the new model goes for good
  k = scene.first(rows, lambda r: r["t"] > SWITCH and not r["stop"])
  assert k * DT_MDL == pytest.approx(SWITCH + 0.1 + NEW_MODEL_NS / 1e9, abs=0.11)


def test_when_the_model_changed():
  value, s = [None], SmallModelDrives(lambda: value[0])
  assert s.update(0) and s.switched_ns is None  # the first look is no switch
  for i in range(1, 40):
    s.update(i * FRAME_NS)
  assert s.switched_ns is None
  value[0] = True  # the big model takes over
  seen = next(i for i in range(40, 60) if not s.update(i * FRAME_NS))
  assert seen <= 42 and s.switched_ns == seen * FRAME_NS
  value[0] = False  # and is lost again
  back = next(i for i in range(60, 80) if s.update(i * FRAME_NS))
  assert back <= 62 and s.switched_ns == back * FRAME_NS


def test_plannerd_tells_the_launch(monkeypatch):
  params = Params()
  monkeypatch.setattr(kova_plannerd, "param_stamp", lambda *a: None)
  monkeypatch.setattr(kova_plannerd, "read_profiles", lambda p: {})
  clock = [10_000_000_000]
  monkeypatch.setattr(kova_plannerd.time, "monotonic_ns", lambda: clock[0])
  sm = planner_inputs(vEgo=0.0, vCruise=60.0)

  class SM(dict):
    logMonoTime = {"modelV2": 0}
  for fingerprint in (ID4, IONIQ):
    params.remove("ChestnutActive")
    CP = car_params(fingerprint)
    CP.radarUnavailable = True
    loop = kova_plannerd.plannerd_addon(CP, params, SM(sm))
    assert next(loop)["launch"].model_switched_ns is None
    params.put_bool("ChestnutActive", True, block=True)
    clock[0] += 200_000_000
    next(loop)  # after the planner ran
    # KOVA kova_hknewmodel_1229 (janpoo 12/29 12:25:45 'A'): the Ioniq 5 (Hyundai CAN-FD, the go cap) is told the switch too, as the ID.4.
    # KOVA: 아이오닉 5(현대 CAN-FD 출발 묶음)도 ID.4 처럼 모델이 바뀐 시각을 받음(장푸님 12:25:45 'A').
    assert next(loop)["launch"].model_switched_ns == clock[0]
  params.remove("ChestnutActive")


def test_every_other_car_as_before(monkeypatch):
  monkeypatch.setattr(scene, "set_model", with_distance(scene.set_model))
  plain = scene.drive(model=takes_over())
  real = scene.LaunchRuntime

  def told():
    out = real()
    out.model_switched_ns = int(scene.T0 + round(SWITCH / DT_MDL) * scene.DT_NS)
    return out
  monkeypatch.setattr(scene, "LaunchRuntime", told)
  assert scene.drive(model=takes_over()) == plain
