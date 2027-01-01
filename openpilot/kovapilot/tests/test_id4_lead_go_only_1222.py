"""KOVA kova_id4leadgo_1222 (geniu 2026-12-22 'ID.4에 앞차 따라 출발만 다시 켜서'): a VW MEB follows the lead off while the model says stop
(launch_profile.py LeadGoState) and takes nothing else of the launch state (launch_runtime.LaunchRuntime lead_go_only).
KOVA: MEB 는 앞차 따라 출발만 — 그 밖의 프레임은 출발 상태가 없는 것과 같음."""
import pytest

from opendbc.car.car_helpers import interfaces
from openpilot.kovapilot.bridges.launch_runtime import LaunchRuntime
from openpilot.kovapilot.longitudinal import stock_plan
from openpilot.kovapilot.longitudinal.launch_profile import LeadGoState
from openpilot.kovapilot.tests import test_lead_go_1207 as scene
from openpilot.kovapilot.tests.test_id4_impala_go_1223 import with_distance

SET_MODEL = scene.set_model


def drive(monkeypatch, *, lead_go_only=True, **kwargs):
  monkeypatch.setattr(scene, "LaunchRuntime", lambda: LaunchRuntime(lead_go_only=lead_go_only))
  monkeypatch.setattr(scene, "set_model", with_distance(SET_MODEL))  # kova_id4impalago_1223: the MEB rule reads the planned distance
  return scene.drive(**kwargs)


def plan(rows):
  return [(r["a"], r["stop"], r["src"]) for r in rows]


def test_only_meb():
  for fingerprint, expected in (("VOLKSWAGEN_ID4_MK1", True), ("VOLKSWAGEN_GOLF_MK7", False), ("HYUNDAI_IONIQ_5", False)):
    CP = interfaces[fingerprint].get_non_essential_params(fingerprint)
    CP.openpilotLongitudinalControl, CP.dashcamOnly = True, False
    assert stock_plan.lead_go_only(CP) is expected
    CP.openpilotLongitudinalControl = False
    assert not stock_plan.lead_go_only(CP)


@pytest.mark.parametrize("level", scene.LEVELS)
def test_follows_the_lead_off(monkeypatch, level):
  rows = drive(monkeypatch, level=level)
  stock = scene.drive(level=level, launch=False)
  k = scene.first(rows, lambda r: r["lg"] == LeadGoState.following)
  assert k < scene.first_confirmed_frame()  # sooner than every other car (kova_id4impalago_1223, its own test)
  assert plan(rows[:k]) == plan(stock[:k]) and all(r["stop"] for r in stock)  # before it: comma's plan; comma stands all along
  assert rows[-1]["a"] > 0.5 and not rows[-1]["stop"]


@pytest.mark.parametrize("model", [lambda t, v: (True, 0.02, 1.0), lambda t, v: (t < 3.5, 0.02 if t < 3.5 else 1.5, 12.0 if t >= 3.5 else 1.0)])
@pytest.mark.parametrize("level", scene.LEVELS)
def test_not_following_is_the_stock_plan(monkeypatch, level, model):
  # a red light (the path stays short: the alert only), and a model that starts by itself: no 0.5 s confirm, rise limit or cap
  rows = drive(monkeypatch, level=level, model=model, closed=True)
  assert LeadGoState.following not in {r["lg"] for r in rows}
  assert plan(rows) == plan(scene.drive(level=level, model=model, closed=True, launch=False))


def test_no_turn_weights_or_limits(monkeypatch):
  def turn(t, sm):
    sm["controlsState"].curvature = 0.05
  model = lambda t, v: (False, 1.5, 12.0)  # noqa: E731
  rows = drive(monkeypatch, model=model, closed=True, lead=None, event=turn)
  assert plan(rows) == plan(scene.drive(model=model, closed=True, lead=None, event=turn, launch=False))
  assert plan(rows) != plan(drive(monkeypatch, lead_go_only=False, model=model, closed=True, lead=None, event=turn))


def test_hands_back_without_a_step(monkeypatch):
  # the car drives off and the model comes round: no jump of the plan as following ends
  model = lambda t, v: (v < 1.0, 0.02 if v < 1.0 else 0.8, 8.0)  # noqa: E731
  rows = drive(monkeypatch, model=model, closed=True, seconds=14.0)
  k = scene.first(rows, lambda r: r["lg"] == LeadGoState.following)
  assert rows[-1]["v"] > 1.0
  off = scene.first(rows, lambda r: not r["stop"])  # held at the stop until here: the plan value does not reach the car
  assert off > k and rows[off]["a"] < 0.3  # 0.15 of it is AccelBoost on the model's 0.02 (free_accel, with a whole path in the scene)
  assert max(abs(b["a"] - a["a"]) for a, b in zip(rows[off:], rows[off + 1:], strict=False)) < 0.25
