"""KOVA kova_id4impalago_1223 (geniu 2026-12-23 'impala 모델 기준으로 출발 로직 수정해줘'): how a VW MEB follows the lead off
(longitudinal/meb_lead_go.py): 1 m at 0.7 m/s, also behind a lead that was crawling when we stopped, once the model plans to go
over 6 m in its 10 s; at or under 3 m the model's stop is back at once. Every other car keeps the rule of kova_leadgo_1207."""
from dataclasses import replace

import pytest

from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.bridges.launch_runtime import LaunchRuntime
from openpilot.kovapilot.config.personality_weights import LAUNCH_PROFILE
from openpilot.kovapilot.longitudinal.launch_profile import LEAD_GO_STAND_RELEASE_CONFIRM_NS, LaunchProfile, LeadGoState
from openpilot.kovapilot.longitudinal.meb_lead_go import (CRAWL_MAX_DISTANCE_M, CRAWL_MAX_MPS, MEB_LEAD_GO_RULE, CrawlDeparture, LeadGoRule,
                                                          MebLaunchProfile, model_end_distance)
from openpilot.kovapilot.tests import test_lead_go_1207 as scene
from openpilot.kovapilot.tests.model_leads import no_model_leads
from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalPlanSource
from openpilot.selfdrive.modeld.constants import ModelConstants

CONFIRM = 5  # frames, DEPARTURE_CONFIRM_NS
# KOVA kova_id4jam_1224: 12.5 m planned: under the 15 m from which the lead has left sooner (test_id4_jam_follow_1224)
SHORT_PATH = lambda t, v: (True, 0.0, 2.5)  # noqa: E731
DIST = lambda end: end * 5.0  # noqa: E731  m the scene's speed plan goes in 10 s from a standstill (0 -> end m/s)


def queue(t, *, v=1.2, stand=9.0, until=1e9):
  """The crawling queue of 000001cf 18:57:59: the lead already rolls at v when we stop and never stands."""
  return {"track": 7, "x": stand + v * min(t, until), "v": v if t < until else 0.0, "y": 0.0, "prob": 1.0}


def with_distance(set_model):
  """The scene's model message with how far its speed plan goes, 0.0 m there (every other car reads the speed only)."""
  def fill(sm, stop, accel, end, v=0.0):
    set_model(sm, stop, accel, end, v)
    t = ModelConstants.T_IDXS
    zeros = [0.0] * len(t)
    sm["modelV2"].position = {"x": [v * ti + (end - v) * ti ** 2 / (2 * t[-1]) for ti in t], "y": zeros, "z": zeros, "t": t}
  return fill


@pytest.fixture
def meb(monkeypatch):
  monkeypatch.setattr(scene, "set_model", with_distance(scene.set_model))
  monkeypatch.setattr(scene, "LaunchRuntime", lambda: LaunchRuntime(lead_go_only=True))
  return scene.drive


def following(rows):
  return scene.first(rows, lambda r: r["lg"] == LeadGoState.following)


def test_the_values():
  assert MEB_LEAD_GO_RULE == LeadGoRule(1.0, 0.7, 6.0, 3.0, 200_000_000, (15.0, 0.3, 0.5), 0.5, (25.0, 5.0))
  reaction = LAUNCH_PROFILE[log.LongitudinalPersonality.standard]
  other = LaunchProfile(reaction)
  assert other.reaction is reaction and other._lead_go_confirm_ns() == LEAD_GO_STAND_RELEASE_CONFIRM_NS
  p = MebLaunchProfile(reaction)
  p.set_reaction(reaction)
  assert p.reaction == replace(reaction, stand_release_confirm_ns=200_000_000) and p._lead_go_confirm_ns() == 200_000_000
  for meb, cls in ((True, MebLaunchProfile), (False, LaunchProfile)):
    runtime = LaunchRuntime(lead_go_only=meb)
    runtime.select(log.LongitudinalPersonality.standard)
    assert type(runtime.profile) is cls and not runtime.profile.go_cap


@pytest.mark.parametrize("level", scene.LEVELS)
def test_starts_a_metre_after_the_lead_left(meb, level):
  rows = meb(level=level, model=SHORT_PATH)
  k = following(rows)
  left = next(i for i in range(400) if (ld := scene.scene_lead(i * DT_MDL))["x"] - scene.STAND_D >= 1.0 and ld["v"] >= 0.7)
  assert k == left + CONFIRM
  off = scene.first(rows, lambda r: not r["stop"])
  assert k + 4 <= off <= k + 8  # 0.2 s confirm, then the rise to the planner's 0.1 m/s^2 line


def test_a_crawling_queue(monkeypatch, meb):
  # 3 m/s ten seconds ahead (15 m): no other car's rule ever starts, Impala holds its stop
  model = lambda t, v: (True, 0.0, 3.0)  # noqa: E731
  k = following(meb(lead=queue, model=model, seconds=6.0))
  assert k is not None and k * DT_MDL < 1.6
  monkeypatch.setattr(scene, "LaunchRuntime", LaunchRuntime)
  assert following(scene.drive(lead=queue, model=model, seconds=6.0)) is None


@pytest.mark.parametrize("lead", [
  lambda t: queue(t, v=CRAWL_MAX_MPS + 0.2),                 # ran the light as we stopped
  lambda t: queue(t, stand=CRAWL_MAX_DISTANCE_M + 0.5),      # far ahead
  lambda t: queue(t, v=0.6),                                         # slower than it takes
  lambda t: queue(t, until=0.7),                                     # 0.84 m, then it stopped
])
def test_not_a_queue_that_leaves(meb, lead):
  rows = meb(lead=lead, model=SHORT_PATH, seconds=6.0)
  assert following(rows) is None and all(r["stop"] for r in rows)


@pytest.mark.parametrize("end", [0.0, 0.4, 1.2])
def test_the_model_stays_at_a_red_light(meb, end):
  # the lead leaves, the model plans at most 6 m: comma's plan, the alert only
  assert DIST(end) <= MEB_LEAD_GO_RULE.path_m
  model = lambda t, v: (True, 0.02, end)  # noqa: E731
  rows = meb(model=model)
  assert {r["lg"] for r in rows} == {LeadGoState.none, LeadGoState.departed}
  stock = scene.drive(model=model, launch=False)
  assert [(r["a"], r["stop"], r["src"]) for r in rows] == [(r["a"], r["stop"], r["src"]) for r in stock] and all(r["stop"] for r in rows)


def test_the_path_ends_it_at_once_and_a_new_departure_starts_again(meb):
  k = following(meb(model=SHORT_PATH))
  t_end = (k + 10) * DT_MDL
  # down to 4 m it goes on, 2.5 m: the model's stop in that frame
  rows = meb(model=lambda t, v: (True, 0.02, 0.8 if t >= t_end - 1e-9 else 2.5))
  assert all(r["lg"] == LeadGoState.following for r in rows[k:])
  rows = meb(model=lambda t, v: (True, 0.02, 0.5 if t_end - 1e-9 <= t < t_end + 0.05 - 1e-9 else 2.5))
  assert rows[k + 10]["stop"] and rows[k + 10]["src"] == LongitudinalPlanSource.e2e
  again = k + 11 + scene.first(rows[k + 11:], lambda r: r["lg"] == LeadGoState.following)
  assert rows[again]["d"] - rows[k + 10]["d"] >= 1.0 and again - (k + 10) >= CONFIRM


def test_closed_loop_hands_over_to_the_rolling_model(meb):
  # Impala: a stop while standing, 0.8 m/s^2 once the car rolls
  rows = meb(model=lambda t, v: (v < 0.3, 0.0 if v < 0.3 else 0.8, max(3.0, v + 2.0)), closed=True, seconds=14.0)
  k = following(rows)
  assert rows[-1]["v"] > 1.5 and not any(r["stop"] for r in rows[k + 10:])
  assert min(r["a"] for r in rows[k + 10:]) > -0.3


def test_behind_a_lead_that_stops_again(meb):
  # the queue moves 3 m and stops: the lead MPC stops us behind it
  def lead(t):
    tau = min(max(0.0, t - 3.0), 3.0)
    return {"track": 7, "x": 6.0 + tau, "v": 1.0 if 3.0 <= t < 6.0 else 0.0, "y": 0.0, "prob": 1.0}
  rows = meb(lead=lead, model=lambda t, v: (v < 0.3, 0.0 if v < 0.3 else 0.5, 3.0), closed=True, seconds=20.0)
  assert min(r["d"] for r in rows) > 3.0
  assert rows[-1]["v"] < 0.1


def test_crawl_evidence():
  dep = lambda: CrawlDeparture(1.0, 0.7)  # noqa: E731
  roll = [(9.0 + 0.06 * i, 1.2) for i in range(40)]
  out = scene.run_departure(dep(), roll)
  assert out.index(True) == 17 + CONFIRM  # 1.0 m is in sample 17
  # nearer first: counted from the nearest
  near = [(9.0 - 0.05 * i, 1.0) for i in range(20)]
  out = scene.run_departure(dep(), near + [(8.05 + 0.06 * i, 1.2) for i in range(40)])
  assert out.index(True) == 20 + 17 + CONFIRM
  # a new track or a lost lead: from the start; one that came fast counts only once it stood
  assert not any(scene.run_departure(dep(), [(d, v) if i % 12 else (None, None) for i, (d, v) in enumerate(roll)]))
  fast = [(9.0 + 0.15 * i, 3.0) for i in range(40)]
  assert not any(scene.run_departure(dep(), fast))
  assert scene.run_departure(dep(), [(9.0, 3.0), (9.0, 0.1)] + fast)[-1]


def test_the_planned_distance():
  sm = {"modelV2": no_model_leads(log.ModelDataV2.new_message())}
  assert model_end_distance(sm) != model_end_distance(sm)  # nan
  sm["modelV2"].position = {"x": [0.5] * (ModelConstants.IDX_N - 1)}
  assert model_end_distance(sm) != model_end_distance(sm)
  sm["modelV2"].position = {"x": [0.5] * (ModelConstants.IDX_N - 1) + [7.5]}
  assert model_end_distance(sm) == 7.5
