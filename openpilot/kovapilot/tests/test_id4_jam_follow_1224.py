"""KOVA kova_id4jam_1224 (geniu 2026-12-24 '막히는 구간에서는 앞차를 7~8m 간격으로 잘 따라가게 해줘', '앞차가 출발해도 가속이 너무 느려',
'신호등 초록불인데 출발을 안해'): the traffic jam following of a VW MEB (longitudinal/jam_follow.py) and its launch rule's sooner departure,
weak model and green light (longitudinal/meb_lead_go.py). Every other car: nothing of it."""
from types import SimpleNamespace

import pytest

from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.longitudinal import jam_follow as jam
from openpilot.kovapilot.longitudinal import stock_plan
from openpilot.kovapilot.longitudinal.jam_follow import JamFollow, jam_gap
from openpilot.kovapilot.longitudinal.launch_profile import LeadGoState
from openpilot.kovapilot.tests import test_lead_go_1207 as scene
from openpilot.kovapilot.tests.test_id4_impala_go_1223 import following, meb  # noqa: F401
from openpilot.kovapilot.tests.test_id4_official_plan_1222 import ID4, car_params
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner

T_PERSONALITY = 1.45


def lead(d=8.0, v=2.0, a=0.0, y=0.0, track=3, radar=True, prob=1.0, present=True):
  return SimpleNamespace(present=present, radar=radar, radarTrackId=track, modelProb=prob, dRel=d, yRel=y, vLead=v, aLeadK=a)


def settled(ld, v=2.0, path=20.0, frames=60, enabled=True):
  j = JamFollow(DT_MDL)
  for _ in range(frames):
    j.update(ld, v, path, enabled)
  return j


def test_the_gap():
  assert [round(jam_gap(kph / 3.6), 1) for kph in (0, 5, 10, 15)] == [6.0, 6.8, 7.7, 8.5]
  assert settled(lead()).t_follow(T_PERSONALITY) == pytest.approx(jam.JAM_T_FOLLOW)
  assert JamFollow(DT_MDL).t_follow(T_PERSONALITY) is None
  assert settled(lead(v=8.0), v=8.0).t_follow(T_PERSONALITY) is None           # over 25 km/h
  assert jam.JAM_T_FOLLOW < settled(lead(v=5.6), v=5.6).t_follow(T_PERSONALITY) < T_PERSONALITY


@pytest.mark.parametrize("ld", [lead(present=False), lead(radar=False), lead(track=-1), lead(prob=0.3), lead(y=2.0), lead(d=45.0),
                                lead(v=0.5), lead(a=-1.5), lead(d=float("nan"))])
def test_not_with_such_a_lead(ld):
  j = settled(ld)
  assert j.t_follow(T_PERSONALITY) is None
  assert j.lift(-0.3, False, 0.8, False) == (-0.3, False)


def test_the_lift_takes_a_mild_model_only():
  j = settled(lead())
  assert j.lift(-0.3, False, 0.4, False) == (pytest.approx(0.4), False)
  assert j.lift(-0.3, True, 0.4, False) == (pytest.approx(0.4), False)
  assert j.lift(-1.0, False, 0.4, False) == (-1.0, False) and j.lift(-2.5, True, 0.4, False) == (-2.5, True)
  assert j.lift(-0.3, False, -0.8, False) == (-0.3, False)                     # never lower than the model
  assert j.lift(-0.3, False, 1.9, False)[0] == pytest.approx(jam.LIFT_ACCEL_MAX)
  assert j.lift(-0.1, True, 0.8, True) == (-0.1, True)                         # standing: following the lead off decides
  # closer than the jam gap, or a model that plans to stop: the model as it is, the gap stays the jam's
  for near in (settled(lead(d=5.5)), settled(lead(), path=5.0)):
    assert near.lift(-0.3, False, 0.4, False) == (-0.3, False) and near.t_follow(T_PERSONALITY) is not None


def test_another_car_in_between_and_off():
  j = settled(lead(d=12.0))
  j.update(lead(d=11.8, track=4), 2.0, 20.0, True)
  assert j.lift_share == 1.0                                                   # the same car renumbered
  j.update(lead(d=7.5, track=5), 2.0, 20.0, True)
  assert j.lift_share <= jam.RISE_PER_S * DT_MDL
  j = settled(lead())
  j.update(lead(), 2.0, 20.0, False)
  assert j.t_follow(T_PERSONALITY) is None and j.lift(-0.3, False, 0.4, False) == (-0.3, False)


def test_the_hand_over_has_no_step():
  j = JamFollow(DT_MDL)
  assert j.hand_over(-0.8, 0.5, 0.4, False, 0) == -0.8                         # nothing before it
  a = j.hand_over(0.4, 0.5, 0.4, True, 0)
  for i in range(1, 20):
    new = j.hand_over(-0.8, 0.5, a, False, i * 50_000_000)
    assert new >= a - jam.HANDOVER_JERK * DT_MDL - 1e-9 or i * DT_MDL > jam.HANDOVER_NS / 1e9
    a = new
  assert a == -0.8
  for args in ((-1.5, 0.5), (-0.8, -0.8)):                                     # a hard brake, or the lead MPC brakes: at once
    j.hand_over(0.4, 0.5, 0.4, True, 0)
    assert j.hand_over(args[0], args[1], 0.4, False, 50_000_000) == args[0]


def test_only_meb():
  assert stock_plan.jam_follow(car_params(ID4)) and LongitudinalPlanner(car_params(ID4)).kova_jam is not None
  for fingerprint in ("VOLKSWAGEN_GOLF_MK7", "HYUNDAI_IONIQ_5", "TOYOTA_RAV4_TSS2"):
    assert not stock_plan.jam_follow(car_params(fingerprint)) and LongitudinalPlanner(car_params(fingerprint)).kova_jam is None


# --- the launch rule ---
WAIT = lambda t, v: (True, -0.1, 0.0)  # noqa: E731


def green_at(t0, end=10.0):
  return lambda t, v: (True, -0.1, end if t >= t0 else 0.2)


def test_starts_at_a_green_light(meb):  # noqa: F811
  rows = meb(lead=None, model=green_at(3.0))
  k = following(rows)
  assert k * DT_MDL == pytest.approx(3.5, abs=0.11)
  assert not rows[-1]["stop"] and rows[-1]["a"] > 0.5


@pytest.mark.parametrize("model", [WAIT, green_at(3.0, end=4.0),                           # red; 20 m
                                   lambda t, v: (True, -0.1, 10.0),                       # never waited: not a light
                                   lambda t, v: (True, -0.1, 10.0 if 3.0 <= t < 3.4 else 0.2)])  # 0.4 s only
def test_not_without_a_green_light(meb, model):  # noqa: F811
  rows = meb(lead=None, model=model)
  assert following(rows) is None and all(r["stop"] for r in rows)


@pytest.mark.parametrize("ld", [{"track": 7, "x": 6.0, "v": 0.0, "y": 0.0, "prob": 1.0}, {"track": 7, "x": 20.0, "v": 0.0, "y": 3.0, "prob": 0.4}])
def test_no_green_light_with_a_car_ahead(meb, ld):  # noqa: F811
  rows = meb(lead=lambda t: ld, model=green_at(3.0))
  assert following(rows) is None and all(r["stop"] for r in rows)


def test_green_goes_red_again(meb):  # noqa: F811
  rows = meb(lead=None, model=lambda t, v: (True, -0.1, 10.0 if 3.0 <= t < 3.7 else 0.2))
  assert following(rows) is not None and all(r["stop"] for r in rows[int(3.75 / DT_MDL):])


def test_sooner_with_an_open_path_and_a_weak_model(meb):  # noqa: F811
  short, wide = following(meb(model=lambda t, v: (True, 0.0, 2.5))), following(meb(model=lambda t, v: (True, 0.0, 6.0)))
  assert wide < short
  weak = meb(model=lambda t, v: (t < 2.0, 0.0, 6.0))
  assert LeadGoState.following in {r["lg"] for r in weak} and weak[-1]["a"] > 0.5
  strong = meb(model=lambda t, v: (t < 2.0, 0.0 if t < 2.0 else 1.0, 6.0))
  assert LeadGoState.following not in {r["lg"] for r in strong}


def test_every_other_car_waits_at_the_light():
  rows = scene.drive(lead=None, model=green_at(3.0))
  assert LeadGoState.following not in {r["lg"] for r in rows}
