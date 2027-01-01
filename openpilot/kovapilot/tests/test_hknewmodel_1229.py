"""KOVA kova_hknewmodel_1229 (janpoo 12/29 11:28:58 '1.A', 12:25:45 'A'): on Hyundai / Kia CAN-FD with the go cap (stop_go_available) the
other model that just took over (models/small_first.py; plannerd reads ChestnutActive as for the VW MEB) starts no following the lead off
on its path 10 s ahead for NEW_MODEL_NS (2 s): that path counts from then on, with its LEAD_GO_MODEL_NS (0.2 s) again. The stop stays,
a start under way goes on, every other frame and every other car (the VW MEB of kova_id4newmodel_1228, Hyundai CAN, Toyota, Tesla, no
openpilot longitudinal) as before, and the planner's small model value stays the MEB's.
The scene: test_lead_go_1207 (log 000007ed 19:49:38 - standing 13.3 m behind radar lead 3015 that leaves at 0.5 m/s, the model saying
stop with its path 10 s ahead at 6.2 m/s from 0.5 s before it), the switch `e` s before the frame following the lead off starts now.
KOVA: 현대·기아 CAN-FD 출발 묶음도 모델이 바뀐 뒤 2초는 모델 길로 앞차 따라 출발 안 함(2초 뒤 길 감 0.2초 다시) — 서라·따라가는 중·다른 차 그대로."""
import math

import pytest

from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.addon import plannerd as kova_plannerd
from openpilot.kovapilot.bridges.launch_runtime import NEW_MODEL_NS, LaunchRuntime
from openpilot.kovapilot.longitudinal.launch_profile import LEAD_GO_MODEL_NS, LaunchProfile, LeadGoState
from openpilot.kovapilot.longitudinal.meb_lead_go import MebLaunchProfile
from openpilot.kovapilot.tests import test_lead_go_1207 as scene
from openpilot.kovapilot.tests.test_camera_runtime import planner_inputs
from openpilot.kovapilot.tests.test_id4_impala_go_1223 import following, with_distance
from openpilot.kovapilot.tests.test_id4_official_plan_1222 import ID4, car_params

HK = ("HYUNDAI_IONIQ_5", "HYUNDAI_IONIQ_9", "KIA_EV6")  # Hyundai / Kia CAN-FD with openpilot longitudinal: the go cap
# KOVA kova_sorstopfix_1229 (janpoo 12/29 16:16:32 message 1587368710753226764, 16:29:26 message 1587371959094743123 'C'): Hyundai / Kia
# CAN with openpilot longitudinal has the go cap (1 B) and the 2 s after a model switch as CAN-FD, so HYUNDAI_SONATA moves from OTHERS
# (every other car as before) to HK_CAN.
# KOVA: 현대·기아 CAN 도 출발 묶음·모델 바뀐 뒤 2초를 CAN-FD 와 같게 — 쏘나타를 OTHERS 에서 HK_CAN 으로 옮김.
HK_CAN = ("HYUNDAI_SONATA", "KIA_SORENTO")  # Hyundai / Kia CAN with openpilot longitudinal: the go cap and the 2 s too
OTHERS = ("TOYOTA_RAV4_TSS2", "TESLA_MODEL_3")  # other brands
WAIT = (NEW_MODEL_NS + LEAD_GO_MODEL_NS) / 1e9  # the path counts 2 s after the switch, then goes after its 0.2 s


def at(t: float) -> int:
  """The scene's frame time (ns) of t s."""
  return int(scene.T0 + round(t / DT_MDL) * scene.DT_NS)


def no_long(name):
  CP = car_params(name)
  CP.openpilotLongitudinalControl = False
  return CP


@pytest.fixture
def run(monkeypatch):
  """The scene with this car's LaunchRuntime (default the Ioniq 5's: the go cap), told the switch at `switch` s (None: no switch)."""
  def drive(switch=None, CP=None, lead_go_only=False, **kwargs):
    cp = car_params("HYUNDAI_IONIQ_5") if CP is None and not lead_go_only else CP

    def runtime():
      out = LaunchRuntime(cp, lead_go_only=lead_go_only)
      out.model_switched_ns = None if switch is None else at(switch)
      return out
    monkeypatch.setattr(scene, "LaunchRuntime", runtime)
    return scene.drive(**kwargs)
  return drive


def spy(monkeypatch, cls):
  """(now_ns, model_end_speed, model_end_distance) of every lead_go the profile gets."""
  seen, real = [], cls._lead_go_inputs

  def record(self, lead, inputs, **kwargs):
    seen.append((kwargs["now_ns"], inputs.model_end_speed, inputs.model_end_distance))
    return real(self, lead, inputs, **kwargs)
  monkeypatch.setattr(cls, "_lead_go_inputs", record)
  return seen


def test_the_scene():
  assert LaunchRuntime(car_params("HYUNDAI_IONIQ_5")).go_cap and WAIT == pytest.approx(2.2)


# (1) the switch e s before following starts now: it waits until 2 s after the switch + 0.2 s, the model's stop stays meanwhile
@pytest.mark.parametrize("e", (0.0, 0.5, 1.0, 1.5, 1.9, 2.0, 2.1))
def test_a_switch_just_before_the_lead_leaves_waits(run, e):
  plain = run()
  k0 = following(plain)
  assert k0 is not None and k0 * DT_MDL > 2.5
  rows = run(switch=k0 * DT_MDL - e)
  k = following(rows)
  assert k is not None and (k - k0) * DT_MDL == pytest.approx(WAIT - e, abs=DT_MDL / 2)
  assert [(r["a"], r["stop"]) for r in rows[:k0]] == [(r["a"], r["stop"]) for r in plain[:k0]]
  assert all(r["stop"] and r["lg"] != LeadGoState.following for r in rows[k0:k])  # the stop stays, no start
  assert plain[k0]["lg"] == rows[k]["lg"] == LeadGoState.following


# KOVA kova_sorstopfix_1229 (janpoo 12/29 16:29:26 'C'): (1) on Hyundai / Kia CAN with openpilot longitudinal as well - the switch e s
# before following starts waits as on CAN-FD. KOVA: 현대·기아 CAN 도 모델 바뀐 뒤 2초는 앞차 따라 출발을 기다림(CAN-FD 와 같게).
@pytest.mark.parametrize("name", HK_CAN)
@pytest.mark.parametrize("e", (0.0, 0.5, 1.0, 1.5, 1.9, 2.0, 2.1))
def test_a_switch_just_before_the_lead_leaves_waits_on_can(run, e, name):
  CP = car_params(name)
  plain = run(CP=CP)
  k0 = following(plain)
  assert k0 is not None and k0 * DT_MDL > 2.5
  rows = run(CP=CP, switch=k0 * DT_MDL - e)
  k = following(rows)
  assert k is not None and (k - k0) * DT_MDL == pytest.approx(WAIT - e, abs=DT_MDL / 2)
  assert [(r["a"], r["stop"]) for r in rows[:k0]] == [(r["a"], r["stop"]) for r in plain[:k0]]
  assert all(r["stop"] and r["lg"] != LeadGoState.following for r in rows[k0:k])  # the stop stays, no start
  assert plain[k0]["lg"] == rows[k]["lg"] == LeadGoState.following


# (2) the switch 2.2 s or more before: as before, frame for frame
@pytest.mark.parametrize("e", (2.2, 2.5, 3.0))
def test_two_seconds_on_as_before(run, e):
  plain = run()
  assert run(switch=following(plain) * DT_MDL - e) == plain


# (3) the switch once following the lead off is under way: it goes on as before
@pytest.mark.parametrize("after", (0.05, 0.5, 1.5))
def test_a_switch_while_following_goes_on(run, after):
  plain = run()
  assert run(switch=following(plain) * DT_MDL + after) == plain


# (4) no switch, the clock at 0 ns, long ago or not yet: as before
@pytest.mark.parametrize("switch", (None, -1.0, -10.0, 0.0, 20.0))
def test_no_switch_or_long_ago_as_before(run, switch):
  plain = run()
  assert run(switch=switch) == plain
  if switch is not None:
    assert run(switch=switch, closed=True) == run(closed=True)


# (5) the VW MEB as the PR made it: its speed 10 s ahead untouched, its path 10 s ahead nan for the 2 s
def test_the_vw_meb_as_the_pr(run, monkeypatch):
  monkeypatch.setattr(scene, "set_model", with_distance(scene.set_model))
  seen = spy(monkeypatch, MebLaunchProfile)
  run(lead_go_only=True)
  speeds, seen[:] = [s for _, s, _ in seen], []
  switch = 2.0
  run(switch=switch, lead_go_only=True)
  assert speeds and all(math.isfinite(s) for s in speeds) and [s for _, s, _ in seen] == speeds
  window = [d for t, _, d in seen if 0 <= t - at(switch) < NEW_MODEL_NS]
  assert window and all(math.isnan(d) for d in window)
  assert not LaunchRuntime(lead_go_only=True).go_cap


# (5') the go cap car: nan only in the 2 s, the real speed outside it
def test_the_hyundai_speed_ahead_only_in_the_two_seconds(run, monkeypatch):
  seen = spy(monkeypatch, LaunchProfile)
  switch = 1.0
  run(switch=switch)
  inside = [s for t, s, _ in seen if 0 <= t - at(switch) < NEW_MODEL_NS]
  outside = [s for t, s, _ in seen if not 0 <= t - at(switch) < NEW_MODEL_NS]
  assert len(inside) == round(NEW_MODEL_NS / scene.DT_NS) and all(math.isnan(s) for s in inside)
  assert outside and all(math.isfinite(s) for s in outside)


# KOVA kova_sorstopfix_1229 (janpoo 12/29 16:29:26 'C'): (5') on Hyundai / Kia CAN with openpilot longitudinal as well.
# KOVA: 현대·기아 CAN 도 모델 바뀐 뒤 2초만 모델 10초 뒤 속도가 nan(CAN-FD 와 같게).
@pytest.mark.parametrize("name", HK_CAN)
def test_the_hyundai_can_speed_ahead_only_in_the_two_seconds(run, monkeypatch, name):
  seen = spy(monkeypatch, LaunchProfile)
  switch = 1.0
  run(switch=switch, CP=car_params(name))
  inside = [s for t, s, _ in seen if 0 <= t - at(switch) < NEW_MODEL_NS]
  outside = [s for t, s, _ in seen if not 0 <= t - at(switch) < NEW_MODEL_NS]
  assert len(inside) == round(NEW_MODEL_NS / scene.DT_NS) and all(math.isnan(s) for s in inside)
  assert outside and all(math.isfinite(s) for s in outside)


# (6) every other car: the same rows with the switch told or not (the switch never reaches them from plannerd either, (7))
@pytest.mark.parametrize("name", OTHERS + ("KIA_EV6 no long",))
def test_every_other_car_as_before(run, name):
  CP = no_long("KIA_EV6") if name == "KIA_EV6 no long" else car_params(name)
  assert not LaunchRuntime(CP).go_cap
  plain = run(CP=CP)
  for switch in (1.0, 2.5, 3.0, 3.5):
    assert run(CP=CP, switch=switch) == plain


# (7) plannerd: Hyundai / Kia CAN-FD is told the switch as the ID.4; the planner's small model value stays False there; others none
def plannerd_loop(monkeypatch, CP):
  params = Params()
  monkeypatch.setattr(kova_plannerd, "param_stamp", lambda *a: None)
  monkeypatch.setattr(kova_plannerd, "read_profiles", lambda p: {})
  clock = [10_000_000_000]
  monkeypatch.setattr(kova_plannerd.time, "monotonic_ns", lambda: clock[0])
  sm = planner_inputs(vEgo=0.0, vCruise=60.0)

  class SM(dict):
    logMonoTime = {"modelV2": 0}
  CP.radarUnavailable = True
  return params, clock, kova_plannerd.plannerd_addon(CP, params, SM(sm))


# KOVA kova_sorstopfix_1229 (janpoo 12/29 16:16:32, 16:29:26 'C'): + Hyundai / Kia CAN with openpilot longitudinal (HK_CAN) is told
# the switch as CAN-FD (plannerd.py stop_go_hyundai_kia). KOVA: 현대·기아 CAN 도 plannerd 가 모델 바뀐 시각을 줌(CAN-FD 와 같게).
@pytest.mark.parametrize("name", HK + HK_CAN + (ID4,))
def test_plannerd_tells_the_switch(monkeypatch, name):
  Params().remove("ChestnutActive")
  params, clock, loop = plannerd_loop(monkeypatch, car_params(name))
  first = next(loop)
  assert first["launch"].model_switched_ns is None
  params.put_bool("ChestnutActive", True, block=True)
  clock[0] += 200_000_000
  next(loop)
  out = next(loop)
  assert out["launch"].model_switched_ns == clock[0]
  if name != ID4:
    assert first["launch"].go_cap and first["small_model"] is False and out["small_model"] is False
  params.remove("ChestnutActive")


@pytest.mark.parametrize("name", HK)
@pytest.mark.parametrize("active", (None, True, False))
def test_plannerd_small_model_stays_the_mebs(monkeypatch, name, active):
  if active is None:
    Params().remove("ChestnutActive")
  else:
    Params().put_bool("ChestnutActive", active, block=True)
  params, _, loop = plannerd_loop(monkeypatch, car_params(name))
  assert next(loop)["small_model"] is False
  params.remove("ChestnutActive")


@pytest.mark.parametrize("name", OTHERS + ("KIA_EV6 no long",))
def test_plannerd_tells_no_other_car(monkeypatch, name):
  Params().remove("ChestnutActive")
  CP = no_long("KIA_EV6") if name == "KIA_EV6 no long" else car_params(name)
  params, clock, loop = plannerd_loop(monkeypatch, CP)
  launch = next(loop)["launch"]
  params.put_bool("ChestnutActive", True, block=True)
  clock[0] += 200_000_000
  next(loop)
  out = next(loop)
  assert out["small_model"] is False
  assert launch is None or (out["launch"].model_switched_ns is None and not launch.go_cap)
  params.remove("ChestnutActive")
