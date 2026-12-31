"""kova_longsm3_1231 (janpoo 2026-12-31 23:05:20 message 1588196366163902517 '모든 판단을 검토하고 최종 결정만 물어봐', the parent's decision
1588196963432529921 '정한 것' 2 - stage 3 of one standstill / launch / follow state): the follow cell (kovapilot/longitudinal/follow_cell.py),
the one place the model candidate is changed while following - moved there as it was, so each line gives the value its old place gave:
- the planner runs the cell's lines once a frame in their order: the lane change raise, the model lines, the lead lines (E1 and its
  release in between, not the cell's), the lead go split;
- no lead: the model candidate the minimum sees is the free road raise's; behind a lead pulling away it is the follow boost's (the free
  road raise holding on 'lead');
- the lead lines: the early approach its own candidate, E1 right after it, then the stand creep - the model's place swapped for the creep
  cap, the lead MPC raised only while it does not brake (or rolled in), the glide A raising the lead MPC, the model and the approach, the
  short glide and the end ramp their own candidates, the names of the places they changed;
- the lead go split: the model candidate apart, the creep's model while creeping;
- the lane change raise: the cruise jerk climb to its floor and the release, only while the model asks for RAISE_E2E_MIN.
KOVA: '따라감' 칸 — 줄마다 옛 자리와 같은 값(옮김만): 차례(차로 변경 올림 → 모델 줄 → 앞차 줄(그 사이 E1·풀림) → 따라 출발 나눔) · 앞차 없음 = 빈 길
올림 값 · 멀어지는 앞차 = 추종 가속 값 · 먼 앞차 후보 → E1 → 다가감(자리 바꿈·MPC 올림·글라이드·짧은 글라이드·끝 램프·이름) · 따라 출발 나눔 ·
차로 변경 올림."""
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.kovapilot.addon.longitudinal_planner import PlannerAddon
from openpilot.kovapilot.longitudinal import follow_boost as fb
from openpilot.kovapilot.longitudinal import follow_cell as fc
from openpilot.kovapilot.longitudinal import free_accel as fa
from openpilot.kovapilot.longitudinal import lane_change_speed as lcs
from openpilot.kovapilot.longitudinal.launch_profile import LeadGoInputs
from openpilot.kovapilot.longitudinal.stand_creep import GLIDE_EARLY_DECEL
from openpilot.kovapilot.tests import test_freeraise_boost_1231 as frb
from openpilot.kovapilot.tests import test_lead_go_1207 as lg
from openpilot.selfdrive.controls.lib import longitudinal_planner as lpm
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalPlanSource as Src

P = frb.P


# --- the planner runs the cell's lines in their order ---------------------------------------------------------------------------------------

def test_the_planner_runs_the_cell_once_a_frame_in_order(monkeypatch):
  calls = []
  for name in ("lane_change_raise", "model_lines", "lead_lines", "lead_go_apart"):
    real = getattr(fc, name)
    monkeypatch.setattr(fc, name, lambda *a, _real=real, _name=name, **k: calls.append(_name) or _real(*a, **k))
  real_e1 = PlannerAddon._kova_e1
  monkeypatch.setattr(PlannerAddon, "_kova_e1", lambda self, *a, **k: calls.append("e1") or real_e1(self, *a, **k))
  frames = []

  def hook(planner):
    update = planner.update

    def counted(*a, **k):
      calls.clear()
      update(*a, **k)
      frames.append(tuple(calls))
    planner.update = counted
  lg.drive(seconds=6.0, closed=True, planner_hook=hook)
  assert len(frames) == 120
  assert set(frames) == {("lane_change_raise", "model_lines", "lead_lines", "e1", "lead_go_apart")}


# --- the model lines: no lead the free road raise, a lead pulling away the follow boost ----------------------------------------------------

def recorded(monkeypatch, cls, ins=None):
  """every value cls.update gives (the planner's own object - its state as it is); ins: its a_e2e in."""
  out = []
  real = cls.update

  def update(self, **k):
    if ins is not None:
      ins.append(float(k["a_e2e"]))
    out.append(float(real(self, **k)))
    return out[-1]
  monkeypatch.setattr(cls, "update", update)
  return out


@pytest.mark.parametrize("level", frb.LEVELS)
def test_no_lead_the_model_candidate_is_the_free_road_raise(monkeypatch, level):
  raised = recorded(monkeypatch, fa.FreeRoadRaise)
  rows = frb.drive(frb.car_params(frb.IONIQ9), v0_kph=62, set_kph=72, personality=level, seconds=12.0)
  assert len(raised) == len(rows) and [r.model for r in rows] == raised
  assert max(r.model for r in rows) > 0.3 and any(r.state == fa.RaiseState.raising for r in rows)


def pulling_away(v):
  return {"present": True, "radar": True, "radarTrackId": 7, "dRel": 70.0, "yRel": 0.0, "vLead": v + 2.0, "vLeadK": v + 2.0,
          "vRel": 2.0, "aLeadK": 0.5, "aLeadTau": 1.5, "modelProb": 0.9}


@pytest.mark.parametrize("level", frb.LEVELS)
def test_behind_a_lead_pulling_away_it_is_the_follow_boost(monkeypatch, level):
  ins = []
  boosted = recorded(monkeypatch, fb.FollowBoost, ins)
  rows = frb.drive(frb.car_params(frb.IONIQ9), v0_kph=50, set_kph=90, personality=level, seconds=8.0, lead=pulling_away)
  assert len(boosted) == len(rows) and [r.model for r in rows] == boosted
  assert all("lead" in r.reasons or r.reasons == ("off",) for r in rows) and any("lead" in r.reasons for r in rows)
  assert all(r.state == fa.RaiseState.off for r in rows)  # the free road raise holds behind the lead
  bias, _ = fb.follow_boost_values(level)
  assert max(o - i for o, i in zip(boosted, ins, strict=True)) > 0.5 * bias  # the boost came in on the model candidate


# --- the lead lines: the approach, E1 after it, the stand creep ----------------------------------------------------------------------------

def stub(*, approach=None, creep=None):
  creep = creep or SimpleNamespace(active=False, glide=False, glide_short=False, ending=False, cap=0.0, rolled=False, end_accel=0.0)
  return SimpleNamespace(CP=SimpleNamespace(openpilotLongitudinalControl=True), kova_stock_slowing=False, kova_creep_model="before",
                         update_approach=lambda radarstate, v_ego, personality, a_prev, enabled, a_others: approach,
                         kova_trace_names=["mpc", "cruise", "model"], kova_trace_cleared=False, kova_stand_creep=creep)


SM = {"controlsState": SimpleNamespace(forceDecel=False), "radarState": None}


def lead_lines(p, candidates, seen=None):
  seen = [] if seen is None else seen
  fc.lead_lines(p, SM, candidates, v_ego=10.0, personality=P.standard, reset_state=False, a_prev=0.0,
                e1=lambda: seen.append(list(candidates)))
  return seen


def test_the_approach_then_e1_then_nothing_without_a_creep():
  p = stub(approach=-0.7)
  candidates = [(-0.2, Src.lead0, False), (0.3, Src.cruise, False), (0.1, Src.e2e, False)]
  seen = lead_lines(p, candidates)
  assert candidates[3] == (-0.7, Src.lead0, False) and p.kova_trace_names[3] == "approach"
  assert len(seen) == 1 and seen[0] == candidates  # E1 came in right after the approach, nothing after it
  assert p.kova_creep_model is None and len(candidates) == 4
  p = stub(approach=None)
  candidates = [(-0.2, Src.lead0, False), (0.3, Src.cruise, False), (0.1, Src.e2e, False)]
  assert lead_lines(p, candidates) == [candidates] and len(candidates) == 3


@pytest.mark.parametrize("short", [False, True])
def test_the_glide_raises_the_mpc_the_model_and_the_approach(short):
  creep = SimpleNamespace(active=True, glide=True, glide_short=short, ending=False, cap=-0.4, rolled=False, end_accel=0.0)
  p = stub(approach=-0.9, creep=creep)
  model = (-0.8, Src.e2e, True)
  candidates = [(-1.0, Src.lead0, True), (0.3, Src.cruise, False), model]
  seen = lead_lines(p, candidates)
  assert candidates[:4] == [(-0.4, Src.lead0, False), (0.3, Src.cruise, False), (-0.4, Src.e2e, False), (-0.4, Src.lead0, False)]
  assert seen[0][3] == (-0.9, Src.lead0, False)  # E1 saw the approach before the glide raised it
  assert p.kova_creep_model == model and p.kova_trace_cleared
  assert p.kova_trace_names[:4] == ["glide", "cruise", "glide", "glide"]
  if short:
    assert candidates[4] == (max(-0.4, -GLIDE_EARLY_DECEL), Src.lead0, False) and p.kova_trace_names[4] == "glide_short"
  else:
    assert len(candidates) == 4


@pytest.mark.parametrize("a_mpc,rolled,raised", [(-0.5, False, False), (0.2, False, True), (-0.5, True, True)])
def test_the_creep_takes_the_models_place(a_mpc, rolled, raised):
  creep = SimpleNamespace(active=True, glide=False, glide_short=False, ending=False, cap=0.3, rolled=rolled, end_accel=0.0)
  p = stub(creep=creep)
  model = (0.05, Src.e2e, True)
  candidates = [(a_mpc, Src.lead0, False), (0.6, Src.cruise, False), model]
  lead_lines(p, candidates)
  assert candidates[2] == (0.3, Src.lead0, False) and p.kova_creep_model == model and p.kova_trace_cleared
  assert candidates[0] == ((max(a_mpc, 0.3), Src.lead0, False) if raised else (a_mpc, Src.lead0, False))
  assert p.kova_trace_names == ["creep" if raised else "mpc", "cruise", "creep"]


def test_the_creep_end_ramp_is_its_own_stop():
  creep = SimpleNamespace(active=False, glide=False, glide_short=False, ending=True, cap=0.0, rolled=False, end_accel=-0.3)
  p = stub(creep=creep)
  candidates = [(0.1, Src.lead0, False), (0.6, Src.cruise, False), (0.2, Src.e2e, False)]
  lead_lines(p, candidates)
  assert candidates[3] == (-0.3, Src.lead0, True) and p.kova_trace_names[3] == "creep_end" and p.kova_creep_model is None


# --- the lead go split -----------------------------------------------------------------------------------------------------------------------

@pytest.mark.parametrize("crept", [False, True])
def test_the_lead_go_split(crept):
  c = [(0.1, Src.lead0, False), (0.4, Src.cruise, True), (0.3, Src.lead0, False), (-0.2, Src.lead0, False)]
  model = (0.5, Src.e2e, True)
  creep_model = (0.7, Src.e2e, False) if crept else None
  got_model, others, low, lead_go, got_crept = fc.lead_go_apart(c, model, creep_model)
  assert got_crept is crept and got_model == (creep_model if crept else model)
  assert others == c[:2] + c[3:] + ([c[2]] if crept else []) and low == (-0.2, Src.lead0, False)
  assert lead_go == LeadGoInputs(got_model[0], got_model[2], -0.2, True)


# --- the lane change raise ---------------------------------------------------------------------------------------------------------------------

def test_the_lane_change_raise_climbs_and_releases():
  p = SimpleNamespace(lane_change_plan=SimpleNamespace(floor=20.0), a_lane_change_raise=None, output_a_target=0.1,
                      v_desired_filter=SimpleNamespace(x=18.0), dt=0.05)
  want = lpm.get_cruise_accel(20.0, 18.0, 0.1, 0.1, 0.05, 0.0, lcs.RAISE_ACCEL_MAX)
  assert fc.lane_change_raise(p, 18.0, lcs.RAISE_E2E_MIN) == max(lcs.RAISE_E2E_MIN, want) and p.a_lane_change_raise == want
  assert fc.lane_change_raise(p, 18.0, lcs.RAISE_E2E_MIN - 0.01) == lcs.RAISE_E2E_MIN - 0.01  # the model asks for less: its own value
  p.lane_change_plan = None
  before = p.a_lane_change_raise
  fc.lane_change_raise(p, 18.0, -1.0)
  assert p.a_lane_change_raise == pytest.approx(before - np.interp(18.0, lpm.J_CRUISE_BP, lpm.J_CRUISE_VALS) * 0.05)
  fc.lane_change_raise(p, 18.0, 5.0)
  assert p.a_lane_change_raise is None
