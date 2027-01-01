"""kova_stopsmooth_1228 정2 (janpoo 2026-12-28 09:47:08 message 1586908326292099213 '정2 … 선행차를 보고 감속하고 정차하는 전체 구간이
자연스럽게 연결됐으면 해', the parent's plan 09:51:21 message 1586909389728518346 - on top of 정1, a local option for the parent to decide):
while the hard brake restore holds the glide takes over once the radar lead stands 0.5 s (as for rolling in) and the model sees it, from
the last plan, only when the glide's deceleration of that frame is no more than the last plan's (the stronger braking first); taken over,
the restore does not end it. The scenes are test_creepgo_1224's closed loop (stop_drive). Numbers: seconds, metres, m/s, m/s^2.
KOVA: 정2 새 시험(정할 것 — 옛 시험 creepgo4 test_a_glide_does_not_start[restore] 와 부딪힘) — 이어 받음·안 받음 문 · 급정지 앞차
닫힌 고리(목표 ±0.3·FCW 0·바탕보다 가깝지 않음)."""
import pytest

from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.longitudinal import stand_creep as sc
from openpilot.kovapilot.tests import test_creepgo_1224 as cg
from openpilot.kovapilot.tests import test_creepgo4_1224 as c4
from openpilot.kovapilot.tests import test_lead_go_1207 as lg

P = cg.P
LEVELS = cg.LEVELS


def test_the_glide_takes_over_in_the_restore_once_the_lead_stands():
  """The restore holds, 9 m (8 m with the old target) behind a lead standing 0.5 s the model sees at 10 km/h, the last plan -1.1 (the
  glide asks -0.93): it takes over from the last plan, the MPC's stop distance as the frame's."""
  # KOVA kova_gapstop_1228 (janpoo 12/28 21:27:51 message 1587084666740154371 '1. A', 22:00:09 message 1587092796739948676 'A'):
  # the scene 1.0 m farther with the target (8 -> 9 m) - this cell and the next only. KOVA: 장면 +1.0 m — 그 칸만
  creep = c4.gate(restoring=True, d=9.0)
  assert creep.active and creep.glide and creep.glide_taken and creep.reason == "start gliding" and creep.cap == -1.1


@pytest.mark.parametrize("case", ["lead 0.4 s", "lead moving", "model apart", "glide brakes harder", "accelerating"])
def test_the_glide_does_not_take_over_in_the_restore(case):
  """Before the lead stood 0.5 s, a moving lead, the model lead 1.6 m off, the glide asking more than the last plan (-0.3: it needs
  -0.93) or the last plan over 0: no glide - the restore and the MPC brake as before."""
  kw = {"lead 0.4 s": {"frames": 9}, "lead moving": {"v_lead": 0.3}, "model apart": {"model_off": 1.6}, "glide brakes harder": {"a_prev": -0.3},
        "accelerating": {"a_prev": 0.2}}[case]
  creep = c4.gate(restoring=True, **kw)
  assert not creep.glide and not creep.glide_taken


def test_a_glide_taken_over_is_not_ended_by_the_restore():
  creep = c4.gate(restoring=True, d=9.0)  # KOVA kova_gapstop_1228: the scene 1.0 m farther (8 -> 9, 7.85 -> 8.85 m)
  creep.update(cg.fake(d=8.85), allowed=True, standing=False, v_ego=10.0 / 3.6, personality=P.standard, lead_go_state=0, restoring=True,
               a_prev=creep.cap, normal_stop_distance=6.0, now_ns=lg.T0 + 11 * lg.DT_NS)
  assert creep.active and creep.glide and creep.reason == "gliding"


def test_a_glide_started_without_the_restore_still_ends_on_it():
  creep = c4.gate()
  assert creep.glide and not creep.glide_taken
  creep.update(cg.fake(d=7.85), allowed=True, standing=False, v_ego=10.0 / 3.6, personality=P.standard, lead_go_state=0, restoring=True,
               a_prev=creep.cap, normal_stop_distance=6.0, now_ns=lg.T0 + 11 * lg.DT_NS)
  assert not creep.active and creep.reason == "end: restore"


def hard_lead(v0, a_l, gap0):
  t_b, t_s = 1.0, 1.0 + v0 / -a_l

  def lead(t):
    if t < t_b:
      return {"track": 7001, "x": gap0 + v0 * t, "v": v0}
    if t < t_s:
      u = t - t_b
      return {"track": 7001, "x": gap0 + v0 * t_b + v0 * u + 0.5 * a_l * u * u, "v": v0 + a_l * u}
    return {"track": 7001, "x": gap0 + v0 * t_b + v0 * v0 / (-2.0 * a_l), "v": 0.0}

  def event(t, sm):
    ld = sm["radarState"].leadOne
    if ld.present:
      ld.aLeadK = a_l if t_b <= t < t_s else 0.0
  return lead, event


@pytest.mark.parametrize("tau", [0.15, 0.35, 0.45])
@pytest.mark.parametrize("level", LEVELS)
@pytest.mark.parametrize("v0k,a_l", [(30.0, -3.0), (30.0, -4.0), (20.0, -4.0)])
def test_a_hard_braking_lead_safe_with_the_take_over(v0k, a_l, level, tau, monkeypatch):
  """Following at 30 / 20 km/h a lead that stops at -3 / -4 m/s^2 (aLeadK: the restore): never closer than with the take over off (a
  door shut by GLIDE_SPEED 0 under the restore - the code of before) - 0.05 m or the target - 0.3, no FCW more, never braking harder."""
  v0 = v0k / 3.6
  lead, ev = hard_lead(v0, a_l, 6.0 + 1.2 * v0)
  kw = {"tau": tau, "v0": v0, "seconds": 30.0, "lead": lead, "event": ev}
  rows = cg.stop_drive(level, **kw)
  orig = sc.StandCreep._glide_start

  def no_take_over(self, sm, lead_, *, restoring, **k):
    return False if restoring else orig(self, sm, lead_, restoring=restoring, **k)
  monkeypatch.setattr(sc.StandCreep, "_glide_start", no_take_over)
  old = cg.stop_drive(level, **kw)
  monkeypatch.undo()
  target = sc.creep_target(level)
  s, o = c4.stop_numbers(rows), c4.stop_numbers(old)
  assert s["closest"] >= min(o["closest"] - 0.05, target - 0.3) and (not s["fcw"] or o["fcw"]), (s, o)
  assert min(r["acar"] for r in rows) >= min(r["acar"] for r in old) - 1e-6
  assert DT_MDL == 0.05
