"""kova_stoptakeover_1228 정2 ⓓ (janpoo 2026-12-28 13:10:16 message 1586959446838616075 '3. A' = the parent's 12:30 ③ A: 07:48 처럼 앞차가
아직 서는 중일 때 이어 받는 경우를 다시 맞춘 뒤 숫자로 다시 여쭘 - a local option on top of j2 fbda8c0ca for the parent to decide): a glide taken
over in the hard brake restore ends on 'lead moves' once the lead stays out of the standing band 0.5 s (the takeover's own LEAD_STOPPED_NS);
the other end doors and every glide not taken over end in that frame as they are. Numbers: seconds, metres, m/s, m/s^2.
KOVA: 정2 ⓓ 새 시험 — 되돌림 중 이어 받은 A 는 레이더 0.3초 흔들림에 안 끊김·0.5초 이어지면 끊김·다른 끝 문·이어 받지 않은 A·다른 차 그대로·
급정지 앞차 닫힌 고리(이어 받기 없는 꼴보다 가깝지 않음)."""
import pytest

from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.longitudinal import stand_creep as sc
from openpilot.kovapilot.tests import test_creepgo_1224 as cg
from openpilot.kovapilot.tests import test_creepgo4_1224 as c4
from openpilot.kovapilot.tests import test_jamfix_1223 as jf
from openpilot.kovapilot.tests import test_lead_go_1207 as lg

P = cg.P
V = 10.0 / 3.6


# KOVA kova_gapstop_1228 (janpoo 12/28 21:27:51 message 1587084666740154371 '1. A', 22:00:09 message 1587092796739948676 'A'):
# the target 1.0 m farther (standard 2.5 -> 3.5 m), so the taken glide's scene starts 1.0 m farther too (8 -> 9 m: there the glide
# asks -0.93 as at 8 m with 2.5 m - at 8 m it now asks -1.23, more than the last plan -1.1, and does not take over). Only the cells
# that take over (taken()); every other cell's inputs as they are. KOVA: 이어 받은 A 장면을 목표와 같이 +1.0 m(8 → 9 m) — taken() 칸만
TAKEN_D0 = 9.0


def step(creep, i, *, restoring=True, d0=8.0, **kw):
  """One frame (20 Hz) at 10 km/h, d0 (8 m; the taken glide's TAKEN_D0) at frame 10 closing in at our speed."""
  kw.setdefault("d", d0 - V * DT_MDL * (i - 10))
  creep.update(cg.fake(**kw), allowed=True, standing=False, v_ego=V, personality=P.standard, lead_go_state=0, restoring=restoring,
               a_prev=creep.cap, normal_stop_distance=6.0, now_ns=lg.T0 + i * lg.DT_NS)
  return creep


def taken():
  creep = c4.gate(restoring=True, d=TAKEN_D0)
  assert creep.active and creep.glide and creep.glide_taken and creep.reason == "start gliding"
  return creep


@pytest.mark.parametrize("v_lead", [-0.6, 0.6])
def test_a_taken_glide_rides_through_a_short_radar_swing(v_lead):
  """0.3 s (6 frames) of the radar reading the standing lead at -0.6 / +0.6 m/s, then standing again: still gliding (log 00000869
  07:48:42.7-43.0 -0.5 to -0.6 m/s for 0.3-0.4 s at dRel 6.3-6.4)."""
  creep = taken()
  for i in range(11, 17):
    step(creep, i, d0=TAKEN_D0, v_lead=v_lead)
    assert creep.active and creep.glide and creep.reason == "gliding", (i, creep.reason)
  for i in range(17, 21):
    step(creep, i, d0=TAKEN_D0)
    assert creep.active and creep.glide and creep.reason == "gliding", (i, creep.reason)


@pytest.mark.parametrize("v_lead", [0.6, -0.6])
def test_a_taken_glide_ends_once_the_lead_moves_0_5_s(v_lead):
  """Out of the band from frame 11 on: still gliding at frame 20, the end 'lead moves' at frame 21 (0.5 s) - the end ramp as before."""
  creep = taken()
  for i in range(11, 21):
    step(creep, i, d0=TAKEN_D0, v_lead=v_lead)
    assert creep.active and creep.glide, (i, creep.reason)
  step(creep, 21, d0=TAKEN_D0, v_lead=v_lead)
  assert not creep.active and creep.reason == "end: lead moves" and creep.ending and not creep.glide_taken


def test_a_swing_back_in_the_band_starts_the_0_5_s_anew():
  creep = taken()
  for i in range(11, 15):
    step(creep, i, d0=TAKEN_D0, v_lead=-0.6)
  step(creep, 15, d0=TAKEN_D0)
  for i in range(16, 26):
    step(creep, i, d0=TAKEN_D0, v_lead=0.6)
    assert creep.active and creep.glide, (i, creep.reason)
  step(creep, 26, d0=TAKEN_D0, v_lead=0.6)
  assert not creep.active and creep.reason == "end: lead moves"


@pytest.mark.parametrize("case,kw,why", [("another track", {"track": 7002}, "another track"),
                                         ("radar lead gone", {"present": False}, "radar lead gone"),
                                         ("not from the radar", {"radar": False}, "radar lead gone"),
                                         ("model 1.6 m off", {"model_off": 1.6}, "model lead apart"),
                                         ("button", {"buttons": 1}, "button")])
def test_the_other_end_doors_of_a_taken_glide_end_in_that_frame(case, kw, why):
  creep = taken()
  step(creep, 11, d0=TAKEN_D0, **kw)
  assert not creep.active and creep.reason == "end: " + why, case


# KOVA kova_standfix2_1229 (janpoo 12/29 10:13:09 'A'): C1 - this glide keeps gliding on the first moving frame; its end 0.5 s on: test_standfix_1229.py (5).
# KOVA: 이어 받지 않은 서기도 앞차 움직임 첫 장엔 이어 감(장푸님 10:13:09 'A') — 0.5초 뒤 끝은 test_standfix_1229.py ⑤ 가 봄.
def test_a_glide_not_taken_over_also_waits_on_a_moving_lead():
  creep = c4.gate()
  assert creep.glide and not creep.glide_taken
  step(creep, 11, v_lead=0.6, restoring=False)
  assert creep.active and creep.reason == "gliding"


def test_a_rolled_creep_still_ends_at_once_on_a_moving_lead():
  creep = cg.gate()
  assert creep.active and creep.rolled and not creep.glide and creep.reason == "start rolling"
  creep.update(cg.fake(d=6.2, v_lead=0.6), allowed=True, standing=False, v_ego=2.9 / 3.6, personality=P.standard, lead_go_state=0,
               restoring=False, a_prev=creep.cap, normal_stop_distance=cg.NORMAL[P.standard], now_ns=lg.T0 + 11 * lg.DT_NS)
  assert not creep.active and creep.reason == "end: lead moves"


@pytest.mark.parametrize("name,long,radar", [("HYUNDAI_IONIQ_9", True, False), ("HYUNDAI_IONIQ_9", False, True),
                                             ("TOYOTA_RAV4_TSS2", True, True), ("TESLA_MODEL_Y", True, True)])
def test_other_cars_never_take_over(name, long, radar):
  creep = c4.gate(restoring=True, cp=jf.car_params(name, long=long, radar=radar))
  assert not creep.enabled and not creep.glide and creep.reason == "off"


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


@pytest.mark.parametrize("level", cg.LEVELS)
@pytest.mark.parametrize("v0k,a_l", [(30.0, -4.0), (20.0, -3.0)])
def test_a_hard_braking_lead_safe_with_the_take_over(v0k, a_l, level, monkeypatch):
  """Following at 30 / 20 km/h a lead that stops at -4 / -3 m/s^2 (car lag 0.35 s): never closer than with the take over off - 0.05 m or
  the target - 0.3, no FCW more, never braking harder; the last stand at the target +-0.3 m."""
  v0 = v0k / 3.6
  lead, ev = hard_lead(v0, a_l, 6.0 + 1.2 * v0)
  kw = {"tau": 0.35, "v0": v0, "seconds": 30.0, "lead": lead, "event": ev}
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
  assert abs(rows[-1]["d"] - target) <= 0.3 + 1e-9, rows[-1]["d"]
