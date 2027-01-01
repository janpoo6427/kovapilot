"""kova_stoptakeover2_1228 정2 ⓔ (janpoo 2026-12-28 14:52:30 message 1586985174930034771 '3번은 얘기한데로 해줘' = the parent's 14:48 message
1586984257572569129 3.): a glide taken over in the hard brake restore stands at the target at once - the same track lead's place averaged
over TAKEN_POS_NS (never more than TAKEN_POS_MAX_M farther than the frame's dRel), at least the direct deceleration, no letting go while the
lead's moving is pending (ⓓ's 0.5 s), the target itself aimed at with a tail floor of TAKEN_TAIL_MIN; every glide not taken over, the end
doors (reached on the frame's dRel) and other cars as they are. Numbers: seconds, metres, m/s, m/s^2.
KOVA: 정2 ⓔ 새 시험 — 레이더 0.1 m 계단·0.25초 흔들림·끝 속도·확인 중 덜 밟지 않음·끝 문 그대로·이어 받지 않은 A 그대로·급정지 앞차 닫힌 고리
(단 넷 x 시속 30·20·10 x -4·-3·-2 m/s², 목표 ±0.3·다시 밟힘 0.15 밑·더 가깝지 않음)·흔들리는 레이더 닫힌 고리·다른 차 그대로."""
from itertools import pairwise
from math import exp

import pytest

from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.longitudinal import stand_creep as sc
from openpilot.kovapilot.tests import test_creepgo_1224 as cg
from openpilot.kovapilot.tests import test_creepgo4_1224 as c4
from openpilot.kovapilot.tests import test_jamfix_1223 as jf
from openpilot.kovapilot.tests import test_lead_go_1207 as lg
from openpilot.kovapilot.tests import test_stoptakeover_1228 as st

P = cg.P


def twitch(series):
  """Let go then braked again: the largest min(rise over the lowest before, fall to the lowest after). KOVA: 풀렸다 다시 밟힘."""
  best = 0.0
  for i in range(1, len(series) - 1):
    p = series[i]
    best = max(best, min(p - min(series[:i + 1]), p - min(series[i:])))
  return best


# KOVA kova_gapstop_1228 (janpoo 12/28 21:27:51 message 1587084666740154371 '1. A', 22:00:09 message 1587092796739948676 'A'):
# the taken glide's scene 1.0 m farther with the target (st.TAKEN_D0, 8 -> 9 m) - the cells on taken() and the tail speed cells
# only. KOVA: 장면 +1.0 m — 그 칸만
def taken():
  creep = c4.gate(restoring=True, d=st.TAKEN_D0)
  assert creep.active and creep.glide and creep.glide_taken and creep.reason == "start gliding"
  return creep


def glide_in(creep, *, v=10.0 / 3.6, d=8.0, i0=11, frames=400, dip=None, step_m=None, move=None, restoring=True, tau=None, a_car=0.0):
  """The taken glide on its own: our speed follows the cap (tau: through a first order lag of tau from a_car), the lead stands d ahead
  at frame i0 - 1. dip: (from m left, frames, m) - the radar reads the lead that much nearer that long once dRel is at most the target +
  `from`; step_m: dRel in steps of it (rounded); move: (frame, m/s) - the lead's speed from that frame (its place moves too). Caps (and
  dRel) per frame until it ends."""
  lead_x, x = d, 0.0
  caps, ds = [], []
  dip_left = None
  for i in range(i0, i0 + frames):
    v_lead = 0.0
    if move is not None and i >= move[0]:
      v_lead = move[1]
      lead_x += v_lead * DT_MDL
    dr = lead_x - x
    if dip is not None and dip_left is None and dr <= creep.target + dip[0]:
      dip_left = dip[1]
    if dip_left:
      dr -= dip[2]
      dip_left -= 1
    if step_m:
      dr = round(dr / step_m) * step_m
    creep.update(cg.fake(d=dr, v_lead=v_lead), allowed=True, standing=v <= 0.0, v_ego=v, personality=P.standard, lead_go_state=0,
                 restoring=restoring, a_prev=creep.cap, normal_stop_distance=6.0, now_ns=lg.T0 + i * lg.DT_NS)
    if not creep.active:
      break
    caps.append(creep.cap)
    ds.append(dr)
    if tau:
      a_car += (creep.cap - a_car) * (1.0 - exp(-DT_MDL / tau))
      v = max(0.0, v + a_car * DT_MDL)
    else:
      v = max(0.0, v + creep.cap * DT_MDL)
    x += v * DT_MDL
  return caps, ds


def test_a_short_radar_dip_near_the_end_does_not_brake_it_again():
  """0.25 s (5 frames) of the radar reading the standing lead 0.12 m nearer with 0.4 m to go (log 00000869 07:48:45.40-45.50: 59.29 ->
  59.19 -> 59.24 m while the recorded car moved): the cap lets go and brakes again under 0.03 m/s^2 (the frame's dRel straight in:
  0.1 or more)."""
  caps, _ = glide_in(taken(), d=st.TAKEN_D0, dip=(0.4, 5, 0.12))
  assert twitch(caps) < 0.03, twitch(caps)


def test_the_radar_s_0_1_m_steps_do_not_brake_it_again():
  """dRel in steps of 0.1 m (the record's): let go and braked again under 0.03 m/s^2 to the stand."""
  caps, _ = glide_in(taken(), d=st.TAKEN_D0, step_m=0.1)
  assert twitch(caps) < 0.03, twitch(caps)


@pytest.mark.parametrize("tau", [0.15, 0.3, 0.45])
# KOVA kova_gapstop_1228 (janpoo 12/28 21:27:51 message 1587084666740154371 '1. A', 22:00:09 message 1587092796739948676 'A'):
# 8 / 9 m -> 9 / 10 m with the target 1.0 m farther; the ids keep the old names (the same cells). KOVA: 장면 +1.0 m, 칸 이름 그대로
@pytest.mark.parametrize("d0,a_prev", [pytest.param(9.0, -1.1, id="8.0--1.1"), pytest.param(10.0, -0.8, id="9.0--0.8")])
def test_at_the_tail_speed_it_does_not_let_go_and_brake_again(d0, a_prev, tau):
  """Taken over at 10 km/h 9 / 10 m behind (the plan -1.1 / -0.8), the car's lag tau: the cap lets go and brakes again under 0.02 m/s^2
  to the stand at the target +-0.3 m (at the tail speed, 1.62 km/h, the even deceleration went to 0 with 0.5-0.8 m left and the direct
  one braked again: 0.07-0.10 here, log 00000869 07:48:44.15 / 07:35:36.20)."""
  creep = c4.gate(restoring=True, d=d0, a_prev=a_prev)
  assert creep.glide and creep.glide_taken
  caps, ds = glide_in(creep, d=d0, a_car=a_prev, tau=tau)
  assert twitch(caps) < 0.02 and abs(ds[-1] - creep.target) <= 0.3, (twitch(caps), ds[-1])


def test_while_the_lead_s_moving_is_pending_it_does_not_let_go():
  """The lead moving off at 0.6 m/s (out of the band): the cap does not go up for the 0.5 s before 'lead moves' ends it (its place
  going away let it go up first, then the end door - log 00000869 08:01:46.5-47.0)."""
  creep = taken()
  caps, _ = glide_in(creep, d=st.TAKEN_D0, move=(30, 0.6), frames=60)
  pending = caps[30 - 11:]
  assert len(pending) >= 9 and all(b <= a + 1e-9 for a, b in pairwise(pending)), pending
  assert not creep.active and creep.reason == "end: lead moves"


def test_the_average_is_never_more_than_0_15_m_farther_than_the_frame():
  """A lead that came 0.5 m nearer at once (another car's place on the same track): the distance used is at most the frame's + 0.15."""
  creep = taken()
  glide_in(creep, d=st.TAKEN_D0, frames=20)
  d_now = 6.0 + st.TAKEN_D0 - 8.0  # KOVA kova_gapstop_1228: the scene 1.0 m farther (6 -> 7 m)
  used = creep._taken_d(cg.fake(d=d_now).get("radarState").leadOne, 10.0 / 3.6, lg.T0 + 40 * lg.DT_NS)
  assert used <= d_now + sc.TAKEN_POS_MAX_M + 1e-9


def test_reached_is_still_the_frame_s_dRel():
  """At the target on the frame's dRel (the average farther): 'reached' in that frame as before."""
  creep = taken()
  glide_in(creep, d=st.TAKEN_D0, frames=30)
  creep.update(cg.fake(d=creep.target - 0.01), allowed=True, standing=False, v_ego=0.2, personality=P.standard, lead_go_state=0,
               restoring=True, a_prev=creep.cap, normal_stop_distance=6.0, now_ns=lg.T0 + 60 * lg.DT_NS)
  assert not creep.active and creep.reason == "end: reached"


def test_a_glide_not_taken_over_is_as_before():
  """Not taken over: dRel straight in, aimed GLIDE_AIM_M behind the target, the even deceleration as glide_accel (no average)."""
  creep = c4.gate()
  assert creep.glide and not creep.glide_taken
  v, d = 10.0 / 3.6, 8.0
  cap = creep.cap
  for i in range(11, 31):
    d -= v * DT_MDL
    creep.update(cg.fake(d=d), allowed=True, standing=False, v_ego=v, personality=P.standard, lead_go_state=0, restoring=False,
                 a_prev=creep.cap, normal_stop_distance=6.0, now_ns=lg.T0 + i * lg.DT_NS)
    left = d - (creep.target + sc.GLIDE_AIM_M) - v * sc.GLIDE_LOOKAHEAD_S
    cap = min(0.0, max(cap - sc.END_JERK * DT_MDL, min(sc.glide_accel(left, v), cap + sc.GLIDE_RELEASE_JERK * DT_MDL)))
    assert creep.active and creep.glide and creep.cap == pytest.approx(cap), i
  assert creep.taken_pos == [] and creep.taken_travel == 0.0


@pytest.mark.parametrize("name,long,radar", [("HYUNDAI_IONIQ_9", True, False), ("HYUNDAI_IONIQ_9", False, True),
                                             ("TOYOTA_RAV4_TSS2", True, True), ("TESLA_MODEL_Y", True, True)])
def test_other_cars_never_take_over(name, long, radar):
  creep = c4.gate(restoring=True, cp=jf.car_params(name, long=long, radar=radar))
  assert not creep.enabled and not creep.glide and creep.reason == "off"


def drive(level, v0k, a_l, *, take_over=True, noisy=False, monkeypatch=None):
  v0 = v0k / 3.6
  lead, ev = st.hard_lead(v0, a_l, 6.0 + 1.2 * v0)
  target = sc.creep_target(level)
  state = {"dip": 0, "done": False}

  def event(t, sm):
    ev(t, sm)
    ld = sm["radarState"].leadOne
    if noisy and ld.present:
      # KOVA: the record's radar - dRel in 0.1 m steps, once 0.12 m nearer for 0.25 s with 0.3 m to go (07:48:45.40)
      d = float(ld.dRel)
      if not state["done"] and d <= target + 0.3 and t > 5.0:
        state["dip"], state["done"] = 5, True
      if state["dip"] > 0:
        d -= 0.12
        state["dip"] -= 1
      ld.dRel = round(d / 0.1) * 0.1
  kw = {"tau": 0.35, "v0": v0, "seconds": 35.0, "lead": lead, "event": event}
  if take_over:
    return cg.stop_drive(level, **kw)
  orig = sc.StandCreep._glide_start

  def no_take_over(self, sm, lead_, *, restoring, **k):
    return False if restoring else orig(self, sm, lead_, restoring=restoring, **k)
  monkeypatch.setattr(sc.StandCreep, "_glide_start", no_take_over)
  try:
    return cg.stop_drive(level, **kw)
  finally:
    monkeypatch.undo()


def numbers(rows):
  stands = [i for i in range(1, len(rows)) if rows[i]["v"] == 0.0 and rows[i - 1]["v"] > 0.0]
  g = next((i for i, r in enumerate(rows) if r["why"] == "start gliding"), None)
  first = stands[0] if stands else len(rows) - 1
  return {"stands": len(stands), "final": rows[-1]["d"], "closest": min(r["d"] for r in rows if r["d"] is not None),
          "fcw": any(r["fcw"] for r in rows), "glide": g, "twitch": twitch([r["a"] for r in rows[g:first + 1]]) if g is not None else None,
          "car_min": min(r["acar"] for r in rows)}


@pytest.mark.parametrize("level", cg.LEVELS)
@pytest.mark.parametrize("v0k,a_l", [(30.0, -4.0), (20.0, -3.0), (10.0, -2.0)])
def test_a_hard_braking_lead_one_stand_at_the_target(v0k, a_l, level, monkeypatch):
  """Following at 30 / 20 / 10 km/h a lead that stops at -4 / -3 / -2 m/s^2 (car lag 0.35 s): taken over, one stand at the target
  +-0.3 m, let go and braked again under 0.15 m/s^2, never closer than with the take over off - 0.05 m or the target - 0.3, no FCW more,
  never braking harder."""
  rows = drive(level, v0k, a_l)
  old = drive(level, v0k, a_l, take_over=False, monkeypatch=monkeypatch)
  s, o = numbers(rows), numbers(old)
  target = sc.creep_target(level)
  assert s["glide"] is not None and s["stands"] == 1, s
  assert abs(s["final"] - target) <= 0.3 + 1e-9 and s["twitch"] < 0.15, s
  assert s["closest"] >= min(o["closest"] - 0.05, target - 0.3) and (not s["fcw"] or o["fcw"]), (s, o)
  assert s["car_min"] >= o["car_min"] - 1e-6, (s, o)


@pytest.mark.parametrize("level", [P.standard, P.moreRelaxed])
def test_a_radar_in_0_1_m_steps_with_a_swing_still_one_even_stand(level):
  """As above from 20 km/h (-3 m/s^2) with the record's radar: dRel in 0.1 m steps and once 0.12 m nearer for 0.25 s with 0.3 m to go
  (log 00000869 07:48:44.70 / 45.40): one stand at the target +-0.3 m, let go and braked again under 0.15 m/s^2 (the frame's dRel straight
  in: over it)."""
  s = numbers(drive(level, 20.0, -3.0, noisy=True))
  target = sc.creep_target(level)
  assert s["glide"] is not None and s["stands"] == 1, s
  assert abs(s["final"] - target) <= 0.3 + 1e-9 and s["twitch"] < 0.15 and s["closest"] >= target - 0.3, s
