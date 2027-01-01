"""kova_standfix2_1229 (janpoo 2026-12-29 07:57:43 message 1587243177444646914 '07:50 쯤에 정차했다가 조금 더 다가감', 08:14:02 message
1587247285262090434 '08:13 쯤이도 정차중이었고 선행차도 정차중이었는데 앞으로 움직였음' -> 09:05:35 message 1587260258831704138 'A',
10:13:09 message 1587277260920979631 'A'): the two 'stand, then creep on' shapes of drive 0000086d (kova_drive0750_1229 C1+D2,
stand_creep.py). C1 - every glide (A) ends on 'lead moves' only once the lead stays out of the standing band TAKEN_MOVE_NS (0.5 s) and
holds its deceleration while that is pending (07:53:54: a 0.15 s radar swing to -0.5 m/s ended the glide, the model stood us at 6.3 m,
a creep of 1.88 m followed). D2 - standing over 3 s, the creep after a stand starts only when the same number's dRel is 0.5 m over the
one at our stand (08:12:13: the standard level stood at 4.5 m = the creep's door 3.5 + 1.0, 46 s on a 0.1 m swing crept 0.91 m).
Numbers: seconds, metres, m/s, m/s^2.
KOVA: 섰다가 다시 다가감 두 꼴 새 시험 — ① 레이더 0.15초 튐에도 서기 이어 감·한 번에 섬 ② 4.5 m 에 서서 46초 뒤 0.1 m 흔들림 →
안 움직임(3.1초·0.49 m 경계) ③ 3초 뒤 같은 앞차가 0.5 m 넘게 가면 다가감(0.51 m 경계) ④ 선 지 3초 안은 지금처럼(2.9초 경계)
⑤ 앞차가 정말 떠나면(띠 밖 0.5초) 서기 끝 ⑥ 앞차 번호 바뀜·앞차 없음·다른 차는 지금과 같음. 옛 시험 손 0(바꾼 한 칸은
test_stoptakeover_1228.py, 장푸님 10:13:09 'A')."""
from itertools import pairwise

import pytest

from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.longitudinal import stand_creep as sc
from openpilot.kovapilot.tests import test_creepgo_1224 as cg
from openpilot.kovapilot.tests import test_creepgo4_1224 as c4
from openpilot.kovapilot.tests import test_jamfix_1223 as jf
from openpilot.kovapilot.tests import test_lead_go_1207 as lg
from openpilot.kovapilot.tests import test_stoptakeover_1228 as st

P = cg.P
FAR = P.moreRelaxed
SWING = -0.5  # m/s: the radar's reading of the standing lead 07:53:54.35-.50 (-0.48 / -0.52 / -0.45). KOVA: 레이더 튐 값


def stand(creep, i, d, *, level=P.standard, **kw):
  """Frame i (20 Hz) standing: our speed 0, the radar lead (cg.fake: track 7001, the model on it) d ahead."""
  creep.update(cg.fake(d=d, **kw), allowed=True, standing=True, v_ego=0.0, personality=level, lead_go_state=0, restoring=False,
               a_prev=0.0, normal_stop_distance=cg.NORMAL[level], now_ns=lg.T0 + i * lg.DT_NS)
  return creep


def stood(d, seconds, level=P.standard, cp=None, **kw):
  """A fresh creep standing `seconds` (frames 0 .. n-1, we stand from frame 0) behind the lead d ahead; returns (creep, n, reasons)."""
  creep = sc.StandCreep(jf.car_params() if cp is None else cp, DT_MDL)
  n = int(round(seconds / DT_MDL))
  why = [stand(creep, i, d, level=level, **kw).reason for i in range(n)]
  return creep, n, why


def door(level):
  return sc.creep_target(level) + sc.START_MARGIN_M


# --- ① C1: a short radar swing does not end the glide ---------------------------------------------------------------------------------

@pytest.mark.parametrize("v_swing", [SWING, -SWING])
def test_1_a_glide_rides_through_a_0_15_s_radar_swing(v_swing):
  """Gliding at 10 km/h 8 m behind the standing lead (not taken over): the radar reads it at -0.5 / +0.5 m/s for 0.15 s (3 frames),
  then standing again - gliding all along, the deceleration never let go while it was pending (8d598ced1: 'end: lead moves' in the
  first frame)."""
  creep = c4.gate()
  assert creep.glide and not creep.glide_taken
  caps = [creep.cap]
  for i in range(11, 14):
    st.step(creep, i, v_lead=v_swing, restoring=False)
    assert creep.active and creep.glide and creep.reason == "gliding", (i, creep.reason)
    caps.append(creep.cap)
  assert all(b <= a + 1e-9 for a, b in pairwise(caps)), caps
  for i in range(14, 31):
    st.step(creep, i, restoring=False)
    assert creep.active and creep.glide and creep.reason == "gliding", (i, creep.reason)


@pytest.mark.parametrize("k_true", [0.0, 0.25])
@pytest.mark.parametrize("tau", [0.15, 0.3, 0.45])
def test_1_the_07_53_stop_glides_once_to_the_target(tau, k_true):
  """07:53:58 (the farthest level, target 4.5 m, the model stopping 6.3 m behind the lead): from 13 km/h 16.2 m behind the standing lead
  the glide starts at 12-12.5 km/h 14.4 m (07:53:53.94: 12.9 km/h 14.4 m); 0.55 s into it the radar reads the lead at -0.5 m/s for 0.15 s
  (we slow at about -0.7: out of the band even with the lag's share) - one stand at the target +-0.3 m as without the swing, no creep
  after it, never closer than the target - 0.3, no FCW (8d598ced1: the glide ends there, two stands with a creep between)."""
  kw = {"tau": tau, "v0": 13.0 / 3.6, "d_model": 6.3, "radar_bias_s": k_true, "seconds": 30.0,
        "lead": lambda t: {"track": 7001, "x": 16.2, "v": 0.0}}
  calm = cg.stop_drive(FAR, **kw)
  g = next(i for i, r in enumerate(calm) if r["why"] == "start gliding")
  t_x = (g + 11) * DT_MDL - 1e-9

  def swing(t, sm):
    if t_x <= t < t_x + 0.15:
      ld = sm["radarState"].leadOne
      ld.vLead = ld.vLeadK = SWING
  rows = cg.stop_drive(FAR, event=swing, **kw)
  s, target = c4.stop_numbers(rows), sc.creep_target(FAR)
  assert all(r["why"] == "gliding" for r in rows[g + 11:g + 14]), [r["why"] for r in rows[g + 11:g + 14]]
  assert s["stands"] == 1 and not any(r["why"] == "start" for r in rows), s
  assert abs(s["final"] - target) <= 0.3 + 1e-9 and s["closest"] >= target - 0.3 and not s["fcw"], s
  assert abs(s["final"] - c4.stop_numbers(calm)["final"]) <= 0.05, (s, c4.stop_numbers(calm))


# --- ② D2: a long stand at the door never creeps on a small swing ---------------------------------------------------------------------

def test_2_the_08_13_stand_never_creeps_on_a_0_1_m_swing_46_s_on():
  """08:12:13 (standard, target 3.5): we stand at 4.5 m (= the door 3.5 + 1.0, 'close enough'); 46 s on the radar reads 4.6 m for
  1 s, then 4.5 again - no creep, 'stood long' (8d598ced1: 'start' at 4.6 m, a creep of 0.91 m)."""
  creep, n, why = stood(4.5, 46.0)
  assert not creep.active and why[-1] == "close enough", why[-1]
  for i in range(n, n + 20):
    stand(creep, i, 4.6)
    assert not creep.active and creep.reason == "stood long", (i, creep.reason)
  for i in range(n + 20, n + 60):
    stand(creep, i, 4.5)
    assert not creep.active, (i, creep.reason)


@pytest.mark.parametrize("level", cg.LEVELS)
def test_2_over_3_s_the_same_lead_0_49_m_on_does_not_creep(level):
  """3.1 s standing at the door, the same number's dRel 0.49 m over the one at our stand: no creep ('stood long')."""
  creep, n, _ = stood(door(level), 3.1, level)
  stand(creep, n, door(level) + 0.49, level=level)
  assert not creep.active and creep.reason == "stood long", creep.reason


# --- ③ D2: the same lead moving on over 0.5 m is followed ----------------------------------------------------------------------------

@pytest.mark.parametrize("level", cg.LEVELS)
def test_3_over_3_s_the_same_lead_0_51_m_on_creeps(level):
  """3.1 s standing at the door, the same number's dRel 0.51 m over the one at our stand: the creep starts in that frame."""
  creep, n, _ = stood(door(level), 3.1, level)
  stand(creep, n, door(level) + 0.51, level=level)
  assert creep.active and creep.reason == "start", creep.reason


def test_3_the_lead_creeping_on_after_a_long_stand_is_followed():
  """10 s standing at 4.5 m (standard), the lead creeps on 0.6 m at 0.2 m/s (inside the standing band) and stands: a creep starts."""
  creep, n, _ = stood(4.5, 10.0)
  started = None
  for k in range(80):
    d = 4.5 + min(0.2 * k * DT_MDL, 0.6)
    stand(creep, n + k, d, v_lead=0.2 if d < 5.1 - 1e-9 else 0.0)
    if creep.active:
      started = d
      break
  assert started is not None and creep.reason == "start", (started, creep.reason)


# --- ④ D2: within 3 s of our stand the creep is as before ------------------------------------------------------------------------------

@pytest.mark.parametrize("level", cg.LEVELS)
def test_4_a_stand_1_8_m_short_creeps_as_soon_as_the_lead_stood_0_5_s(level):
  """07:53:58's stand: 1.8 m over the target (6.3 m on the farthest level) - the creep starts once the lead has stood 0.5 s (frame 10),
  as before."""
  _, _, why = stood(sc.creep_target(level) + 1.8, 1.0, level)
  assert why.index("start") == 10, why[:12]


@pytest.mark.parametrize("level", cg.LEVELS)
def test_4_at_2_9_s_a_0_1_m_swing_over_the_door_creeps_as_before(level):
  """2.9 s standing at the door, the radar 0.1 m farther: the creep starts in that frame (D2 not yet)."""
  creep, n, _ = stood(door(level), 2.9, level)
  stand(creep, n, door(level) + 0.1, level=level)
  assert creep.active and creep.reason == "start", creep.reason


# --- ⑤ C1: a lead really leaving ends the glide ----------------------------------------------------------------------------------------

def test_5_a_glide_ends_once_the_lead_has_left_0_5_s():
  """Gliding at 10 km/h 8 m behind (not taken over), the lead out of the band from frame 11 on (0.6 m/s): by 0.5 s of it the glide has
  ended on 'lead moves' to the end ramp, its deceleration never let go before (8d598ced1: in the first frame)."""
  creep = c4.gate()
  caps, out = [creep.cap], None
  for i in range(11, 22):
    st.step(creep, i, v_lead=0.6, restoring=False)
    if not creep.active:
      out = i
      break
    caps.append(creep.cap)
  assert out is not None and (out - 11) * DT_MDL <= 0.5 + 1e-9, out
  assert creep.reason == "end: lead moves" and creep.ending and not creep.glide
  assert all(b <= a + 1e-9 for a, b in pairwise(caps)), caps


# --- ⑥ as before: another number, no lead, other cars ----------------------------------------------------------------------------------

@pytest.mark.parametrize("case,kw,why", [("another track", {"track": 7002}, "another track"),
                                         ("radar lead gone", {"present": False}, "radar lead gone")])
def test_6_a_glide_still_ends_at_once_on_another_number_or_no_radar_lead(case, kw, why):
  creep = c4.gate()
  st.step(creep, 11, restoring=False, **kw)
  assert not creep.active and creep.reason == "end: " + why, case


def test_6_a_long_stand_then_another_number_creeps_as_before():
  """10 s standing at 4.5 m behind 7001, then 7002 at 4.6 m: once 7002 has stood 0.5 s the creep starts (D2 is the same number's)."""
  creep, n, _ = stood(4.5, 10.0)
  start = next((k for k in range(40) if stand(creep, n + k, 4.6, track=7002).active), None)
  assert start == 10 and creep.reason == "start", (start, creep.reason)


def test_6_no_radar_lead_at_our_stand_creeps_as_before():
  """Standing 5 s with no radar lead, then the lead at 4.6 m (standard): the creep starts once it stood 0.5 s."""
  creep, n, why = stood(4.6, 5.0, present=False)
  assert not creep.active and why[-1] == "no radar lead", why[-1]
  start = next((k for k in range(40) if stand(creep, n + k, 4.6).active), None)
  assert start == 10 and creep.reason == "start", (start, creep.reason)


def test_6_no_lead_never_creeps():
  creep, _, why = stood(6.3, 46.0, present=False)
  assert not creep.active and set(why) == {"no radar lead"}, set(why)


@pytest.mark.parametrize("name,long,radar", [("HYUNDAI_IONIQ_9", True, False), ("HYUNDAI_IONIQ_9", False, True),
                                             ("TOYOTA_RAV4_TSS2", True, True), ("TESLA_MODEL_Y", True, True)])
def test_6_other_cars_never_run_it(name, long, radar):
  creep, n, why = stood(4.5, 46.0, cp=jf.car_params(name, long=long, radar=radar))
  stand(creep, n, 4.6)
  assert not creep.enabled and not creep.active and creep.reason == "off" and set(why) == {"off"}
