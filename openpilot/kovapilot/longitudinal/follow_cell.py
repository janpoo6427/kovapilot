"""KOVA kova_longsm3_1231 (janpoo 2026-12-31 23:05:20 message 1588196366163902517 '모든 판단을 검토하고 최종 결정만 물어봐' -> the parent's
decision 1588196963432529921 '정한 것' 2 - stage 3 of one standstill / launch / follow state): the follow cell, the one place the model
candidate (candidates[2] of the stock planner) is changed while we drive behind a lead or with none, with our own following candidates,
in the order the planner always ran them. Its lines, top to bottom in a frame:
  1. the lane change raise (#8, max) on the model value after comma's AccelBoost - lane_change_raise (the planner's
     update_lane_change_raise, called from the stock planner's KOVA line before the candidates are made);
  2. no lead: the free road raise (#6, max with AccelBoost's) - model_lines;
  3. a lead pulling away: the follow boost (#7, +) - model_lines;
  4. a slower lead far ahead: the early approach (#9, a candidate of its own - its numbers are the planner's update_approach) -
     lead_lines; the stopped SCC lead brake E1 and its release are not the cell's: they come in right after it, as before (the release
     reads the lowest candidate there) - lead_lines' e1;
  5. a stopped lead: the stand creep (#11) - the model's place swapped for the creep cap, the lead MPC raised to it, the glide A -
     lead_lines;
  6. following the lead off (#14): the model candidate apart from the others for the launch state's one place (launch_profile leaves
     it out there) - lead_go_apart.
The speed caps (#5) are candidates of their own, put in before the model lines, and stay in the minimum after them; the stock minimum
(longitudinal_planner.py) is as it was. Values, doors, thresholds, cars and the order are those of 35ad182d2 - moved here from the
planner addon (kovapilot/addon/longitudinal_planner.py), which keeps the names the stock planner, the replay and the tests call.
KOVA: '따라감' 칸 — 앞차 뒤·빈 길에서 모델 후보를 바꾸는 곳과 우리 따라감 후보를 한 파일에, 계획기가 늘 돌던 차례 그대로:
① 차로 변경 올림(max) ② 앞차 없음 — 빈 길 올림(max) ③ 앞차 있음 — 추종 가속(+) ④ 먼 앞차 일찍 줄임(후보 더함 · E1·풀림은 칸 밖 — 바로 뒤
그대로) ⑤ 서 있는 앞차 — 다가감(모델 자리 바꿈·MPC 올림·글라이드) ⑥ 따라 출발 — 모델 후보와 나머지 나눔(빼기는 출발 상태기 한 곳).
상한(#5)은 따로 후보로 min 에 그대로, 순정 min 그대로. 값·문·문턱·차 문·차례는 35ad182d2 그대로(옮김만 — 재생 바이트 같음).
"""
import numpy as np

from openpilot.kovapilot.config import upstream_v10  # KOVA kova_up10_1215: comma 1.0 behaviours we ask janpoo about
from openpilot.kovapilot.longitudinal import lane_change_speed as lcs
from openpilot.kovapilot.longitudinal import long_trace
from openpilot.kovapilot.longitudinal.free_accel import curve_ahead, hold_reasons
from openpilot.kovapilot.longitudinal.launch_profile import LeadGoInputs
from openpilot.kovapilot.longitudinal.stand_creep import GLIDE_EARLY_DECEL  # KOVA kova_gapstop3_1228
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalPlanSource


def _stock():
  from openpilot.selfdrive.controls.lib import longitudinal_planner as lp
  return lp


def lane_change_raise(p, v_ego, a_e2e):
  """Line 1 (#8): KOVA lane change speed, a higher target (LaneChangeSpeedPlan.floor): lift only the model candidate towards it, at
  most lcs.RAISE_ACCEL_MAX with the cruise jerk limits, while the model asks for at least lcs.RAISE_E2E_MIN. The other candidates (lead
  MPC, cruise, speed caps, approach) stay in the minimum. Released at the cruise jerk limit. p: the planner (its state as before).
  KOVA: ① 차로 변경 올림 — 모델 후보만 목표 쪽으로(max), 다른 후보는 min 에 그대로."""
  lp = _stock()  # the stock planner's names (read at the call)
  J_CRUISE_BP, J_CRUISE_VALS, get_cruise_accel = lp.J_CRUISE_BP, lp.J_CRUISE_VALS, lp.get_cruise_accel
  floor = p.lane_change_plan.floor if p.lane_change_plan is not None else None
  if floor is not None:
    prev = p.a_lane_change_raise if p.a_lane_change_raise is not None else p.output_a_target
    # KOVA kova_up10_1215 4부 (janpoo 12/16 09:20:35 '6. a', comma 1.0 #39589): from the predicted speed like the cruise candidate
    p.a_lane_change_raise = get_cruise_accel(floor, p.v_desired_filter.x, prev, p.output_a_target, p.dt, 0.0,
                                             lcs.RAISE_ACCEL_MAX)
  elif p.a_lane_change_raise is not None:
    p.a_lane_change_raise -= np.interp(v_ego, J_CRUISE_BP, J_CRUISE_VALS) * p.dt
    if p.a_lane_change_raise <= a_e2e:
      p.a_lane_change_raise = None
  if p.a_lane_change_raise is None or a_e2e < lcs.RAISE_E2E_MIN:
    return a_e2e
  return max(a_e2e, p.a_lane_change_raise)


def model_lines(p, sm, candidates, *, caps_enabled, curve_offset, a_e2e_model, output_a_target_e2e, output_should_stop_e2e,
                turn_ahead_m, v_ego, v_cruise, personality, nav_known, small_model=False):
  """Lines 2 and 3: the model candidate (candidates[2], put in as output_a_target_e2e - the model after AccelBoost and the lane change
  raise) with no lead (the free road raise, max) and behind a lead pulling away (the follow boost, +). Both run every frame on their own
  state, in this order (the free road raise holds behind a lead - its 'lead' reason -, the follow boost wants a radar lead).
  KOVA: ② 앞차 없음 — 빈 길 올림(max) → ③ 앞차 있음 — 추종 가속(+), 둘 다 장마다 이 차례(빈 길은 앞차면 'lead' 로 쉼, 추종은 레이더 앞차만)."""
  # Line 2 - no lead. KOVA: ② 앞차 없음 줄
  # KOVA: free road raise (kovapilot/longitudinal/free_accel.py, janpoo 2026-12-02): with no lead and the model only holding
  # its speed, lift the model candidate towards the set speed after 3 s, the same with or without navigation guidance
  # (kova_accelup_push_1207, janpoo 2026-12-07 decision 5 = A: nav_known is passed on but does not change the raise);
  # any hold reason keeps the model value at once.
  # The cruise candidate stays in the minimum, so the car never goes over the set speed.
  # KOVA kova_limitsync2_1203 (janpoo 12/03 23:45 '1. 넣자'): a recovery ramp back to the set speed (after a road limit,
  # speed camera or speed bump, while it lasts and while it is released) does not hold the raise; the ramp cap stays in the
  # minimum as the upper limit, so the car still climbs no faster than the ramp. Approaching and holding a cap hold it as before.
  # KOVA: 되돌아가기 램프 동안에는 빈 길 가속 올림을 쉬지 않는다(램프 상한은 그대로 위 한계).
  capped = ((p.a_speed_cap is not None and not p.speed_cap_recovery) or curve_offset < 0.0 or
            p.lane_change_plan is not None or p.a_lane_change_raise is not None)
  reasons = hold_reasons(a_e2e=a_e2e_model, should_stop_e2e=output_should_stop_e2e, model=sm['modelV2'],  # KOVA kova_up10_1215
                         radar_state=sm['radarState'], capped=capped, turn_ahead_m=turn_ahead_m, v_ego=v_ego,
                         standstill=sm['carState'].standstill)
  # KOVA kova_tesladecelimpl_1211 (janpoo 12/11 09:13:08 '2.A'): the free road raise (the acceleration side) stays off on Tesla.
  # KOVA: 빈 길 가속(가속 쪽)은 테슬라 0 그대로.
  # KOVA kova_id4smallraise_1227 (geniu 12/27): on a VW MEB while the small model drives, with AccelBoost too (0 there: the small
  # model's plan never runs ahead). KOVA: MEB 는 작은 모델이 몰 때만 켬(빅모델은 공식 그대로).
  # KOVA kova_freeraise_1231 (janpoo 12/31 07:52:04 'B', 08:19:38 'A'): on a Hyundai / Kia with AccelBoost on as well; the model
  # candidate is then the larger of AccelBoost's and the raise's (FreeRoadRaise.update max). Other cars as before.
  # KOVA: 현대·기아는 AccelBoost 켬에도 빈 길 올림 — 모델 후보는 둘 중 큰 값, 다른 차는 그대로.
  raise_enabled = caps_enabled and ((not p.kova_stock_plan and (not upstream_v10.ACCEL_BOOST or p.kova_hyundai_raise)) or
                                    (p.kova_small_raise and small_model))
  if p.kova_small_raise and small_model and curve_ahead(sm['modelV2'], v_ego, v_cruise):
    reasons += ("curve",)
  a_e2e_raised = p.free_raise.update(enabled=raise_enabled, reasons=reasons, a_e2e=output_a_target_e2e, v_ego=v_ego,
                                     v_cruise=v_cruise, personality=personality, nav_known=nav_known)
  if a_e2e_raised != output_a_target_e2e:
    candidates[2] = (a_e2e_raised, LongitudinalPlanSource.e2e, output_should_stop_e2e)
  # Line 3 - a lead pulling away. KOVA: ③ 앞차 있음 줄
  # KOVA kova_drive10_1216 (janpoo 12/16 20:03:52 '1 2 3 4 단계 모두 좀 추종 가속을 조금 올릴 필요'): while a radar lead pulls away
  # beyond the gap level's distance, the model candidate gets the gap level's bias and share (kovapilot/longitudinal/follow_boost.py);
  # the lead MPC and the cruise candidate stay in the minimum, the same holds as the free road raise (caps, curve, lane change).
  # KOVA: 앞차가 간격 밖에서 멀어질 때만 모델 후보에 칸별 덧붙임(앞차 MPC·크루즈는 최소값에 그대로).
  a_e2e_now = candidates[2][0]
  a_e2e_follow = p.follow_boost.update(enabled=caps_enabled and not p.kova_stock_plan, lead=sm['radarState'].leadOne, v_ego=v_ego,
                                       a_e2e=a_e2e_now, should_stop_e2e=output_should_stop_e2e, held=capped,
                                       personality=personality, t_follow_scale=p.kova_gap_scale,  # KOVA kova_gap70_1222
                                       stop_dist=p.kova_stop_distance)  # KOVA kova_stopscale_1222
  if a_e2e_follow != a_e2e_now:
    candidates[2] = (a_e2e_follow, LongitudinalPlanSource.e2e, output_should_stop_e2e)
  # KOVA kova_longsm1_1231: the model place's name (AccelBoost, lane change raise, free road raise, follow boost). KOVA: 모델 자리 이름
  if len(p.kova_trace_names) > 2:
    p.kova_trace_names[2] = long_trace.model_name(a_e2e_model, output_a_target_e2e, p.a_lane_change_raise, a_e2e_now, a_e2e_follow)


def lead_lines(p, sm, candidates, *, v_ego, personality, reset_state, a_prev, e1):
  """Lines 4 and 5: the early approach to a slower lead (its own candidate), then e1() - E1 and its release, not the cell's, in their
  place - then the stand creep behind a stopped lead (the model's place swapped, the lead MPC raised, the glide A).
  KOVA: ④ 먼 앞차 일찍 줄임 → (E1·풀림 — 칸 밖, 그 자리 그대로) → ⑤ 서 있는 앞차 뒤 다가감·글라이드."""
  # Line 4 - a slower lead far ahead. KOVA: ④ 먼 앞차 일찍 줄임
  # KOVA kova_teslalongimpl_1210: no early approach with the stock planner only. KOVA: 순정 계획기만이면 먼 앞차 일찍 줄임 0
  # KOVA kova_tesladecelimpl_1211: with openpilot longitudinal on Tesla too (kova_stock_decel). KOVA: 콤마 종방향이면 테슬라도 먼 앞차
  approach_enabled = p.CP.openpilotLongitudinalControl and not reset_state and not sm['controlsState'].forceDecel and not p.kova_stock_slowing
  a_approach = p.update_approach(sm['radarState'], v_ego, personality, a_prev, approach_enabled,
                                 min(c[0] for c in candidates))
  i_approach = None  # KOVA kova_creepgo4_1224: its place (gliding raises it too). KOVA: 먼 앞차 후보 자리
  if a_approach is not None:
    i_approach = len(candidates)
    candidates.append((a_approach, LongitudinalPlanSource.lead0, False))
    p.kova_trace_names.append('approach')  # KOVA kova_longsm1_1231

  e1()  # E1 and its release (the planner's _kova_e1): after the approach, before the creep, as before. KOVA: E1·풀림 그 자리

  # Line 5 - a stopped lead. KOVA: ⑤ 서 있는 앞차 뒤 다가감
  # KOVA kova_jamfix_1223 ② (janpoo 12/23 20:17:07 '2.A'): creeping, the model candidate (its stop too) is out of the minimum and the
  # creep cap in its place; the end ramp with the stop on until we stand. The others win as they are.
  # KOVA: 다가가는 동안 모델 후보(서라 포함)를 빼고 그 자리에 슬금 상한, 끝나면 서라 켴 끝 램프(다른 후보는 그대로 이김)
  p.kova_creep_model = None
  creep = p.kova_stand_creep
  if creep.active and creep.glide:
    # KOVA kova_creepgo4_1224 (janpoo 12/24 15:55:39 '자연스럽게 … 다시 가속했다 줄이는 그런거 없이', A): gliding in to the target, the lead MPC, the
    # model and the approach candidates are raised to the glide cap (max: never more braking than they ask, never over 0 while they
    # brake), their stop off; the others (cruise, the speed caps, E1 and its release) win as they are. KOVA: A — MPC·모델·먼 앞차
    # 후보를 A 감속까지만 덜 밟게(더 밟지 않음, 밟는 동안 0 위로 안 감, 서라 끔), 나머지(크루즈·상한·E1)는 그대로 이김
    p.kova_creep_model = candidates[2]
    trace_before = [(i, candidates[i]) for i in ((0, 2) if i_approach is None else (0, 2, i_approach))]  # KOVA kova_longsm1_1231: 계측(읽기만)
    for i in (0, 2) if i_approach is None else (0, 2, i_approach):
      a_i, source_i, _ = candidates[i]
      candidates[i] = (max(a_i, creep.cap), source_i, False)
    p.kova_trace_cleared = long_trace.raised_names(p.kova_trace_names, trace_before, candidates, 'glide')  # KOVA kova_longsm1_1231
    if creep.glide_short:
      # KOVA kova_gapstop3_1228 (janpoo 12/28 23:01:38 '그럼 더 일찍 조절하면 안되?', 23:16:07 '그냥 바로 하면 안되?'): a short glide started under
      # 12 km/h brakes as its cap while the others brake less, down to GLIDE_EARLY_DECEL at most (stand_creep.py). KOVA: 짧은 자리 A —
      # 앞 계획이 덜 밟는 동안 A 만큼 더(1.0 m/s² 까지)
      candidates.append((max(creep.cap, -GLIDE_EARLY_DECEL), LongitudinalPlanSource.lead0, False))
      p.kova_trace_names.append('glide_short')  # KOVA kova_longsm1_1231
  elif creep.active:
    p.kova_creep_model = candidates[2]
    trace_before = [(0, candidates[0]), (2, candidates[2])]  # KOVA kova_longsm1_1231: 계측(읽기만)
    candidates[2] = (creep.cap, LongitudinalPlanSource.lead0, False)
    # the lead MPC counts while it slows down (its 0.1 m/s^2 stop line under 0.3 m/s would hold the creep). KOVA: MPC 는 줄일 때만
    # KOVA kova_creepgo_1224 (janpoo 12/24 12:10:33 'B'): rolled in, its braking is left out too - it plans on from the last plan's
    # deceleration (the closed loop: about -0.4 and its stop under 0.3 m/s stood us 5.6 m behind the lead, test_creepgo_1224); the
    # creep cap brings us to the target, any end door brings it back in that frame. KOVA: 굴러 켠 동안은 MPC 감속도 뷘(앞 계획
    # 감속을 이어 가 -0.4·시속 1 km 밑 서라로 5.6 m 에 세움) — 다가감 상한이 목표까지, 끝 문이면 그 장 돌아옴
    a_mpc, source_mpc, _ = candidates[0]
    if a_mpc >= 0.0 or creep.rolled:
      candidates[0] = (max(a_mpc, creep.cap), source_mpc, False)
    p.kova_trace_cleared = long_trace.raised_names(p.kova_trace_names, trace_before, candidates, 'creep', always=(2,))  # KOVA kova_longsm1_1231
  elif creep.ending:
    candidates.append((creep.end_accel, LongitudinalPlanSource.lead0, True))
    p.kova_trace_names.append('creep_end')  # KOVA kova_longsm1_1231


def lead_go_apart(candidates, model, creep_model):
  """Line 6 (#14): the candidates apart for following the lead off (launch_profile's one place leaves the model candidate out):
  (model, others, others_low, lead_go, crept). model: the model candidate the launch state sees (candidates[2], or the MEB jam's);
  creep_model: the model candidate the stand creep took out this frame (None: not creeping) - creeping, following still sees the model
  candidate itself and the creep cap is one of the others.
  KOVA: ⑥ 따라 출발 — 모델 후보와 나머지(다가가는 동안엔 진짜 모델 후보를 봄, 슬금 상한은 나머지 후보)."""
  # KOVA kova_jamfix_1223 ②: creeping, following still sees the model candidate itself (the creep cap is one of the others)
  # KOVA: 다가가는 동안에도 따라 출발은 진짜 모델 후보를 봄(슬금 상한은 나머지 후보)
  crept = creep_model is not None
  if crept:  # KOVA kova_id4jam_1224: else `model` (candidates[2] on every car without the jam following)
    model = creep_model
  others = candidates[:2] + candidates[3:] + ([candidates[2]] if crept else [])
  others_low = min(others, key=lambda c: c[0])
  lead_go = LeadGoInputs(model[0], model[2], others_low[0], any(c[2] for c in others))
  return model, others, others_low, lead_go, crept
