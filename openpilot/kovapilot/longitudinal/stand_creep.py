"""Another lead stand: creep closer to the stopped lead (kova_jamfix_1223, janpoo 2026-12-23 20:17:07 message 1585254926878253118
'1. B 2.A ... standard 3m', 20:38:21 message 1585260272535216192 '가까움 2m 보통 2.5m 멂 3m 더멂 3.5m 해줘 / 달리다 서는 자리는 4.5m').

At a standstill behind a stopped lead the driving model says stop where it sees fit (log 00000853 12/23: 6.2 m in the middle,
4.1-9.4 m, the lead MPC wanting to go +0.19-+0.58 m/s^2 closer; kova_jamgo_1223 RESULT 2). Hyundai / Kia CAN-FD with openpilot
longitudinal and a radar (stop_go.stop_go_available, not CarParams.radarUnavailable) creep up to STAND_CREEP_TARGET_M of the gap
level while all of these hold:
- the launch state's allowed frame (launch_runtime.LaunchRuntime._allowed: engaged, longActive, Drive, no pedal, brake, brake
  hold or resume button) and no button event at all; our speed under CREEP_SPEED (3 km/h), the frame before kovaLeadGo 0;
- radarState.leadOne a radar lead (present, radar), standing (|vLead| under LEAD_STOPPED_SPEED) for LEAD_STOPPED_NS on the same
  track number (rolling in, kova_creepgo2_1224: |vLead| or |vLead - ROLL_LEAD_LAG_S x min(aEgo, 0)| under it - the radar sees a
  standing lead late by our deceleration's share, logs 0000085a 82 / 00000853 / 0000085a 36-37; kova_creepgo3_1224: rolling in, at
  least ROLL_LEAD_STANDING_SHARE of the frames of the last LEAD_STOPPED_NS and the frame itself standing - the radar's vLead jumps
  out of the band for a frame); the model lead
  (modelV2.leadsV3[0], prob over MODEL_LEAD_PROB) at most MODEL_RADAR_MATCH_M from it (its x minus
  RADAR_TO_CAMERA, as radard.py matches them); no hard brake restore (gap_scale.GapScale.restoring);
- to start: we stand (the first stop where the MPC or the model put us is as before) or (kova_creepgo_1224, B) we roll in to
  stop under CREEP_SPEED - the last plan under 0 or the model saying stop - with dRel at most the frame's MPC stop distance +
  ROLL_NEAR_M; dRel over the target + START_MARGIN_M, at most MAX_PER_STOP creeps since our speed last passed CREEP_SPEED; to go
  on: dRel over the target + END_MARGIN_M, the same track (standing as above; rolled in, with our deceleration's share taken out too,
  kova_creepgo2_1224), and we have not stood again since we moved in it.
Creeping: the planner leaves the model candidate (its stop too) out of the minimum (kovapilot/addon/longitudinal_planner.py) and
puts in the creep candidate (at most CREEP_ACCEL, rising at most CREEP_JERK, going to the speed sqrt(2 x CREEP_DECEL x the distance
left to the target + CREEP_AIM_M, CREEP_LOOKAHEAD_S ahead), at most CREEP_SPEED_AIM, over CREEP_SPEED_TAU); the lead MPC plans with
the target as its stop distance (long_mpc kova_stop_distance) and counts while it slows down (its 0.1 m/s^2 stop line under 0.3 m/s
would hold a creep of 1-2 m: it asks +0.08-+0.16 there; rolled in, its braking is left out too, kova_creepgo_1224); cruise, the
speed caps, the approach, E1 and its release win as they are.
The launch state's start (the 0.5 s standing release confirm, the go cap +0.3 until the wheels roll) is as for any start.
Gliding in (kova_creepgo4_1224, A): slowing down to stop (the last plan under 0 or the model saying stop) at CREEP_SPEED up to
GLIDE_SPEED behind the radar lead standing as for rolling in (the same rolled timer, its share and ROLL_LEAD_STANDING_SHARE), dRel
over the target + GLIDE_START_MARGIN_M and at most the frame's MPC stop distance + ROLL_NEAR_M + v^2 / (2 x GLIDE_FAR_DECEL), the
other start doors as for rolling in: from then on the plan stops at the target at once - no stand at the MPC's place first, no rolled
creep under CREEP_SPEED, never speeding up again. glide_accel(): to stop the distance left to the target + GLIDE_AIM_M (as it will
be GLIDE_LOOKAHEAD_S ahead at our speed) - an even deceleration down to GLIDE_TAIL_SPEED keeping the tail's
distance (GLIDE_TAIL_SPEED^2 / (2 x GLIDE_TAIL_DECEL)), at most twice the direct one (v^2 / (2 x the distance)), then the direct
one (about GLIDE_TAIL_DECEL: the stop without a jolt), at least GLIDE_TAIL_MIN; its cap starts at the last plan (under 0), rises at
most CREEP_RELEASE_JERK and goes down at most END_JERK. The planner raises the lead MPC, the model and the approach candidates to
the cap (max: never more braking than they ask, never over 0 while they brake), their stop off; cruise, the speed caps, E1 and its
release win as they are; the MPC keeps the frame's stop distance (the lead where it is, FCW as it is). It ends having stood
(standing under GLIDE_STOOD_SPEED or for
GLIDE_STOOD_S - 'reached': the stop after it as a rolled creep's first stand) or at the target moving ('reached'), else by the
rolled creep's end doors (the speed door at GLIDE_SPEED) with its ramp. It never starts under CREEP_SPEED - rolling in there as
before (the same bytes).
Rolling in (kova_creepgo_1224, B): no stand first - the creep cap starts at the last plan (also under END_ACCEL) and rises at
CREEP_RELEASE_JERK while under 0, at CREEP_JERK over it as after a stand, never under itself while under END_ACCEL (no step up
or down); the end, its ramp and the stop after it as below. A rolled creep that stands short ends ('stood again') and the creep
after a stand may run once more (MAX_PER_STOP). The creep after a stand is as before (the same bytes).
The end (any condition broken, also the radar lead gone): in that frame to the stopping side - the model candidate back and an
end ramp with the stop on (from min(the last plan, 0) down at END_JERK to END_ACCEL, never above the others) until we stand: no
step, never towards the set speed. A driver pedal, a button or disengaging (not allowed) end it at once with nothing of it.
The stop after it keeps the target as the MPC stop distance for that lead (through a radar dropout under HELD_LOST_NS or a new number
at the same place; following it off: back to the frame's stop distance over STOP_DISTANCE_BACK_NS once our speed passes CREEP_SPEED);
the lead-go evidences see the lead from where we stood (creep_travel_m, launch_profile.py) until our speed passes CREEP_SPEED.
Rolled in, the stop is the first stand: creep_travel_m counts from there (None before it, the stand frame as a stop anew), so the
evidences see the lead from where we first stood, as after any stop (kova_creepgo_1224).
Every other car: nothing (the same bytes).
KOVA: (kova_jamfix_1223, 장푸님 12/23 20:17:07 '1. B 2.A' · 20:38:21 '가까움 2m 보통 2.5m 멂 3m 더멂 3.5m / 달리다 서는 자리는 4.5m')
현대·기아 CAN-FD 콤마 종방향·레이더 차만 — 서 있는 레이더 앞차(0.25 m/s 밑 0.5초, 같은 번호)를 모델 앞차도 1.5 m 안에서(radard 와
같이 카메라↔레이더 1.52 m 빼고) 보고, 서 있거나 (kova_creepgo_1224 B) 서려고 줄이며(앞 계획 < 0 또는 모델 서라) 시속 3 km
밑이고 앞차가 그 장 MPC 멈춤 거리 + 3 m 안이며, dRel - 목표 > 1.0 m 면 모델 후보(서라 포함)를 빼고 시속 3 km·+0.3 m/s² 밑으로
슬금 다가가 단별 목표(가까움 2.0·보통 2.5·멂 3.0·더 멂 3.5 m)에 섬 · 하나라도 깨지면(레이더 앞차 없어짐 포함) 그 장에 서는 쪽(모델
후보 돌아옴 + 서라 켠 채 0 밑으로 내려가는 끝 램프, 설정 속도로 가속 0) · 페달·버튼·꺼짐은 곧바로 끝 · 한 정차 두 번까지 ·
달리다 처음 서는 자리(MPC 6 m x 배율)는 그대로 · 다른 차는 바이트 같음.
KOVA: (kova_creepgo_1224, 장푸님 12/24 12:10:33 'B 로 진행해줘') 굴러 켬은 서지 않고 이어 굴러 한 번에 섬 — 상한을 앞 계획 가속에서
계단 없이(0 밑 CREEP_RELEASE_JERK, 0 위 0.5 m/s³, -0.5 밑에서는 제 값 밑으로 안 내려감) 올림 · 굴러 켠 동안은 앞차 MPC 감속도 모델처럼 빼
(앞 계획 감속을 이어 가 시속 1 km 밑 서라로 세움 — 닫힌 고리) 다가감 상한이 목표까지 · 선 뒤 켬은 바이트 같음 ·
굴러 켠 정차의 creep_travel_m 은 그 정차에서 처음 선 장부터(그 전엔 없음 — 앞차가 서 있는데 떠난 것으로 셈 0) · 시속 3 km 넘는 감속·
끝 문·끝 램프 그대로.
KOVA: (kova_creepgo2_1224, 장푸님 12/24 13:37:57 글 1585516864484679874 '1.B') 굴러 켬 때만 '앞차 서 있음'(0.25 m/s 밑 0.5초)을
레이더 값 또는 레이더 늦음 몫(우리 감속 x ROLL_LEAD_LAG_S 0.25초)을 뺀 값 둘 중 하나로 봄(줄이는 동안 레이더가 서 있는 앞차를
-0.2~-0.36 m/s 로 봄 — 기록 82·0853·36·37) · 굴러 켠 다가감의 끝 문 '앞차 움직임'도 같은 둘 중 하나(브레이크 풀리는 동안 곧바로 끝나지
않게) · 선 뒤 켬·다른 차는 바이트 같음.
KOVA: (kova_creepgo3_1224, 장푸님 12/24 15:19:10 글 1585542333284487290 '3.B로 하고 로그를 다시 수집한 뒤 한번 더 수정하자') 굴러 켬의
'앞차 0.5초 서 있음'은 지난 0.5초 장 중 90 % 이상(20 Hz: 0.5초 안 10장 중 9장 — 띠 밖 1장까지)이 서 있고 그 장도 서 있으면 됨(같은
번호가 0.5초 내내, 놓침·번호 바뀜은 처음부터) · 띠 밖 장이 0.5초 안 2장 이상(이어서 둘 포함)이면 지금처럼 처음부터 셈 · 선 뒤 켬·
굴러 켠 뒤 끝 문·다른 차는 바이트 같음.
KOVA: (kova_creepgo4_1224, 장푸님 12/24 15:55:39 글 1585551516582809703 '근데 정차시에 자연스럽게멈췄으면 좋겠는데 속도를 줄이다가 다시
가속했다 줄이는 그런거 없이' → 부모 16:04:56 글 1585553850444812399 정할 것 A(추천), 16:40까지 답 없음 → A) 서 있는 앞차 확인되면
처음부터 단 목표 자리를 보고 한 번에 고르게 줄여 섬 — 서려고 줄이는 중(앞 계획 < 0 또는 모델 서라) 시속 3~20 km, 같은 번호 레이더 앞차가
굴러 켬과 같은 판단으로 서 있음(늦음 몫·90 %), 모델 앞차 1.5 m 안, 앞차 거리 - 목표 > 0.3 m, 앞차가 그 장 MPC 멈춤 거리 + 3 m +
v²/(2 x 0.8) 안이면 켬 · 감속 = 남은 거리(앞차 거리 - 목표 - 0.1 - 0.3초 x v)에서 시속 1.6 km 까지 고르게(끝 몫 0.45²/(2 x 0.2) m
남김, 바로 서는 감속의 2배까지), 그 밑은 바로 서는 감속 v²/(2 x 남은 거리)(약 0.2 — 서는 순간 꿀렁 없이), 최소 0.05 — 앞 계획에서 올림 3.0·
내림 1.0 m/s³ · 계획은 MPC·모델·먼 앞차 후보를 이 값까지만 덜 밟음(더 밟지 않음, 밟는 동안 0 위로 안 감, 서라 끔) · MPC 멈춤 거리·
FCW 는 진짜 앞차 그대로 · 서면 끝(시속 0 또는 0.25초 섬 — 그 뒤 굴러 켠 정차와 같음), 끝 문·램프는 굴러 켬과
같음(속도 문만 시속 20 km) · 시속 3 km 밑에서는 안 켬(굴러 켬·선 뒤 다가감 바이트 같음) · 다른 차 바이트 같음.
KOVA: (kova_stopsmooth_1228, 장푸님 12/28 09:47:08 글 1586908326292099213 '정1 B 에 C 더해서' → 부모 계획 09:51:21 글 1586909389728518346,
승인 10:48:37 글 1586923801562583114 '일단 계획대로 하자') 정1 B: A 서기 상한 오름(풀림) 3.0 → 1.0 m/s³(A 켜는 순간부터, 굴러 켬·다가감
그대로) · 정1 C: 남은 거리 0.7→0.3 m 사이 '고른 감속(바로의 2배까지)'에서 '바로'로 곧게 섞음(바닥 0.05 m 그대로) · 다른 차
바이트 같음.
KOVA: (kova_startsoft_1228, 장푸님 12/28 14:39:27 글 1586981891133808651 '1. A' = 부모 14:36 글 1586981173047861379 1.) ⓒ 선 뒤 다가감은
튀어도 한 번에 — 속도 끝 문은 시속 6 km(안전 문)만, 시속 3 km 넘으면 다가감 속도 겨냥(남은 거리에서 0.3 m/s² 로 서는 속도, 내림 1.0 m/s³·
바닥 -0.5 그대로)이 끌어내리고 앞차 거리 ≤ 목표 + 0.1 m + 지금 속도에서 끝 램프로 서는 거리면 다가감 안에서 끝 램프처럼 줄임('creep ramp' —
모델 후보 빠진 채, 끝은 목표 + 0.3 m 닿음) · 그 다가감과
끝 램프 동안은 시속 6 km 까지 정차가 이어짐(MPC 멈춤 거리 목표 그대로) · 시속 3 km 밑·굴러 켬·A·다른 차 바이트 같음.
KOVA: (kova_startsoft_1228 ⓐ, 같은 글) 선 뒤 다가감 출발 두 단 — 바퀴가 구를 때까지(시속 0.3 km) +0.15 까지만, 구르거나 요청이 0 위로 간 뒤
1초면 그 뒤 지금처럼 0.5 m/s³ 로 +0.3 까지(launch_profile.py 출발 묶음 두 단과 같은 숫자) · 굴러 켬·A·다른 차 바이트 같음.
KOVA: (kova_startsoft_1228 ⓑ, 같은 글) 선 뒤 다가감 끝 '앞차 움직임' = 같은 번호 앞차 자리(앞차 거리 + 켠 뒤 우리가 간 거리)가 켤 때보다
0.5 m 넘게(앞뒤) 움직임 — 레이더 속도로는 안 끝냄(튈 때 레이더 속도 흔들림) · 번호 바뀜·레이더 놓침·모델 앞차 떨어짐 등 다른 끝 문·굴러 켬·A·
다른 차 바이트 같음.
KOVA: (kova_stoptakeover2_1228, 장푸님 12/28 14:52:30 글 1586985174930034771 '3번은 얘기한데로 해줘') 정2(되돌림 중 A 이어 받기)·ⓓ(이어 받은 A 의
'앞차 움직임' 0.5초) 위 ⓔ — 이어 받은 A 의 끝만: 같은 번호 앞차 자리 1초 평균·바로 서는 감속 이상·확인 중 덜 밟지 않음·단 목표 겨냥·끝 최소
감속 0.075 · 이어 받지 않은 A·굴러 켬·다가감·다른 차 그대로.
KOVA: (kova_gapstop3_1228, 장푸님 12/28 23:01:38 글 1587108269057380353 '그럼 더 일찍 조절하면 안되?' · 23:16:07 글 1587111913332940954 '그냥 바로
하면 안되? 아침에 쓸수있게') 일찍 조절 — 시속 12 km 밑에서 켠 A 가 켤 때부터 앞 계획보다 더 밟길 바라면(짧은 자리): ① MPC·모델·먼 앞차가 A 보다
덜 밟는 동안 A 상한만큼 더 밟음(1.0 m/s² 까지 — 그보다 세게는 0, 그들이 더 밟으면 그대로) ② 켤 때 차가 계획보다 0.5 m/s² 넘게 덜 줄이고 있으면
(늦은 차) 그 A 동안 0.3초 앞 거리·속도를 지금 감속으로 봄(이미 줄이는 몫을 두 번 안 셈) · 그 밖 A·굴러 켬·다가감·이어 받은 A·다른 차 바이트 같음.
"""
from math import isfinite, sqrt

from openpilot.cereal import log
from openpilot.kovapilot.longitudinal.stop_go import GO_CAP_ACCEL, stop_go_available
from openpilot.kovapilot.longitudinal.launch_profile import GO_SOFT_ACCEL, GO_SOFT_MOVE_SPEED, GO_SOFT_WAIT_NS  # KOVA kova_startsoft_1228 ⓐ
from openpilot.kovapilot.longitudinal.stopped_scc_lead import RADAR_TO_CAMERA  # radard.py RADAR_TO_CAMERA (1.52 m)

Personality = log.LongitudinalPersonality

# KOVA kova_jamfix_1223 (janpoo 12/23 20:38:21 '가까움 2m 보통 2.5m 멂 3m 더멂 3.5m'): the stop distance behind a stopped lead after
# creeping, by gap level (the keys of gap_scale.GAP_SCALE). KOVA kova_gapstop_1228 (janpoo 12/28 20:04:28 message 1587063685174661181
# '차간 간격에 따른 정차시 앞차와의 간격을 조금 더 벌려야', 21:27:51 message 1587084666740154371 '1. A'): each level 1.0 m farther (2.0 / 2.5 /
# 3.0 / 3.5 -> 3.0 / 3.5 / 4.0 / 4.5) - the glide's start door and aim, the creep's start and end doors and the stand's stop distance
# move with it (creep_target); the MPC's stop distance while driving (longitudinal_planner kova_stop_distance) is not this.
# KOVA: 다가가 서는 거리 — 단마다 +1.0 m(가까움 3.0·보통 3.5·멂 4.0·더 멂 4.5 m, 옛 2.0·2.5·3.0·3.5), 달리다 서는 MPC 멈춤 거리는 그대로
STAND_CREEP_TARGET_M = {
  Personality.aggressive: 3.0,
  Personality.standard: 3.5,
  Personality.relaxed: 4.0,
  Personality.moreRelaxed: 4.5,
}
# KOVA kova_jamfix_1223 (janpoo 12/23 20:17:07 '2.A'): the numbers of the approved plan (parent 19:59 G-A). KOVA: 승인된 계획의 숫자
CREEP_SPEED = 3.0 / 3.6          # m/s: under it to creep, at most this while creeping. KOVA: 시속 3 km
CREEP_ACCEL = GO_CAP_ACCEL       # m/s^2 at most (stop_go's go cap, 0.3). KOVA: +0.3 밑(stopgo3 ② 와 같은 크기)
CREEP_JERK = 0.5                 # m/s^3 at most while the creep candidate rises. KOVA: 오름 0.5 m/s³(0.6초에 +0.3)
CREEP_SPEED_TAU = 1.0            # s: the creep candidate goes to its speed over this. KOVA: 속도 맞추는 시간
# KOVA kova_jamfix_1223: the creep candidate's own approach (the lead MPC alone asks only +0.08-+0.16 with 2 m to go and then stops
# on its 0.1 m/s^2 line - closed loop test, 20:5x): the speed sqrt(2 x CREEP_DECEL x the distance left to the target + CREEP_AIM_M,
# seen CREEP_LOOKAHEAD_S ahead), at most CREEP_SPEED_AIM. KOVA: 다가가기 후보의 속도 — 남은 거리로(앞차 MPC 혼자는 2 m 에서 +0.08~0.16)
CREEP_SPEED_AIM = 0.75           # m/s (under CREEP_SPEED with the actuator delay). KOVA: 시속 2.7 km 겨냥
CREEP_DECEL = 0.3                # m/s^2: the speed comes down as if braking at this to the target. KOVA: 목표까지 0.3 으로 서는 속도
CREEP_AIM_M = 0.1                # m: the speed aims at 0 this far short of the target (the end gate ends it before). KOVA: 목표 0.1 m 앞에서 0 겨냥
CREEP_LOOKAHEAD_S = 0.5          # s: the distance left as it will be after this (the actuator delay). KOVA: 0.5초 뒤 거리로
LEAD_STOPPED_SPEED = 0.25        # m/s |vLead| under it: the lead stands. KOVA: 앞차 서 있음
LEAD_STOPPED_NS = 500_000_000    # this long on the same track number. KOVA: 0.5초
MODEL_LEAD_PROB = 0.5            # the model lead counts over it (radard's lead_prob > .5). KOVA: 모델 앞차 확률
MODEL_RADAR_MATCH_M = 1.5        # m at most between the model lead (x - RADAR_TO_CAMERA) and dRel. KOVA: 모델↔레이더 1.5 m
STAND_DECIDE_NS = 3_000_000_000  # KOVA kova_drive0750_1229 D2: after this standing, a creep only when the lead moved on. KOVA: 3초 뒤엔 앞차 간 때만
STAND_LEAD_MOVED_M = 0.5  # KOVA kova_drive0750_1229 D2: the same number's dRel over the one at our stand by this. KOVA: 같은 번호 앞차 0.5 m 더 멂
START_MARGIN_M = 1.0             # m: dRel over the target + this to start. KOVA: 켬 문
END_MARGIN_M = 0.3               # m: at or under the target + this it ends. KOVA: 끝 문
MAX_PER_STOP = 2                 # creeps per stop (since our speed last passed CREEP_SPEED). KOVA: 한 정차 두 번까지
END_JERK = 1.0                   # m/s^3: the end ramp goes down at most this. KOVA: 끝 램프 내림
# KOVA kova_creepgo_1224 (janpoo 12/24 12:10:33 message 1585494869046984745 'B 로 진행해줘'): rolling in to stop near the standing
# lead the creep takes over without a stand first, from the last plan. CREEP_RELEASE_JERK of 1.5-3.0 by the closed loop (test_creepgo_1224,
# 30 km/h to a standing lead, four levels, a first order car lag of 0.3 / 0.5 s): with 0.5 s the speed low after the start was 0 (a
# stand) at 1.5-2.0, 0.07 m/s at 2.5 and 0.12-0.13 m/s at 3.0; with 0.3 s 0.31-0.36 m/s at 3.0. KOVA: 오름 1.5~3.0 중 닫힌 고리로
# 3.0 — 차 늦음 0.5초면 1.5·2.0 에서 섬, 2.5 에서 최저 0.07 m/s, 3.0 에서 0.12~0.13 m/s(0.3초면 0.31~0.36).
# KOVA: B — 시속 3 km 밑에서 서려고 줄이는 중이고 서 있는 앞차가 가까우면 서지 않고 이어 굴러 다가감
ROLL_NEAR_M = 3.0                # m: rolling in, dRel at most the frame's MPC stop distance + this. KOVA: 그 장 MPC 멈춤 거리 + 3 m 안
CREEP_RELEASE_JERK = 3.0         # m/s^3: a rolled creep's cap rises at most this while under 0. KOVA: 굴러 켬 상한 오름(0 밑)
# KOVA kova_creepgo2_1224 (janpoo 12/24 13:37:57 message 1585516864484679874 '1.B'): rolling in, the radar sees the standing lead
# late by our deceleration's share (logs 0000085a 82 / 00000853 / 0000085a 36-37: -0.2 to -0.36 m/s while we slow at -1.0 to -1.2;
# vLead against aEgo of the leads standing after we stood, kova_creepgo2_1224 RESULT); the lead counts as standing by its radar speed
# or with ROLL_LEAD_LAG_S x min(aEgo, 0) taken out. KOVA: 굴러 켬 때 레이더 늦음 몫(우리 감속 x 0.25초)을 뺀 값도 봄
ROLL_LEAD_LAG_S = 0.25           # s: rolling in, vLead - this x min(aEgo, 0) under LEAD_STOPPED_SPEED counts too. KOVA: 레이더 늦음 0.25초
# KOVA kova_creepgo3_1224 (janpoo 12/24 15:19:10 message 1585542333284487290 '3.B'): rolling in, the radar's vLead jumps out of the
# standing band for a frame now and then (log 00000853 12/23); the lead stands when, on the same track since its first standing frame
# LEAD_STOPPED_NS ago, at least this share of the frames newer than LEAD_STOPPED_NS stand and the frame itself stands - the planner's
# 20 Hz: 9 of those 10 frames (one out of the band at most); two out of the band within LEAD_STOPPED_NS (two in a row too) start it
# anew as before. KOVA: 굴러 켬 — 0.5초 안 장 중 90 % 이상(20 Hz 10장 중 9장, 띠 밖 1장까지)·그 장도 서 있음, 0.5초 안 띠 밖 2장부터 처음부터
ROLL_LEAD_STANDING_SHARE = 0.9   # rolling in, this share of the frames of the last LEAD_STOPPED_NS standing. KOVA: 굴러 켬 서 있음 장 몫 90 %
# KOVA kova_creepgo4_1224 (janpoo 12/24 15:55:39 message 1585551516582809703 '자연스럽게 … 다시 가속했다 줄이는 그런거 없이', the parent's
# 16:04:56 A, no answer by 16:40 -> A): slowing down behind a standing radar lead from GLIDE_SPEED the plan stops at the target at once
# (the closed loop of 2cac67857: the MPC's place 5.4-5.7 m at -1.0 to -1.2, the rolled creep under 3 km/h releasing it at 3.0 m/s^3 in
# 0.4 s, the speed low 0.1-1.6 km/h and up again to 2.4-2.75 km/h, kova_creepgo3chk_1224 RESULT 3-2). KOVA: A — 처음부터 단 목표에 한 번에
GLIDE_SPEED = 20.0 / 3.6         # m/s: under it (and at CREEP_SPEED or over) to start. KOVA: 시속 3~20 km 에서 켬
GLIDE_FAR_DECEL = 0.8            # m/s^2: dRel at most the frame's MPC stop + ROLL_NEAR_M + v^2 / (2 x this). KOVA: 켬 거리 상한
GLIDE_START_MARGIN_M = 0.3       # m: dRel over the target + this to start. KOVA: 켬 문(목표 + 0.3 m)
GLIDE_AIM_M = 0.1                # m: it aims this far behind the target. KOVA: 목표 0.1 m 뒤 겨냥
GLIDE_LOOKAHEAD_S = 0.3          # s: the distance left as it will be after this (the car's lag). KOVA: 0.3초 뒤 거리로
GLIDE_TAIL_SPEED = 0.45          # m/s: under it the tail (the stop without a jolt). KOVA: 시속 1.6 km 밑 끝
GLIDE_TAIL_DECEL = 0.2           # m/s^2: the tail's deceleration, its distance kept. KOVA: 끝 감속 0.2(그 거리 남김)
GLIDE_TAIL_MIN = 0.05            # m/s^2: at least this to stand. KOVA: 끝 최소 감속
GLIDE_STOOD_SPEED = 0.001        # m/s: standing and under it (or standing GLIDE_STOOD_S) it has stood. KOVA: 선 것 — 시속 0(또는 0.25초 섬)
GLIDE_STOOD_S = 0.25             # s: standing this long it has stood. KOVA: 0.25초
END_ACCEL = -0.5                 # m/s^2: the end ramp goes down to this. KOVA: 끝 램프 바닥
STOP_DISTANCE_BACK_NS = 2_000_000_000  # once our speed passes CREEP_SPEED the MPC stop distance goes back over this. KOVA: 2초에 되돌림
HELD_LOST_NS = 1_000_000_000  # the crept stop keeps its lead through a radar dropout this short. KOVA: 레이더 놓침 1초까지 같은 앞차
HELD_SAME_PLACE_M = 0.5       # m: a new track number this near the last distance is the same lead. KOVA: 번호 바뀜도 0.5 m 안이면 같은 앞차
# KOVA kova_stopsmooth_1228 (janpoo 12/28 09:47:08 message 1586908326292099213 '정1 B 에 C 더해서', the parent's plan 09:51:21 message
# 1586909389728518346, approved 10:48:37 message 1586923801562583114): gliding in, the plan let go of 0.25-0.46 m/s^2 in a few frames and
# braked again before the stand (log 00000869 07:41:56.9-59.2: -0.61 -> -0.15 -> -0.55 m/s^2 in 1.5 s, kova_stoptwitch_1228 RESULT 2-1).
# B: the glide's cap rises (lets go) at most GLIDE_RELEASE_JERK - also from its start (the last plan); the rolled creep's release
# (CREEP_RELEASE_JERK) and the creep after a stand (CREEP_JERK) stay. 1.0 of 0.5-1.0 by the closed loop (test_creepgo_1224 stop_drive,
# 72 scenes 30 / 20 / 10 km/h x four levels x the car's lag 0.15 / 0.35 / 0.45 s x the radar's 0 / 0.25 s, also on the radar's 0.1 m
# steps): the plan let go and braked again at most 0.11 / 0.15 m/s^2 (0.75: 0.16 / 0.19, 0.5: 1.13 - its slow release over-brakes and
# lets go late; 3.0 as before: 0.15 / 0.17), every scene at the target +0.11 to +0.15 m. KOVA: 정1 B — A 서기 상한 오름(풀림) 한도
# (A 켜는 순간부터) 1.0 m/s³ — 모의 72장면에서 풀렸다 다시 밟힘 가장 작음(0.75·0.5 는 더 큼), 굴러 켬·다가감은 그대로
GLIDE_RELEASE_JERK = 1.0        # m/s^3: gliding, the cap rises at most this. KOVA: A 풀림 1.0 m/s³(옛 3.0)
# C: glide_accel() blends the even deceleration (at most twice the direct one) into the direct one between GLIDE_BLEND_HIGH_M and
# GLIDE_BLEND_LOW_M left (it switched at the tail's distance, 0.506 m, halving it in a frame). The distance left counts at least
# GLIDE_LEFT_MIN_M as before: 0.2 m (the plan's) stood the closed loop's car of 0.15 s 0.0005-0.004 m past the target in 24 of the 72
# scenes and stopped it at -0.27 m/s^2 (-0.42 on the radar's steps) instead of -0.05 (test_creepgo4_1224) - the parent asks.
# KOVA: 정1 C — 남은 거리 0.7→0.3 m 사이 '2x바로'에서 '바로'로 고르게 섞음 · 남은 거리 바닥은 0.05 m 그대로(0.2 는 옛 시험
# 24칸에서 목표를 1~4 mm 넘고 서는 순간 -0.27 — 정할 것)
GLIDE_BLEND_HIGH_M = 0.7        # m left: over it the even deceleration as before. KOVA: 이 위는 고른 감속(바로의 2배까지) 그대로
GLIDE_BLEND_LOW_M = 0.3         # m left: under it the direct one as before; straight between. KOVA: 이 밑은 바로 서는 감속, 사이는 곧게 섞음
GLIDE_LEFT_MIN_M = 0.05         # m: the distance left counts at least this (as before). KOVA: 남은 거리 바닥 0.05 m(그대로)
# KOVA kova_startsoft_1228 (janpoo 12/28 14:39:27 message 1586981891133808651 '1. A', the parent's 14:36 message 1586981173047861379 1.):
# ⓒ the creep after a stand went 9.0 -> 6.0 -> 5.6 m in two or three goes (log 00000869 07:58:47, kova_stoptwitch_1228 RESULT 1): the
# car stood 0.6-0.8 s on +0.3 and let go to 1.9 km/h in 0.2 s, on to 4.0-4.2 km/h (kova_stopsmooth_1228 RESULT 0-2) - past the speed
# door (CREEP_SPEED), each jump ended it short. The creep after a stand ends by speed at CREEP_SAFE_SPEED only; over CREEP_SPEED its own
# speed aim brings it down as before (END_JERK, END_ACCEL) and once dRel is at most the target + CREEP_AIM_M + the end ramp's distance
# to stand from our speed (creep_stop_m) it ramps down as the end ramp inside the creep ('creep ramp': the model left out, the MPC at
# the target) until 'reached' or 'stood again' (ending there instead, the model back, stood the closed loop of log 00000869 #10 / #14
# from the stand 0.35-0.55 m short: 4.15-4.34 m behind 3.5); at the old door without the room to ramp in (the end ramp's distance + 0.5 s
# of our speed + END_MARGIN_M) it ends there as before ('speed'), and later only if even the end ramp from the last plan would stand
# past the target (a jump near it: 'stop distance', the model and the MPC brake); it and its end ramp keep the stop (the MPC at the target) up to
# CREEP_SAFE_SPEED. 6 km/h [arithmetic]: over the log's jumps (4.0-4.2 km/h - the end ramp stands from 4.2 km/h in 1.65 m) with room;
# from 6 km/h the ramp needs 3.19 m, more than a crept gap's room - there it hands over at once (the MPC and the model brake as they are).
# KOVA: ⓒ 선 뒤 다가감 속도 끝 문 = 시속 6 km(안전)만 — 시속 3 km 넘으면 속도 겨냥이 끌어내리고 앞차 거리 ≤ 목표 + 0.1 m + 끝 램프로 서는
# 거리면 다가감 안에서 끝 램프처럼 줄여 목표 + 0.3 m 에서 끝
# · 6 km [셈]: 기록 튐 4.0~4.2 km(끝 램프로 1.65 m)보다 위, 6 km 면 3.19 m — 그 위는 곧바로 MPC·모델에 넘김
CREEP_SAFE_SPEED = 6.0 / 3.6    # m/s: the creep after a stand ends by speed at it. KOVA: 선 뒤 다가감 안전 속도 문 시속 6 km
# KOVA kova_startsoft_1228 ⓑ (the same message): the creep after a stand ended as the radar read the standing lead at 0.26-0.34 m/s
# while we went (log 00000869 #7 / #12 / #13; the lead moved -0.16 to +0.16 m, kova_stoptwitch_1228 RESULT 3 and 5) and at -0.28 m/s as the
# car jumped (#10 07:48:45.41, aEgo +1.85). Its 'lead moves' is the same number's place moved over CREEP_LEAD_MOVE_M either way (dRel +
# our travel since it started - dRel then), not the radar speed; rolling in, gliding and the other doors as they are.
# KOVA: ⓑ 선 뒤 다가감 끝 '앞차 움직임' = 같은 번호 앞차 자리 0.5 m 넘게(앞뒤) — 레이더 속도로는 안 끝냄
CREEP_LEAD_MOVE_M = 0.5         # m: the lead's place moved this much ends the creep after a stand. KOVA: 앞차 자리 0.5 m
# KOVA kova_startsoft_1228 ⓒ: a jump that would pass CREEP_SAFE_SPEED within CREEP_JUMP_LOOK_S at its acceleration (carState.aEgo) ends
# at the old door as before (the simulated jump to 6 km/h in 0.2 s passed the old door two frames before the safe door: 0.2-0.4 m nearer
# than before). KOVA: 지금 가속으로 0.1초 안에 시속 6 km 를 넘을 튐은 옛 문(시속 3 km)에서 지금처럼 끝
CREEP_JUMP_LOOK_S = 0.1        # s (two planner frames). KOVA: 0.1초(두 장)
# KOVA kova_stopsmooth_1228 (janpoo 12/28 09:47:08 '정2 … 선행차를 보고 감속하고 정차하는 전체 구간이 자연스럽게 연결', the parent's plan
# 09:51:21): while the hard brake restore holds (gap_scale.GapScale.restoring) the glide may take over once the radar lead stands as for
# rolling in and the model sees it (until then the restore and the MPC brake as before) - only when the glide's deceleration of that
# frame (glide_accel to the target + GLIDE_AIM_M) is no more than the last plan's (never braking harder after it); taken over, the
# restore no longer ends it (every other end door as it is). KOVA: 정2 — 되돌림 중에도 앞차 0.5초 서 있음·모델 앞차 맞음이면 A 가 이어 받음(그 장 A 감속이
# 앞 계획 감속보다 센 건 안 받음 — 더 센 제동 우선), 이어 받은 A 는 'restore' 끝 안 씀.
# KOVA kova_stoptakeover_1228 (janpoo 12/28 13:10:16 message 1586959446838616075 '3. A' = the parent's 12:30 ③ A: 07:48 처럼 앞차가 아직
# 서는 중일 때 이어 받는 경우를 다시 맞춤), ⓓ: taken over in the restore, the glide's 'lead moves' end counts once the lead stays out of the
# standing band (as now: roll_lead_standing) for TAKEN_MOVE_NS on end - the takeover's own LEAD_STOPPED_NS. The radar read the standing
# lead at -0.5 to -0.6 m/s for 0.3-0.4 s while the car stopped (log 00000869 07:48:42.7-43.0, dRel 6.3-6.4 as it was) and ended the
# glide 1.6 m short of the target (the closed loop: 4.65-4.74 m, braking again 0.41-0.49 m/s^2, kova_stoptakeover_1228 RESULT 1).
# The other end doors (a button, the radar lead gone, another track, the model lead apart, the speed, kovaLeadGo, reached) and every
# glide not taken over end in that frame as they are. KOVA: 정2 ⓓ — 되돌림 중 이어 받은 A 의 '앞차 움직임' 끝은 띠 밖이 0.5초 이어질 때
# (기록 07:48:42.7~43.0 레이더가 서 있는 앞차를 -0.5~-0.6 m/s 로 0.3~0.4초 읽어 목표 1.6 m 앞에서 끊김), 다른 끝 문·이어 받지 않은 A 는 그대로
TAKEN_MOVE_NS = LEAD_STOPPED_NS  # 0.5 s out of the band. KOVA: 띠 밖 0.5초
# KOVA kova_stoptakeover2_1228 (janpoo 12/28 14:52:30 message 1586985174930034771 '3번은 얘기한데로 해줘' = the parent's 14:48 message
# 1586984257572569129 3.): a glide taken over in the restore stands at the target at once - its end evened out (ⓔ). In the closed loop
# of log 00000869 (#10 07:48:43 / #7 07:35:33, kova_stoptakeover2_1228 RESULT 1) it let go and braked again 0.12-0.24 m/s^2 before the
# stand from three things: (1) the radar's dRel steps of 0.1 m and the lead's place swinging +-0.1-0.15 m in 0.2-0.3 s while the
# recorded car moved (the frame's dRel straight into the deceleration 0.3-0.6 m before the target); (2) at the tail speed
# (GLIDE_TAIL_SPEED) the even deceleration went to 0 with 0.5-0.8 m still left, then the direct one braked again (0.06-0.10);
# (3) the lead's place moving 0.5 s before 'lead moves' ends it (ⓓ) let the cap go up first. So, taken over only: (1) the lead's
# place (our travel since the takeover + dRel, the same track) is the mean of the last TAKEN_POS_NS, never more than TAKEN_POS_MAX_M
# farther than the frame's dRel; (2) the deceleration asked is at least the direct one to stand at the aim from here (v^2 / 2 x
# the distance left); (3) out of the standing band (ⓓ's pending TAKEN_MOVE_NS) the cap does not go up. The doors (ⓓ's 0.5 s,
# reached on the frame's dRel, the others) and every glide not taken over as they are; the stronger candidates win as they are.
# KOVA: 정2 ⓔ — 되돌림 중 이어 받은 A 의 끝만 고르게: ① 같은 번호 앞차 자리(우리 간 거리 + dRel)를 1초 평균(그 장 dRel 보다 0.15 m 넘게 멀리는
# 안 봄) ② 바람 감속 ≥ 여기서 겨냥 자리에 바로 서는 감속(끝 속도 언저리에서 0 으로 꺼졌다 다시 밟던 것) ③ 앞차 움직임 확인 중(0.5초 전)엔 덜 밟지 않음
TAKEN_POS_NS = 1_000_000_000    # the lead's place averaged over this. KOVA: 앞차 자리 1초 평균
TAKEN_POS_MAX_M = 0.15          # m: the mean at most this farther than the frame's dRel. KOVA: 그 장보다 0.15 m 넘게 멀리 안 봄
# (4) taken over, it aims at the target itself (TAKEN_AIM_M; GLIDE_AIM_M 0.1 stood these stops 0.06-0.41 m past the target: the
# tail's floor and the car's lag end them short) and the tail's floor is TAKEN_TAIL_MIN - with A's 0.05 the car crawled under
# 0.5 km/h for 1-2 s at the end, long enough for the radar to read another object and end it into the end ramp (07:48:47.40, braking
# again 0.15-0.25 in 4 of the 8 #10 cases). 0.075 of 0.05-0.10 by that closed loop (#7 / #10 / #14, 24 cases): 0.07 braked again
# 0.150, 0.08 stood 0.001-0.002 m past the target + 0.3 m (#10, 2 of 8), 0.10 at 3.79-3.92 m; 0.075: #10 at 3.78-3.80 m, braking
# again at most 0.10. KOVA: ④ 이어 받은 A 만 겨냥 = 단 목표 그대로(옛 0.1 m 뒤 — 끝 바닥·차 늦음으로 0.06~0.41 m 덜 감)·끝 최소 감속 0.075
# (0.05 면 끝에 시속 0.5 km 밑으로 1~2초 기어 그 사이 레이더 번호 바뀜이 끝 램프를 부름 · 0.05~0.10 중 기록 닫힌 고리 24칸으로)
TAKEN_AIM_M = 0.0               # m behind the target it aims, taken over. KOVA: 이어 받은 A 겨냥 = 단 목표
TAKEN_TAIL_MIN = 0.075          # m/s^2 at least, taken over. KOVA: 이어 받은 A 끝 최소 감속
# KOVA kova_gapstop3_1228 (janpoo 12/28 23:01:38 message 1587108269057380353 '그럼 더 일찍 조절하면 안되?', 23:16:07 message 1587111913332940954
# '그냥 바로 하면 안되? 아침에 쓸수있게'): with each target 1.0 m farther (kova_gapstop_1228) a glide started at about 10 km/h on the farthest
# level has 1 m less room than before (it starts where it did: the lead standing 0.5 s) and asks more than the plan it starts from
# (the closed loop of log 00000869 #9 07:47:04 and test_creepgo4's 10 km/h scene, kova_gapstop3_1228 RESULT3 1-0): (1) the lead MPC let
# go (-0.86 -> -0.33) and the glide, never braking more than the others, could not hold it - we reached the target at 1.95 km/h and the
# end ramp's stop (-0.5) stood us 0.28 m past it; (2) behind a model braking hard already a late car (0.45 s) made the glide go down to
# -1.65 and its release (GLIDE_RELEASE_JERK) came too late - the car stood 0.9 m short at -0.49.
# A glide started under GLIDE_EARLY_SPEED asking more than the last plan (short - glide_short): (1) while the lead MPC, the model and the
# approach brake less than the glide cap, the plan brakes as the cap down to GLIDE_EARLY_DECEL (never more; when they brake more, as they
# are); (2) with the car still braking GLIDE_LATE_CAR_GAP less than the last plan at the start (a late car - glide_late) the distance and
# the speed left are seen GLIDE_LOOKAHEAD_S ahead at our acceleration (aEgo): the braking under way is not counted twice. Every other
# glide, the rolled creep, the creep after a stand and every other car as they are. KOVA: 일찍 조절 — 시속 12 km 밑에서 켠 A 가 짧은 자리면
# ① 앞 계획이 A 보다 덜 밟는 동안 A 만큼 더(1.0 m/s² 까지) ② 늦은 차(켤 때 계획보다 0.5 넘게 덜 줄임)면 0.3초 앞을 지금 감속으로
GLIDE_EARLY_SPEED = 12.0 / 3.6  # m/s: glides started under it (janpoo's '시속 10 km 쯤'). KOVA: 시속 12 km 밑에서 켠 A 만
GLIDE_EARLY_DECEL = 1.0         # m/s^2: the glide brakes more than the others down to this at most. KOVA: 더 밟는 몫 바닥
GLIDE_LATE_CAR_GAP = 0.5        # m/s^2: at the start the car braking this much less than the plan (a late car). KOVA: 늦은 차 문


def roll_lead_standing(v_lead: float, a_ego: float) -> bool:
  """KOVA kova_creepgo2_1224 (B): rolling in, the lead stands by its radar speed or with our deceleration's share taken out
  (vLead - ROLL_LEAD_LAG_S x min(aEgo, 0)), under LEAD_STOPPED_SPEED. KOVA: 레이더 값 또는 늦음 몫 뺀 값 둘 중 하나가 0.25 m/s 밑."""
  if not isfinite(v_lead):
    return False
  a = min(a_ego, 0.0) if isfinite(a_ego) else 0.0
  return abs(v_lead) < LEAD_STOPPED_SPEED or abs(v_lead - ROLL_LEAD_LAG_S * a) < LEAD_STOPPED_SPEED


def glide_accel(d_left: float, v_ego: float) -> float:
  """KOVA kova_creepgo4_1224 (A): to stop d_left ahead (the distance left to the target + GLIDE_AIM_M, GLIDE_LOOKAHEAD_S ahead) - over
  GLIDE_TAIL_SPEED an even deceleration to it keeping the tail's distance, at most twice the direct one; then the direct one v^2 / (2
  d_left) (about GLIDE_TAIL_DECEL); at least GLIDE_TAIL_MIN. KOVA: 시속 1.6 km 까지 고르게(끝 몫 남김), 그 밑은 바로 서는 감속(약 0.2).
  KOVA kova_stopsmooth_1228 (정1 C): over GLIDE_TAIL_SPEED the even one blends into the direct one straight from GLIDE_BLEND_HIGH_M down
  to GLIDE_BLEND_LOW_M left (it switched at the tail's distance in a frame, halving it), d_left at least GLIDE_LEFT_MIN_M (0.05 as
  before). KOVA: 남은 거리 0.7→0.3 m 사이 고르게 섞음 · 남은 거리 바닥 0.05 m 그대로."""
  v = max(v_ego, 0.0) if isfinite(v_ego) else 0.0
  direct = v * v / (2.0 * max(d_left, GLIDE_LEFT_MIN_M))
  keep = GLIDE_TAIL_SPEED ** 2 / (2.0 * GLIDE_TAIL_DECEL)
  a = direct
  if v > GLIDE_TAIL_SPEED:
    even = min((v * v - GLIDE_TAIL_SPEED ** 2) / (2.0 * max(d_left - keep, 0.05)), 2.0 * direct)
    w = min(max((d_left - GLIDE_BLEND_LOW_M) / (GLIDE_BLEND_HIGH_M - GLIDE_BLEND_LOW_M), 0.0), 1.0)
    a = direct + w * (even - direct)
  return float(-max(a, GLIDE_TAIL_MIN))


def creep_stop_m(v_ego: float, a_start: float) -> float:
  """KOVA kova_startsoft_1228 (ⓒ): the distance to stand from v_ego on the end ramp - from min(a_start, 0) down at END_JERK to
  END_ACCEL, then END_ACCEL. KOVA: 끝 램프(앞 계획 → -0.5, 1.0 m/s³)로 지금 속도에서 서는 거리."""
  v = max(v_ego, 0.0) if isfinite(v_ego) else 0.0
  a = max(min(a_start, 0.0), END_ACCEL) if isfinite(a_start) else 0.0
  t1 = (a - END_ACCEL) / END_JERK
  v1 = v + a * t1 - 0.5 * END_JERK * t1 * t1
  if v1 <= 0.0:
    t = (a + sqrt(a * a + 2.0 * END_JERK * v)) / END_JERK
    return float(v * t + 0.5 * a * t * t - END_JERK * t ** 3 / 6.0)
  return float(v * t1 + 0.5 * a * t1 * t1 - END_JERK * t1 ** 3 / 6.0 + v1 * v1 / (-2.0 * END_ACCEL))


def creep_target(personality) -> float | None:
  """The stop distance after creeping of the gap level (None: an unknown level, no creep). KOVA: 단별 목표."""
  return next((d for level, d in STAND_CREEP_TARGET_M.items() if personality == level), None)


def creep_car(CP) -> bool:
  """Hyundai / Kia CAN-FD with openpilot longitudinal (stop_go_available, stopgo3's) and a radar. KOVA: 현대·기아 CAN-FD 콤마 종방향·레이더."""
  return CP is not None and stop_go_available(CP) and not bool(getattr(CP, "radarUnavailable", True))


def model_matches(model_lead, d_rel: float) -> bool:
  """The model lead sees the radar lead: prob over MODEL_LEAD_PROB and its x - RADAR_TO_CAMERA (radard.py) within MODEL_RADAR_MATCH_M."""
  if model_lead is None or float(model_lead.prob) <= MODEL_LEAD_PROB or len(model_lead.x) == 0:
    return False
  x = float(model_lead.x[0]) - RADAR_TO_CAMERA
  return isfinite(x) and abs(x - d_rel) <= MODEL_RADAR_MATCH_M


class StandCreep:
  """One per planner (the module text). update() once a frame before the MPC; then `active` (creeping: the planner swaps the model
  candidate for `cap`), `ending` (the end ramp `end_accel` with the stop on), `stop_distance` (the MPC's, None: the frame's own) and
  `creep_travel_m` (for the launch state, None: no crept stop). `reason` is why it is not creeping (tests and the replay)."""
  def __init__(self, CP, dt: float):
    self.enabled = creep_car(CP)
    self.dt = dt
    # KOVA kova_creepgo3_1224 (③ B): frames out of the band allowed within LEAD_STOPPED_NS rolling in (20 Hz: 1). KOVA: 띠 밖 허용 장 수
    self.roll_out_max = int((1.0 - ROLL_LEAD_STANDING_SHARE) * round(LEAD_STOPPED_NS / (dt * 1e9)) + 1e-6)
    self.count = 0
    self._off()

  def _off(self) -> None:
    self.active = self.ending = False
    self.cap = 0.0
    self.end_accel = 0.0
    self.track: int | None = None
    self.target: float | None = None
    self.moved = False
    self.stop_distance: float | None = None
    self.creep_travel_m: float | None = None
    self.travel = 0.0
    self.in_stop = False
    self.held_track: int | None = None
    self.held_d: float | None = None
    self.held_lost_since: int | None = None
    self.back_since: int | None = None
    self.lead_stopped_since: int | None = None
    self.lead_stopped_track: int | None = None
    # KOVA kova_creepgo2_1224 (B): the same for rolling in (roll_lead_standing). KOVA: 굴러 켬용 앞차 서 있음(늦음 몫 뺀 값도)
    self.roll_stopped_since: int | None = None
    self.roll_stopped_track: int | None = None
    self.roll_out: list[int] = []  # KOVA kova_creepgo3_1224: the frames out of the band of this run (ns). KOVA: 띠 밖 장 시각
    # KOVA kova_creepgo_1224 (B): rolled in (the creep or the last one), its cap still rising from the last plan under 0, the stop has
    # stood (a rolled stop: not yet). KOVA: 굴러 켬·앞 계획에서 올리는 중·이 정차에서 섬
    self.rolled = self.release = False
    self.stood = True
    self.glide = False  # KOVA kova_creepgo4_1224 (A): gliding in to the target. KOVA: 처음부터 단 목표에 섬(켜진 동안)
    self.glide_still = 0
    # KOVA kova_gapstop3_1228: a short glide started under GLIDE_EARLY_SPEED, a late car. KOVA: 시속 12 km 밑 짧은 자리 A · 늦은 차
    self.glide_short = self.glide_late = False
    # KOVA kova_startsoft_1228 ⓐ: the creep after a stand asks at most GO_SOFT_ACCEL until the wheels roll or GO_SOFT_WAIT_NS of a
    # request over 0 (since: its first frame). KOVA: 선 뒤 다가감 두 단 — 구를 때까지 +0.15(요청이 0 위로 간 때부터 1초까지)
    self.soft = False
    self.soft_since: int | None = None
    # KOVA kova_startsoft_1228 ⓑ: the creep after a stand - dRel as it started and our travel since. KOVA: 켤 때 앞차 거리·켠 뒤 간 거리
    self.creep_d0: float | None = None
    self.creep_x = 0.0
    # KOVA kova_startsoft_1228 ⓒ: the creep after a stand ramping down as the end ramp (its cap). KOVA: 다가감 안 끝 램프(그 값)
    self.ramp, self.ramp_cap, self.over = False, 0.0, False
    # KOVA kova_stopsmooth_1228 (정2): the glide took over while the restore held (the restore does not end it). KOVA: 되돌림 중 이어 받은 A
    self.glide_taken = False
    self.taken_moving_since: int | None = None  # KOVA kova_stoptakeover_1228 (정2 ⓓ): out of the band since. KOVA: 띠 밖 시작
    # KOVA kova_stoptakeover2_1228 (정2 ⓔ): taken over, our travel since and the lead's places (ns, m). KOVA: 이어 받은 뒤 간 거리·앞차 자리
    self.taken_travel = 0.0
    self.taken_pos: list[tuple[int, float]] = []
    self.reason = "off"

  def _lead_in_place(self, lead) -> bool:
    """KOVA kova_startsoft_1228 ⓑ: the creep after a stand - the same number's place (dRel + our travel since it started) within
    CREEP_LEAD_MOVE_M of where it was then. KOVA: 선 뒤 다가감 — 앞차 자리(앞차 거리 + 켠 뒤 간 거리)가 켤 때 자리에서 0.5 m 안."""
    d = float(lead.dRel)
    return self.creep_d0 is not None and isfinite(d) and abs(d + self.creep_x - self.creep_d0) <= CREEP_LEAD_MOVE_M

  def _lead_standing(self, lead, now_ns: int) -> bool:
    if not (lead.present and lead.radar and isfinite(lead.vLead) and abs(lead.vLead) < LEAD_STOPPED_SPEED):
      self.lead_stopped_since = self.lead_stopped_track = None
      return False
    if self.lead_stopped_track != lead.radarTrackId or self.lead_stopped_since is None:
      self.lead_stopped_since, self.lead_stopped_track = now_ns, lead.radarTrackId
    return now_ns - self.lead_stopped_since >= LEAD_STOPPED_NS

  def _lead_standing_rolled(self, lead, a_ego: float, now_ns: int) -> bool:
    """KOVA kova_creepgo2_1224 (B): as _lead_standing with roll_lead_standing (our deceleration's share out too), its own timer.
    kova_creepgo3_1224 (③ B): on the same track a frame out of the band does not start it anew while those within LEAD_STOPPED_NS stay
    at most roll_out_max (ROLL_LEAD_STANDING_SHARE standing); that frame itself is not standing; no radar lead or another number: anew.
    KOVA: 같은 번호에서 0.5초 안 띠 밖 장이 roll_out_max(20 Hz 1장)까지면 처음부터 다시 세지 않음 — 그 장은 서 있음 아님"""
    if not (lead.present and lead.radar):
      self.roll_stopped_since = self.roll_stopped_track = None
      self.roll_out = []
      return False
    standing = roll_lead_standing(float(lead.vLead), a_ego)
    if self.roll_stopped_since is not None and self.roll_stopped_track == lead.radarTrackId:
      self.roll_out = [t for t in self.roll_out if now_ns - t < LEAD_STOPPED_NS]  # KOVA: 0.5초 안 띠 밖 장만
      if not standing:
        self.roll_out.append(now_ns)
        if len(self.roll_out) > self.roll_out_max:
          self.roll_stopped_since = self.roll_stopped_track = None
          self.roll_out = []
        return False
      return now_ns - self.roll_stopped_since >= LEAD_STOPPED_NS
    self.roll_out = []
    if not standing:
      self.roll_stopped_since = self.roll_stopped_track = None
      return False
    self.roll_stopped_since, self.roll_stopped_track = now_ns, lead.radarTrackId
    return now_ns - self.roll_stopped_since >= LEAD_STOPPED_NS

  @staticmethod
  def _rolling_in(sm, lead, a_prev: float, normal_stop_distance: float) -> bool:
    """KOVA kova_creepgo_1224 (B): slowing down to stop (the last plan under 0 or the model saying stop) with the radar lead at most
    the frame's MPC stop distance + ROLL_NEAR_M away. KOVA: 서려고 줄이는 중(앞 계획 < 0 또는 모델 서라) + 앞차 가까움."""
    if not (lead.present and lead.radar and isfinite(lead.dRel) and isfinite(normal_stop_distance) and
            float(lead.dRel) <= normal_stop_distance + ROLL_NEAR_M):
      return False
    if isfinite(a_prev) and a_prev < 0.0:
      return True
    return bool(getattr(getattr(sm["modelV2"], "action", None), "shouldStop", False))

  def _glide_start(self, sm, lead, *, standing: bool, v_ego: float, target, buttons: bool, lead_go_state: int, restoring: bool,
                   a_prev: float, normal_stop_distance: float, standing_lead_rolled: bool, matches: bool) -> bool:
    """KOVA kova_creepgo4_1224 (A): slowing down to stop at CREEP_SPEED up to GLIDE_SPEED behind the radar lead standing as for rolling in,
    the model lead on it, dRel over the target + GLIDE_START_MARGIN_M and at most the frame's MPC stop + ROLL_NEAR_M + v^2 / (2 x
    GLIDE_FAR_DECEL), no button, kovaLeadGo 0, no restore. KOVA: A 켬 문 — 시속 3~20 km·굴러 켬과 같은 서 있음·거리·허용.
    KOVA kova_stopsmooth_1228 (정2): while the restore holds, too - only when the glide's deceleration of this frame (glide_accel to the
    target + GLIDE_AIM_M) is no more than the last plan's (a_prev); every other door as it is. KOVA: 되돌림 중에도 — 그 장 A 감속 ≤ 앞 계획 감속일 때만."""
    if target is None or standing or not (CREEP_SPEED <= v_ego < GLIDE_SPEED) or buttons or lead_go_state != 0:
      return False
    if not (lead.present and lead.radar and isfinite(lead.dRel) and isfinite(normal_stop_distance) and standing_lead_rolled and matches):
      return False
    d = float(lead.dRel)
    if not (target + GLIDE_START_MARGIN_M < d <= normal_stop_distance + ROLL_NEAR_M + v_ego ** 2 / (2.0 * GLIDE_FAR_DECEL)):
      return False
    if self.count >= MAX_PER_STOP:
      return False
    if restoring:
      # KOVA kova_stopsmooth_1228 (정2): the stronger braking first - take over only if the glide asks no more than the last plan
      # KOVA: 더 센 제동 우선 — A 가 앞 계획보다 더 밟아야 하면 이어 받지 않음
      left = d - (target + GLIDE_AIM_M) - max(v_ego, 0.0) * GLIDE_LOOKAHEAD_S
      return isfinite(a_prev) and a_prev < 0.0 and glide_accel(left, v_ego) >= a_prev
    if isfinite(a_prev) and a_prev < 0.0:
      return True
    return bool(getattr(getattr(sm["modelV2"], "action", None), "shouldStop", False))

  def _lead_moves(self, lead, a_ego: float, now_ns: int) -> bool:
    """The 'lead moves' end door: out of the standing band (rolled in, its share out too). KOVA kova_stoptakeover_1228 (정2 ⓓ): a glide
    taken over in the restore, out of the band TAKEN_MOVE_NS on end. KOVA: 앞차 움직임 끝 — 이어 받은 A 만 띠 밖 0.5초 이어지면.
    KOVA kova_startsoft_1228 ⓑ (kova_startsoftb_1228, janpoo 12/28 17:18:28 '추천대로진행해'): after a stand, the same number's place
    moved over CREEP_LEAD_MOVE_M (_lead_in_place), not the radar speed. KOVA: 선 뒤 다가감은 같은 번호 앞차 자리 0.5 m."""
    moving = not (roll_lead_standing(float(lead.vLead), a_ego) if self.rolled else
                  self._lead_in_place(lead))  # KOVA kova_startsoft_1228 ⓑ: after a stand the same number's place. KOVA: 선 뒤는 앞차 자리
    if not self.glide:  # KOVA kova_drive0750_1229 C1: every glide waits TAKEN_MOVE_NS out of the band (was taken over only)
      return moving
    if not moving:
      self.taken_moving_since = None
      return False
    if self.taken_moving_since is None:
      self.taken_moving_since = now_ns
    return now_ns - self.taken_moving_since >= TAKEN_MOVE_NS

  def _taken_d(self, lead, v_ego: float, now_ns: int) -> float:
    """KOVA kova_stoptakeover2_1228 (정2 ⓔ): a glide taken over - the lead's place (our travel since the takeover + dRel) averaged
    over TAKEN_POS_NS, as a distance from here never more than TAKEN_POS_MAX_M over the frame's dRel. KOVA: 앞차 자리 1초 평균의 거리."""
    self.taken_travel += max(v_ego, 0.0) * self.dt
    self.taken_pos = [(t, p) for t, p in self.taken_pos if now_ns - t < TAKEN_POS_NS] + [(now_ns, self.taken_travel + float(lead.dRel))]
    mean = sum(p for _, p in self.taken_pos) / len(self.taken_pos)
    return float(min(mean - self.taken_travel, float(lead.dRel) + TAKEN_POS_MAX_M))

  def update(self, sm, *, allowed: bool, standing: bool, v_ego: float, personality, lead_go_state: int, restoring: bool,
             a_prev: float, normal_stop_distance: float, now_ns: int) -> None:
    """KOVA: 그 장 다가가기 판단(MPC 앞) — 켬·이어 감·끝·끝 램프·MPC 멈춤 거리·출발 증거용 간 거리."""
    if not self.enabled:
      return
    if not allowed or not isfinite(v_ego):
      self._off()  # the count stays: a brake press in the same stop does not give two more. KOVA: 같은 정차 횟수는 그대로
      self.reason = "not allowed"
      return
    if v_ego > CREEP_SPEED and not self.active and not self.ending:
      self.count = 0  # the stop is over. KOVA: 시속 3 km 넘음 = 정차 끝
    lead = sm["radarState"].leadOne
    model_leads = sm["modelV2"].leadsV3
    model_lead = model_leads[0] if len(model_leads) > 0 else None
    target = creep_target(personality)
    standing_lead = self._lead_standing(lead, now_ns)
    a_ego = float(getattr(sm["carState"], "aEgo", 0.0))  # KOVA kova_creepgo2_1224: our acceleration (carState.aEgo)
    standing_lead_rolled = self._lead_standing_rolled(lead, a_ego, now_ns)
    same = self.track is not None and lead.present and lead.radar and lead.radarTrackId == self.track
    matches = lead.present and model_matches(model_lead, float(lead.dRel))
    buttons = len(sm["carState"].buttonEvents) > 0
    first_start = False
    if standing:  # KOVA kova_drive0750_1229 D2: since when we stand and where the lead was then
      if getattr(self, 'kova_stand_since_ns', None) is None:
        self.kova_stand_since_ns = now_ns
        self.kova_stand_lead = (int(lead.radarTrackId), float(lead.dRel)) if (lead.present and lead.radar) else None
    else:
      self.kova_stand_since_ns = None
      self.kova_stand_lead = None

    if self.active:
      why = None
      self.glide_still = self.glide_still + 1 if (self.glide and standing) else 0  # KOVA kova_creepgo4_1224: frames standing gliding
      if buttons:
        why = "button"
      elif not (lead.present and lead.radar):
        why = "radar lead gone"
      elif not same:
        why = "another track"
      elif self._lead_moves(lead, a_ego, now_ns):  # KOVA kova_creepgo2_1224: rolled in, its share out too; kova_stoptakeover_1228 (정2 ⓓ)
        why = "lead moves"
      elif not matches:
        why = "model lead apart"
      elif v_ego >= (GLIDE_SPEED if self.glide else CREEP_SPEED if self.rolled else CREEP_SAFE_SPEED):  # KOVA kova_creepgo4_1224:
        why = "speed"  # gliding, at GLIDE_SPEED; KOVA kova_startsoft_1228 ⓒ: after a stand at CREEP_SAFE_SPEED. KOVA: 선 뒤는 시속 6 km
      elif (not self.rolled and not self.over and v_ego >= CREEP_SPEED and  # KOVA kova_startsoft_1228 ⓒ: at the old door without the
            (v_ego + max(a_ego, 0.0) * CREEP_JUMP_LOOK_S >= CREEP_SAFE_SPEED or  # room to ramp in or past the safe door within 0.1 s
             float(lead.dRel) - self.target < creep_stop_m(v_ego, a_prev) + max(v_ego, 0.0) * CREEP_LOOKAHEAD_S + END_MARGIN_M)):
        why = "speed"  # (the end ramp's distance, 0.5 s of our speed and 0.3 m): as before. KOVA: 여유 없거나 0.1초 뒤 6 km 넘으면 옛 문
      elif (not self.rolled and self.over and v_ego >= CREEP_SPEED and  # KOVA kova_startsoft_1228 ⓒ: even the end ramp from the last plan
            float(lead.dRel) < self.target + creep_stop_m(v_ego, a_prev)):  # stands past the target - hands over (the model and the MPC brake)
        why = "stop distance"  # KOVA: 끝 램프로도 목표를 넘어 설 때만 끝(모델·MPC 가 밟음)
      elif lead_go_state != 0:
        why = "lead go"
      elif restoring and not self.glide_taken:  # KOVA kova_stopsmooth_1228 (정2): taken over in the restore, not this end
        why = "restore"
      elif (((standing and (abs(v_ego) < GLIDE_STOOD_SPEED or self.glide_still * self.dt >= GLIDE_STOOD_S - 1e-9)) or  # KOVA kova_creepgo4_1224:
             float(lead.dRel) <= self.target) if self.glide else float(lead.dRel) <= self.target + END_MARGIN_M):  # gliding, stood or at it
        why = "reached"
      elif self.moved and standing and not self.glide:  # KOVA kova_creepgo4_1224: gliding, the stood door above
        why = "stood again"
      if why is None and self.glide:
        # KOVA kova_creepgo4_1224 (A): the even deceleration to the target, from the last plan up at most CREEP_RELEASE_JERK and down at most
        # END_JERK, never over 0. KOVA: 단 목표까지 고른 감속 — 올림 3.0·내림 1.0 m/s³, 0 위로 안 감
        # KOVA kova_stopsmooth_1228 (정1 B): up at most GLIDE_RELEASE_JERK. KOVA: 올림(풀림) GLIDE_RELEASE_JERK 까지
        # KOVA kova_stoptakeover2_1228 (정2 ⓔ): taken over, the lead's averaged place, at least the direct deceleration and no letting
        # go while the lead's moving is pending. KOVA: 이어 받은 A 만 — 앞차 자리 1초 평균·바로 서는 감속 이상·확인 중 덜 밟지 않음
        d_glide = self._taken_d(lead, v_ego, now_ns) if self.glide_taken else float(lead.dRel)
        if self.glide_late:
          # KOVA kova_gapstop3_1228 (2): a late car - the distance and the speed left GLIDE_LOOKAHEAD_S ahead at our acceleration (aEgo).
          # KOVA: 늦은 차 — 0.3초 앞 남은 거리·속도를 지금 감속으로
          a_now, v_now, look = (min(a_ego, 0.0) if isfinite(a_ego) else 0.0), max(v_ego, 0.0), GLIDE_LOOKAHEAD_S
          if a_now < 0.0 and v_now + a_now * look <= 0.0:
            v_look, travel = 0.0, v_now * v_now / (-2.0 * a_now)
          else:
            v_look, travel = v_now + a_now * look, v_now * look + 0.5 * a_now * look * look
          left = d_glide - (self.target + GLIDE_AIM_M) - travel
          want = glide_accel(left, v_look)
        else:
          left = d_glide - (self.target + (TAKEN_AIM_M if self.glide_taken else GLIDE_AIM_M)) - max(v_ego, 0.0) * GLIDE_LOOKAHEAD_S
          want = glide_accel(left, v_ego)
        rise = self.cap + GLIDE_RELEASE_JERK * self.dt
        if self.glide_taken:
          want = min(want, -max(max(v_ego, 0.0) ** 2 / (2.0 * max(left, GLIDE_LEFT_MIN_M)), TAKEN_TAIL_MIN))
          rise = self.cap if self.taken_moving_since is not None else rise
        elif self.taken_moving_since is not None:  # KOVA kova_drive0750_1229 C1: no letting go while the lead's moving is pending
          rise = self.cap
        self.cap = float(min(0.0, max(self.cap - END_JERK * self.dt, min(want, rise))))
        self.reason = "gliding"
      elif why is None:
        self.moved = self.moved or v_ego >= 0.3
        self.creep_x += max(v_ego, 0.0) * self.dt  # KOVA kova_startsoft_1228 ⓑ: our travel since it started. KOVA: 켠 뒤 간 거리
        left = float(lead.dRel) - (self.target + CREEP_AIM_M) - max(v_ego, 0.0) * CREEP_LOOKAHEAD_S
        v_aim = min(CREEP_SPEED_AIM, sqrt(2.0 * CREEP_DECEL * max(left, 0.0)))
        want = (v_aim - v_ego) / CREEP_SPEED_TAU
        if self.release:
          # KOVA kova_creepgo_1224 (B): rolled in, from the last plan up to 0 at CREEP_RELEASE_JERK, never under itself while under
          # END_ACCEL (no step); over 0 as after a stand. KOVA: 굴러 켬 — 0 까지 CREEP_RELEASE_JERK, -0.5 밑에서는 안 내려감
          self.cap = float(max(min(END_ACCEL, self.cap),
                               min(max(want, self.cap - END_JERK * self.dt), self.cap + CREEP_RELEASE_JERK * self.dt, 0.0)))
          self.release = self.cap < 0.0
        else:
          self.cap = float(min(CREEP_ACCEL, max(END_ACCEL, min(max(want, self.cap - END_JERK * self.dt), self.cap + CREEP_JERK * self.dt))))
        if self.soft:
          # KOVA kova_startsoft_1228 ⓐ: standing, at most GO_SOFT_ACCEL until the wheels roll (GO_SOFT_MOVE_SPEED) or GO_SOFT_WAIT_NS of
          # the plan over 0; then from there at CREEP_JERK to CREEP_ACCEL as before. KOVA: 구를 때까지(또는 요청 1초) +0.15, 그 뒤 지금처럼
          if v_ego > GO_SOFT_MOVE_SPEED:
            self.soft = False
          else:
            if self.soft_since is None and isfinite(a_prev) and a_prev > 0.0:
              self.soft_since = now_ns
            if self.soft_since is not None and now_ns - self.soft_since >= GO_SOFT_WAIT_NS:
              self.soft = False
          if self.soft:
            self.cap = float(min(self.cap, GO_SOFT_ACCEL))
        self.reason = "creeping"
        if not self.rolled and v_ego >= CREEP_SPEED:
          self.over = True  # KOVA kova_startsoft_1228 ⓒ: past the old door with the room to go on. KOVA: 옛 문 넘어 이어 감
        if not self.rolled and (self.ramp or (v_ego >= CREEP_SPEED and
                                              float(lead.dRel) <= self.target + CREEP_AIM_M + creep_stop_m(v_ego, a_prev))):
          # KOVA kova_startsoft_1228 ⓒ: over the old door where the end ramp stands at the target + CREEP_AIM_M (where its speed aims), the
          # creep ramps down as the end ramp (from min(the last plan, 0) at END_JERK to END_ACCEL, never up) - it goes on (the model out, the
          # MPC at the target) until a door ends it ('reached', 'stood again'). KOVA: 3 km 넘어 목표 + 0.1 m + 끝 램프 거리면 다가감 안 끝 램프
          self.ramp_cap = float(max(END_ACCEL, (self.ramp_cap if self.ramp else min(a_prev, 0.0)) - END_JERK * self.dt))
          self.ramp = True
          self.cap = float(min(self.cap, self.ramp_cap))
          self.reason = "creep ramp"
      else:
        self.active = False
        self.reason = "end: " + why
        if buttons:
          self.ending = False
        elif not standing:
          self.ending = True
          self.end_accel = float(min(a_prev, 0.0))
        if self.glide and standing and why == "reached" and lead.present and lead.radar:
          # KOVA kova_creepgo4_1224 (A): stood at the end, the stop after it as a rolled creep's first stand (this frame a stop anew)
          # KOVA: 서서 끝 — 그 뒤는 굴러 켠 정차의 처음 선 장과 같음
          self.in_stop, self.travel, self.back_since, self.stood = True, 0.0, None, False
          self.held_track, self.held_d, self.held_lost_since = int(lead.radarTrackId), float(lead.dRel), None
        self.glide = False
        self.glide_short = self.glide_late = False  # KOVA kova_gapstop3_1228
        self.glide_taken = False
        self.taken_moving_since = None  # KOVA kova_stoptakeover_1228 (정2 ⓓ)
        self.taken_travel, self.taken_pos = 0.0, []  # KOVA kova_stoptakeover2_1228 (정2 ⓔ)
    elif self.ending:
      if standing:
        self.ending = False
      else:
        self.end_accel = max(END_ACCEL, self.end_accel - END_JERK * self.dt)
    if not self.active and not self.ending and self._glide_start(
        sm, lead, standing=standing, v_ego=v_ego, target=target, buttons=buttons, lead_go_state=lead_go_state, restoring=restoring,
        a_prev=a_prev, normal_stop_distance=normal_stop_distance, standing_lead_rolled=standing_lead_rolled, matches=matches):
      # KOVA kova_creepgo4_1224 (A): gliding in from the last plan (under 0, no step); the MPC keeps the frame's stop distance, the stop
      # after it starts at the stand. KOVA: A 켬 — 앞 계획(0 밑)에서, MPC 멈춤 거리 그대로, 정차 셈은 선 장부터
      self.active, self.moved, self.rolled, self.glide, self.release = True, True, True, True, False
      self.cap = float(min(a_prev, 0.0)) if isfinite(a_prev) else 0.0
      self.track, self.target = int(lead.radarTrackId), float(target)
      self.count += 1
      self.glide_taken = bool(restoring)  # KOVA kova_stopsmooth_1228 (정2): taken over in the restore. KOVA: 되돌림 중 이어 받음
      self.taken_moving_since = None  # KOVA kova_stoptakeover_1228 (정2 ⓓ)
      self.taken_travel, self.taken_pos = 0.0, []  # KOVA kova_stoptakeover2_1228 (정2 ⓔ)
      self.reason = "start gliding"
      # KOVA kova_gapstop3_1228: short - started under GLIDE_EARLY_SPEED (not taken over), the last plan braking and the glide asking more
      # than it; late - the car braking GLIDE_LATE_CAR_GAP less than that plan. KOVA: 짧은 자리(시속 12 km 밑·켤 때 A 감속 > 앞 계획) · 늦은 차
      left0 = float(lead.dRel) - (self.target + GLIDE_AIM_M) - max(v_ego, 0.0) * GLIDE_LOOKAHEAD_S
      self.glide_short = (v_ego < GLIDE_EARLY_SPEED and not self.glide_taken and isfinite(a_prev) and a_prev < 0.0 and
                          glide_accel(left0, v_ego) < self.cap - 1e-9)
      self.glide_late = self.glide_short and isfinite(a_ego) and a_ego - self.cap > GLIDE_LATE_CAR_GAP
    if not self.active and not self.ending:
      why = None
      # KOVA kova_creepgo_1224 (B): or rolling in to stop near the lead, the other gates as they are. KOVA: 또는 굴러 켬(나머지 문 그대로)
      rolling = not standing and target is not None and self._rolling_in(sm, lead, a_prev, normal_stop_distance)
      if target is None:
        why = "gap level"
      elif not standing and not rolling:
        why = "not standing"
      elif buttons:
        why = "button"
      elif v_ego >= CREEP_SPEED:
        why = "speed"
      elif lead_go_state != 0:
        why = "lead go"
      elif not (lead.present and lead.radar):
        why = "no radar lead"
      elif not (standing_lead_rolled if rolling else standing_lead):  # KOVA kova_creepgo2_1224: rolling in, its share out too
        why = "lead not standing 0.5 s"
      elif not matches:
        why = "model lead apart"
      elif restoring:
        why = "restore"
      elif float(lead.dRel) <= target + START_MARGIN_M:
        why = "close enough"
      elif (standing and not rolling and getattr(self, 'kova_stand_since_ns', None) is not None and
            now_ns - self.kova_stand_since_ns > STAND_DECIDE_NS and getattr(self, 'kova_stand_lead', None) is not None and
            self.kova_stand_lead[0] == int(lead.radarTrackId) and float(lead.dRel) - self.kova_stand_lead[1] < STAND_LEAD_MOVED_M):
        why = "stood long"  # KOVA kova_drive0750_1229 D2
      elif self.count >= MAX_PER_STOP:
        why = "twice"
      if why is None:
        self.active, self.moved, self.cap = True, False, 0.0
        self.soft, self.soft_since = not rolling, None  # KOVA kova_startsoft_1228 ⓐ: after a stand only. KOVA: 선 뒤 다가감만 두 단
        # KOVA kova_creepgo_1224 (B): rolled in, the cap from the last plan (no step). KOVA: 굴러 켬은 앞 계획 가속에서
        self.rolled = rolling
        if rolling and isfinite(a_prev):
          self.cap = float(min(a_prev, CREEP_ACCEL))
        self.release = rolling and self.cap < 0.0
        self.track, self.target = int(lead.radarTrackId), float(target)
        self.creep_d0, self.creep_x = float(lead.dRel), 0.0  # KOVA kova_startsoft_1228 ⓑ: where the lead was. KOVA: 켤 때 앞차 거리
        self.ramp, self.ramp_cap, self.over = False, 0.0, False  # KOVA kova_startsoft_1228 ⓒ
        self.count += 1
        first_start = not self.in_stop or self.back_since is not None  # a new crept stop (the last one's speed passed 3 km/h)
        if first_start:
          self.in_stop, self.travel, self.back_since = True, 0.0, None
          self.stood = not rolling  # KOVA kova_creepgo_1224: rolled in, this stop has not stood yet. KOVA: 아직 안 섬
        self.held_track, self.held_d, self.held_lost_since = self.track, float(lead.dRel), None
        self.reason = "start rolling" if rolling else "start"
      elif not self.reason.startswith("end"):
        self.reason = why

    # the crept stop: our travel since we stood and the MPC stop distance for that lead (the same track, or a new number at the same
    # place, through a dropout under HELD_LOST_NS), back to the frame's over STOP_DISTANCE_BACK_NS once our speed passes CREEP_SPEED.
    # KOVA: 다가간 정차 — 간 거리·그 앞차의 MPC 멈춤 거리(시속 3 km 넘으면 2초에 그 장 값으로), 다른 앞차면 곧바로 끝
    if self.in_stop:
      if lead.present and lead.radar and (lead.radarTrackId == self.held_track or
                                          (self.held_d is not None and abs(float(lead.dRel) - self.held_d) <= HELD_SAME_PLACE_M)):
        self.held_track, self.held_d, self.held_lost_since = int(lead.radarTrackId), float(lead.dRel), None
        held = True
      elif not (lead.present and lead.radar):
        self.held_lost_since = now_ns if self.held_lost_since is None else self.held_lost_since
        held = now_ns - self.held_lost_since < HELD_LOST_NS
      else:
        held = False
      # KOVA kova_startsoft_1228 ⓒ: the creep after a stand and its end ramp keep the stop up to CREEP_SAFE_SPEED (a jump's speed).
      # KOVA: 선 뒤 다가감·그 끝 램프 동안은 시속 6 km 까지 정차가 이어짐
      own = (self.active or self.ending) and not self.rolled and self.over
      if v_ego >= (CREEP_SAFE_SPEED if own else CREEP_SPEED) and self.back_since is None:
        self.back_since = now_ns
      back = 0.0 if self.back_since is None else (now_ns - self.back_since) / STOP_DISTANCE_BACK_NS
      if not held or back >= 1.0:
        self.in_stop, self.held_track, self.held_d, self.travel, self.back_since = False, None, None, 0.0, None
      else:
        # KOVA kova_creepgo_1224 (B): rolled in, the stop starts at our first stand (that frame as a stop anew, nothing before it)
        # KOVA: 굴러 켠 정차는 처음 선 장부터 셈(그 장은 새 정차, 그 전 간 거리 0)
        stood_now = not self.stood and standing
        if stood_now:
          self.stood, self.travel = True, 0.0
        if self.stood:
          self.travel += max(v_ego, 0.0) * self.dt
        self.stop_distance = float(self.target + (normal_stop_distance - self.target) * back)
        # from the frame after the first start in this stop (that frame is the launch state's standing anew as before)
        # KOVA: 이 정차 첫 켬 장은 지금처럼(새 정차 증거 처음부터), 그 다음 장부터 같은 정차
        crept_stop = self.back_since is None and not first_start and self.stood and not stood_now
        self.creep_travel_m = self.travel if crept_stop else None
        return
    self.stop_distance = None
    self.creep_travel_m = None
