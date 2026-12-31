"""Launch from a standstill and leaving a turn (openpilot longitudinal), by driving personality (janpoo 2026-11-30).

One state for every departure, with or without a lead ahead, and for every turn:
  stopped -> hold -> ramp -> done (idle), and turn -> ramp -> done.
- stopped: the car stands while engaged. Nothing changes until the planner wants to move (target > 0, no stop).
- hold: the planner wants to move. The stop request is kept (no roll back) for the personality's start hold and,
  when a stopped lead stood ahead (lead_restart.LeadDeparture armed), until its departure is confirmed and
  lead_hold has passed. Personalities without holds leave this state at once.
- ramp: acceleration rises at most `jerk` m/s^3, is at most `creep_accel` until the car moves and at most
  `accel_cap`, released linearly to ACCEL_MAX between RELEASE_SPEED_BP (20 to 40 km/h). While the car still stands the
  stop request stays on until the command reaches `creep_accel` (without it the planner's 0.1 m/s^2 stop line).
- turn (janpoo 2026-11-30 1A, 2A): the car drives through a turn (lateral acceleration or path curvature, at any speed,
  also from idle). The ramp limits hold and the acceleration is also at most sqrt(TURN_TOTAL_ACCEL^2 - lateral^2), so
  acceleration and lateral acceleration together stay within TURN_TOTAL_ACCEL. Straight again for TURN_EXIT_NS: ramp
  (janpoo 3: as after a launch, the personality cap up to 20 km/h, released to ACCEL_MAX by 40 km/h, done at 40 km/h).
  From the turn on until done the rise and the cap are the reaction's `turn` ones (TurnReaction) when it has them
  (kova_launchaccelpush_1205, janpoo 2026-12-05 17:00 '2.B': leaving a turn keeps the values of before, apart from the
  launch); the start hold, the lead hold and the creep cap stay the launch ones.
- done: at RELEASE_SPEED_BP[-1] when not turning (after a turn: once the rise is no longer limited, no step at the end);
  again at the next standstill or turn.

The result only ever lowers the planner target (min); the planner's stop decision, every deceleration and the lead
MPC win as they are. Driver pedals, gear, disengaging and stale inputs end it at once (kovapilot/bridges/launch_runtime.py).
The table is kovapilot/config/personality_weights.py LAUNCH_PROFILE; its `turn` parts are TURN_PROFILE there (until
kova_launchaccelpush_1205 launches and turns had the same rise and cap).

Following the lead off (kova_leadgo_1207, janpoo 2026-12-07 21:03:20 'D', 21:15:15 approved; constrain with `lead_go`, the
planner's model candidate and the other candidates apart): the driving model may keep saying stop at a standstill (its
acceleration under 0.1 m/s^2) while the lead ahead drives off (log 000007ed 19:49:38, 9.1 s until the driver's accelerator).
- the lead left: standing and allowed, the observed lead (launch_runtime._observation) stood still and then went
  LEAD_GO_DEPARTURE_M beyond where it stood at LEAD_GO_DEPARTURE_MPS or more for 0.25 s (its own LeadDeparture; lost or
  replaced: from the start), and the model candidate says stop. Since kova_leadgob_1223 (below) also on the alert's thresholds for
  the same track number: following the lead off starts on them, the 'lead departed' alert also over a renumbered lead.
- the model path goes: its planned speed 10 s ahead (modelV2.velocity.x[-1]) over LEAD_GO_MODEL_SPEED for LEAD_GO_MODEL_NS
  (carrot's green light, carrot_functions.py, without its 'or now + 2').
- both: the launch state takes the lowest other candidate and their stop (lead MPC, cruise, speed caps, approach, E1, its
  release) instead of the planner's own: the model candidate alone is left out, the other stops and decelerations win as they
  are, the target is never raised; LeadGoState.following, the alert once. Only the lead left: LeadGoState.departed, the alert
  once, no departure; the model path going later in the same stop, with the lead still seen leaving, follows then.
- it ends: (1) the model does not stop and asks for at least what we give: in that frame, the same value, no step; (2) at
  LEAD_GO_END_SPEED at the latest: the model candidate comes back over LEAD_GO_BLEND_NS, from what we gave towards it and
  never under it, its stop from then on; (3) the model as it is: its path 10 s ahead at or under LEAD_GO_MODEL_SPEED (or
  unusable) for LEAD_GO_PATH_LOST_NS on end, in the frame that reaches it - until then following as it was (the other candidates
  and their stop, the model candidate left out), the clock from the start once the path goes again (kova_leadgo1s_1223, janpoo
  2026-12-23 09:26:26 '1.B': log 0851 08:00:23.70 following, 0.4 s later one frame at 4.95 m/s ended it before the brakes went,
  the dip about 0.6 s, the driver's accelerator 7.7 s after the lead left); and at once another observed lead (a car comes in),
  the launch state ending (not allowed) or standing again after moving. Losing the lead after it left (20 m away, off to the
  side) does not end it.
  KOVA: (kova_leadgo1s_1223, janpoo 12/23 09:26:26 '1.B') 따라 출발(섞는 중 포함) 중 모델 10초 뒤 속도 문턱(12/23 '2.B' 부터 3 m/s) 이하(못 씀 포함)가 1.0초
  이어진 장에서 끝 — 그보다 짧은 흔들림은 이어 감(그동안 지금처럼 모델 후보만 빼고 다른 후보 값·서라), 다시 문턱(3) 넘으면 시계 처음부터.
  다른 차 번호·출발 상태 꺼짐·움직인 뒤 다시 섬은 지금처럼 곧바로 끝.
- once per stop each, also over a reset (a short brake press); a stop is over once the car moves at MOVED_SPEED.
- the alert only (kova_drive10_1216, janpoo 2026-12-16 21:35:54 '2. A'): LeadGoState.departed also comes from its own evidence -
  lead_go.alert_lead (the lead seen up to LEAD_GO_ALERT_MAX_DISTANCE_M, LEAD_GO_ALERT_MAX_LATERAL_M aside) leaving LEAD_GO_DEPARTURE_M at
  LEAD_GO_ALERT_DEPARTURE_MPS or more, over a new track number at or beyond the last one (lead_restart.py). Following the lead off,
  its ends and the launch took the evidence above only (the target and the stop as before) until kova_leadgob_1223 (next).
- following on the alert's thresholds (kova_leadgob_1223, janpoo 2026-12-23 10:42:39 '2.B', 13:34:06 '1. B 2. A'): following the
  lead off starts on the former evidence or on the alert's thresholds for the same track number (0.5 m/s, 30 m, 1.8 m aside; next),
  with the model path 10 s ahead over LEAD_GO_MODEL_SPEED, now 3 m/s (11 km/h; carrot's green light 5 m/s before), for
  LEAD_GO_MODEL_NS; the 1.0 s end (3) takes the same 3 m/s; another car (3) is a new number of the lead seen as far and wide
  (lead_go.alert_lead; without it the observed lead, as before). Standing, the model saying stop and once per stop as they were; the
  alert only is now the lead leaving with the path at or under 3 m/s (a renumbered lead: 5 m/s, C below). The reason (log 0851
  12/23, kova_video_1223 RESULT 2): the
  stops of 07:53:07 and 07:55:59 would have gone by themselves 1.1 s and 0.8 s before the driver's accelerator (the replay of this
  change, kova_leadgob_1223 RESULT 3 and 10: the brakes going about 1.08 s and 0.64 s before the logged movement), the crawling queue
  of 07:54:29-07:55:01 (stops 6, 7, 8) still not (the lead never stood first, the path under 3 m/s), no start in the two stops where
  a car came in (07:57:14, 07:58:18).
  KOVA: (kova_leadgob_1223, janpoo 12/23 10:42:39 '2.B' · 13:34:06 '1. B 2. A') 따라 출발을 켜는 문 = 옛 증거 또는 '앞차 출발' 알림
  문턱(앞차 0.5 m/s 넘게 3 m·30 m·옆 1.8 m 안)을 같은 번호 앞차로 + 모델 10초 뒤 3 m/s(시속 11 km) 넘게 0.2초, 끄는 문 = 3 m/s
  이하가 1.0초 이어진 장 · 다른 차 = 넓힌 관찰(30 m·옆 1.8 m) 안 앞차 번호가 바뀜(곧바로 끝) · 서 있음·모델 서라·정차마다 한 번은
  그대로. 까닭(영상·기록 video_1223 RESULT 2절): 07:53:07·07:55:59 정차가 장푸님 악셀보다 1.1·0.8초 먼저 저절로(이 고침 재생: 브레이크
  풀림 + 1.2초 움직임 어림이 기록 움직임보다 1.08·0.64초 먼저), 07:55 기어가는 정체 6·7·8번은 B 로도 안 켜짐, 끼어든 12·15번
  (07:57:14·07:58:18) 안 켜짐.
- the same number (kova_leadgob_1223, janpoo 2026-12-23 13:34:06 '1. B 2. A'): the alert's own evidence goes on over a new number
  at or beyond the last one (the radar renumbering the same car as it pulls away), following the lead off does not: its evidence on
  the alert's thresholds starts over at any new number (lead_restart.LeadDeparture without follow_farther; the SCC point: below), and a new number that
  never stood still while we stood does not arm it again. The alert only keeps its evidence over the new number (its rule and once
  per stop as they were); the end (another number at once, the 1.0 s rule, 10 km/h, the blend) is as above. The reason
  (kova_leadgob_1223 RESULT, decision 1): on the alert's evidence alone the 12/16 19:19 scene (the lead leaving at 0.8 m/s while
  drifting 0.2 -> 1.7 m aside, renumbered 6340 -> 6781 -> 6787) let the brakes go for 1.7 s and gripped them again at the next
  number, and a number flickering every frame (test_lead_go_1207 'track') started it for one frame: a 'Departing After Lead Car'
  sound without going.
  KOVA: (kova_leadgob_1223, janpoo 12/23 10:42:39 '2.B' · 13:34:06 '1. B 2. A') 브레이크를 푸는 따라 출발은 같은 번호 앞차가 알림 문턱
  (0.5 m/s 넘게 3 m·30 m·옆 1.8 m)을 넘을 때만 — 번호가 바뀌면 처음부터(새 번호가 우리가 선 동안 0.5초 서 있지 않았으면 다시 안 섬).
  '앞차 출발' 알림만(소리)은 지금처럼 더 먼 새 번호를 이어 봄(식·정차마다 한 번 그대로) · 끝 쪽(다른 번호 곧바로·1초·시속 10 km·
  0.5초 섞기) 그대로. 까닭: 알림 증거만으로는 12/16 19:19 꼴(0.8 m/s 로 옆 0.2→1.7 m 비켜 가며 6340→6781→6787)에 브레이크가 1.7초
  풀렸다가 다음 번호에서 다시 잡히고, 번호가 한 장씩 흔들리면 '따라 출발' 소리만 나고 안 감.
- the alert of a renumbered lead (kova_leadgob_1223 C, janpoo 2026-12-23 13:34:06 '1. B 2. A' as the parent's B of 13:28 put it: 'a
  renumbered lead gets the alert sound only, as now'): the alert only waits on the 3 m/s path while a follow evidence (the former or the
  same number) counts the lead - its stand as the baseline, on its number - so no alert sounds before the following of that lead; a
  lead neither can count in this stop (renumbered as it left, seen going by the alert's evidence alone) has the base d55e01d64's path
  going for its alert only: LEAD_GO_ALERT_MODEL_SPEED, 5 m/s, for LEAD_GO_MODEL_NS on its own clock. Following, its number, its end
  and the thresholds are as above. The reason (kova_leadgob_1223 RESULT 10.2, test 12): on the 3 m/s path alone such a lead with the
  path 10 s ahead at 3-5 m/s had neither the alert nor a departure (the base: the 'Lead Car Departed' sound).
  KOVA kova_leadgob_1223 (janpoo 12/23 13:34:06 '1. B 2. A' — 번호가 바뀐 앞차의 알림만 바탕 5 m/s): 따라 출발 증거(옛·같은 번호)가
  그 앞차를 세는 동안 알림만은 따라 출발과 같은 3 m/s 길 문턱(그 앞차의 따라 출발 앞에 알림 소리 0 — 겹 소리 0), 번호가 바뀌며 떠나
  그 정차에서 셀 수 없는 앞차(알림 증거만 떠남을 봄)의 알림만은 바탕 d55e01d64 그대로 모델 10초 뒤 5 m/s 0.2초(따로 시계). 까닭: 부모
  13:28 B 설명 '번호가 바뀌는 앞차엔 지금처럼 알림 소리만' — 3 m/s 하나로는 그 앞차 + 모델 10초 뒤 3~5 m/s 에서 소리도 출발도 없었음
  (시험 ⑫). 따라 출발·따라갈 번호·끝·문턱 숫자 그대로.
- the stock camera SCC point (kova_leadscc_1223, janpoo 2026-12-23 14:52:24 'B', the parent's decision of 14:51 'only the SCC number
  becoming a radar number further on is the same lead'): following's same-number evidence (SameLeadDeparture) goes on when the last
  number is SCC_TRACK_ID (opendbc hyundai radar_interface.py, 2130706848: radard leads with that point only while it stands or is slow,
  stopped_scc_lead.py), the new one another and at most LEAD_GO_ALERT_SAME_LEAD_M nearer - the alert's rule for a new number
  (lead_restart.LeadDeparture follow_farther), for that change alone. Every other change (radar numbers, a radar number to the SCC
  one, a nearer new number) starts it over as above; a car without the SCC number is as before. The lead it goes on over counts as
  followed (C: the 3 m/s path for its alert only); the thresholds, the end (another number at once, also the SCC point becoming a radar
  number while following, '2. A') and once per stop are as above. The reason (kova_renumstat_1223 RESULT 4, log 084f 12/22): at the
  stop of 18:31:50 the lead stood as the SCC point (6.7 m, 0 m/s) and became the radar number 1220 at 18:32:12.46 already leaving
  (8.6 m, 1.0 m/s); the alert's evidence saw it go at 18:32:13.61 (10.1 m, 1.8 m/s, the model 10 s ahead 9.09 m/s) - neither following
  nor a sound before this change; following on the alert's evidence (its A replay) let the brakes go at 18:32:14.16, the movement
  estimate 3.3 s before the logged movement (18:32:18.66), and this change follows in the same frame (kova_leadscc_1223 RESULT 3).
  KOVA: (kova_leadscc_1223, janpoo 12/23 14:52:24 'B') 따라 출발 같은 번호 증거는 앞 번호가 순정 카메라 SCC 고정 번호(0x7F0001A0)
  이고 새 번호가 레이더 번호이며 0.5 m 넘게 가깝지 않을 때만 이어 봄('앞차 출발' 알림 증거의 더 먼 새 번호 규칙과 같은 거리 문).
  그 밖 번호 바뀜(레이더끼리·레이더→SCC·더 가까운 새 번호)은 처음부터, SCC 번호가 없는 차는 그대로 · 이어 본 앞차는 C 의 '셈'
  쪽(알림만 3 m/s 문) · 문턱·끝(② A, 따라 출발 중 SCC→레이더도 곧바로 끝)·정차마다 한 번 그대로. 까닭: 12/22 18:31:50 정차 — SCC
  번호로 서 있던 앞차가 18:32:12.46 레이더 1220 으로 바뀌며 떠나 따라 출발·소리 0, 알림 증거로 따라 출발하면(A 재생) 18:32:13.61
  켜짐·움직임 어림 3.3초 먼저 — 이 고침도 같은 장(재생 RESULT 3).
Without `lead_go` (None) constrain is as it was.

The start sooner in a jam (kova_jamfix_1223, janpoo 2026-12-23 20:17:07 message 1585254926878253118 '1. B 2.A ... standard 3m', ① B):
(가) following the lead off starts on the lead gone lead_restart.LEAD_GO_FOLLOW_DEPARTURE_M (1.5 m) beyond where it stood on its
former evidence (LEAD_GO_DEPARTURE_MPS, 20 m, 1.0 m aside, a new number from the start, 0.25 s, the model path as they were); the
same number's evidence on the alert's thresholds (LEAD_GO_ALERT_DEPARTURE_MPS, 30 m, 1.8 m aside, the SCC point carried) keeps
LEAD_GO_DEPARTURE_M (3 m) - A (the parent 12/23 21:28: the safety tests of a car coming in and of a renumbered lead as they were,
12/16 19:19 0.8 m/s renumbered at 1.8 m and 12/23 07:58:18 a car in at 2 m), so a slow, far or aside lead follows at 3 m as before;
the 'lead departed' alert only keeps LEAD_GO_DEPARTURE_M (3 m): at 1.5 m with the path going it follows, else it waits to 3 m for
the alert as before. (나) while following, the standing release confirm is
LEAD_GO_STAND_RELEASE_CONFIRM_NS (0: the brakes go in the frame following starts, rising from where the stop went off as after the
confirm) - every other launch, stop and hold keeps the reaction's confirm. The reason (kova_jamgo_1223 RESULT 3, log 00000853 12/23,
7 stops): from the lead leaving to our moving 3.1-3.8 s = the 3 m gate 1.46-2.16 s + the confirm 0.50-0.55 s + the car 1.0-1.2 s.
Another lead stand (kova_jamfix_1223 ②, kovapilot/longitudinal/stand_creep.py): `creep_travel_m` (not None) is the stop the planner
crept closer in - the lead-go evidences keep observing the lead from where we stood (its distance + our travel) while we creep and
stand again, so following and the alert take the lead that leaves meanwhile; None: as before.
KOVA: (kova_jamfix_1223, 장푸님 12/23 20:17:07 '1. B') (가) 따라 출발(2)은 앞차가 선 자리에서 1.5 m 간 때(속도·시간·번호·옆·모델 길 문 그대로),
'앞차 출발' 알림만(1)은 3 m 그대로 — 1.5 m 에서 모델 길 가면 2, 아니면 3 m 까지 기다려 1 · A(부모 12/23 21:28, 끼어드는 차·번호
바뀜 안전 시험 그대로): 1.5 m 는 옛 증거(1.0 m/s·20 m·옆 1.0 m·새 번호는 처음부터)만, 같은 번호 증거(알림 문턱 0.5 m/s·30 m·옆 1.8 m·
SCC 이어 봄)는 3 m 그대로 — 느리거나 멀거나 옆에 있는 앞차는 전처럼 3 m · (나) 따라 출발 중 서 있을 때 '서라 꺼짐 확인'
0.5초 → 0(켜진 장에 놓음, 오름은 확인 뒤와 같은 값에서) — 다른 출발·정차·붙잡기는 0.5초 그대로. ② 다가간 정차는 앞차를 우리가 선 자리에서
재 거리(레이더 거리 + 우리가 간 거리)로 이어 봄(다가가는 동안 앞차가 떠나도 따라 출발·알림이 맡음).
The rolling lead in a jam (kova_boostgo_1224, janpoo 2026-12-24 09:39:09 message 1585456767293464701 '정차 재출발에 정체 구간에 재출발을
안하는데??', 10:42:33 message 1585472719569424448 '2. A'): following's former evidence (lead_go_follow_departure) also counts a lead that
never stood - lead_restart.LeadDeparture rolling_baseline: from its distance in the frame we stood, LEAD_GO_FOLLOW_DEPARTURE_M (1.5 m)
beyond at LEAD_GO_DEPARTURE_MPS (1.0 m/s) for 0.25 s; a stand of the lead later (0.5 s) takes over with its own baseline, a new number
or a lost lead starts over (no new baseline in that stop). Every other door as it was (standing, the model saying stop, its path 10 s
ahead over 3 m/s for 0.2 s, 20 m, 1.0 m aside, a car coming in, once per stop), the alert only, the launch wait, the same number's
evidence and the creep as they were. The reason (kova_accelpulse_1224 RESULT 5b, drive 0000085a 09:36:27 / 09:36:57 / 09:37:40): the lead
rolled on at 0.36-1.4 m/s and never stood 0.5 s, so no evidence started and the driver pressed the accelerator 5.0-5.3 s on.
KOVA: (kova_boostgo_1224, 장푸님 12/24 10:42:33 '2. A') 앞차가 안 서고 구르는 정체 — 따라 출발 옛 증거만 '우리가 선 때 그 번호 앞차 거리
+ 1.5 m·1.0 m/s·0.25초'도 셈(앞차가 나중에 0.5초 서면 그 자리 기준, 번호 바뀜·앞차 잃음 = 처음부터). 서 있고·모델 서라·모델 10초 뒤
3 m/s 0.2초·20 m·옆 1.0 m·끼어드는 차·정차마다 한 번 문과 알림만·출발 기다림·같은 번호 증거·슬금 다가감은 그대로.
The rolling lead seen further (kova_jamsmooth_1230 ②a, janpoo 2026-12-30 21:24:43 message 1587808656353796249 'A'; only where LaunchRuntime
turns it on: longitudinal/jam_smooth.py, the Ioniq 9): following also counts a lead that never stood on its own evidence
(lead_go_rolling_departure, the same rolling baseline of 1.5 m at 1.0 m/s for 0.25 s) observed out to jam_smooth.LEAD_GO_ROLLING_MAX_DISTANCE_M
(30 m, lead_go.rolling_lead) - only while it has no stand baseline (a lead that stood keeps the 20 m evidences above); its side, number,
probability, the radar lead, the model path, standing, the model saying stop, a car coming in, once per stop and the alert as they were.
Off (every other car): that evidence is never observed - as before.
KOVA: (kova_jamsmooth_1230 ②a, 장푸님 12/30 21:24:43 'A') 아이오닉 9 만 — 서 본 적 없는 앞차는 30 m 까지 보는 따로 증거(선 때 거리 + 1.5 m·
1.0 m/s·0.25초 그대로, 앞차가 선 자리가 생기면 이 증거는 안 셈 — 20 m 증거가 맡음) · 옆·번호·prob·레이더·모델 길·서 있음·모델 서라·
끼어드는 차·정차마다 한 번·알림은 그대로 · 다른 차는 이 증거를 안 봄(지금 그대로).

Standing release confirm (kova_standrelease_1208, janpoo 2026-12-08 10:43:14 decision 1 A, 11:17:09 approved): standing and
allowed, the stop that comes in (the planner's; while following the lead off the other candidates') must stay off for the
reaction's stand_release_confirm_ns before the launch state lets the brakes go. Until then it gives the target as it comes in with
the stop request, as in a frame that stops (never 0: the plan feeds back as the next a_prev); the target at or under 0 too. On again
sooner, a reset (not allowed) or the car moving (MOVED_SPEED, the next standstill is a new stop): from the start; the standstill
flag flickering as the wheels start to turn neither holds again nor starts it over. The frame it lets go rises from where the stop
first went off, so the launch is the one without the wait, only later. The model's wish to go wavering about the 0.1 m/s^2 stop
line (log 000007f0 2026-12-08 08:23:11 / 08:25:19: off for 0.05-0.39 s) no longer lets the brakes go and grip again. 0 (the
default): as before. Rolling (not standing) and not allowed are as before.
KOVA: 서 있을 때 들어오는 '서라'가 이어서 칸의 시간(1~4칸 0.5초) 넘게 꺼져야 브레이크를 놓음(그동안 목표는 그대로·서라 참),
놓는 프레임은 처음 꺼진 때 값에서 칸별 오름 — 0.5초 늦게 같은 출발, 굴러가는 중·출발 상태 꺼짐은 그대로.
Since janpoo 2026-12-08 12:43:25 ('1. A 2. C'): the car moving at MOVED_SPEED while the stop is held lets go rising from where the
stop first went off as well (not from the held frame's target). A reaction with stand_release_jerk (level 1, without a rise limit)
rises at it after a held stop (every way above, also the target at or under 0, following the lead off and moving while held) until
it reaches what it gives without it, as before from then on; a launch without a held frame (rolling) is as before. None: as before.
KOVA: (12/08 12:43:25 1 A·2 C) 잡아 둔 동안 시속 1 km 넘게 움직여 놓아도 처음 꺼진 때 값에서 오름. 1칸은 잡아 둔 뒤 놓을 때
2칸 빠르기(2.0 m/s³)로 계획기 목표를 따라잡고, 따라잡은 뒤로는 지금 그대로(잡아 둔 프레임이 없던 출발은 지금 그대로).

Stopping creep hold (kova_creephold_1208, janpoo 2026-12-08 20:46:21 'A', 21:26:51 'A' = approved with decision 1 A): rolling
under CREEP_HOLD_SPEED (2 km/h) after CREEP_HOLD_SPEED or more in an allowed frame (since the last standstill, a reset or a let
go), the stop that comes in, once on, is held as at a standstill: it must stay off for the reaction's stand_release_confirm_ns
before it goes off (until then the target as it comes in with the stop request, never 0; on again sooner: from the start). One
clock with the standing release: standing in between goes on counting from where the stop first went off (no second wait) and
lets go rising from there as the standing release does; the standstill flag flickering neither ends nor restarts it. It ends
letting go after the confirm, at CREEP_HOLD_SPEED or more (as before) or with a reset (not allowed); the next one needs
CREEP_HOLD_SPEED again. Rolling all the way, the frame that lets go is the one without the hold, only later (no rise limit, no
catch-up). Launching (rolling after a standstill, CREEP_HOLD_SPEED not passed since) and a confirm of 0 are as before. The model's
stop wavering at 1 km/h (log 000007f2 2026-12-08 20:15:29.6-30.8: on 0.44 s, off 0.15 s, on 0.59 s, then off) no longer drops
the stop request while the car creeps on.
KOVA: (kova_creephold_1208) 시속 2 넘게 달리다 세우는 중 시속 2 밑에서 '서라'가 한 번 켜지면 0.5초 넘게 이어서 꺼져야 놓음(그동안
목표 그대로·서라 참), 서 있을 때 0.5초와 같은 시계(굴러가다 서도 처음 꺼진 때부터), 출발하는 중·시속 2 이상·출발 상태 꺼짐은 그대로.

The go cap (kova_stopgo2_1223, janpoo 2026-12-23 16:11:02 'the start jumps', 16:42:17 '추천대로' 2 A; only where LaunchRuntime
turns it on: Hyundai / Kia CAN-FD with openpilot longitudinal, stop_go.py): in the frame the stop goes off (the standing release
confirm as above) with the wheels not rolling yet, the target is at most stop_go.GO_CAP_ACCEL (0.3 m/s^2; decelerations as they
are) while the launch goes on behind it as without it. The wheels faster than GO_CAP_ROLL_SPEED (0.4 km/h): from the value sent
at the personality's rise (level 1 at its stand_release_jerk, as after a held stop), no step. GO_CAP_NS (1.5 s), rolling back
(the standstill hold's judgement) or an uphill (the hold's pitch and threshold) end it at once with the value without it; the
stop on again or a reset end it. No cap on an uphill. The reason (kova_stopgo_1223 RESULT 4, log 00000851 12/23): the wheels
rolled 0.93-1.08 s after the stop request ended, the request had risen to +0.70 / +0.96 by then and the car jumped to
+1.52 / +1.77 m/s^2 as the brakes let go.
KOVA: (kova_stopgo2_1223, 장푸님 12/23 16:42:17 '추천대로' ② A) 현대·기아 CAN-FD 만 — 서라가 꺼지는 장(0.5초 확인 그대로)에 바퀴가
아직 안 구르면 목표를 +0.3 안으로 묶고(감속은 그대로) 묶음 없는 값은 뒤에서 그대로 셈 · 시속 0.4 km 넘게 구르면 보낸 값에서
성향 오름(1칸은 잡아 둔 뒤 오름 2.0, 한꺼번에 안 뜀) · 1.5초·뒤로 밀림(밀림 방지 판단)·오르막(밀림 방지 경사)이면 그 장에
곧바로 묶음 없는 값 · 서라 다시 참·reset 이면 끝 · 오르막에선 안 걺. 까닭: 0851 출발 2번 — StopReq 끈 뒤 0.93~1.08초에 바퀴가
구를 때 요청이 이미 +0.70·+0.96, 풀리는 순간 +1.52·+1.77 로 튐.

The go cap's two steps (kova_startsoft_1228, janpoo 2026-12-28 14:39:27 message 1586981891133808651 '1. A'): armed behind a radar lead
(an observation - none on a car without a radar) the cap starts at GO_SOFT_ACCEL until the wheels roll over GO_SOFT_MOVE_SPEED or
GO_SOFT_WAIT_NS after the stop went off (a hill that does not roll on it), then rises at GO_SOFT_JERK to GO_CAP_ACCEL - the go cap as
before from there (GO_CAP_NS, rolling back, an uphill, the stop on again as they are). No radar lead: the one step as before.
KOVA: (kova_startsoft_1228 ⓐ, 장푸님 12/28 14:39:27 '1. A') 레이더 앞차 뒤 출발 두 단 — 서 있는 동안 +0.15, 구르면(시속 0.3 km) 또는 서라 꺼진 뒤
1초면 0.5 m/s³ 로 +0.3, 그 뒤 지금 묶음 그대로(1.5초·밀림·오르막·서라 다시 참 그대로) · 레이더 앞차 없음(레이더 없는 차)·VW·테슬라 그대로 ·
까닭: 00000869 서 있다 출발 6번 모두(다가감 4·따라 출발 2) +0.3 이 0.25~0.28초에 차고 0.6~0.8초 섰다 0.2초에 시속 1.9 km 로 튐 — 줄지는 차에서만.

kova_sorstopfix_1229 (janpoo 2026-12-29 14:06:19 message 1587335941247467652 '1. B'): LaunchRuntime turns the go cap on Hyundai / Kia
CAN with openpilot longitudinal too (stop_go.stop_go_hyundai_kia); its first step behind a radar lead stays Hyundai / Kia CAN-FD's
(go_soft_on, off there) - on CAN the one step of GO_CAP_ACCEL as above.
KOVA: (kova_sorstopfix_1229, 장푸님 12/29 14:06:19 '1. B') 출발 묶음 +0.3 을 현대·기아 CAN 콤마 종방향에도 · 레이더 앞차 뒤 +0.15 첫 단은
CAN-FD 만 그대로(go_soft_on — CAN 에선 끔, +0.3 한 단).

Following the lead off in one place (kova_longsm2_1231, janpoo 2026-12-31 23:05:20 message 1588196366163902517 '모든 판단을 검토하고 최종
결정만 물어봐' -> the parent's decision 1588196963432529921 '정한 것' 1, 4, 7: stage 2 of one standstill / launch / follow state): while
lead_go_one is on (LaunchRuntime sets it every frame from its setting on the cars it is for, lead_go_one.py; False: everything above as it
is, the same bytes) _lead_go_one decides following's end and start in one place, each door with the meaning it has above - the end: another
car at once, the model path at or under 3 m/s for 1.0 s (also while the other model took over under 2 s ago: the runtime gives the path
unusable); the start: standing, the model saying stop, once per stop, the model path 10 s ahead over 3 m/s for 0.2 s (the 'stop again soon'
door) with a lead departure evidence or the front green (first in line). The evidence (_lead_go_one_evidence) is the first confirmed of the
same number's (3 m at 0.5 m/s, 30 m, 1.8 m aside, the SCC point carried), the former one's (1.5 m at 1.0 m/s for 0.25 s, 20 m, 1.0 m aside,
a rolling lead too), the lead that never stood seen out to 30 m (the Ioniq 9) and - new - the wide cell's: the lead seen as far and wide as
the alert's (30 m, 1.8 m aside) LEAD_GO_FOLLOW_DEPARTURE_M (1.5 m) beyond where it stood at LEAD_GO_DEPARTURE_MPS (1.0 m/s) for 0.25 s, a
rolling lead from where it was when we stood; the lead followed is that evidence's. While following, the creep hold waits the following
confirm (LEAD_GO_STAND_RELEASE_CONFIRM_NS, 0) as the standing release does; every other stop, and a standing start without a departing
lead, keep the reaction's 0.5 s. The reason (kova_rootreplay_1231 RESULT 2-1 G1a, 17 recorded scenes): from the lead leaving (1 m/s) to the
plan letting the stop go 0.45-4.90 s (1.39 s in the middle, 3 of 12 within 1 s) -> 0.29-4.90 s (0.83 s, 9 of 12), no false start in the 4
scenes where the lead stopped again, the 792 closed loop lead scenes the same; the creep hold was the last door in 8 of 12 (kova_longsm1_1231
RESULT 3-4); the 0.5 s standing confirm stays (the rootreplay decision 1 B).
KOVA: (kova_longsm2_1231, 장푸님 12/31 23:05:20 '모든 판단을 검토하고 최종 결정만 물어봐' · 부모 결정 1588196963432529921 '정한 것' 1·4·7) 켬(lead_go_one
— LaunchRuntime 이 대상 차의 설정으로 장마다, 끔 = 위 그대로·바이트 같음)이면 따라 출발의 끝·시작을 한 곳(_lead_go_one)에서 같은 뜻으로 — 끝: 다른 차
곧바로 · 모델 길 3 m/s 이하 1초(모델 바뀐 뒤 2초는 runtime 이 길을 못 씀으로) · 시작: 서 있음·모델 서라·정차마다 한 번·모델 10초 뒤 3 m/s 0.2초
('곧 다시 섬' 막기) + 떠남 증거 하나 또는 맨 앞 초록. 떠남 증거(_lead_go_one_evidence) = 같은 번호 3 m · 가까운 칸 1.5 m · 정체 30 m(아이오닉 9) ·
넓은 칸(30 m·옆 1.8 m) 1.5 m(1.0 m/s 0.25초, 구르는 앞차도 — 새) 차례로 처음 참인 것(그 앞차를 따름) · 따라 출발 중엔 세우는 중 붙잡기도 따라 출발
확인(0초) · 그 밖 정차·떠남 없는 출발의 0.5초 확인은 그대로. 까닭: rootreplay 재생 17 장면 — 떠남→서라 풀림 가운데 1.39 → 0.83초(1초 안 3 → 9/12),
잘못 출발 0/4, 792 모의 같음 · 마지막 문 8/12 가 세우는 중 붙잡기(longsm1 3-4).
The end over the SCC point (kova_longsm2_1231, the same decision '정한 것' 1): while following in one place, the lead seen becoming (or
staying) the stock camera SCC point (SCC_TRACK_ID) is the same car as long as it keeps its place and moves - at most
LEAD_GO_ALERT_SAME_LEAD_M (0.5 m) nearer than in the frame before (the alert's and SameLeadDeparture's same lead rule; seen in that frame
too) and faster than MAX_STOPPED_LEAD_SPEED_MPS (0.25 m/s): a car standing there, a nearer one, a frame without it or any other new number
end it at once as before; back to the followed number is the same lead. The reason (kova_rootreplay_1231 RESULT 2-1, 86f 18:15:50.44 /
18:17:49.53): following a rolling lead 17-20 m ahead on the wide cell's evidence, its number 4220 became the SCC point, following ended
('another car') and the model's stop came back 0.16 / 0.44 s after it had let go.
KOVA: (kova_longsm2_1231 끝 문 너그럽게, 같은 결정 '정한 것' 1) 한 곳으로 따라 출발 중 넓은 칸 앞차가 순정 카메라 SCC 점(고정 번호)으로 바뀌면(이어지면)
앞 장보다 0.5 m 넘게 가깝지 않고(알림·SameLeadDeparture 의 같은 앞차 규칙, 앞 장에도 보였을 때) 0.25 m/s 넘게 움직이는 동안 같은 차 — 그 자리에 서
있는 차·더 가까운 차·못 본 장·다른 새 번호는 지금처럼 곧바로 끝, 따르던 번호로 돌아오면 같은 앞차. 까닭: rootreplay 2-1 86f 18:15:50.44·18:17:49.53 —
넓은 칸 증거로 구르는 앞차(17~20 m) 따라 출발 → 번호 4220 → SCC 점으로 '다른 차' 끝 → 모델 서라 0.16·0.44초 뒤 다시.
"""
from dataclasses import dataclass
from enum import IntEnum
from math import isfinite, sqrt
from typing import NamedTuple

import numpy as np
from opendbc.car.interfaces import ACCEL_MAX
from opendbc.car.hyundai.radar_interface import SCC_TRACK_ID  # KOVA kova_leadscc_1223: 순정 카메라 SCC 점 고정 번호(stopped_scc_lead.py 처럼)

from openpilot.cereal import log
from openpilot.kovapilot.longitudinal.lead_restart import LEAD_GO_DEPARTURE_M, LEAD_GO_DEPARTURE_MPS, LeadDeparture, LeadObservation
from openpilot.kovapilot.longitudinal.lead_restart import LEAD_GO_ALERT_DEPARTURE_MPS  # KOVA kova_drive10_1216: 알림만의 출발 속도
from openpilot.kovapilot.longitudinal.lead_restart import LEAD_GO_FOLLOW_DEPARTURE_M  # KOVA kova_jamfix_1223 (가): 따라 출발 1.5 m
# KOVA kova_longsm2_1231: the same lead rule (0.5 m) and a standing lead (0.25 m/s) for the end over the SCC point. KOVA: SCC 점 이어 봄
from openpilot.kovapilot.longitudinal.lead_restart import LEAD_GO_ALERT_SAME_LEAD_M, MAX_STOPPED_LEAD_SPEED_MPS
from openpilot.selfdrive.controls.lib.drive_helpers import should_stop as should_stop_at
from openpilot.kovapilot.longitudinal.stop_go import GO_CAP_ACCEL, GO_CAP_NS, GO_CAP_ROLL_SPEED, rolling_back, uphill  # KOVA kova_stopgo2_1223 ②

RELEASE_SPEED_BP = (20.0 / 3.6, 40.0 / 3.6)  # m/s: the acceleration cap opens to ACCEL_MAX between these, done above
# The start hold counts from the planner's first wish to move; a target at or under 0 for this long starts it over (a
# shorter dip, radar noise behind a rolling lead, keeps it, so the hold is not restarted again and again).
GO_FORGET_NS = 500_000_000
# The car has moved (the creep cap ends, the next standstill is a new launch) from this speed, the planner's stop speed:
# the standstill flag flickers while the wheels start to turn, which must not start the hold again.
MOVED_SPEED = 0.3  # m/s
# KOVA kova_creephold_1208 (janpoo 12/08 20:46:21 A, 21:26:51 A): stopping from this speed or more, under it the stop that came in
# once is held until it has stayed off for stand_release_confirm_ns (the module text). KOVA: 시속 2 밑 세우는 중 '서라' 붙잡기 문턱.
CREEP_HOLD_SPEED = 2.0 / 3.6  # m/s
# Turns (janpoo 2026-11-30 2A): acceleration and lateral acceleration together at most this (m/s^2).
TURN_TOTAL_ACCEL = 2.0
# A turn starts from this lateral acceleration (m/s^2) or this path curvature (1/m, a 50 m radius: slow intersection
# turns have little lateral acceleration), and is over after TURN_EXIT_NS under both straight values.
TURN_ENTER_LAT_ACCEL = 1.0
TURN_ENTER_CURVATURE = 1.0 / 50.0
TURN_STRAIGHT_LAT_ACCEL = 0.5
TURN_STRAIGHT_CURVATURE = 1.0 / 100.0
TURN_EXIT_NS = 500_000_000
# Following the lead off (kova_leadgo_1207, see above): the model path goes from this planned speed 10 s ahead (m/s, over) for
# this long; it ends by this speed at the latest, the model candidate coming back over this time.
# KOVA: 앞차가 떠나고 모델 10초 뒤 속도 > 3 m/s(12/23 '2.B', 전 5) 0.2초면 모델 후보만 빼고 출발, 늦어도 시속 10 km에 0.5초 걸쳐 모델로 돌아옴.
# KOVA kova_leadgob_1223 (janpoo 12/23 10:42:39 '2.B'): 3.0 m/s (11 km/h), the speed of the decision; 5.0 (carrot's green light) before.
# It is the threshold of the path going for following's start and its 1.0 s end, and for the alert only while a follow evidence counts
# the lead (the path not going); the alert only of a lead renumbered as it left: LEAD_GO_ALERT_MODEL_SPEED (C, below).
# KOVA: 따라 출발 켜는 문·끄는 문(1초)·알림만의 '모델 길 감' 문턱 — 5 → 3 m/s(시속 11 km), 번호가 바뀐 앞차의 알림만은 아래 5 m/s.
LEAD_GO_MODEL_SPEED = 3.0
LEAD_GO_MODEL_NS = 200_000_000
LEAD_GO_END_SPEED = 10.0 / 3.6
LEAD_GO_BLEND_NS = 500_000_000
# KOVA kova_leadgo1s_1223 (janpoo 12/23 09:26:26 '1.B'): following the lead off (also coming back) ends once the model path 10 s ahead
# has stayed at or under LEAD_GO_MODEL_SPEED (or unusable) this long, in the frame that reaches it; another car coming in: at once.
# KOVA: 따라 출발 중 모델 10초 뒤 속도 문턱(지금 3 m/s) 이하가 이만큼 이어져야 끝(한 장 흔들림에 안 꺼짐) — 다른 차 번호는 곧바로.
LEAD_GO_PATH_LOST_NS = 1_000_000_000
# KOVA kova_leadgob_1223 (janpoo 12/23 13:34:06 '1. B 2. A', C): the base d55e01d64's LEAD_GO_MODEL_SPEED as it was, on its own
# LEAD_GO_MODEL_NS clock, for the alert only of a lead the follow evidences cannot count in this stop (renumbered as it left).
# KOVA: 바탕 d55e01d64 의 LEAD_GO_MODEL_SPEED 그대로, 번호가 바뀐 앞차의 알림만.
LEAD_GO_ALERT_MODEL_SPEED = 5.0
# KOVA kova_jamfix_1223 (janpoo 12/23 20:17:07 '1. B', ① (나)): the standing release confirm while following the lead off (the
# reaction's stand_release_confirm_ns, 0.5 s, everywhere else). Following already waits on its evidence (1.5 m at 1 m/s for 0.25 s,
# or 0.5 m/s on the same number) and the model path (0.2 s); the confirm added 0.50-0.55 s on top (log 00000853, 7 stops).
# KOVA: 따라 출발 중 서 있을 때 '서라 꺼짐 확인' 시간(나머지는 칸 값 0.5초) — 0 = 켜진 장에 놓음(증거 0.25초·모델 길 0.2초는 그대로).
LEAD_GO_STAND_RELEASE_CONFIRM_NS = 0
# KOVA kova_startsoft_1228 (janpoo 12/28 14:39:27 message 1586981891133808651 '1. A', the parent's 14:36 message 1586981173047861379 1.):
# ⓐ standing behind a radar lead the go cap starts at GO_SOFT_ACCEL - each start of log 00000869 jumped (6 of 6, the creep after a stand
# and following off alike: the request at +0.3 in 0.25-0.28 s, the car standing 0.6-0.8 s on it, then 0 -> 1.9 km/h in 0.2 s, aEgo +1.6
# to +2.3; kova_stopcarrot_1228 RESULT 2-2). Rolling over GO_SOFT_MOVE_SPEED, or GO_SOFT_WAIT_NS not rolling (a hill), it rises at
# GO_SOFT_JERK to GO_CAP_ACCEL, the go cap as before from there. Whether the jump gets smaller is the car's (unknown).
# KOVA: ⓐ 레이더 앞차 뒤 출발 두 단 — 서 있는 동안 +0.15, 구르면(시속 0.3 km) 또는 1초 뒤 0.5 m/s³ 로 +0.3, 그 뒤 지금 묶음 그대로
GO_SOFT_ACCEL = 0.15              # m/s^2 at most standing behind a radar lead. KOVA: 서 있는 동안 +0.15
GO_SOFT_MOVE_SPEED = 0.3 / 3.6    # m/s: the wheels roll (0.3 km/h). KOVA: 시속 0.3 km 넘으면 구름
GO_SOFT_WAIT_NS = 1_000_000_000   # not rolling this long since the stop went off: up to the go cap anyway. KOVA: 1초 안 구르면 +0.3 으로
GO_SOFT_JERK = 0.5                # m/s^3: the rise to the go cap. KOVA: +0.3 까지 0.5 m/s³


@dataclass(frozen=True)
class TurnReaction:
  jerk: float | None            # m/s^3 at most while rising in a turn and after it until done; None: no limit
  accel_cap: float              # m/s^2 at most below RELEASE_SPEED_BP[0] in a turn and after it until done


@dataclass(frozen=True)
class LaunchReaction:
  start_hold_ns: int            # keep standing this long after the planner first wants to move
  lead_hold_ns: int | None      # after a stopped lead's confirmed departure; None: no wait on the lead
  creep_accel: float | None     # m/s^2 at most until the car moves; None: no limit
  jerk: float | None            # m/s^3 at most while rising (launch, and turn without `turn`); None: no limit
  accel_cap: float              # m/s^2 at most below RELEASE_SPEED_BP[0] (launch, and turn without `turn`)
  turn: TurnReaction | None = None  # the rise and cap from a turn on until done; None: the launch ones
  # KOVA kova_standrelease_1208 (janpoo 12/08 10:43:14 정할 것 1 A, 11:17:09 승인): standing, the stop that comes in must stay
  # off this long (ns) before the brakes go; 0: at once, as before. KOVA: 서 있을 때 서라가 이만큼 이어서 꺼져야 놓음(0 = 바로).
  stand_release_confirm_ns: int = 0
  # KOVA kova_standrelease_1208 (janpoo 12/08 12:43:25 정할 것 2 C): m/s^3 at most after a held stop until the rise reaches what it
  # gives without it (level 1, no `jerk`); None: as before. KOVA: 잡아 둔 뒤 놓을 때 이 빠르기로 따라잡음(None = 지금 그대로).
  stand_release_jerk: float | None = None


class LaunchPhase(IntEnum):
  idle = 0
  stopped = 1
  hold = 2
  ramp = 3
  turn = 4


class LeadGoState(IntEnum):
  """longitudinalPlan.kovaLeadGo (kova_leadgo_1207)."""
  none = 0
  departed = 1   # the lead left while the model says stop and its path does not go: the alert only
  following = 2  # following the lead off without the model candidate (also while it comes back)


def lead_go_event(before: int, now: int):
  """kova_leadgo_1207: the onroad event selfdrived adds as longitudinalPlan.kovaLeadGo goes from `before` to `now` (its step
  before and this one): only as it changes to departed or to following, so each alert sounds once (the planner gives each state
  at most once per stop); None otherwise."""
  if now == before:
    return None
  if now == LeadGoState.departed:
    return log.OnroadEvent.EventName.kovaLeadDeparted
  if now == LeadGoState.following:
    return log.OnroadEvent.EventName.kovaLeadGo
  return None


class LeadGoInputs(NamedTuple):
  """The planner's candidates of this frame apart (kova_leadgo_1207): the model one and the lowest of the others."""
  model_accel: float           # the model candidate (after the free road and lane change raises)
  model_should_stop: bool
  others_accel: float          # the lowest other candidate: lead MPC, cruise, speed caps, approach, E1, E1 release
  others_should_stop: bool     # any of them stops
  model_end_speed: float = float('nan')  # modelV2.velocity.x[-1], m/s 10 s ahead (launch_runtime fills it; nan: unusable)
  # KOVA kova_drive10_1216: the lead seen for the 'lead departed' alert only (launch_runtime fills it; None: no alert evidence of its own)
  alert_lead: LeadObservation | None = None
  # KOVA kova_id4impalago_1223: a VW MEB only (meb_lead_go.py; launch_runtime fills them). KOVA: MEB 만 씀
  model_end_distance: float = float('nan')  # modelV2.position.x[-1], m in 10 s
  first_in_line: bool = False
  # KOVA kova_tlgreen_1230 (janpoo 12/30 07:36:09 'master-jh 에 반영해줘'): the front green light start (front_green.py; launch_runtime
  # fills it on the cars it is for, False elsewhere: as before). KOVA: 맨 앞 초록불 출발(대상 차만 채움, 그 밖 False = 지금 그대로)
  front_green: bool = False
  # KOVA kova_jamsmooth_1230 ②a: the lead seen out to jam_smooth.LEAD_GO_ROLLING_MAX_DISTANCE_M for a lead that never stood (launch_runtime
  # fills it on the Ioniq 9; None elsewhere - the evidence is not observed there). KOVA: 서 본 적 없는 앞차 30 m 관찰(아이오닉 9 만)
  rolling_lead: LeadObservation | None = None


def turn_accel_limit(lat_accel: float) -> float:
  """The acceleration left for speeding up while the car takes `lat_accel` m/s^2 sideways (never negative)."""
  lat = abs(lat_accel) if isfinite(lat_accel) else 0.0
  return sqrt(max(0.0, TURN_TOTAL_ACCEL ** 2 - lat ** 2))


def turn_entered(lat_accel: float, curvature: float) -> bool:
  """A turn starts (or goes on) at this lateral acceleration (m/s^2) or path curvature (1/m); an unusable value is none."""
  lat = abs(lat_accel) if isfinite(lat_accel) else 0.0
  curv = abs(curvature) if isfinite(curvature) else 0.0
  return lat >= TURN_ENTER_LAT_ACCEL or curv >= TURN_ENTER_CURVATURE


class SameLeadDeparture(LeadDeparture):
  """kova_leadscc_1223 (janpoo 2026-12-23 14:52:24 'B'): following's evidence on the alert's thresholds for the same track number
  (kova_leadgob_1223 '1. B': a new number starts it over) that goes on over one change only - the last number SCC_TRACK_ID (the stock
  camera SCC point), the new one another and at most LEAD_GO_ALERT_SAME_LEAD_M nearer: the alert's rule for a new number
  (follow_farther) for that observation alone. Without the SCC number it is LeadDeparture as it was (follow_farther off).
  KOVA: 같은 번호 증거 — SCC 고정 번호 → 0.5 m 넘게 가깝지 않은 레이더 번호 바뀜 하나만 이어 봄(알림 증거 follow_farther 를 그 관찰에만)."""
  def observe(self, lead: LeadObservation | None, standing: bool) -> None:
    self.follow_farther = (lead is not None and self.track is not None and self.track.track_id == SCC_TRACK_ID and
                           lead.track_id != SCC_TRACK_ID)
    super().observe(lead, standing)
    self.follow_farther = False


def _moved_back(lead: LeadObservation | None, travel_m: float | None) -> LeadObservation | None:
  """KOVA kova_jamfix_1223 ②: the lead seen from where we stood before we crept travel_m closer (its distance + our travel).
  KOVA: 다가간 만큼 뒤(우리가 선 자리)에서 본 앞차."""
  if lead is None or travel_m is None:
    return lead
  return LeadObservation(lead.track_id, lead.distance_m + float(travel_m), lead.speed_mps, lead.sample_ns)


class LaunchProfile:
  def __init__(self, reaction: LaunchReaction):
    self.reaction = reaction
    self.departure = LeadDeparture()
    # kova_leadgo_1207: the lead leaving while the model says stop, and the marks that keep each alert to once per stop
    self.lead_go_departure = LeadDeparture(LEAD_GO_DEPARTURE_M, LEAD_GO_DEPARTURE_MPS)
    # KOVA kova_drive10_1216 (janpoo 12/16 21:35:54 '2. A'): the alert's own evidence (slower, wider, further, over a renumbered lead)
    self.lead_go_alert_departure = LeadDeparture(LEAD_GO_DEPARTURE_M, LEAD_GO_ALERT_DEPARTURE_MPS, follow_farther=True)
    # KOVA kova_leadgob_1223 (janpoo 12/23 13:34:06 '1. B 2. A'): following's evidence on the alert's thresholds, the same number only
    # (no follow_farther: a new number starts it over). KOVA: 따라 출발은 알림 문턱을 같은 번호 앞차로만(번호가 바뀌면 처음부터).
    # KOVA kova_leadscc_1223 (janpoo 12/23 14:52:24 'B'): but the SCC point becoming a radar number at most 0.5 m nearer goes on
    # (SameLeadDeparture). KOVA: SCC 고정 번호 → 0.5 m 넘게 가깝지 않은 레이더 번호만 같은 앞차로 이어 봄.
    # KOVA kova_jamfix_1223 A (the parent 12/23 21:28, the module text): the same number's evidence keeps LEAD_GO_DEPARTURE_M (3 m) - the
    # 1.5 m is the former evidence's alone (below). KOVA: 같은 번호 증거(알림 문턱)는 3 m 그대로, 1.5 m 는 아래 옛 증거만.
    self.lead_go_same_departure = SameLeadDeparture(LEAD_GO_DEPARTURE_M, LEAD_GO_ALERT_DEPARTURE_MPS)
    # KOVA kova_jamfix_1223 (janpoo 12/23 20:17:07 '1. B' (가)): following's former evidence at LEAD_GO_FOLLOW_DEPARTURE_M (1.5 m); the
    # alert only keeps lead_go_departure (3 m). KOVA: 따라 출발의 옛 증거는 1.5 m(알림만은 위 3 m 그대로)
    # KOVA kova_boostgo_1224 (janpoo 12/24 10:42:33 '2. A'): and a lead that never stood, from where it was when we stood (rolling_baseline,
    # this evidence only). KOVA: 구르는 앞차도 우리가 선 때 거리에서(이 증거만)
    self.lead_go_follow_departure = LeadDeparture(LEAD_GO_FOLLOW_DEPARTURE_M, LEAD_GO_DEPARTURE_MPS, rolling_baseline=True)
    # KOVA kova_jamsmooth_1230 ②a (janpoo 12/30 21:24:43 'A'): a lead that never stood, observed out to 30 m (lead_go.rolling_lead), counted
    # only while it has no stand baseline; observed only while LaunchRuntime turns lead_go_rolling_far on (the Ioniq 9, jam_smooth.py).
    # KOVA: 서 본 적 없는 앞차 30 m 증거(선 자리 없을 때만 셈) — 아이오닉 9 에서만 봄
    self.lead_go_rolling_departure = LeadDeparture(LEAD_GO_FOLLOW_DEPARTURE_M, LEAD_GO_DEPARTURE_MPS, rolling_baseline=True)
    self.lead_go_rolling_far = False
    # KOVA kova_longsm2_1231 (the module text): following the lead off in one place (_lead_go_one) while this is on - LaunchRuntime sets it
    # every frame from its setting on the cars it is for (lead_go_one.py); False (every other car, a test without it): as before.
    # KOVA: 따라 출발 한 곳 — 켬은 LaunchRuntime 이 대상 차 설정으로 장마다(끔 = 지금 그대로)
    self.lead_go_one = False
    # KOVA kova_longsm2_1231: the 1.5 m evidence in the wide cell (lead_go.alert_lead: 30 m, 1.8 m aside), a rolling lead too (from where it
    # was when we stood) - observed only while lead_go_one is on. KOVA: 넓은 칸(30 m·옆 1.8 m) 1.5 m 증거(구르는 앞차도) — 켬일 때만 봄
    self.lead_go_wide_departure = LeadDeparture(LEAD_GO_FOLLOW_DEPARTURE_M, LEAD_GO_DEPARTURE_MPS, rolling_baseline=True)
    self.lead_go_alerted = self.lead_go_went = False
    # KOVA kova_stopgo2_1223 ② (janpoo 12/23 16:42:17 '추천대로'): the go cap, on only where LaunchRuntime turns it on (Hyundai / Kia
    # CAN-FD with openpilot longitudinal). KOVA: 출발 묶음(+0.3) — LaunchRuntime 이 현대·기아 CAN-FD 에서만 켬, 끔이면 지금 그대로.
    self.go_cap = False
    # KOVA kova_sorstopfix_1229 (janpoo 12/29 14:06:19 '1. B'): the go cap's first step behind a radar lead (kova_startsoft_1228 ⓐ) only
    # while this is on - LaunchRuntime turns it off on Hyundai / Kia CAN (the one step there); True: as before.
    # KOVA: 레이더 앞차 뒤 +0.15 첫 단은 이것이 켜진 차만(LaunchRuntime 이 현대·기아 CAN 에선 끔 — +0.3 한 단), 기본 켬 = 지금 그대로.
    self.go_soft_on = True
    self.reset()

  def set_reaction(self, reaction: LaunchReaction) -> None:
    self.reaction = reaction

  def reset(self) -> None:
    self.phase = LaunchPhase.idle
    self.go_since: int | None = None
    self.idle_since: int | None = None
    self.lead_clear_since: int | None = None
    self.moved = False
    self.turning = False
    self.after_turn = False
    self.straight_since: int | None = None
    self.departure.reset()
    self._lead_go_reset()
    # KOVA kova_standrelease_1208: the standing release confirm from the start (since: the stop came in off, from: the rise base)
    # KOVA: 서 있을 때 놓기 확인을 처음부터(언제부터 꺼졌나·놓을 때 오름의 출발값).
    self.stand_release_since: int | None = None
    self.stand_release_from: float | None = None
    self.stand_released = False
    # KOVA kova_standrelease_1208 (12/08 12:43:25 정할 것 2 C): rising at stand_release_jerk after a held stop. KOVA: 따라잡는 중.
    self.stand_catch_up = False
    # KOVA kova_creephold_1208 (janpoo 12/08 20:46:21 A·21:26:51 A): the creep hold from the start (armed: CREEP_HOLD_SPEED passed in an
    # allowed frame since the last standstill, a reset or a let go; holding: the stop came in under it while stopping; stood: the car
    # stood since the stop went off). KOVA: 세우는 중 붙잡기를 처음부터(시속 2 지남·붙잡는 중·꺼진 뒤 섰나).
    self.creep_armed = False
    self.creep_holding = False
    self.creep_stood = False
    # KOVA kova_stopgo2_1223 ②: the go cap from the start (since: the stop went off, shadow: the target without the cap, last_stop:
    # the stop given in the last frame). KOVA: 출발 묶음을 처음부터(언제 서라 꺼짐·묶음 없는 값·지난 장 서라).
    self.go_cap_since: int | None = None
    self.go_cap_shadow: float | None = None
    self.go_cap_last_stop = False
    # KOVA kova_startsoft_1228 ⓐ: the go cap's first step behind a radar lead (soft: its cap now, None: none; rising: on its way up).
    # KOVA: 레이더 앞차 뒤 출발 두 단(지금 묶음 값·오르는 중)
    self.go_soft: float | None = None
    self.go_soft_rising = False

  def _lead_go_confirm_ns(self) -> int:  # KOVA kova_id4impalago_1223: meb_lead_go.py has its own. KOVA: MEB 만 다름
    return LEAD_GO_STAND_RELEASE_CONFIRM_NS

  def _lead_go_end(self) -> None:
    """kova_leadgo_1207: no longer following the lead off (the model candidate as it is from now on)."""
    self.lead_go_following = False
    self.lead_go_track: int | None = None
    self.lead_go_blend_since: int | None = None
    self.lead_go_blend_from: float | None = None
    # KOVA kova_leadgo1s_1223: since when the model path has been at or under LEAD_GO_MODEL_SPEED while following (None: going).
    # KOVA: 따라 출발 중 모델 10초 뒤 속도가 문턱 밑으로 언제부터(None = 넘음) — 끝·처음부터에서도 None.
    self.lead_go_path_lost_since: int | None = None
    # KOVA kova_longsm2_1231: the followed lead as seen in the last frame of following in one place (None: not seen, or not following).
    # KOVA: 따라가는 앞차의 앞 장 관찰(SCC 점 이어 봄 — 못 봤거나 따라 출발 아니면 None)
    self.lead_go_seen: LeadObservation | None = None

  def _lead_go_reset(self) -> None:
    """kova_leadgo_1207: ended, the evidence forgotten; the once per stop marks stay (over a short brake press)."""
    self._lead_go_end()
    self.lead_go_alert = False
    self.lead_go_path_since: int | None = None
    self.lead_go_alert_path_since: int | None = None  # KOVA kova_leadgob_1223 (C): 번호가 바뀐 앞차 알림만의 5 m/s 0.2초 시계
    self.lead_go_departure.reset()
    self.lead_go_alert_departure.reset()  # KOVA kova_drive10_1216
    self.lead_go_same_departure.reset()  # KOVA kova_leadgob_1223 (13:34:06 '1. B')
    self.lead_go_follow_departure.reset()  # KOVA kova_jamfix_1223 (가)
    self.lead_go_rolling_departure.reset()  # KOVA kova_jamsmooth_1230 ②a
    self.lead_go_wide_departure.reset()  # KOVA kova_longsm2_1231: 넓은 칸 1.5 m
    self.lead_go_state = LeadGoState.none
    self.lead_go_model_used: bool | None = None  # None: the planner's own target; else from the candidates apart, the model lowest

  def _stop(self) -> None:
    self.phase = LaunchPhase.stopped
    self.go_since = self.idle_since = self.lead_clear_since = None
    self.moved = False
    self.turning = False
    self.after_turn = False
    self.straight_since = None
    self.departure.reset()
    self.stand_catch_up = False  # KOVA kova_standrelease_1208 (2 C): a new stop. KOVA: 새 정차면 따라잡기 끝.

  def _update_turn(self, lat_accel: float, curvature: float, now_ns: int) -> bool:
    lat = abs(lat_accel) if isfinite(lat_accel) else 0.0
    curv = abs(curvature) if isfinite(curvature) else 0.0
    if turn_entered(lat, curv):
      self.turning, self.straight_since = True, None
    elif self.turning and lat < TURN_STRAIGHT_LAT_ACCEL and curv < TURN_STRAIGHT_CURVATURE:
      self.straight_since = now_ns if self.straight_since is None else self.straight_since
      if now_ns - self.straight_since >= TURN_EXIT_NS:
        self.turning, self.straight_since = False, None
    else:
      self.straight_since = None
    return self.turning

  def rise_and_cap(self) -> tuple[float | None, float]:
    """(jerk, accel_cap) now: the reaction's `turn` ones from a turn on until done (after_turn), else the launch ones."""
    r = self.reaction
    if self.after_turn and r.turn is not None:
      return r.turn.jerk, r.turn.accel_cap
    return r.jerk, r.accel_cap

  def accel_limit(self, v_ego: float, previous_accel: float, dt: float, lat_accel: float | None = None) -> float:
    r = self.reaction
    jerk, accel_cap = self.rise_and_cap()
    limit = float(np.interp(v_ego, RELEASE_SPEED_BP, (accel_cap, ACCEL_MAX)))
    if r.creep_accel is not None and not self.moved:
      limit = min(limit, r.creep_accel)
    if lat_accel is not None:
      limit = min(limit, turn_accel_limit(lat_accel))
    if jerk is not None:
      limit = min(limit, max(previous_accel, 0.0) + jerk * dt)
    return limit

  def _released(self, now_ns: int) -> bool:
    r = self.reaction
    if now_ns - self.go_since < r.start_hold_ns:
      return False
    if r.lead_hold_ns is None or not self.departure.armed:
      return True
    return self.lead_clear_since is not None and now_ns - self.lead_clear_since >= r.lead_hold_ns

  def _stand_release(self, standing: bool, should_stop: bool, v_ego: float, previous_accel: float,
                     now_ns: int) -> tuple[bool, float | None]:
    """kova_standrelease_1208 (the module text): (the stop to go on with, the rise base of the frame that lets go or None).
    Standing with the stop off for less than stand_release_confirm_ns: the stop stays on. On again sooner, the car moving
    (MOVED_SPEED, as a new launch) or a reset (not allowed, before this): from the start. Once let go it stays so while the
    standstill flag flickers as the wheels start to turn (rolling under MOVED_SPEED is no new stop). A confirm of 0 changes nothing.
    Since 12/08 12:43:25 (1 A) moving at MOVED_SPEED while held lets go from where the stop first went off too; (2 C) letting go
    after a held frame starts the catch-up of a reaction with stand_release_jerk, the stop on again ends it.
    KOVA: 서 있고 서라가 꺼진 지 칸의 시간이 안 됐으면 서라 참 그대로, 됐으면 그 프레임에 놓고 처음 꺼진 때 값에서 오름,
    놓은 뒤 바퀴가 구르며 정차 표시가 깜빡여도 다시 안 잡음(서라 다시 참·시속 1 km 넘게 움직임·reset 이면 처음부터).
    (12:43:25) 잡아 둔 동안 시속 1 km 넘게 움직여 놓아도 처음 꺼진 때 값에서, 잡아 둔 뒤 놓으면 1칸 따라잡기 시작(서라 다시 참이면 끝).
    kova_creephold_1208: stopping under CREEP_HOLD_SPEED the creep hold decides first (_creep_hold), else as above.
    KOVA: (kova_creephold_1208) 세우는 중 시속 2 밑이면 붙잡기가 먼저 정하고, 아니면 위 그대로."""
    confirm = self.reaction.stand_release_confirm_ns
    # KOVA kova_creephold_1208 (janpoo 12/08 20:46:21 A·21:26:51 A): the stop held while stopping under 2 km/h (also over MOVED_SPEED).
    # KOVA: 세우는 중 시속 2 밑 '서라' 붙잡기(시속 1 km 넘어도) — 안 걸리면 아래 지금 그대로.
    # KOVA kova_longsm2_1231 (the module text): following the lead off in one place, the creep hold waits the following confirm (0 s) as the
    # standing release does. KOVA: 한 곳 켬 ∧ 따라 출발 중이면 세우는 중 붙잡기도 따라 출발 확인(0초) — 그 밖은 칸 값(0.5초) 그대로
    creep_confirm = self._lead_go_confirm_ns() if self.lead_go_one and self.lead_go_following else confirm
    creep = self._creep_hold(standing, should_stop, v_ego, previous_accel, now_ns, creep_confirm)
    if creep is not None:
      return creep
    if confirm <= 0 or should_stop or v_ego >= MOVED_SPEED:
      # KOVA kova_standrelease_1208 (janpoo 12/08 12:43:25 정할 것 1 A): moving while held lets go from where the stop first went off.
      # KOVA: 잡아 둔 동안 시속 1 km 넘게 움직여 놓을 때도 처음 꺼진 때 값에서 오름(앞 프레임 목표가 아님).
      base = None if should_stop else self.stand_release_from
      self.stand_release_since = self.stand_release_from = None
      self.stand_released = False
      if should_stop:
        self.stand_catch_up = False  # (2 C) the stop on again: the planner as it is. KOVA: 서라 다시 참이면 따라잡기 끝.
      self._catch_up_from(base)
      return should_stop, base
    if self.stand_released:
      return False, None
    if standing:
      if self.stand_release_since is None:
        # the frame before stopped (or the confirm starts here): the launch without the wait would rise from its output
        self.stand_release_since, self.stand_release_from = now_ns, float(previous_accel)
      # KOVA kova_jamfix_1223 (janpoo 12/23 20:17:07 '1. B' (나)): following the lead off waits LEAD_GO_STAND_RELEASE_CONFIRM_NS (0)
      # KOVA: 따라 출발 중이면 확인 0(켜진 장에 놓음), 그 밖은 칸 값(0.5초) 그대로
      wait = self._lead_go_confirm_ns() if self.lead_go_following else confirm
      if now_ns - self.stand_release_since < wait:
        return True, None
    # confirmed standing, or rolling (no confirm while not standing): let go, this frame rising from where the stop went off
    self.stand_released = True
    base, self.stand_release_from = self.stand_release_from, None
    self._catch_up_from(base)
    return False, base

  def _catch_up_from(self, base: float | None) -> None:
    """KOVA kova_standrelease_1208 (janpoo 12/08 12:43:25 정할 것 2 C): letting go after a held frame (base not None), a reaction with
    stand_release_jerk rises at it until it reaches what it gives without it. KOVA: 잡아 둔 뒤 놓으면 1칸은 2칸 빠르기로 따라잡기 시작."""
    if base is not None and self.reaction.stand_release_jerk is not None:
      self.stand_catch_up = True

  def _creep_hold(self, standing: bool, should_stop: bool, v_ego: float, previous_accel: float, now_ns: int,
                  confirm: int) -> tuple[bool, float | None] | None:
    """KOVA kova_creephold_1208 (janpoo 12/08 20:46:21 A, 21:26:51 A; the module text): (the stop to go on with, the rise base of the
    frame that lets go or None) while the creep hold decides this frame; None: not holding, the standing release as before.
    Armed at CREEP_HOLD_SPEED (allowed frames only: a reset ends it all), disarmed by a standstill without a hold and by letting go.
    Holding (it started rolling under CREEP_HOLD_SPEED with the stop on): the stop on keeps it on and starts the wait over, off it
    waits `confirm` from where it first went off, standing or rolling (MOVED_SPEED does not end it), then lets go: rising from where
    it went off when the car stood since (as the standing release, its catch-up too), else as the rolling frame without the hold.
    At CREEP_HOLD_SPEED or more it ends as before. A confirm of 0: nothing (as before).
    KOVA: 시속 2 이상을 지나면 준비, 서거나 놓으면 풀림. 준비된 채 시속 2 밑 굴러가며 '서라'가 켜지면 붙잡음 — 켜지면 처음부터,
    꺼지면 처음 꺼진 때부터 0.5초(서 있든 굴러가든 한 시계) 뒤 놓음. 사이에 섰으면 서 있을 때처럼, 내내 굴렀으면 그 프레임 그대로 놓음."""
    if confirm <= 0:
      self.creep_armed = self.creep_holding = self.creep_stood = False
      return None
    if v_ego >= CREEP_HOLD_SPEED:
      # 2 km/h or more: as before; a hold under way ends (rising from where the stop went off only if the car stood since, as the
      # standing release when the car moves). KOVA: 시속 2 이상은 지금 그대로, 붙잡던 것은 끝.
      self.creep_armed = True
      if self.creep_holding:
        self.creep_holding = False
        if not self.creep_stood:
          self.stand_release_from = None
        self.creep_stood = False
      return None
    if not self.creep_holding:
      if standing:
        self.creep_armed = False  # a standstill: launching is as before, the next hold needs 2 km/h again. KOVA: 서면 풀림.
        return None
      if not (self.creep_armed and should_stop):
        return None
      self.creep_holding = True  # stopping under 2 km/h and the stop came in. KOVA: 세우는 중 시속 2 밑 서라 → 붙잡음.
    if should_stop:
      # on (again): the stop goes on and the wait starts over. KOVA: 서라 참이면 그대로 참, 기다림은 처음부터.
      self.stand_release_since = self.stand_release_from = None
      self.stand_released = self.stand_catch_up = self.creep_stood = False
      return True, None
    if self.stand_release_since is None:
      self.stand_release_since, self.stand_release_from = now_ns, float(previous_accel)
    self.creep_stood = self.creep_stood or standing
    if now_ns - self.stand_release_since < confirm:
      return True, None
    # off for the confirm: let go; the next hold needs 2 km/h again. KOVA: 0.5초 채우면 놓음(다음 붙잡기는 시속 2 다시 지난 뒤).
    self.creep_holding = self.creep_armed = False
    self.stand_released = True
    base = self.stand_release_from if self.creep_stood else None
    self.stand_release_from = None
    self.creep_stood = False
    self._catch_up_from(base)
    return False, base

  def _lead_go_inputs(self, lead: LeadObservation | None, inputs: LeadGoInputs, *, allowed: bool, standing: bool, v_ego: float,
                      should_stop: bool, target_accel: float, previous_accel: float, now_ns: int,
                      creep_travel_m: float | None = None) -> tuple[float, bool]:
    """kova_leadgo_1207: the target and stop the launch state takes in this frame (the module text, following the lead off).
    KOVA kova_jamfix_1223 ②: creep_travel_m (not None) - a stop crept closer in (stand_creep.py), our travel since we stood: the same
    stop for the evidences (observed from where we stood) and its once marks. KOVA: 다가간 정차는 같은 정차(선 자리에서 잠)."""
    self.lead_go_model_used = None
    crept = creep_travel_m is not None  # KOVA kova_jamfix_1223 ②
    if v_ego >= MOVED_SPEED and not crept:  # the stop is over: the next one alerts and follows again
      self.lead_go_alerted = self.lead_go_went = self.lead_go_alert = False
    if not allowed:
      self._lead_go_reset()
      return target_accel, should_stop
    if standing and not crept and (self.phase == LaunchPhase.idle or (self.phase in (LaunchPhase.ramp, LaunchPhase.turn) and self.moved)):
      # standing anew (constrain stops the state below): what came before does not count
      self._lead_go_end()
      self.lead_go_departure.reset()
      self.lead_go_alert_departure.reset()  # KOVA kova_drive10_1216
      self.lead_go_same_departure.reset()  # KOVA kova_leadgob_1223 (13:34:06 '1. B')
      self.lead_go_follow_departure.reset()  # KOVA kova_jamfix_1223 (가)
      self.lead_go_rolling_departure.reset()  # KOVA kova_jamsmooth_1230 ②a
      self.lead_go_wide_departure.reset()  # KOVA kova_longsm2_1231: 넓은 칸 1.5 m
    # KOVA kova_jamfix_1223 ②: a crept stop observes the leads from where we stood (their distance + our travel). KOVA: 선 자리에서 잠
    observing = standing or crept
    obs_lead = _moved_back(lead, creep_travel_m) if crept else lead
    obs_alert = _moved_back(inputs.alert_lead, creep_travel_m) if crept else inputs.alert_lead
    if observing:
      self.lead_go_departure.observe(obs_lead, True)
      self.lead_go_follow_departure.observe(obs_lead, True)  # KOVA kova_jamfix_1223 (가): 따라 출발 1.5 m
      self.lead_go_alert_departure.observe(obs_alert, True)  # KOVA kova_drive10_1216: 알림만의 관찰
      self.lead_go_same_departure.observe(obs_alert, True)  # KOVA kova_leadgob_1223 (13:34:06 '1. B'): 같은 번호만
      if self.lead_go_one:  # KOVA kova_longsm2_1231: 넓은 칸(30 m·옆 1.8 m) 1.5 m 증거 — 한 곳 켬일 때만 봄
        self.lead_go_wide_departure.observe(obs_alert, True)
      if self.lead_go_rolling_far:  # KOVA kova_jamsmooth_1230 ②a: 서 본 적 없는 앞차 30 m(아이오닉 9 만)
        self.lead_go_rolling_departure.observe(_moved_back(inputs.rolling_lead, creep_travel_m) if crept else inputs.rolling_lead, True)
    end_speed = inputs.model_end_speed
    path_goes_now = isfinite(end_speed) and end_speed > LEAD_GO_MODEL_SPEED
    if not path_goes_now:
      self.lead_go_path_since = None
    elif self.lead_go_path_since is None:
      self.lead_go_path_since = now_ns
    path_goes = path_goes_now and now_ns - self.lead_go_path_since >= LEAD_GO_MODEL_NS
    # KOVA kova_leadgob_1223 (C): the base's path going (LEAD_GO_ALERT_MODEL_SPEED for LEAD_GO_MODEL_NS, its own clock as the base's) for
    # the alert only of a lead the follow evidences cannot count. KOVA: 번호가 바뀐 앞차 알림만의 '길 감' — 바탕 식 그대로(5 m/s 0.2초).
    alert_path_now = isfinite(end_speed) and end_speed > LEAD_GO_ALERT_MODEL_SPEED
    if not alert_path_now:
      self.lead_go_alert_path_since = None
    elif self.lead_go_alert_path_since is None:
      self.lead_go_alert_path_since = now_ns
    alert_path_goes = alert_path_now and now_ns - self.lead_go_alert_path_since >= LEAD_GO_MODEL_NS
    # KOVA kova_leadgob_1223 (janpoo 12/23 10:42:39 '2.B'): another car = a new number of the lead seen as far and wide as the alert's
    # (without it, the observed lead as before). KOVA: 다른 차 = 넓힌 관찰(30 m·옆 1.8 m) 안 앞차 번호(없으면 옛 관찰).
    seen = inputs.alert_lead if inputs.alert_lead is not None else lead
    if self.lead_go_one:
      # KOVA kova_longsm2_1231 (the module text): following's end and start in one place, each door with its meaning below.
      # KOVA: 한 곳 — 끝·시작 문을 _lead_go_one 에서(끔이면 아래 지금 그대로)
      self._lead_go_one(inputs, seen, standing=standing, path_goes=path_goes, path_goes_now=path_goes_now,
                        alert_path_goes=alert_path_goes, now_ns=now_ns)
    elif self.lead_go_following or self.lead_go_blend_since is not None:
      if seen is not None and seen.track_id != self.lead_go_track:
        self._lead_go_end()  # (3) another car came in: the model as it is, at once
      elif path_goes_now:
        self.lead_go_path_lost_since = None
      else:
        # KOVA kova_leadgo1s_1223 (janpoo 12/23 09:26:26 '1.B'): (3) the model path stopped again for LEAD_GO_PATH_LOST_NS: the model as
        # it is in that frame; a shorter dip goes on following. KOVA: 문턱 밑이 1.0초 이어진 장에서 끝, 그보다 짧으면 이어 감.
        if self.lead_go_path_lost_since is None:
          self.lead_go_path_lost_since = now_ns
        if now_ns - self.lead_go_path_lost_since >= LEAD_GO_PATH_LOST_NS:
          self._lead_go_end()
    if not self.lead_go_one and not self.lead_go_following and self.lead_go_blend_since is None and standing and inputs.model_should_stop:
      # KOVA kova_leadgob_1223 (janpoo 12/23 10:42:39 '2.B' · 13:34:06 '1. B 2. A'): following starts on the former evidence or the
      # alert's thresholds for the same number (a new number: from the start, the SCC point's: SameLeadDeparture), the lead it follows is
      # the one that evidence saw; the
      # alert only takes the former or the alert's own (over a renumbered lead) as before. KOVA: 따라 출발 = 옛 증거 또는 같은 번호
      # 알림 문턱 증거, 알림만 = 옛 증거 또는 알림 증거(더 먼 새 번호 이어 봄) 그대로.
      departed = self.lead_go_departure.confirmed or self.lead_go_alert_departure.confirmed
      # KOVA kova_jamfix_1223 (가): following's former evidence at 1.5 m, the same number's at 3 m (A), the alert only above at 3 m.
      # KOVA: 따라 출발은 옛 증거 1.5 m · 같은 번호 증거 3 m(A)
      follows = self.lead_go_follow_departure.confirmed or self.lead_go_same_departure.confirmed
      # KOVA kova_jamsmooth_1230 ②a: or the lead that never stood seen out to 30 m (no stand baseline: a lead that stood keeps 20 m).
      # KOVA: 또는 서 본 적 없는 앞차 30 m 증거(선 자리가 있으면 안 셈)
      rolling = (self.lead_go_rolling_far and self.lead_go_rolling_departure.confirmed and
                 self.lead_go_rolling_departure.baseline_distance is None)
      follows = follows or rolling
      # KOVA kova_leadgob_1223 (C): while a follow evidence counts the lead (its stand as the baseline, on its number) the alert only waits
      # on the 3 m/s path as following does - no alert before the following of that lead, no second sound; a lead neither can count in
      # this stop (renumbered as it left: the alert's evidence alone saw it go) has the base's 5 m/s path, the alert as before '2.B'.
      # KOVA: 따라 출발 증거가 그 앞차를 세는 동안 알림만은 3 m/s(겹 소리 0), 번호가 바뀌어 셀 수 없는 앞차의 알림만은 바탕 5 m/s.
      counted = self.lead_go_departure.baseline_distance is not None or self.lead_go_same_departure.baseline_distance is not None
      path_stays = not path_goes if counted else not alert_path_goes
      # KOVA kova_tlgreen_1230 (janpoo 12/30 07:36:09 'master-jh 에 반영해줘'): or, first in line, the front green
      # light (inputs.front_green, front_green.py): the car starts where following a departing lead starts (as MEB's green,
      # meb_lead_go.py), no lead to follow. KOVA: 맨 앞 초록불도 따라 출발과 같은 자리에서 출발(따라갈 앞차 없음)
      if path_goes and not self.lead_go_went and (follows or inputs.front_green):
        evidence = ((self.lead_go_same_departure if self.lead_go_same_departure.confirmed else
                     self.lead_go_follow_departure if self.lead_go_follow_departure.confirmed else
                     self.lead_go_rolling_departure)  # KOVA kova_jamsmooth_1230 ②a: 30 m 증거만 참이면 그 앞차
                    if follows else None)
        self.lead_go_following, self.lead_go_went, self.lead_go_alert = True, True, False
        self.lead_go_track = evidence.track.track_id if evidence is not None else None
      # KOVA kova_drive10_1216 (janpoo 12/16 21:35:54 '2. A'): the alert only also from its own evidence (never a departure)
      # KOVA: 알림만은 옛 증거 또는 알림 증거(0.5 m/s·옆 1.8 m·30 m·이어 봄)로 — 12/23 '1. B' 부터 따라 출발은 같은 번호 증거
      elif path_stays and not self.lead_go_alerted and departed:
        self.lead_go_alerted = self.lead_go_alert = True
    if self.lead_go_following and v_ego >= LEAD_GO_END_SPEED:
      # (2) the model candidate comes back over LEAD_GO_BLEND_NS from what we gave in the frame before
      self.lead_go_following = False
      self.lead_go_blend_since, self.lead_go_blend_from = now_ns, float(previous_accel)
    if self.lead_go_blend_since is not None and now_ns - self.lead_go_blend_since >= LEAD_GO_BLEND_NS:
      self._lead_go_end()
    if self.lead_go_following:
      self.lead_go_state = LeadGoState.following
      self.lead_go_model_used = False
      return inputs.others_accel, inputs.others_should_stop
    if self.lead_go_blend_since is not None:
      self.lead_go_state = LeadGoState.following
      model, at_end = inputs.model_accel, self.lead_go_blend_from
      if model < at_end:
        model = at_end + (now_ns - self.lead_go_blend_since) / LEAD_GO_BLEND_NS * (model - at_end)
      self.lead_go_model_used = model < inputs.others_accel
      return min(inputs.others_accel, model), inputs.others_should_stop
    self.lead_go_state = LeadGoState.departed if self.lead_go_alert else LeadGoState.none
    return target_accel, should_stop

  def _lead_go_one(self, inputs: LeadGoInputs, seen: LeadObservation | None, *, standing: bool, path_goes: bool, path_goes_now: bool,
                   alert_path_goes: bool, now_ns: int) -> None:
    """KOVA kova_longsm2_1231 (the module text): following the lead off in one place while lead_go_one is on - in this frame its end doors,
    then its start doors, then the 'lead departed' alert only, each with the meaning _lead_go_inputs gives it while off.
    The end (following or coming back): (3) another car - a new number of the lead seen as far and wide as the alert's (else the observed
    lead) - at once, but the SCC point keeping the place and moving is the same car (_lead_go_same_car);
    (3) the model path 10 s ahead at or under LEAD_GO_MODEL_SPEED (or unusable: also the other model under 2 s ago, the
    runtime's nan) for LEAD_GO_PATH_LOST_NS.
    The start (standing, the model saying stop, neither following nor coming back): the model path 10 s ahead over LEAD_GO_MODEL_SPEED for
    LEAD_GO_MODEL_NS (the 'stop again soon' door), once per stop, with a lead departure evidence (_lead_go_one_evidence, its lead followed)
    or the front green (first in line, nothing to follow).
    KOVA: 한 곳 — 끝 문(다른 차 곧바로 · 모델 길 3 m/s 이하 1초, 모델 바뀐 뒤 2초는 runtime 이 길을 nan 으로) → 시작 문(모델 10초 뒤 3 m/s
    0.2초 · 정차마다 한 번 · 떠남 증거 하나(그 앞차를 따름) 또는 맨 앞 초록) → 그 밖 '앞차 출발' 알림만 — 문마다 끔일 때와 같은 뜻."""
    if self.lead_go_following or self.lead_go_blend_since is not None:
      if seen is not None and seen.track_id != self.lead_go_track and not self._lead_go_same_car(seen):
        self._lead_go_end()  # (3) another car came in: the model as it is, at once
      else:
        self.lead_go_seen = seen  # KOVA kova_longsm2_1231: 이 장 관찰(다음 장 SCC 점 이어 봄의 앞 장)
        if path_goes_now:
          self.lead_go_path_lost_since = None
        else:
          if self.lead_go_path_lost_since is None:
            self.lead_go_path_lost_since = now_ns
          if now_ns - self.lead_go_path_lost_since >= LEAD_GO_PATH_LOST_NS:
            self._lead_go_end()
    if self.lead_go_following or self.lead_go_blend_since is not None or not (standing and inputs.model_should_stop):
      return
    evidence = self._lead_go_one_evidence()
    if path_goes and not self.lead_go_went and (evidence is not None or inputs.front_green):
      self.lead_go_following, self.lead_go_went, self.lead_go_alert = True, True, False
      self.lead_go_track = evidence.track.track_id if evidence is not None else None
      self.lead_go_seen = seen  # KOVA kova_longsm2_1231: 따라가기 시작한 장의 관찰
      return
    # the 'lead departed' alert only, as _lead_go_inputs (kova_drive10_1216, kova_leadgob_1223 C). KOVA: 알림만은 지금 그대로
    departed = self.lead_go_departure.confirmed or self.lead_go_alert_departure.confirmed
    counted = self.lead_go_departure.baseline_distance is not None or self.lead_go_same_departure.baseline_distance is not None
    path_stays = not path_goes if counted else not alert_path_goes
    if path_stays and not self.lead_go_alerted and departed:
      self.lead_go_alerted = self.lead_go_alert = True

  def _lead_go_same_car(self, seen: LeadObservation) -> bool:
    """KOVA kova_longsm2_1231 (the module text, the end over the SCC point): following in one place, the lead seen as the stock camera SCC
    point (SCC_TRACK_ID) is the followed car while it keeps the place - at most LEAD_GO_ALERT_SAME_LEAD_M nearer than the followed lead
    seen in the frame before (lead_go_seen; none: not) - and moves (faster than MAX_STOPPED_LEAD_SPEED_MPS: a car standing there is
    another). Any other new number: not (another car, as before).
    KOVA: SCC 점이 앞 장 따르던 앞차보다 0.5 m 넘게 가깝지 않고 0.25 m/s 넘게 움직이면 같은 차 — 그 밖 새 번호·서 있는 차·앞 장 못 봄은 다른 차"""
    last = self.lead_go_seen
    return (seen.track_id == SCC_TRACK_ID and last is not None and seen.distance_m >= last.distance_m - LEAD_GO_ALERT_SAME_LEAD_M and
            abs(seen.speed_mps) > MAX_STOPPED_LEAD_SPEED_MPS)

  def _lead_go_one_evidence(self) -> LeadDeparture | None:
    """KOVA kova_longsm2_1231 (the module text): the one place of following's lead departure evidence - the first confirmed of the same
    number's on the alert's thresholds, the former one's (the near cell), the lead that never stood seen out to 30 m (the Ioniq 9: no stand
    baseline) and the wide cell's (new); None: no departure yet. The order of the first three is _lead_go_inputs' own.
    KOVA: 떠남 증거 한 곳 — 같은 번호 3 m · 가까운 칸 1.5 m · 정체 30 m(아이오닉 9) · 넓은 칸 1.5 m(새) 차례로 처음 참인 것"""
    if self.lead_go_same_departure.confirmed:
      return self.lead_go_same_departure
    if self.lead_go_follow_departure.confirmed:
      return self.lead_go_follow_departure
    rolling = self.lead_go_rolling_departure
    if self.lead_go_rolling_far and rolling.confirmed and rolling.baseline_distance is None:
      return rolling
    if self.lead_go_wide_departure.confirmed:
      return self.lead_go_wide_departure
    return None

  def constrain(self, lead: LeadObservation | None, *, allowed: bool, standing: bool, v_ego: float, should_stop: bool,
                target_accel: float, previous_accel: float, now_ns: int, dt: float,
                lat_accel: float = 0.0, curvature: float = 0.0, lead_go: LeadGoInputs | None = None,
                pitch: float = float('nan'), rolling_backward: bool = False, creep_travel_m: float | None = None) -> tuple[float, bool]:
    """The launch state on the planner's target and stop; with `lead_go` also following the lead off (kova_leadgo_1207).
    KOVA kova_stopgo2_1223 ②: with go_cap the go cap on top (_go_cap; pitch: the calibrated pitch in degrees, rolling_backward:
    carState.kovaRollingBackward - the standstill hold's). KOVA: 출발 묶음 켬이면 그 위에(경사·뒤로 굴러감은 밀림 방지 것).
    KOVA kova_jamfix_1223 ②: creep_travel_m - a stop crept closer in (the module text); None: as before."""
    kwargs = {"allowed": allowed, "standing": standing, "v_ego": v_ego, "should_stop": should_stop, "target_accel": target_accel,
              "now_ns": now_ns, "dt": dt, "lat_accel": lat_accel, "curvature": curvature, "lead_go": lead_go}
    if creep_travel_m is not None:  # KOVA kova_jamfix_1223 ② (None: the same call as before)
      kwargs["creep_travel_m"] = creep_travel_m
    if not self.go_cap:
      return self._constrain_launch(lead, previous_accel=previous_accel, **kwargs)
    return self._go_cap(lead, previous_accel, pitch, rolling_backward, kwargs)

  def _go_cap_end(self) -> None:
    self.go_cap_since = self.go_cap_shadow = None
    self.go_soft, self.go_soft_rising = None, False  # KOVA kova_startsoft_1228 ⓐ

  def _go_soft_step(self, v_ego: float, now_ns: int, dt: float) -> float | None:
    """KOVA kova_startsoft_1228 ⓐ (janpoo 12/28 14:39:27 '1. A'): the go cap's first step behind a radar lead - GO_SOFT_ACCEL until
    the wheels roll over GO_SOFT_MOVE_SPEED or GO_SOFT_WAIT_NS since the stop went off, then up at GO_SOFT_JERK to GO_CAP_ACCEL; there
    (or without it) None: the go cap as before. KOVA: 구를 때까지(또는 1초) +0.15, 그 뒤 0.5 m/s³ 로 +0.3 — 닿으면 지금 묶음 그대로."""
    if self.go_soft is None:
      return None
    if v_ego > GO_SOFT_MOVE_SPEED or now_ns - self.go_cap_since >= GO_SOFT_WAIT_NS:
      self.go_soft_rising = True
    if self.go_soft_rising:
      self.go_soft = min(GO_CAP_ACCEL, self.go_soft + GO_SOFT_JERK * dt)
    if self.go_soft >= GO_CAP_ACCEL - 1e-9:
      self.go_soft, self.go_soft_rising = None, False
      return None
    return self.go_soft

  def _go_cap(self, lead: LeadObservation | None, previous_accel: float, pitch: float, rolling_backward: bool,
              kwargs: dict) -> tuple[float, bool]:
    """KOVA kova_stopgo2_1223 ② (janpoo 12/23 16:42:17 '추천대로'; the module text): in the frame the stop goes off with the wheels not
    rolling (at most GO_CAP_ROLL_SPEED), no uphill and no rolling back, the target is at most GO_CAP_ACCEL while the launch goes on
    behind it from the value without the cap (shadow). Faster than GO_CAP_ROLL_SPEED: from the value sent at the personality's
    rise (level 1 at its stand_release_jerk). GO_CAP_NS, rolling back or an uphill: at once the value without the cap. The stop on
    again or a reset: over. KOVA: 구르기 전 +0.3 안(감속 그대로)·묶음 없는 값은 뒤에서 셈 · 구르면 보낸 값에서 성향 오름 ·
    1.5초·뒤로 밀림·오르막이면 그 장에 묶음 없는 값 · 서라 다시 참·reset 이면 끝."""
    v_ego, now_ns = kwargs["v_ego"], kwargs["now_ns"]
    back, up = rolling_back(rolling_backward, v_ego), uphill(pitch)
    if self.go_cap_since is not None:
      if back or up or now_ns - self.go_cap_since >= GO_CAP_NS:
        # at once the value without the cap. KOVA: 곧바로 묶음 없는 값
        out, stop = self._constrain_launch(lead, previous_accel=self.go_cap_shadow, **kwargs)
        self._go_cap_end()
        self.go_cap_last_stop = stop and kwargs["allowed"]
        return out, stop
      soft = self._go_soft_step(v_ego, now_ns, kwargs["dt"])  # KOVA kova_startsoft_1228 ⓐ (None: the one step as before)
      if soft is None and v_ego > GO_CAP_ROLL_SPEED:
        # the wheels roll: from the value sent at the personality's rise (level 1: as after a held stop). KOVA: 보낸 값에서 성향 오름
        self._go_cap_end()
        if self.reaction.stand_release_jerk is not None:
          self.stand_catch_up = True
        out, stop = self._constrain_launch(lead, previous_accel=previous_accel, **kwargs)
        self.go_cap_last_stop = stop and kwargs["allowed"]
        return out, stop
      out, stop = self._constrain_launch(lead, previous_accel=self.go_cap_shadow, **kwargs)
      if stop or not kwargs["allowed"]:
        self._go_cap_end()  # the stop on again or a reset: the launch is over. KOVA: 서라 다시 참·reset 이면 끝
        self.go_cap_last_stop = stop and kwargs["allowed"]
        return out, stop
      self.go_cap_shadow = float(out)
      self.go_cap_last_stop = False
      return min(out, GO_CAP_ACCEL if soft is None else soft), stop
    out, stop = self._constrain_launch(lead, previous_accel=previous_accel, **kwargs)
    if self.go_cap_last_stop and not stop and kwargs["allowed"] and v_ego <= GO_CAP_ROLL_SPEED and not back and not up:
      self.go_cap_since, self.go_cap_shadow = now_ns, float(out)
      # KOVA kova_startsoft_1228 ⓐ: behind a radar lead (an observation; none on a car without a radar) the first step. KOVA: 레이더 앞차 뒤면 +0.15 부터
      # KOVA kova_sorstopfix_1229: and only with go_soft_on (Hyundai / Kia CAN: off, the one step). KOVA: CAN 은 +0.3 한 단
      self.go_soft, self.go_soft_rising = (GO_SOFT_ACCEL if lead is not None and self.go_soft_on else None), False
      out = min(out, GO_CAP_ACCEL if self.go_soft is None else self.go_soft)
    self.go_cap_last_stop = stop and kwargs["allowed"]
    return out, stop

  def _constrain_launch(self, lead: LeadObservation | None, *, allowed: bool, standing: bool, v_ego: float, should_stop: bool,
                        target_accel: float, previous_accel: float, now_ns: int, dt: float,
                        lat_accel: float = 0.0, curvature: float = 0.0, lead_go: LeadGoInputs | None = None,
                        creep_travel_m: float | None = None) -> tuple[float, bool]:
    """The constrain of before kova_stopgo2_1223 (the launch state, with `lead_go` following the lead off)."""
    if lead_go is None:
      return self._constrain(lead, allowed=allowed, standing=standing, v_ego=v_ego, should_stop=should_stop,
                             target_accel=target_accel, previous_accel=previous_accel, now_ns=now_ns, dt=dt,
                             lat_accel=lat_accel, curvature=curvature)
    target_accel, should_stop = self._lead_go_inputs(lead, lead_go, allowed=allowed, standing=standing, v_ego=v_ego,
                                                     should_stop=should_stop, target_accel=target_accel,
                                                     previous_accel=previous_accel, now_ns=now_ns,
                                                     creep_travel_m=creep_travel_m)  # KOVA kova_jamfix_1223 ②
    out, stop = self._constrain(lead, allowed=allowed, standing=standing, v_ego=v_ego, should_stop=should_stop,
                                target_accel=target_accel, previous_accel=previous_accel, now_ns=now_ns, dt=dt,
                                lat_accel=lat_accel, curvature=curvature)
    if self.lead_go_model_used is not None and not lead_go.model_should_stop and lead_go.model_accel >= out:
      self._lead_go_end()  # (1) the model asks for at least what we give: it is back from the next frame with the same value
    return out, stop

  def _constrain(self, lead: LeadObservation | None, *, allowed: bool, standing: bool, v_ego: float, should_stop: bool,
                 target_accel: float, previous_accel: float, now_ns: int, dt: float,
                 lat_accel: float = 0.0, curvature: float = 0.0) -> tuple[float, bool]:
    if not allowed:
      self.reset()
      return target_accel, should_stop
    # KOVA kova_standrelease_1208 (janpoo 12/08 10:43:14 정할 것 1 A, 11:17:09 승인): standing, the stop that comes in counts as on
    # until it has been off for the reaction's confirm (every way to let the brakes go below, the target as it comes in).
    # KOVA: 서 있을 때 서라가 0.5초 넘게 이어서 꺼져야 아래 놓는 길로 감(그전엔 서라 참·목표 그대로).
    should_stop, release_from = self._stand_release(standing, should_stop, v_ego, previous_accel, now_ns)
    if standing and (self.phase == LaunchPhase.idle or (self.phase in (LaunchPhase.ramp, LaunchPhase.turn) and self.moved)):
      self._stop()
    elif not standing:
      turning = self._update_turn(lat_accel, curvature, now_ns)
      if self.phase == LaunchPhase.idle:
        if not turning:
          return target_accel, should_stop
        self.moved = True  # a turn while driving: no launch hold or creep cap
      elif not turning and v_ego >= RELEASE_SPEED_BP[-1] and (not self.after_turn or should_stop or
                                                               target_accel <= self.accel_limit(v_ego, previous_accel, dt)):
        # after a turn, done once nothing is cut any more: no step from a rise still limited (a turn left above 40 km/h);
        # a launch ends at 40 km/h as approved
        self.reset()
        return target_accel, should_stop
      self.phase = LaunchPhase.turn if turning else LaunchPhase.ramp
      self.after_turn = self.after_turn or turning
      if v_ego >= MOVED_SPEED:
        self.moved = True

    waits_on_lead = self.reaction.lead_hold_ns is not None
    if not waits_on_lead:
      self.departure.reset()
      self.lead_clear_since = None
    elif standing:
      self.departure.observe(lead, standing)
      if not self.departure.moving:
        self.lead_clear_since = None

    # standing (also released but not yet rolling): hold while the planner wants to move and a hold is not over. The
    # holds count while the target stays positive, also when the planner's own stop flickers (a target under 0.1 m/s^2
    # at a standstill is a stop): otherwise holding at 0 would keep the next plan under 0.1 and restart the hold.
    if standing:
      if target_accel <= 0.0:
        if self.go_since is not None:
          self.idle_since = now_ns if self.idle_since is None else self.idle_since
          if now_ns - self.idle_since >= GO_FORGET_NS:
            self.go_since = self.idle_since = None
        self.phase = LaunchPhase.stopped if self.go_since is None else LaunchPhase.hold
        self.lead_clear_since = None
        # a stopped lead stands ahead: keep the stop request as the lead restart response did
        return target_accel, should_stop or (waits_on_lead and self.departure.armed)
      self.idle_since = None
      if self.go_since is None:
        self.go_since = now_ns
      if self.departure.confirmed and self.lead_clear_since is None:
        self.lead_clear_since = now_ns
      if not self._released(now_ns):
        self.phase = LaunchPhase.hold
        return 0.0, True
      self.phase = LaunchPhase.ramp

    if should_stop:
      return target_accel, should_stop
    turn_lat = lat_accel if self.phase == LaunchPhase.turn else None
    # KOVA kova_standrelease_1208: the frame that lets go after the confirm rises from where the stop first went off (as without it).
    # KOVA: 0.5초 채워 놓는 프레임은 서라가 처음 꺼진 때 값에서 칸별 오름(확인 없을 때와 같은 출발).
    rise_from = previous_accel if release_from is None else release_from
    out = min(target_accel, self.accel_limit(v_ego, rise_from, dt, turn_lat))
    # KOVA kova_standrelease_1208 (janpoo 12/08 12:43:25 정할 것 2 C): after a held stop at most stand_release_jerk (level 1: level 2's
    # pace) until the rise reaches what it gives without it, then as before. KOVA: 1칸도 2칸 빠르기로 따라잡고 따라잡은 뒤로는 그대로.
    if self.stand_catch_up:
      caught = max(rise_from, 0.0) + self.reaction.stand_release_jerk * dt
      if caught >= out:
        self.stand_catch_up = False
      else:
        out = caught
    # lowered under the stop line: keep the stop request like the planner does for its own candidates (0.1 m/s^2 below
    # 0.3 m/s); before the car moves the line is the creep cap, so the brakes go only with the full creep acceleration
    # and a slow rise never stands on the slope with almost no acceleration (no roll back)
    r = self.reaction
    line = r.creep_accel if r.creep_accel is not None and not self.moved else None
    stop = out < target_accel and (should_stop_at(v_ego, out) or (line is not None and v_ego < 0.3 and out < line))
    return out, stop
