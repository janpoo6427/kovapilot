"""KOVA kova_smallfirst_1217: the small model first, the big (eGPU) model taken over at a standstill or with nothing engaged.

janpoo 12/17 08:08:24 (thread 1582889120886292511): D1 '응' (a switch, off by default: the small model runs at once, the big one
goes on loading behind and takes over when it is ready), D3 '자연스럽게 넘어간다면 안막아도 될듯' (nothing held back after the
hand-over), D4 '측정한 뒤 문제가 있는지 먼저 확인' (no rule going back to waiting for the big model: the lines below measure it, the
stock modeldLagging stays), D5 (the tinygrad compile cache untouched); D2 after the carrot and sunny look (kova_d2peer_1217):
janpoo 09:17:12 'B 로만 진행해' - the hand-over only at a full standstill or with nothing engaged (never while engaged and moving,
never while the driver steers), the model's steering curvature and its acceleration joined over JOIN_SECONDS from that frame.
The parent 12/17 09:0x: four carrot ways, each turned off by one constant (on by default): (a) fresh car inputs
(CHECK_FRESH_INPUTS), (b) a full standstill (STRICT_STANDSTILL), (c) the small model's late frames counted while the big one
loads (COUNT_LATE), (d) the big model run on zeros before it takes over (PRE_RUN). On the 07:31 start of 12/17 the big model took
28.0 s and Getting Ready 28.7 s; the start of 00:34 that ran the small model only had Getting Ready for 5.0 s (kova_readyslow_1217).

With the switch on (SMALL_MODEL_FIRST_KEY, under the labs switch, read once when modeld starts) and an eGPU:
1. modeld loads the small model first and runs it at once. The stock big model loader thread starts after it, and a watcher thread
   (made before modeld turns realtime, so the threads it starts keep normal scheduling) waits for it as the stock join did
   (BIG_MODEL_TIMEOUT), runs it PRE_RUNS times on zeros (PRE_RUN) - with the big model in its child process and PRE_RUN_AT_HANDOVER
   not here but at the hand-over (3.) -, records the load (KovaModelProvenance) and gives it to the frame loop - or keeps the small
   model for this start when a pre-run is slow or fails.
2. ChestnutLoading stays set while the small model runs (the screen shows the big model loading). selfdrived (the same switch)
   counts a live small model modelV2 as not loading: bigModelLoading does not block the entry, and modeldLagging and the comm checks
   come back 5 s after the small model started, as they do after a stock load (kovapilot/addon/selfdrived.py).
3. Each frame with the big model ready, handover_reason() says whether this is the moment: not while the driver steers; not while
   the car moves in reverse or neutral ('gear', kova_revgear_1221 below - standing still there, or in park, the rules go on); at once
   with neither steering nor acceleration active ('not_engaged', also while moving) - but not in the last of a stop, at or under
   STANDSTILL_SPEED or with the car's standstill flag and not yet standstill() ('rolling', kova_revgear2_1221 below) - or at a full
   standstill ('standstill'); otherwise ('driving') the small model goes on, no limit. Then only with fresh car inputs
   (CHECK_FRESH_INPUTS). The waits are
   logged when they change and once a minute; the wait in seconds goes into the hand-over line. kova_prerunrt_1218: with the big
   model in its child process (PRE_RUN_AT_HANDOVER) the first such frame runs the pre-runs instead, in this frame loop: the child
   moved to modeld's place first (RUN_CORE, RUN_PRIO), at most PRE_RUN_BUDGET_S in all, judged as before; that frame is still the
   small model's, the hand-over comes at the next frame the conditions allow (no second pre-run); a failure is 5. kova_prerunrt_1218
   2부: the camera frames that came while they held the frame loop are not dropped frames - after that frame (passed or failed)
   modeld counts its next frames' drops from zero, as after its own fallback to the small model (pre_run_paused, run_count = 0).
   kova_prerunrt_1218 3부: the frame right after that one, at a full standstill (standstill(), the hand-over rule's), sends its pose
   (cameraOdometry) with no dropped frames - standing, the frames missed moved nothing (pose_still_after_pause); moving (a hand-over
   with nothing engaged), the frames after it, off: the stock rule (not valid after dropped frames, as before).
   kova_prerunrt_1218 4부: failed (slow, the budget or an error), the child's main thread goes back to its loading place the moment
   the frame loop stops waiting, before the child is stopped (_child_back: big_model_proc.BigModelProxy.kova_go_back) - its end then
   no longer holds modeld's core at modeld's priority (the pre-run line's child_back says what it did).
4. From the hand-over modeld's action (the model's own, before our additions) is joined over JOIN_SECONDS: the curvature as
   + (the small model's before - the big model's at the hand-over) * (1 - n/N) (joined()); the acceleration (JOIN_ACCEL) as if the
   0.3 s smoothing took a target going from the small model's last value to the big model's in a straight line over the same
   frames, shouldStop judged on that target. At a standstill modeld holds the curvature (MIN_LAT_CONTROL_SPEED), so both models
   send the held one: nothing to join there, the start is a stock start. Our lane centering and curve assist go on top as before,
   the lane change return still overwrites. modeld's prev_action keeps the model's own values.
5. A big model error after the hand-over takes the stock way back to the small model (ChestnutActive False, bigModelFailed). A big
   model that does not load (or takes more than BIG_MODEL_TIMEOUT, or fails its pre-runs - after the load or at the hand-over) leaves
   the small model running: one line, ChestnutLoading off, ChestnutActive untouched (no bigModelFailed: the big model never drove),
   no onroad cycle retry. kova_egpuretry_1219: with the big model in its child process, a load that failed because the eGPU was not
   ready yet (the PCIe link, a USB transfer, a MemoryError - egpu_retry) is tried again by a new child after a wait (RETRY), the small
   model driving meanwhile and the hand-over as in 3.; the line and the record (KovaModelProvenance big.loadDetail) say how it went.
Off (or no eGPU): SmallFirst says so (enabled False) and nothing here runs; modeld and selfdrived are as before.
kova_smallthread_1217 (the car 12/17 19:36, switch on: modeld died 2.28 s after the small model started, 'usage of device CPU
disallowed'): the big model loader and the watcher run with tinygrad flags of their own (tinygrad_threads.own_flags, copied from
modeld's main thread when each thread is made); the frame loop keeps the shared ones as before.
kova_carrotproc_1217 (janpoo 22:14:31 'carrot의 방식대로', 22:31:57 'A', 23:26:53 '추천대로'; BIG_PROCESS): the big ModelState is built
and run in a child process modeld starts (big_model_proc.py, through big_model() in the loader thread): modeld's threads do not run
tinygrad for it any more and never open the eGPU; the pre-runs are judged on the child's own run (PRE_RUN_TIMING, kova_carrotfinal_1218),
the round trip modeld sees (the frame copy, the signal, the child's run, the answer) still logged; from the hand-over the child
takes modeld's core and priority; when modeld leaves the big model (a failure before or after the hand-over) the child is ended and no
new one starts in this start.
kova_logfix_1218 (the car 12/18 07:53, 2a5368a15: the pre-run line's own field 'error' made cloudlog.event raise TypeError, the
watcher took it for a failure - watch_failed - and the big model was ended): the lines go through log_lines.write, which never
raises (a field of a fixed name renamed, a short line when the whole one fails); the pre-run's exception name is run_error.
kova_prerunrt_1218 (the car 12/18 18:05:22, 4d28fd9be: the child's own pre-runs 135-150 ms at its loading place, cores 0-3 nice +10,
against a limit measured at modeld's place - pre_run_slow; janpoo 18:32:10 'B'): PRE_RUN_AT_HANDOVER - the pre-runs at the first
frame the hand-over may happen, the child at modeld's place, the frame loop waiting at most PRE_RUN_BUDGET_S (3. above).
kova_prerunone_1219 (the car 12/19 11:26, ca5e96d7e: the big model loaded, its pre-runs at the hand-over 89.4-90.1 ms in the child at
modeld's place - pre_run_slow again, five starts out of five since 12/18 18:04; each pre-run was the stock warmup, a run and then the
memory cleared, judged against a one-frame limit; janpoo 12/19 12:08:15 'A'): PRE_RUN_PROBE - at the hand-over each pre-run is one run
of the big model (the child's PROBE, carrot's probe: model.run on zeros), judged as carrot does on what its caller waited for
(PRE_RUN_PROBE_TIMING, the round trip); after the five the memory is cleared once (the child's RESET, the warmup's clearing), outside
the judgement, within the same PRE_RUN_BUDGET_S - a clearing that fails or does not fit keeps the big model out (the failure way as
before). The pre-run line has each probe's round trip, the child's own run, the clearing's two times and the whole wait.
kova_revgear_1221 (the car 12/21 05:54:47, e151517a9: the hand-over with nothing engaged while backing at 0.79 m/s - its pre-runs held
the frame loop 0.26 s, the pose after them not valid as the stock rule says when moving, locationdTemporaryError, and the always-on
steering resting in reverse was turned off: 'TAKE CONTROL / Always-on Steering Off' 2 s; janpoo 12/21 07:12:09 '2. A로해줘', the plan
07:16:35 approved 08:53:07): while the car moves in reverse or neutral (MOVING_BLOCKED_GEARS) the hand-over waits ('gear', after the
driver's steering, before the rest); at a full standstill there (standstill(), park included) it goes on as before, the pose after the
pause valid there (pose_still_after_pause). Drive, the other gears and a gear not known (None: a fake input without it) as before.
kova_revgear2_1221 (the replay of 12/21 05:54:57.5 with 814cc1bb2: the hand-over in park right after the shift at 0.017-0.024 m/s with
the car's standstill flag, nothing engaged - the pose after the pause not valid there either, the same locationdTemporaryError and
'TAKE CONTROL / Always-on Steering Off' 2 s could come in park, or in drive in the last 0.3 m/s of a stop with the steering resting;
janpoo 12/21 10:23:47 '1. A', the plan 10:30:19 approved 10:47:25): with nothing engaged, at or under STANDSTILL_SPEED (controlsd's
no-steering speed, its <=) or with the car's standstill flag, and not yet standstill(), the hand-over waits ('rolling', after 'gear',
before 'not_engaged'); at the full standstill it goes on (the pose after the pause valid). Any gear. Faster with nothing engaged, the
reverse and neutral wait and engaged as before; no standstill flag (None) as before.

KOVA: 켜면(실험실 아래, 시동 때 한 번 읽음) 작은 모델 먼저 바로 → 큰 모델은 뒤에서(다 되면 가짜 입력 5번 시험) → 장푸님 09:17 'B':
완전 정차 또는 맞물림 꺼짐(달리는 중 포함)일 때만, 핸들 누름·차 입력 낡음이면 기다림, 맞물려 달리는 동안은 작은 모델 계속(상한 없음).
넘김부터 2초 동안 모델 조향 곡률·목표 가속(정차 판단 포함) 이어 붙임(우리 덧곡률은 그 위에 지금처럼, 차선 변경 복귀는 그대로 덮어씀).
넘긴 뒤 큰 모델 오류 = 지금 길. 큰 모델 실패·60초 넘음·시험 느림 = 작은 모델로 계속(bigModelFailed 0). 끄면 지금과 똑같음.
넘김 조건·잇기는 이 파일 위 상수·함수 한 자리(carrot ⓐ~ⓓ·가속 잇기 각각 상수로 끔).
kova_smallthread_1217: 큰 모델 실·지켜보는 실은 tinygrad 표시(ContextVar 값)를 실마다 따로 — 차 12/17 19:36 'usage of device CPU disallowed'.
kova_carrotproc_1217: 큰 모델은 modeld 가 띄운 자식 프로세스에서(BIG_PROCESS) — 부모는 eGPU 를 안 열고, 가짜 입력 시험은 자식 안 실행 시간으로
판정(kova_carrotfinal_1218, 부모가 본 왕복은 줄에 그대로), 넘길 때 자식이 modeld 자리(7번·FIFO 54)로, 큰 모델을 놓으면 자식 끝냄(그 시동 다시 안 띄움).
kova_logfix_1218: 기록 줄은 log_lines.write 로(어떤 경우에도 예외 안 던짐) — 차 12/18 07:53 가짜 입력 줄의 'error' 칸이 고정 칸과 겹쳐 watch_failed.
가짜 입력 예외 이름 칸 = run_error.
kova_prerunrt_1218(장푸님 18:32 'B'): 자식이면 가짜 입력 5번은 불러온 직후(0~3번·nice 10, 차 18:05 135~150 ms)가 아니라 넘길 수 있게 된 첫 장에
 modeld 장 실에서(자식을 7번·실시간으로 옮긴 뒤, 전체 0.35초 상한) — 통과면 다음 장부터 넘김, 실패면 작은 모델 계속.
kova_prerunrt_1218 2부(⑦ A): 그 장(통과·실패 모두) 뒤 modeld 는 떨어진 장 셈을 처음 10장처럼 0 부터(pre_run_paused → run_count = 0) —
 쉬는 동안 못 받은 카메라 장을 떨어진 장으로 세어 'Driving Model Lagging' 이 뜨던 것(흉내 6.8~12.5초) 없앰. 끄면·False·자식 아님 = 늘 거짓.
kova_prerunrt_1218 3부(⑧ B): 쉰 다음 장 한 장만, 완전 정차면 자세값(cameraOdometry)에 떨어진 장 0(pose_still_after_pause) — 서 있으면 쉰 0.25초도
 움직임 0, 맞물린 정차 넘김의 'TAKE CONTROL IMMEDIATELY · locationd Temporary Error' 2초 없앰. 움직이면·둘째 장부터·끄면 순정 그대로.
kova_prerunrt_1218 4부(⑨ B): 넘길 때 가짜 입력이 실패하면(느림·상한·예외) 기다림을 그만둔 곧바로·끝내기(STOP) 전에 자식 주 실을 불러오기 자리로
 (OTHER·0~3번·nice 10 이상) — 자식이 끝나는 동안 7번을 같은 우선순위로 잡아 modeld 장이 밀리던 것(흉내 98 ms·떨어진 장 1) 없앰.
 통과·끔·False·자식 아님 = 그대로.
kova_egpuretry_1219(장푸님 12/19 11:18 'carrot 처럼 준비될 때까지 기다렸다가 다시'): 자식이 못 올린 까닭이
 '아직 준비 안 됨'(PCIe 링크 안 섬·USB 전송 실패·메모리)이면
 5·10·20·30·45초 기다렸다 새 자식으로 다시(링크 5번·USB 3번·메모리 1번까지, 첫 시도에서 180초 안, eGPU USB 가 있어야) — 그동안 작은 모델이 달리고
 넘김은 지금 규칙(B) 그대로. 그 밖의 오류·60초 넘음·가짜 입력 느림 = 지금처럼 다시 안 함. 기록(big.loadDetail)에 몇 번·종류·멈춘 까닭.
kova_prerunone_1219(장푸님 12/19 12:08 'A', 차 12/19 11:26 자식 안 89~90 ms = 순정 warmup(한 장+기억칸 지우기)을 한 장 문턱에 견줌):
 넘길 때 가짜 입력 5번은 큰 모델을 한 번 돌리기만(자식 PROBE, carrot 꼴) — 판정은 modeld 가 기다린 왕복(carrot 꼴), 문턱 50 ms·끝 3번·
 7번 코어·실시간 그대로. 통과하면 기억칸 지우기(자식 RESET) 한 번(판정 밖, 같은 0.35초 안) — 실패·시간 넘김이면 안 넘김.
 기록 줄에 번마다 왕복·자식 안 ms, 지우기 ms·왕복, 합(waited_ms). 끄면(PRE_RUN_PROBE False) 7987dcc9f 그대로(warmup).
kova_revgear_1221(장푸님 12/21 07:12:09 '2. A로해줘', 계획 08:53:07 승인): R·N 움직임 = 기다림('gear', 핸들 누름 다음·나머지 앞) — 움직이는 후진
 넘김 0.26 s 멈춤 뒤 locationd 잠깐 오류로 쉬던 항시 조향이 꺼지며 TAKE CONTROL 2초(차 12/21 05:54:47). 완전히 서면(P 포함) 지금 규칙대로 넘김
 (그 뒤 자세값도 살아남). D·그 밖 기어·기어 모름(None·칸 없는 가짜 입력)은 지금과 같음.
kova_revgear2_1221(장푸님 12/21 10:23:47 '1. A', 계획 10:30:19 → 10:47:25 승인): 덜 선 순간 기다림('rolling', 'gear' 다음·not_engaged 앞) —
 조향·가속 꺼짐인데 덜 선 순간(P 로 바꾼 직후·D 로 서는 마지막 0.3 m/s 밑 = 0.3 m/s 이하 또는 차가 '섰다' 하고 아직 완전 정차 아님)에 넘기면
 쉰 다음 장 자세값이 무효 → locationd 잠깐 오류 → 켜져 있던 항시 조향 꺼짐 TAKE CONTROL 2초. 완전히 서면 넘김(자세값 살아남). 기어 상관없음.
 더 빨리 달리며 둘 다 꺼짐·R·N 기다림·맞물림은 지금 그대로, '섰다' 칸 없음(None)도 지금 그대로.
kova_egpub1_1224 (janpoo 12/24 06:42:55 글 1585412416089366813 '1과 2를 먼저하자. 결과를 보고 3을 고민하자' = the parent's
06:38:46 글 1585411370596311155 1번 'carrot처럼 가짜 입력을 장 루프 밖으로'; the car 12/23 0850 22421.57: the pre-runs at the hand-over
held the frame loop 297 ms, the hand-over while rolling at 21.9 km/h with nothing engaged, locationdTemporaryError at that frame):
PRE_RUN_BEHIND - the same moment, the first frame the hand-over may happen (the rule above unchanged), only starts them: a thread the
watcher made (normal scheduling: never modeld's realtime place) asks the child to its frame core at SCHED_OTHER (under modeld's
SCHED_FIFO there: it never holds a frame) and runs the five probes and the clearing while the frame loop goes on with the small model,
each judged as if alone at that place (the child's run less the time it waited for a CPU). Passed: the hand-over at the first frame its
rule allows after them, its realtime request one way - the frame loop waits for nothing; failed (slow, no answer, an error, the
clearing, or a small model frame late meanwhile, carrot's _watch): the child back to its loading place at once, the small model this
start. No frame held: pre_run_paused and pose_still_after_pause stay off. The first FIRST_FRAMES big model frames' times go into the
line that ends the join (joined; the stock fallback's fell_back when it comes first). False, or a proxy without kova_place, or no such
thread: the frame loop's pre-runs as before.
KOVA kova_egpub1_1224(장푸님 12/24 06:42 '1과 2를 먼저'): 넘길 수 있게 된 첫 장은 가짜 입력을 '시작'만 — 지켜보는 실이 만든 실이
 자식을 7번·SCHED_OTHER(modeld FIFO 54 밑)로 두고 PROBE 5번·RESET, 장 루프는 작은 모델로 계속(기다림 0). 판정 = 자식 한 번 시간에서
 CPU 차례를 기다린 시간을 뺀 값(끝 3번 50 ms 그대로). 통과면 규칙이 허락하는 다음 장에 넘김(RT 한 방향), 실패·도는 동안 작은 모델 늦음이면
 자식을 곧바로 불러오기 자리로·그 시동 작은 모델. 쉰 장 없음(pre_run_paused·pose_still_after_pause 안 켜짐). 넘긴 뒤 첫 10장 시간은 joined 줄에
 (먼저 되돌아가면 fell_back 줄에) first 칸으로.
 끄면(False)·kova_place 없는 대리 객체·그 실 없음 = e0dfacd41 그대로(장 루프 안 가짜 입력).
kova_egpu3ga_1224 (janpoo 12/24 08:25:40 글 1585438273130467440 'carrot에서 적용해서 쓰고 있으니 어느정도 검증된 방법이라 판단하고 3.가 까지
적용해보자', 08:31:58 글 1585439859038752821 '1. B / 2. 1 / carrot 방식의 빅 모델 전환까지 적용하고 차량에서 실제 테스트를 해보자' = the parent's
06:38:46 글 1585411370596311155 3(가): carrot's way while driving - the hand-over when the driver puts a force on the wheel; with B1 above,
kova_egpub1_1224, not on its own): (1) MOVING_PRESS_HANDOVER (moving_press_reason, seen before handover_reason - its source and answers
stay 287ea6e9e's) - engaged (steering or acceleration) and moving (not standstill()) with the
driver's force on the wheel the hand-over comes at that frame ('steering'; carrot's model_join.may_join takes steeringPressed), the hand
takes what the switch moves; not with a turn signal on (PRESS_WAIT_BLINKER: 'blinker' - a lane change's push is a force on the wheel too;
not in carrot); R and N moving wait as before (the gear rule first, still 'steering'), standing or with nothing engaged the force still
waits ('steering') and the rest as before, the 2 s join as before. (2) PRE_RUN_AHEAD - carrot's egpu_recovery: the pre-runs behind the
frame loop start right after the load (the first frame that sees it), a round that passed is used READY_S (carrot's READY_SECONDS): a
frame the rule allows within it hands over at that frame; unused it expires and a new round starts behind (not a failure); a slow or
disturbed round failed alone - the next ROUND_DELAYS_S later (carrot's DELAYS), ROUNDS of them the small model this start; an error,
NaN, no answer or the clearing failing: the small model this start at once. Each round its own thread: the first the watcher's, the
next ones made by the frame loop, each first dropping to the watcher's scheduling (carrot's background_scheduling). (3) QUIET_FIRST -
the first frame of a hand-over while moving: its answer at most MOVING_FIRST_WAIT_S (0.080 s, under FRAME_WAIT_S; not the 0.5 s of a standstill); late
or failed, the quiet way back (the big model
never drove, the stock 'Big Model Failed' soft disable not for that): that frame no output, the small model from the next, ChestnutActive
never on (it goes on at the first good big frame), the child back then ended, the small model this start, one line (big_failed:
first_frame_late / first_frame_failed); from the second frame the stock fallback as before. All off: 287ea6e9e.
KOVA kova_egpu3ga_1224(장푸님 12/24 08:25:40 '3.가 까지 적용', 08:31:58 '1. B · carrot 방식의 빅 모델 전환까지 적용하고 차량에서 실제 테스트'):
 ① 맞물려(조향 또는 가속) 움직이는 중 핸들 힘 = 그 장에 넘김('steering', 넘기는 순간 튀는 것을 손이 받음), 깜빡이 켜짐이면 기다림('blinker', 차선 변경 밀기),
 R·N 움직임·정차·꺼짐 중 핸들 힘은 기다림 그대로('steering'), 2초 이어 붙이기 그대로.
 ② 불러온 직후 배경 판(B1 길) → 통과는 30초 동안만, 그 안 넘겨도 되는 장에서 바로 넘김 · 30초 지나면 새 판(실패 아님) · 느림·도는 동안 늦음은
 그 판만 실패 → 10·30초 뒤 다시, 3판 실패면 그 시동 작은 모델 · NaN·예외·답 없음·RESET 실패는 곧바로.
 ③ 움직이며 넘긴 첫 장 상한 0.1초, 늦거나 실패면 조용한 되돌림(그 장 출력 없음·다음 장부터 작은 모델·ChestnutActive 안 켬·Big Model Failed 없음),
 둘째 장부터는 순정 되돌림 그대로. 정차 넘김은 0.5초·순정 그대로. 다 끄면 287ea6e9e.
"""
import math
import os
import threading
import time
from collections.abc import Callable

from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.common.swaglog import cloudlog
from openpilot.kovapilot.models import log_lines
from openpilot.kovapilot.models.tinygrad_threads import own_flags
from openpilot.selfdrive.controls.lib.drive_helpers import should_stop

SMALL_MODEL_FIRST_KEY = "labs.small_model_first"

# ---- the hand-over rule, in one place (janpoo 12/17 09:17:12 'B') ------------------------------------------------------------
# KOVA: 넘김 조건·잇기 — 바꿀 때는 여기만
STRICT_STANDSTILL = True  # carrot (b): a standstill is carState.standstill with |vEgo| < STRICT_STANDSTILL_SPEED / False: vEgo < 0.3
STRICT_STANDSTILL_SPEED = 0.01  # m/s
STANDSTILL_SPEED = 0.3  # m/s: the standstill with STRICT_STANDSTILL off (modeld holds the curvature below it)
# kova_revgear_1221 (janpoo 12/21 07:12:09 '2. A'): the gears the hand-over waits in while the car moves (standing still there, it may)
# KOVA: 움직이는 동안 넘김을 기다리는 기어 = 후진·중립만(완전히 서면 넘김) — P·D·그 밖 기어·모름은 지금 그대로
MOVING_BLOCKED_GEARS = (car.CarState.GearShifter.reverse, car.CarState.GearShifter.neutral)
CHECK_FRESH_INPUTS = True  # carrot (a): FRESH_INPUTS valid and newer than FRESH_S at the hand-over / 차 입력 새것일 때만
FRESH_INPUTS = ("carState", "selfdriveState", "carControl")
FRESH_S = 0.25
COUNT_LATE = True  # carrot (c): the loading line counts the small model's late frames (no going back to waiting, D4) / 늦음 셈
LATE_WORK_S = 0.050  # one frame's model work (modelExecutionTime) over this
LATE_GAP_S = 0.100  # the time between two modelV2 over this
PRE_RUN = True  # carrot (d): the big model run PRE_RUNS times on zeros once loaded (its warmup: the memory cleared each time); the last
                # PRE_RUN_CHECKED each under PRE_RUN_MAX_S or it does not take over this start / 넘기기 전 가짜 입력 시험
PRE_RUNS = 5
PRE_RUN_CHECKED = 3
PRE_RUN_MAX_S = 0.050  # one frame (the big model ran 41.6 ms a frame on average on 12/17 07:31, kova_readyslow_1217)
# kova_carrotproc_1217: with the big model in its child process a pre-run is judged on one of three times. 'child' (the default,
# kova_carrotfinal_1218: janpoo 12/18 05:27:29 '다 하고' = the parent's ⑦ B): the child's own run, what a frame takes in the child
# (the frame copy and the signal after the hand-over come on top, 0.2-0.6 ms on the worker); 'round_trip' (K1-d, the default before):
# what this thread sees - the frame copy, the signal, the child's run, the answer and this thread's wake-up, which can wait for the
# small model's frame in modeld (the GIL; a frame after the hand-over is run by modeld's realtime thread, no such wait); 'answer': until the
# child's answer went (the round trip without this thread's wake-up). Without a child (BIG_PROCESS False) the round trip as before.
# The pre-run line keeps all three (ms = the round trip, child_ms, answer_ms); judged names the one used when it is not the round trip.
# KOVA: 가짜 입력 판정 시간 — 자식 안 실행(기본, ⑦ B) / 부모가 본 왕복(앞 기본) / 자식 답이 나간 때까지. 줄에는 셋 다.
PRE_RUN_TIMING = "child"
# kova_prerunrt_1218 (janpoo 12/18 18:32:10 'B'): with the big model in its child process (BIG_PROCESS, a proxy with kova_child) the
# pre-runs are run by the frame loop at the first frame the hand-over may happen (handover_reason and CHECK_FRESH_INPUTS, as the
# hand-over itself), after the child moved to its frame place (RUN_CORE, RUN_PRIO - the place PRE_RUN_MAX_S was measured at), not by
# the watcher right after the load at the loading place (cores 0-3, nice +10: 135-150 ms on the car 12/18 18:05:22). Judged as before;
# passed: the hand-over at the next frame its conditions allow; failed: the small model this start. False: as 4d28fd9be (the watcher).
# KOVA: 가짜 입력 5번을 넘길 수 있게 된 첫 장에 modeld 장 실에서(자식을 7번·실시간으로 옮긴 뒤) — 끄면(False) 4d28fd9be 그대로(불러온 직후)
PRE_RUN_AT_HANDOVER = True
# the frame loop waits for those pre-runs at most this long in all (each call at most the rest of it, never the 60 s load wait):
# modelV2 stops for about one frame + this (the alive limit is 10 / 20 Hz = 0.5 s). KOVA: 넘길 때 가짜 입력 전체 상한(modelV2 0.5초 안)
PRE_RUN_BUDGET_S = 0.35
# kova_prerunone_1219 (janpoo 12/19 12:08:15 글 1583682348275212349 'A로 작업해줘', the parent's A 12:02 글 1583680884270436534):
# with PRE_RUN_AT_HANDOVER and the big model's proxy (kova_probe) each pre-run is one run of the big model - the child's PROBE, the
# stock run only, the answer read back - as carrot's probe (egpu_recovery prepare_candidate: model.run on zeros five times, the last
# three each within 50 ms, then reset_after_probe once), not the stock warmup (a run and the memory cleared, the car 12/19 11:26:
# 89.4-90.1 ms in the child). Judged on PRE_RUN_PROBE_TIMING: 'round_trip' as carrot (it times model.run from its caller: the frame
# copy, the call, the child's run, the answer) - what modeld waits for in a frame after the hand-over (FRAME_WAIT_S counts the same);
# the frame loop runs them itself, so no wake-up wait of another thread in it (the reason for 'child' after the load, ⑦ B);
# 'child' / 'answer' as PRE_RUN_TIMING. After the five the memory they moved on is cleared once (kova_reset: the child's RESET, the
# warmup's clearing), not judged, within the rest of PRE_RUN_BUDGET_S: a clearing that raises or does not fit keeps the big model
# out this start (pre_run_failed / pre_run_slow). False: as 7987dcc9f (the warmup); a proxy without kova_probe: the warmup as before.
# KOVA: 넘길 때 가짜 입력 = 한 번 돌리기만(자식 PROBE, carrot 꼴) 5번, 판정 = modeld 가 기다린 왕복(carrot 꼴), 통과면 기억칸 지우기 한 번(판정 밖,
# 같은 0.35초 안, 실패·시간 넘김이면 안 넘김). 끄면(False) 7987dcc9f 그대로(warmup).
PRE_RUN_PROBE = True
PRE_RUN_PROBE_TIMING = "round_trip"
RESET_STOPS = ("reset_budget", "reset_error")  # the pre-run line's stop when the clearing after the probes failed
# kova_egpub1_1224 (janpoo 12/24 06:42:55 글 1585412416089366813 '1과 2를 먼저하자' = the parent's 06:38:46 글 1585411370596311155 1번):
# with PRE_RUN_AT_HANDOVER, PRE_RUN_PROBE and a proxy with kova_place the pre-runs come at the same moment - the first frame the hand-over
# may happen - but that frame only starts them: a thread the watcher made (normal scheduling, never modeld's realtime place) asks the child
# to RUN_CORE at SCHED_OTHER (kova_place: under modeld's SCHED_FIFO frame loop there, a realtime thread always runs first) and runs the
# PRE_RUNS probes (each at most CALL_WAIT_S) and the clearing while the frame loop goes on with the small model. Each probe is judged as
# 'alone': the child's run less the time it waited for a CPU (its schedstat run_delay; the child's kernel not counting it: less the frame
# loop's CPU time meanwhile; that not known either: the run itself) - the last PRE_RUN_CHECKED each at most PRE_RUN_MAX_S as before.
# Passed: the hand-over at the first frame its rule allows after them (as after the paused frame before), its RT request one way.
# Failed - slow, no answer, an error, the clearing, or a small model frame late meanwhile (work over LATE_WORK_S, modelV2 apart more than
# LATE_GAP_S, a camera frame dropped: carrot's _watch, MAX_INTERNAL_WORK .05 / MAX_PUBLICATION_GAP .1 / dropped) - the child back to
# its loading place at once (kova_go_back), the small model this start (pre_run_slow / pre_run_failed / pre_run_disturbed). No frame
# held: pre_run_paused and pose_still_after_pause stay off. False: as e0dfacd41 (the frame loop runs them).
# KOVA: 넘길 때 가짜 입력을 장 루프 밖으로(지켜보는 실이 만든 실이 부름, 자식은 7번·SCHED_OTHER) — 그 장은 시작만, 통과 뒤 맞는 장에 넘김,
# 판정 = CPU 차례 기다림을 뺀 한 번 시간(끝 3번 50 ms), 도는 동안 작은 모델이 늦으면 멈춤. 끄면(False) e0dfacd41 그대로.
PRE_RUN_BEHIND = True
FIRST_FRAMES = 10  # kova_egpub1_1224: the big model's first frames after the hand-over in the joined line / 넘긴 뒤 첫 장들(joined 줄)
# kova_egpu3ga_1224 (janpoo 12/24 08:25:40 글 1585438273130467440 '3.가 까지 적용', 08:31:58 글 1585439859038752821 'carrot 방식의 빅 모델 전환까지
# 적용하고 차량에서 실제 테스트' = the parent's 06:38:46 글 1585411370596311155 3(가)): engaged (steering or acceleration) and moving
# (not standstill()) with the driver's force on the wheel the hand-over comes at that frame ('steering' - carrot's model_join.may_join);
# R and N moving still wait (the gear rule first), standing or with nothing engaged the force still waits ('steering'). False: 287ea6e9e.
# KOVA: 맞물려 움직이는 중 핸들 힘 = 그 장에 넘김(끄면 287ea6e9e 규칙 그대로)
MOVING_PRESS_HANDOVER = True
# ... but not with a turn signal on (carState.leftBlinker or rightBlinker): a lane change's push is a force on the wheel too - the big
# model with its memory empty never takes over in the middle of one ('blinker'). Not in carrot (the parent's). False: the force alone.
# KOVA: 깜빡이 켜짐이면 핸들 힘이어도 기다림(차선 변경 밀기, carrot 에 없음 — 부모가 더함)
PRESS_WAIT_BLINKER = True
# kova_egpu3ga_1224 (carrot's egpu_recovery): with PRE_RUN_BEHIND the rounds of pre-runs start right after the load (the first frame the
# frame loop sees it), not at the first frame the hand-over may happen; a round that passed is used READY_S (carrot READY_SECONDS): a
# frame the rule allows within it hands over at that frame; unused, it expires and a new round starts behind (not a failure); a round
# slow (a judged probe over PRE_RUN_MAX_S) or disturbed (a small model frame late meanwhile) failed alone - the next one ROUND_DELAYS_S
# [n - 1] after the n-th (carrot's DELAYS), ROUNDS of them the small model this start; an error, a NaN, no answer or the clearing
# failing: the small model this start at once, as before. False: 183792dbe's (the first frame the hand-over may happen starts the only one).
# KOVA: 불러온 직후 배경 판 · 통과 30초 유효(그 안 맞는 장에 바로 넘김) · 만료면 새 판 · 느림·늦음 10·30초 뒤 다시, 3판 실패면 작은 모델
PRE_RUN_AHEAD = True
READY_S = 30.  # carrot READY_SECONDS: a passed round is used this long / 통과 결과를 쓰는 초
ROUND_DELAYS_S = (10., 30., 60.)  # carrot DELAYS: after the n-th failed round the next this much later / n번째 실패 뒤 다음 판까지
ROUNDS = 3  # slow or disturbed rounds that keep the big model out of this start (the first right after the load) / 실패 판 수 상한
# kova_egpu3ga_1224: the first frame of a hand-over while moving (not standstill()) waits MOVING_FIRST_WAIT_S (0.080 s, under big_model_proc.FRAME_WAIT_S 0.100,
# not FIRST_FRAME_WAIT_S 0.5 s - the child is at its frame core since its round, only its policy moves at the RT); late or failed (no
# answer, a NaN, an error) the quiet way back: the big model never drove - no output that frame, the small model from the next one,
# ChestnutActive never on (set at the first good big frame of such a hand-over), so no bigModelFailed; the child back then ended, none
# again this start, one big_failed line (first_frame_late / first_frame_failed). From its second frame the stock fallback as before; a
# standstill hand-over as before. False: 183792dbe's. KOVA: 움직이며 넘긴 첫 장 0.08초 상한·조용한 되돌림(끄면 183792dbe)
QUIET_FIRST = True
MOVING_FIRST_WAIT_S = 0.080  # janpoo 12/24 ① B: under big_model_proc.FRAME_WAIT_S 0.100 / 움직이며 넘긴 첫 장 상한(장푸님 ① B 0.080초)
JOIN_SECONDS = 2.0  # the model curvature and acceleration joined over this (0: no join) / 이어 붙이는 초
JOIN_ACCEL = True  # janpoo B (the parent 09:1x): the acceleration and shouldStop joined too / 목표 가속·정차 판단도 이어 붙임
JOIN_ACCEL_DONE = 0.005  # m/s^2: the acceleration join ends once its part is under this after JOIN_SECONDS
LOADING_CLEAR_FRAMES = 20  # big model frames sent before ChestnutLoading goes off (the screen sees modelV2.big first)
DEFER_LOG_S = 1.0  # a waiting line at most this often (only when the reasons change) / 기다림 줄은 까닭 바뀔 때만
DEFER_REPEAT_S = 60.0  # and once a minute with the same reasons (a long highway) / 같은 까닭이면 1분에 한 번
SUMMARY_S = 1.0  # the small model's line while the big one loads / 불러오는 동안 1초 요약
# kova_carrotproc_1217 (janpoo 22:31:57 'A'): the big model in a child process (big_model_proc.py); False: in the loader thread as
# 18f40ca42. KOVA: 큰 모델을 따로 프로세스에서 — 끄면(False) 18f40ca42 의 실 꼴 그대로
BIG_PROCESS = True
# kova_egpuretry_1219 (janpoo 12/19 11:18:02 글 1583669710535397440 'carrot 처럼 준비될 때까지 기다렸다가 다시 시도'): with the big model in
# its child process a load that failed because the eGPU was not ready yet is tried again by a new child after a wait - its kinds, waits
# and limits in kovapilot/models/egpu_retry.py (RETRY ... RETRY_WINDOW_S), the small model driving meanwhile, the hand-over rule as above.

LOADING, READY, BIG, DONE = "loading", "ready", "big", "done"


def read_small_model_first(params) -> int:
  """The saved SMALL_MODEL_FIRST_KEY (0 off, 1 on). Never raises: 0 then."""
  try:
    from openpilot.kovapilot.config.kova_params_cache import kova_values
    value = kova_values(params)[SMALL_MODEL_FIRST_KEY]
    return value if type(value) is int and value in (0, 1) else 0
  except Exception:
    return 0


def small_model_first_running(params) -> bool:
  """The switch as the car runs it: on only with the labs switch on too (the definition's one judgement,
  config/setting_conditions.py). modeld and selfdrived read it once when they start. Never raises: off then."""
  try:
    from openpilot.kovapilot.config.kova_params import bundled_setting
    from openpilot.kovapilot.config.kova_params_cache import kova_values
    from openpilot.kovapilot.config.setting_conditions import setting_effective
    return setting_effective(bundled_setting(SMALL_MODEL_FIRST_KEY), kova_values(params)) == 1
  except Exception:
    return False


def standstill(v_ego: float, car_standstill: bool) -> bool:
  """carrot (b) with STRICT_STANDSTILL: the car says it stands and |vEgo| < STRICT_STANDSTILL_SPEED; else vEgo < STANDSTILL_SPEED.
  KOVA: 정차 — 완전 정차(차가 섰다고 함·0.01 m/s 밑) 또는(끄면) 0.3 m/s 밑."""
  if STRICT_STANDSTILL:
    return bool(car_standstill) and abs(v_ego) < STRICT_STANDSTILL_SPEED
  return v_ego < STANDSTILL_SPEED


def handover_reason(*, lat_active: bool, long_active: bool, v_ego: float, car_standstill: bool,
                    steering_pressed: bool, gear_shifter=None) -> tuple[str | None, list[str]]:
  """janpoo 09:17 B: (why the hand-over is now, or None; what holds it back). Never while the driver steers ('steering'); at once
  with neither steering nor acceleration active ('not_engaged', also while moving) or at a standstill ('standstill',
  standstill()); else ('driving': engaged and moving, rolling included) it waits. KOVA: B — 핸들 누름 기다림, 맞물림 꺼짐·완전 정차
  넘김, 맞물려 움직이는 동안(굴러가는 것도) 기다림.
  kova_revgear_1221 (janpoo 12/21 07:12:09 '2. A로해줘'): after the steering one, never while the car moves in reverse or neutral
  ('gear': gear_shifter in MOVING_BLOCKED_GEARS, not standstill()) - standing still there (park too) the rules above go on. Drive,
  the other gears and a gear not known (None: a fake input without it) as before. KOVA: R·N 움직임 = 기다림(12/21 장푸님 2.A —
  움직이는 후진 넘김 0.26 s 멈춤 뒤 locationd 잠깐 오류로 쉬던 항시 조향이 꺼지며 TAKE CONTROL 2초), 완전히 서면(P 포함) 넘김,
  D·그 밖 기어·모름은 지금과 같음.
  kova_revgear2_1221 (janpoo 12/21 10:23:47 '1. A'): after the gear one, with nothing engaged never in the last of a stop - at or
  under STANDSTILL_SPEED (controlsd.py's no-steering speed, its <=) or with the car's standstill flag, not yet standstill()
  ('rolling', any gear); car_standstill None (no such flag) as before. KOVA: 덜 선 순간 기다림(12/21 장푸님 1.A — 조향·가속
  꺼짐인데 덜 선 순간(P 로 바꾼 직후·D 로 서는 마지막 0.3 m/s 밑)에 넘기면 쉰 다음 장 자세값이 무효 → locationd 잠깐 오류 →
  켜져 있던 항시 조향 꺼짐 TAKE CONTROL 2초), 완전히 서면 넘김, 기어 상관없음, '섰다' 칸 없음(None)은 지금 그대로."""
  if steering_pressed:
    return None, ["steering"]
  if gear_shifter in MOVING_BLOCKED_GEARS and not standstill(v_ego, car_standstill):
    return None, ["gear"]
  if not (lat_active or long_active):
    if car_standstill is not None and (abs(v_ego) <= STANDSTILL_SPEED or car_standstill) and not standstill(v_ego, car_standstill):
      return None, ["rolling"]  # kova_revgear2_1221: the last of a stop - the full standstill next. KOVA: 덜 선 순간 기다림
    return "not_engaged", []
  if standstill(v_ego, car_standstill):
    return "standstill", []
  return None, ["driving"]


def moving_press_reason(*, lat_active: bool, long_active: bool, v_ego: float, car_standstill: bool, steering_pressed: bool,
                        gear_shifter=None, blinker: bool = False) -> tuple[str | None, list[str]] | None:
  """kova_egpu3ga_1224 (janpoo 12/24 08:25:40 '3.가 까지 적용', 08:31:58 'carrot 방식의 빅 모델 전환까지'; MOVING_PRESS_HANDOVER): the one
  cell of the rule that changed, seen before handover_reason (its source and answers stay 287ea6e9e's): the driver's force on the wheel
  with steering or acceleration engaged, the car moving (not standstill()) and not in R or N is the moment ('steering' - carrot's
  model_join.may_join takes steeringPressed; the hand takes what the switch moves) - but with a turn signal on (blinker: carState
  leftBlinker or rightBlinker; PRESS_WAIT_BLINKER) it waits ('blinker': a lane change's push). Any other frame, the switch off too: None
  - handover_reason's answer (the force standing, with nothing engaged or moving in R or N still waits there, 'steering').
  KOVA: 바뀐 칸 하나만 — 맞물려 움직이는 중(R·N 아님) 핸들 힘 = 넘김('steering', 깜빡이면 'blinker' 기다림), 그 밖(끔 포함) None =
  handover_reason 답 그대로(정차·꺼짐·R·N 움직임 중 핸들 힘은 지금처럼 'steering' 기다림, 287ea6e9e)."""
  if not (MOVING_PRESS_HANDOVER and steering_pressed and (lat_active or long_active)):
    return None
  if standstill(v_ego, car_standstill) or gear_shifter in MOVING_BLOCKED_GEARS:
    return None
  return (None, ["blinker"]) if PRESS_WAIT_BLINKER and blinker else ("steering", [])


def stale_inputs(sm, now_ns: int) -> list[str]:
  """carrot (a): the FRESH_INPUTS that are not valid or older than FRESH_S (sm: modeld's SubMaster). KOVA: 새것 아닌 차 입력."""
  limit = int(FRESH_S * 1e9)
  return [s for s in FRESH_INPUTS if not (sm.valid[s] and 0 <= now_ns - sm.logMonoTime[s] <= limit)]


def pre_run_ok(seconds: list[float], error: str | None) -> bool:
  """carrot (d): all PRE_RUNS ran and the last PRE_RUN_CHECKED each took at most PRE_RUN_MAX_S. KOVA: 가짜 입력 시험 통과."""
  return error is None and len(seconds) == PRE_RUNS and all(s <= PRE_RUN_MAX_S for s in seconds[-PRE_RUN_CHECKED:])


def join_frames() -> int:
  """The frames of the join (JOIN_SECONDS at the model rate). KOVA: 이어 붙이는 장 수(2초 = 40장)."""
  return max(0, int(round(JOIN_SECONDS / DT_MDL)))


def joined(value: float, delta: float, n: int, frames: int) -> float:
  """The curvature n frames after the hand-over: delta (the small model's before - the big model's at the hand-over) going down to 0
  in a straight line over frames, then the value as it is. KOVA: 넘김 n 장 뒤 곡률 = 그 장 값 + 차이 x (1 - n/장 수)."""
  if n >= frames or frames <= 0:
    return value
  return value + delta * (1. - n / frames)


def _cloudlog_line(phase: str, fields: dict) -> None:
  # error: logmessaged keeps it in the qlog too (errorLogMessage); modelV2 itself is not in the qlog. kova_logfix_1218: never raises
  # (log_lines.write) - a log line is never a failure of the big model
  log_lines.write(cloudlog, "kova_smallfirst", phase, fields, error=True)


def _round(value):
  return round(value, 6) if isinstance(value, float) else value


def _ms(seconds) -> float | None:
  return None if seconds is None else round(float(seconds) * 1e3, 1)


def _thread_cpu(ident: int) -> Callable[[], float] | None:
  """kova_egpub1_1224: a reader of thread ident's CPU seconds (its POSIX CPU clock), None where there is none.
  KOVA: 그 실이 쓴 CPU 초를 읽는 함수(없으면 None)."""
  try:
    clk = time.pthread_getcpuclockid(ident)
    time.clock_gettime(clk)
  except Exception:
    return None
  return lambda: time.clock_gettime(clk)


def alone(run: float | None, rq: float | None, loop: float | None) -> tuple[float, str]:
  """kova_egpub1_1224: a probe behind the frame loop as if alone at its place, and what it was taken from: the child's run less the
  time it waited for a CPU (rq, its schedstat run_delay: 'rq'), else less the frame loop's CPU time meanwhile (loop: 'loop' - the only
  realtime thread on that core), else the run itself ('run'); 9 s with no run. A busy wait the frame loop cut into still ran the eGPU
  meanwhile, so it can come out a little short. KOVA: 혼자 돌았다면 시간 = run - CPU 차례 기다림(없으면 modeld 장 실 CPU 를 뺀, 그것도 없으면 run)."""
  if run is None:
    return 9., "none"
  if rq is not None:
    return max(0., run - rq), "rq"
  if loop is not None:
    return max(0., run - loop), "loop"
  return run, "run"


class SmallFirst:
  """modeld's side of the switch. Off (enabled False): begin() says so and pick()/join() hand back what they get."""

  def __init__(self, enabled: bool, *, params=None, models=None, clock: Callable[[], float] = time.monotonic,
               clock_ns: Callable[[], int] = time.monotonic_ns, timer: Callable[[], float] = time.perf_counter,
               log_line: Callable[[str, dict], None] | None = None, long_smooth_s: float = 0.3, timeout: float = 60.,
               sleep: Callable[[float], bool] | None = None, present: Callable[[], bool] | None = None,
               retry_line: Callable[[str, dict], None] | None = None, loop_cpu: Callable[[], float] | None = None):
    self.enabled = bool(enabled)
    self.params = params
    self.models = models  # modeld's ModelChoice (kovapilot/addon/modeld.py): the KovaModelProvenance record
    self.clock = clock
    self.clock_ns = clock_ns  # logMonoTime's clock (CHECK_FRESH_INPUTS)
    self.timer = timer  # the pre-runs (PRE_RUN)
    self.log_line = log_line if log_line is not None else _cloudlog_line
    # modeld's acceleration smoothing (LONG_SMOOTH_SECONDS): the share of a step it takes in one frame
    self.alpha = 1. - math.exp(-DT_MDL / long_smooth_s) if long_smooth_s > 0 else 1.
    self.timeout = timeout
    self.frames = join_frames()
    self.state = LOADING if self.enabled else DONE
    self.t0 = clock()  # modeld's 'loading model'
    self.t_big: float | None = None  # the big loader started
    self.t_ready: float | None = None  # the frame loop saw the big model ready
    self.result: tuple | None = None  # (model or None, load seconds, failure) - written once by the watcher thread
    self.watcher: threading.Thread | None = None
    self.big = None
    self.n = 0  # big model frames sent since the hand-over
    self.delta = 0.  # the curvature join
    self.acc_gap = 0.  # the acceleration join: the step of the smoothing's target at the hand-over
    self.acc_part = 0.  # ... and its part in the acceleration sent
    self.acc_prev = 0.  # modeld's own smoothed acceleration the frame before (its smoothing's input)
    self.acc_done = True
    self.handover: dict = {}
    self.loading_cleared = False
    # the small model's frame before: its own curvature and acceleration (modeld's action, before our additions)
    self.last_base: float | None = None
    self.last_accel: float | None = None
    self._defer_t: float | None = None
    self._defer_waits: list[str] | None = None
    self._sum: dict | None = None
    self._sum_fid: int | None = None
    self._sum_last_t: float | None = None
    self.proc = None  # kova_carrotproc_1217: the big model's child process (big_model_proc.BigProcess), when there is one
    self._gpu = None  # modeld's ChestnutGpuState (gpu_state)
    self.pre_pending = False  # kova_prerunrt_1218: the pre-runs still to come, at the hand-over (PRE_RUN_AT_HANDOVER)
    self.t_pre_end: float | None = None  # ... when they ended (clock)
    self._paused = False  # kova_prerunrt_1218 2부: they held modeld's frame loop this frame (pre_run_paused, read once)
    self._pose_next = False  # kova_prerunrt_1218 3부: the frame after that one is next (pose_still_after_pause, read once)
    self._reset_stop: str | None = None  # kova_prerunone_1219: why the clearing after the probes failed (RESET_STOPS), else None
    # kova_egpuretry_1219: set when modeld leaves the big model (_stop_big) - a wait for another try ends, no new child starts
    self._cancel = threading.Event()
    self._sleep = sleep if sleep is not None else self._cancel.wait  # (seconds) -> True when cancelled; tests pass their clock's
    self._present = present  # the eGPU's USB there (helpers.chestnut_present when None)
    self.retry_line = retry_line  # the kova_egpuretry lines (egpu_retry.cloudlog_line when None)
    self.retry: dict | None = None  # how the child loads went (tries, the last kind, why it stopped): the line and the record
    self._extend_until: float | None = None  # time.monotonic() the watcher waits for the loader at least, while a try is pending
    # kova_egpub1_1224 (PRE_RUN_BEHIND): the pre-runs behind the frame loop
    self.loop_cpu = loop_cpu  # the frame loop thread's CPU seconds (begin() makes it in that thread when None; tests pass theirs)
    self._behind_thread: threading.Thread | None = None  # made by the watcher (normal scheduling): runs them when the frame loop says
    self._behind_go = threading.Event()  # the frame loop: now (or _stop_big: none)
    self._behind_stop = threading.Event()  # the frame loop: a small model frame late meanwhile - stop at the next call
    self._behind_running = False  # from the frame that started them to their end (the frame loop's guard in join)
    self._behind_started = False  # the frame loop started them (once)
    self._behind_reason: str | None = None  # the hand-over reason of the frame that started them
    self._behind_small: dict | None = None  # the small model's frames meanwhile (join)
    self._behind_done: dict | None = None  # their end for the frame loop: ok, reason, the big_failed line's fields (written once)
    self._out_t: float | None = None  # the last modelV2 (join's clock) - the new way only
    self._out_fid: int | None = None  # ... and its camera frame id
    self._first: dict | None = None  # the big model's first frames after the hand-over (FIRST_FRAMES) - the new way only
    # kova_egpu3ga_1224: the rounds ahead (PRE_RUN_AHEAD) and the quiet way back of a first frame while moving (QUIET_FIRST)
    self._ahead = False  # the rounds start right after the load (set when the frame loop sees it with the watcher's thread there)
    self._round_no = 0  # rounds started
    self._round_why: str | None = None  # why the last one started: 'load' / 'expired' / 'again'
    self._round_sched: dict | None = None  # what a round thread made by the frame loop did to its scheduling first
    self._fails = 0  # slow or disturbed rounds
    self._ready_at: float | None = None  # when the frame loop took a passed round (clock): used READY_S
    self._next_round_at: float | None = None  # a failed round's next one (clock)
    self._ahead_logged: dict = {}  # the expiry / another round lines: when last written, per reason
    self._ahead_unlogged: dict = {}  # ... and how many not written since
    self._watch_cpus: set | None = None  # the watcher's cores (a round thread made by the frame loop takes them)
    self._small_hold = None  # the model modeld had at a hand-over while moving (the small one): the quiet way back to it
    self._gpu_hold = None  # modeld's ChestnutGpuState at that hand-over
    self._small_back = None  # set the quiet way back: pick hands it back for the proxy modeld still holds
    self._active_pending = False  # ChestnutActive (and the record's hand-over) at the first good big frame of that hand-over

  @classmethod
  def from_params(cls, params, chestnut: bool, models=None, long_smooth_s: float = 0.3, timeout: float = 60.) -> "SmallFirst":
    """modeld: on with an eGPU (CHESTNUT) and the switch on (read once, here). KOVA: eGPU 있고 스위치 켬일 때만."""
    return cls(bool(chestnut) and small_model_first_running(params), params=params, models=models, long_smooth_s=long_smooth_s,
               timeout=timeout)

  def big_model(self, factory: Callable, cam_w: int, cam_h: int):
    """kova_carrotproc_1217: modeld's big ModelState (load_big, in the loader thread). On with BIG_PROCESS and a factory a fresh
    process can name (the stock ModelState): built and run in a child process, its proxy back (waits for the child's load);
    otherwise (off, or a stand-in that only lives here) factory(cam_w, cam_h, True) as before.
    KOVA: 켜면 큰 모델을 자식 프로세스에서 만들고 대리 객체를 돌려줌, 끄면 지금 그대로."""
    if self.enabled and BIG_PROCESS:
      from openpilot.kovapilot.models import big_model_proc
      spec = big_model_proc.factory_spec(factory)
      if spec is not None:
        return self._big_in_child(big_model_proc, spec, cam_w, cam_h)
    return factory(cam_w, cam_h, True)

  def _big_in_child(self, bmp, spec: str, cam_w: int, cam_h: int):
    """kova_egpuretry_1219: the child's load, tried again after a wait while the eGPU is not ready yet (egpu_retry.load_in_child:
    its kinds, waits and limits; one child at a time, each load at most self.timeout). KOVA: 준비 안 됐으면 기다렸다 새 자식으로 다시."""
    from openpilot.kovapilot.models import egpu_retry
    return egpu_retry.load_in_child(self, bmp, spec, cam_w, cam_h)

  def gpu_state(self, chestnut_state) -> None:
    """kova_carrotproc_1217: modeld's ChestnutGpuState (made before OutputHold watches it). On with BIG_PROCESS its eGPU metrics
    come from the child process (modeld does not open the eGPU); off nothing. KOVA: 켜면 eGPU 온도·전력은 자식이 읽은 값."""
    if not (self.enabled and BIG_PROCESS) or chestnut_state is None:
      return
    from openpilot.kovapilot.models import big_model_proc
    self._gpu = chestnut_state
    big_model_proc.install_gpu_send(chestnut_state, lambda: self.big if hasattr(self.big, "kova_child") else None)

  def _stop_big(self, reason: str) -> None:
    """kova_carrotproc_1217: the child process ended (never waits; its PID only), none started again this start (D3 A).
    kova_egpuretry_1219: also a wait for another try ends and no new child starts."""
    self._cancel.set()
    self._behind_stop.set()  # kova_egpub1_1224: the pre-runs behind the frame loop stop, a thread still waiting for them ends
    self._behind_go.set()
    if self.proc is not None:
      self.proc.stop(reason)

  def thread_target(self, fn: Callable) -> Callable:
    """modeld's big model loader thread target (called where modeld makes the thread): on, fn with tinygrad flags of its own
    (tinygrad_threads.own_flags, kova_smallthread_1217); off, fn itself. KOVA: 켜면 큰 모델 실의 tinygrad 표시를 따로."""
    return own_flags(fn) if self.enabled else fn

  # ---- start-up --------------------------------------------------------------------------------------------------------
  def begin(self, loader: threading.Thread, get_big: Callable, path) -> bool:
    """modeld right after the stock big loader started: off False (modeld joins as before); on a watcher waits for it (no
    waiting here) and True. KOVA: 켜면 기다리지 않음(지켜보는 실이 기다림)."""
    if not self.enabled:
      return False
    self.t_big = self.clock()
    self.log_line("small_loaded", {"t_s": round(self.t_big - self.t0, 2)})
    if self.loop_cpu is None and PRE_RUN_BEHIND:
      self.loop_cpu = _thread_cpu(threading.get_ident())  # kova_egpub1_1224: modeld's main thread here = its frame loop
    # kova_smallthread_1217: its own tinygrad flags (its pre-runs compile and realize), copied here in modeld's main thread
    self.watcher = threading.Thread(target=own_flags(self._watch), args=(loader, get_big, path), name="kova-smallfirst-watch",
                                    daemon=True)
    self.watcher.start()
    return True

  def _watch(self, loader: threading.Thread, get_big: Callable, path) -> None:
    """The stock join, behind: the pre-runs (PRE_RUN), then the load recorded like modeld does after its join and the big file
    hashed from here (this thread was made before modeld turned realtime; a thread made after would take its core and priority)."""
    model, reason = None, None
    try:
      self._join_loader(loader)
      timed_out = loader.is_alive()
      if timed_out:
        self._stop_big("load_timeout")  # kova_carrotproc_1217: a child still loading is ended (the loader thread then ends too)
      model = None if timed_out else get_big()
      # kova_prerunrt_1218: a child's pre-runs come at the hand-over (PRE_RUN_AT_HANDOVER), not here
      pre = self._pre_run(model) if model is not None and PRE_RUN and not self.pre_run_at_handover(model) else None
      if self.models is not None:
        self.models.big_end(model, timed_out, path)  # loaded: also when a pre-run keeps it out (the load itself was fine)
        if self.retry is not None and (detail := getattr(self.models, "big_detail", None)) is not None:
          # kova_egpuretry_1219: how the child loads went (tries, the kind, why it stopped) in the record
          detail(dict(self.retry, timedOut=True) if timed_out else self.retry)
        if model is not None:
          self.models.provenance.start_hashes()
      if model is None:
        reason = "load_timeout" if timed_out else getattr(self.models, "big_failure", "load_failed")
      elif pre is not None and not pre_run_ok(*pre):
        model, reason = None, "pre_run_failed" if pre[1] is not None else "pre_run_slow"
    except Exception:
      cloudlog.exception("kova_smallfirst: the big model watcher failed")
      model, reason = None, "watch_failed"
    load_s = self.clock() - (self.t_big if self.t_big is not None else self.t0)
    if model is not None and reason is None and self.pre_run_behind(model):
      self._behind_begin(model)  # kova_egpub1_1224: the thread that runs them, before the result (the frame loop sees both)
    self.result = (model, round(load_s, 2), reason)

  def _join_loader(self, loader: threading.Thread) -> None:
    """The stock join (self.timeout); kova_egpuretry_1219: longer while the loader waits for or runs another try (_extend_until,
    each try still at most self.timeout). KOVA: 다시 해 보는 동안만 더 기다림."""
    end = time.monotonic() + self.timeout
    while True:
      loader.join(max(0., end - time.monotonic()))
      if not loader.is_alive():
        return
      extend = self._extend_until
      if extend is None or extend <= end:
        return
      end = extend

  @staticmethod
  def pre_run_at_handover(model) -> bool:
    """kova_prerunrt_1218: True when the pre-runs of this big model come at the hand-over (PRE_RUN, PRE_RUN_AT_HANDOVER and the big
    model in its child process); else they run right after the load, in the watcher, as before. KOVA: 자식이면 가짜 입력은 넘길 때."""
    return PRE_RUN and PRE_RUN_AT_HANDOVER and hasattr(model, "kova_child")

  @staticmethod
  def pre_run_behind(model) -> bool:
    """kova_egpub1_1224: True when the pre-runs of this big model at the hand-over come behind the frame loop (PRE_RUN_BEHIND, the
    probes - PRE_RUN_PROBE - and a proxy that can ask its child's place, kova_place); else in the frame loop as e0dfacd41.
    KOVA: 자식이고 켜져 있고 kova_place 가 있으면 가짜 입력은 장 루프 밖."""
    return (SmallFirst.pre_run_at_handover(model) and PRE_RUN_BEHIND and PRE_RUN_PROBE and hasattr(model, "kova_probe")
            and hasattr(model, "kova_place"))

  def _pre_run(self, model, budget: float | None = None, handover_reason: str | None = None,
               t_begin: float | None = None) -> tuple[list[float], str | None]:
    """carrot (d): the big model's warmup (zeros in, the memory cleared after) PRE_RUNS times, each timed; one line.
    kova_prerunrt_1218: with budget (at the hand-over: the frame loop waits) each call waits at most the rest of the budget (counted
    from t_begin), and the runs stop at the budget (a late answer counts as the budget) or at the first judged run (the last
    PRE_RUN_CHECKED) over PRE_RUN_MAX_S - a failure either way; without it as before.
    kova_prerunone_1219: with budget, PRE_RUN_PROBE and a proxy with kova_probe each pre-run is one run (the child's PROBE), judged on
    PRE_RUN_PROBE_TIMING; when all passed the memory is cleared once (_probe_reset) within the rest of the budget - a failure there is
    in self._reset_stop (and the line's stop); else the warmup as before."""
    seconds, error = [], None
    child = hasattr(model, "kova_child")  # kova_carrotproc_1217: the child's own run and its answer time too (PRE_RUN_TIMING judges)
    child_ms, answer_ms = [], []
    # kova_prerunone_1219: one run each (PROBE) at the hand-over, judged on PRE_RUN_PROBE_TIMING; else the warmup, PRE_RUN_TIMING
    probing = budget is not None and child and PRE_RUN_PROBE and hasattr(model, "kova_probe")
    timing = PRE_RUN_PROBE_TIMING if probing else PRE_RUN_TIMING
    self._reset_stop = None
    if child:
      from openpilot.kovapilot.models import big_model_proc
      if not big_model_proc.RT_AT_HANDOVER:
        model.kova_go_realtime()
    call_wait = 1.
    if budget is not None:
      from openpilot.kovapilot.models import big_model_proc as bmp
      call_wait = bmp.CALL_WAIT_S  # each call at most this (and the rest of the budget)
      if t_begin is None:
        t_begin = self.timer()
    stop = None  # kova_prerunrt_1218 (budget only): why the runs stopped early - slow, budget, error
    for i in range(PRE_RUNS):
      t0 = self.timer()
      if budget is not None:
        left = budget - (t0 - t_begin)
        if left <= 0:
          stop = "budget"
          break
      try:
        if budget is None:
          model.warmup()
        elif probing:
          model.kova_probe(timeout=min(call_wait, left))  # kova_prerunone_1219: one run, its answer back
        else:
          model.warmup(timeout=min(call_wait, left))
      except TimeoutError as e:
        if budget is None:
          error = type(e).__name__
        else:
          stop = "budget"  # its wait was the rest of the budget
        break
      except Exception as e:
        error = type(e).__name__
        if budget is not None:
          stop = "error"
        break
      seconds.append(self.timer() - t0)
      if child:
        child_ms.append(None if model.last_child_s is None else round(model.last_child_s * 1e3, 1))
        answer_ms.append(None if model.last_answer_s is None else round(model.last_answer_s * 1e3, 1))
      if budget is not None and i >= PRE_RUNS - PRE_RUN_CHECKED:
        judged = seconds[-1]
        if child and timing in ("answer", "child"):
          ms = answer_ms[-1] if timing == "answer" else child_ms[-1]
          judged = 9. if ms is None else ms / 1e3
        if judged > PRE_RUN_MAX_S:
          stop = "slow"  # a judged run over the limit: it fails anyway
          break
    # kova_prerunone_1219: all five probes passed - the memory they moved on cleared once, not judged, within the rest of the budget
    reset = None
    if probing and stop is None and error is None and len(seconds) == PRE_RUNS:
      reset = self._probe_reset(model, budget, t_begin, call_wait)
      stop = reset.pop("stop")
      self._reset_stop = stop if stop in RESET_STOPS else None
    # kova_prerunrt_1218 4부: stopped early at the hand-over (slow, the budget, an error: a failure) - the child back to its loading
    # place right here, before this line and the STOP (KOVA: 실패면 기다림을 그만둔 곧바로 자식 주 실을 불러오기 자리로)
    back = self._child_back(model) if budget is not None and stop is not None and child else None
    # kova_logfix_1218: the exception's name is run_error ('error' is the line's own: cloudlog.event raised on it, the car 12/18 07:53)
    fields = {"ms": [round(s * 1e3, 1) for s in seconds], "run_error": error, "ok": pre_run_ok(seconds, error),
              "max_ms": PRE_RUN_MAX_S * 1e3, "checked": PRE_RUN_CHECKED}
    if child:
      fields["child_ms"] = child_ms  # the child's own run
      fields["answer_ms"] = answer_ms  # until the child's answer went (the copy, the signal, the run, the answer: no wake-up here)
      if timing in ("answer", "child"):
        seconds = [9. if a is None else a / 1e3 for a in (answer_ms if timing == "answer" else child_ms)]
        fields.update({"judged": timing, "ok": pre_run_ok(seconds, error)})
    if probing:  # kova_prerunone_1219: what ran (one run each), what was judged, the clearing's times (None: not reached)
      fields.update({"call": "probe", "judged": timing, **(reset or {"reset_ms": None, "reset_rt_ms": None, "reset_error": None})})
      fields["ok"] = fields["ok"] and self._reset_stop is None
    if budget is not None:  # kova_prerunrt_1218: at the hand-over - its reason, modeld's whole wait, the budget, why it stopped early
      fields.update({"at": "handover", "handover_reason": handover_reason, "waited_ms": round((self.timer() - t_begin) * 1e3, 1),
                     "budget_ms": round(budget * 1e3, 1), "stop": stop})
      if back is not None:
        fields["child_back"] = back  # kova_prerunrt_1218 4부: what the move back did (or why not)
    self.log_line("pre_run", fields)
    return seconds, error

  def _probe_reset(self, model, budget: float, t_begin: float, call_wait: float) -> dict:
    """kova_prerunone_1219: after five probes that passed, the memory they moved on cleared once (kova_reset, the child's RESET)
    within the rest of the budget, outside the judgement: its own time (reset_ms), what this frame loop waited for it (reset_rt_ms),
    its exception's name (reset_error) and why it failed (stop: None, 'reset_budget' - the budget spent or no answer in its rest -,
    'reset_error'). Never raises. KOVA: 가짜 입력 통과 뒤 기억칸 지우기 한 번 — 남은 상한 안, 판정 밖."""
    got = {"reset_ms": None, "reset_rt_ms": None, "reset_error": None, "stop": None}
    t0 = self.timer()
    left = budget - (t0 - t_begin)
    if left <= 0:
      got["stop"] = "reset_budget"
      return got
    try:
      model.kova_reset(timeout=min(call_wait, left))
    except TimeoutError:
      got["stop"] = "reset_budget"  # no answer in the rest of the budget
    except Exception as e:
      got["reset_error"], got["stop"] = type(e).__name__, "reset_error"
    got["reset_rt_ms"] = round((self.timer() - t0) * 1e3, 1)
    own = getattr(model, "last_reset_s", None)
    got["reset_ms"] = None if own is None else round(own * 1e3, 1)
    return got

  def _pre_run_handover(self, reason: str) -> None:
    """kova_prerunrt_1218 (janpoo 12/18 18:32:10 'B'): the first frame the hand-over may happen, in the frame loop - the child moved to
    modeld's place (RUN_CORE, RUN_PRIO; the child applies it before its next call), then the pre-runs judged as after the load, the
    whole wait at most PRE_RUN_BUDGET_S. Passed: this frame stays the small model's, the hand-over at the next frame its conditions
    allow; failed: the small model this start (the failure way of a slow pre-run after the load). Never raises (the frame loop).
    KOVA: 넘길 수 있게 된 첫 장 — 자식을 7번·실시간으로 옮기고 가짜 입력 5번(전체 0.35초 상한), 통과면 다음 장부터 넘김, 실패면 작은 모델 계속."""
    self.pre_pending = False
    self._paused = True  # kova_prerunrt_1218 2부: whatever their end, this frame loop waited (modeld reads it once)
    model = self.big
    t_begin = self.timer()
    back = None
    try:
      model.kova_go_realtime()
      seconds, error = self._pre_run(model, budget=PRE_RUN_BUDGET_S, handover_reason=reason, t_begin=t_begin)
    except Exception as e:
      cloudlog.exception("kova_smallfirst: the pre-runs at the hand-over failed")
      seconds, error = [], type(e).__name__
      back = self._child_back(model)  # kova_prerunrt_1218 4부: as a failed pre-run's (kova_go_back does it once)
    self.t_pre_end = self.clock()
    # kova_prerunone_1219: the probes passed but the clearing after them failed (RESET_STOPS) - kept out as a failed pre-run
    if not pre_run_ok(seconds, error) or self._reset_stop is not None:
      failed = error is not None or self._reset_stop == "reset_error"
      self._failed("pre_run_failed" if failed else "pre_run_slow", self.result[1] if self.result else None, self.t_pre_end,
                   None if back is None else {"child_back": back})

  @staticmethod
  def _child_back(model) -> dict | None:
    """kova_prerunrt_1218 4부 (the parent's ⑨ B): failed pre-runs at the hand-over - the child's main thread back to its loading place
    (big_model_proc.BigModelProxy.kova_go_back: SCHED_OTHER, LOAD_CORES, nice; once) before the child is stopped: what it did, None
    for a big model without it. Never raises. KOVA: 실패면 끝내기 전에 자식 주 실을 불러오기 자리로 — 한 일을 돌려줌."""
    go_back = getattr(model, "kova_go_back", None)
    if go_back is None:
      return None
    try:
      got = go_back()
    except Exception as e:
      return {"error_type": type(e).__name__}
    return dict(got) if isinstance(got, dict) else None

  # ---- kova_egpub1_1224: the pre-runs behind the frame loop (PRE_RUN_BEHIND) -------------------------------------------------------
  def _behind_begin(self, model) -> None:
    """In the watcher (made before modeld turned realtime): the thread that will run the pre-runs - made here, so it has the watcher's
    normal scheduling and never modeld's realtime place. A thread that does not start: the frame loop's pre-runs as before.
    KOVA: 지켜보는 실에서 배경 실을 만듦(실시간 자리를 안 물려받음), 못 만들면 장 루프 안 가짜 입력."""
    try:
      self._watch_cpus = os.sched_getaffinity(0)  # kova_egpu3ga_1224: the cores a later round's thread takes (the frame loop makes it)
    except Exception:
      self._watch_cpus = None
    try:
      t = threading.Thread(target=self._behind_serve, args=(model,), name="kova-smallfirst-behind", daemon=True)
      t.start()
      self._behind_thread = t
    except Exception:
      cloudlog.exception("kova_smallfirst: the pre-runs thread did not start (the frame loop runs them)")

  def _behind_on(self) -> bool:
    t = self._behind_thread
    return t is not None and t.is_alive()

  def _behind_start(self, reason: str) -> None:
    """The frame loop, the first frame the hand-over may happen: the pre-runs started behind it - one Event, nothing waited for.
    KOVA: 그 장은 시작 신호만(기다림 0)."""
    self._behind_reason = reason
    self._behind_small = {"frames": 0, "work_ms_max": 0., "gap_ms_max": 0., "dropped": 0, "late": None}
    self._behind_started = self._behind_running = True
    self._behind_go.set()

  def _round_start(self, why: str) -> None:
    """kova_egpu3ga_1224 (PRE_RUN_AHEAD): the frame loop starts a round behind it - nothing waited for. The first ('load': the frame that
    saw the load) is the watcher's thread, let go (one Event); a later one ('expired' / 'again') a thread made here that drops to the
    watcher's scheduling before anything (carrot's background_scheduling: this frame loop is modeld's realtime place). A thread that does
    not start: that round failed as an error would (the small model this start). KOVA: 판 시작 — 첫 판은 지켜보는 실의 실, 다음부터는
    여기서 만든 실이 맨 먼저 지켜보는 실의 스케줄로 내림(기다림 0)."""
    self._round_no += 1
    self._round_why, self._round_sched = why, None
    self._behind_reason = None
    self._behind_small = {"frames": 0, "work_ms_max": 0., "gap_ms_max": 0., "dropped": 0, "late": None}
    if not self._cancel.is_set():
      self._behind_stop.clear()  # the round before's stop (a late small model frame) is not this one's
    self._behind_started = self._behind_running = True
    if self._round_no == 1:
      self._behind_go.set()
      return
    try:
      t = threading.Thread(target=self._behind_serve, args=(self.big, False), name="kova-smallfirst-behind", daemon=True)
      self._behind_thread = t
      t.start()
    except Exception as e:
      cloudlog.exception("kova_smallfirst: a round's thread did not start")
      self._behind_running = False
      self._behind_done = {"ok": False, "reason": "pre_run_failed", "extra": {"stop": "error", "run_error": type(e).__name__}}

  def _behind_sched(self) -> dict:
    """kova_egpu3ga_1224: a round's thread the frame loop made (modeld's SCHED_FIFO at its core) to the watcher's scheduling first -
    SCHED_OTHER, the watcher's cores (carrot's background_scheduling). Never raises: what it did. KOVA: 장 루프가 만든 실 → OTHER·지켜보는 실 코어."""
    got: dict = {}
    try:
      if os.sched_getscheduler(0) != os.SCHED_OTHER:
        os.sched_setscheduler(0, os.SCHED_OTHER, os.sched_param(0))
      got["policy"] = os.sched_getscheduler(0)
    except Exception as e:
      got["policy_error"] = type(e).__name__
    try:
      if self._watch_cpus:
        os.sched_setaffinity(0, self._watch_cpus)
      got["cores"] = sorted(os.sched_getaffinity(0))
    except Exception as e:
      got["cores_error"] = type(e).__name__
    return got

  def _behind_serve(self, model, wait: bool = True) -> None:
    """The pre-runs' thread: waits for the frame loop's start, runs them, hands their end over (_behind_done). Never raises.
    kova_egpu3ga_1224: wait False - a later round's thread the frame loop made: its scheduling dropped first, then the round.
    KOVA: 배경 실 — 시작 신호를 기다렸다 가짜 입력, 끝을 장 루프에 넘김(예외 안 던짐)."""
    done = None
    try:
      if wait:
        self._behind_go.wait()
      else:
        self._round_sched = self._behind_sched()
      if self._cancel.is_set():
        return  # modeld left the big model (_stop_big): nothing to run
      done = self._behind_round(model)
    except Exception as e:
      cloudlog.exception("kova_smallfirst: the pre-runs behind the frame loop failed")
      done = {"ok": False, "reason": "pre_run_failed", "extra": {"stop": "error", "run_error": type(e).__name__,
                                                                 "child_back": self._child_back(model)}}
    finally:
      if done is not None:
        self._behind_done = done
      self._behind_running = False

  def _loop_cpu_now(self) -> float | None:
    fn = self.loop_cpu
    if fn is None:
      return None
    try:
      return float(fn())
    except Exception:
      return None

  def _behind_round(self, model) -> dict:
    """The child to its frame place at SCHED_OTHER (kova_place), PRE_RUNS probes - each at most CALL_WAIT_S, judged on alone() - then
    the clearing once; one pre_run line (at 'behind'); a failure moves the child back to its loading place here, before the frame loop's
    STOP. KOVA: 자식 7번·OTHER → PROBE 5번(혼자 시간 판정) → RESET, 실패면 여기서 불러오기 자리로."""
    from openpilot.kovapilot.models import big_model_proc as bmp
    wait = bmp.CALL_WAIT_S
    t_begin = self.timer()
    model.kova_place()
    seconds, by = [], []
    rt_ms, child_ms, answer_ms, rq_ms, loop_ms, cpu_ms = [], [], [], [], [], []
    error, stop, where = None, None, None
    for i in range(PRE_RUNS):
      if self._behind_stop.is_set():
        stop = "disturbed"
        break
      l0 = self._loop_cpu_now()
      t0 = self.timer()
      try:
        model.kova_probe(timeout=wait, measure=True)  # its wait for a CPU and its place too
      except TimeoutError:
        stop = "timeout"  # no answer in CALL_WAIT_S
        break
      except Exception as e:
        error, stop = type(e).__name__, "error"
        break
      rt = self.timer() - t0
      l1 = self._loop_cpu_now()
      run, rq = model.last_child_s, getattr(model, "last_rq_s", None)
      loop = None if l0 is None or l1 is None else max(0., l1 - l0)
      a, b = alone(run, rq, loop)
      seconds.append(a)
      by.append(b)
      rt_ms.append(round(rt * 1e3, 1))
      child_ms.append(_ms(run))
      answer_ms.append(_ms(model.last_answer_s))
      rq_ms.append(_ms(rq))
      loop_ms.append(_ms(loop))
      cpu_ms.append(_ms(getattr(model, "last_cpu_s", None)))
      where = getattr(model, "last_where", None)
      if i >= PRE_RUNS - PRE_RUN_CHECKED and a > PRE_RUN_MAX_S:
        stop = "slow"  # a judged probe over the limit: it fails anyway
        break
    if stop is None and self._behind_stop.is_set():
      stop = "disturbed"
    reset = {"reset_ms": None, "reset_rt_ms": None, "reset_error": None}
    if stop is None and error is None and len(seconds) == PRE_RUNS:
      reset = self._probe_reset(model, math.inf, t_begin, wait)  # the clearing, not judged: at most CALL_WAIT_S
      stop = reset.pop("stop")
      if stop is None and self._behind_stop.is_set():
        stop = "disturbed"
    ok = stop is None and pre_run_ok(seconds, error)
    back = None if ok else self._child_back(model)  # kova_prerunrt_1218 4부's order: back to its loading place before the STOP
    self.t_pre_end = self.clock()
    fields = {"ms": rt_ms, "run_error": error, "ok": ok, "max_ms": PRE_RUN_MAX_S * 1e3, "checked": PRE_RUN_CHECKED,
              "child_ms": child_ms, "answer_ms": answer_ms, "call": "probe", "judged": "alone",
              "alone_ms": [round(s * 1e3, 1) for s in seconds], "alone_by": by, "rq_ms": rq_ms, "loop_ms": loop_ms, "cpu_ms": cpu_ms,
              "where": where, **reset, "at": "ahead" if self._ahead else "behind", "handover_reason": self._behind_reason,
              "round_ms": round((self.timer() - t_begin) * 1e3, 1), "stop": stop, "small": dict(self._behind_small or {})}
    if back is not None:
      fields["child_back"] = back
    if self._ahead:  # kova_egpu3ga_1224: which round, why it started, the failed ones before it, a later round thread's scheduling
      fields.update({"round": self._round_no, "why": self._round_why, "fails": self._fails})
      if self._round_sched is not None:
        fields["sched"] = self._round_sched
    self.log_line("pre_run", fields)
    if ok:
      return {"ok": True, "reason": None, "extra": None}
    reason = ("pre_run_disturbed" if stop == "disturbed" else "pre_run_failed" if stop in ("error", "reset_error")
              else "pre_run_slow")
    extra = {"stop": stop}
    if back is not None:
      extra["child_back"] = back
    return {"ok": False, "reason": reason, "extra": extra}

  def _behind_watch(self, gap: float | None, dropped: int, exec_s: float | None, fid: int | None) -> None:
    """The frame loop, each small model frame while the pre-runs run behind it (carrot's _watch): a frame late - its work over
    LATE_WORK_S, modelV2 apart more than LATE_GAP_S or a camera frame dropped - stops them at their next call and moves the child off
    modeld's core at once (kova_go_back). KOVA: 도는 동안 작은 모델 장이 늦으면 멈춤 + 자식을 곧바로 불러오기 자리로."""
    s = self._behind_small
    if s is None:
      return
    work = exec_s or 0.
    s["frames"] += 1
    s["work_ms_max"] = max(s["work_ms_max"], round(work * 1e3, 1))
    if gap is not None:
      s["gap_ms_max"] = max(s["gap_ms_max"], round(gap * 1e3, 1))
    s["dropped"] += dropped
    if s["late"] is None and (work > LATE_WORK_S or (gap is not None and gap > LATE_GAP_S) or dropped > 0):
      s["late"] = {"frame": fid, "work_ms": round(work * 1e3, 1), "gap_ms": _ms(gap), "dropped": dropped}
      self._behind_stop.set()
      s["child_back"] = self._child_back(self.big)

  def _seen(self, chestnut: bool, frame_id, exec_s: float | None) -> None:
    """join(), the new way only: the time since the last modelV2 and the camera frames dropped since, for the guard above (small model
    frames while the pre-runs run) and the first frames' record (the big model's first FIRST_FRAMES). KOVA: 마지막 modelV2 뒤 시간·떨어진 장."""
    now = self.clock()
    fid = None if frame_id is None else int(frame_id)
    gap = None if self._out_t is None else now - self._out_t
    dropped = 0 if fid is None or self._out_fid is None else max(0, fid - self._out_fid - 1)
    self._out_t = now
    if fid is not None:
      self._out_fid = fid
    if not chestnut and self._behind_running:
      self._behind_watch(gap, dropped, exec_s, fid)
    elif chestnut and self._first is not None and len(self._first["rt_ms"]) < FIRST_FRAMES:
      f = self._first
      f["child_ms"].append(_ms(getattr(self.big, "last_child_s", None)))
      f["rt_ms"].append(_ms(exec_s))
      f["gap_ms"].append(_ms(gap))
      f["dropped"].append(dropped)

  def _first_fields(self) -> dict:
    """The first frames' record for the line that ends the join (joined) or the stock fallback's (fell_back), whichever comes first,
    once: the child's own run and modeld's round trip each frame, the time since the modelV2 before (the first: from the small model's
    last), the camera frames dropped before it (none: the stock pose valid, calibration aside). Nothing in the old way.
    KOVA: 넘긴 뒤 첫 장들(자식 ms·왕복·modelV2 사이·떨어진 장) — joined 또는 fell_back 줄에 한 번(옛 길은 0)."""
    f, self._first = self._first, None
    if f is None:
      return {}
    gaps = [g for g in f["gap_ms"] if g is not None]
    return {"first": {**f, "n": len(f["rt_ms"]), "gap_ms_max": max(gaps) if gaps else None, "dropped_sum": sum(f["dropped"]),
                      "pose_ok": all(d == 0 for d in f["dropped"])}}

  # ---- each frame, before the model runs -----------------------------------------------------------------------------------
  def pick(self, model, sm, DH, v_ego: float, chestnut_state=None):
    """The model for this frame: the big one from the hand-over on, else the one modeld has. (DH: modeld's DesireHelper, not used
    by the B rule.)"""
    if self._small_back is not None and model is self.big:
      return self._small_back  # kova_egpu3ga_1224: the quiet way back - modeld still holds the proxy: the small model from here
    if self.state == DONE:
      return model
    if self.state == BIG:
      if not getattr(model, "chestnut", False):
        self._fell_back()  # the stock fallback took the small model back
      return model
    if self.state == LOADING:
      if self.result is None:
        return model
      self._loaded()
      if self.state != READY:
        return model
    if self.pre_pending and self._ahead:
      return self._pick_ahead(model, sm, v_ego, chestnut_state)  # kova_egpu3ga_1224: the rounds ahead (PRE_RUN_AHEAD)
    if self.pre_pending and self._behind_done is not None:
      # kova_egpub1_1224: the pre-runs behind the frame loop ended - failed: the small model this start, whatever this frame is;
      # passed: from here the hand-over rule as after the paused frame before. KOVA: 배경 가짜 입력 끝 — 실패면 작은 모델, 통과면 맞는 장에 넘김
      done, self.pre_pending = self._behind_done, False
      if not done["ok"]:
        self._failed(done["reason"], self.result[1] if self.result else None, self.clock(), done.get("extra"))
        return model
    reason, waits, cc, cs = self._rule(sm, v_ego)
    now = self.clock()
    if reason is None:
      self._deferred(waits, now)
      return model
    if self.pre_pending:
      if self._behind_started or self._behind_on():  # kova_egpub1_1224: this frame only starts them (once) - nothing waited for
        if not self._behind_started:
          self._behind_start(reason)
        return model
      self._pre_run_handover(reason)  # kova_prerunrt_1218: first the pre-runs, the child at its frame place; this frame the small model's
      return model
    self._hand_over(reason, now, v_ego, cc, chestnut_state, model, cs)
    return self.big

  def _rule(self, sm, v_ego: float):
    """The hand-over rule on this frame's car inputs: (its reason or None, the waits, carControl, carState). kova_egpu3ga_1224: the turn
    signals too (PRESS_WAIT_BLINKER; a fake input without them: off). KOVA: 이 장 차 입력으로 넘김 규칙(깜빡이 포함)."""
    cc, cs = sm['carControl'], sm['carState']
    kw = {"lat_active": bool(cc.latActive), "long_active": bool(cc.longActive), "v_ego": v_ego,
          "car_standstill": cs.standstill, "steering_pressed": bool(cs.steeringPressed),  # kova_revgear2_1221: None as is
          "gear_shifter": getattr(cs, "gearShifter", None)}  # kova_revgear_1221: R·N 움직임 기다림
    blinker = bool(getattr(cs, "leftBlinker", False)) or bool(getattr(cs, "rightBlinker", False))
    got = moving_press_reason(**kw, blinker=blinker)  # kova_egpu3ga_1224: the one new cell first / 바뀐 칸 먼저, 그 밖은 원문 규칙
    reason, waits = got if got is not None else handover_reason(**kw)
    if reason is not None and CHECK_FRESH_INPUTS and (stale := stale_inputs(sm, self.clock_ns())):
      reason, waits = None, [f"stale_{s}" for s in stale]
    return reason, waits, cc, cs

  def _pick_ahead(self, model, sm, v_ego: float, chestnut_state):
    """kova_egpu3ga_1224 (PRE_RUN_AHEAD): each frame with the big model loaded and its rounds ahead - a round's end taken (passed: used
    READY_S; slow or disturbed: the next one ROUND_DELAYS_S later, ROUNDS of them or any other failure: the small model this start), a
    passed round expired (a new one, not a failure), a failed round's next one started - all behind the frame loop, nothing waited for -,
    then the rule: a frame it allows with a passed round within READY_S hands over at once; without one the small model goes on (no line
    of its own: the rounds' pre_run lines and the expiry / another round lines say why). KOVA: 판 끝 받기·만료·다시(기다림 0) → 통과 30초 안 맞는
    장 = 그 장에 넘김."""
    now = self.clock()
    done = self._behind_done
    if done is not None and not self._behind_running:
      self._behind_done = None
      if done["ok"]:
        self._ready_at = now
      else:
        stop = (done.get("extra") or {}).get("stop")
        retry = stop in ("slow", "disturbed")  # the round alone failed; any other failure keeps the big model out at once
        self._fails += retry
        if not retry or self._fails >= ROUNDS:
          self.pre_pending = False
          extra = {**(done.get("extra") or {}), "round": self._round_no, "fails": self._fails}
          self._failed(done["reason"], self.result[1] if self.result else None, now, extra)
          return model
        self._next_round_at = now + ROUND_DELAYS_S[min(self._fails, len(ROUND_DELAYS_S)) - 1]
    if self._ready_at is not None and now - self._ready_at >= READY_S:
      self._ahead_line("ahead_expired", now, {"age_s": round(now - self._ready_at, 2)})
      self._ready_at = None
      self._round_start("expired")
    elif self._ready_at is None and self._next_round_at is not None and now >= self._next_round_at and not self._behind_running:
      self._ahead_line("ahead_again", now, {"fails": self._fails})
      self._next_round_at = None
      self._round_start("again")
    reason, waits, cc, cs = self._rule(sm, v_ego)
    if reason is None:
      self._deferred(waits, now)
      return model
    if self._ready_at is None:
      return model  # a round runs or waits for its delay: the small model (its pre_run line, the ahead lines say why)
    self.pre_pending = False
    self._hand_over(reason, now, v_ego, cc, chestnut_state, model, cs)
    return self.big

  def _ahead_line(self, why: str, now: float, fields: dict) -> None:
    """kova_egpu3ga_1224: a passed round expired ('ahead_expired') or a failed round's next one ('ahead_again') - a deferred line (the
    hand-over still waits, the event its reason), each reason at most once a DEFER_REPEAT_S, the ones not written since counted.
    KOVA: 만료·다시 줄 — 까닭마다 1분에 한 번 이하(그사이 안 쓴 수 셈)."""
    last = self._ahead_logged.get(why)
    if last is not None and now - last < DEFER_REPEAT_S:
      self._ahead_unlogged[why] = self._ahead_unlogged.get(why, 0) + 1
      return
    self._ahead_logged[why] = now
    unlogged, self._ahead_unlogged[why] = self._ahead_unlogged.get(why, 0), 0
    self.log_line("deferred", {"waits": [why], "waited_s": round(now - self.t_ready, 2) if self.t_ready is not None else None,
                               "round": self._round_no + 1, "unlogged": unlogged, **fields})

  def timing(self, model, t_cam, mt1, mt2, frame_id) -> None:
    """kova_bigtiming_1221: modeld's loop end, each frame after its sends (t_cam: the camera frames got, mt1/mt2: around the model's
    run, the frame's camera frame id) - with the big model in its child (its proxy's big_timing.FrameTiming) the loop's steps go to
    the 1 s timing line; any other model, off or the timing off: nothing. Never raises.
    KOVA: 루프 끝(보낸 뒤) — 큰 모델 자식 대리 객체면 루프 단계 시간을 1초 줄에, 아니면 아무것도 안 함(예외 안 던짐)."""
    if not self.enabled:
      return
    tm = getattr(model, "kova_timing", None)
    if tm is None:
      return
    try:
      tm.loop_end(t_cam, mt1, mt2, frame_id)
    except Exception:
      pass

  def pre_run_paused(self) -> bool:
    """kova_prerunrt_1218 2부 (the parent's ⑦ A): modeld right after the model's run, each frame - True once (reading clears it)
    after the frame its pre-runs at the hand-over held the frame loop (passed, slow, the budget or an error alike): the camera
    frames that came meanwhile are not dropped frames, modeld counts its next frames' drops from zero (run_count = 0, as after
    its own fallback). Off, PRE_RUN_AT_HANDOVER False or no child: never (no pre-run here); kova_egpub1_1224: the pre-runs behind the
    frame loop (PRE_RUN_BEHIND) hold no frame - never either. kova_egpu3ga_1224: True once after the quiet way back of a first frame
    while moving (_quiet_back: that frame waited up to MOVING_FIRST_WAIT_S and sent nothing - modeld's frame drops from zero after it, as
    after its own fallback). KOVA: 가짜 입력으로 쉰 장이면 한 번만 참(장 루프 밖 가짜 입력은 쉰 장 0, 조용한 되돌림 뒤 한 번 참)."""
    paused, self._paused = self._paused, False
    if paused:
      self._pose_next = True  # kova_prerunrt_1218 3부: the next frame's pose (pose_still_after_pause)
    return paused

  def pose_still_after_pause(self, v_ego: float, car_standstill: bool) -> bool:
    """kova_prerunrt_1218 3부 (the parent's ⑧ B): modeld right after the model's run, each frame before pre_run_paused - True for the
    frame right after the one the pre-runs at the hand-over held (one frame: read once whatever the car does) when the car stands
    still there (standstill(), the hand-over rule's STRICT one): that frame's pose goes to fill_pose_msg with no dropped frames, so
    cameraOdometry is valid as the stock rule's other part (extrinsics_calibration_seen) says - standing, the camera frames missed
    while the pre-runs held the frame loop moved nothing, the motion between the two frames the model saw is none either way. Moving
    (a hand-over with nothing engaged), the frames after it, off, PRE_RUN_AT_HANDOVER False or no child: False (the stock rule: not
    valid after dropped frames). KOVA: 쉰 다음 장 한 장만 — 완전 정차면 참(자세값 떨어진 장 0), 움직이면·둘째 장부터·끄면 거짓."""
    after, self._pose_next = self._pose_next, False
    return after and standstill(v_ego, car_standstill)

  def _loaded(self) -> None:
    model, load_s, reason = self.result
    now = self.clock()
    if model is not None:
      self.big, self.state, self.t_ready = model, READY, now
      fields = {"load_s": load_s, "t_s": round(now - self.t0, 2)}
      if self.pre_run_at_handover(model):  # kova_prerunrt_1218: its pre-runs still to come, at the hand-over
        self.pre_pending = True
        self._ahead = PRE_RUN_AHEAD and self._behind_on()  # kova_egpu3ga_1224: the rounds from right here, behind the frame loop
        fields["pre_run_at"] = "ahead" if self._ahead else "behind" if self._behind_on() else "handover"  # kova_egpub1_1224: behind
      self.log_line("big_loaded", fields)
      if self._ahead:
        self._round_start("load")
    else:
      self._failed(reason, load_s, now)

  def _failed(self, reason: str | None, load_s, now: float, extra: dict | None = None) -> None:
    """The big model kept out of this start (not loaded, too late, its pre-runs slow or failed): the small model goes on.
    extra: more fields for the line (kova_prerunrt_1218 4부: child_back when the pre-runs at the hand-over raised)."""
    self.state = DONE
    self._put("ChestnutLoading", False)
    if self.retry is not None and (self.retry.get("tries", 1) > 1 or self.retry.get("kind") is not None):
      # kova_egpuretry_1219: the child loads behind it (tries, the last kind, why no other try)
      extra = {"retry": dict(self.retry), **(extra or {})}
    self.log_line("big_failed", {"reason": reason, "load_s": load_s, "t_s": round(now - self.t0, 2), **(extra or {})})
    self._stop_big(reason or "big_failed")  # kova_carrotproc_1217: a child kept out (a slow pre-run) is ended

  def _deferred(self, waits: list[str], now: float) -> None:
    """A waiting line when the reasons change (at most once a DEFER_LOG_S) and once a DEFER_REPEAT_S with the same ones."""
    if self._defer_t is not None:
      if now - self._defer_t < DEFER_LOG_S:
        return
      if waits == self._defer_waits and now - self._defer_t < DEFER_REPEAT_S:
        return
    self._defer_t, self._defer_waits = now, list(waits)
    self.log_line("deferred", {"waits": list(waits), "waited_s": round(now - self.t_ready, 2) if self.t_ready is not None else None})

  def _hand_over(self, reason: str, now: float, v_ego: float, cc, chestnut_state, small=None, cs=None) -> None:
    self.state, self.n = BIG, 0
    self.handover = {"reason": reason, "t_s": round(now - self.t0, 2),
                     "waited_s": round(now - self.t_ready, 2) if self.t_ready is not None else None,
                     "v": round(float(v_ego), 3), "lat": bool(cc.latActive), "long": bool(cc.longActive)}
    if self.t_pre_end is not None:  # kova_prerunrt_1218: seconds from the end of the pre-runs at the hand-over
      self.handover["after_pre_run_s"] = round(now - self.t_pre_end, 2)
    if cs is not None:  # kova_egpu3ga_1224: the driver's force and a turn signal at that frame / 핸들 힘·깜빡이
      self.handover.update({"press": bool(getattr(cs, "steeringPressed", False)),
                            "blinker": bool(getattr(cs, "leftBlinker", False)) or bool(getattr(cs, "rightBlinker", False))})
    if self._ahead:  # kova_egpu3ga_1224: the passed round's age, its number, the failed ones / 판 나이·번호·실패 수
      self.handover.update({"ahead_age_s": round(now - self._ready_at, 2) if self._ready_at is not None else None,
                            "round": self._round_no, "fails": self._fails})
    # kova_egpu3ga_1224 (QUIET_FIRST): while moving its first frame waits MOVING_FIRST_WAIT_S and, late or failed, goes the quiet way back;
    # ChestnutActive and the record's hand-over then at its first good frame (join). KOVA: 움직이며 — 첫 장 0.1초·조용한 되돌림
    quiet = (QUIET_FIRST and small is not None and cs is not None and hasattr(self.big, "kova_quiet")
             and not standstill(v_ego, getattr(cs, "standstill", None)))
    if quiet:
      self.big.kova_first_wait_s, self.big.kova_quiet = MOVING_FIRST_WAIT_S, self._quiet_back
      self._small_hold, self._gpu_hold, self._active_pending = small, chestnut_state, True
    else:
      self._put("ChestnutActive", True)
    if hasattr(self.big, "kova_child"):  # kova_carrotproc_1217: the child's metrics for this send, modeld's place for the child
      from openpilot.kovapilot.models import big_model_proc
      self.handover["first_wait_ms"] = round((MOVING_FIRST_WAIT_S if quiet else big_model_proc.FIRST_FRAME_WAIT_S) * 1e3, 1)
      self.big.kova_gpu = chestnut_state if chestnut_state is not None else self._gpu
      if big_model_proc.RT_AT_HANDOVER:
        self.big.kova_go_realtime()
    if chestnut_state is not None:
      chestnut_state.big = True
      chestnut_state.sends = 0  # the eGPU metrics read at its next send, as at a stock start
    if self._behind_thread is not None:  # kova_egpub1_1224: the first frames' times from here (first_frames)
      self._first = {"child_ms": [], "rt_ms": [], "gap_ms": [], "dropped": []}
    if self.models is not None and not quiet:
      self.models.handed_over()

  def _quiet_back(self, why: str, error: str | None, waited_s: float | None, limit_s: float | None):
    """kova_egpu3ga_1224 (QUIET_FIRST): the first frame of a hand-over while moving late or failed (the proxy's run calls it, in modeld's
    frame loop, instead of raising into modeld's stock fallback - 'Big Model Failed'): the big model never drove. The small model for
    pick from here (modeld still holds the proxy), the child off modeld's core first (kova_go_back, as a failed pre-run's), the proxy no
    longer the big model (chestnut False, no memory backup or timing for this frame), modeld's chestnutGpuState back to the small one,
    this frame no output (None, as OutputHold's held frame), modeld's frame drops from zero after it (pre_run_paused once), ChestnutActive
    never on, the small model this start (_failed: ChestnutLoading off, one big_failed line, the child ended, none again). Never raises.
    KOVA: 움직이며 넘긴 첫 장이 늦거나 실패 — 조용한 되돌림(그 장 출력 없음·다음 장부터 작은 모델·Big Model Failed 없음)."""
    self._small_back = self._small_hold
    self._active_pending = False
    try:
      big = self.big
      back = self._child_back(big)
      big.chestnut = False
      big.kova_hold_backup = None
      big.kova_timing = None
      if self._gpu_hold is not None:
        self._gpu_hold.big = False
      self._paused = True
      self._first = None
      self._failed("first_frame_late" if why == "late" else "first_frame_failed", self.result[1] if self.result else None, self.clock(),
                   {"why": why, "run_error": error, "waited_ms": _ms(waited_s), "limit_ms": _ms(limit_s), "child_back": back,
                    "handover": {k: _round(v) for k, v in self.handover.items()}})
    except Exception:
      cloudlog.exception("kova_smallfirst: the quiet way back failed")
    return None

  def _fell_back(self) -> None:
    self.state = DONE
    if not self.loading_cleared:
      self._put("ChestnutLoading", False)
      self.loading_cleared = True
    # kova_egpub1_1224: the first frames' record when the stock fallback came before the join's end (nothing in the old way)
    self.log_line("fell_back", {"frames": self.n, "t_s": round(self.clock() - self.t0, 2), **self._first_fields()})
    self._stop_big("fell_back")  # kova_carrotproc_1217: the stock fallback took the small model back - the child is ended

  # ---- each frame with a model output: modeld's action right after prev_action = action ----------------------------------------
  def join(self, action, chestnut: bool, v_ego: float, frame_id: int | None = None, exec_s: float | None = None,
           drop_ratio: float | None = None):
    """modeld's action to send (fill_model_msg, then our additions on top in LaneCurvature): from the hand-over on its curvature
    and (JOIN_ACCEL) acceleration and shouldStop joined (a new Action), else the action itself. prev_action keeps the model's own.
    frame_id, exec_s, drop_ratio (meta_main.frame_id, model_execution_time, frame_drop_ratio) feed the loading line.
    KOVA: 보낼 모델 행동 — 넘김부터 곡률·가속·정차 판단 이어 붙임, 우리 덧곡률은 그 위에."""
    if self.state == DONE:
      return action
    if self._behind_thread is not None:  # kova_egpub1_1224: the new way's guard and first frames (the old way: nothing here)
      self._seen(chestnut, frame_id, exec_s)
    if not chestnut:
      if self.state == BIG:
        self._fell_back()
        return action
      self.last_base, self.last_accel = float(action.desiredCurvature), float(action.desiredAcceleration)
      if frame_id is not None:
        self._summary(frame_id, exec_s or 0., (drop_ratio or 0.) * 100.)
      return action
    if self.state != BIG:
      return action
    k_big, a_big = float(action.desiredCurvature), float(action.desiredAcceleration)
    if self.n == 0:
      if self._active_pending:  # kova_egpu3ga_1224: the first good big frame of a hand-over while moving - from here it drives
        self._active_pending = False
        self._put("ChestnutActive", True)
        if self.models is not None:
          self.models.handed_over()
      self.delta = (self.last_base - k_big) if self.last_base is not None and self.frames > 0 else 0.
      prev = self.last_accel if self.last_accel is not None else a_big
      # the smoothing's target stepped at the hand-over by (its output before - its new output) / alpha (the raw gap); joined, the
      # target starts from the small model's last acceleration and goes to the big model's in a straight line
      self.acc_gap = (prev - a_big) / self.alpha if JOIN_ACCEL and self.frames > 0 else 0.
      self.acc_part, self.acc_prev, self.acc_done = 0., prev, self.acc_gap == 0.
      self._log_handover(action, v_ego)
    k_out = joined(k_big, self.delta, self.n, self.frames)
    a_out, stop_out = a_big, action.shouldStop
    if not self.acc_done:
      ramp = max(0., 1. - self.n / self.frames)
      raw = (a_big - (1. - self.alpha) * self.acc_prev) / self.alpha  # the big model's target this frame (modeld's smoothing input)
      self.acc_part = self.alpha * self.acc_gap * ramp + (1. - self.alpha) * self.acc_part
      a_out = a_big + self.acc_part
      stop_out = should_stop(v_ego, raw + self.acc_gap * ramp)  # modeld judges shouldStop on the target, so on the joined one
      self.acc_done = ramp == 0. and abs(self.acc_part) < JOIN_ACCEL_DONE
    self.acc_prev = a_big
    self.n += 1
    if self.n == LOADING_CLEAR_FRAMES and not self.loading_cleared:
      self._put("ChestnutLoading", False)
      self.loading_cleared = True
    if self.n == self.frames:
      # kova_egpub1_1224: the first frames' record with it (nothing in the old way)
      self.log_line("joined", {"frames": self.n, "t_s": round(self.clock() - self.t0, 2), "acc_part": round(self.acc_part, 4),
                               **self._first_fields()})
    if self.n >= max(self.frames, LOADING_CLEAR_FRAMES) and self.acc_done:
      self.state = DONE
    if k_out == k_big and a_out == a_big and stop_out == action.shouldStop:
      return action
    return log.ModelDataV2.Action(desiredCurvature=float(k_out), desiredAcceleration=float(a_out), shouldStop=bool(stop_out))

  def _log_handover(self, action, v_ego: float) -> None:
    a_big = float(action.desiredAcceleration)
    da = None if self.last_accel is None else self.last_accel - a_big
    fields = dict(self.handover)
    fields.update({"dk": self.delta, "dlat": self.delta * v_ego * v_ego, "k_prev": self.last_base,
                   "k_big": float(action.desiredCurvature), "da": da, "da_gap": None if da is None else da / self.alpha,
                   "a_prev": self.last_accel, "a_big": a_big, "stop_big": bool(action.shouldStop), "join_s": JOIN_SECONDS,
                   "join_accel": JOIN_ACCEL})
    self.log_line("handover", {k: _round(v) for k, v in fields.items()})

  def _summary(self, frame_id: int, work: float, drop_perc: float) -> None:
    """One line a second while the big model loads: the small model's frames and run time (modelV2 modelExecutionTime,
    frameDropPerc as modeld filters it); with COUNT_LATE (carrot c) also its late frames: work over LATE_WORK_S, a gap between two
    outputs over LATE_GAP_S, dropped camera frames (frameId gaps). Nothing else is done with them (D4).
    KOVA: 불러오는 동안 작은 모델 1초 요약."""
    now = self.clock()
    fid = int(frame_id)
    s = self._sum
    if s is None:
      s = self._sum = {"t": now, "frames": 0, "ms": 0., "max": 0., "work": 0, "gap": 0, "camera": 0, "gap_max": 0.}
    if self._sum_fid is not None and fid > self._sum_fid + 1:
      s["camera"] += fid - self._sum_fid - 1
    if self._sum_last_t is not None:
      gap = now - self._sum_last_t
      s["gap"] += gap > LATE_GAP_S
      s["gap_max"] = max(s["gap_max"], gap)
    self._sum_fid, self._sum_last_t = fid, now
    s["frames"] += 1
    s["ms"] += work * 1e3
    s["max"] = max(s["max"], work * 1e3)
    s["work"] += work > LATE_WORK_S
    if now - s["t"] >= SUMMARY_S:
      line = {"state": self.state, "t_s": round(now - self.t0, 2), "frames": s["frames"],
              "exec_ms_mean": round(s["ms"] / s["frames"], 1), "exec_ms_max": round(s["max"], 1), "drop_perc": round(drop_perc, 2)}
      if COUNT_LATE:
        line.update({"late_work": s["work"], "late_gap": s["gap"], "late_camera": s["camera"], "gap_ms_max": round(s["gap_max"] * 1e3, 1)})
      self.log_line("loading", line)
      self._sum = None

  def _put(self, key: str, value: bool) -> None:
    if self.params is None:
      return
    try:
      self.params.put_bool(key, value)
    except Exception:
      cloudlog.exception(f"kova_smallfirst: {key} write failed")
