"""Always-on lateral (steering.always_on): steering assist that outlives cruise.

Panda safety (ALT_EXP_ALWAYS_ON_LATERAL) allows lateral commands without cruise after a
driver engagement while the car moves and the RX checks are valid, also while the driver brakes.
This runtime owns the openpilot side, which must stay within that permission:

- arm: a cruise engagement (openpilot enabled rising edge), or the LFA button where the
  safety mode reads it (Hyundai/Kia/Genesis CAN FD). Refused while an entry block is present.
- LFA button while steering (always-on lateral or engaged cruise): steering off, also while cruise is engaged (cruise then
  drives without steering, driver_off, selfdriveState.alwaysOnLateralDriverOff; the cluster hides the LFA icon), until
  the next LFA press turns it on again (janpoo 11/29 22:06 "lfa를 눌렀을 때 없어지면 돼 ... 꺼진 상태에서 켜면 다시 녹색으로";
  sunnypilot MADS: LFA with cruise engaged is manualSteeringRequired, lateral off and cruise on). A new cruise engagement
  turns it on again, like any steering that is off (vault 10-Rules/FEATURE_DEFINITIONS.md: "크루즈가 켜질 때 조향이 꺼져
  있으면 같이 켠다"). Before, with cruise engaged the press only disarmed always-on lateral and cruise kept steering.
- disarm (needs a new request): LFA button again, a system or steering fault (as
  openpilot would immediately disable, or soft disable lasting more than SOFT_FAULT_HOLD_NS), terminal driver monitoring alert or lockout,
  or panda safety blocking our steering frames in two pandaStates intervals in a row (copies of stock frames that panda
  drops by design, counted in carState.copyTxRejected, are not our steering: in the 11/29 drive they alone turned it off
  8 times; in 000007b0 the uncounted camera MDPS mirror copies 0xEA twice, opendbc now counts them).
- alert: turned off by the driver (LFA button) it shows the small "Always-on Steering Off" with the short disengage
  sound; any other cause, also a real fault at the same moment as a gear change, warns with "TAKE CONTROL" (janpoo 11/28).
- KOVA kova_steerfix_1223 (janpoo 12/23 07:47:24 '1. A 2. A 3.B 6.A 7.A 8.A', 글 1585066257131241623): a SOFT_DISABLE fault is a fault only
  after SOFT_FAULT_HOLD_NS (0.5 s) in a row - shorter, steering goes on and nothing is released (the 0.06 s locationd errors of the 12/21
  and 12/22 drives released it silently and the next brake press stopped the steering without a warning); a SOFT_DISABLE event that
  is not there every step while its cause lasts (only with cruise engaged, once, or latched - SOFT_AT_ONCE_EVENTS, the big model
  failure) is a fault at once as before; released while cruise is engaged it stays silent as before (cruise steers on, the stock
  alert shows); released by a held SOFT_DISABLE fault it turns on again by itself after FAULT_REARM_NS (1 s) of normal (not after
  IMMEDIATE_DISABLE, SOFT_AT_ONCE_EVENTS, panda blocking or the terminal driver monitoring, a driver off, P or R; with cruise off and
  steering again at once one short engage sound, kovaSteeringResumed, janpoo 12/23 10:00:03 '9. B'). The warning when
  the steering itself stops is one rule in selfdrived (bridges/steer_stop_warning.py).
  KOVA kova_steerfix_1223: SOFT 오류는 0.5초 넘게 이어질 때만 오류(그 안은 조향 계속·풀림 0) · 크루즈 켜짐 때만·한 번만·붙잡아 두는 SOFT(큰 모델 실패 등)는
  지금처럼 곧바로·다시 안 켬 · 크루즈 켜진 채 풀리면 지금처럼 조용(조향은 크루즈가 이어 감) · 0.5초 넘는 SOFT 오류로 풀린 뒤 1초 넘게 정상이면
  저절로 다시 켬(큰 오류·운전자 끔·P·R 뒤엔 안 켬) · 조향이 실제로 멈출 때 경고는 selfdrived 한 곳.
  KOVA kova_steerfix_1223c (janpoo 12/23 10:30:22 '12. C 13. B', 글 1585107266560856126): the 0.5 s are counted over the last
  SOFT_FAULT_WINDOW_NS (1 s) - a fault that flickers (a clean step now and then) is a fault once its steps of that second pass 0.5 s,
  at a step with the fault (13 B); at the step it turns on again by itself, our 'TAKE CONTROL' alerts of that stop still on the screen
  end (12 C, selfdrived: rearmed).
  KOVA kova_steerfix_1223c: 0.5초는 최근 1초 안 오류 걸음 합(깜빡이는 오류도 잡음, 그 걸음에 오류가 있을 때만) · 저절로 다시 켜는 걸음에
  화면에 남은 우리 'TAKE CONTROL' 경고 끝(selfdrived).
- a gear change to N, P or R alone pauses it silently and it resumes back in Drive, whatever the automatic cruise
  setting (janpoo 11/29, vault 10-Rules/FEATURE_DEFINITIONS.md; before only with the automatic engagement on). sunnypilot
  MADS pauses in wrongGear/reverseGear and resumes (mads.py:128-133, state.py paused); carrot steers whenever the gear is
  a driving gear (controlsd.py lateral_control_allowed). panda keeps its lateral engagement over the gear change and
  still needs the car moving. KOVA kova_sorrev_1219 (janpoo 12/19 15:23 'A'): the lever passing between two positions reads an
  unknown gear for a moment (the Sorento LVR12 CF_Lvr_Gear 14, about 10 ms); up to GEAR_UNKNOWN_PAUSE_NS (0.5 s) in a row that is
  the gear change too, longer it is a fault as before (a lost gear signal).
  KOVA kova_sorrev_1219: 레버 칸 사이의 짧은 unknown(쏘렌토 LVR12 14, 약 10 ms)도 0.5초 안이면 기어 바꾸는 중(쉬기), 넘으면 지금처럼 'TAKE CONTROL'.
- the driver's belt or door is a driver condition, not a fault (janpoo 11/30, engagement/driver_condition.py): stopped
  (P, R, N or standing still) it pauses silently like the gear change and resumes with the belt latched, the door closed
  and Drive; driving it keeps steering, the car events only warn. Before (7391d8f1e, 11/28) any SOFT_DISABLE was a
  fault, so unlatching the belt in Park turned it off with "TAKE CONTROL" (000007b5 4516.05 s, 000007b1, 000007b2).
- pause (resumes by itself): regen braking, and in controlsd standstill and steering faults that openpilot only warns
  about. The brake pedal ends cruise (longitudinal) only; steering continues while the driver brakes.
- the driver's steering never pauses it, the same single path as with cruise engaged (kova_handover_1201, janpoo 12/01
  21:31 "핸들을 잡을 때 운전자와 콤마와의 힘싸움 ... 자연스럽게 인계되고 자연스럽게 조향에 개입", 21:33 plan approved; vault
  10-Rules/FEATURE_DEFINITIONS.md): steering stays on and the Hyundai angle carcontroller hands the wheel over along one
  smooth curve of the driver torque (lower torque ceiling, command closer to the wheel) and takes it back slowly after the
  release. Before, steeringPressed paused it: in 000007c2 and 000007c3 the steering stopped within 0.01 s of
  steeringPressed 45 times (the MDPS torque ceiling from about 0.54 to 0 in one frame, the cluster LFA icon green to
  white), came back 0.85 to 3.6 s after the release and then moved the command at 100 deg/s (90th percentile 424 deg/s).
  The nudge toward a lane change (000007c3 16:48:50.43, the reason for the cd892f852 exception) is covered by this too;
  steering against an automatic lane change still ends it (AutoLaneChange opposite_steer), as with cruise engaged.
  KOVA: 상시 조향만 켜진 때도 핸들을 잡으면 조향을 멈추지 않는다(크루즈 켜진 때와 같은 한 길). 힘만 매끄럽게 줄이고 놓으면 천천히 돌려받는다.
- KOVA kova_lfabtn_1208 (janpoo 12/08 17:40·18:03 A): the LFA button turns comma steering on and off whatever the
  setting on the cars whose panda reads it (CarParams.kovaFlags ALWAYS_ON_LATERAL_LFA_ONLY with the setting off, the panda flag set as
  with it on). There a cruise engagement does not arm always-on lateral: cruise steers and its steering ends with cruise, as
  without the flag. The LFA button arms it by the same rules as with the setting on (no entry block) and it then outlives
  cruise; the LFA button while cruise steers turns the steering off (driver_off, cruise drives on) and the next press arms
  always-on lateral. A new cruise engagement turns the steering off by the LFA button on again, also with the setting off
  (vault 10-Rules/FEATURE_DEFINITIONS.md "크루즈가 켜질 때 조향이 꺼져 있으면 같이 켠다"). Pause, disarm and alerts are unchanged.
  KOVA kova_lfabtn_1208: 설정 끔 CAN FD 차 — 크루즈 켜짐은 항시 조향을 켜지 않고(크루즈 조향은 크루즈와 같이 꺼짐), LFA 버튼은 켬과
  같은 규칙으로 항시 조향을 켬(크루즈가 꺼져도 이어 감). 크루즈 조향 중 LFA = 조향만 꺼짐, 다음 LFA = 항시 조향 켬. 새 크루즈 켜짐은
  LFA 로 끈 조향을 다시 켬(끔에서도). 쉼·꺼짐·알림은 그대로.
- KOVA kova_canmain_1209 (janpoo 12/09 20:40 'can 은 main 을 켜는 것 자체가 조향', 21:01 승인 ①B·②A):
  on a Hyundai/Kia CAN car with stock longitudinal (CarParams flag HYUNDAI_CAN_MAIN_STEER, vehicle/can_main_steer.py) the
  cruise MAIN is the steering switch, also with the setting off: the MAIN turning on asks for always-on lateral like the LFA
  button - at once after a driver MAIN press (also waiting in P or R or for an entry block to go), after our MAIN press (always-on
  steering or the automatic cruise on) at the first accelerator press or release 20 s into Drive (decision 1 B, the CAN FD
  automatic cruise first start, DriveStartWait), earlier with SET or the MAIN turned off and on by the driver - and the MAIN
  turning off turns it off like the LFA button, with its small alert (decision 2 A). A cruise engagement arms it as before, so
  the steering outlives the cruise ended by the brake or CANCEL; the gear, belt and door pauses are unchanged. The LFA (LDW)
  button of a car that has it (HAS_LDA_BUTTON) works as on CAN FD, except the cars waiting for their signal in a log.
  KOVA kova_canmain_1209: CAN 차 MAIN = 조향 스위치(설정 끔에도). 운전자 MAIN 켜짐 = 곧바로(P·R·진입 막힘이면 풀릴 때까지), 콤마 MAIN =
  D 20초 뒤 첫 가속 페달 밟음/뗌(①B, 그 전 SET·MAIN 다시 = 곧바로), MAIN 꺼짐 = LFA 처럼 끔·작은 알림(②A). 크루즈로 켠 조향은 브레이크·
  CANCEL 뒤에도 이어 감, 기어·벨트·문 쉼 그대로. LFA(LDW) 버튼 있는 차는 CAN FD 처럼(신호 확인 전 차 빼고).
- KOVA kova_canmain2_1210 (janpoo 12/10 09:29 '자동크루즈나 항시조향에 따라, 종방향이랑은 상관 없잖아', 09:42 승인 ①A·②A):
  the same on a Hyundai/Kia CAN car with openpilot longitudinal (the openpilot MAIN of opendbc car/hyundai/can_oplong_main.py is
  carState.cruiseState.available); its MAIN on at the first step is ours (started on by the settings) and asks like our MAIN
  (decision 1 B). KOVA kova_canmain2_1210: openpilot 종방향 CAN 도 같음, 첫 걸음에 켜진 MAIN = 설정으로 켠 콤마 MAIN(①B).
- KOVA kova_teslaaolimpl_1210 (janpoo 12/10 17:44 'bfayers hw45 기준', 17:57 '브레이크 때 조향 유지 = kova 상시조향', 18:13 '상시조향
  켬이 유지, 끔이 끔'): the Tesla Model Y HW4.5 (Gen2) with the setting on, the meaning of the bfayers hw45 'remain active' in our
  code. A cruise engagement arms it as above; the brake or the stalk ending cruise keeps the steering (comma does not cancel the
  TACC). It ends (a new cruise engagement arms it again) on the driver's hard steering (steerDisengage: hands-on level 3, the EAC
  high angle rate error, 5 Nm torsion bar torque, as panda tesla.h), on the two-pedal gesture (one pedal held, the other pressed and
  released) and on the car's Autosteer setting (invalidLkasSetting: the stock Autosteer takes over, B of 12/10 11:22), each with the
  small "Always-on Steering Off"; driving with the door or the belt open, and N or P at 2.5 m/s (9 km/h) or more, end it with
  "TAKE CONTROL" at once (bfayers warns 3 s first; this runtime has no warning-then-off path). Faults and panda blocking our frames
  end it as above. The pauses are the ones above (N, P, R, the door or belt while stopped); the car has no brake hold or parking
  brake field. While the Autosteer setting is on nothing arms it, and panda tesla.h drops its arming at the stock Autosteer.
  KOVA kova_teslaaolimpl_1210: 테슬라 HW4.5(Gen2) 켬 = bfayers 유지 뜻(우리 코드). 크루즈 켜짐 = 켬, 브레이크·휠 TACC 끔 = 조향 계속(취소 0).
- KOVA kova_minspeed_1227 (janpoo 12/27 14:43:18 글 1586620470906589246 '상시조향과 자동크루즈의 최저 활성 속도를 사용자 설정으로', 14:47:03 글
  1586621414859870249 '1. A'): the setting steering.always_on_min_speed ('항시 조향 최저 속도', km/h, read once a second, 0 = as before):
  with cruise not engaged (always-on lateral alone; with cruise engaged it is not looked at), below it the steering pauses like the gear
  change (quietly, nothing released, no 'TAKE CONTROL'; a fault at that moment is a fault as before), and it steers again once vEgo
  reaches the setting plus ALWAYS_ON_MIN_SPEED_RESUME_KPH (3 km/h) - with the short engage sound kovaSteeringResumed by its rule
  (steering at once, not standing, above the steering speed). The speed is vEgo, as the automatic cruise speed rule of opendbc
  kova_auto_cruise_speed.py. The same path on every car of this runtime (Hyundai/Kia/Genesis CAN and CAN FD, Tesla HW4.5).
  KOVA kova_minspeed_1227: 크루즈 꺼진 항시 조향만 — 설정(vEgo) 밑이면 기어 쉼처럼 조용히 쉼(풀림·경고 0), 설정+3 km/h 부터 다시 잡음(짧은
  켜짐 소리 규칙 그대로), 0 = 지금처럼, 크루즈 켜진 동안은 안 봄.
- KOVA kova_minspeed2_1227 (janpoo 12/27 16:20:38 글 1586644964694167596 '2. B'): cruise ending (the brake, CANCEL or anything else) below
  the setting while always-on lateral steers on carries the steering on (min_speed_carry): no speed pause until the car stops (stopped:
  P, R, N or standing, the standstill pause rule) or vEgo reaches the setting + 3 km/h; after that the rule above (so the start after the
  stop pauses below the setting). The gear, door, belt, fault and off rules are as before - the carry only holds back the speed pause.
  Cruise engaged again clears it, every start begins without it.
  KOVA kova_minspeed2_1227: 브레이크 등으로 크루즈가 꺼진 순간 설정 밑이면 '이어 감' — 설 때(P·R·N·정차)까지 또는 설정+3 km/h 까지 속도 쉼 0,
  그 뒤(정차 뒤 출발)부터 최저 속도 봄. 기어·문·띠·고장·끔 규칙 그대로, 크루즈 다시 켜면 지움, 시동마다 꺼짐.
  끝(TACC 다시 켤 때까지): 핸들 세게·두 페달 몸짓·메뉴 오토스티어 켬 = 작은 'Always-on Steering Off', 달리며 문·벨트·시속 9 km 넘어 N·P =
  곧바로 'TAKE CONTROL'(bfayers 3초 경고 길 없음). 쉼 그대로(N·P·R·정차 중 문·벨트), 브레이크 홀드·주차 브레이크 칸 없음.
"""
from collections import deque

from openpilot.cereal import log
from opendbc.car.structs import car
from openpilot.kovapilot.bridges.driver_monitoring import monitoring_is_disabled
from openpilot.kovapilot.engagement.always_lateral import LateralInputs, LateralState, next_lateral_state
from openpilot.kovapilot.engagement.driver_condition import DRIVER_CONDITION_EVENTS, STOPPED_GEARS, stopped
from openpilot.kovapilot.engagement.pedal_resume import DriveStartWait  # KOVA kova_canmain_1209
from openpilot.kovapilot.vehicle.always_lateral import always_on_lateral_enabled, always_on_lateral_lfa_only, lfa_button_engages
from openpilot.kovapilot.vehicle.can_main_steer import can_lfa_button_engages, can_main_steer_enabled  # KOVA kova_canmain_1209
from openpilot.kovapilot.vehicle.can_main_steer import can_oplong_main_enabled  # KOVA kova_canmain2_1210
from openpilot.kovapilot.vehicle.always_lateral import tesla_always_on_lateral  # KOVA kova_teslaaolimpl_1210
from openpilot.kovapilot.vehicle.always_lateral import ALWAYS_ON_MIN_SPEED_RESUME_KPH, read_always_on_min_speed  # KOVA kova_minspeed_1227
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from openpilot.kovapilot.bridges.auto_engage_runtime import StepReads, panda_safety_ready
from openpilot.kovapilot.config.parked_setting import fresh_message, stopped_in_park
from openpilot.kovapilot.engagement.auto_engage import AutoEngage, AutoEngageInputs
from openpilot.kovapilot.engagement.pedal_resume import accelerator_start_allowed, steering_blocks
from openpilot.selfdrive.selfdrived.events import ET, EVENTS

EventName = log.OnroadEvent.EventName
ButtonType = car.CarState.ButtonEvent.Type
GearShifter = car.CarState.GearShifter
AlertLevel = log.DriverMonitoringState.AlertLevel

# Events about cruise and longitudinal control only, or handled as a pause.
NOT_LATERAL_EVENTS = frozenset((
  EventName.accFaulted, EventName.radarFault, EventName.radarTempUnavailable, EventName.cruiseDisabled,
  EventName.speedTooLow, EventName.belowEngageSpeed, EventName.wrongCarMode, EventName.wrongCruiseMode,
  EventName.resumeBlocked, EventName.buttonCancel, EventName.pedalPressed,
  # the cruise MAIN off (carState.cruiseState.available, the driver MAIN off with openpilot longitudinal on CAN-FD
  # camera SCC cars): cruise only, the LFA button still turns always-on lateral on
  EventName.wrongCarMode,
))
# Gears the driver selects to leave Drive: their own SOFT_DISABLE (wrongGear) is the gear change, not a fault.
GEAR_CHANGE_GEARS = STOPPED_GEARS
GEAR_CHANGE_EVENTS = frozenset((EventName.wrongGear,))
# Pauses, not faults: the gear change and the driver's belt or door (disable types only while stopped)
PAUSE_EVENTS = GEAR_CHANGE_EVENTS | DRIVER_CONDITION_EVENTS
# KOVA kova_sorrev_1219 (janpoo 12/19 15:23 'A'): the gear lever passing between two positions reads a gear outside the car's table for
# a moment (the 12/19 Sorento drive 00000041 segment 2: LVR12 CF_Lvr_Gear 14 for one frame, about 10 ms, between D, N, R and P), carState
# gearShifter unknown with its wrongGear. Up to this long in a row (runtime steps, STEP_NS) it is that gear change, a pause like N, P or R;
# longer it is a fault as before (a lost gear signal, "TAKE CONTROL"). 0 = the old behavior (an unknown gear is a fault at once).
# KOVA kova_sorrev_1219: 레버 칸 사이 짧은 기어 모름 0.5초(50걸음) 안 = 기어 바꾸는 중(쉬기), 넘으면 지금처럼 끔·경고, 0 = 옛 동작
GEAR_UNKNOWN_PAUSE_NS = 500_000_000
# KOVA kova_steerfix_1223 (janpoo 12/23 07:47:24 '1. A', 글 1585066257131241623): a SOFT_DISABLE fault (the same events as before: cruise only
# events and the driver's belt and door left out) is a fault only once it has lasted more than this long, counted in runtime steps
# (STEP_NS) like the unknown gear above, over SOFT_FAULT_WINDOW_NS below (kova_steerfix_1223c). Up to this long it is no fault at all
# (system_fault, the pause judgement and the departure fault alike): steering goes on with cruise engaged, alone and at the brake. The 7
# faults measured in the 12/21 and 12/22 drives (all locationd) lasted 0.059 to 0.12 s (kova_steeroff_1223 RESULT 3절); cruise itself keeps
# its stock 3 s. IMMEDIATE_DISABLE, panda blocking our frames and the terminal driver monitoring stay at once. 0 = the old behavior (one
# step is a fault).
# KOVA kova_steerfix_1223: SOFT_DISABLE 종류 오류는 0.5초(50걸음) 넘을 때만 오류 — 그 안은 조향 계속·풀림 0(잰 오류 7번 0.059~0.12초).
# IMMEDIATE·판다 막음·운전자 감시 끝은 그대로 곧바로, 0 = 옛 동작.
SOFT_FAULT_HOLD_NS = 500_000_000
# KOVA kova_steerfix_1223c (janpoo 12/23 10:30:22 '13. B', 글 1585107266560856126; parent check chk_flicker 10:26:54): the hold above counts
# the fault steps of the last this long (this step included), and only at a step with the fault: a fault in a row is a fault at the same
# step as before (0.51 s), a short one alone (0.06 to 0.12 s) is held as before, and one that flickers (one clean 10 ms step now and
# then: 0.45 s fault / 0.01 s clean is 98 % fault) is a fault once its steps of that second pass the hold - before, every clean step
# started over and such a fault never ended the steering. A step without the fault is never one, whatever the window holds (with the
# hold 0: one step is a fault, a clean step is none = the old behavior). Never shorter than the hold plus one step.
# KOVA kova_steerfix_1223c: SOFT 오류는 그 걸음에 오류가 있고 최근 1초(100걸음) 안 오류 걸음 합이 0.5초를 넘을 때 오류 — 이어진 오류는
# 지금과 같은 걸음, 따로 난 짧은 오류는 그대로 버팀, 깜빡이는 오류(98 %)도 잡음. 오류 없는 걸음은 오류 아님(HOLD 0 = 옛 동작)
SOFT_FAULT_WINDOW_NS = 1_000_000_000
# KOVA kova_steerfix_1223b: SOFT_DISABLE events that selfdrived does not add every step while their cause lasts, so holding them back says
# nothing about a short fault: they stay a fault at once (like IMMEDIATE_DISABLE) and never turn it on again by themselves. Every
# SOFT_DISABLE event of selfdrive/selfdrived/events.py was looked at (kovapilot/addon/events.py has none): bigModelFailed comes once at a
# new failure (selfdrived.py update_events) and every step only while big_model_active, which ends when openpilot is not engaged
# unless modelV2 is gone - with cruise off one step, with cruise engaged until the stock soft disable ends cruise, and in Park it is
# held up to 0.5 s and added once (models/big_model_park_hold.py); excessiveActuation is latched until the car restarts once found;
# steerTimeLimit is added nowhere (selfdrive/car/car_events.py, commented out), so its form is not known. The other SOFT_DISABLE
# events come every step while their cause lasts (cameras, locationd, paramsd, posenet, communication, the steering motor fault, ...).
# KOVA kova_steerfix_1223b: 크루즈 켜짐 때만·한 번만·붙잡아 두는(또는 내는 곳 없는) SOFT 사건 = 지금처럼 곧바로 오류·다시 안 켬(큰 모델 실패 등)
SOFT_AT_ONCE_EVENTS = frozenset((EventName.bigModelFailed, EventName.excessiveActuation, EventName.steerTimeLimit))
# KOVA kova_steerfix_1223 (janpoo 12/23 07:47:24 '3.B'): released by such a SOFT_DISABLE fault alone, always-on lateral turns on again by
# itself once everything has been normal more than this long in a row (no SOFT_DISABLE or IMMEDIATE_DISABLE event as above, no panda
# blocking, no entry block, no terminal driver monitoring), with cruise engaged (cruise steers then) or not (it steers again). Not after
# IMMEDIATE_DISABLE, panda blocking or the terminal driver monitoring (the driver turns it on again, as before), nor once the driver
# turned it off (LFA, the MAIN, CANCEL, the Tesla driver off) or chose P or R meanwhile, nor when it is on again some other way.
# 0 = the old behavior (it never turns on again by itself).
# KOVA kova_steerfix_1223: 0.5초 넘는 SOFT 오류로만 풀렸으면 1초 넘게 정상일 때 저절로 다시 켬 — 큰 오류·운전자 끔·P·R 뒤엔 안 켬, 0 = 다시 켬 끔(옛 동작).
FAULT_REARM_NS = 1_000_000_000
# Panda safety blocking this many frames between two pandaStates while we steer means it
# does not allow our lateral control (a single frame can race a brake press). Rejected stock-frame
# copies (carState.copyTxRejected) are left out, like sunnypilot MADS looks at panda's lateral
# permission (controlsAllowedLateral) and not at frames panda drops for other reasons.
TX_BLOCKED_LIMIT = 5
# ... in this many pandaStates intervals in a row. pandaStates.safetyTxBlocked and the rejected copies (returned in the CAN
# stream) are not read at the same moment, so a few copies fall into the neighboring interval: in the 11/29 drive 000007b0
# (rlog pandaStates against the returned rejected copies) blocked minus copies per interval while always-on lateral steered
# alone ran from -6 to +6 (1,547 of 1,615 intervals 0, both +5 and +6 right after a -5 and -6), never 5 or more in two
# intervals in a row. Panda refusing our steering frames (100 Hz) blocks about 10 in every interval.
# KOVA: 000007b0에서 '막힘-사본'은 읽는 때가 어긋나 한 칸에 -6~+6으로 흔들렸다(+5·+6 옆엔 항상 -5·-6). 두 칸 잇따라 5 이상일 때만 본다.
TX_BLOCKED_INTERVALS = 2
# KOVA kova_canmain_1209: selfdrived steps this runtime once per carState (100 Hz); the CAN MAIN clock counts those steps
STEP_NS = 10_000_000
# KOVA kova_canmain_1209: a driver MAIN press (carState mainCruise) this soon before the cruise MAIN turned on turned it on
# (the 12/08 Sorento drive 00000015: the MAIN followed the press in 0.03 to 0.06 s). KOVA: 운전자 MAIN 누름 뒤 1초 안 켜짐 = 운전자.
MAIN_PRESS_WINDOW_NS = 1_000_000_000
# KOVA kova_teslaaolimpl_1210 (janpoo 12/10 17:44 'bfayers hw45 기준'): Tesla HW4.5 ends while driving — the door or belt events
# with openpilot steering (engagement/driver_condition.py), and N or P at this speed or more (R pauses at any speed)
# KOVA kova_teslaaolimpl_1210: 테슬라 HW4.5 끝 — 달리며 문·벨트 이벤트, 2.5 m/s(시속 9 km) 이상에서 N·P(R 은 늘 쉼)
TESLA_DRIVING_END_EVENTS = frozenset((EventName.doorOpenDriving, EventName.seatbeltUnlatchedDriving))
TESLA_GEAR_END_GEARS = (GearShifter.neutral, GearShifter.park)
TESLA_GEAR_END_SPEED = 2.5  # m/s
# KOVA kova_kovaweb_1216_fix3b (janpoo 12/16 D9 A): a boot whose reserved settings were not applied (selfdrived adds it every step) - nothing
# here turns steering on. KOVA kova_kovaweb_1216_fix3b: 설정 반영 실패 부팅 — 여기서 조향을 켜는 길 모두 거절
SETTINGS_NOT_APPLIED = EventName.kovaSettingsNotApplied
# KOVA kova_minspeed_1227: how often the runtime reads '항시 조향 최저 속도' (as the automatic cruise runtime its settings). KOVA: 1초마다
MIN_SPEED_POLL_NS = 1_000_000_000


def steering_requested(ss, kss=None) -> bool:
  """controlsd: openpilot steers when engaged unless the driver turned the steering off with the LFA button
  (alwaysOnLateralDriverOff, cruise then drives without steering), or always-on lateral is active. ss: selfdriveState (active);
  kss: kovaSelfdriveState (our fields, kova_up10_1215 5부 B), ss when None (an object with all three)."""
  kss = ss if kss is None else kss
  return bool((ss.active and not kss.alwaysOnLateralDriverOff) or kss.alwaysOnLateralActive)


def has_event_type(events, event_type: str, ignored=frozenset()) -> bool:
  return any(event_type in EVENTS.get(name, {}) for name in events.names if name not in NOT_LATERAL_EVENTS and name not in ignored)


def soft_fault_held(steps: int) -> bool:
  """KOVA kova_steerfix_1223: a SOFT_DISABLE fault seen this many steps (of the window, kova_steerfix_1223c) has lasted more than
  SOFT_FAULT_HOLD_NS. KOVA: 오류 걸음 수로 0.5초를 넘었나."""
  return steps * STEP_NS > SOFT_FAULT_HOLD_NS


class SoftFaultWindow:
  """KOVA kova_steerfix_1223c (janpoo 12/23 10:30:22 '13. B'): the SOFT_DISABLE fault steps of the last SOFT_FAULT_WINDOW_NS, this step
  included (one update per runtime step). KOVA kova_steerfix_1223c: 최근 1초 안 오류 걸음."""

  def __init__(self) -> None:
    self.step = 0
    self.fault_steps: deque[int] = deque()  # the step numbers with the fault, oldest first

  def update(self, fault: bool) -> bool:
    """True = a fault now: the fault in this step and more than SOFT_FAULT_HOLD_NS of fault steps in the window."""
    self.step += 1
    if fault:
      self.fault_steps.append(self.step)
    window_steps = max(SOFT_FAULT_WINDOW_NS, SOFT_FAULT_HOLD_NS + STEP_NS) // STEP_NS
    while self.fault_steps and self.fault_steps[0] <= self.step - window_steps:
      self.fault_steps.popleft()
    return fault and soft_fault_held(len(self.fault_steps))


class PedalGesture:
  """KOVA kova_teslaaolimpl_1210: one pedal held while the other is pressed and released (the bfayers hw45 'both pedals' meaning,
  our code): found at the release of the tapped pedal; releasing the held pedal first cancels it, and moving from one pedal to the
  other (launch, hill start) is not it. KOVA: 한 페달을 밟은 채 다른 페달을 밟았다 뗌(뗄 때 셈, 밟던 페달을 먼저 떼면 0)."""

  def __init__(self):
    self.gas_prev = False
    self.brake_prev = False
    self.gas_tapping = False  # the gas went down while the brake was held
    self.brake_tapping = False  # the brake went down while the gas was held

  @staticmethod
  def _tap(held: bool, now: bool, prev: bool, tapping: bool) -> tuple[bool, bool]:
    if not held:
      return False, False
    if now and not prev:
      return False, True
    if tapping and prev and not now:
      return True, False
    return False, tapping

  def update(self, gas: bool, brake: bool) -> bool:
    gas_tap, self.gas_tapping = self._tap(brake, gas, self.gas_prev, self.gas_tapping)
    brake_tap, self.brake_tapping = self._tap(gas, brake, self.brake_prev, self.brake_tapping)
    self.gas_prev, self.brake_prev = gas, brake
    return gas_tap or brake_tap


class AlwaysLateralRuntime:
  def __init__(self, CP, params=None):
    # KOVA kova_canmain_1209 (janpoo 12/09 20:40 'can 은 main 을 켜는 것 자체가 조향', 21:01 승인 ①B·②A): a Hyundai/Kia CAN car with
    # stock longitudinal (HYUNDAI_CAN_MAIN_STEER): the cruise MAIN is the steering switch, also with the setting off; the LFA (LDW)
    # button where the car has it. KOVA kova_canmain_1209: CAN 차 MAIN = 조향 스위치(설정 끔에도), LFA(LDW) 버튼 있는 차는 LFA 도.
    self.can_main = can_main_steer_enabled(CP)
    # KOVA kova_canmain2_1210: openpilot longitudinal CAN: the MAIN starts with the settings (the first step below)
    # KOVA kova_canmain2_1210: openpilot 종방향 CAN — MAIN 시작 = 설정(아래 첫 걸음)
    self.can_main_oplong = self.can_main and can_oplong_main_enabled(CP)
    self.available = always_on_lateral_enabled(CP) or self.can_main
    self.lfa_button = self.available and (lfa_button_engages(CP) or can_lfa_button_engages(CP))
    # KOVA kova_lfabtn_1208: a cruise engagement arms always-on lateral only with the setting on (not the LFA-only car)
    # KOVA kova_lfabtn_1208: 크루즈 켜짐이 항시 조향을 켜는지 = 설정 켬(LFA 로만 켜는 차는 아님)
    self.cruise_arms = self.available and not always_on_lateral_lfa_only(CP)
    self.state = LateralState.DISABLED
    self.enabled_prev = False
    self.owner_prev = False  # always-on lateral was the only lateral owner
    self.tx_blocked_prev: int | None = None
    self.tx_blocked_over = 0  # pandaStates intervals in a row with TX_BLOCKED_LIMIT or more of our frames blocked
    self.copy_rejected_prev = 0
    self.output_prev = False
    self.active = False
    self.paused = False  # a gear change out of Drive, or the driver's belt or door while stopped
    self.gear_unknown_steps = 0  # KOVA kova_sorrev_1219: carState steps in a row with the gear unknown. KOVA: 기어 모름이 이어진 걸음 수
    self.driver_off = False  # the driver turned the steering off with the LFA button
    # KOVA kova_canmain_1209: the cruise MAIN (carState.cruiseState.available) of the CAN MAIN switch. KOVA: CAN MAIN 상태
    self.now_ns = 0  # steps * STEP_NS
    self.main_prev: bool | None = None  # the MAIN in the last step (None before the first)
    self.driver_main_ns: int | None = None  # the last driver MAIN press
    self.main_pending: str | None = None  # "driver" or "comma": the MAIN turned on and asks for always-on lateral
    self.drive_wait = DriveStartWait()
    self.gas_prev = False
    self.cp = CP
    self.departure = AutoEngage(seen_session=True) if (
      self.available and CP.alternativeExperience & ALTERNATIVE_EXPERIENCE.CANFD_LATERAL_DEPARTURE) else None
    self.departure_engaged = False
    self.departure_wait = DriveStartWait() if self.departure is not None else None
    # KOVA kova_teslaaolimpl_1210: the Tesla HW4.5 ends (_tesla_step). KOVA: 테슬라 HW4.5 끝
    self.tesla = self.available and tesla_always_on_lateral(CP)
    self.pedal_gesture = PedalGesture()
    # KOVA kova_kovaweb_1216_fix3b (D9 A): an LFA press refused in this step for SETTINGS_NOT_APPLIED (selfdrived shows the entry block)
    self.refused_press = False
    # KOVA kova_steerfix_1223: steps with a SOFT_DISABLE fault (as system_fault and as the pause judgement leave events out; over the last
    # SOFT_FAULT_WINDOW_NS since kova_steerfix_1223c), steps in a row with everything normal (FAULT_REARM_NS), released by such a SOFT
    # fault and waiting to turn on again, released by any cause but the driver and not on again since (selfdrived warns when the steering
    # then stops at a cruise end), the driver turned it off in this step.
    # KOVA kova_steerfix_1223: SOFT 오류 걸음(최근 1초) · 정상 이어진 걸음 · 다시 켤 차례 · 운전자 아닌 까닭으로 풀림 · 이번 걸음 운전자 끔
    self.soft_faults = SoftFaultWindow()
    self.soft_pause_faults = SoftFaultWindow()
    self.normal_steps = 0
    self.rearm_pending = False
    self.fault_released = False
    self.driver_ended = False
    # KOVA kova_steerfix_1223c (janpoo 12/23 10:30:22 '12. C'): turned on again by itself in this step (FAULT_REARM_NS) and by nothing else -
    # selfdrived ends our 'TAKE CONTROL' alerts still on the screen. KOVA kova_steerfix_1223c: 이번 걸음 저절로만 다시 켬
    self.rearmed = False
    # KOVA kova_minspeed_1227: '항시 조향 최저 속도' (km/h, 0 = as before; read from params once a second, None = not read: tests set it),
    # below it now (vEgo, the 3 km/h up-down band) and the pause of the last step was that speed. KOVA: 최저 속도·밑인지·지난 걸음 속도 쉼
    self.params = params
    self.min_speed_kph = 0
    self.min_speed_read_ns: int | None = None
    self.min_speed_low = False
    self.min_speed_paused = False
    # KOVA kova_minspeed2_1227 (janpoo 12/27 16:20:38 '2. B'): cruise ended below the setting - steering carried on until the car stops (or
    # setting + 3 km/h); off at every start. KOVA kova_minspeed2_1227: 크루즈가 설정 밑에서 꺼짐 — 설 때까지 이어 감(시동마다 꺼짐)
    self.min_speed_carry = False

  @property
  def engaged(self) -> bool:
    return self.state is not LateralState.DISABLED

  def _safety_rejected(self, sm, CS, steering_alone: bool) -> bool:
    if not sm.updated['pandaStates']:
      return False
    if CS.copyTxRejected < self.copy_rejected_prev:
      self.tx_blocked_prev = None  # a new card process counts from 0 again: start over
      self.tx_blocked_over = 0
    self.copy_rejected_prev = CS.copyTxRejected
    # copyTxRejected also counts the late turn signal frames (SPAS1/SPAS2, steering.auto_blinker) panda drops by design
    blocked = sum(ps.safetyTxBlocked for ps in sm['pandaStates']) - CS.copyTxRejected
    over = (self.tx_blocked_prev is not None and steering_alone and self.output_prev and
            blocked - self.tx_blocked_prev >= TX_BLOCKED_LIMIT)
    self.tx_blocked_over = self.tx_blocked_over + 1 if over else 0
    rejected = self.tx_blocked_over >= TX_BLOCKED_INTERVALS
    self.tx_blocked_prev = blocked
    self.output_prev = steering_alone
    return rejected

  def _can_main_step(self, CS) -> tuple[bool, bool]:
    """KOVA kova_canmain_1209: (the MAIN asks for always-on lateral now, the MAIN turned off) in this step on a CAN car whose
    cruise MAIN is the steering switch. A driver MAIN press within MAIN_PRESS_WINDOW_NS before the MAIN turns on asks at once and
    until it is engaged; a MAIN that turns on without it (our MAIN press) asks at the first accelerator press or release after
    the first 20 s in Drive (DriveStartWait, the CAN FD automatic cruise first start). A MAIN already on at the first step asks
    nothing (SET, the LFA button or the MAIN turned off and on then). KOVA: 운전자 MAIN 은 곧바로, 콤마 MAIN 은 D 20초 뒤 첫 가속 페달."""
    self.now_ns += STEP_NS
    main_on = bool(CS.cruiseState.available)
    if any(be.type == ButtonType.mainCruise and be.pressed for be in CS.buttonEvents):
      self.driver_main_ns = self.now_ns
    # KOVA kova_rebootsteer_1222: the restart while driving (pedal_resume.ALREADY_DRIVING_MS). KOVA: 달리는 중 다시 켜짐
    drive_wait = self.drive_wait.update(in_drive=CS.gearShifter == GearShifter.drive, now_ns=self.now_ns,
                                        v_ego=CS.vEgo, can_valid=CS.canValid)
    gas = bool(CS.gasPressed)
    gas_moment = gas != self.gas_prev
    self.gas_prev = gas
    main_prev, self.main_prev = self.main_prev, main_on
    if main_prev is None:
      # KOVA kova_canmain2_1210: openpilot longitudinal CAN: a MAIN on at the first step is ours (started on by the settings) and
      # asks like our MAIN (decision 1 B). KOVA kova_canmain2_1210: openpilot 종방향 CAN 첫 걸음에 켜진 MAIN = 콤마 MAIN(①B).
      if self.can_main_oplong and main_on:
        self.main_pending = "comma"
      return False, False
    if not main_on:
      self.main_pending = None
      return False, main_prev
    if not main_prev:
      driver = self.driver_main_ns is not None and self.now_ns - self.driver_main_ns <= MAIN_PRESS_WINDOW_NS
      self.main_pending = "driver" if driver else "comma"
    if self.main_pending == "driver":
      return True, False
    return self.main_pending == "comma" and not drive_wait and gas_moment, False

  def _read_min_speed(self, now_ns: int) -> None:
    """KOVA kova_minspeed_1227: steering.always_on_min_speed from the Params once every MIN_SPEED_POLL_NS (0 when it cannot be read)."""
    if self.params is None or (self.min_speed_read_ns is not None and 0 <= now_ns - self.min_speed_read_ns < MIN_SPEED_POLL_NS):
      return
    self.min_speed_read_ns = now_ns
    try:
      from openpilot.kovapilot.config.kova_params_cache import cached_values
      self.min_speed_kph = read_always_on_min_speed(cached_values(self.params))
    except Exception:
      self.min_speed_kph = 0  # unreadable: as before (no pause)

  def _min_speed_pause(self, CS, enabled: bool, was_enabled: bool = False) -> bool:
    """KOVA kova_minspeed_1227 (janpoo 12/27 14:47:03 '1. A'): always-on lateral alone (engaged, cruise not) below the setting pauses;
    paused, it waits until vEgo reaches the setting + ALWAYS_ON_MIN_SPEED_RESUME_KPH. Cruise engaged, not engaged or the setting 0 start
    the band over. KOVA: 크루즈 꺼진 항시 조향만, 설정 밑이면 쉼, 쉬는 중엔 설정+3 km/h 까지 기다림.
    KOVA kova_minspeed2_1227 (janpoo 12/27 16:20:38 '2. B'): was_enabled - cruise was engaged in the last step; ending below the setting
    carries the steering on (no speed pause) until stopped(CS) or the setting + 3 km/h. KOVA: 설정 밑에서 크루즈가 꺼지면 설 때까지 이어 감."""
    limit = self.min_speed_kph
    if limit <= 0 or enabled or not self.engaged:
      self.min_speed_low = False
      self.min_speed_carry = False  # KOVA kova_minspeed2_1227: cruise engaged again (or nothing to carry) clears it
      return False
    kph = CS.vEgo * 3.6
    # KOVA kova_minspeed2_1227 (janpoo 12/27 16:20:38 '2. B'): the step cruise ended, below the setting - carry on
    if was_enabled and kph < limit:
      self.min_speed_carry = True
    if self.min_speed_carry:
      if stopped(CS) or kph >= limit + ALWAYS_ON_MIN_SPEED_RESUME_KPH:
        self.min_speed_carry = False  # stopped (the standstill pause rule) or fast again: the rule above from now on
      else:
        self.min_speed_low = False
        return False
    self.min_speed_low = kph < (limit + ALWAYS_ON_MIN_SPEED_RESUME_KPH if self.min_speed_low else limit)
    return self.min_speed_low

  def _tesla_step(self, CS, events) -> tuple[bool, bool]:
    """KOVA kova_teslaaolimpl_1210: (the driver turns always-on lateral off, it ends with "TAKE CONTROL") in this step on the Tesla
    HW4.5. Off: hard steering (steerDisengage), the two-pedal gesture, the car's Autosteer setting on (also keeps it from arming).
    End: the door or belt while driving, N or P at TESLA_GEAR_END_SPEED or more. KOVA: (운전자 끔, 'TAKE CONTROL' 끝)"""
    gesture = self.pedal_gesture.update(bool(CS.gasPressed), bool(CS.brakePressed))
    driver_off = gesture or EventName.steerDisengage in events.names or bool(CS.invalidLkasSetting)
    end = any(name in TESLA_DRIVING_END_EVENTS for name in events.names) or \
      (CS.gearShifter in TESLA_GEAR_END_GEARS and CS.vEgo >= TESLA_GEAR_END_SPEED)
    return driver_off, end

  def _departure_request(self, cs, sm, events, *, initialized, auto_cruise_off, now_ns, enabled, manual, fault):
    if self.departure is None:
      return False
    driving = cs.canValid and cs.gearShifter == GearShifter.drive
    # KOVA kova_rebootsteer_1222: the restart while driving (pedal_resume.ALREADY_DRIVING_MS). KOVA: 달리는 중 다시 켜짐
    drive_wait = self.departure_wait.update(in_drive=driving, now_ns=now_ns, v_ego=cs.vEgo, can_valid=cs.canValid)
    reads = StepReads(self.cp, sm, events, now_ns)
    ready = bool(initialized and cs.canValid and reads.services_fresh() and
                 fresh_message(sm, now_ns, "deviceState") and sm["deviceState"].started and
                 panda_safety_ready(self.cp, sm["pandaStates"]) and
                 not (cs.steerFaultTemporary or cs.steerFaultPermanent))
    # Braking before the first start simply blocks entry. Once engaged, existing steering rules still apply.
    entry_ok = (auto_cruise_off and not self.engaged and not enabled and not cs.standstill and cs.vEgo > 0.1 and
                not (cs.brakePressed or cs.regenBraking or cs.brakeHoldActive or cs.parkingBrake or cs.buttonEvents) and
                reads.entry_unblocked())
    parked = stopped_in_park(cs)
    return self.departure.request(AutoEngageInputs(
      now_ns=now_ns, parked=parked, stopped_off_drive=parked,
      driving=driving, ready=ready and auto_cruise_off, entry_ok=entry_ok,
      authority=ready, gas_pressed=cs.gasPressed, manual_engage=manual,
      hard_stop=driving and fault, enabled=self.engaged or enabled, drive_wait=drive_wait,
      steering_ok=not steering_blocks(cs.steeringAngleDeg),
      accelerator_start_ok=accelerator_start_allowed(v_ego=cs.vEgo, v_ego_cluster=cs.vEgoCluster,
                                                     lead_distance=reads.lead_distance(),
                                                     blinker=cs.leftBlinker or cs.rightBlinker),
    ))

  def update(self, CS, sm, events, enabled: bool, initialized=False, auto_cruise_off=False, now_ns=0) -> None:
    """Call once per selfdrived step after the state machine; adds the alert events."""
    self.refused_press = False  # KOVA kova_kovaweb_1216_fix3b
    self.driver_ended = False  # KOVA kova_steerfix_1223
    self.rearmed = False  # KOVA kova_steerfix_1223c
    speed_paused_prev, self.min_speed_paused = self.min_speed_paused, False  # KOVA kova_minspeed_1227
    if not self.available:
      return
    self._read_min_speed(now_ns)  # KOVA kova_minspeed_1227

    lfa_pressed = self.lfa_button and any(be.type == ButtonType.lkas and be.pressed for be in CS.buttonEvents)
    cruise_engaged = enabled and not self.enabled_prev
    was_enabled = self.enabled_prev  # KOVA kova_teslaautocruiseimpl_1211: openpilot engaged in the last step
    self.enabled_prev = enabled
    if enabled:
      self.departure_engaged = False  # the established cruise path now owns the steering permission
    cancel = any(be.type in (ButtonType.cancel, ButtonType.mainCruise) and be.pressed for be in CS.buttonEvents)
    departure_stop = self.departure_engaged and (
      cancel or not auto_cruise_off or not CS.canValid or CS.gearShifter != GearShifter.drive)
    # KOVA kova_canmain_1209: the CAN MAIN switch, every step (also while paused). KOVA: CAN MAIN 스위치
    main_request, main_off = self._can_main_step(CS) if self.can_main else (False, False)
    # KOVA kova_teslaaolimpl_1210: the Tesla HW4.5 ends, every step (the gesture follows the pedals). KOVA: 테슬라 끝, 걸음마다
    tesla_off, tesla_end = self._tesla_step(CS, events) if self.tesla else (False, False)
    # KOVA kova_teslaautocruiseimpl_1211 (janpoo 12/11 22:02:10 '크루즈와 조향이 모두 켜져있는 상태에서 핸들 버튼을 눌렀다면 크루즈와
    # 조향이 같이 해제'): the driver ended TACC with the right wheel (carState.kovaWheelCancel, Tesla HW4.5) - the steering ends with it,
    # as a Tesla driver off. The brake or anything else ending TACC keeps it as before. KOVA: 휠로 TACC 끔 = 조향도 같이 끔(브레이크 등은 유지)
    wheel_off = self.tesla and bool(CS.kovaWheelCancel)
    tesla_off = tesla_off or wheel_off

    dm = sm['driverMonitoringState']
    dm_terminal = not monitoring_is_disabled(sm) and (dm.lockout or dm.alertLevel == AlertLevel.three)
    park_or_reverse = CS.gearShifter in (GearShifter.park, GearShifter.reverse)
    rejected = self._safety_rejected(sm, CS, self.active and not enabled)
    # KOVA kova_steerfix_1223 (janpoo 12/23 07:47:24 '1. A'): a SOFT_DISABLE fault counts only past SOFT_FAULT_HOLD_NS (counted every
    # step, also while paused); IMMEDIATE_DISABLE at once as before. KOVA kova_steerfix_1223: SOFT 는 0.5초를 넘을 때만, IMMEDIATE 는 곧바로
    # KOVA kova_steerfix_1223b: SOFT_AT_ONCE_EVENTS (the big model failure) count as IMMEDIATE_DISABLE - at once, no turning on again.
    # KOVA kova_steerfix_1223b: 큰 모델 실패 등은 IMMEDIATE 처럼(곧바로·다시 안 켬)
    # KOVA kova_steerfix_1223c (janpoo 12/23 10:30:22 '13. B'): the fault steps of the last SOFT_FAULT_WINDOW_NS at a step with the fault
    # (the pause judgement too). KOVA kova_steerfix_1223c: 그 걸음에 오류가 있고 최근 1초 안 오류 걸음이 0.5초 넘으면(쉼 판단도)
    soft_at_once = any(name in SOFT_AT_ONCE_EVENTS for name in events.names)
    immediate = has_event_type(events, ET.IMMEDIATE_DISABLE, DRIVER_CONDITION_EVENTS) or soft_at_once
    soft = has_event_type(events, ET.SOFT_DISABLE, DRIVER_CONDITION_EVENTS | SOFT_AT_ONCE_EVENTS)
    soft_fault = self.soft_faults.update(soft)
    soft_pause_fault = self.soft_pause_faults.update(has_event_type(events, ET.SOFT_DISABLE, PAUSE_EVENTS | SOFT_AT_ONCE_EVENTS))
    system_fault = immediate or soft_fault
    # one pause for the gear change out of Drive (janpoo 11/28) and the driver's belt or door while stopped (janpoo 11/30),
    # with nothing else wrong at that moment
    other_fault = (dm_terminal or rejected or has_event_type(events, ET.IMMEDIATE_DISABLE, PAUSE_EVENTS) or soft_at_once or
                   soft_pause_fault)
    # KOVA kova_steerfix_1223 (janpoo 12/23 07:47:24 '3.B'): the normal steps for turning on again after a SOFT fault release, and what
    # ends that wait (a big fault, the driver's LFA, MAIN or CANCEL, the Tesla driver off or end, P or R)
    # KOVA kova_steerfix_1223: 다시 켜기 — 정상 걸음 셈, 큰 오류·운전자 LFA·MAIN·CANCEL·테슬라 끔·P·R 이면 기다림 끝
    normal = not (soft or immediate or rejected or dm_terminal or has_event_type(events, ET.NO_ENTRY))
    self.normal_steps = self.normal_steps + 1 if normal else 0
    if (immediate or rejected or dm_terminal or park_or_reverse or lfa_pressed or cancel or main_off or tesla_off or tesla_end or
        self.driver_off):
      self.rearm_pending = False
    driver_condition = any(name in DRIVER_CONDITION_EVENTS for name in events.names)
    # KOVA kova_sorrev_1219: a short unknown gear (the lever between two positions) is the gear change too, counted in runtime steps
    # like the CAN MAIN clock (one per carState); a known gear starts it over. KOVA kova_sorrev_1219: 짧은 기어 모름도 기어 바꾸는 중(걸음으로 셈)
    self.gear_unknown_steps = self.gear_unknown_steps + 1 if CS.gearShifter == GearShifter.unknown else 0
    gear_change = CS.gearShifter in GEAR_CHANGE_GEARS or 0 < self.gear_unknown_steps * STEP_NS <= GEAR_UNKNOWN_PAUSE_NS
    # KOVA kova_minspeed_1227 (janpoo 12/27 14:47:03 '1. A'): below '항시 조향 최저 속도' with cruise not engaged is a pause too (as the gear)
    # KOVA kova_minspeed_1227: 크루즈 꺼진 항시 조향이 최저 속도 밑이면 기어처럼 쉼
    speed_low = self._min_speed_pause(CS, enabled, was_enabled)  # KOVA kova_minspeed2_1227: was_enabled (the cruise end)
    pause_only = not other_fault and (gear_change or (driver_condition and stopped(CS)) or speed_low)
    # paused: steering waits, resumes by itself
    # KOVA kova_canmain_1209: the CAN MAIN off ends a pause too. KOVA: 쉬는 중에도 MAIN 꺼짐 = 끔
    # KOVA kova_teslaaolimpl_1210: a Tesla end is not a pause. KOVA: 테슬라 끝은 쉼이 아님
    if self.engaged and pause_only and not (lfa_pressed or main_off or tesla_off or tesla_end or departure_stop):
      self.paused = True
      self.active = False
      self.owner_prev = self.engaged and not enabled
      self.min_speed_paused = speed_low  # KOVA kova_minspeed_1227
      return
    self.paused = False

    # steering now: always-on lateral, or engaged cruise unless the driver turned the steering off
    steering = self.engaged or (enabled and not self.driver_off)
    toggle_off = lfa_pressed and steering
    # KOVA kova_kovaweb_1216_fix3b (janpoo 12/16 D9 A): a boot whose reserved settings were not applied refuses the cruise engagement too
    # (it is an entry block, so openpilot cannot engage either); the LFA button and the MAIN are refused by its entry block below, and an
    # LFA press then shows that block like SET (refused_press). KOVA kova_kovaweb_1216_fix3b: 설정 반영 실패 부팅 = 크루즈 연동도 거절 ·
    # LFA·MAIN 은 진입 막힘으로 거절, LFA 누름은 SET 처럼 거절 알림
    settings_refused = SETTINGS_NOT_APPLIED in events.names
    # KOVA kova_lfabtn_1208: the cruise engagement arms it only with cruise_arms (the LFA button always)
    request = (cruise_engaged and self.cruise_arms and not settings_refused) or \
      (lfa_pressed and not steering and not has_event_type(events, ET.NO_ENTRY))
    # KOVA kova_canmain_1209: the CAN MAIN on asks like the LFA button; the MAIN off turns it off like the LFA button (not driver_off)
    # KOVA kova_canmain_1209: CAN MAIN 켜짐 = LFA 처럼 켬 요청, MAIN 꺼짐 = LFA 처럼 끔(driver_off 아님)
    request = request or (main_request and not steering and not has_event_type(events, ET.NO_ENTRY))
    departure_request = self._departure_request(
      CS, sm, events, initialized=initialized, auto_cruise_off=auto_cruise_off, now_ns=now_ns, enabled=enabled,
      manual=lfa_pressed or cancel, fault=toggle_off or cancel or dm_terminal or rejected or
      (system_fault and self.departure is not None and self.departure.ready_since is not None),
    )
    request = request or departure_request
    # KOVA kova_steerfix_1223 (janpoo 12/23 07:47:24 '3.B'): on again by itself after a SOFT fault release and FAULT_REARM_NS of normal
    # KOVA kova_steerfix_1223: SOFT 오류로 풀린 뒤 1초 넘게 정상이면 다시 켬
    rearm = (self.rearm_pending and not self.engaged and not settings_refused and
             self.normal_steps * STEP_NS > FAULT_REARM_NS)
    other_request = request
    request = request or rearm
    self.refused_press = settings_refused and lfa_pressed and not steering

    was_engaged = self.engaged
    self.state = next_lateral_state(self.state, LateralInputs(
      mode_enabled=not (toggle_off or main_off or tesla_off or tesla_end or departure_stop),  # KOVA kova_canmain_1209: the CAN MAIN off; kova_teslaaolimpl_1210
      engage_requested=request,
      lateral_permitted=not (park_or_reverse or dm_terminal),
      safety_disable=system_fault or rejected,
      # the driver's steering is not a pause (kova_handover_1201): the carcontroller hands the wheel over instead
      driver_steering=False,
    ))
    self.active = self.state is LateralState.ACTIVE and not CS.regenBraking
    self.departure_engaged = self.engaged and (self.departure_engaged or departure_request)
    if toggle_off:
      self.driver_off = True
    elif self.engaged or (cruise_engaged and not self.cruise_arms):
      # on again: the LFA button or a new cruise engagement (KOVA kova_lfabtn_1208: with the LFA-only car too, which cruise does
      # not arm; KOVA kova_lfabtn_1208: LFA 로만 켜는 차도 새 크루즈 켜짐이면 LFA 로 끈 조향을 다시 켬)
      self.driver_off = False
    if self.engaged or lfa_pressed:
      self.main_pending = None  # KOVA kova_canmain_1209: the MAIN asks once per MAIN on. KOVA: MAIN 켜짐마다 한 번
    # KOVA kova_steerfix_1223: released by a held SOFT fault alone (waits to turn on again, FAULT_REARM_NS 0 = never), by anything but the
    # driver (selfdrived warns when the steering then really stops, e.g. at a later cruise end); on again or a new cruise engagement ends
    # both. KOVA kova_steerfix_1223: SOFT 로만 풀림(다시 켤 차례, 0 = 안 켬) · 운전자 아닌 풀림(실제로 멈출 때 selfdrived 가 경고)
    driver_end = toggle_off or main_off or tesla_off
    self.driver_ended = driver_end
    # KOVA kova_steerfix_1223c (12 C): on again by itself alone in this step (not with the LFA, the MAIN, a cruise engagement or the
    # departure in the same step). KOVA kova_steerfix_1223c: 이번 걸음 저절로만 다시 켬(다른 길과 같이면 아님)
    self.rearmed = rearm and not other_request and self.engaged
    if self.engaged or cruise_engaged or driver_end:
      self.rearm_pending = False
      self.fault_released = False
    if was_engaged and not self.engaged and not driver_end:
      self.fault_released = True
      self.rearm_pending = FAULT_REARM_NS > 0 and soft_fault and not (
        immediate or rejected or dm_terminal or park_or_reverse or tesla_end or departure_stop)

    # alerts only matter while openpilot is not engaged, otherwise its own alerts apply
    # KOVA kova_steerfix_1223b: released while cruise is engaged it stays silent as before (cruise keeps steering and the stock alert of
    # the fault shows; the steering stops only later, and that moment warns in selfdrived, bridges/steer_stop_warning.py).
    # KOVA kova_steerfix_1223b: 크루즈 켜진 채 풀리면 지금처럼 조용(조향은 크루즈가 이어 감) — 실제로 멈출 때 selfdrived 가 경고
    owner = self.engaged and not enabled
    if owner and not self.owner_prev:
      events.add(EventName.alwaysLateralEngaged)
      # KOVA kova_steerfix_1223b (janpoo 12/23 10:00:03 '9. B'): turned on again by itself with cruise off and comma steering again at once - one
      # short engage sound (kovaSteeringResumed, no text); none while it does not steer yet (a gear pause, standing or below the steering
      # speed of controlsd), and the start after that stays quiet as always. KOVA kova_steerfix_1223b: 크루즈 꺼진 채 저절로 다시 켜 곧바로
      # 조향하면 짧은 켜짐 소리 하나(글 0) — 기어 쉼·정차·조향 속도 밑이면 0, 그 뒤 출발도 조용
      if (rearm and self.active and not gear_change and not stopped(CS) and
          abs(CS.vEgo) > max(self.cp.minSteerSpeed, 0.3)):
        events.add(EventName.kovaSteeringResumed)
    elif was_engaged and not self.engaged and not enabled and not (wheel_off and was_enabled):
      # KOVA kova_canmain_1209: the CAN MAIN off is the driver turning it off (decision 2 A: the small 'Always-on Steering Off')
      # KOVA kova_teslaaolimpl_1210: the Tesla driver off (hard steering, the pedal gesture, the Autosteer setting) too
      # KOVA kova_teslaautocruiseimpl_1211: the wheel cancel of an engaged openpilot has the normal disengage of the TACC end (pcmDisable) and no alert of
      # its own; of the steering alone it is the driver off. KOVA: 켜진 콤마의 휠로 끔 = TACC 끝의 보통 해제만(새 글 0)
      events.add(EventName.alwaysLateralDisengaged if (toggle_off or main_off or tesla_off) else EventName.alwaysLateralUnavailable)
    elif enabled and toggle_off:
      events.add(EventName.alwaysLateralDisengaged)  # cruise keeps driving without steering
    elif enabled and (lfa_pressed or rearm) and self.engaged and not was_engaged:
      # steering on again with cruise engaged (KOVA kova_steerfix_1223: also by itself after a SOFT fault release, the same event)
      events.add(EventName.alwaysLateralEngaged)
    # KOVA kova_minspeed_1227 (janpoo 12/27 14:47:03 '1. A'): out of the '항시 조향 최저 속도' pause (the last step paused for the speed) with
    # cruise off and comma steering again at once - the short engage sound, by the rule of kovaSteeringResumed above (not standing, above
    # the steering speed); a gear pause ending stays quiet as before. KOVA kova_minspeed_1227: 속도 쉼에서 다시 잡으면 짧은 켜짐 소리(규칙 그대로)
    if (speed_paused_prev and owner and self.owner_prev and self.active and not gear_change and not stopped(CS) and
        abs(CS.vEgo) > max(self.cp.minSteerSpeed, 0.3) and EventName.kovaSteeringResumed not in events.names):
      events.add(EventName.kovaSteeringResumed)
    self.owner_prev = owner
