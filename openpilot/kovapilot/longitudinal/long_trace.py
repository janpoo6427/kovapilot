"""KOVA kova_longsm1_1231 (janpoo 2026-12-31 23:05:20 message 1588196366163902517 '모든 판단을 검토하고 최종 결정만 물어봐' -> the parent's
decision 1588196963432529921, plan 'decided' 6: stage 1 of one standstill / launch / follow state - the measurement, always on, no switch):
what decided each plan frame, for the log only. Three kovaLongitudinalPlan fields (cereal/custom.capnp):
- kovaLongWin (WIN_NAMES): what set the final target of the frame - the stock three (lead MPC, cruise, model), the ways ours change the
  model candidate, our own candidates, and the launch state after the minimum.
- kovaLongStop (STOP_BITS, a bit each): the layers that turned the plan's stop on (the candidates' own stops, the launch state holding
  it) or off (following the lead off, the stand creep).
- kovaLongWait (WAIT_BITS, a bit each): the doors still closed while the car stands (or the creep hold holds it) with the launch state
  running - the stops that come in, following's evidences (1.5 m, 3 m same number, 30 m rolling), the front green, the model path 10 s
  ahead, the confirm and the holds.
It only reads what the planner, the launch state and the stand creep already have (the planner addon notes each candidate's name as it
puts it in the list, longitudinal_planner.py; the launch runtime keeps this frame's lead-go inputs): nothing that computes the plan
reads it, and it has no state or timer of its own (the plan of the replay is the same byte for byte - kova_longsm1_1231 RESULT 3).
KOVA: 계획 한 장마다 '누가 정했나' — 최종 목표를 정한 것의 이름 · 서라를 켠(지운) 겹 · 서 있을 때 출발을 기다리게 한 문(비트 하나씩) —
기록만(계획 셈이 안 읽음, 새 상태·타이머 0). 이름·비트 목록은 이 파일 한 곳.
"""
from openpilot.kovapilot.longitudinal.launch_profile import LEAD_GO_MODEL_NS, LaunchPhase

# What set the final target. 'none' before the first update; 'other' a candidate put in the list without a name (give a new one its own).
# KOVA: 최종 목표를 정한 것 — 순정 셋 · 우리가 바꾼 모델 후보 · 우리 후보 · 최솟값 뒤 출발 상태 ('other' = 이름 없이 들어온 후보)
WIN_NAMES = (
  'none',          # no update yet. KOVA: 아직 계획 없음
  'mpc',           # the lead MPC (stock). KOVA: 앞차 MPC
  'cruise',        # the cruise candidate (stock, our personality limits). KOVA: 크루즈 후보
  'model',         # the model (stock e2e + curve offset). KOVA: 모델 후보
  'model_boost',   # comma 1.0 AccelBoost raised the model candidate (stock). KOVA: 순정 AccelBoost 가 올린 모델 후보
  'model_lc',      # our lane change raise. KOVA: 차로 변경 올림
  'model_free',    # our free road raise. KOVA: 빈 길 올림
  'model_follow',  # our follow boost. KOVA: 추종 가속
  'cap_camera',    # our speed caps: speed camera. KOVA: 속도 상한 — 카메라
  'cap_curve',     # curve. KOVA: 커브
  'cap_road',      # road limit. KOVA: 도로 제한
  'cap_bump',      # speed bump. KOVA: 방지턱
  'cap_nav',       # navigation turn. KOVA: 내비 회전
  'cap_lc',        # lane change. KOVA: 차로 변경
  'cap_release',   # a speed cap being released. KOVA: 풀리는 상한
  'approach',      # our early approach to a slower lead. KOVA: 먼 앞차 일찍 줄임
  'e1',            # our stopped SCC lead brake (E1). KOVA: E1 정지 SCC 앞차 제동
  'e1_release',    # its release. KOVA: E1 풀림
  'creep',         # our stand creep cap (in the model's place, or the lead MPC raised to it). KOVA: 서 있는 앞차 뒤 다가감 상한
  'glide',         # our glide A (the lead MPC, model or approach raised to the glide cap). KOVA: 글라이드 A
  'glide_short',   # our short glide. KOVA: 짧은 글라이드
  'creep_end',     # our creep end ramp. KOVA: 다가감 끝 램프
  'jam',           # the VW MEB jam lift. KOVA: MEB 정체 올림
  'launch',        # the launch state lowered the target (start hold, ramp, go cap). KOVA: 출발 상태기가 낮춤
  'lead_go',       # following the lead off, the model candidate coming back (blend). KOVA: 따라 출발 뒤 모델 후보 섞기
  'carry',         # the Tesla release carry. KOVA: 테슬라 뗄 때 이어주기
  'other',         # a candidate without a name. KOVA: 이름 없는 후보
)
# The planner's speed cap sources -> their names. KOVA: 상한 출처 → 이름
CAP_NAMES = {'camera': 'cap_camera', 'curve': 'cap_curve', 'road_limit': 'cap_road', 'bump': 'cap_bump', 'nav_turn': 'cap_nav',
             'lane_change': 'cap_lc'}

# The layers that turned the plan's stop on or off in this frame, a bit each (bit i = 1 << i). KOVA: 서라를 켠·지운 겹(비트 하나씩)
STOP_BITS = (
  'mpc',           # the lead MPC candidate stops. KOVA: 앞차 MPC 서라
  'cruise',        # the cruise candidate stops. KOVA: 크루즈 서라
  'model',         # the model candidate (its place) stops. KOVA: 모델 후보(자리) 서라
  'creep_end',     # the creep end ramp stops. KOVA: 다가감 끝 램프 서라
  'other',         # another candidate stops. KOVA: 다른 후보 서라
  'launch_hold',   # the launch state keeps the stop on while no candidate stops. KOVA: 후보 서라 0 인데 출발 상태기가 붙잡음
  'launch_clear',  # the launch state lets it go while a candidate stops (following the lead off). KOVA: 후보 서라인데 따라 출발이 지움
  'creep_clear',   # the stand creep or glide turned a candidate's stop off. KOVA: 다가감·글라이드가 후보 서라를 지움
)

# The doors still closed while the car stands (or the creep hold holds it) with the launch state running, a bit each.
# KOVA: 서 있을 때(또는 세우는 중 붙잡기) 출발을 기다리게 한 문(비트 하나씩) — 출발 상태기가 도는 장만
WAIT_BITS = (
  'model_stop',    # the model candidate says stop. KOVA: 모델 서라
  'other_stop',    # another candidate says stop (lead MPC, cruise, creep end ramp, ...). KOVA: 다른 후보 서라
  'ev15',          # following's former evidence (1.5 m at 1.0 m/s for 0.25 s, 20 m, 1.0 m aside) not confirmed. KOVA: 1.5 m 증거 아직
  'ev3',           # following's same number evidence (3 m at 0.5 m/s, 30 m, 1.8 m aside) not confirmed. KOVA: 3 m 같은 번호 증거 아직
  'ev30',          # the rolling lead seen out to 30 m (Ioniq 9) not confirmed. KOVA: 정체 30 m 구르는 앞차 증거 아직(아이오닉 9)
  'green',         # the front green light start (its cars) not on in this frame. KOVA: 맨 앞 초록 아직(대상 차)
  'path',          # the model path 10 s ahead not over 3 m/s for 0.2 s. KOVA: 모델 10초 길 아직
  'went',          # following already went once in this stop. KOVA: 이 정차 따라 출발 이미 씀
  'path_low',      # following, the model path 10 s ahead at or under 3 m/s (1 s of it ends following). KOVA: 따라 출발 중 모델 길 3 m/s 밑
  'model_new',     # the other model took over under 2 s ago (its path unusable for following). KOVA: 큰 모델 바뀐 뒤 2초
  'confirm',       # standing, the stop off but its confirm (0.5 s; following 0) still counting. KOVA: 서 있을 때 서라 꺼짐 확인 중
  'creep_hold',    # the creep hold holding the stop (stopping under 2 km/h, 0.5 s confirm). KOVA: 세우는 중 붙잡기
  'start_hold',    # the launch start hold / lead hold. KOVA: 출발 붙잡기(칸 start hold·lead hold)
  'lead_armed',    # a stopped lead armed keeps the stop (a reaction with a lead hold). KOVA: 선 앞차 무장(lead hold 칸만)
  'green_late',    # the front green start off as its detector is behind. KOVA: 초록 감지 늦음
  'creep',         # the stand creep moving us closer, or its end ramp. KOVA: 서 있는 앞차 뒤 다가감 중
  'ramp_line',     # the launch ramp keeps the stop (its output under the stop line) once every hold above let it go. KOVA: 출발 오름 서라 선
  # KOVA kova_longsm2_1231: following the lead off in one place (launch_profile._lead_go_one; every LaunchRuntime car but VW MEB since
  # kova_longdef2_0101) - its new door. KOVA: 한 곳의 새 문(MEB 빼고 늘)
  'ev15_wide',     # the wide cell's 1.5 m evidence (30 m, 1.8 m aside) not confirmed (never on VW MEB). KOVA: 넓은 칸 1.5 m 증거 아직(MEB 0)
)


def name_bits(names: tuple, on) -> int:
  """The bits (1 << index in names) of the names in `on`. KOVA: 이름들 → 비트"""
  return sum(1 << names.index(n) for n in set(on))


def bit_names(names: tuple, value: int) -> tuple:
  """The names of the bits set in value (for reading a log). KOVA: 비트 → 이름들(기록 읽을 때)"""
  return tuple(n for i, n in enumerate(names) if value >> i & 1)


def cap_name(source, followed: bool) -> str:
  """The name of the speed cap candidate: its source while followed, else being released. KOVA: 상한 후보 이름"""
  return CAP_NAMES.get(source, 'other') if followed else 'cap_release'


def model_name(a_model: float, a_in: float, a_lane_change_raise, a_raised: float, a_follow: float) -> str:
  """The name of the model candidate's place after AccelBoost, the lane change raise (a_in: the value the planner put in the list), the
  free road raise (a_raised) and the follow boost (a_follow); a_model: the model before AccelBoost. KOVA: 모델 후보 자리 이름"""
  if a_follow != a_raised:
    return 'model_follow'
  if a_raised != a_in:
    return 'model_free'
  if a_in != a_model:
    return 'model_lc' if a_lane_change_raise is not None and a_in == a_lane_change_raise else 'model_boost'
  return 'model'


def first_low(candidates) -> int:
  """The index of the candidate min(candidates, key=accel) takes (the first lowest). KOVA: 최솟값이 고르는 자리(앞의 것)"""
  return min(range(len(candidates)), key=lambda i: candidates[i][0])


def raised_names(names: list, before, candidates, name: str, always=()) -> bool:
  """After the stand creep or glide changed places: the name of each place (index, its candidate before) whose value it changed (the
  places in `always` whatever the value), and whether it turned a stop off. KOVA: 다가감·글라이드가 바꾼 자리 이름 · 서라를 지웠나"""
  cleared = False
  for i, c in before:
    if i < len(names) and (i in always or candidates[i][0] != c[0]):
      names[i] = name
    cleared = cleared or (bool(c[2]) and not candidates[i][2])
  return cleared


def new_model(runtime, now_ns: int) -> bool:
  """The launch runtime's 'the other model took over under 2 s ago' for following, as it reads it before constrain (go cap cars).
  KOVA: 출발 묶음 차에서 큰 모델이 바뀐 뒤 2초(constrain 앞 값)"""
  try:
    return bool(getattr(runtime, 'go_cap', False) and not runtime.lead_go_only and runtime._new_model(now_ns))
  except AttributeError:
    return False


def win_name(names, candidates, t_min: float, launch=None, out_launch=None, out_pre_carry=None, out_final=None) -> str:
  """What set the final target. names: one per candidate (else 'other'); t_min: the planner's minimum; launch: (others, crept,
  lead_go_model_used) when the launch state ran - others as the planner gave them apart (candidates[:2] + candidates[3:], + the model's
  place while creeping), out_launch: its output, out_pre_carry: after the MEB hand over, out_final: after the Tesla carry.
  KOVA: 최종 목표를 정한 것 — 최솟값 자리 → 따라 출발이면 나머지 후보의 최솟값 → 출발 상태기가 바꿨으면 'launch'"""
  if len(names) != len(candidates):
    return 'other'
  win = names[first_low(candidates)]
  if launch is not None:
    others, crept, used = launch
    other_names = list(names[:2]) + list(names[3:]) + ([names[2]] if crept else [])
    if len(other_names) != len(others):
      return 'other'
    t_in = t_min
    if used is False:
      j = first_low(others)
      win, t_in = other_names[j], others[j][0]
    elif used is True:
      win, t_in = 'lead_go', None
    if t_in is not None and out_launch != t_in:
      win = 'launch'
    if out_pre_carry is not None and out_pre_carry != out_launch:
      win = 'jam'
  if out_final is not None and out_pre_carry is not None and out_final != out_pre_carry:
    win = 'carry'
  return win if win in WIN_NAMES else 'other'


def stop_bits(names, candidates, stop_min: bool, stop_out: bool, cleared: bool) -> int:
  """The stop layers of the frame: the candidates' own (by place: lead MPC, cruise, model; by name after them), the launch state holding
  the stop or letting it go, the creep turning one off. KOVA: 서라 겹 — 후보 자리마다 · 출발 상태기 붙잡음·지움 · 다가감이 지움"""
  on = []
  for i, c in enumerate(candidates):
    if not c[2]:
      continue
    if i < 3:
      on.append(('mpc', 'cruise', 'model')[i])
    else:
      on.append('creep_end' if i < len(names) and names[i] == 'creep_end' else 'other')
  if stop_out and not stop_min:
    on.append('launch_hold')
  if stop_min and not stop_out:
    on.append('launch_clear')
  if cleared:
    on.append('creep_clear')
  return name_bits(STOP_BITS, on)


def wait_bits(runtime, lead_go, *, standing: bool, now_ns: int, new_model_before: bool, creep_on: bool, stop_in: bool = False,
              stop_out: bool = False) -> int:
  """The doors still closed in this frame, read after the launch runtime's constrain (runtime: LaunchRuntime, lead_go: the planner's
  LeadGoInputs of this frame, stop_in: the stop that came into the launch state - the other candidates' while following the lead off,
  else the planner's -, stop_out: the plan's stop after it); 0 unless standing or the creep hold holds the stop.
  KOVA: constrain 뒤 출발 상태기 값을 읽어 닫힌 문(들어온 서라·나간 서라로 오름 서라 선)"""
  p = getattr(runtime, 'profile', None)
  if p is None:
    return 0
  holding = bool(getattr(p, 'creep_holding', False))
  if not (standing or holding):
    return 0
  on = []
  model_stop = lead_go is not None and bool(lead_go.model_should_stop)
  if model_stop:
    on.append('model_stop')
  if lead_go is not None and lead_go.others_should_stop:
    on.append('other_stop')
  following = bool(p.lead_go_following) or p.lead_go_blend_since is not None
  if model_stop:
    if not p.lead_go_follow_departure.confirmed:
      on.append('ev15')
    if not p.lead_go_same_departure.confirmed:
      on.append('ev3')
    rolling = p.lead_go_rolling_departure
    if p.lead_go_rolling_far and not (rolling.confirmed and rolling.baseline_distance is None):
      on.append('ev30')
    if getattr(p, 'ONE_PLACE', False) and not p.lead_go_wide_departure.confirmed:  # KOVA kova_longdef2_0101: 한 곳(MEB 빼고 늘)
      on.append('ev15_wide')
    inputs = getattr(runtime, 'trace_inputs', None)
    if getattr(runtime, 'front_green_path', None) is not None and not (inputs is not None and inputs.front_green):
      on.append('green')
    if not (p.lead_go_path_since is not None and now_ns - p.lead_go_path_since >= LEAD_GO_MODEL_NS):
      on.append('path')
    if p.lead_go_went and not following:
      on.append('went')
    if new_model_before:
      on.append('model_new')
  if following and p.lead_go_path_lost_since is not None:
    on.append('path_low')
  if standing and not holding and p.stand_release_since is not None and not p.stand_released:
    on.append('confirm')
  if holding:
    on.append('creep_hold')
  if standing and p.phase == LaunchPhase.hold:
    on.append('start_hold')
  if standing and p.reaction.lead_hold_ns is not None and p.departure.armed:
    on.append('lead_armed')
  if getattr(runtime, 'front_green_late', False):
    on.append('green_late')
  if creep_on:
    on.append('creep')
  if stop_out and not stop_in and not {'confirm', 'creep_hold', 'start_hold', 'lead_armed'} & set(on):
    on.append('ramp_line')
  return name_bits(WAIT_BITS, on)


def standing_now(car_state) -> bool:
  """The launch runtime's standing (carState.standstill and |vEgo| under 0.1 m/s, launch_runtime.py constrain). KOVA: 출발 상태기의 '서 있음'"""
  return bool(car_state.standstill and abs(car_state.vEgo) < 0.1)
