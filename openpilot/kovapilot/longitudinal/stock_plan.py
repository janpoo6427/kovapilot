"""KOVA kova_teslalongimpl_1210 (janpoo 12/10 22:38:30 'B', 22:56:09): the one place that says a car's openpilot longitudinal runs
only the stock (commaai) planner and control - none of our longitudinal additions: the speed camera, speed bump and road limit
profiles (navcamd, plannerd), the camera, road limit and speed bump caps, the curve and navigation turn slowdown, the launch and lane
change speed (plannerd), and in longitudinal_planner the driving personality cruise limits and MPC weight, the speed caps, the
stopped lead brake (E1), the free road raise and the early approach. On the Tesla first stage the control is checked first
(janpoo 22:38:30 '일단 제어가 되는지 부터 확인한다음에 상세 기능을 연결하자'); the features are attached later. Other brands: as before.
KOVA kova_teslalongimpl_1210: 테슬라 콤마 종방향은 순정 계획기·제어만 — 우리 종방향 덧붙임(과속 카메라·방지턱·제한 속도·커브·회전 감속·
성향 가감속·E1·빈 길 가속·먼 앞차 일찍 줄임)은 아직 안 붙임(판단은 이 한 곳), 다른 브랜드 그대로.
KOVA kova_tesladecelimpl_1211 (janpoo 12/11 09:13:08 '2.A'): the slowing down side runs on Tesla too (decel_targets below); the
acceleration side stays as above. KOVA: 감속 쪽은 테슬라도(decel_targets), 가속 쪽은 위 그대로.
KOVA kova_freeraise_1231 (janpoo 12/31 08:19:38 'A'): a Hyundai / Kia / Genesis runs the free road raise with comma's AccelBoost on as
well (hyundai_free_raise below). KOVA: 현대·기아는 순정 AccelBoost 위에 빈 길 올림도(hyundai_free_raise)."""


def stock_plan_only(CP) -> bool:
  """openpilot longitudinal on this car runs the stock planner and control only (Tesla, by the CarParams brand)."""
  return CP.brand == "tesla"


# KOVA kova_id4official_1222 (geniu 2026-12-22 '감속기능을 제외하고 나머지는 official과 동일하게 수정해줘'): on a VW MEB (ID.4) the longitudinal
# side runs as comma openpilot 1.0 wrote it - the following gap, the MPC weights, the cruise limits, no launch / turn / lane change
# speed profile, no follow boost, early approach, stopped lead brake (E1), speed error feedback (controlsd), cut-in or bumper point
# pick (radard). Only our deceleration targets stay: speed cameras and sections, road limits, speed bumps, curves and navigation
# turns (decel_targets below, with their own settings and their recovery ramps). False: as every other car.
# KOVA: 폭스바겐 MEB 종방향은 공식 1.0 그대로 + 감속 목표(카메라·구간·도로 제한·방지턱·커브·내비 회전)만. 다른 차는 그대로. False = 예전대로.
MEB_OFFICIAL_PLAN = True


def official_plan(CP) -> bool:
  """this car's openpilot longitudinal is comma 1.0's plus our deceleration targets only (VW MEB)."""
  from opendbc.car.volkswagen.values import VolkswagenFlags
  return MEB_OFFICIAL_PLAN and CP.brand == "volkswagen" and bool(CP.flags & VolkswagenFlags.MEB)


# KOVA kova_id4leadgo_1222 (geniu 2026-12-22 'ID.4에 앞차 따라 출발만 다시 켜서'): of the launch state an official_plan car runs only
# following the lead off (launch_profile.py LeadGoState): the lead ahead left, the model still says stop, its path 10 s ahead goes.
# No launch or turn limits, no turn weights (launch_runtime.LaunchRuntime lead_go_only). False: comma 1.0's departure as it is.
# KOVA: MEB 는 출발 기능 중 '앞차 따라 출발'만(모델이 서라고 붙잡을 때). 출발·회전 가속 한도는 여전히 0. False = 공식 1.0 그대로.
MEB_LEAD_GO = True


def lead_go_only(CP) -> bool:
  """the launch state runs only to follow the lead off (an official_plan car)."""
  return bool(MEB_LEAD_GO and decel_targets(CP) and official_plan(CP))


# KOVA kova_id4jam_1224 (geniu 2026-12-24 '막히는 구간에서는 앞차를 7~8m 간격으로 잘 따라가게 해줘'): an official_plan car also follows the lead
# through a traffic jam by longitudinal/jam_follow.py. False: comma 1.0's gap and model there too. KOVA: MEB 정체 따라가기. False = 공식 1.0 그대로.
MEB_JAM_FOLLOW = True


def jam_follow(CP) -> bool:
  """the traffic jam following runs (an official_plan car with openpilot longitudinal)."""
  return bool(MEB_JAM_FOLLOW and decel_targets(CP) and official_plan(CP))


# KOVA kova_id4smallraise_1227 (geniu 2026-12-27 'small 모델일 때 빈길 가속 켜줘'): while the small driving model drives, a VW MEB runs the free
# road raise (longitudinal/free_accel.py, its hold reasons and strengths unchanged) on top of comma 1.0's plan. The small model asks
# for about 0 m/s^2 on an open road and its plan runs 5 km/h under the car's speed, so comma's AccelBoost stays 0 too: 78-93 km/h
# at a set speed of 100 (drive 000001dd, 2026-12-27). With the big model: as comma 1.0. False: never.
# KOVA: MEB 는 작은 모델이 몰 때만 빈 길 가속(앞차 없고 모델이 줄이려 하지 않으면 3초 뒤 설정 속도까지). 빅모델은 공식 1.0 그대로. False = 끔.
MEB_SMALL_FREE_RAISE = True


def small_free_raise(CP) -> bool:
  """the free road raise runs while the small model drives (an official_plan car)."""
  return bool(MEB_SMALL_FREE_RAISE and decel_targets(CP) and official_plan(CP))


def longitudinal_addons(CP) -> bool:
  """our longitudinal additions run: openpilot longitudinal, not dashcam only, and not stock_plan_only or official_plan."""
  return bool(CP.openpilotLongitudinalControl and not CP.dashcamOnly and not stock_plan_only(CP) and not official_plan(CP))


# KOVA kova_freeraise_1231 (janpoo 12/31 07:52:04 'B 로 해줘', 07:52:55 '차간 간격이 2단계였는데도 안올라갔다는데?', 08:19:38 'A'): on a
# Hyundai, Kia or Genesis (CarParams brand "hyundai") with our longitudinal additions the free road raise (longitudinal/free_accel.py,
# its hold reasons, 3 s wait and strengths 1.0 / 0.7 / 0.55 / 0.45 m/s^2 unchanged) runs again with comma's AccelBoost on as well
# (upstream_v10.ACCEL_BOOST, #39248 #39440): the model candidate is then the larger of the two (FreeRoadRaise.update max), never over
# the set speed. AccelBoost adds its whole share only while the model plan runs ahead of the speed now; with the model only holding
# its speed it adds a third of its bias (level 2 +0.05, level 1 +0.1 m/s^2) and nothing on levels 3 and 4, so a raised set speed
# was not chased (test 12/18: 0 km/h in 55 s). Tesla, a VW MEB and every other brand: as before. False: as before (with
# ACCEL_BOOST on no free road raise on a Hyundai either).
# KOVA: 현대·기아(제네시스 포함)는 순정 AccelBoost 를 그대로 두고 그 위에 빈 길 올림을 다시 켬 — 모델 후보는 둘 중 큰 값(1~4칸 1.0·0.7·0.55·0.45 m/s²,
# 멈춤 까닭·3초 기다림 그대로, 설정 속도 안 넘음). 테슬라·MEB·다른 브랜드는 그대로. False = 예전대로(ACCEL_BOOST 켬이면 현대도 올림 0).
HYUNDAI_FREE_RAISE = True


def hyundai_free_raise(CP) -> bool:
  """the free road raise runs with comma's AccelBoost on as well (a Hyundai / Kia / Genesis with our longitudinal additions)."""
  return bool(HYUNDAI_FREE_RAISE and CP.brand == "hyundai" and longitudinal_addons(CP))


# KOVA kova_tesladecelimpl_1211 (janpoo 12/11 08:15:59 '5. 현대 기아에서 현재 적용되는 모든 감속 목표를 적용해 주세요', 08:28:36 '제어에
# 대한 연산은 같은 로직과 기준을 쓰고 차량으로 보내는 방식만 달리하면 ... 콤마를 사용하는 모든 차량이 동일하게', 09:13:08 '2.A' 감속 쪽만):
# KOVA: 감속 목표(과속 카메라·구간 단속·과속방지턱·커브·내비 회전)·감속 세기(성향 감속 한도·멈춘 앞차 E1·먼 앞차 일찍 줄임)는 콤마 종방향
# 차 전부(테슬라 포함) — 가속 쪽(MPC 무게·성향 가속 한도·빈 길 가속·출발·차로 변경 속도)은 longitudinal_addons 그대로.
def decel_targets(CP) -> bool:
  """our deceleration targets (the speed camera, section, speed bump, curve and navigation turn caps) and slowing down strengths
  (the driving personality slowing down limit, the stopped lead brake E1, the early approach) run: openpilot longitudinal and not
  dashcam only, on every car (Tesla too). On every car but Tesla and an official_plan car this is longitudinal_addons."""
  return bool(CP.openpilotLongitudinalControl and not CP.dashcamOnly)


# KOVA kova_teslanavlimitimpl_1211 (janpoo 12/11 08:28:36 '제어에 대한 연산은 같은 로직과 기준을 쓰고 차량으로 보내는 방식만
# 달리하면', 09:13:08 '1. B 2.A 3. A 4.응'): how the one road speed limit calculation (longitudinal/road_limit_sync.py
# RoadLimitTarget) reaches a car - the one place of that car split. KOVA: 도로 제한 한 계산이 차로 가는 길(차종 갈림 이 한 곳).
ROAD_LIMIT_NONE, ROAD_LIMIT_SET_SPEED, ROAD_LIMIT_TARGET = 0, 1, 2


def road_limit_path(CP) -> int:
  """SET_SPEED: KOVA owns the set speed (openpilot longitudinal without PCM cruise, not passive - the old
  road_limit_sync_supported): the set speed number is the target (Hyundai/Kia). TARGET: openpilot longitudinal with PCM cruise,
  not passive, on a stock_plan_only car (Tesla: the TACC number is the car's): only the planner's cruise speed and the comma
  screen get the target, the TACC number stays. NONE: no road speed limit sync on this car.
  KOVA: 숫자 길(현대·기아 콤마 종방향) / 목표만 길(테슬라 콤마 종방향, TACC 숫자 그대로) / 없음."""
  if not CP.openpilotLongitudinalControl or CP.passive:
    return ROAD_LIMIT_NONE
  if not CP.pcmCruise:
    return ROAD_LIMIT_SET_SPEED
  return ROAD_LIMIT_TARGET if stock_plan_only(CP) else ROAD_LIMIT_NONE


def road_limit_cap_allowed(CP) -> bool:
  """plannerd's road limit cap (from the first report, at up to 1.2 m/s^2): on no car (janpoo 12/11 08:28:36 '도로제한에서는
  3초 뒤 부드럽게나 1.2m/s 중 부드럽게 줄여지는 방안으로 모든 차량을 통일하자'). The road limit slows a car through its cruise
  target once the limit held 3 s, at the cruise limits of that car. KOVA: 도로 제한 상한은 모든 차 0(3초 뒤 크루즈로 천천히)."""
  return False
