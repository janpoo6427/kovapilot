"""KOVA kova_teslalongimpl_1210 (janpoo 12/10 22:38:30 'B', 22:56:09): the one place that says a car's openpilot longitudinal runs
only the stock (commaai) planner and control - none of our longitudinal additions: the speed camera, speed bump and road limit
profiles (navcamd, plannerd), the camera, road limit and speed bump caps, the curve and navigation turn slowdown, the launch and lane
change speed (plannerd), and in longitudinal_planner the driving personality cruise limits and MPC weight, the speed caps, the
stopped lead brake (E1), the free road raise and the early approach. On the Tesla first stage the control is checked first
(janpoo 22:38:30 '일단 제어가 되는지 부터 확인한다음에 상세 기능을 연결하자'); the features are attached later. Other brands: as before.
KOVA kova_teslalongimpl_1210: 테슬라 콤마 종방향은 순정 계획기·제어만 — 우리 종방향 덧붙임(과속 카메라·방지턱·제한 속도·커브·회전 감속·
성향 가감속·E1·빈 길 가속·먼 앞차 일찍 줄임)은 아직 안 붙임(판단은 이 한 곳), 다른 브랜드 그대로."""


def stock_plan_only(CP) -> bool:
  """openpilot longitudinal on this car runs the stock planner and control only (Tesla, by the CarParams brand)."""
  return CP.brand == "tesla"


def longitudinal_addons(CP) -> bool:
  """our longitudinal additions run: openpilot longitudinal, not dashcam only, and not stock_plan_only."""
  return bool(CP.openpilotLongitudinalControl and not CP.dashcamOnly and not stock_plan_only(CP))
