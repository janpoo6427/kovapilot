"""KOVA kova_longsm2_1231 (janpoo 2026-12-31 23:05:20 message 1588196366163902517 '모든 판단을 검토하고 최종 결정만 물어봐' -> the parent's
decision 1588196963432529921 '정한 것' 1, 4, 7 - stage 2 of one standstill / launch / follow state): the cars of following the lead off in
one place (launch_profile.LaunchProfile._lead_go_one, the module text there).
KOVA kova_longdef1_0101 (janpoo 2027-01-01 11:51:21 message 1588389137247903807 '사용자 설정에서 빼고 … 콤마 종방향의 기본 코드로 넣고',
16:03:44 message 1588452651727855728, 16:11:43 message 1588454663777296435): no setting - on for every car it is for, as the switch
cruise.lead_go_one on (its default) was; the switch is out of the catalog.
- the cars: lead_go_one_car - the ones the stand creep is for (stand_creep.creep_car: Hyundai / Kia CAN-FD with openpilot longitudinal and
  a radar - the Ioniq 9, the EV9; the go cap's first step behind a radar lead is CAN-FD's too). Hyundai / Kia CAN (the Sorento), Tesla, VW MEB
  and every other car: never - as before.
- plannerd sets LaunchRuntime.lead_go_one on the cars it is for (not on VW MEB's lead-go-only runtime), which sets the launch state's flag
  every frame.
KOVA: 따라 출발 한 곳 — 설정 없음, 대상 차(현대·기아 CAN-FD 콤마 종방향·레이더: 아이오닉 9·EV9)면 늘 켬(옛 스위치 기본 켬과 같음) · 현대·기아 CAN
(쏘렌토)·테슬라·MEB·그 밖 차는 안 켬(지금 그대로).
"""
from openpilot.kovapilot.longitudinal.stand_creep import creep_car


def lead_go_one_car(CP) -> bool:
  """the cars following the lead off in one place is for (CarParams; None or unreadable: no). KOVA: 대상 차(다가감과 같은 문)."""
  try:
    return bool(creep_car(CP))
  except Exception:
    return False
