"""KOVA kova_jamsmooth_1230 (janpoo 2026-12-30 21:06:18 message 1587804020066492646 '제기된 문제들을 모두 해결할 수 있는 방안이면 좋겠어',
21:24:43 message 1587808656353796249 'A' = the parent's plan 1587805283688914986 ②): the one place that says which car the Ioniq 9 jam
changes are for, and their numbers.
- jam_smooth_car(CP): Hyundai, HYUNDAI_IONIQ_9, openpilot longitudinal (None or another car: False - every path as before).
- LEAD_GO_ROLLING_MAX_DISTANCE_M (②a): following the lead off from a stop we made while the lead was still moving (it never stood:
  launch_profile lead_go_rolling_departure, lead_restart.LeadDeparture rolling_baseline) sees that lead this far (30 m; 20 m before,
  launch_runtime._observation) - its side (1.0 m), the same number, the model probability (0.5), the radar lead, 1.5 m beyond where it
  was when we stood at 1.0 m/s for 0.25 s and the model path 10 s ahead (3.0 m/s for 0.2 s) as they were. A lead that stood (its own
  baseline) and the 'lead departed' alert keep theirs. The reason (kova_decelfcw_1230 RESULT 3, log 0000086f 2026-12-30 18:13-18:19):
  of 10 stops behind a lead still moving 8 were ended by the driver's accelerator; at 18:15:06 (20.5 m) and 18:19:27 (23.0 m) the lead
  was already beyond 20 m when we stood - no evidence in that stop. The open replay of 18:15:06 (kova_jamsmooth_1230 RESULT 3) follows
  it off 1.64 s after the stop, 0.68 s before the driver's accelerator.
KOVA: 아이오닉 9 정체 고침의 차 가드 한 곳(현대 ∧ HYUNDAI_IONIQ_9 ∧ 콤마 종방향, CP 없음 거짓)과 숫자.
②a 우리가 설 때 앞차가 가는 중이던(서 본 적 없는) 앞차의 따라 출발이 보는 거리 20 m → 30 m — 옆 1.0 m·같은 번호·prob 0.5·레이더 앞차·
선 때 거리에서 1.5 m·1.0 m/s·0.25초·모델 10초 뒤 3.0 m/s 0.2초는 그대로, 앞차가 선 자리가 있는 길·'앞차 출발' 알림은 그대로.
까닭: 12/30 18:13~18:19 움직이는 앞차 뒤 정차 10번 중 8번 운전자 악셀 — 18:15:06(20.5 m)·18:19:27(23.0 m)은 설 때 이미 20 m 밖이라
그 정차 증거 0 · 18:15:06 열린 고리 재생은 선 뒤 1.64초에 따라 출발(운전자 악셀보다 0.68초 먼저).
"""

JAM_SMOOTH_CARS = ("HYUNDAI_IONIQ_9",)  # the one list. KOVA: 대상 차 한 곳
LEAD_GO_ROLLING_MAX_DISTANCE_M = 30.0   # ②a m: a lead that never stood, for following it off. KOVA: 서 본 적 없는 앞차 따라 출발 거리


def jam_smooth_car(CP) -> bool:
  """the car the Ioniq 9 jam changes are for (CarParams; None or unreadable: no). KOVA: 아이오닉 9 정체 고침 대상 차."""
  try:
    return (CP is not None and CP.brand == "hyundai" and CP.carFingerprint in JAM_SMOOTH_CARS and
            bool(CP.openpilotLongitudinalControl))
  except Exception:
    return False
