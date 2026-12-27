"""KOVA kova_speedset_1220 (janpoo 12/20 17:19:22 글 1584123033067716649 '목표속도 제한속도 평균은 셋트야 보일 때 같이 보이고 안보일때
같이 안보여야해 따로 켜지는 경우가 없게 해줘. 대신 제한속도와 구간속도 정보는 데이터에 따라 안나올 수는 있겠지'): on the comma screen
the set speed number (MAX — '목표속도', kova_sectionfix_1214_p2 'f'), the limit display (limit_hud.LimitHud: the comma target and its
reason — '제한 속도', kova_limithudfix_1211) and the section line (section_hud.SectionHud: the zone average) are one set — one rule here,
the three follow it:
- on: the cruise set, openpilot engaged (ui_state.status not DISENGAGED) and either the set speed shown by its own rule (the comma four:
  2.5 s after a change of it, not the personality popup; the comma 3/3X: always, its box) or the limit display has a number
  (kovaLimitTargetKph with a reason, its 2 s tail included: limit_display END_HOLD_S keeps it through a shorter gap) or (B) the section
  line has something to draw (in a zone);
- while on: the set speed number always, the limit display when it has a number, the section line when in a zone (their data);
- off: none of the three, never the limit display or the section line without the set speed number.
Only drawing: the planner, its slowdown, KovaLink and kovaweb are not touched.
KOVA: 콤마 화면 설정 속도 숫자·제한 표시·구간 줄은 한 묶음 — 켜짐 = 크루즈 켬 + 콤마 켜짐 + (설정 속도 자기 규칙(콤마 four 는 바꾼 뒤 2.5초,
콤마 3/3X 는 늘) 또는 제한 숫자 있음(끝나고 2초 포함) 또는 (B) 구간 줄 있음) · 켜진 동안 설정 속도는 늘, 제한·구간은 값 있을 때만 ·
꺼지면 셋 다 안 그림 · 그리기만.
kova_seclimit_1221 (janpoo 12/21 19:45:44 글 1584522255835336705 '구간 단속 구간에서 평균과 설정속도는 나오는데 제한 속도는 안나와',
19:54:53 글 1584524556691963978 'B'): in a zone (the section line has something to draw: the same condition) the limit display always
has a number while the set shows (zone_limit) — the comma target when it is under the zone's limit (another camera, a bump, a curve...:
its number and reason as before), else the zone's limit as SECTION ('82 MAX / 90 SECTION / AVG 77 • 4.8 km'); without a zone limit
number as before. Outside a zone, disengaged or the cruise off as before. The limit display and the line take one kovaNavigation
read a frame (SectionHud.zone): the zone's number goes in the frame the line goes (when the set shows: as B, speed_set_on as it was).
KOVA kova_seclimit_1221: 구간 안이면(구간 줄이 뜨는 조건 그대로) 묶음이 켜진 동안 제한 칸에 늘 숫자 — 콤마 목표가 구간 제한보다 낮으면 그
숫자·까닭 그대로(다른 카메라·방지턱·커브 등), 아니면 구간 제한 숫자 + SECTION · 구간 제한 숫자가 없으면 지금 그대로 · 구간 밖·꺼짐·
크루즈 끔은 지금 그대로 · 제한 칸·구간 줄은 한 장에 한 번 읽은 구간 값을 같이 씀(구간이 끝나는 장에 같이 짐) · 켜짐 규칙 그대로.
"""
from openpilot.kovapilot.longitudinal.limit_display import SECTION


def speed_set_on(*, cruise_set: bool, engaged: bool, set_speed_own: bool, limit, section: bool = False) -> bool:
  """KOVA kova_speedset_1220: the set speed number, the limit display and the section line shown this frame (one rule for the three).
  limit: the limit display's number and reason this frame (LimitHud.data), None without one. KOVA: 묶음 켜짐 — 셋이 이 하나를 따름.
  B: section, a section line to draw (SectionHud.has_line), turns it on as a limit number does — in a zone the set speed number and
  the section line all through it. KOVA B: 구간 줄이 있어도 켜짐(구간 안 내내 설정 속도 숫자와 구간 줄)."""
  return bool(cruise_set and engaged and (set_speed_own or limit is not None or section))


def zone_limit(target, zone_kph):
  """KOVA kova_seclimit_1221 (janpoo 12/21 19:54:53 'B'): what the limit display shows in km/h this frame while the set shows.
  target: (km/h, reason) the comma target gives (LimitHud.target), None without one; zone_kph: the section zone's limit while the
  section line has something to draw (SectionHud.zone_kph), None outside a zone or without a limit number.
  In a zone: the target when it is under the zone's limit (its number and reason: safety first), else the zone's limit as SECTION
  (no target, or the target at or over it: the zone's own camera, '90 CAMERA' in a 90 zone, shows '90 SECTION'); else the target.
  KOVA: 구간 안 — 목표가 구간 제한보다 낮으면 목표 그대로, 아니면(목표 없음·같거나 높음) 구간 제한 + SECTION · 구간 밖·제한 숫자 없음 = 목표."""
  if zone_kph is None or (target is not None and target[0] < zone_kph):
    return target
  return zone_kph, SECTION


def big_speed_set(hud):
  """KOVA kova_speedset_1220: the comma 3/3X HudRenderer's rule (selfdrive/ui/onroad/hud_renderer.py: its LimitHud and SectionHud
  speed_set) — its set speed box is always drawn, the number while the cruise is set. KOVA: 콤마 3/3X — 설정 속도 상자는 늘 보임.
  kova_seclimit_1221: it also gives that LimitHud its zone (the zone's limit from that SectionHud's read of the frame, zone_limit), as
  the comma four's addon does (no line in the stock file). KOVA: 3/3X 제한 칸도 같은 구간 값(순정 파일 줄 0)."""
  from openpilot.selfdrive.ui.ui_state import UIStatus, ui_state
  limit, section = getattr(hud, "_kova_limit", None), getattr(hud, "_kova_section", None)
  if limit is not None and section is not None and hasattr(section, "zone_kph"):
    limit.zone = section.zone_kph
  return lambda: speed_set_on(cruise_set=hud.is_cruise_set, engaged=ui_state.status != UIStatus.DISENGAGED, set_speed_own=True,
                              limit=hud._kova_limit.data(ui_state))
