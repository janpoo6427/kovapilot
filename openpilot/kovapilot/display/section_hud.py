"""KOVA kova_sectionavgimpl_1213 (janpoo 12/13 10:05:12 '7.B' the comma screen and KovaLink): one line while in a section zone, from
kovaNavigation.sectionAverage (kovapilot/navigation/section_average.py), by the rule of the KovaLink app (CONTRACT): unknown fields
left out, "CAN'T MEET" in the target's place, no target without a seen start, the limit only without an average; the target dim while
the car does not follow it (stage 1: always, the car keeps the limit cap).
kova_sectionfix_1214 (janpoo 12/14 00:42:17 '원래 설정 속도 옆에 표시되던 제한 속도 표시가 있고 그 옆에 표시해주자', 00:50:43 'A'): the
pieces stacked one per line right of the limit display's place, whether the limit display shows or not (its place left empty), the
same on the driving and the clock page (00:05:17 'c.A', 00:19:27 'd.A': the clock hides only while it overlaps them):
- comma 3/3X (selfdrive/ui/onroad/hud_renderer.py): 24 px right of the limit display's box (limit_hud.LimitHud.draw_big), top aligned;
- comma four (selfdrive/ui/mici/onroad/hud_renderer.py): 8 px right of the limit display's 136 x 112 (limit_hud.LimitHud.draw_mici:
  right of the set speed number, under it when that does not fit), top aligned, within 112 px and RIGHT_MARGIN of the right edge; the
  widest piece breaks at its last space when it would be under MIN_SIZE; still under it, the line under the set speed as before.
English like the limit display (limit_hud.py): the UI fonts have no 평·균·남·목·못·맞·춤 (selfdrive/ui/translations), and no '·'.
The UI's SubMaster has no kovaNavigation, so this keeps its own (selfdrive/ui/ui_state.py untouched).
KOVA: 구간 안일 때 한 줄(평균·남은 거리·목표, 목표는 흐리게 = 보기만) — 영어(화면 글꼴에 '평·균·남·목·못·맞·춤' 없음), 받개는 이 파일 안.
kova_sectionfix_1214: 제한 표시 자리 오른쪽에 조각마다 한 줄로 쌓음(제한 표시가 없어도 같은 자리 — ⓔ A), 운전·시계 화면 같음 · 콤마 four 는
112 px·오른쪽 끝 8 px 안에 맞게 줄이고, 18 px 밑이면 가장 긴 조각을 마지막 빈칸에서 나눔, 그래도 밑이면 예전처럼 설정 속도 밑 한 줄.
kova_sectionfix_1214_p2 (janpoo 12/14 05:27:32 'f. 그냥 목표속도 제한 속도가 보일 때 같이 보여주면되 / 그리고 까만색 카드배경은 다른 것과
마찬가지로 없애줘'): the clock page draws it only in a frame that draws the set speed number or the limit display (draw_mici shown);
the comma four without the black box, the set speed's drop shadow behind the stacked pieces as the limit display has, the line under
the set speed its text only; the comma 3/3X keeps its box as its set speed and limit boxes. KOVA: 시계 화면은 설정 속도 숫자·제한 표시가
그려지는 장에만(ⓕ) · 콤마 four 는 까만 상자 없이 제한 표시처럼 설정 속도 그림자(물러선 한 줄은 글만) · 콤마 3/3X 는 상자 그대로.
kova_sectionbig_1217 (janpoo 12/17 12:26:06 글 1582962064681607242 'c4 화면에 제한속도 우측에 구간 단속인 경우 평균속도와 거리 남은 시간을
작게 보여주는데 글씨 크기가 너무 작아. 제한속도 표시 아래에 글자 크기를 키워서 넣으면 좋겠어'): the comma four puts the pieces under the
limit display's place (BELOW_GAP under its 112 px, whether it shows or not) in two lines centered under it — the average and the
distance ('AVG 87 • 3.2 km'), then the target or "CAN'T MEET" (dim as before) — at the largest size from BELOW_TOP down to BELOW_MIN
that fits between 'MAX' (BELOW_LEFT) and the right edge (RIGHT_MARGIN), over the torque bar and the recording dot (BELOW_BOTTOM);
when that does not fit (or the limit display went under the set speed), right of its place as before. The comma 3/3X as it was.
KOVA: 콤마 four 는 제한 표시 자리 바로 밑에 두 줄(평균·남은 거리 / 목표 또는 못 맞춤), 제한 표시 가운데 맞춤, 글씨 34~26 px(전 18~28 px) ·
안 맞으면 예전 자리(제한 표시 오른쪽) · 콤마 3/3X 그대로.
kova_sectionleft_1217 (janpoo 12/17 12:53:06 글 1582968859344896223 '제한 속도 표시 좌측 선에 맞춰서 표시됐으면 좋겠는데'): the two
lines start at the limit display's left line instead of centered under it — each line's first letter's ink at the left edge of the
limit display's ink (its number and reason as drawn, or 'CAMERA' where it would be drawn when it does not show), the largest size from
BELOW_TOP to BELOW_MIN that fits from there to RIGHT_MARGIN, at BELOW_MIN moved left only as far as needed (not past BELOW_LEFT
while the cruise is set and 'MAX' can show), right of its place as before when that does not fit either; their shadow also ends 1 px
under the limit display's reason ink (its top came over it from 32 px down).
KOVA: 두 줄을 제한 표시 잉크 왼쪽 끝 선에 맞춤(첫 글자 잉크 기준, 제한 표시가 없으면 그 자리 'CAMERA' 선) · 34 → 26 px 중 맞는 것 ·
26 px 로도 넘치면 그때만 꼭 필요한 만큼 왼쪽(크루즈 켜진 동안 'MAX' 오른쪽 8 px 안쪽으로는 안 감) · 그래도 안 되면 예전 자리 ·
그림자는 제한 표시 까닭 글 잉크 밑 1 px 에서도 끝남(글씨가 작아져 그 위로 올라가지 않게).
kova_egpufix_1218 (janpoo 12/18 18:40:10 글 1583418591515254898 '구간줄은 겹치지 않게 제한속도 밑에 위치시키고 수정 진행해줘'): the comma
four without the target piece — the average and the distance in one line ('AVG 87 • 3.2 km'), "CAN'T MEET" a second line only when
it cannot be met; with route guidance on its old place and pieces as before — and the lines under the limit display end at BELOW_RIGHT
(5 px left of the confidence ball's band). The comma 3/3X as it was (section_pieces untouched).
KOVA: 콤마 four 목표 조각 뺌(평균·남은 거리 한 줄, 못 맞춤만 둘째 줄 · 길 안내 켜진 동안은 그대로) · 오른쪽 끝 x 489.
"""
import raylib_nb as rl

from openpilot.kovapilot.display.limit_hud import REASONS, ink, overlaps
from openpilot.kovapilot.display.set_speed_display import set_speed_kph
from openpilot.kovapilot.longitudinal.limit_display import CAMERA
from openpilot.system.ui.lib.application import FONT_SCALE, NOTO_FONTS, FontWeight, gui_app
from openpilot.system.ui.lib.multilang import multilang
from openpilot.system.ui.lib.text_measure import measure_text_cached

SERVICE = "kovaNavigation"
TEXT_COLOR, DIM_COLOR, BOX_COLOR = rl.Color(255, 255, 255, 235), rl.Color(255, 255, 255, 110), rl.Color(0, 0, 0, 150)
# KOVA kova_sectionfix_1214: the stacked pieces no smaller than MIN_SIZE px, RIGHT_MARGIN px clear of the comma four's right edge.
# KOVA: 쌓은 조각 글씨 최소 18 px, 콤마 four 오른쪽 끝 8 px 안.
MIN_SIZE, RIGHT_MARGIN = 18, 8
# KOVA kova_sectionfix_1214_p2: the comma four's drop shadow, the set speed's (mici hud_renderer._draw_set_speed, limit_hud.LimitHud.draw_mici).
# KOVA: 콤마 four 그림자 = 설정 속도·제한 표시와 같은 162 px 동그라미(검정 반투명 → 투명).
SHADOW_RADIUS, SHADOW_COLOR = 162 // 2, rl.Color(0, 0, 0, int(255 / 2))
# KOVA kova_sectionbig_1217: the comma four's two lines under the limit display's place — BELOW_GAP px under its 112 px, sizes BELOW_TOP
# down to BELOW_MIN, the lines BELOW_STEP x size apart, left of them no further than BELOW_LEFT from the HUD's left (8 px right of
# 'MAX': mici hud_renderer._draw_set_speed at x 25, its ink to x 103 [measured]), their bottom BELOW_BOTTOM px over the HUD's bottom
# (the torque bar's ink from y 204 and the recording dot's from y 198 of 240 [measured]).
# KOVA: 콤마 four 제한 표시 밑 두 줄 — 112 px 밑 2 px, 글씨 34 → 26 px, 줄 간격 1.04 배, 왼쪽은 'MAX' 오른쪽 8 px 까지, 밑은 토크 막대·빨간 점 위 44 px.
BELOW_GAP, BELOW_TOP, BELOW_MIN, BELOW_STEP, BELOW_LEFT, BELOW_BOTTOM = 2, 34, 26, 1.04, 111, 44
# KOVA kova_egpufix_1218 (6 B): those lines end BELOW_RIGHT px left of the HUD's right edge — x 489 of 536, 5 px left of the confidence
# ball's band (from x 494 [measured]); the comma four's target piece (section_pieces) not drawn. KOVA: 제한 밑 줄 오른쪽 끝 x 489 · 목표 조각.
BELOW_RIGHT, TARGET_PIECE = 47, " • TARGET "
# KOVA kova_sectionbig_1217: their shadow (SHADOW_RADIUS at most) ends over the torque bar's ink, TORQUE_TOP px over the HUD's bottom.
# KOVA: 두 줄 그림자는 토크 막대(밑에서 36 px) 위에서 끝남.
TORQUE_TOP = 36
# KOVA kova_sectionleft_1217: the left side bearing (the glyph's xMin) of the letters the limit display's texts and our lines start with,
# per font file in its units over its line box (hhea ascender - descender: raylib draws a size as that box) — Inter (FontWeight), and
# the Noto font every text falls back to when the language needs one (application.font_fallback, NOTO_FONTS) [measured with fontTools,
# test_section_left_1217 reads them again]; a letter not here: 0. KOVA: 첫 글자 왼쪽 여백(글꼴 단위 / 줄 상자) — Inter 와 대체 Noto.
_NOTO_CJK = (1448, {"1": 88, "2": 40, "3": 29, "4": 20, "5": 27, "6": 56, "7": 49, "8": 46, "9": 44, "A": 4, "B": 101, "C": 58, "L": 101,
                    "S": 48, "T": 31})
INK_LEFT = {FontWeight.BOLD: (3408, {"1": 143, "2": 146, "3": 146, "4": 135, "5": 173, "6": 134, "7": 107, "8": 136, "9": 141}),
            FontWeight.SEMI_BOLD: (3408, {"A": 69, "B": 202, "C": 150, "L": 202, "S": 128, "T": 112}),
            **dict.fromkeys((NOTO_FONTS[code] for code in ("ja", "ko", "zh-CHS", "zh-CHT")), _NOTO_CJK),
            NOTO_FONTS["th"]: (1511, {"1": 89, "2": 48, "3": 45, "4": 21, "5": 63, "6": 55, "7": 44, "8": 49, "9": 50, "A": 0, "B": 97, "C": 61,
                                   "L": 97, "S": 51, "T": 10})}


def ink_left(weight: FontWeight, text: str, size: float) -> float:
  """KOVA kova_sectionleft_1217: px from where text is drawn in size (before FONT_SCALE) to its first letter's ink."""
  name = NOTO_FONTS.get(multilang.language, weight) if multilang.requires_font_fallback() else weight
  box, bearings = INK_LEFT.get(name, (1, {}))
  return bearings.get(text[:1], 0) / box * size * FONT_SCALE


def limit_left(x: float, shown: tuple[str, int] | None) -> float:
  """KOVA kova_sectionleft_1217: the left edge of the limit display's ink in its 136 px place from x — limit_hud.LimitHud.draw_mici's
  number (Bold 64) and reason (SemiBold 30), each centered: those of shown (number, reason), 'CAMERA' alone when it does not show."""
  texts = [(REASONS[CAMERA], FontWeight.SEMI_BOLD, 30)] if shown is None else [(shown[0], FontWeight.BOLD, 64), (REASONS[shown[1]], FontWeight.SEMI_BOLD, 30)]
  return min(x + (136 - measure_text_cached(gui_app.font(weight), text, size).x) / 2 + ink_left(weight, text, size) for text, weight, size in texts)


def section_pieces(section, short: bool = False) -> list[tuple[str, bool]]:
  """(text, dim) pieces of the line from a kovaNavigation.sectionAverage, [] outside a zone; short: 'AVG' for 'SECTION AVG'."""
  try:
    state = str(section.state)
    if not section.active or state == "none":
      return []
    if state == "unknown":
      return [(f"SECTION {section.limitKph}", False)]
    head = f"{'AVG' if short else 'SECTION AVG'} {section.averageKph:.0f}" if section.averageKph >= 0 else f"SECTION {section.limitKph}"
    pieces = [(head, False)]
    if section.remainingM >= 0:
      pieces.append((f" • {section.remainingM / 1000:.1f} km", False))
    if state == "cannotMeet":
      pieces.append((" • CAN'T MEET", not section.applied))
    elif state == "ok" and section.targetKph > 0:
      pieces.append((f" • TARGET {section.targetKph}", not section.applied))
    return pieces
  except (AttributeError, TypeError, ValueError):
    return []


def _split_widest(font, lines: list[tuple[str, bool]]) -> list[tuple[str, bool]]:
  """KOVA kova_sectionfix_1214: the widest line broken at its last space (the lines as they are when it has none)."""
  index = max(range(len(lines)), key=lambda i: measure_text_cached(font, lines[i][0], MIN_SIZE).x)
  text, dim = lines[index]
  if " " not in text:
    return lines
  head, tail = text.rsplit(" ", 1)
  return lines[:index] + [(head, dim), (tail, dim)] + lines[index + 1:]


class SectionHud:
  # KOVA kova_up10_1215 6부 (janpoo 12/16 16:40:36 '1. B'): as LimitHud.popup_ink — set by the comma four HUD; draw_mici draws nothing (the
  # same box returned) while the personality popup is over the line. KOVA: 성향 글이 겹치면 구간 줄 안 그림(자리는 그대로).
  popup_ink = None
  # KOVA kova_speedset_1220 (janpoo 12/20 17:19:22 '셋트야'): as LimitHud.speed_set — set by the HUDs; off: the line not drawn
  # (kovaNavigation still read every frame). KOVA: 묶음이 꺼지면 구간 줄 안 그림(받기는 장마다).
  speed_set = None

  def __init__(self):
    self.sm = None  # its own SubMaster, made at the first draw
    self.last = None  # KOVA kova_speedset_1220 B: what section gave last (has_line). KOVA: 마지막으로 읽은 구간(묶음 켜짐에 씀)
    # KOVA kova_seclimit_1221: the UI frame (gui_app.frame) zone read kovaNavigation in, None: not read by zone. KOVA: zone 이 읽은 장
    self._zone_frame = None

  def section(self, ui_state):
    """The last fresh kovaNavigation.sectionAverage while onroad, else None (kept in last, kova_speedset_1220 B).
    kova_seclimit_1221: the read zone made in this frame when it made one (the limit display and the line draw the same)."""
    if self._zone_frame is not None and self._zone_frame == gui_app.frame:
      return self.last
    self.last = self._section(ui_state)
    return self.last

  def zone(self, ui_state):
    """KOVA kova_seclimit_1221 (janpoo 12/21 19:54:53 'B'): this frame's kovaNavigation.sectionAverage, read once a UI frame — the limit
    display (zone_kph) and the line (section) take this one read in a frame, so the zone's number goes in the frame the line goes.
    KOVA: 한 장에 한 번 읽음 — 제한 칸·구간 줄이 같은 값을 씀."""
    if self._zone_frame != gui_app.frame:
      self._zone_frame = None
      self.section(ui_state)
      self._zone_frame = gui_app.frame
    return self.last

  def zone_kph(self, ui_state) -> int | None:
    """KOVA kova_seclimit_1221: the zone's limit (km/h) while in a zone — the section line has something to draw (section_pieces, the
    same condition) — from this frame's read (zone); None outside a zone or without a limit number (LimitHud.zone).
    KOVA: 구간 줄이 뜨는 조건이면 구간 제한(km/h), 아니거나 제한 숫자가 없으면 None."""
    section = self.zone(ui_state)
    if not section_pieces(section):
      return None
    try:
      kph = int(section.limitKph)
    except (AttributeError, TypeError, ValueError):
      return None
    return kph if 0 < kph < 255 else None

  def _section(self, ui_state):
    if not ui_state.started:
      return None
    try:
      if self.sm is None:
        import openpilot.cereal.messaging as messaging
        self.sm = messaging.SubMaster([SERVICE])
      self.sm.update(0)
      return self.sm[SERVICE].sectionAverage if self.sm.alive[SERVICE] and self.sm.valid[SERVICE] else None
    except Exception:
      return None

  def has_line(self) -> bool:
    """KOVA kova_speedset_1220 B: the last read gives a section line (in a zone): it turns the set on as a limit number does.
    KOVA: 마지막으로 읽은 구간에 줄이 있음 — 제한 숫자처럼 묶음을 켬."""
    return bool(section_pieces(self.last))

  def _draw(self, x: float, y: float, size: float, max_width: float, pieces: list[tuple[str, bool]], boxed: bool = True,
            paint: bool = True) -> rl.Rectangle:
    """The line in its box at (x, y), its text only when not boxed (kova_sectionfix_1214_p2); returns the box (kova_sectionfix_1214).
    paint False: the box only, nothing drawn (kova_up10_1215 6부)."""
    font = gui_app.font(FontWeight.SEMI_BOLD)
    width = sum(measure_text_cached(font, text, int(size)).x for text, _ in pieces)
    if width > max_width:  # smaller rather than cut
      size *= max_width / width
    size = int(size)
    widths = [measure_text_cached(font, text, size).x for text, _ in pieces]
    height = measure_text_cached(font, pieces[0][0], size).y
    pad = size * 0.3
    box = rl.Rectangle(x, y, sum(widths) + 2 * pad, height + pad)
    if not paint:
      return box
    if boxed:
      rl.draw_rectangle_rounded(box, 0.4, 8, BOX_COLOR)
    left = x + pad
    for (text, dim), text_width in zip(pieces, widths, strict=True):
      rl.draw_text_ex(font, text, rl.Vector2(left, y + pad / 2), size, 0, DIM_COLOR if dim else TEXT_COLOR)
      left += text_width
    return box

  def _stack(self, x: float, y: float, width: float, height: float, top_size: int, pieces: list[tuple[str, bool]],
             shadow: bool = False, paint: bool = True) -> rl.Rectangle | None:
    """KOVA kova_sectionfix_1214: the pieces one per line (without their ' • ') in a box at (x, y) within width x height at the largest
    size up to top_size, or the widest piece broken at its last space when that fits larger; under MIN_SIZE both: nothing drawn (None).
    shadow: no box, the set speed's drop shadow centered behind them (kova_sectionfix_1214_p2). paint False: the box only, nothing
    drawn (kova_up10_1215 6부)."""
    font = gui_app.font(FontWeight.SEMI_BOLD)
    lines = [(text.removeprefix(" • "), dim) for text, dim in pieces]
    best = None  # (size, lines, box, pad, line height): the larger size of the two, the pieces as they are first
    for stack in (lines, _split_widest(font, lines)):
      for size in range(top_size, MIN_SIZE - 1, -1):
        pad, line_height = size * 0.3, measure_text_cached(font, stack[0][0], size).y
        box = rl.Rectangle(x, y, max(measure_text_cached(font, text, size).x for text, _ in stack) + 2 * pad, len(stack) * line_height + pad)
        if box.width <= width and box.height <= height:
          best = best if best is not None and best[0] >= size else (size, stack, box, pad, line_height)
          break
    if best is None:
      return None
    size, stack, box, pad, line_height = best
    if not paint:
      return box
    if shadow:
      rl.draw_circle_gradient(rl.Vector2(box.x + box.width / 2, box.y + box.height / 2), SHADOW_RADIUS, SHADOW_COLOR, rl.BLANK)
    else:
      rl.draw_rectangle_rounded(box, 0.4 / len(stack), 8, BOX_COLOR)
    for index, (text, dim) in enumerate(stack):
      rl.draw_text_ex(font, text, rl.Vector2(x + pad, y + pad / 2 + index * line_height), size, 0, DIM_COLOR if dim else TEXT_COLOR)
    return box

  def _below(self, limit_x: float, top: float, rect: rl.Rectangle, pieces: list[tuple[str, bool]],
             paint: bool = True, limit_shown: tuple[str, int] | None = None, cruise_set: bool = True) -> rl.Rectangle | None:
    """KOVA kova_sectionbig_1217: the pieces in two lines under the limit display's place (limit_x, 136 wide) from top — the first two
    pieces as one line ('AVG 87 • 3.2 km'), the rest one per line without their ' • ' — at the largest size from BELOW_TOP to
    BELOW_MIN that fits over BELOW_BOTTOM; None (nothing drawn) when none does. The set speed's drop shadow behind them as the limit
    display has, ending over the torque bar (TORQUE_TOP). paint False: the box only.
    kova_sectionleft_1217: each line's first letter's ink at the limit display's left line (limit_left of limit_shown: what
    LimitHud.shown gives), within RIGHT_MARGIN; at BELOW_MIN moved left only as far as needed, not past BELOW_LEFT ('MAX') while the
    cruise is set (cruise_set — the set speed number and 'MAX' are not drawn otherwise: not past the line then)."""
    font = gui_app.font(FontWeight.SEMI_BOLD)
    rows = [pieces[:2]] + [[(text.removeprefix(" • "), dim)] for text, dim in pieces[2:]]
    line = limit_left(limit_x, limit_shown)
    low, high = rect.x + BELOW_LEFT, rect.x + rect.width - BELOW_RIGHT  # kova_egpufix_1218: clear of the confidence ball
    low = low if cruise_set else min(low, line)
    for size in range(BELOW_TOP, BELOW_MIN - 1, -1):
      widths = [[measure_text_cached(font, text, size).x for text, _ in row] for row in rows]
      lefts = [max(line - ink_left(FontWeight.SEMI_BOLD, row[0][0], size), low) for row in rows]  # their first letters' ink on the line
      step = round(size * BELOW_STEP)
      height = step * (len(rows) - 1) + measure_text_cached(font, rows[0][0][0], size).y
      over = max(left + sum(row_widths) for left, row_widths in zip(lefts, widths, strict=True)) - high
      if top + height <= rect.y + rect.height - BELOW_BOTTOM and (over <= 0 or (size == BELOW_MIN and min(lefts) - over >= low)):
        lefts = [left - max(over, 0) for left in lefts]  # at BELOW_MIN as far left as needed only
        break
    else:
      return None
    right = max(left + sum(row_widths) for left, row_widths in zip(lefts, widths, strict=True))
    box = rl.Rectangle(min(lefts), top, right - min(lefts), height)
    if not paint:
      return box
    middle = box.y + box.height / 2
    # KOVA kova_sectionleft_1217: from 32 px down its top would come over the limit display's reason ('CAMERA', within 1 px): it also
    # ends 1 px under that reason's ink (33 and 34 px as before). KOVA: 글씨가 작아지면 그림자 위 끝이 제한 표시 까닭 글 위로 오니 그 잉크 밑 1 px 에서도 끝남.
    reason = ink(limit_x, top - BELOW_GAP - 112 + 72, 136, 30)  # limit_hud.LimitHud.draw_mici: its reason 72 px down, in 30
    radius = min(SHADOW_RADIUS, rect.y + rect.height - TORQUE_TOP - middle, middle - (reason.y + reason.height) - 1)
    rl.draw_circle_gradient(rl.Vector2(box.x + box.width / 2, middle), radius, SHADOW_COLOR, rl.BLANK)
    for index, (row, row_widths, left) in enumerate(zip(rows, widths, lefts, strict=True)):
      for (text, dim), text_width in zip(row, row_widths, strict=True):
        rl.draw_text_ex(font, text, rl.Vector2(left, top + index * step), size, 0, DIM_COLOR if dim else TEXT_COLOR)
        left += text_width
    return box

  def draw_big(self, rect: rl.Rectangle, ui_state) -> None:
    """comma 3/3X: 24 px right of the limit display's box (limit_hud.LimitHud.draw_big: 220 x 204, 24 px right of the set speed box —
    hud_renderer._draw_set_speed: x 60 for 172 wide, y 45, 204 tall), top aligned, 24 px clear of the current speed in the middle
    (hud_renderer._draw_current_speed: Inter Bold 176 centered, '888' the widest) (kova_sectionfix_1214); 20 px under the set speed box
    as before when that does not fit. kova_speedset_1220: only while the set shows (speed_set), kovaNavigation still read."""
    if (pieces := section_pieces(self.section(ui_state))) and (self.speed_set is None or self.speed_set()):
      set_width = 200 if ui_state.is_metric else 172
      x = rect.x + 60 + (172 - set_width) // 2
      right = x + set_width + 24 + 220 + 24
      speed_left = rect.x + rect.width / 2 - measure_text_cached(gui_app.font(FontWeight.BOLD), "888", 176).x / 2 - 24
      if self._stack(right, rect.y + 45, speed_left - right, 204, 44, pieces) is None:
        self._draw(x, rect.y + 45 + 204 + 20, 44, rect.width - x - 40, pieces)

  def draw_mici(self, rect: rl.Rectangle, ui_state, limit, shown: bool = True) -> list[rl.Rectangle]:
    """comma four: 8 px right of the limit display's place (limit_hud.LimitHud.draw_mici: 136 x 112, 8 px right of the set speed number
    in Inter Bold 112 at x 17, at x 9 y 156 when that does not fit), top aligned, on screen (kova_sectionfix_1214); when that does not
    fit, the line under the set speed (MAX at y 109) as before, under the limit display (limit: its LimitHud) when that went under the
    set speed. Returns its box, [] outside a zone: the clock page (render_clock_top) hides the clock only while it overlaps it and puts
    route guidance below it. No box: the set speed's drop shadow behind, the line under the set speed its text only; not shown: read,
    not drawn — the clock page without the set speed number or the limit display (kova_sectionfix_1214_p2). kova_up10_1215 6부: nothing
    drawn (the same box returned) while the personality popup (popup_ink) is over it. kova_sectionbig_1217: first in two larger lines
    under the limit display's place (_below, from its left line: kova_sectionleft_1217), right of it as above only when that does not fit."""
    # KOVA kova_speedset_1220: and only while the set shows (speed_set). KOVA: 묶음이 켜진 동안만.
    if (pieces := section_pieces(self.section(ui_state), short=True)) and shown and (self.speed_set is None or self.speed_set()):
      # KOVA kova_egpufix_1218 (janpoo 12/18 13:26:40 '구간 평균속도·남은 거리는 제한 속도 밑에', 18:40:10): no target piece on the comma four
      # — with route guidance on as before (its old place, fbecb7e73). KOVA: 목표 조각 뺌(길 안내 켜진 동안은 그대로).
      if not (ui_state.navigation_enabled and ui_state.nav_destination_set):
        pieces = [piece for piece in pieces if not piece[0].startswith(TARGET_PIECE)]
      # KOVA kova_teslasetnum_1219: the number the set speed draws (a Tesla with TACC on: the TACC number). KOVA: 화면 설정 숫자와 같은 숫자
      set_kph = set_speed_kph(ui_state.sm['carState'], getattr(ui_state, "CP", None))
      set_text = str(round(set_kph * (1.0 if ui_state.is_metric else 0.621371))) if 0 < set_kph < 255 else "–"
      x, y = rect.x + 17 + measure_text_cached(gui_app.font(FontWeight.DISPLAY), set_text, 112).x + 8, rect.y + 6
      under = x + 136 > rect.x + rect.width
      if under:
        x, y = rect.x + 9, rect.y + 156
      left = x + 136 + 8
      # kova_sectionfix_1214_p2: shadow True, boxed False (no box). KOVA: 까만 상자 없이 — 쌓으면 그림자, 물러선 한 줄은 글만.
      stack = (left, y, rect.x + rect.width - RIGHT_MARGIN - left, min(112, rect.y + rect.height - y), 28, pieces, True)

      def line(paint: bool = True) -> rl.Rectangle:  # the line under the set speed when the stack does not fit (as before)
        top = rect.y + (156 + 112 if under and limit.shown(ui_state) is not None else 150)
        return self._draw(rect.x + 9, top, 28, rect.width - 18, pieces, False, paint)
      # KOVA kova_sectionbig_1217 (janpoo 12/17 12:26:06): under the limit display's place first (not when it went under the set speed).
      # KOVA: 제한 표시 자리 밑 두 줄 먼저(제한 표시가 설정 속도 밑으로 갔으면 안 함), 안 맞으면 예전 자리.
      # kova_sectionmerge_1217: nor while route guidance is on (the clock page draws it 8 px under our box, its ink then over the two lines;
      # the comma's NAVIGATION_OFF keeps it off). KOVA: 길 안내가 켜진 동안은 예전 자리(콤마는 NAVIGATION_OFF 라 안 생김).
      route = ui_state.navigation_enabled and ui_state.nav_destination_set
      below = None if under or route else (x, y + 112 + BELOW_GAP, rect, pieces)

      def place(paint: bool = True) -> rl.Rectangle:  # kova_sectionleft_1217: what the limit display draws, whether 'MAX' can show
        box = self._below(*below, paint, limit.shown(ui_state), 0 < set_kph < 255) if below is not None else None
        box = self._stack(*stack, paint) if box is None else box
        return line(paint) if box is None else box
      # KOVA kova_up10_1215 6부 (janpoo 12/16 16:40:36 '1. B'): while the popup is drawn, its place first, drawn unless the popup is over it.
      # KOVA: 성향 글이 그려지는 동안엔 자리를 먼저 재고, 그 위에 있으면 안 그림.
      popup = self.popup_ink(rect) if self.popup_ink is not None else []
      if popup:
        box = place(False)
        if any(overlaps(over, box) for over in popup):
          return [box]
      return [place()]
    return []
