"""구간 표시 ⓕ·까만 상자 (kova_sectionfix_1214_p2, janpoo 12/14 05:27:32 글 1581769565011185787 'f. 그냥 목표속도 제한 속도가 보일 때
같이 보여주면되 / 그리고 까만색 카드배경은 다른 것과 마찬가지로 없애줘. / 그리고 나서 올려').

f. On the comma four clock page the section block is drawn only in a frame that draws the set speed number (2.5 s after a change, or
   while the limit display shows, until its alpha falls under 1e-2) or the limit display, at the place, size and stacking of 870939cf7;
   in any other frame nothing is drawn and no box goes back, so the clock hides only while it overlaps the set speed or the limit
   display (12/11). kovaNavigation is still read every frame (no stale queue when it shows again). The driving page draws it all
   through the zone as before (e. A).
Box: the comma four block has no black box — the set speed's drop shadow (its 162 px circle, black half alpha to blank) behind the
   stacked pieces at their center, as the limit display (12/11 12:24:48); the line under the set speed (narrow screen) its text only.
   Its text calls are those of 870939cf7. The comma 3/3X keeps its box (its set speed and limit boxes are boxes): its calls are those
   of 870939cf7. Outside a zone every call is that of 8d39107d7.
Drawn headless with the real widgets, as test_section_fix_1214.
kova_sectionmerge_1217 (janpoo 12/17 13:54:33 'master-jh에 머지'): the comma four's reference drawing is now that of 0cc2adcc7 — the two
   lines under the limit display janpoo approved (kova_sectionbig_1217, kova_sectionleft_1217), recorded in fixtures/
   section_two_lines_0cc2adcc7.json; the tests keep their names and meaning (no box, one shadow, its place and text as the reference).
KOVA: ⓕ 시계 화면 구간 표시 = 설정 속도 숫자·제한 표시가 그려지는 장에만(받기는 장마다) · 운전 화면은 구간 동안 늘 · 콤마 four 까만 상자 0
(그림자 하나, 글 부름 870939cf7 그대로) · 콤마 3X·구간 밖 부름 그대로.
"""
import json
from pathlib import Path
from types import SimpleNamespace

import pytest

import raylib_nb as rl

from openpilot.kovapilot.display import section_hud
from openpilot.kovapilot.display.limit_hud import ink
from openpilot.kovapilot.display.screen_mode import SCREEN_MODE_CLOCK, SCREEN_MODE_DRIVING
from openpilot.kovapilot.display.section_hud import BELOW_GAP, BOX_COLOR, DIM_COLOR, MIN_SIZE, RIGHT_MARGIN, TEXT_COLOR, _split_widest, section_pieces
from openpilot.kovapilot.longitudinal import limit_display as ld
from openpilot.kovapilot.tests.test_clock_view import ALERTS, app, sm  # noqa: F401 (the fixtures)
from openpilot.kovapilot.tests.test_limit_display_clock_1211 import H, RECT, page  # noqa: F401 (the fixture)
from openpilot.kovapilot.tests.test_section_fix_1214 import OK, SCENES, Navigation, headless, plain, spy_boxes
from openpilot.selfdrive.ui.mici.onroad import SIDE_PANEL_WIDTH
from openpilot.selfdrive.ui.mici.onroad.hud_renderer import FONT_SIZES, KM_TO_MILE
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached

NAMES = ("draw_rectangle_rounded", "draw_circle_gradient", "draw_text_ex")
SHADOW = (81, (0, 0, 0, 127), (0, 0, 0, 0))  # radius, inner and outer color of the set speed's drop shadow
# KOVA kova_sectionmerge_1217: 0cc2adcc7's comma four drawing as these tests record it (plain(), NAMES): '<scene>/<set kph>/<wide|narrow>'
# -> its box and its calls (kova_sectionmerge_1217 s/gen_ref_merge2.py). KOVA: 기준 그림 = 0cc2adcc7 두 줄(장푸님 승인) 그린 부름 기록.
# KOVA kova_egpufix_1218 (janpoo 12/18 18:40:10 승인): the reference is now this commit's drawing — one line under the limit display, no
# target, its right end at x 489 — recorded the same way in fixtures/section_one_line_egpufix_1218.json (the 0cc2adcc7 file kept).
REF = json.loads((Path(__file__).with_name("fixtures") / "section_one_line_egpufix_1218.json").read_text(encoding="utf-8"))
# KOVA kova_seclimit_1221 (janpoo 12/21 19:54:53 'B', 21:04:01 '1. A'): in a zone without a target the limit display now draws '110 SECTION',
# so the line starts at its left ink line (1.70-1.75 px left of the 'CAMERA' stand-in's, a size 1 px larger where that fits) — REF
# recorded again the same way (gen_ref9.py, no entry where nothing is drawn now) for the 20 keys these tests read:
# test_box_comma_four_none_one_shadow_its_text_as_870939cf7 <scene>/80,105,115/wide,narrow,
# test_f_clock_page_block_with_the_set_speed_after_a_change_at_its_place ok/80,105,115/wide and
# test_f_driving_page_block_all_through_the_zone_as_870939cf7_without_its_box ok/100,90/wide;
# 8 of them moved (unknown/105/wide also 31 -> 32 px), the 18 keys no test reads byte for byte as before.
# KOVA: 구간 안 목표 없음 = '110 SECTION' 왼쪽 선(1.70~1.75 px 왼쪽·맞으면 1 px 큼) → 시험이 읽는 키 20개만 다시 기록(8개 바뀜), 나머지 18개 그대로.


def jsonable(value):
  """a plain() value as REF has it (lists for tuples)"""
  return json.loads(json.dumps(value))


class Old870939cf7(section_hud.SectionHud):
  """SectionHud's drawing of 870939cf7 (before this change), copied as it was: the black box on both screens."""

  def _draw(self, x, y, size, max_width, pieces):
    font = gui_app.font(FontWeight.SEMI_BOLD)
    width = sum(measure_text_cached(font, text, int(size)).x for text, _ in pieces)
    if width > max_width:  # smaller rather than cut
      size *= max_width / width
    size = int(size)
    widths = [measure_text_cached(font, text, size).x for text, _ in pieces]
    height = measure_text_cached(font, pieces[0][0], size).y
    pad = size * 0.3
    box = rl.Rectangle(x, y, sum(widths) + 2 * pad, height + pad)
    rl.draw_rectangle_rounded(box, 0.4, 8, BOX_COLOR)
    left = x + pad
    for (text, dim), text_width in zip(pieces, widths, strict=True):
      rl.draw_text_ex(font, text, rl.Vector2(left, y + pad / 2), size, 0, DIM_COLOR if dim else TEXT_COLOR)
      left += text_width
    return box

  def _stack(self, x, y, width, height, top_size, pieces):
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
    rl.draw_rectangle_rounded(box, 0.4 / len(stack), 8, BOX_COLOR)
    for index, (text, dim) in enumerate(stack):
      rl.draw_text_ex(font, text, rl.Vector2(x + pad, y + pad / 2 + index * line_height), size, 0, DIM_COLOR if dim else TEXT_COLOR)
    return box

  def draw_big(self, rect, ui_state):
    if pieces := section_pieces(self.section(ui_state)):
      set_width = 200 if ui_state.is_metric else 172
      x = rect.x + 60 + (172 - set_width) // 2
      right = x + set_width + 24 + 220 + 24
      speed_left = rect.x + rect.width / 2 - measure_text_cached(gui_app.font(FontWeight.BOLD), "888", 176).x / 2 - 24
      if self._stack(right, rect.y + 45, speed_left - right, 204, 44, pieces) is None:
        self._draw(x, rect.y + 45 + 204 + 20, 44, rect.width - x - 40, pieces)

  def draw_mici(self, rect, ui_state, limit):
    if pieces := section_pieces(self.section(ui_state), short=True):
      set_kph = ui_state.sm['carState'].vCruiseCluster
      set_text = str(round(set_kph * (1.0 if ui_state.is_metric else 0.621371))) if 0 < set_kph < 255 else "–"
      x, y = rect.x + 17 + measure_text_cached(gui_app.font(FontWeight.DISPLAY), set_text, 112).x + 8, rect.y + 6
      under = x + 136 > rect.x + rect.width
      if under:
        x, y = rect.x + 9, rect.y + 156
      left = x + 136 + 8
      box = self._stack(left, y, rect.x + rect.width - RIGHT_MARGIN - left, min(112, rect.y + rect.height - y), 28, pieces)
      if box is None:
        box = self._draw(rect.x + 9, rect.y + (156 + 112 if under and limit.shown(ui_state) is not None else 150), 28, rect.width - 18, pieces)
      return [box]
    return []


def old_render_clock_top(hud, rect):
  """mici HudRenderer.render_clock_top of 8d39107d7 (before the section block on the clock page), copied as it was."""
  hud._update_state()
  boxes = []
  if hud.is_cruise_set:
    hud._draw_set_speed(rect)
    if hud._set_speed_alpha >= 1e-2:  # the number and MAX where _draw_set_speed puts them
      text = str(round(hud.set_speed * (1.0 if ui_state.is_metric else KM_TO_MILE)))
      boxes = [ink(rect.x + 17, rect.y - 4, measure_text_cached(hud._font_display, text, FONT_SIZES.set_speed).x, FONT_SIZES.set_speed),
               ink(rect.x + 25, rect.y + 109, measure_text_cached(hud._font_semi_bold, tr("MAX"), FONT_SIZES.max_speed).x, FONT_SIZES.max_speed)]
  return boxes + (hud._kova_limit.draw_mici(rect, ui_state) if hud._can_draw_top_icons else [])


class Counting(Navigation):
  """Navigation that counts its reads (SubMaster.update)"""
  def __init__(self, record=None):
    super().__init__()
    self.record, self.reads = record, 0

  def update(self, timeout=0):
    self.reads += 1


def zone(page, view=None, record=OK):  # noqa: F811
  """the view's section block reads record (a kovaNavigation.sectionAverage), its reads counted"""
  navigation = Counting(record)
  (view or page.view)._hud_renderer._kova_section.sm = navigation
  return navigation


def settle(page, frames=80):  # noqa: F811
  for _ in range(frames):  # the set speed shown after engaging is gone
    page.frame()


def returns(monkeypatch, hud):
  """what render_clock_top gave back, frame by frame"""
  got, real = [], hud.render_clock_top
  monkeypatch.setattr(hud, "render_clock_top", lambda rect: got.append(real(rect)) or got[-1])
  return got


def recording(monkeypatch):
  """the raylib calls of NAMES (name, plain args) from now on"""
  calls = []
  for name in NAMES:
    real = getattr(rl, name)
    monkeypatch.setattr(rl, name, lambda *args, real=real, name=name: calls.append((name, tuple(map(plain, args)))) or real(*args))
  return calls


def calls_of(app, monkeypatch, draw):  # noqa: F811
  """the raylib calls of NAMES while draw() runs in a new frame, and what it returned"""
  with monkeypatch.context() as patch:
    calls = recording(patch)
    next(app)
    returned = draw()
  return calls, returned


def section_calls(monkeypatch, view, calls):
  """per call of the view's section block drawing: the raylib calls inside it and its boxes"""
  made, section = [], view._hud_renderer._kova_section
  real = section.draw_mici

  def draw(*args):
    start = len(calls)
    boxes = real(*args)
    made.append((calls[start:], boxes))
    return boxes
  monkeypatch.setattr(section, "draw_mici", draw)
  return made


def center(box):
  return pytest.approx((box[0] + box[2] / 2, box[1] + box[3] / 2), abs=1e-3)


# ---- f: the clock page only with the set speed number or the limit display ---------------------------------------------------------
@headless
def test_f_clock_page_no_block_without_the_set_speed_or_the_limit_display(page, monkeypatch):  # noqa: F811
  navigation = zone(page)
  settle(page)
  drawn, got = spy_boxes(monkeypatch), returns(monkeypatch, page.view._hud_renderer)
  reads, frames = navigation.reads, []
  for _ in range(20):
    page.frame()
    frames.append(gui_app.frame)
  # KOVA kova_speedset_1220 B (janpoo 12/20 17:53:41 '추천대로'): in a zone the set speed number all through it (2.5 s after a change
  # before) — so the block in every frame with it, given back after the number and MAX; they meet the clock on this screen: hidden
  # (no block and nothing given back before, the clock every frame). Without the set speed number in a zone now only with the cruise
  # off or disengaged: none of the three (test_speed_set_1220). KOVA: B 구간 안 = 설정 속도 숫자 늘 → 시계 화면 구간 줄도 장마다(겹쳐 시계 숨음).
  # KOVA kova_seclimit_1221 (janpoo 12/21 19:54:53 글 1584524556691963978 'B'): and the limit display's number and reason ('110 SECTION') given back
  # before the block: 5 (3 before). KOVA: 구간 안 = 제한 칸 둘도 줌(옛 기대: 숫자·MAX·구간 줄 3).
  assert len(drawn) == 20 and all(len(top) == 5 and plain(top[-1]) == box for top, (_, box) in zip(got, drawn, strict=True))
  assert not set(frames) & set(page.glyphs)  # the clock hidden while they are over it
  assert navigation.reads - reads == 20  # kovaNavigation still read every frame


@headless
@pytest.mark.parametrize("set_kph", [80.0, 105.0, 115.0])
def test_f_clock_page_block_with_the_set_speed_after_a_change_at_its_place(page, monkeypatch, set_kph):  # noqa: F811
  zone(page)
  settle(page)
  hud = page.view._hud_renderer
  drawn, got = spy_boxes(monkeypatch), returns(monkeypatch, hud)
  page.feed.set_kph = set_kph  # the driver changes the set speed
  page.frame()  # its own frame: 0 s since the change, not shown
  # KOVA kova_speedset_1220 B (janpoo 12/20 17:53:41 '추천대로'): in a zone the set speed number all through it — shown in this frame too,
  # the block with it at the new number's place (nothing in this frame before). KOVA: B 구간 안 = 바꾼 그 장에도 설정 속도·구간 줄(새 숫자 자리).
  # KOVA kova_seclimit_1221 (janpoo 12/21 19:54:53 글 1584524556691963978 'B'): and the limit display's number and reason ('110 SECTION') given back
  # before the block: 5 (3 before). KOVA: 구간 안 = 제한 칸 둘도 줌(옛 기대: 숫자·MAX·구간 줄 3).
  assert len(drawn) == 1 and list(drawn[0][1]) == REF[f"ok/{set_kph:.0f}/wide"]["box"] and len(got[-1]) == 5
  page.frame()
  assert hud._set_speed_alpha >= 1e-2 and len(drawn) == 2 and drawn[-1][0] == SCREEN_MODE_CLOCK  # with the set speed number
  assert list(drawn[-1][1]) == REF[f"ok/{set_kph:.0f}/wide"]["box"]  # kova_sectionmerge_1217: at the place and size of 0cc2adcc7 (870939cf7 before)
  assert len(got[-1]) == 5 and plain(got[-1][-1]) == drawn[-1][1]  # given back after the set speed number, MAX and the limit display


@headless
@pytest.mark.parametrize("set_kph", [100.0, 0.0], ids=["set_speed", "cruise_off"])
def test_f_clock_page_block_with_the_limit_display(page, monkeypatch, set_kph):  # noqa: F811
  page.feed.set_kph = set_kph  # cruise off: no set speed number, the limit display alone
  zone(page)
  settle(page)
  drawn, got = spy_boxes(monkeypatch), returns(monkeypatch, page.view._hud_renderer)
  page.feed.limit = (30, ld.CAMERA)
  for _ in range(60):  # 3 s, past the 2.5 s of a set speed change
    page.frame()
  if set_kph == 0.0:  # KOVA kova_speedset_1220 (janpoo 12/20 17:53:41 '추천대로', B): the cruise off — none of the three, nothing given back
    assert drawn == [] and got == [[]] * 60  # KOVA: 크루즈 끔 = 셋 다 안 그림(옛 기대: 제한 표시와 구간 줄만)
    return
  assert len(drawn) == 60 and all(plain(top[-1]) == box for top, (_, box) in zip(got, drawn, strict=True))  # every frame, given back last


@headless
def test_f_clock_page_block_goes_with_the_set_speed_number(page, monkeypatch):  # noqa: F811
  zone(page)
  settle(page)
  drawn, hud = spy_boxes(monkeypatch), page.view._hud_renderer
  page.feed.set_kph = 90.0
  frames = []
  for _ in range(80):
    count = len(drawn)
    page.frame()
    frames.append((hud._set_speed_alpha >= 1e-2, len(drawn) - count))
  assert all(blocks == int(number) for number, blocks in frames)  # the block in every frame of the set speed number, in no other
  last = max(index for index, (number, _) in enumerate(frames) if number)
  # KOVA kova_speedset_1220 B (janpoo 12/20 17:53:41 '추천대로'): in a zone the set speed number all through it (2.5 s after the change and
  # its fade before, the block going with it), the block in every frame with it; going when the set goes off: test_speed_set_1220_layout.
  # KOVA: B 구간 안 = 숫자·구간 줄 80장 내내(옛 기대: 2.5초 뒤 숫자와 같이 사라짐).
  assert last == 79 and frames == [(True, 1)] * 80


@headless
@pytest.mark.parametrize("kind", sorted(ALERTS))
def test_f_clock_page_nothing_under_an_alert(page, monkeypatch, kind):  # noqa: F811
  zone(page)
  settle(page)
  drawn = spy_boxes(monkeypatch)
  page.feed.limit, page.feed.set_kph, page.feed.alert = (30, ld.CAMERA), 90.0, ALERTS[kind]
  for _ in range(15):  # the set speed fades out (0.1 s filter) as on the driving page
    page.frame()
  count = len(drawn)
  for _ in range(20):
    page.frame()
  assert len(drawn) == count  # no block under an alert, though the limit display and a set speed change


@headless
def test_f_driving_page_block_all_through_the_zone_as_870939cf7_without_its_box(page, monkeypatch):  # noqa: F811
  # kova_sectionmerge_1217 (the name kept): as 0cc2adcc7's drawing (REF) — 870939cf7's drawn in a second view beside it before
  ui_state.screen_mode = SCREEN_MODE_DRIVING
  zone(page)
  calls = recording(monkeypatch)
  mine, sets = section_calls(monkeypatch, page.view, calls), []
  for frame in range(160):  # the set speed after engaging (2.5 s), then not, a change at 4 s, then not
    page.feed.set_kph = 100.0 if frame < 80 else 90.0
    sets.append(page.feed.set_kph)
    page.frame()
  assert len(mine) == 160
  for (new_calls, new_boxes), set_kph in zip(mine, sets, strict=True):
    box, ref = plain(new_boxes[0]), REF[f"ok/{set_kph:.0f}/wide"]
    assert list(box) == ref["box"]  # every frame, the place of 0cc2adcc7
    texts = [call for call in new_calls if call[0] == "draw_text_ex"]
    assert texts and jsonable(new_calls) == ref["calls"]  # its text and its shadow as 0cc2adcc7
    (name, args), = [call for call in new_calls if call[0] != "draw_text_ex"]
    # no box: the shadow at its center, no larger than the set speed's (kova_sectionbig_1217: over the torque bar)
    assert name == "draw_circle_gradient" and args[0] == center(box) and args[1] <= SHADOW[0] and args[2:] == SHADOW[1:]


# ---- the black box: none on the comma four, the comma 3/3X as before ---------------------------------------------------------------
@headless
@pytest.mark.parametrize("scene", ["ok", "cannot_meet", "unknown"])
def test_box_comma_four_none_one_shadow_its_text_as_870939cf7(app, page, monkeypatch, scene):  # noqa: F811
  zone(page, record=SCENES[scene])
  hud = page.view._hud_renderer
  # kova_sectionmerge_1217 (the name kept): the reference is 0cc2adcc7's drawing (REF — 870939cf7's with its box before); narrow 290 px:
  # no room for the two lines under the limit display (400 before: room now), so right of it or the line under the set speed; wide: the
  # content rect after a frame (an empty rect before it)
  narrow = rl.Rectangle(SIDE_PANEL_WIDTH, 0, 290, H)
  kinds = set()
  for set_kph in (80.0, 105.0, 115.0, 0.0):  # 0: cruise off, '–'
    page.feed.set_kph = set_kph
    page.frame()
    for where, rect in (("wide", page.view._content_rect), ("narrow", narrow)):
      new_calls, new_boxes = calls_of(app, monkeypatch, lambda rect=rect: hud._kova_section.draw_mici(rect, ui_state, hud._kova_limit))
      if set_kph == 0.0:  # KOVA kova_speedset_1220 (janpoo 12/20 17:53:41 '추천대로', B): the cruise off — none of the three, no call
        assert new_calls == [] and new_boxes == []  # KOVA: 크루즈 끔 = 안 그림(옛 기대: REF 의 대시 숫자 자리 그림)
        continue
      ref = REF[f"{scene}/{set_kph:.0f}/{where}"]
      box = plain(new_boxes[0])
      assert list(box) == ref["box"]
      texts = [call for call in new_calls if call[0] == "draw_text_ex"]
      assert texts and jsonable(new_calls) == ref["calls"]  # its text and its shadow (or none) as 0cc2adcc7
      shadows = [args for name, args in new_calls if name == "draw_circle_gradient"]
      assert not [call for call in new_calls if call[0] == "draw_rectangle_rounded"]  # no box
      if box[:2] == (rect.x + 9, rect.y + 150):  # the line under the set speed: its text only
        kinds.add("line")
        assert shadows == []
      elif box[1] == rect.y + 6 + 112 + BELOW_GAP:  # kova_sectionmerge_1217: two lines under the limit display's place, its shadow
        kinds.add("below")  # at their center no larger than the set speed's (kova_sectionbig_1217: over the torque bar), behind them
        assert len(shadows) == 1 and shadows[0][0] == center(box) and shadows[0][1] <= SHADOW[0] and shadows[0][2:] == SHADOW[1:]
        assert new_calls[0][0] == "draw_circle_gradient"
      else:  # stacked right of the limit display's place: the set speed's shadow at its center, behind its text
        kinds.add("stacked")
        assert len(shadows) == 1 and shadows[0][0] == center(box) and shadows[0][1:] == SHADOW and new_calls[0][0] == "draw_circle_gradient"
  # KOVA kova_speedset_1220 B: 'line' came from the cruise off (its dash, narrow) — none drawn now; the line under the set speed with the cruise
  # set (its text only): test_speed_set_1220_layout. KOVA: '밑 한 줄'은 크루즈 끔에서만 나왔음(이제 안 그림) → 크루즈 켬 장면은 새 시험.
  assert kinds == ({"below", "stacked"} if scene == "ok" else kinds | {"below", "stacked"})


@headless
@pytest.mark.parametrize("scene", ["ok", "cannot_meet", "unknown"])
def test_box_comma_3x_calls_as_870939cf7(app, monkeypatch, scene):  # noqa: F811
  new, old = section_hud.SectionHud(), Old870939cf7()
  new.sm = old.sm = Navigation()
  new.sm.record = SCENES[scene]
  places = set()
  for metric in (True, False):
    state = SimpleNamespace(started=True, is_metric=metric)
    for width in (2160, 1400):  # 1400: no room right of the limit box, under the set speed box as before
      rect = rl.Rectangle(0, 0, width, 1080)
      new_calls, _ = calls_of(app, monkeypatch, lambda rect=rect, state=state: new.draw_big(rect, state))
      old_calls, _ = calls_of(app, monkeypatch, lambda rect=rect, state=state: old.draw_big(rect, state))
      assert new_calls == old_calls  # the box and the text of 870939cf7
      (name, args), = [call for call in new_calls if call[0] != "draw_text_ex"]
      assert name == "draw_rectangle_rounded" and args[3] == (BOX_COLOR.r, BOX_COLOR.g, BOX_COLOR.b, BOX_COLOR.a)
      places.add(args[0][1])
  assert places == {45, 45 + 204 + 20}  # right of the limit box, and under the set speed box


# ---- outside a zone: the calls of 8d39107d7 ------------------------------------------------------------------------------------
@headless
@pytest.mark.parametrize("record", [None, {**OK, "active": False}], ids=["none", "not_in_a_zone"])
def test_outside_a_zone_every_call_as_8d39107d7(page, monkeypatch, record):  # noqa: F811
  new, old = page.view, page.new_view()
  for view in (new, old):
    zone(page, view, record)
  old_hud, got_old = old._hud_renderer, []
  got_new = returns(monkeypatch, new._hud_renderer)
  monkeypatch.setattr(old_hud, "render_clock_top", lambda rect: got_old.append(old_render_clock_top(old_hud, rect)) or got_old[-1])
  monkeypatch.setattr(old_hud._kova_section, "draw_mici", lambda *a: [])  # 8d39107d7 on the driving page outside a zone: nothing drawn
  calls = recording(monkeypatch)
  made = section_calls(monkeypatch, new, calls)
  steps = [((0, ld.NONE), 100.0)] * 60 + [((0, ld.NONE), 90.0)] * 70 + [((30, ld.CAMERA), 90.0)] * 50 + [((0, ld.NONE), 90.0)] * 30
  for mode in (SCREEN_MODE_CLOCK, SCREEN_MODE_DRIVING):
    ui_state.screen_mode = mode
    for limit, set_kph in steps:
      page.feed.limit, page.feed.set_kph = limit, set_kph
      calls.clear()
      page.frame()
      frame = list(calls)
      calls.clear()
      old.render(RECT)
      assert frame == calls  # every call of the frame, the set speed, its shadow and the limit display included
  assert len(got_new) == len(got_old) == len(steps)
  assert [[plain(box) for box in top] for top in got_new] == [[plain(box) for box in top] for top in got_old]
  assert any(got_new) and not any(top for top in got_new if len(top) not in (2, 4) and top)  # the set speed and the limit display only
  assert len(made) == 2 * len(steps) and not any(inside or boxes for inside, boxes in made)  # the section block: no call, no box
  old.close()
