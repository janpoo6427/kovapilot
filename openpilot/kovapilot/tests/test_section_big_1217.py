"""구간단속 표시를 제한 속도 표시 밑에 크게 (kova_sectionbig_1217, janpoo 12/17 12:26:06 글 1582962064681607242 'c4 화면에 제한속도 우측에
구간 단속인 경우 평균속도와 거리 남은 시간을 작게 보여주는데 글씨 크기가 너무 작아. 제한속도 표시 아래에 글자 크기를 키워서 넣으면 좋겠어').

The comma four (mici) draws the section pieces in two lines under the limit display's place — 'AVG 101 • 0.9 km', then the target
(dim) or "CAN'T MEET" — each line centered under it (kova_sectionleft_1217, janpoo 12/17 12:53:06: from its left ink line instead),
larger than before (BELOW_MIN 26 px at least, 18 to 28 px before), the same
place with or without the limit display and on the driving and the clock page, clear of 'MAX', the torque bar and the recording dot
(their pixels as without the section, the shadow included); nothing under an alert or outside a zone; right of the limit display's
place as before only when two lines do not fit. The comma 3/3X is as it was. Drawn headless with the real widgets, as
test_section_fix_1214. KOVA: 콤마 four 구간 표시 = 제한 표시 밑 두 줄(제한 표시 왼쪽 선 맞춤, 26 px 이상), 'MAX'·토크 막대·빨간 점과 안 겹침.
"""
import os

import numpy as np
import pytest

import raylib_nb as rl

from openpilot.kovapilot.display import section_hud
from openpilot.kovapilot.display.screen_mode import SCREEN_MODE_CLOCK, SCREEN_MODE_DRIVING
from openpilot.kovapilot.display.section_hud import BELOW_BOTTOM, BELOW_GAP, BELOW_LEFT, BELOW_MIN, BELOW_RIGHT, TORQUE_TOP, section_pieces
from openpilot.kovapilot.longitudinal import limit_display as ld
from openpilot.kovapilot.tests.test_clock_view import ALERTS, app, sm  # noqa: F401 (the fixtures)
from openpilot.kovapilot.tests.test_limit_display_clock_1211 import H, RECT, page  # noqa: F401 (the fixture)
from openpilot.kovapilot.tests.test_section_average_1213 import reader
from openpilot.kovapilot.tests.test_section_fix_1214 import OK, SCENES, limit_place, lines, recorded
from openpilot.selfdrive.ui.mici.onroad import SIDE_PANEL_WIDTH
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached

headless = pytest.mark.skipif(os.environ.get("RAYLIB_BACKEND") != "headless", reason="draws with the headless raylib backend")
SETS = [80.0, 100.0, 105.0, 110.0, 115.0, 120.0, 145.0, 0.0]
# kova_egpufix_1218: no target line (one line), "CAN'T MEET" a second line only when it cannot be met; the right end at BELOW_RIGHT (x 489)
ROWS = {"ok": [["AVG 101", " • 0.9 km"]], "cannot_meet": [["AVG 101", " • 0.9 km"], ["CAN'T MEET"]],
        "start_unknown": [["AVG 101", " • 0.9 km"]], "unknown": [["SECTION 110"]]}


def spy_below(monkeypatch):
  """(screen mode, box) of every two lines drawn under the limit display's place"""
  drawn = []
  real = section_hud.SectionHud._below

  def below(self, *args):
    box = real(self, *args)
    if box is not None and (len(args) < 5 or args[4]):
      drawn.append((ui_state.screen_mode, (box.x, box.y, box.width, box.height)))
    return box
  monkeypatch.setattr(section_hud.SectionHud, "_below", below)
  return drawn


def settle(page, record, set_kph=110.0, limit=(30, ld.CAMERA)):  # noqa: F811
  page.feed.set_kph, page.feed.limit = set_kph, limit
  lines(page).record = record
  for _ in range(80):
    page.frame()


@headless
@pytest.mark.parametrize("set_kph", SETS, ids=[str(int(s)) for s in SETS])
@pytest.mark.parametrize("scene", sorted(SCENES))
def test_two_larger_lines_left_aligned_under_the_limit_displays_place(app, page, monkeypatch, scene, set_kph):  # noqa: F811
  settle(page, SCENES[scene], set_kph)
  hud, rect = page.view._hud_renderer, page.view._content_rect
  calls, returned = recorded(app, monkeypatch, lambda: hud._kova_section.draw_mici(rect, ui_state, hud._kova_limit))
  texts = [args for name, args in calls if name == "draw_text_ex"]
  if not 0 < set_kph < 255:  # KOVA kova_speedset_1220 (janpoo 12/20 17:53:41 '추천대로', B): the cruise off — none of the three, no lines
    assert texts == [] and returned == []  # KOVA: 크루즈 끔 = 셋 다 안 그림(옛 기대: 제한 왼쪽 선부터 두 줄)
    return
  rows = ROWS[scene]
  assert [args[1] for args in texts] == [text for row in rows for text in row]  # the pieces as they were, two lines
  sizes = {args[3] for args in texts}
  assert len(sizes) == 1
  size = sizes.pop()
  assert size >= BELOW_MIN  # 26 px at least (kova_sectionleft_1217: from the limit display's left line, not always over the 28 px of before)
  tops = sorted({args[2][1] for args in texts})
  assert len(tops) == len(rows) and tops[0] == pytest.approx(limit_place(rect, set_kph)[1] + 112 + BELOW_GAP)
  x, _ = limit_place(rect, set_kph)
  box = returned[0]
  assert box.y == tops[0] and box.x + box.width <= rect.x + rect.width - BELOW_RIGHT + 1e-3
  assert box.y + box.height <= rect.y + rect.height - BELOW_BOTTOM + 1e-3
  font = gui_app.font(FontWeight.SEMI_BOLD)
  line = section_hud.limit_left(x, hud._kova_limit.shown(ui_state))  # kova_sectionleft_1217: the limit display's left ink line
  # kova_sectionleft_1217: clear of 'MAX' (BELOW_LEFT) while the cruise is set; with it off ('MAX' not drawn) on that line within 1 px
  assert box.x >= rect.x + BELOW_LEFT - 1e-3 if 0 < set_kph < 255 else abs(box.x - line) <= 1
  for row in rows:  # each line's first letter's ink on that line (at BELOW_MIN moved left only as far as the right margin needs)
    row_texts = [args for args in texts if args[1] in row]
    ink = row_texts[0][2][0] + section_hud.ink_left(FontWeight.SEMI_BOLD, row_texts[0][1], size)
    width = sum(measure_text_cached(font, args[1], size).x for args in row_texts)
    if 0 < set_kph < 255:
      assert ink == pytest.approx(line) or (size == BELOW_MIN and ink < line and box.x + box.width == pytest.approx(rect.x + rect.width - BELOW_RIGHT))
    else:  # kova_sectionleft_1217, the cruise off: from that line within 1 px (not past it, its first letter's ink right of it by its bearing)
      assert abs(row_texts[0][2][0] - line) <= 1
    assert row_texts[0][2][0] + width <= box.x + box.width + 1e-3
  dims = [args[5][3] == section_hud.DIM_COLOR.a for args in texts]
  assert dims == [dim for text, dim in section_pieces(reader(SCENES[scene]), short=True) if not text.startswith(section_hud.TARGET_PIECE)]
  if set_kph in (100.0, 110.0, 120.0) and scene != "unknown":  # the usual three-digit set speeds (34 px centered, 19 to 22 px before)
    # kova_sectionleft_1217: the largest that fits — BELOW_TOP, or one size up from that line goes past the right margin
    up = size + 1
    rights = [line - section_hud.ink_left(FontWeight.SEMI_BOLD, row[0], up) + sum(measure_text_cached(font, text, up).x for text in row) for row in rows]
    assert size == section_hud.BELOW_TOP or max(rights) > rect.x + rect.width - BELOW_RIGHT


@headless
@pytest.mark.parametrize("scene", sorted(SCENES))
def test_the_same_place_with_or_without_the_limit_display_on_both_pages(page, monkeypatch, scene):  # noqa: F811
  drawn = spy_below(monkeypatch)
  driving = page.new_view()
  for view in (page.view, driving):
    lines(page, view).record = SCENES[scene]
  page.feed.set_kph = 110.0
  boxes = {}
  for limit in ((0, ld.NONE), (30, ld.CAMERA)):
    page.feed.limit = limit
    for _ in range(80):
      ui_state.screen_mode = SCREEN_MODE_CLOCK
      count = len(drawn)
      page.frame()
      on_clock = drawn[count:]
      ui_state.screen_mode = SCREEN_MODE_DRIVING
      driving.render(RECT)
    on_driving = [box for mode, box in drawn if mode == SCREEN_MODE_DRIVING][-1]
    # KOVA kova_speedset_1220 B (janpoo 12/20 17:53:41 '추천대로'): in a zone the set speed number all through it, so the clock page
    # draws the block with or without the limit display (kova_sectionfix_1214_p2: with the set speed number) — only with it before.
    # KOVA: B 구간 안 = 설정 속도 숫자 늘 → 시계 화면도 제한 표시 있든 없든 같은 자리에 구간 줄(옛 기대: 제한 표시 있을 때만).
    assert on_clock == [(SCREEN_MODE_CLOCK, on_driving)]
    boxes[limit] = on_driving
  # KOVA kova_seclimit_1221 (janpoo 12/21 19:54:53 글 1584524556691963978 'B'): without a target the limit display shows the zone's
  # limit ('110 SECTION'), so each case's lines start at what it draws — its left ink line (kova_sectionleft_1217) or, at 26 px, as far
  # left as x 489 needs — at the same y (the same place before: 'CAMERA' stood in). KOVA: 목표 없음 = '110 SECTION' 왼쪽 선(옛 기대: 같은 자리).
  rect = page.view._content_rect
  x, _ = limit_place(rect, page.feed.set_kph)
  for limit, shown in (((0, ld.NONE), ("110", ld.SECTION)), ((30, ld.CAMERA), ("30", ld.CAMERA))):
    box, line = boxes[limit], section_hud.limit_left(x, shown)
    assert box[1] == boxes[(30, ld.CAMERA)][1]
    assert line - 2 < box[0] <= line or box[0] + box[2] == pytest.approx(rect.x + rect.width - BELOW_RIGHT)
  top = page.view._hud_renderer.render_clock_top(page.view._content_rect)
  assert (top[-1].x, top[-1].y, top[-1].width, top[-1].height) == boxes[(30, ld.CAMERA)]  # its box goes back with the others (the last drawn)
  driving.close()


@headless
@pytest.mark.parametrize("set_kph", [80.0, 110.0, 120.0, 0.0], ids=["80", "110", "120", "off"])
def test_clear_of_max_the_limit_display_the_torque_bar_and_the_dot(page, monkeypatch, set_kph):  # noqa: F811
  ui_state.screen_mode = SCREEN_MODE_DRIVING
  settle(page, None, set_kph)
  without = page.frame()
  drawn = spy_below(monkeypatch)
  lines(page).record = {**OK, "averageKph": 108.0, "remainingM": 12_000.0}  # the widest: 'AVG 108 • 12.0 km'
  with_section = page.frame()
  if not 0 < set_kph < 255:  # KOVA kova_speedset_1220 (janpoo 12/20 17:53:41 '추천대로', B): the cruise off — none of the three
    assert drawn == [] and not (without != with_section).any()  # KOVA: 크루즈 끔 = 안 그림, 화소 바뀜 0(옛 기대: 두 줄)
    return
  box = drawn[-1][1]
  changed = np.nonzero((without != with_section).any(axis=2))
  assert len(changed[0])
  # only inside the shadow's circle around the lines' box (the text inside its box), nothing at or under the torque bar's top
  cx, cy = box[0] + box[2] / 2, box[1] + box[3] / 2
  radius = min(section_hud.SHADOW_RADIUS, H - TORQUE_TOP - cy)
  ys, xs = changed
  outside_box = ~((xs >= box[0] - 1) & (xs <= box[0] + box[2] + 1) & (ys >= box[1] - 1) & (ys <= box[1] + box[3] + 1))
  assert (np.hypot(xs[outside_box] + 0.5 - cx, ys[outside_box] + 0.5 - cy) <= radius + 1.5).all()
  assert ys.max() < H - TORQUE_TOP  # the torque bar (its ink from y 204) and the recording dot (from y 198) untouched
  lit = (with_section.min(axis=2) > 180) & ~(without.min(axis=2) > 180)
  ly, lx = np.nonzero(lit)
  assert ly.min() >= box[1] - 1 and ly.max() <= box[1] + box[3] + 1 and lx.min() >= box[0] - 1 and lx.max() <= box[0] + box[2] + 1
  before = without.min(axis=2) > 180  # 'MAX', the set speed, the limit display: their lit pixels unchanged
  assert (with_section[before] == without[before]).all()


@headless
def test_right_of_the_limit_displays_place_as_before_when_two_lines_do_not_fit(app, page, monkeypatch):  # noqa: F811
  settle(page, OK, 80.0)
  hud, rect = page.view._hud_renderer, page.view._content_rect
  monkeypatch.setattr(section_hud, "BELOW_LEFT", rect.width)  # no room left under it
  calls, returned = recorded(app, monkeypatch, lambda: hud._kova_section.draw_mici(rect, ui_state, hud._kova_limit))
  x, y = limit_place(rect, 80.0)
  assert (returned[0].x, returned[0].y) == pytest.approx((x + 136 + 8, y), abs=1e-3)  # kova_sectionfix_1214's place
  assert [args[1] for name, args in calls if name == "draw_text_ex"] == ["AVG 101", "0.9 km"]  # kova_egpufix_1218: no target


@headless
def test_not_under_the_limit_display_when_it_went_under_the_set_speed(app, page, monkeypatch):  # noqa: F811
  settle(page, OK, 105.0)
  hud, narrow = page.view._hud_renderer, rl.Rectangle(SIDE_PANEL_WIDTH, 0, 300, H)  # the limit display under the set speed (x 9, y 156)
  drawn = spy_below(monkeypatch)
  _, returned = recorded(app, monkeypatch, lambda: hud._kova_section.draw_mici(narrow, ui_state, hud._kova_limit))
  assert not drawn and returned and returned[0].y != narrow.y + 156 + 112 + BELOW_GAP


@headless
@pytest.mark.parametrize("kind", sorted(ALERTS))
def test_nothing_under_an_alert(page, monkeypatch, kind):  # noqa: F811
  drawn = spy_below(monkeypatch)
  settle(page, OK)
  assert drawn
  page.feed.alert = ALERTS[kind]
  for _ in range(15):
    page.frame()
  count = len(drawn)
  for _ in range(20):
    page.frame()
  assert len(drawn) == count


@headless
@pytest.mark.parametrize("record", [None, {**OK, "active": False}], ids=["none", "not_in_a_zone"])
def test_nothing_outside_a_zone(page, monkeypatch, record):  # noqa: F811
  calls = []
  real = section_hud.SectionHud._below
  monkeypatch.setattr(section_hud.SectionHud, "_below", lambda self, *a: calls.append(a) or real(self, *a))
  for mode in (SCREEN_MODE_DRIVING, SCREEN_MODE_CLOCK):
    ui_state.screen_mode = mode
    settle(page, record)
  assert calls == []


@headless
def test_hidden_only_while_the_personality_popup_is_over_it(page, monkeypatch):  # noqa: F811
  ui_state.screen_mode = SCREEN_MODE_DRIVING
  drawn = spy_below(monkeypatch)
  settle(page, OK)
  hud = page.view._hud_renderer
  assert drawn
  count = len(drawn)
  monkeypatch.setattr(hud._kova_section, "popup_ink", lambda rect: [rl.Rectangle(rect.x, rect.y, rect.width, 125)])  # over its top
  page.frame()
  assert len(drawn) == count
  monkeypatch.setattr(hud._kova_section, "popup_ink", lambda rect: [rl.Rectangle(rect.x, rect.y, rect.width, 100)])  # above it
  page.frame()
  assert len(drawn) == count + 1


def test_comma_3x_untouched():
  # the comma 3/3X keeps kova_sectionfix_1214's place (draw_big does not call _below)
  import inspect
  assert "_below" not in inspect.getsource(section_hud.SectionHud.draw_big)
