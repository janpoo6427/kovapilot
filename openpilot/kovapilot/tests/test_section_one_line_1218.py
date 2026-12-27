"""구간 줄 한 줄 · 제한 밑 · 공과 안 겹침 (kova_egpufix_1218, janpoo 12/18 18:40:10 글 1583418591515254898 '구간줄은 겹치지 않게 제한속도 밑에
위치시키고 수정 진행해줘', 13:26:40 '구간 평균속도·남은 거리는 제한 속도 밑에', 부모 18:41 글 1583419853237391472).

The comma four (mici) draws the section line under the limit display's place (12/17: from its left ink line, BELOW_TOP down to BELOW_MIN)
without the target piece: the average and the distance in one line ('AVG 101 • 0.9 km', 'SECTION 110 • 12.3 km'), "CAN'T MEET" a second
line only when it cannot be met (the same size, dim as before); its right end at x 489 at most (BELOW_RIGHT: 5 px left of the confidence
ball's band), smaller and then left as the 12/17 rule when it does not fit, not broken into more lines. The cruise off and the limit
display not shown keep their place rule; route guidance keeps the old place (right of the limit display); the comma 3/3X draw_big keeps
its three pieces (section_pieces untouched). Drawn headless with the real widgets, as test_section_big_1217.
KOVA: 콤마 four 구간 줄 = 'AVG 평균 • 남은 거리' 한 줄(TARGET 없음), 못 맞춤만 둘째 줄, 오른쪽 끝 ≤ 489, 제한 왼쪽 선 맞춤 · 3X 그대로.
"""
import os

import pytest

import raylib_nb as rl

from openpilot.kovapilot.display import section_hud
from openpilot.kovapilot.display.section_hud import BELOW_BOTTOM, BELOW_GAP, BELOW_LEFT, BELOW_MIN, BELOW_RIGHT, DIM_COLOR, section_pieces
from openpilot.kovapilot.longitudinal import limit_display as ld
from openpilot.kovapilot.tests.test_clock_view import app, sm  # noqa: F401 (the fixtures)
from openpilot.kovapilot.tests.test_limit_display_clock_1211 import page  # noqa: F401 (the fixture)
from openpilot.kovapilot.tests.test_section_average_1213 import reader
from openpilot.kovapilot.tests.test_section_fix_1214 import OK, SCENES, limit_place, lines, recorded
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached

headless = pytest.mark.skipif(os.environ.get("RAYLIB_BACKEND") != "headless", reason="draws with the headless raylib backend")
SETS = [80.0, 110.0, 145.0, 0.0]
RECORDS = {**SCENES, "no_average": {**OK, "averageKph": -1.0, "remainingM": 12_300.0},
           "long": {**OK, "averageKph": 123.0, "remainingM": 12_300.0}}
ROWS = {"ok": [["AVG 101", " • 0.9 km"]], "cannot_meet": [["AVG 101", " • 0.9 km"], ["CAN'T MEET"]],
        "start_unknown": [["AVG 101", " • 0.9 km"]], "unknown": [["SECTION 110"]], "no_average": [["SECTION 110", " • 12.3 km"]],
        "long": [["AVG 123", " • 12.3 km"]]}
LIMITS = {"limit": (30, ld.CAMERA), "no_limit": (0, ld.NONE)}


def settle(page, record, set_kph=110.0, limit=(30, ld.CAMERA)):  # noqa: F811
  page.feed.set_kph, page.feed.limit = set_kph, limit
  lines(page).record = record
  for _ in range(80):
    page.frame()


def drawn(app, page, monkeypatch):  # noqa: F811
  """the texts section_hud draws in a new frame of the page, the box it returned, the content rect (the same on the driving and the
  clock page: test_section_big_1217)"""
  hud, rect = page.view._hud_renderer, page.view._content_rect
  calls, returned = recorded(app, monkeypatch, lambda: hud._kova_section.draw_mici(rect, ui_state, hud._kova_limit))
  return [args for name, args in calls if name == "draw_text_ex"], returned, rect, hud


@headless
@pytest.mark.parametrize("limit", sorted(LIMITS))
@pytest.mark.parametrize("set_kph", SETS, ids=[str(int(s)) for s in SETS])
@pytest.mark.parametrize("scene", sorted(RECORDS))
def test_one_line_under_the_limit_no_target_clear_of_the_ball(app, page, monkeypatch, scene, set_kph, limit):  # noqa: F811
  settle(page, RECORDS[scene], set_kph, LIMITS[limit])
  texts, returned, rect, hud = drawn(app, page, monkeypatch)
  if not 0 < set_kph < 255:  # KOVA kova_speedset_1220 (janpoo 12/20 17:53:41 '추천대로', B): the cruise off — none of the three, no line
    assert texts == [] and returned == []  # KOVA: 크루즈 끔 = 셋 다 안 그림(옛 기대: 제한 왼쪽 선부터 그림)
    return
  rows = ROWS[scene]
  assert not any("TARGET" in args[1] for args in texts)  # the target piece is not drawn on the comma four
  assert [args[1] for args in texts] == [text for row in rows for text in row]  # 'AVG … • … km' one line, "CAN'T MEET" its own
  tops = sorted({args[2][1] for args in texts})
  x, y = limit_place(rect, set_kph)
  assert len(tops) == len(rows) and tops[0] == pytest.approx(y + 112 + BELOW_GAP)  # under the limit display's place (12/17)
  sizes = {args[3] for args in texts}
  assert len(sizes) == 1 and sizes.pop() >= BELOW_MIN  # the same size on both lines, 26 px at least
  box = returned[0]
  right = rect.x + rect.width - BELOW_RIGHT
  assert right == 489  # x 489 of the 536 px page: 5 px left of the confidence ball's band (x 494)
  assert box.x + box.width <= right + 1e-3 and box.y + box.height <= rect.y + rect.height - BELOW_BOTTOM + 1e-3
  font = gui_app.font(FontWeight.SEMI_BOLD)
  size = texts[0][3]
  line = section_hud.limit_left(x, hud._kova_limit.shown(ui_state))  # the limit display's left ink line (12/17)
  assert box.x >= rect.x + BELOW_LEFT - 1e-3 if 0 < set_kph < 255 else box.x >= min(rect.x + BELOW_LEFT, line) - 1e-3
  for row in rows:
    row_texts = [args for args in texts if args[1] in row]
    ink = row_texts[0][2][0] + section_hud.ink_left(FontWeight.SEMI_BOLD, row_texts[0][1], size)
    width = sum(measure_text_cached(font, args[1], size).x for args in row_texts)
    # on the limit display's left line within 1 px, or at BELOW_MIN moved left only as far as x 489 needs (the cruise off: drawn from
    # that line within 1 px as 12/17, its first letter's ink right of it by its bearing)
    on_line = abs(ink - line) <= 1 if 0 < set_kph < 255 else abs(row_texts[0][2][0] - line) <= 1
    assert on_line or (size == BELOW_MIN and ink < line and box.x + box.width == pytest.approx(right))
    assert row_texts[0][2][0] + width <= right + 1e-3  # the drawn text ends at x 489 at most
  pieces = [piece for piece in section_pieces(reader(RECORDS[scene]), short=True) if not piece[0].startswith(" • TARGET")]
  assert [args[5][3] == DIM_COLOR.a for args in texts] == [dim for _, dim in pieces]  # "CAN'T MEET" dim as before


@headless
@pytest.mark.parametrize("scene", sorted(RECORDS))
def test_the_comma_3x_keeps_its_pieces(app, monkeypatch, scene):  # noqa: F811
  hud = section_hud.SectionHud()
  monkeypatch.setattr(hud, "section", lambda _ui: reader(RECORDS[scene]))
  monkeypatch.setattr(ui_state, "is_metric", True)
  calls, _ = recorded(app, monkeypatch, lambda: hud.draw_big(rl.Rectangle(0, 0, 2160, 1080), ui_state))
  texts = " ".join(args[1] for name, args in calls if name == "draw_text_ex")
  pieces = section_pieces(reader(RECORDS[scene]))
  for text, _dim in pieces:  # every piece of section_pieces drawn (one per line, the widest maybe broken at a space)
    assert text.removeprefix(" • ") in texts or all(word in texts for word in text.removeprefix(" • ").split())
  assert ("TARGET" in texts) == any("TARGET" in text for text, _ in pieces)  # its target as before


@headless
@pytest.mark.parametrize("scene", ["ok", "cannot_meet"])
def test_route_guidance_keeps_the_old_place(app, page, monkeypatch, scene):  # noqa: F811
  page.feed.route = True
  settle(page, RECORDS[scene])
  below = []
  real = section_hud.SectionHud._below
  monkeypatch.setattr(section_hud.SectionHud, "_below", lambda self, *a: below.append(a) or real(self, *a))
  _texts, returned, rect, _hud = drawn(app, page, monkeypatch)
  assert not below  # not under the limit display while route guidance is on (fbecb7e73, as before)
  x, y = limit_place(rect, 110.0)
  assert returned and returned[0].x == pytest.approx(x + 136 + 8) and returned[0].y == pytest.approx(y)  # right of its place as before
  words = " ".join(args[1] for args in _texts).split()  # its pieces as before, the target too (one per line, maybe broken at a space)
  assert all(word in words for text, _ in section_pieces(reader(RECORDS[scene]), short=True) for word in text.removeprefix(" • ").split())
