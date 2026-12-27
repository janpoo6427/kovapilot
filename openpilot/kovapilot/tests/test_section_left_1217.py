"""구간단속 두 줄을 제한 속도 표시 왼쪽 선에 맞춤 (kova_sectionleft_1217, janpoo 12/17 12:53:06 글 1582968859344896223 '제한 속도 표시
좌측 선에 맞춰서 표시됬으면 좋겠는데').

The comma four (mici) starts the section's two lines (kova_sectionbig_1217) at the limit display's left line: each line's first
letter's ink at the left edge of the limit display's ink (its number and reason as drawn, 'CAMERA' in its place when it does not
show) within 1 px on the drawn screen, at the largest size from 34 down to 26 px that fits up to the right margin; at 26 px only moved
left as far as needed (not past 'MAX' while the cruise is set), right of the limit display's place as before when that does not fit
either. With the cruise off (no set speed number, no 'MAX') from the line also left of where 'MAX' would end. 'MAX', the set speed, the
limit display, the torque bar and the recording dot keep their pixels; nothing drawn without the section is touched. The bearing table
(section_hud.INK_LEFT) is that of the font files. Drawn headless with the real widgets, as test_section_big_1217.
KOVA: 두 줄 첫 글자 잉크 = 제한 표시 잉크 왼쪽 끝(±1 px) · 26 px 이상 · 넘치면 26 px 에서만 꼭 필요한 만큼 왼쪽 · 그래도 안 되면 예전 자리.
"""
import os
from importlib.resources import as_file

import numpy as np
import pytest

from openpilot.kovapilot.display import section_hud
from openpilot.kovapilot.display.screen_mode import SCREEN_MODE_DRIVING
from openpilot.kovapilot.display.section_hud import BELOW_BOTTOM, BELOW_GAP, BELOW_LEFT, BELOW_MIN, BELOW_TOP, INK_LEFT, TORQUE_TOP
from openpilot.kovapilot.longitudinal import limit_display as ld
from openpilot.kovapilot.tests.test_clock_view import app, sm  # noqa: F401 (the fixtures)
from openpilot.kovapilot.tests.test_limit_display_clock_1211 import H, page  # noqa: F401 (the fixture)
from openpilot.kovapilot.tests.test_section_big_1217 import SETS, settle
from openpilot.kovapilot.tests.test_section_fix_1214 import OK, SCENES, limit_place, lines, recorded
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FONT_DIR, FontWeight, gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached

headless = pytest.mark.skipif(os.environ.get("RAYLIB_BACKEND") != "headless", reason="draws with the headless raylib backend")
WIDEST = {**OK, "averageKph": 108.0, "remainingM": 12_000.0}  # 'AVG 108 • 12.0 km'


def spy_lines(monkeypatch):
  """(box, [(text, x, y, size)]) of every two lines drawn under the limit display's place"""
  drawn = []
  real = section_hud.SectionHud._below

  def below(self, *args):
    texts = []
    draw = section_hud.rl.draw_text_ex
    with monkeypatch.context() as patch:
      patch.setattr(section_hud.rl, "draw_text_ex",
                    lambda font, text, pos, size, *rest: texts.append((text, pos.x, pos.y, size)) or draw(font, text, pos, size, *rest))
      box = real(self, *args)
    if box is not None and texts:
      drawn.append((box, texts))
    return box
  monkeypatch.setattr(section_hud.SectionHud, "_below", below)
  return drawn


def ink_edge(metric, y0, y1, x0=0, x1=None):
  """the first column of [y0, y1) x [x0, x1) with a pixel at half the band's brightest (the 50 % edge of the ink), None: no ink"""
  band = metric[max(int(y0), 0):int(y1), max(int(x0), 0):x1].astype(float)
  if band.size == 0 or band.max() < 20:
    return None
  return max(int(x0), 0) + int(np.nonzero((band >= band.max() / 2).any(axis=0))[0][0])


def limit_ink(screen, x):
  """the left edge of the limit display's ink in its place from x: its yellow number (ink y 21..65), its white reason (y 85..106)"""
  rgb, x0, x1 = screen.astype(int), x - 4, int(x + 140)
  edges = (ink_edge(np.clip(rgb[..., 0] - rgb[..., 2], 0, None), 10, 72, x0, x1), ink_edge(rgb.min(axis=2), 76, 116, x0, x1))
  return min(edge for edge in edges if edge is not None)


def line_inks(without, with_section):
  """the left edge of each line's ink the section drew (what it lit over the frame without it), the top line first"""
  lit = np.clip(with_section.max(axis=2).astype(int) - without.max(axis=2).astype(int), 0, None)
  ys = np.nonzero((lit >= 20).any(axis=1))[0]
  return [ink_edge(lit, run[0], run[-1] + 1) for run in np.split(ys, np.nonzero(np.diff(ys) > 1)[0] + 1)]


def two_frames(page, monkeypatch, set_kph, record, limit=(30, ld.CAMERA)):  # noqa: F811
  """the driving page without and with the section (the same messages), and its two lines' (box, texts) as drawn"""
  ui_state.screen_mode = SCREEN_MODE_DRIVING
  settle(page, None, set_kph, limit)
  without = page.frame()
  drawn = spy_lines(monkeypatch)
  lines(page).record = record
  with_section = page.frame()
  return without, with_section, drawn


def kept(without, with_section) -> bool:
  """'MAX', the set speed and the limit display (their lit pixels), the torque bar and the recording dot (the rows from the torque
  bar's top) as without the section, and nothing drawn without it touched"""
  bright, drawn = without.min(axis=2) > 180, without.max(axis=2) > 40
  return bool((with_section[bright] == without[bright]).all() and (with_section[H - TORQUE_TOP:] == without[H - TORQUE_TOP:]).all()
              and not (drawn & (with_section != without).any(axis=2)).any())


@headless
@pytest.mark.parametrize("set_kph", SETS, ids=[str(int(s)) for s in SETS])
@pytest.mark.parametrize("scene", sorted(SCENES))
def test_both_lines_from_the_limit_displays_left_ink(page, monkeypatch, scene, set_kph):  # noqa: F811
  without, with_section, drawn = two_frames(page, monkeypatch, set_kph, SCENES[scene])
  if not 0 < set_kph < 255:  # KOVA kova_speedset_1220 (janpoo 12/20 17:53:41 '추천대로', B): the cruise off — none of the three
    assert drawn == [] and not (with_section != without).any()  # KOVA: 크루즈 끔 = 안 그림(옛 기대: 제한 표시 왼쪽 선부터 두 줄)
    return
  box, texts = drawn[-1]
  rect = page.view._content_rect
  x, y = limit_place(rect, set_kph)
  limit_left, inks = limit_ink(without, x), line_inks(without, with_section)
  sizes = {size for *_, size in texts}
  assert len(sizes) == 1 and len(inks) == len({text_y for _, _, text_y, _ in texts})
  size = sizes.pop()
  assert size >= BELOW_MIN
  assert max(inks) - min(inks) <= 1  # the two lines' ink from the same x
  high = rect.x + rect.width - section_hud.BELOW_RIGHT  # kova_egpufix_1218 (6 B): x 489
  if size > BELOW_MIN or abs(inks[0] - limit_left) <= 1:
    assert all(abs(ink - limit_left) <= 1 for ink in inks)  # on the limit display's left ink line
  else:  # 26 px from the line do not fit: moved left as far as needed only
    assert box.x + box.width == pytest.approx(high) and max(inks) < limit_left - 1
  assert box.y == pytest.approx(y + 112 + BELOW_GAP) and box.y + box.height <= rect.y + rect.height - BELOW_BOTTOM + 1e-3
  assert box.x + box.width <= high + 1e-3 and box.x >= rect.x + (BELOW_LEFT if 0 < set_kph < 255 else 0) - 1e-3  # 'MAX' while set
  assert kept(without, with_section)


@headless
@pytest.mark.parametrize("limit", [(30, ld.CAMERA), (100, ld.BUMP), (45, ld.NAV_TURN), (0, ld.NONE)], ids=["camera", "bump", "turn", "none"])
def test_the_line_of_what_the_limit_display_draws_or_of_camera_in_its_place(page, monkeypatch, limit):  # noqa: F811
  without, with_section, drawn = two_frames(page, monkeypatch, 110.0, OK, limit)
  x, _ = limit_place(page.view._content_rect, 110.0)
  inks = line_inks(without, with_section)
  # KOVA kova_seclimit_1221 (janpoo 12/21 19:54:53 글 1584524556691963978 'B'): in the zone without a target the limit display draws '110 SECTION'
  # from the next frame (the set on then, B) and the line is placed by it from the first: measured on that next frame (where 'CAMERA'
  # would be before). KOVA: 목표 없음 = 다음 장부터 그려지는 '110 SECTION' 왼쪽 선(옛 기대: 'CAMERA' 자리).
  if limit[1] == ld.NONE:
    expected = limit_ink(page.frame(), x)
  else:
    expected = limit_ink(without, x)
  # kova_egpufix_1218: one line (no target line); a short reason ('BUMP', 'TURN') puts the line right of x 489 at 26 px: moved left (6 B)
  box, texts = drawn[-1]
  rect = page.view._content_rect
  moved = {size for *_, size in texts} == {BELOW_MIN} and box.x + box.width == pytest.approx(rect.x + rect.width - section_hud.BELOW_RIGHT)
  assert drawn and len(inks) == 1 and (all(abs(ink - expected) <= 1 for ink in inks) or (moved and all(ink < expected for ink in inks)))
  assert kept(without, with_section)


@headless
def test_cruise_off_from_the_line_left_of_max_clear_of_what_is_drawn(page, monkeypatch):  # noqa: F811
  without, with_section, drawn = two_frames(page, monkeypatch, 0.0, WIDEST)
  # KOVA kova_speedset_1220 (janpoo 12/20 17:53:41 '추천대로', B): the cruise off — none of the three, nothing drawn (the lines from the
  # limit display's line left of 'MAX' before); with the cruise set: test_speed_set_1220_layout. KOVA: 크루즈 끔 = 안 그림.
  assert drawn == [] and not (with_section != without).any()
  return
  rect = page.view._content_rect
  x, _ = limit_place(rect, 0.0)
  box, texts = drawn[-1]
  assert box.x < rect.x + BELOW_LEFT  # no 'MAX' with the cruise off: from the limit display's line, left of where 'MAX' would end
  assert all(abs(ink - limit_ink(without, x)) <= 1 for ink in line_inks(without, with_section))
  assert {args[3] for args in texts} == {BELOW_TOP} and kept(without, with_section)


@headless
def test_at_26_px_moved_left_only_as_far_as_needed_then_the_place_of_before(app, page, monkeypatch):  # noqa: F811
  ui_state.screen_mode = SCREEN_MODE_DRIVING
  settle(page, OK, 110.0)
  hud, rect = page.view._hud_renderer, page.view._content_rect
  x, _ = limit_place(rect, 110.0)
  line = section_hud.limit_left(x, hud._kova_limit.shown(ui_state))
  font = gui_app.font(FontWeight.SEMI_BOLD)
  first = measure_text_cached(font, "AVG 101", BELOW_MIN).x + measure_text_cached(font, " • 0.9 km", BELOW_MIN).x  # the wider line
  start = line - section_hud.ink_left(FontWeight.SEMI_BOLD, "AVG 101", BELOW_MIN)

  def draw():
    return hud._kova_section.draw_mici(rect, ui_state, hud._kova_limit)
  # a right margin that 26 px from the line miss by 10 px: 26 px moved left by those 10 px only, both lines
  monkeypatch.setattr(section_hud, "BELOW_RIGHT", rect.x + rect.width - (start + first - 10))  # kova_egpufix_1218: the lines' right end
  calls, returned = recorded(app, monkeypatch, draw)
  texts = [args for name, args in calls if name == "draw_text_ex"]
  assert {args[3] for args in texts} == {BELOW_MIN} and returned[0].x + returned[0].width == pytest.approx(start + first - 10)
  inks = [args[2][0] + section_hud.ink_left(FontWeight.SEMI_BOLD, args[1], BELOW_MIN) for args in texts if args[1] in ("AVG 101",)]
  assert inks == pytest.approx([line - 10]) and returned[0].x >= rect.x + BELOW_LEFT  # kova_egpufix_1218: one line
  # no room from 'MAX' either: the place of before (right of the limit display's place, there the line under the set speed)
  monkeypatch.setattr(section_hud, "RIGHT_MARGIN", rect.width - BELOW_LEFT - first + 1)
  monkeypatch.setattr(section_hud, "BELOW_RIGHT", rect.width - BELOW_LEFT - first + 1)  # kova_egpufix_1218: the two lines' own right end
  drawn = spy_lines(monkeypatch)
  _, returned = recorded(app, monkeypatch, draw)
  assert not drawn and (returned[0].x, returned[0].y) == pytest.approx((rect.x + 9, rect.y + 150))


def test_the_bearings_are_those_of_the_font_files():
  ttlib = pytest.importorskip("fontTools.ttLib")
  from fontTools.pens.boundsPen import BoundsPen
  with as_file(FONT_DIR) as fspath:
    for name, (box, bearings) in INK_LEFT.items():
      font = ttlib.TTFont((fspath / name).as_posix())
      glyphs, cmap = font.getGlyphSet(), font.getBestCmap()
      assert font["hhea"].ascent - font["hhea"].descent == box, name
      for letter, x_min in bearings.items():
        pen = BoundsPen(glyphs)
        glyphs[cmap[ord(letter)]].draw(pen)
        assert pen.bounds[0] == pytest.approx(x_min, abs=1), (name, letter)
