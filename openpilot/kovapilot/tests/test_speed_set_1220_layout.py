"""설정 속도·제한·구간 한 묶음(B안)에서 옛 화면 시험의 자리·겹침 검사를 묶음 켜짐 장면에서 (kova_speedset_1220, janpoo 12/20 17:19:22 글
1584123033067716649 '목표속도 제한속도 평균은 셋트야 보일 때 같이 보이고 안보일때 같이 안보여야해', 17:53:41 글 1584131666744713307 '추천대로'
= B안 · 콤마가 꺼진 동안 셋 다 숨김 · 옛 화면 시험 기대값을 새 규칙에 맞춤).

With the one rule (kovapilot/display/speed_set.py) the old screen tests' cruise-off scenes draw none of the three now, so their place
and overlap checks there have nothing to look at. These check the same with the set on (the cruise set, engaged, the same zone and the
same limit value), drawn headless with the real widgets on the comma four as those tests:
- test_section_fix_1214::test_c_route_guidance_goes_below_the_block (set 0 there): with the set speed number, route guidance 8 px under
  the boxes given back, the display above its ink;
- test_section_left_1217::test_cruise_off_from_the_line_left_of_max_clear_of_what_is_drawn (set 0 there): the widest lines from the
  limit display's left ink line, clear of 'MAX', what is drawn without them kept;
- test_section_fix_1214::test_c_the_clock_hides_only_while_overlapped_and_comes_back_in_the_same_place and test_c_both_show_when_they_do_
  not_overlap (the block only with the set speed number there): the set speed number and the block in a zone over the clock, hidden
  only meanwhile, back in the same place once the number has faded out;
- test_section_fix2_1214::test_f_clock_page_block_goes_with_the_set_speed_number (2.5 s after a change there, the set speed number all
  through a zone now): the clock page block goes in the frame the set goes off, never without the set speed number, the number fading
  out as before;
- test_section_fix2_1214::test_box_comma_four_none_one_shadow_its_text_as_870939cf7[ok] ('line' from the cruise off there): the line
  under the set speed with the cruise set, its text only.
KOVA: 옛 화면 시험의 크루즈 끔 장면은 이제 아무것도 안 그려 자리·겹침 검사가 빈 검사 → 같은 검사를 묶음 켜짐(크루즈 켬·콤마 켜짐·같은 구간·
같은 제한 값) 장면에서: 길 안내는 상자들 8 px 밑 · 가장 긴 구간 줄도 제한 왼쪽 선·'MAX' 안 넘음·남 화소 그대로 · 좌은 화면의 설정 속도 밑 한 줄은 글만 ·
시계는 겹치는 동안만 숨고 숫자가 사라지면 같은 자리로 · 묶음이 꺼지는 장에 구간 줄도 꺼짐(숫자 없이 구간 줄 0, 숫자는 예전처럼 흐려짐).
"""
import numpy as np
import pytest

import raylib_nb as rl

from openpilot.kovapilot.display.section_hud import BELOW_BOTTOM, BELOW_GAP, BELOW_LEFT, BELOW_MIN, BELOW_RIGHT
from openpilot.kovapilot.longitudinal import limit_display as ld
from openpilot.kovapilot.tests.test_clock_view import app, sm  # noqa: F401 (the fixtures)
from openpilot.kovapilot.tests.test_limit_display_clock_1211 import H, page  # noqa: F401 (the fixture)
from openpilot.kovapilot.tests.test_section_fix2_1214 import calls_of, returns, settle, zone
from openpilot.kovapilot.tests.test_section_fix_1214 import OK, headless, limit_place, lines, plain, spy_boxes
from openpilot.kovapilot.tests.test_section_left_1217 import WIDEST, kept, limit_ink, line_inks, two_frames
from openpilot.selfdrive.ui.mici.onroad import SIDE_PANEL_WIDTH
from openpilot.selfdrive.ui.ui_state import UIStatus, ui_state
from openpilot.system.ui.lib.application import gui_app


@headless
def test_route_guidance_goes_below_the_block_with_the_set_on(app, page, monkeypatch):  # noqa: F811
  page.feed.route, page.feed.set_kph = True, 100.0  # the cruise set (0 in test_c_route_guidance_goes_below_the_block: none drawn now)
  navigation = lines(page)
  drawn, got = spy_boxes(monkeypatch), returns(monkeypatch, page.view._hud_renderer)
  for _ in range(80):
    page.frame()
  assert page.calls[-1][:2] == ("ClockRouteView", "render") and page.calls[-1][2][0] is page.view._content_rect  # its whole area
  navigation.record, page.feed.limit = OK, (30, ld.CAMERA)
  for _ in range(10):  # the set speed number fades in
    page.frame()
  area, box, top = page.calls[-1][2][0], drawn[-1][1], got[-1]
  assert len(top) == 5 and (top[-1].x, top[-1].y, top[-1].width, top[-1].height) == box  # the number, MAX, the limit display's two, the block
  bottom = max(b.y + b.height for b in top)
  assert page.calls[-1][:2] == ("ClockRouteView", "render") and area.y == pytest.approx(bottom - 8)  # 8 px under their ink
  assert abs(area.y + area.height - H) < 1e-3
  real_route = page.view._clock_route_view._render
  monkeypatch.setattr(page.view._clock_route_view, "_render", lambda rect: None)
  display = page.frame()[:, SIDE_PANEL_WIDTH:].max(axis=2) > 0  # the set speed number, MAX, the limit display and the block alone
  monkeypatch.setattr(page.view._clock_route_view, "_render", real_route)
  next(app)  # route guidance alone in the same area
  page.feed()
  page.view._clock_route_view.render(area)
  route = np.flipud(rl.cpu.screen()[..., :3])[:, SIDE_PANEL_WIDTH:].max(axis=2) > 0
  rows_display, rows_route = np.nonzero(display.any(axis=1))[0], np.nonzero(route.any(axis=1))[0]
  assert len(rows_display) and len(rows_route) and rows_display.max() < rows_route.min()  # the display above, route guidance below
  navigation.record, page.feed.limit = None, (0, ld.NONE)
  for _ in range(80):  # out of the zone, the set speed number gone
    page.frame()
  assert page.calls[-1][2][0] is page.view._content_rect  # the whole area again


@headless
@pytest.mark.parametrize("set_kph", [80.0, 110.0, 120.0], ids=["80", "110", "120"])
def test_the_widest_lines_from_the_limit_displays_line_clear_of_max_and_what_is_drawn(page, monkeypatch, set_kph):  # noqa: F811
  # the widest 'AVG 108 • 12.0 km' (test_section_left_1217 WIDEST, the cruise off there) with the cruise set, the limit 30 CAMERA
  without, with_section, drawn = two_frames(page, monkeypatch, set_kph, WIDEST)
  rect = page.view._content_rect
  x, y = limit_place(rect, set_kph)
  box, texts = drawn[-1]
  sizes = {size for *_, size in texts}
  assert len(sizes) == 1 and sizes.pop() >= BELOW_MIN
  size = texts[0][3]
  limit_left, inks = limit_ink(without, x), line_inks(without, with_section)
  high = rect.x + rect.width - BELOW_RIGHT
  if size > BELOW_MIN or abs(inks[0] - limit_left) <= 1:
    assert all(abs(ink - limit_left) <= 1 for ink in inks)  # on the limit display's left ink line
  else:  # 26 px from the line do not fit: moved left as far as needed only
    assert box.x + box.width == pytest.approx(high) and max(inks) < limit_left - 1
  assert box.x >= rect.x + BELOW_LEFT - 1e-3  # not past 'MAX' (drawn while the cruise is set)
  assert box.y == pytest.approx(y + 112 + BELOW_GAP) and box.y + box.height <= rect.y + rect.height - BELOW_BOTTOM + 1e-3
  assert box.x + box.width <= high + 1e-3
  assert kept(without, with_section)  # 'MAX', the set speed, the limit display, the torque bar and the dot as without it


@headless
def test_the_line_under_the_set_speed_its_text_only_with_the_set_on(app, page, monkeypatch):  # noqa: F811
  # test_section_fix2_1214::test_box_comma_four_none_one_shadow_its_text_as_870939cf7[ok]'s 'line' (the cruise off, its dash, there: none drawn
  # now) with the cruise set: 220 px (test_section_fix_1214::test_c_too_narrow_falls_back_to_the_line_of_before) — the line under the set
  # speed, its text only: no box, no shadow
  zone(page)
  hud = page.view._hud_renderer
  page.feed.set_kph = 105.0
  page.frame()
  narrow = rl.Rectangle(SIDE_PANEL_WIDTH, 0, 220, H)
  new_calls, new_boxes = calls_of(app, monkeypatch, lambda: hud._kova_section.draw_mici(narrow, ui_state, hud._kova_limit))
  box = plain(new_boxes[0])
  # KOVA kova_seclimit_1221 (janpoo 12/21 19:54:53 글 1584524556691963978 'B'): the limit display ('110 SECTION') under the set speed here, the line
  # under it (156 + 112). KOVA: 좁은 화면 = 제한 칸 밑(옛 기대: 설정 속도 밑 150).
  assert box[:2] == (narrow.x + 9, narrow.y + 156 + 112)  # the line under the limit display
  texts = [call for call in new_calls if call[0] == "draw_text_ex"]
  assert texts and texts == new_calls  # its text only: no box, no shadow


@headless
def test_the_clock_hides_only_while_the_set_is_over_it_and_comes_back_in_the_same_place(page):  # noqa: F811
  page.offsets.append((60, 16))  # the clock at the top (test_c_the_clock_hides_only_while_overlapped_…): under the number and the block
  navigation = lines(page)
  for _ in range(80):
    page.frame()
  place, hud = page.view._clock_view.offset, page.view._hud_renderer
  assert place == (60, 16) and page.glyphs[-1] == gui_app.frame
  navigation.record = OK
  inside = []
  for _ in range(40):  # 2 s in the zone, the cruise set and engaged: the set speed number and the block all through it
    page.frame()
    inside.append((page.glyphs[-1] == gui_app.frame, hud._set_speed_alpha >= 1e-2, page.calls[-1][1]))
  shown = [index for index, (_, number, _) in enumerate(inside) if number]
  assert shown == list(range(shown[0], 40)) and shown[0] <= 2  # from its fade in, all through the zone
  assert all(not clock and name == "render_clear_of" for clock, number, name in inside if number)  # over the clock: hidden
  assert all(clock for clock, number, _ in inside if not number)  # the clock while the number is not drawn yet
  navigation.record = None  # out of the zone
  after = []
  for _ in range(30):
    page.frame()
    after.append((page.glyphs[-1] == gui_app.frame, hud._set_speed_alpha >= 1e-2, page.view._clock_view.offset))
  back = [clock for clock, _, _ in after].index(True)
  assert all(number and not clock for clock, number, _ in after[:back])  # hidden while the number fades out as before (0.1 s filter)
  assert 0 < back <= 20 and all(clock and not number for clock, number, _ in after[back:])  # then back, and it stays
  assert all(offset == place for _, _, offset in after)  # in the same place


@headless
@pytest.mark.parametrize("how", ["zone_end", "disengaged", "cruise_off"])
def test_clock_page_the_block_goes_the_frame_the_set_goes_off_never_without_the_number(page, monkeypatch, how):  # noqa: F811
  navigation = zone(page)
  settle(page)
  drawn, hud = spy_boxes(monkeypatch), page.view._hud_renderer
  frames = []
  for index in range(40):
    if index == 10:  # the set goes off: out of the zone, disengaged (the brake) or the cruise off
      if how == "zone_end":
        navigation.record = None
      elif how == "disengaged":
        monkeypatch.setattr(ui_state, "status", UIStatus.DISENGAGED)
      else:
        page.feed.set_kph = 0.0
    count = len(drawn)
    page.frame()
    frames.append((hud.is_cruise_set and hud._set_speed_alpha >= 1e-2, len(drawn) - count))
  assert frames[:10] == [(True, 1)] * 10  # the set on in the zone: the number and the block every frame
  assert all(number or not blocks for number, blocks in frames)  # never the block without the set speed number (f)
  assert all(blocks == 0 for _, blocks in frames[10:])  # the block goes in the frame the set goes off
  numbers = [number for number, _ in frames[10:]]
  assert not numbers[-1] and numbers == sorted(numbers, reverse=True)  # the number fades out as before (one stretch), then none
  assert numbers.count(True) <= 15  # within 0.75 s
