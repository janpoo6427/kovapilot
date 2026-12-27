"""구간 안이면 구간 제한 숫자를 늘 같이 (kova_seclimit_1221, janpoo 12/21 19:45:44 글 1584522255835336705 '구간 단속 구간에서  평균과
설정속도는 나오는데 제한 속도는 안나와 현재 주행중인데 확인해봐', 19:54:53 글 1584524556691963978 'B' — 구간 안이면 구간 제한을 늘 같이,
'82 MAX / 90 SECTION / AVG 77 • 4.8 km', 화면만, 콤마가 꺼지면 셋 다 같이 숨는 규칙 그대로).

The rule (kovapilot/display/speed_set.py zone_limit): in a zone (the section line has something to draw: the same condition) while the
set shows (speed_set_on), the limit display has a number — the comma target when it is under the zone's limit (its number and reason
as before: another camera, a bump, a curve...), else the zone's limit as SECTION; without a zone limit number as before. Drawn headless
with the real widgets (test_limit_display_clock_1211's page) on the comma four, driving and clock pages, as test_speed_set_1220:
① in a zone without a comma target: '90 SECTION' with MAX and the line (the drive 0000084c 19:44~19:46: set 82, zone 90, AVG 77, 4.8 km)
② a target at or over the zone's limit (the zone's own camera '90 CAMERA' with the set speed 100, a road limit 100): '90 SECTION'
③ a lower target (another camera 60, a bump 30, the planner's 85 SECTION, a curve 50, 89 CAMERA): that number and reason as before
④ a zone without a limit number: no limit display (the set speed number and the line as B); a target there as before
⑤ disengaged or the cruise off: none of the three
⑥ outside a zone: every frame the same pixels as without the rule (LimitHud.zone None)
⑦ the line's place from the limit display's left ink line under its place, its right end, no overlap with the number, MAX and the
  limit display; the clock page's clock hidden while they show and back in its place; the comma 3/3X box right of the set speed box,
  the block in the same place as without it
⑧ the zone ends: the limit display's zone number goes in the frame the line goes (a target as before from that frame); the zone
  starts: the limit display comes with MAX (the frame after the zone is read, as B). In random drives never the limit display
  without MAX (nor the line, but in the frame a zone is first read, as B), the number by the rule.
KOVA: 구간 안(구간 줄이 뜨는 조건 그대로) + 묶음 켜짐 = 제한 칸에 늘 숫자: 목표가 구간 제한보다 낮으면 그대로, 아니면 구간 제한 SECTION ·
구간 제한 숫자 없음 = 제한 칸만 빈칸(목표 있으면 그대로) · 꺼짐·크루즈 끔 = 셋 다 없음 · 구간 밖 = 화소까지 전과 같음 · 자리·겹침·시계·3X ·
구간 끝 = 제한 칸·구간 줄 같은 장 · 구간 시작 = 제한 칸은 MAX 와 같이(B 그대로 읽은 다음 장부터).
"""
import random
from types import SimpleNamespace

import numpy as np
import pytest

import raylib_nb as rl

from openpilot.kovapilot.display import limit_hud, section_hud
from openpilot.kovapilot.display.limit_hud import REASONS, overlaps
from openpilot.kovapilot.display.screen_mode import SCREEN_MODE_CLOCK, SCREEN_MODE_DRIVING
from openpilot.kovapilot.display.section_hud import BELOW_BOTTOM, BELOW_GAP, BELOW_LEFT, BELOW_RIGHT
from openpilot.kovapilot.display.speed_set import zone_limit
from openpilot.kovapilot.longitudinal import limit_display as ld
from openpilot.kovapilot.tests.test_clock_view import app, sm  # noqa: F401 (the fixtures)
from openpilot.kovapilot.tests.test_limit_display_clock_1211 import page  # noqa: F401 (the fixture)
from openpilot.kovapilot.tests.test_popup_hides_limit_1216 import Spy
from openpilot.kovapilot.tests.test_section_fix_1214 import OK, Navigation, headless, limit_place
from openpilot.kovapilot.tests.test_section_left_1217 import kept, limit_ink, line_inks
from openpilot.selfdrive.ui.ui_state import UIStatus, ui_state
from openpilot.system.ui.lib.application import gui_app

MODES = pytest.mark.parametrize("mode", [SCREEN_MODE_DRIVING, SCREEN_MODE_CLOCK], ids=["driving", "clock"])
NO_LIMIT = (0, ld.NONE)
# the drive 0000084c 19:44:33~19:46:33 (kovaNavigation.sectionAverage): zone 90, AVG 68 -> 77, 7.4 -> 4.8 km left, its target 82
ZONE = {**OK, "limitKph": 90, "averageKph": 77.0, "remainingM": 4_800.0, "targetKph": 82}


def watch(monkeypatch, view):
  """Spy rows with .text: the limit display's number and reason as painted this frame ('' when not painted), .max: 'MAX' drawn"""
  spy = Spy(monkeypatch, view)
  painted = []
  hud = view._hud_renderer
  real = hud._kova_limit._draw

  def draw(*args):
    if len(args) <= 6 or args[6]:
      painted.append(f"{args[3]} {REASONS[args[4]]}")
    return real(*args)
  monkeypatch.setattr(hud._kova_limit, "_draw", draw)

  def frame(page):  # noqa: F811
    painted.clear()
    row = spy.frame(page, view)
    row.max = "MAX" in spy.texts
    row.text = painted[0] if painted else ""
    return row
  return frame


def drive(page, monkeypatch, *, limit, zone, set_kph=82.0, status=UIStatus.ENGAGED, before=80, after=40):  # noqa: F811
  """a fresh view: `before` frames (past the 2.5 s after engaging and its fade), then `after` frames — the limit `limit` and
  kovaNavigation `zone` (None: none) all through. The rows of the last `after` frames."""
  page.now[0] = 1000.0
  page.feed.limit, page.feed.set_kph = limit, set_kph
  monkeypatch.setattr(ui_state, "status", status)
  view = page.new_view()
  view._hud_renderer._kova_section.sm = navigation = Navigation()
  navigation.record = zone
  frame = watch(monkeypatch, view)
  for _ in range(before):
    frame(page)
  rows = [frame(page) for _ in range(after)]
  view.close()
  return rows


# ---- the rule ------------------------------------------------------------------------------------------------------------------
def test_the_rule():
  for zone_kph in (None, 90):
    for target in (None, (60, ld.CAMERA), (30, ld.BUMP), (85, ld.SECTION), (50, ld.CURVE), (89, ld.CAMERA), (90, ld.CAMERA),
                   (95, ld.ROAD_LIMIT), (100, ld.NAV_TURN)):
      got = zone_limit(target, zone_kph)
      if zone_kph is None:
        assert got == target  # outside a zone or without a zone limit number: as before
      elif target is not None and target[0] < zone_kph:
        assert got == target  # a lower target: its number and reason
      else:
        assert got == (90, ld.SECTION)  # none, or at or over the zone's limit: the zone's limit as SECTION


def test_in_a_zone_is_the_section_lines_condition(monkeypatch):
  from openpilot.kovapilot.tests.test_section_average_1213 import navigation_reader
  from openpilot.kovapilot.tests.test_section_fix_1214 import SCENES
  state = SimpleNamespace(started=True)
  for record in (*SCENES.values(), ZONE, {**ZONE, "active": False}, {**ZONE, "state": "none"}, {**ZONE, "limitKph": 0}, None):
    hud = section_hud.SectionHud()
    hud.sm = navigation = Navigation()
    navigation.record = record
    kph = hud.zone_kph(state)
    pieces = section_hud.section_pieces(navigation_reader({"source": "none", "sectionAverage": record}).sectionAverage) if record else []
    assert (kph is not None) == bool(pieces and record["limitKph"] > 0)  # the line's condition, and a limit number
    assert kph is None or kph == record["limitKph"]
  hud = section_hud.SectionHud()
  hud.sm = navigation = Navigation()
  navigation.record = ZONE
  assert hud.zone_kph(SimpleNamespace(started=False)) is None  # offroad: none, as the line


# ---- ① ② ③ ④ ⑤ in a zone ------------------------------------------------------------------------------------------------------
@headless
@MODES
def test_1_in_a_zone_without_a_target_the_zones_limit_as_section(page, monkeypatch, mode):  # noqa: F811
  # the drive 0000084c: '82 MAX / 90 SECTION / AVG 77 • 4.8 km' (before: '82 MAX / AVG 77 • 4.8 km', no limit display)
  monkeypatch.setattr(ui_state, "screen_mode", mode)
  rows = drive(page, monkeypatch, limit=NO_LIMIT, zone=ZONE)
  assert all(row.max and row.section and row.limit and row.text == "90 SECTION" for row in rows)


@headless
@MODES
@pytest.mark.parametrize("target,set_kph", [((90, ld.CAMERA), 100.0), ((100, ld.ROAD_LIMIT), 110.0)], ids=["camera90", "road100"])
def test_2_a_target_at_or_over_the_zones_limit_shows_section(page, monkeypatch, mode, target, set_kph):  # noqa: F811
  monkeypatch.setattr(ui_state, "screen_mode", mode)
  rows = drive(page, monkeypatch, limit=target, zone=ZONE, set_kph=set_kph)
  assert all(row.max and row.section and row.text == "90 SECTION" for row in rows)  # before: '90 CAMERA' / '100 LIMIT'


@headless
@MODES
@pytest.mark.parametrize("target", [(60, ld.CAMERA), (30, ld.BUMP), (85, ld.SECTION), (50, ld.CURVE), (89, ld.CAMERA)],
                         ids=["camera60", "bump30", "section85", "curve50", "camera89"])
def test_3_a_lower_target_as_before(page, monkeypatch, mode, target):  # noqa: F811
  monkeypatch.setattr(ui_state, "screen_mode", mode)
  rows = drive(page, monkeypatch, limit=target, zone=ZONE, set_kph=100.0)
  assert all(row.max and row.section and row.text == f"{target[0]} {REASONS[target[1]]}" for row in rows)


@headless
@MODES
@pytest.mark.parametrize("target", [NO_LIMIT, (60, ld.CAMERA)], ids=["no_target", "camera60"])
def test_4_a_zone_without_a_limit_number(page, monkeypatch, mode, target):  # noqa: F811
  monkeypatch.setattr(ui_state, "screen_mode", mode)
  rows = drive(page, monkeypatch, limit=target, zone={**ZONE, "limitKph": 0})
  if target == NO_LIMIT:  # the limit display empty, the set speed number and the line as B
    assert all(row.max and row.section and not row.limit for row in rows)
  else:  # a target as before
    assert all(row.max and row.section and row.text == "60 CAMERA" for row in rows)


@headless
@MODES
@pytest.mark.parametrize("how", ["disengaged", "cruise_off"])
@pytest.mark.parametrize("target", [NO_LIMIT, (90, ld.CAMERA)], ids=["no_target", "camera90"])
def test_5_disengaged_or_the_cruise_off_none_of_the_three(page, monkeypatch, mode, how, target):  # noqa: F811
  monkeypatch.setattr(ui_state, "screen_mode", mode)
  kwargs = {"status": UIStatus.DISENGAGED} if how == "disengaged" else {"set_kph": 0.0}
  rows = drive(page, monkeypatch, limit=target, zone=ZONE, **kwargs)
  assert not any(row.max or row.limit or row.section for row in rows)


# ---- ⑥ outside a zone ----------------------------------------------------------------------------------------------------------
def screens(page, monkeypatch, script, rule):  # noqa: F811
  """the screens of a fresh view through script ((limit, set km/h, status) per frame, no zone); rule False: LimitHud.zone None"""
  page.now[0] = 1000.0
  view = page.new_view()
  view._hud_renderer._kova_section.sm = Navigation()
  if not rule:
    view._hud_renderer._kova_limit.zone = None
  out = []
  for limit, set_kph, status in script:
    page.feed.limit, page.feed.set_kph = limit, set_kph
    monkeypatch.setattr(ui_state, "status", status)
    out.append(page.frame(view))
  view.close()
  return out


@headless
@MODES
def test_6_outside_a_zone_the_same_pixels_as_before(page, monkeypatch, mode):  # noqa: F811
  monkeypatch.setattr(ui_state, "screen_mode", mode)
  on, off = UIStatus.ENGAGED, UIStatus.DISENGAGED
  script = ([(NO_LIMIT, 100.0, on)] * 60 + [((60, ld.CAMERA), 100.0, on)] * 30 + [((90, ld.CAMERA), 100.0, off)] * 20 +
            [((30, ld.BUMP), 100.0, on)] * 20 + [(NO_LIMIT, 90.0, on)] * 30 + [((80, ld.ROAD_LIMIT), 0.0, on)] * 10 + [(NO_LIMIT, 100.0, on)] * 20)
  screens(page, monkeypatch, script, True)  # a first view: the model source icon's first frames differ in any first view (rule or not)
  new, before = screens(page, monkeypatch, script, True), screens(page, monkeypatch, script, False)
  assert len(new) == len(before) == len(script)
  assert all(np.array_equal(a, b) for a, b in zip(new, before, strict=True))
  assert any((a[..., 0].astype(int) - a[..., 2].astype(int) > 100).any() for a in new)  # the limit display (yellow) was drawn


# ---- ⑦ place and overlap ---------------------------------------------------------------------------------------------------------
def settle_in(page, monkeypatch, view, limit, set_kph, zone=ZONE):  # noqa: F811
  page.now[0] = 1000.0
  page.feed.limit, page.feed.set_kph = limit, set_kph
  monkeypatch.setattr(ui_state, "status", UIStatus.ENGAGED)
  view._hud_renderer._kova_section.sm = navigation = Navigation()
  navigation.record = zone
  for _ in range(80):
    page.frame(view)
  return navigation


@headless
@pytest.mark.parametrize("limit,set_kph", [(NO_LIMIT, 82.0), ((90, ld.CAMERA), 100.0), ((60, ld.CAMERA), 100.0), (NO_LIMIT, 120.0)],
                         ids=["none_82", "camera90_100", "camera60_100", "none_120"])
def test_7_clock_page_the_number_max_the_limit_display_and_the_line_apart_in_their_places(page, monkeypatch, limit, set_kph):  # noqa: F811
  monkeypatch.setattr(ui_state, "screen_mode", SCREEN_MODE_CLOCK)
  hud = page.view._hud_renderer
  got = []
  real = hud.render_clock_top
  monkeypatch.setattr(hud, "render_clock_top", lambda rect: got.append(real(rect)) or got[-1])
  settle_in(page, monkeypatch, page.view, limit, set_kph)
  boxes, rect = got[-1], page.view._content_rect
  assert len(boxes) == 5  # the number, MAX, the limit display's number and reason, the line
  theirs, ours = boxes[:2], boxes[2:]
  assert not any(overlaps(a, b) for a in ours for b in theirs)  # the limit display and the line clear of the number and MAX
  assert not any(overlaps(a, b) for i, a in enumerate(ours) for b in ours[i + 1:])  # and of each other
  x, y = limit_place(rect, set_kph)
  line = boxes[-1]
  assert line.y == pytest.approx(y + 112 + BELOW_GAP) and line.y + line.height <= rect.y + rect.height - BELOW_BOTTOM + 1e-3  # under it
  assert rect.x + BELOW_LEFT - 1e-3 <= line.x and line.x + line.width <= rect.x + rect.width - BELOW_RIGHT + 1e-3  # 'MAX' .. x 489
  number, reason = boxes[2:4]
  assert x <= min(number.x, reason.x) and max(number.x + number.width, reason.x + reason.width) <= x + 136  # in the limit display's place


@headless
@pytest.mark.parametrize("set_kph", [82.0, 100.0, 120.0], ids=["82", "100", "120"])
def test_7_driving_page_the_line_from_the_limit_displays_left_ink_line(page, monkeypatch, set_kph):  # noqa: F811
  monkeypatch.setattr(ui_state, "screen_mode", SCREEN_MODE_DRIVING)
  settle_in(page, monkeypatch, page.view, NO_LIMIT, set_kph)
  hud = page.view._hud_renderer
  with_line = page.frame()
  with monkeypatch.context() as patch:  # the next frame, the same messages, the line not drawn (the limit display and MAX as drawn)
    patch.setattr(hud._kova_section, "_below", lambda *a, **k: None)
    patch.setattr(hud._kova_section, "_stack", lambda *a, **k: None)
    patch.setattr(hud._kova_section, "_draw", lambda *a, **k: rl.Rectangle(0, 0, 0, 0))
    page.now[0] -= 0.05
    without = page.frame()
  rect = page.view._content_rect
  x, _ = limit_place(rect, set_kph)
  left, inks = limit_ink(without, x), line_inks(without, with_line)
  assert inks and (all(abs(ink - left) <= 1 for ink in inks) or max(inks) < left - 1)  # on the limit display's left line (or left of it at 26 px)
  assert kept(without, with_line)  # the number, MAX, the limit display, the torque bar and the dot as without the line
  assert (without[..., 0].astype(int) - without[..., 2].astype(int) > 100).any()  # the limit display ('90 SECTION', yellow) drawn


@headless
def test_7_the_clock_hides_while_they_show_and_comes_back_in_its_place(page, monkeypatch):  # noqa: F811
  monkeypatch.setattr(ui_state, "screen_mode", SCREEN_MODE_CLOCK)
  page.offsets.append((60, 16))  # the clock at the top: under the number, the limit display and the line
  page.view._hud_renderer._kova_section.sm = navigation = Navigation()
  page.feed.set_kph = 82.0
  for _ in range(80):
    page.frame()
  place, hud = page.view._clock_view.offset, page.view._hud_renderer
  assert place == (60, 16) and page.glyphs[-1] == gui_app.frame
  navigation.record = ZONE
  inside = []
  for _ in range(40):
    page.frame()
    inside.append((page.glyphs[-1] == gui_app.frame, hud._set_speed_alpha >= 1e-2))
  assert inside[0] == (True, False)  # the frame the zone is read: the clock alone (B: the set on from the next frame, as it was)
  assert all(number and not clock for clock, number in inside[1:])  # then the set over the clock: hidden
  navigation.record = None
  after = []
  for _ in range(30):
    page.frame()
    after.append((page.glyphs[-1] == gui_app.frame, page.view._clock_view.offset))
  back = [clock for clock, _ in after].index(True)
  assert 0 < back <= 20 and all(clock for clock, _ in after[back:]) and all(offset == place for _, offset in after)


@headless
def test_7_comma_3x_the_limit_box_and_the_block_in_their_places(app, monkeypatch):  # noqa: F811
  from openpilot.selfdrive.ui.onroad import hud_renderer as big
  from openpilot.kovapilot.tests.test_limit_display_1211 import ui
  three = big.HudRenderer()
  assert three._kova_limit.zone == three._kova_section.zone_kph  # big_speed_set gives it (no line in the stock file)
  drawn = []
  for module in (limit_hud, section_hud):
    monkeypatch.setattr(module.rl, "draw_text_ex", lambda font, text, pos, *a: drawn.append(("text", text, pos.x, pos.y)))
    monkeypatch.setattr(module.rl, "draw_rectangle_rounded", lambda box, *a: drawn.append(("box", box.x, box.y, box.width, box.height)))
  monkeypatch.setattr(limit_hud.rl, "draw_rectangle_rounded_lines_ex", lambda *a: None)
  monkeypatch.setattr(ui_state, "status", UIStatus.ENGAGED)
  rect = rl.Rectangle(0, 0, 2160, 1080)
  three.is_cruise_set = True
  three._kova_section.sm = navigation = Navigation()
  navigation.record = ZONE
  result = {}
  for rule in (True, False):
    three._kova_limit.zone = three._kova_section.zone_kph if rule else None
    drawn.clear()
    next(app)
    state = ui(0, ld.NONE, set_kph=82.0)
    three._kova_limit.draw_big(rect, state)
    three._kova_section.draw_big(rect, state)
    result[rule] = list(drawn)
  texts = [item[1] for item in result[True] if item[0] == "text"]
  assert texts[:2] == ["90", "SECTION"] and any(text.startswith("SECTION AVG 77") for text in texts)
  limit_box = result[True][0][1:]
  assert limit_box == (60 + (172 - 200) // 2 + 200 + 24, 45, 220, 204)  # 24 px right of the set speed box, as before
  block_new = [item for item in result[True] if item[0] == "box"][-1]
  block_before = [item for item in result[False] if item[0] == "box"][-1]
  assert block_new == block_before and block_new[1] >= limit_box[0] + limit_box[2] + 24  # the block in the same place, right of it
  assert [item[1] for item in result[False] if item[0] == "text"][0].startswith("SECTION AVG")  # before: no limit box


# ---- ⑧ the zone ends and starts ------------------------------------------------------------------------------------------------
@headless
@MODES
@pytest.mark.parametrize("target", [NO_LIMIT, (90, ld.CAMERA)], ids=["no_target", "camera90"])
def test_8_the_zone_ends_the_limit_display_goes_in_the_frame_the_line_goes(page, monkeypatch, mode, target):  # noqa: F811
  monkeypatch.setattr(ui_state, "screen_mode", mode)
  page.now[0] = 1000.0
  page.feed.limit, page.feed.set_kph = target, 100.0
  monkeypatch.setattr(ui_state, "status", UIStatus.ENGAGED)
  view = page.new_view()
  view._hud_renderer._kova_section.sm = navigation = Navigation()
  navigation.record = ZONE
  frame = watch(monkeypatch, view)
  for _ in range(80):
    frame(page)
  rows = []
  for index in range(30):
    if index == 10:
      navigation.record = None  # the zone ends (the plan's target, if any, stays: its own tail)
    rows.append(frame(page))
  view.close()
  assert all(row.max and row.section and row.text == "90 SECTION" for row in rows[:10])
  assert not any(row.section for row in rows[10:])  # the line goes in that frame
  if target == NO_LIMIT:
    assert not any(row.limit for row in rows[10:])  # and the limit display with it
    numbers = [row.max for row in rows[10:]]
    assert numbers == sorted(numbers, reverse=True) and not numbers[-1]  # the set speed number's own fade as before
  else:  # its zone number goes with the line: the target as before outside a zone from that frame
    assert all(row.max and row.text == "90 CAMERA" for row in rows[10:])


@headless
@MODES
def test_8_the_zone_starts_the_limit_display_comes_with_max(page, monkeypatch, mode):  # noqa: F811
  monkeypatch.setattr(ui_state, "screen_mode", mode)
  page.now[0] = 1000.0
  page.feed.limit, page.feed.set_kph = NO_LIMIT, 82.0
  monkeypatch.setattr(ui_state, "status", UIStatus.ENGAGED)
  view = page.new_view()
  view._hud_renderer._kova_section.sm = navigation = Navigation()
  frame = watch(monkeypatch, view)
  for _ in range(100):  # outside a zone, the set speed number faded out
    frame(page)
  navigation.record = ZONE
  rows = [frame(page) for _ in range(10)]
  view.close()
  # the frame the zone is read: the set not on yet (B: from the frame after it, speed_set_on as it was) — no limit display without MAX
  assert not rows[0].limit and not rows[0].max
  assert all(row.max and row.limit and row.section and row.text == "90 SECTION" for row in rows[1:])  # then the three together


@headless
@MODES
def test_8_random_drives_never_without_max_and_the_number_by_the_rule(page, monkeypatch, mode):  # noqa: F811
  monkeypatch.setattr(ui_state, "screen_mode", mode)
  rng = random.Random(1221)
  page.now[0] = 1000.0
  page.feed.limit, page.feed.set_kph = NO_LIMIT, 100.0
  view = page.new_view()
  view._hud_renderer._kova_section.sm = navigation = Navigation()
  frame = watch(monkeypatch, view)
  seen = {"section": 0, "lower": 0, "none": 0, "outside": 0}
  for _ in range(400):
    before = navigation.record
    if rng.random() < 0.05:
      page.feed.limit = rng.choice([NO_LIMIT, (60, ld.CAMERA), (90, ld.CAMERA), (30, ld.BUMP), (100, ld.ROAD_LIMIT)])
    if rng.random() < 0.05:
      navigation.record = rng.choice([ZONE, None, {**ZONE, "limitKph": 0}])
    if rng.random() < 0.03:
      page.feed.set_kph = rng.choice([0.0, 82.0, 100.0, 120.0])
    if rng.random() < 0.03:
      monkeypatch.setattr(ui_state, "status", rng.choice([UIStatus.ENGAGED, UIStatus.DISENGAGED, UIStatus.OVERRIDE]))
    row = frame(page)
    entering = before is None and navigation.record is not None  # the frame a zone is read first: the line's own read (B, as it was)
    assert row.max or not row.limit  # the limit display never without the set speed number
    assert row.max or not row.section or entering
    zone_kph = navigation.record["limitKph"] or None if navigation.record is not None else None
    target = page.feed.limit if 0 < page.feed.limit[0] < 255 and page.feed.limit[1] in REASONS else None
    want = zone_limit(target, zone_kph)
    if row.limit:
      assert row.text == f"{want[0]} {REASONS[want[1]]}"
      kind = "outside" if zone_kph is None else "section" if want[1] == ld.SECTION and want != target else "lower"
      seen[kind] += 1
    else:
      seen["none"] += 1
  view.close()
  assert all(count > 5 for count in seen.values()), seen
