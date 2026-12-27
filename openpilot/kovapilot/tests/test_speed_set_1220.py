"""목표·제한·구간 평균 한 묶음 (kova_speedset_1220, janpoo 12/20 17:19:22 글 1584123033067716649 '콤마의 속도 표시가 이상해 구간 평균속도만
보일 때도 있고 목표 속도 없이 제한 속도와 평균만 보일 때도 있어. 목표속도 제한속도 평균은 셋트야 보일 때 같이 보이고 안보일때 같이
안보여야해 따로 켜지는 경우가 없게 해줘. 대신 제한속도와 구간속도 정보는 데이터에 따라 안나올 수는 있겠지').

The set speed number (MAX), the limit display and the section line follow one rule (kovapilot/display/speed_set.py speed_set_on):
on = the cruise set, engaged and (the set speed shown by its own rule — the comma four: 2.5 s after a change, the comma 3/3X: always —
or a limit number or (B) a section line); while on the set speed number always, the limit display and the section line when they have data; off none of
them. Drawn headless with the real widgets (test_limit_display_clock_1211's page) on the comma four, driving and clock pages:
① no limit number outside a zone: none of the three (past the 2.5 s of a change); a limit number but disengaged or the cruise off: none;
B: in a zone without a limit number the set speed number and the section line all through it
② a limit number in a zone: all three ③ a limit number outside a zone: the set speed and the limit display
④ no data, 2.5 s after a set speed change: the set speed number alone, then none
⑤ the limit number ending for a frame (the plan's 2 s tail covers gaps under 2 s): the limit display and the section line go and come in
the same frame, the set speed's own fade as before; in no frame of random drives the limit display or the section line without MAX.
The comma 3/3X: its LimitHud and SectionHud take the same rule (big_speed_set), the set speed box always drawn.
KOVA: 설정 속도 숫자·제한 표시·구간 줄 = 한 규칙 · 제한 숫자·구간 둘 다 없으면(바꾼 뒤 2.5초 밖) 셋 다 없음 ·
B 구간 안 = 설정 속도+구간 줄 · 꺼짐·크루즈 끔이면 셋 다 없음 ·
제한·구간은 값 있을 때만 · 깜빡일 때 제한·구간 같은 장에 같이 · 무작위 주행 어느 장에도 MAX 없는 제한·구간 0 · 3X 도 같은 규칙.
"""
import inspect
import random
from types import SimpleNamespace

import pytest

from openpilot.kovapilot.display import limit_hud, section_hud, speed_set
from openpilot.kovapilot.display.screen_mode import SCREEN_MODE_CLOCK, SCREEN_MODE_DRIVING
from openpilot.kovapilot.display.speed_set import big_speed_set, speed_set_on
from openpilot.kovapilot.longitudinal import limit_display as ld
from openpilot.kovapilot.tests.test_clock_view import app, sm  # noqa: F401 (the fixtures)
from openpilot.kovapilot.tests.test_limit_display_clock_1211 import page  # noqa: F401 (the fixture)
from openpilot.kovapilot.tests.test_popup_hides_limit_1216 import Spy
from openpilot.kovapilot.tests.test_section_fix_1214 import OK, Navigation, headless
from openpilot.selfdrive.ui.ui_state import UIStatus, ui_state

MODES = pytest.mark.parametrize("mode", [SCREEN_MODE_DRIVING, SCREEN_MODE_CLOCK], ids=["driving", "clock"])
LIMIT, NO_LIMIT = (30, ld.CAMERA), (0, ld.NONE)


def frame(spy, page, view):  # noqa: F811
  row = spy.frame(page, view)
  row.max = "MAX" in spy.texts  # the set speed number's MAX (mici hud_renderer._draw_set_speed draws it with the number)
  return row


def drive(page, monkeypatch, *, limit, zone, set_kph=100.0, status=UIStatus.ENGAGED, change=None, after=40):  # noqa: F811
  """a fresh view: 80 frames (4 s, past the 2.5 s after engaging and its fade out) without a limit number, then `after` frames with `limit` (and the set
  speed changed to `change`); kovaNavigation = zone all through (None: none). The rows of those frames."""
  page.now[0] = 1000.0
  page.feed.limit, page.feed.set_kph = NO_LIMIT, set_kph
  monkeypatch.setattr(ui_state, "status", status)
  view = page.new_view()
  view._hud_renderer._kova_section.sm = navigation = Navigation()
  navigation.record = zone
  spy = Spy(monkeypatch, view)
  for _ in range(80):
    frame(spy, page, view)
  page.feed.limit = limit
  if change is not None:
    page.feed.set_kph = change
  rows = [frame(spy, page, view) for _ in range(after)]
  view.close()
  return rows


def test_one_rule():
  for cruise_set in (False, True):
    for engaged in (False, True):
      for own in (False, True):
        for limit in (None, ("30", ld.CAMERA)):
          for section in (False, True):  # B: a section line turns it on as a limit number does
            on = speed_set_on(cruise_set=cruise_set, engaged=engaged, set_speed_own=own, limit=limit, section=section)
            assert on == (cruise_set and engaged and (own or limit is not None or section))


@headless
@MODES
def test_1_no_limit_number_no_zone_none_of_the_three(page, monkeypatch, mode):  # noqa: F811
  monkeypatch.setattr(ui_state, "screen_mode", mode)
  rows = drive(page, monkeypatch, limit=NO_LIMIT, zone=None)
  assert not any(row.max or row.limit or row.section for row in rows)


@headless
@MODES
def test_1_b_zone_without_limit_number_the_set_speed_and_the_section_line(page, monkeypatch, mode):  # noqa: F811
  # B: in a zone the set speed number comes with the section line all through it (before: the section line alone)
  monkeypatch.setattr(ui_state, "screen_mode", mode)
  rows = drive(page, monkeypatch, limit=NO_LIMIT, zone=OK)
  # KOVA kova_seclimit_1221 (janpoo 12/21 19:54:53 글 1584524556691963978 'B'): in a zone the limit display always has a number — the zone's limit as
  # SECTION without a limit number (none before). KOVA: 구간 안 = 제한 칸에 구간 제한 SECTION(옛 기대: 제한 칸 없음).
  assert all(row.max and row.section and row.limit for row in rows[1:])  # from the frame after the zone is read
  assert rows[0].max or not rows[0].section


@headless
@MODES
@pytest.mark.parametrize("how", ["disengaged", "cruise_off"])
def test_1_limit_number_but_disengaged_or_cruise_off_none_of_the_three(page, monkeypatch, mode, how):  # noqa: F811
  monkeypatch.setattr(ui_state, "screen_mode", mode)
  kwargs = {"status": UIStatus.DISENGAGED} if how == "disengaged" else {"set_kph": 0.0}
  rows = drive(page, monkeypatch, limit=LIMIT, zone=OK, **kwargs)
  assert not any(row.max or row.limit or row.section for row in rows)  # before: the limit display and the section line without MAX


@headless
@MODES
def test_2_limit_number_in_a_zone_all_three(page, monkeypatch, mode):  # noqa: F811
  monkeypatch.setattr(ui_state, "screen_mode", mode)
  rows = drive(page, monkeypatch, limit=LIMIT, zone=OK)
  assert all(row.max and row.limit and row.section for row in rows)


@headless
@MODES
def test_3_limit_number_outside_a_zone_the_set_speed_and_the_limit(page, monkeypatch, mode):  # noqa: F811
  monkeypatch.setattr(ui_state, "screen_mode", mode)
  rows = drive(page, monkeypatch, limit=LIMIT, zone=None)
  assert all(row.max and row.limit and not row.section for row in rows)


@headless
@MODES
def test_4_no_limit_number_no_zone_the_set_speed_alone_after_a_change(page, monkeypatch, mode):  # noqa: F811
  monkeypatch.setattr(ui_state, "screen_mode", mode)
  rows = drive(page, monkeypatch, limit=NO_LIMIT, zone=None, change=90.0, after=80)
  with_set = [i for i, row in enumerate(rows) if row.max]
  assert with_set and with_set == list(range(with_set[0], with_set[-1] + 1)) and with_set[0] <= 2  # from the change on, one stretch
  assert 45 <= len(with_set) <= 65 and not rows[-1].max  # its 2.5 s and the fade out as before
  assert not any(row.limit or row.section for row in rows)  # no data: the set speed number alone


@headless
@MODES
def test_5_limit_display_goes_and_comes_in_the_same_frame(page, monkeypatch, mode):  # noqa: F811
  monkeypatch.setattr(ui_state, "screen_mode", mode)
  for zone in (OK, None):
    page.now[0] = 1000.0
    page.feed.limit, page.feed.set_kph = LIMIT, 100.0
    view = page.new_view()
    view._hud_renderer._kova_section.sm = navigation = Navigation()
    navigation.record = zone
    spy = Spy(monkeypatch, view)
    for _ in range(80):
      frame(spy, page, view)
    rows = []
    for gap in (1, 3, 1, 10, 1):  # the limit number gone for `gap` frames, then back for 10
      page.feed.limit = NO_LIMIT
      rows += [("gap", frame(spy, page, view)) for _ in range(gap)]
      page.feed.limit = LIMIT
      rows += [("on", frame(spy, page, view)) for _ in range(10)]
    view.close()
    # KOVA kova_seclimit_1221 (janpoo 12/21 19:54:53 글 1584524556691963978 'B'): in a zone the zone's limit (SECTION) through the gaps of the number.
    # KOVA: 구간 안 = 목표가 끊긴 장에도 구간 제한 SECTION(옛 기대: 끊긴 장엔 제한 칸 없음).
    assert all(row.limit == (kind == "on" or zone is not None) for kind, row in rows)
    if zone is not None:  # B: in a zone the set speed number and the section line stay through the gaps
      assert all(row.section and row.max for kind, row in rows)
    else:  # outside a zone the set goes with the limit number: the set speed number's own fade as before
      assert not any(row.section for kind, row in rows) and all(row.max for kind, row in rows if kind == "on")


def test_5_the_plan_keeps_the_number_through_a_gap_under_its_tail():
  from openpilot.kovapilot.tests.test_limit_display_1211 import cp_of
  shown = ld.LimitDisplay(cp_of("hyundai"), 0.05)
  numbers = []
  for frames, candidate in ((20, (30.0, ld.CAMERA)), (30, None), (20, (30.0, ld.CAMERA)), (39, None)):
    for _ in range(frames):
      shown._show(candidate)
      numbers.append(shown.publish(subscribe=False)[0])
  assert all(number == 30 for number in numbers)  # 1.5 s and 1.95 s without a cap: still the number (END_HOLD_S 2 s)
  shown._show(None)
  assert shown.publish(subscribe=False) == (0, ld.NONE)  # at 2 s: gone, the set with it


@headless
@MODES
def test_no_limit_display_or_section_line_without_max_in_random_drives(page, monkeypatch, mode):  # noqa: F811
  monkeypatch.setattr(ui_state, "screen_mode", mode)
  rng = random.Random(1220)
  page.now[0] = 1000.0
  page.feed.limit, page.feed.set_kph = NO_LIMIT, 100.0
  view = page.new_view()
  view._hud_renderer._kova_section.sm = navigation = Navigation()
  spy = Spy(monkeypatch, view)
  seen = {"limit": 0, "section": 0, "none": 0}
  for _ in range(400):
    if rng.random() < 0.05:
      page.feed.limit = rng.choice([LIMIT, NO_LIMIT, (45, ld.SECTION), (80, ld.ROAD_LIMIT)])
    if rng.random() < 0.05:
      navigation.record = rng.choice([OK, None])
    if rng.random() < 0.03:
      page.feed.set_kph = rng.choice([0.0, 80.0, 100.0, 120.0])
    if rng.random() < 0.03:
      monkeypatch.setattr(ui_state, "status", rng.choice([UIStatus.ENGAGED, UIStatus.DISENGAGED, UIStatus.OVERRIDE]))
    row = frame(spy, page, view)
    assert row.max or not (row.limit or row.section)
    seen["limit"] += row.limit
    seen["section"] += row.section
    seen["none"] += not (row.max or row.limit or row.section)
  view.close()
  assert all(count > 10 for count in seen.values()), seen  # the drive went through all of them


# ---- the comma 3/3X ----------------------------------------------------------------------------------------------------------
def test_big_renderer_takes_the_same_rule(monkeypatch):
  from openpilot.selfdrive.ui.onroad import hud_renderer as big
  assert "self._kova_limit.speed_set = self._kova_section.speed_set = big_speed_set(self)" in inspect.getsource(big.HudRenderer.__init__)
  data = {"value": ("30", ld.CAMERA)}
  hud = SimpleNamespace(is_cruise_set=True, _kova_limit=SimpleNamespace(data=lambda state: data["value"]))
  rule = big_speed_set(hud)
  for status in UIStatus:
    for cruise_set in (False, True):
      for value in (None, ("30", ld.CAMERA)):
        monkeypatch.setattr(ui_state, "status", status)
        hud.is_cruise_set, data["value"] = cruise_set, value
        # the set speed box always drawn there: on while the cruise is set and engaged, a limit number or not
        assert rule() == (cruise_set and status != UIStatus.DISENGAGED)


def test_big_limit_and_section_drawn_only_while_on(monkeypatch):
  from openpilot.kovapilot.tests.test_limit_display_1211 import ui
  texts = []
  for module in (limit_hud, section_hud):
    monkeypatch.setattr(module.rl, "draw_text_ex", lambda font, text, *a: texts.append(text))
    monkeypatch.setattr(module.rl, "draw_rectangle_rounded", lambda *a: None)
    monkeypatch.setattr(module, "measure_text_cached", lambda font, text, size: SimpleNamespace(x=len(text) * size / 2, y=size))
    monkeypatch.setattr(module.gui_app, "font", lambda weight=None: None)
  monkeypatch.setattr(limit_hud.rl, "draw_rectangle_rounded_lines_ex", lambda *a: None)
  rect = limit_hud.rl.Rectangle(0, 0, 2160, 1080)
  for on in (False, True):
    limit, section = limit_hud.LimitHud(), section_hud.SectionHud()
    section.sm = navigation = Navigation()
    navigation.record = OK
    limit.speed_set = section.speed_set = lambda on=on: on
    state = ui(30, ld.CAMERA)
    state.started = True
    texts.clear()
    limit.draw_big(rect, state)
    section.draw_big(rect, state)
    assert ("30" in texts and any(text.startswith("SECTION AVG") for text in texts)) == on
    assert bool(texts) == on


def test_speed_set_is_drawing_only():
  source = inspect.getsource(speed_set)
  assert "messaging" not in source and "Params" not in source and "plan." not in source
