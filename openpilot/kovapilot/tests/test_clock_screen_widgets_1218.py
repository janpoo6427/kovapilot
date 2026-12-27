"""시계 화면 조향 막대·eGPU 아이콘·확신 공 (kova_egpufix_1218, janpoo 12/18 18:35:55 글 1583417520516505601 '시계화면에서도 조향바랑
모델 인식게이지도 표시됐으면해', 부모 18:38 계획 '3 A·4 A F1' → 18:40:10 글 1583418591515254898 승인).

The comma four's clock page (kovapilot/addon/mici_augmented_road_view._render_clock) draws the torque bar, the eGPU icon and the
confidence ball where and as the driving page does (stock augmented_road_view._render: the bar hidden under a critical alert, the ball
while an alert is drawn); the clock's area leaves the page's bottom CLOCK_BOTTOM_CLEAR and right CLOCK_RIGHT_CLEAR px to them (F1): at
every place place_block can pick in it, the clock's ink keeps 4 px or more from the bar's, the icons' (green and orange) and the ball's
band (its x range, the whole height). With route guidance the clock page is as before: the route view's area, no bar, icon or ball.
Drawn headless with the real widgets.
KOVA: 시계 화면에도 막대·eGPU 아이콘·확신 공(주행 화면과 같은 규칙) · 시계 칸 F1(모든 자리 4 px 넘게 — 기하) · 길 안내 갈래 그대로.
"""
import numpy as np
import pytest

import raylib_nb as rl

from openpilot.kovapilot.display.screen_mode import CLOCK_BOTTOM_CLEAR, CLOCK_MARGIN, CLOCK_RIGHT_CLEAR, SCREEN_MODE_CLOCK, SCREEN_MODE_DRIVING
from openpilot.kovapilot.tests.test_clock_view import ALERTS, app, sm  # noqa: F401 (the fixtures)
from openpilot.kovapilot.tests.test_limit_display_clock_1211 import CONTENT, RECT, page  # noqa: F401 (the fixture)
from openpilot.selfdrive.ui.ui_state import ChestnutState, ui_state

CLOCK_AREA = rl.Rectangle(CONTENT.x, CONTENT.y, CONTENT.width - CLOCK_RIGHT_CLEAR, CONTENT.height - CLOCK_BOTTOM_CLEAR)
GAP = 4  # px of no ink at least between the clock and each of them


def box(r):
  return (r.x, r.y, r.width, r.height)


def spy(monkeypatch, obj, name, log, key):
  real = getattr(obj, name)
  monkeypatch.setattr(obj, name, lambda *a, **k: log.append((key, a)) or real(*a, **k))


class FixedFilter:
  """the confidence ball's height (1: top, 0: bottom)"""
  def __init__(self, x):
    self.x = x

  def update(self, *_a, **_k):
    return self.x


def test_the_clock_page_draws_the_bar_the_icon_and_the_ball(page, monkeypatch):  # noqa: F811
  monkeypatch.setattr(ui_state, "_update_chestnut_state", lambda: None)
  monkeypatch.setattr(ui_state, "chestnut_state", ChestnutState.ACTIVE)
  view, hud = page.view, page.view._hud_renderer
  log = []
  spy(monkeypatch, hud._torque_bar, "render", log, "bar")
  spy(monkeypatch, hud, "_draw_model_source", log, "icon")
  spy(monkeypatch, view._confidence_ball, "render", log, "ball")
  for _ in range(60):
    count = len(log)
    page.frame()
    frame = log[count:]
    assert [key for key, _ in frame] == ["bar", "icon", "ball"]  # each frame, where the driving page draws them (its content rect)
    assert all(box(args[0]) == box(CONTENT) for _, args in frame)
  clock = [call for call in page.calls if call[0] == "ClockView"]
  assert clock and all(box(call[2][0]) == box(CLOCK_AREA) for call in clock)  # the clock in its area clear of them (F1)


@pytest.mark.parametrize("kind", ["none", *sorted(ALERTS)])
def test_alerts_hide_the_bar_and_the_ball_as_on_the_driving_page(page, monkeypatch, kind):  # noqa: F811
  driving = page.new_view()
  hidden = {"clock": [], "driving": []}
  for name, view in (("clock", page.view), ("driving", driving)):
    spy(monkeypatch, view._hud_renderer, "set_torque_bar_hidden", hidden[name], "bar")
    spy(monkeypatch, view._confidence_ball, "set_hidden", hidden[name], "ball")
  for i in range(90):
    page.feed.alert = ALERTS[kind] if kind != "none" and 20 <= i < 50 else None  # an alert from the 20th frame, gone at the 50th
    ui_state.screen_mode = SCREEN_MODE_CLOCK
    page.frame()
    ui_state.screen_mode = SCREEN_MODE_DRIVING
    driving.render(RECT)
  assert hidden["clock"] == hidden["driving"]  # frame for frame as the stock driving page (augmented_road_view._render)
  bar = [args[0] for key, args in hidden["clock"] if key == "bar"]
  ball = [args[0] for key, args in hidden["clock"] if key == "ball"]
  assert len(bar) == len(ball) == 90
  assert any(bar[20:50]) == (kind == "critical") and not any(bar[:20]) and not bar[-1]  # the bar hidden under a critical alert only
  assert any(ball[20:50]) == (kind != "none") and not any(ball[:20]) and not ball[-1]  # the ball while an alert is drawn


def test_route_guidance_on_the_clock_page_as_before(page, monkeypatch):  # noqa: F811
  page.feed.route = True
  view, hud = page.view, page.view._hud_renderer
  log = []
  spy(monkeypatch, hud._torque_bar, "render", log, "bar")
  spy(monkeypatch, hud, "_draw_model_source", log, "icon")
  spy(monkeypatch, view._confidence_ball, "render", log, "ball")
  for _ in range(120):
    page.frame()
  assert not log  # none of the three with route guidance (kova_egpufix_1218 leaves that branch as it was)
  routes = [call for call in page.calls if call[0] == "ClockRouteView"]
  assert routes and box(routes[-1][2][0]) == box(CONTENT)  # its whole area once the set speed is gone, as before (not the clock's F1 area)


def alone(app, draw):  # noqa: F811
  """the ink of draw() alone in a new black frame (the screen top row first)"""
  next(app)
  rl.clear_background(rl.BLACK)
  draw()
  return np.flipud(rl.cpu.screen()[..., :3]).copy()


def grown(mask, px):
  """mask grown by px in every direction (Chebyshev)"""
  out = mask.copy()
  for _ in range(px):
    padded = np.pad(out, 1)
    rows = padded[:, :-2] | padded[:, 1:-1] | padded[:, 2:]
    out = rows[:-2] | rows[1:-1] | rows[2:]
  return out


def test_every_place_of_the_clock_keeps_clear_of_the_bar_the_icons_and_the_ball(app, page, monkeypatch):  # noqa: F811
  monkeypatch.setattr(ui_state, "_update_chestnut_state", lambda: None)
  monkeypatch.setattr(ui_state, "chestnut_state", ChestnutState.ACTIVE)
  view, hud = page.view, page.view._hud_renderer
  for _ in range(80):  # the bar, the icon and the ball settled (alpha filters), the set speed gone
    page.frame()
  bar = alone(app, lambda: hud._torque_bar.render(CONTENT)).max(axis=2) > 8
  green = alone(app, lambda: hud._draw_model_source(CONTENT)).max(axis=2) > 40
  monkeypatch.setattr(ui_state, "chestnut_state", ChestnutState.UNCOMPILED)
  orange = alone(app, lambda: hud._draw_model_source(CONTENT)).max(axis=2) > 40
  ball = np.zeros_like(bar)
  for height in (1.0, 0.0):
    monkeypatch.setattr(view._confidence_ball, "_confidence_filter", FixedFilter(height))
    ball |= alone(app, lambda: view._confidence_ball.render(CONTENT)).max(axis=2) > 40
  assert bar.sum() > 500 and green.sum() > 200 and orange.sum() > 200 and ball.sum() > 500
  xs = np.nonzero(ball.any(axis=0))[0]
  band = np.zeros_like(ball)
  band[:, xs.min():xs.max() + 1] = True  # the ball's band: its x range, the whole height (anywhere it goes)
  near = grown(bar | green | orange | band, GAP)  # within GAP px of their ink
  clock_view = page.new_view()._clock_view
  page.offsets[:] = [(CLOCK_MARGIN, CLOCK_MARGIN)]
  ink = alone(app, lambda: clock_view.render(CLOCK_AREA)).max(axis=2) > 40
  assert ink.sum() > 1000
  ys, xs = np.nonzero(ink)
  x0, y0 = xs.min() - int(CLOCK_AREA.x) - CLOCK_MARGIN, ys.min() - int(CLOCK_AREA.y) - CLOCK_MARGIN  # its ink from its block's top left
  shape = ink[ys.min():ys.max() + 1, xs.min():xs.max() + 1]
  width, height = clock_view.block_size
  places = [(dx, dy) for dx in range(CLOCK_MARGIN, int(CLOCK_AREA.width) - CLOCK_MARGIN - width + 1)
            for dy in range(CLOCK_MARGIN, int(CLOCK_AREA.height) - CLOCK_MARGIN - height + 1)]
  assert len(places) == 1880  # every whole pixel place of the two line block in the F1 area (47 x 40)
  touching = []
  for dx, dy in places:
    left, top = int(CLOCK_AREA.x) + dx + x0, int(CLOCK_AREA.y) + dy + y0
    assert left >= 0 and top >= 0 and left + shape.shape[1] <= near.shape[1] and top + shape.shape[0] <= near.shape[0]
    if (shape & near[top:top + shape.shape[0], left:left + shape.shape[1]]).any():
      touching.append((dx, dy))
  assert touching == []  # no place of the clock within 4 px of the bar, the green or orange icon or the ball's band
