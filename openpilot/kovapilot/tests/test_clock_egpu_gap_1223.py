"""시계 글자를 eGPU 아이콘에서 16 px 넘게 띄움 (kova_clockgap_1223, janpoo 12/23 14:11:21 글 1585162881089929349 '시계가 egpu 아이콘하고
너무 붙어 있는 상태가 있거든, 조금 간격을 뒀으면해').

The comma four's clock page draws the eGPU icon at the bottom left (stock hud_renderer._draw_model_source: x + 14, 10 px above the
bottom; green 48 x 36 connected, orange 61 x 36 uncompiled or failed). At every whole pixel place place_block can give the clock in its
area (screen_mode CLOCK_BOTTOM_CLEAR, CLOCK_RIGHT_CLEAR) and with every weekday on the date line, the clock's ink keeps 16 px of no ink
or more (CLOCK_MARGIN, the clock's own margin in its area) from the green and the orange icon's ink. Drawn headless with the real
widgets, as test_clock_screen_widgets_1218 (its 4 px check of the bar, the icons and the ball stays as it is).
KOVA: 시계가 갈 수 있는 모든 자리·모든 요일에서 시계 글자와 eGPU 아이콘(초록·주황) 잉크 사이 빈칸 16 px 이상.
"""
import time

import numpy as np

import raylib_nb as rl

from openpilot.kovapilot.display.screen_mode import CLOCK_BOTTOM_CLEAR, CLOCK_MARGIN, CLOCK_RIGHT_CLEAR, WEEKDAYS, LocalClock
from openpilot.kovapilot.tests.test_clock_screen_widgets_1218 import alone, grown
from openpilot.kovapilot.tests.test_clock_view import FIXED, app, sm  # noqa: F401 (the fixtures)
from openpilot.kovapilot.tests.test_limit_display_clock_1211 import CONTENT, page  # noqa: F401 (the fixture)
from openpilot.selfdrive.ui.ui_state import ChestnutState, ui_state

CLOCK_AREA = rl.Rectangle(CONTENT.x, CONTENT.y, CONTENT.width - CLOCK_RIGHT_CLEAR, CONTENT.height - CLOCK_BOTTOM_CLEAR)
GAP = 16  # px of no ink at least between the clock and the eGPU icon (as CLOCK_MARGIN)


def test_every_place_of_the_clock_keeps_16_px_from_the_egpu_icon(app, page, monkeypatch):  # noqa: F811
  monkeypatch.setattr(ui_state, "_update_chestnut_state", lambda: None)
  monkeypatch.setattr(ui_state, "chestnut_state", ChestnutState.ACTIVE)
  hud = page.view._hud_renderer
  for _ in range(80):  # the icon settled (its alpha filter), the set speed gone
    page.frame()
  green = alone(app, lambda: hud._draw_model_source(CONTENT)).max(axis=2) > 40
  monkeypatch.setattr(ui_state, "chestnut_state", ChestnutState.UNCOMPILED)
  orange = alone(app, lambda: hud._draw_model_source(CONTENT)).max(axis=2) > 40
  assert green.sum() > 200 and orange.sum() > 200
  near = {"green": grown(green, GAP), "orange": grown(orange, GAP)}  # within GAP px of their ink
  touching = []
  for day, weekday in enumerate(WEEKDAYS):  # only the weekday changes the date line's width (the digits keep their cells)
    clock_view = page.new_view()._clock_view
    moment = time.struct_time((*FIXED[:6], day, *FIXED[7:]))
    clock_view._clock = LocalClock(localtime=lambda moment=moment: moment, time_valid=lambda: True)
    page.offsets[:] = [(CLOCK_MARGIN, CLOCK_MARGIN)]
    ink = alone(app, lambda clock_view=clock_view: clock_view.render(CLOCK_AREA)).max(axis=2) > 40
    assert ink.sum() > 1000 and clock_view.offset == (CLOCK_MARGIN, CLOCK_MARGIN) and clock_view.text[1].endswith(weekday)
    ys, xs = np.nonzero(ink)
    x0, y0 = xs.min() - int(CLOCK_AREA.x) - CLOCK_MARGIN, ys.min() - int(CLOCK_AREA.y) - CLOCK_MARGIN  # its ink from its block's top left
    shape = ink[ys.min():ys.max() + 1, xs.min():xs.max() + 1]
    width, height = clock_view.block_size
    places = [(dx, dy) for dx in range(CLOCK_MARGIN, int(CLOCK_AREA.width) - CLOCK_MARGIN - width + 1)
              for dy in range(CLOCK_MARGIN, int(CLOCK_AREA.height) - CLOCK_MARGIN - height + 1)]
    assert places
    for dx, dy in places:
      left, top = int(CLOCK_AREA.x) + dx + x0, int(CLOCK_AREA.y) + dy + y0
      assert left >= 0 and top >= 0 and left + shape.shape[1] <= green.shape[1] and top + shape.shape[0] <= green.shape[0]
      for name, mask in near.items():
        if (shape & mask[top:top + shape.shape[0], left:left + shape.shape[1]]).any():
          touching.append((weekday, name, dx, dy))
  count = len(touching)  # no place of the clock within 16 px of the green or the orange icon, on any weekday
  assert count == 0, f"{count} (weekday, icon, dx, dy) within {GAP} px of an eGPU icon, e.g. {touching[:4]}"
