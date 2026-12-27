"""eGPU 아이콘 남김 (kova_egpufix_1218, janpoo 12/18 18:35:21 글 1583417378836840499 '4d28fd9 커밋 상태인데 수정한 egpu 표시가 안나오던데?',
부모 18:38 계획 '1 B' → 18:40:10 글 1583418591515254898 승인).

The comma four's eGPU icon (stock mici hud_renderer._draw_model_source, its KOVA line → MiciHudAddon._kova_chestnut_keep) stays on after
the 2.5 s (SET_SPEED_PERSISTENCE) that hid it: connected (green), FAILED and UNCOMPILED (orange), 2.5 s and 10 s after the change, on the
driving and the clock page (kova_egpufix_1218 draws it there too); LOADING blinks as before, DISCONNECTED draws nothing; its place and
size as before. Without the KOVA line (the stock rule) it is gone 2.5 s after the change. Drawn headless with the real widgets.
KOVA: eGPU 아이콘 — 연결·FAILED·UNCOMPILED 는 2.5 s·10 s 뒤에도 그림, LOADING 깜빡임·DISCONNECTED 안 그림·자리·크기 그대로(두 화면).
"""
import math

import pytest

import raylib_nb as rl

from openpilot.kovapilot.addon.mici_hud_renderer import MiciHudAddon
from openpilot.kovapilot.display.screen_mode import SCREEN_MODE_CLOCK, SCREEN_MODE_DRIVING
from openpilot.kovapilot.tests.test_clock_view import app, sm  # noqa: F401 (the fixtures)
from openpilot.kovapilot.tests.test_limit_display_clock_1211 import CONTENT, page  # noqa: F401 (the fixture)
from openpilot.selfdrive.ui.mici.onroad.hud_renderer import SET_SPEED_PERSISTENCE
from openpilot.selfdrive.ui.ui_state import ChestnutState, ui_state

KEPT = {ChestnutState.ACTIVE: "green", ChestnutState.FAILED: "orange", ChestnutState.UNCOMPILED: "orange"}
MODES = {"driving": SCREEN_MODE_DRIVING, "clock": SCREEN_MODE_CLOCK}
CHANGE = 1.0  # s from the start: LOADING before, the state after


def icons(page, monkeypatch, mode, state_at, seconds):  # noqa: F811
  """[(s from the start, the state, [(icon, x, y, scale, alpha) drawn], rl.get_time())] each frame of the page in mode, the state
  from state_at(s)"""
  monkeypatch.setattr(ui_state, "_update_chestnut_state", lambda: None)
  monkeypatch.setattr(ui_state, "screen_mode", mode)
  hud = page.view._hud_renderer
  names = ((hud._txt_chestnut, "loading"), (hud._txt_chestnut_orange, "orange"), (hud._txt_chestnut_green, "green"))
  drawn, frames = [], []
  real = rl.draw_texture_ex

  def draw(texture, pos, rotation, scale, tint, *rest):
    for icon, name in names:
      if texture is icon:
        drawn.append((name, pos.x, pos.y, scale, tint.a))
    return real(texture, pos, rotation, scale, tint, *rest)
  monkeypatch.setattr(rl, "draw_texture_ex", draw)
  start = page.now[0]
  for _ in range(int(round(seconds / 0.05))):
    t = page.now[0] + 0.05 - start  # the time of the frame page.frame() draws next
    state = state_at(t)
    monkeypatch.setattr(ui_state, "chestnut_state", state)
    count = len(drawn)
    page.frame()
    frames.append((t, state, drawn[count:], page.now[0]))
  return frames, hud


def changed_to(state):
  return lambda t: ChestnutState.LOADING if t < CHANGE - 1e-6 else state


@pytest.mark.parametrize("mode", sorted(MODES))
@pytest.mark.parametrize("state", sorted(KEPT, key=lambda s: s.name), ids=lambda s: s.name)
def test_connected_failed_and_uncompiled_stay_on_after_2_5_s(page, monkeypatch, mode, state):  # noqa: F811
  frames, hud = icons(page, monkeypatch, MODES[mode], changed_to(state), CHANGE + 10.5)
  icon = hud._txt_chestnut_green if KEPT[state] == "green" else hud._txt_chestnut_orange
  after = [(t, d) for t, _s, d, _now in frames if t >= CHANGE + SET_SPEED_PERSISTENCE + 0.5]
  assert after and after[-1][0] >= CHANGE + 10.0  # 2.5 s and 10 s after the change
  for t, d in after:
    assert [name for name, *_ in d] == [KEPT[state]], t  # drawn once in each frame, the green or orange icon
    _name, x, y, scale, alpha = d[0]
    assert (x, y, scale) == (CONTENT.x + 14, CONTENT.y + CONTENT.height - 10 - icon.height, 1.0)  # its place and size as before
    assert alpha >= 250  # opaque (opacity 1.0 by its alpha filter)


@pytest.mark.parametrize("mode", sorted(MODES))
@pytest.mark.parametrize("state", sorted(KEPT, key=lambda s: s.name), ids=lambda s: s.name)
def test_without_the_kova_line_it_goes_after_2_5_s_as_the_stock_rule(page, monkeypatch, mode, state):  # noqa: F811
  monkeypatch.setattr(MiciHudAddon, "_kova_chestnut_keep", lambda self: False)
  frames, _hud = icons(page, monkeypatch, MODES[mode], changed_to(state), CHANGE + 5.0)
  assert all(d for t, _s, d, _now in frames if CHANGE + 0.2 <= t < CHANGE + SET_SPEED_PERSISTENCE)  # shown after the change
  assert not any(d for t, _s, d, _now in frames if t >= CHANGE + SET_SPEED_PERSISTENCE + 1.0)  # then gone (its alpha filter faded out)


@pytest.mark.parametrize("mode", sorted(MODES))
def test_loading_blinks_as_before(page, monkeypatch, mode):  # noqa: F811
  frames, _hud = icons(page, monkeypatch, MODES[mode], lambda t: ChestnutState.LOADING, 4.0)
  alphas = []
  for t, _s, d, now in frames:
    assert [name for name, *_ in d] == ["loading"], t
    if t >= 1.0:  # its alpha filter settled: opacity 0.35 to 1.0 by rl.get_time() (hud_renderer._draw_model_source)
      opacity = 0.35 + 0.65 * (0.5 - 0.5 * math.cos(now * 6.0))
      assert abs(d[0][4] - 255 * opacity) <= 4, t
      alphas.append(d[0][4])
  assert min(alphas) <= 0.45 * 255 and max(alphas) >= 0.95 * 255  # it blinks


@pytest.mark.parametrize("mode", sorted(MODES))
def test_disconnected_draws_nothing(page, monkeypatch, mode):  # noqa: F811
  frames, _hud = icons(page, monkeypatch, MODES[mode], lambda t: ChestnutState.DISCONNECTED, 4.0)
  assert not any(d for _t, _s, d, _now in frames)
  frames, _hud = icons(page, monkeypatch, MODES[mode], lambda t: ChestnutState.ACTIVE if t < 2.0 else ChestnutState.DISCONNECTED, 4.0)
  assert all(d for t, _s, d, _now in frames if 0.5 <= t < 2.0)
  assert not any(d for t, _s, d, _now in frames if t >= 2.0)  # gone in the first frame after the disconnect, as before
