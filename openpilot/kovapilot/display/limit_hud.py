"""KOVA kova_limithudimpl_1211 (janpoo 12/11 08:15:59 '4.제한 기간 동안 화면에 B로 표시되고 화면에 계속 보이길 바랍니다. 현대 기아도
마찬가지입니다.', 09:13:08 '3. A' the comma screen only): draws longitudinalPlan.kovaLimitTargetKph and kovaLimitReason
(kovapilot/longitudinal/limit_display.py) next to the set speed, the set speed itself as before:
- comma 3/3X (selfdrive/ui/onroad/hud_renderer.py): a box like the set speed box on its right;
- comma four (selfdrive/ui/mici/onroad/hud_renderer.py): right of the set speed number (also while that number is hidden, it
  shows 2.5 s after a change), under it when the screen is too narrow (navigation panel); not under an alert.
The number in the set speed's unit; the reason in English with the UI fonts, as the other KOVA comma screen text (the clock's MON):
the UI's Korean font has only the letters of its translations (no '턱' of 방지턱, no '커' of 커브), so Korean words would miss letters.
KOVA: 콤마 화면 설정 속도 옆에 목표 숫자·까닭(설정 숫자 손 0) — 까닭은 영어(화면 한글 글꼴에 '턱'·'커' 가 없음).
"""
import raylib_nb as rl

from openpilot.kovapilot.longitudinal.limit_display import BUMP, CAMERA, CURVE, NAV_TURN, ROAD_LIMIT, SECTION
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached

# KOVA: 카메라·구간·방지턱·도로 제한·커브·회전
REASONS = {CAMERA: "CAMERA", SECTION: "SECTION", BUMP: "BUMP", ROAD_LIMIT: "LIMIT", CURVE: "CURVE", NAV_TURN: "TURN"}
NUMBER_COLOR, REASON_COLOR, BOX_COLOR = rl.Color(255, 200, 0, 255), rl.Color(255, 255, 255, 230), rl.Color(0, 0, 0, 166)


class LimitHud:
  def shown(self, ui_state) -> tuple[str, int] | None:
    """(number in the screen's unit, reason) of the last longitudinalPlan while onroad, else None."""
    plan = ui_state.sm['longitudinalPlan'] if ui_state.started and ui_state.received_since_started('longitudinalPlan') else None
    if plan is None or plan.kovaLimitReason not in REASONS or not 0 < plan.kovaLimitTargetKph < 255:
      return None
    return str(round(plan.kovaLimitTargetKph * (1.0 if ui_state.is_metric else 0.621371))), plan.kovaLimitReason

  def _draw(self, x: float, y: float, width: float, number: str, reason: int, sizes: tuple[int, int, int, int]) -> None:
    """The number and the reason centered in width from x; sizes: number size, reason size, their y offsets."""
    for text, weight, size, top, color in ((number, FontWeight.BOLD, sizes[0], sizes[2], NUMBER_COLOR),
                                           (REASONS[reason], FontWeight.SEMI_BOLD, sizes[1], sizes[3], REASON_COLOR)):
      font = gui_app.font(weight)
      rl.draw_text_ex(font, text, rl.Vector2(x + (width - measure_text_cached(font, text, size).x) / 2, y + top), size, 0, color)

  def draw_big(self, rect: rl.Rectangle, ui_state) -> None:
    """comma 3/3X: a 220 x 204 box 24 px right of the set speed box (hud_renderer._draw_set_speed: x 60, y 45, 200 or 172 wide)."""
    if (shown := self.shown(ui_state)) is not None:
      set_width = 200 if ui_state.is_metric else 172
      box = rl.Rectangle(rect.x + 60 + (172 - set_width) // 2 + set_width + 24, rect.y + 45, 220, 204)
      rl.draw_rectangle_rounded(box, 0.35, 10, BOX_COLOR)
      rl.draw_rectangle_rounded_lines_ex(box, 0.35, 10, 6, NUMBER_COLOR)
      self._draw(box.x, box.y, box.width, *shown, (90, 40, 77, 27))

  def draw_mici(self, rect: rl.Rectangle, ui_state) -> None:
    """comma four: a 136 x 112 box right of the set speed number (mici hud_renderer._draw_set_speed: x 17, Inter Bold 112), under it
    when that does not fit."""
    if (shown := self.shown(ui_state)) is not None:
      set_kph = ui_state.sm['carState'].vCruiseCluster
      set_text = str(round(set_kph * (1.0 if ui_state.is_metric else 0.621371))) if 0 < set_kph < 255 else "–"
      x, y = rect.x + 17 + measure_text_cached(gui_app.font(FontWeight.DISPLAY), set_text, 112).x + 8, rect.y + 6
      if x + 136 > rect.x + rect.width:
        x, y = rect.x + 9, rect.y + 156
      rl.draw_rectangle_rounded(rl.Rectangle(x, y, 136, 112), 0.3, 10, BOX_COLOR)
      self._draw(x, y, 136, *shown, (64, 30, 0, 72))
