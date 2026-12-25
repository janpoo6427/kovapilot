"""KOVA addon for selfdrive/ui/mici/onroad/augmented_road_view.py: the clock page (display.onroad_screen_mode 1, kova_clockimpl_1203)
of the comma four onroad view, as a mixin of the stock AugmentedRoadView (kova_up10_1215 5부, RESULT4 2절 '다음 차례' — 화면 hook).

The stock file keeps `class AugmentedRoadView(MiciRoadViewAddon, CameraView)`, `self._kova_init()` at the end of its __init__ and the
clock branch at the top of its onroad _render (`if ui_state.screen_mode == SCREEN_MODE_CLOCK: self._render_clock(); return`): the clock
takes the camera's place, so it is drawn in place of the stock view, not after it (no camera frames received or drawn). Same code as
when _render_clock was inside augmented_road_view.py.
KOVA: 콤마 four 시계 화면(믹스인) — 순정 augmented_road_view.py 는 __init__ 끝 한 줄 + _render 첫 갈래 세 줄(시계는 카메라 자리를 대신해 끝 hook 아님).
"""
import raylib_nb as rl

from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.kovapilot.display.screen_mode import CLOCK_BOTTOM_CLEAR, CLOCK_RIGHT_CLEAR, LocalClock
from openpilot.selfdrive.ui.mici.onroad import SIDE_PANEL_WIDTH
from openpilot.selfdrive.ui.mici.onroad.clock_route_view import ClockRouteView
from openpilot.selfdrive.ui.mici.onroad.clock_view import ClockView
from openpilot.selfdrive.ui.ui_state import ui_state


class MiciRoadViewAddon:
  def _kova_init(self):
    """The clock and its route view (kova_clockimpl_1203, kova_clockui_1203), made at the end of the stock __init__."""
    # KOVA kova_clocktz_1225 (janpoo 12/25 17:03:49 'A'): the clock's time zone follows display.clock_timezone as the UI reads it
    # (ui_state.clock_timezone, 5 times a second): 0 Korea (UTC+9, the default), 1 the comma's. KOVA: 시계 시간대 설정을 따름.
    self._clock_view = ClockView(clock=LocalClock(timezone=lambda: ui_state.clock_timezone))
    self._clock_route_view = ClockRouteView(self._navigation)

  def _render_clock(self):
    # KOVA display.onroad_screen_mode 1 (kova_clockimpl_1203): a clock where the camera was. The side panel and the alerts
    # stay. Route guidance takes the clock's whole area (ClockRouteView, kova_clockui_1203) in place of the route panel at
    # the right edge. While an alert is drawn, fading out included, neither is drawn and the clock keeps its place, so it
    # comes back where it was (janpoo 12/03 15:55, ① B). The camera frames are neither received nor drawn (the VisionIPC
    # clients stay for Driving), nor the path; the torque bar, the eGPU icon and the confidence ball are (kova_egpufix_1218).
    rl.draw_rectangle_rec(self.rect, rl.BLACK)
    self._update_calibration()

    alert_to_render, not_animating_out = self._alert_renderer.will_render()
    show_navigation = ui_state.navigation_enabled and ui_state.nav_destination_set and alert_to_render is None
    self._content_rect = rl.Rectangle(self.rect.x + SIDE_PANEL_WIDTH, self.rect.y, self.rect.width - SIDE_PANEL_WIDTH, self.rect.height)
    self._hud_renderer.set_wheel_critical_icon(alert_to_render is not None and not not_animating_out and
                                               alert_to_render.visual_alert == car.CarControl.HUDControl.VisualAlert.steerRequired)

    rl.begin_scissor_mode(int(self._content_rect.x), int(self._content_rect.y), int(self._content_rect.width), int(self._content_rect.height))
    # KOVA kova_limithudfix_1211 (janpoo 12/11 12:24:48, 12:33:49 '... 원래 위치에 보여도 괜찮어', 12:34:29, 12:52:45): the driving
    # page's top left (set speed, limit display) by its own code at its place first, neither under an alert. The clock hides only while
    # its ink overlaps theirs (placed as under an alert, so it comes back where it was); route guidance goes below them, its whole area
    # again without them. KOVA: 운전 화면 왼쪽 위(설정 속도·제한 표시)를 그 코드 그대로 같은 자리에 먼저(알림 밑 아님) — 글자가 겹칠
    # 때만 시계 숨김(같은 자리로 돌아옴), 길 안내는 그 밑으로 줄어 그림, 없으면 원래 크기.
    self._hud_renderer.set_can_draw_top_icons(alert_to_render is None)
    top = self._hud_renderer.render_clock_top(self._content_rect)
    # KOVA kova_egpufix_1218 (F1): the clock's area leaves the bottom and the right edge to the torque bar, the eGPU icon and the
    # confidence ball drawn below (screen_mode CLOCK_BOTTOM_CLEAR, CLOCK_RIGHT_CLEAR); route guidance keeps its area as before.
    # KOVA: 시계 칸 = 아래·오른쪽을 줄인 칸(막대·아이콘·공 자리) — 길 안내 칸은 그대로.
    clock_area = rl.Rectangle(self._content_rect.x, self._content_rect.y, self._content_rect.width - CLOCK_RIGHT_CLEAR,
                              self._content_rect.height - CLOCK_BOTTOM_CLEAR)
    if alert_to_render is not None:
      self._clock_view.hide_under_alert(clock_area)
    elif show_navigation:
      area = self._content_rect
      if top:  # 8 px under their ink: the route view keeps its 16 px margin inside the area
        bottom = max(box.y + box.height for box in top) - 8
        area = rl.Rectangle(area.x, bottom, area.width, area.y + area.height - bottom)
      self._clock_route_view.render(area)
    elif top:
      self._clock_view.render_clear_of(clock_area, top)
    else:
      self._clock_view.render(clock_area)
    # KOVA kova_egpufix_1218 (janpoo 12/18 18:35:55 글 1583417520516505601, 3 A·4 A): the torque bar, the eGPU icon and the confidence
    # ball where and as the driving page draws them (stock augmented_road_view.py _render: the bar hidden under a critical alert, the
    # ball while an alert is drawn); not with route guidance (its view as before).
    # KOVA: 시계 화면에도 막대·eGPU 아이콘·확신 공(critical 경고면 막대·경고 동안 공 숨김) — 길 안내 동안은 그대로.
    if not show_navigation:
      self._hud_renderer.set_torque_bar_hidden(alert_to_render is not None and alert_to_render.status == log.SelfdriveState.AlertStatus.critical)
      self._hud_renderer.render_clock_bottom(self._content_rect)
      self._confidence_ball.set_hidden(alert_to_render is not None and not not_animating_out)
      self._confidence_ball.render(self._content_rect)
    self._alert_renderer.render(self._content_rect)
    rl.end_scissor_mode()

    self._render_left_panel(False)
    self._bookmark_icon.render(self.rect)
