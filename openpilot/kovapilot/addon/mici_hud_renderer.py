"""KOVA addon for selfdrive/ui/mici/onroad/hud_renderer.py: the clock page's top left of the comma four HUD, as a mixin of the stock
HudRenderer (kova_up10_1215 5부, RESULT4 2절 '다음 차례' — 화면 hook).

The stock file keeps `class HudRenderer(MiciHudAddon, Widget)`, LimitHud/SectionHud made in __init__, the limit display and the
section line at the end of its _render (three lines marked # KOVA), the set speed shown with the limit display in _draw_set_speed and
our wheel rule (janpoo 12/16 12:41:53 '2. 핸들과 초록간격은 우리 규칙 그대로' — in place, drawn instead of comma's). Same code as when
render_clock_top was inside hud_renderer.py.
kova_up10_1215 6부 (janpoo 12/16 16:40:36 글 1582663726828494930 '1. B', RESULT5 8절 ①): while the comma 1.0 personality popup (#39554,
#39567: _draw_set_speed writes the level and 'driving personality' where the set speed is, 2.5 s after a change, fading in and out) is
drawn, our limit display (number, reason, shadow) and section line draw nothing where their ink is under it, and again in the first
frame without it; their place and ink go back as before (the clock page keeps its layout). Only drawing: the planner, its slowdown,
alerts and sounds are not touched. The stock file has no line for it: the stock __init__ makes the two (self._kova_limit = LimitHud(),
self._kova_section = SectionHud()) through the two properties here, which give them _kova_popup_ink.
KOVA: 콤마 four HUD 의 시계 화면 왼쪽 위 그리기(믹스인) — 순정 hud_renderer.py 는 _render 끝 세 줄 + 핸들·설정 속도 줄.
6부: 순정 1.0 성향 글이 보이는 동안(나타남·사라짐 포함) 그 밑에 걸리는 제한 숫자·까닭·구간 줄을 안 그림(자리는 그대로) — 감속은 그대로,
순정 파일 줄 0(아래 속성 둘이 순정 __init__ 의 두 줄을 받아 성향 글 상태를 읽게 함).
kova_egpufix_1218: the stock _draw_model_source keeps the eGPU icon on through _kova_chestnut_keep (its one line marked # KOVA), and
the clock page draws the torque bar and the icon through render_clock_bottom. KOVA: eGPU 아이콘 남김 · 시계 화면 막대·아이콘.
"""
import raylib_nb as rl

from openpilot.kovapilot.display.limit_hud import LimitHud, ink
from openpilot.kovapilot.display.section_hud import SectionHud
from openpilot.kovapilot.display.speed_set import speed_set_on
from openpilot.selfdrive.ui.ui_state import ChestnutState, UIStatus, ui_state
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached


class MiciHudAddon:
  # KOVA kova_up10_1215 6부: the stock __init__'s `self._kova_limit = LimitHud()` and `self._kova_section = SectionHud()` come here.
  @property
  def _kova_limit(self) -> LimitHud:
    return self.__dict__["_kova_limit"]

  @_kova_limit.setter
  def _kova_limit(self, hud: LimitHud) -> None:
    hud.popup_ink = self._kova_popup_ink
    hud.speed_set = self._kova_speed_set_on  # KOVA kova_speedset_1220: 묶음 규칙
    hud.zone = self._kova_zone  # KOVA kova_seclimit_1221: 구간 안 제한 칸(구간 제한 SECTION)
    self.__dict__["_kova_limit"] = hud

  @property
  def _kova_section(self) -> SectionHud:
    return self.__dict__["_kova_section"]

  @_kova_section.setter
  def _kova_section(self, hud: SectionHud) -> None:
    hud.popup_ink = self._kova_popup_ink
    hud.speed_set = self._kova_speed_set_on  # KOVA kova_speedset_1220: 묶음 규칙
    self.__dict__["_kova_section"] = hud

  # KOVA kova_speedset_1220 (janpoo 12/20 17:19:22 글 1584123033067716649 '셋트야 보일 때 같이 보이고 안보일때 같이 안보여야해'): the set
  # speed number (the stock _draw_set_speed's alpha, its one line marked # KOVA), the limit display and the section line follow this one
  # rule (speed_set.speed_set_on): the cruise set, engaged, and 2.5 s after a set speed change (recent: the stock _draw_set_speed's, not
  # the personality popup), a limit number or (B) a section line. KOVA: 설정 속도 숫자·제한 표시·구간 줄이 따르는 규칙 하나(순정 _draw_set_speed 는 한 줄).
  def _kova_speed_set_on(self, recent: bool | None = None) -> bool:
    from openpilot.selfdrive.ui.mici.onroad.hud_renderer import SET_SPEED_PERSISTENCE  # the stock file, which imports this one
    if recent is None:
      recent = 0 < rl.get_time() - self._set_speed_changed_time < SET_SPEED_PERSISTENCE
    return speed_set_on(cruise_set=self.is_cruise_set, engaged=ui_state.status != UIStatus.DISENGAGED,
                        set_speed_own=recent and not self._show_personality, limit=self._kova_limit.data(ui_state),
                        section=self._kova_section.has_line())  # B: 구간 줄도 켬

  def _kova_zone(self, state) -> int | None:
    """KOVA kova_seclimit_1221 (janpoo 12/21 19:54:53 글 1584524556691963978 'B'): LimitHud.zone — the section zone's limit this frame
    (SectionHud.zone_kph, the read the line draws). KOVA: 제한 칸이 쓰는 구간 제한(구간 줄과 같은 값)."""
    return self._kova_section.zone_kph(state)

  def _kova_popup_ink(self, rect: rl.Rectangle) -> list[rl.Rectangle]:
    """KOVA kova_up10_1215 6부: the line boxes of the personality popup _draw_set_speed drew in rect in this frame (none when it did
    not): it is drawn while its alpha filter is over 1e-2, by _render and render_clock_top only with the cruise set, the level at
    (x + 17, y + 6) in Inter Bold FONT_SIZES.personality and 'driving personality' at (x + 17, y + 88) in Semi Bold
    FONT_SIZES.max_speed (the stock _draw_set_speed; test_popup_hides_limit_1216 reads its source)."""
    from openpilot.selfdrive.ui.mici.onroad.hud_renderer import FONT_SIZES  # the stock file, which imports this one
    popup = getattr(self, "_personality_alpha_filter", None)
    if not self.is_cruise_set or popup is None or popup.x <= 1e-2:
      return []
    lines = ((self._font_bold, tr(self._personality), rect.y + 6, FONT_SIZES.personality),
             (self._font_semi_bold, tr("driving personality"), rect.y + 88, FONT_SIZES.max_speed))
    boxes = []
    for font, text, y, font_size in lines:
      size = measure_text_cached(font, text, font_size)
      boxes.append(rl.Rectangle(rect.x + 17, y, size.x, size.y))
    return boxes

  # KOVA kova_limithudfix_1211 (janpoo 12/11 12:33:49 '... 원래 위치에 보여도 괜찮어', 12:34:29 '굳이 새로 만들지 않고 같이 속도 표시
  # 코드를 같이 써도 된다는 뜻이야'): the clock page calls this page's own top left drawing as _render does — _update_state,
  # _draw_set_speed and the limit display (same place, size and times). Returns their ink: the clock hides under it, route guidance
  # goes below it. KOVA: 시계 화면이 운전 화면 왼쪽 위 그리기를 그대로 부름(같은 자리·크기·때) — 그린 글자 자리(잉크)를 줌.
  def render_clock_top(self, rect: rl.Rectangle) -> list[rl.Rectangle]:
    from openpilot.selfdrive.ui.mici.onroad.hud_renderer import FONT_SIZES, KM_TO_MILE  # the stock file, which imports this one
    self._update_state()
    boxes = []
    if self.is_cruise_set:
      self._draw_set_speed(rect)
      if self._set_speed_alpha >= 1e-2:  # the number and MAX where _draw_set_speed puts them
        text = str(round(self.set_speed * (1.0 if ui_state.is_metric else KM_TO_MILE)))
        boxes = [ink(rect.x + 17, rect.y - 4, measure_text_cached(self._font_display, text, FONT_SIZES.set_speed).x, FONT_SIZES.set_speed),
                 ink(rect.x + 25, rect.y + 109, measure_text_cached(self._font_semi_bold, tr("MAX"), FONT_SIZES.max_speed).x, FONT_SIZES.max_speed)]
    # KOVA kova_sectionfix_1214 (janpoo 12/14 00:05:17 'c.A', 00:19:27 'd.A'): the section line too, where _render draws it, its box with
    # theirs. KOVA: 시계 화면에도 구간 한 줄(운전 화면과 같은 자리) — 그 상자도 줌(겹칠 때만 시계 숨김·길 안내는 그 밑·알림 동안 0).
    # kova_sectionfix_1214_p2 (janpoo 12/14 05:27:32 'f. 그냥 목표속도 제한 속도가 보일 때 같이 보여주면되'): only in a frame that draws the
    # set speed number or the limit display, kovaNavigation read every frame. KOVA: 설정 속도 숫자·제한 표시가 그려지는 장에만(ⓕ, 받기는 장마다).
    if not self._can_draw_top_icons:
      return boxes
    boxes += self._kova_limit.draw_mici(rect, ui_state)
    return boxes + self._kova_section.draw_mici(rect, ui_state, self._kova_limit, bool(boxes))

  # KOVA kova_egpufix_1218 (janpoo 12/18 18:35:21 글 1583417378836840499 '수정한 egpu 표시가 안나오던데?', '1. B'): the stock
  # _draw_model_source hides the eGPU icon 2.5 s after it changes; connected (green), FAILED and UNCOMPILED (orange) stay on screen
  # (LOADING blinks and DISCONNECTED draws nothing as before; its alpha filter, place and size as before).
  # KOVA: eGPU 아이콘 — 연결(초록)·FAILED·UNCOMPILED(주황)는 바뀐 뒤 2.5 s 가 지나도 계속 보임.
  def _kova_chestnut_keep(self) -> bool:
    return ui_state.chestnut_state in (ChestnutState.ACTIVE, ChestnutState.FAILED, ChestnutState.UNCOMPILED)

  # KOVA kova_egpufix_1218 (janpoo 12/18 18:35:55 글 1583417520516505601 '시계화면에서도 조향바랑 모델 인식게이지도 표시됐으면해'):
  # the clock page draws the torque bar and the eGPU icon as _render does — same place, size and rules (the bar hidden through
  # set_torque_bar_hidden under a critical alert). KOVA: 시계 화면에도 조향 막대·eGPU 아이콘(주행 화면과 같은 자리·규칙).
  def render_clock_bottom(self, rect: rl.Rectangle) -> None:
    self._torque_bar.render(rect)
    self._draw_model_source(rect)
