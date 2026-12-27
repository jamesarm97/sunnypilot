"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import raylib_nb as rl

from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.selfdrive.ui.sunnypilot.onroad.speed_limit import Colors, SpeedLimitRenderer
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Mode as SpeedLimitMode
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached

SIGN_WIDTH = 74
SIGN_HEIGHT = 92
SIGN_MARGIN_TOP = 12
SIGN_MARGIN_RIGHT = 50  # leaves room for the confidence ball on the right edge
AHEAD_HEIGHT = 62
AHEAD_GAP = 6
NO_LIMIT = "–"


class SpeedLimitRendererMici(SpeedLimitRenderer):
  """Speed limit sign for the comma four, with the next limit below it."""

  def __init__(self):
    super().__init__()
    self._visible_onroad = True
    self._alpha_filter = FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps)

  def set_visible_onroad(self, visible: bool) -> None:
    # alerts use the whole width of the screen
    self._visible_onroad = visible

  def _render(self, rect: rl.Rectangle) -> None:
    shown = self._visible_onroad and ui_state.speed_limit_mode not in (None, SpeedLimitMode.off)
    alpha = self._alpha_filter.update(1.0 if shown else 0.0)
    if alpha < 1e-2:
      return

    sign_rect = rl.Rectangle(rect.x + rect.width - SIGN_MARGIN_RIGHT - SIGN_WIDTH, rect.y + SIGN_MARGIN_TOP, SIGN_WIDTH, SIGN_HEIGHT)
    self._draw_sign(sign_rect, alpha)

    # the right blind spot icon needs the space below the sign
    if not (ui_state.blindspot and ui_state.sm['carState'].rightBlindspot):
      self._draw_ahead(sign_rect, alpha)

  def limit_text(self) -> str:
    return str(round(self.speed_limit_last)) if self.speed_limit_valid or self.speed_limit_last_valid else NO_LIMIT

  def limit_color(self) -> rl.Color:
    has_limit = self.speed_limit_valid or self.speed_limit_last_valid
    overspeed = has_limit and round(self.speed_limit_final_last) < round(self.speed)
    if overspeed and ui_state.speed_limit_mode is not None and ui_state.speed_limit_mode >= SpeedLimitMode.warning:
      return Colors.RED
    return Colors.BLACK if self.speed_limit_valid else Colors.GREY

  def ahead_visible(self) -> bool:
    return bool(self.speed_limit_ahead_valid and self.speed_limit_ahead > 0 and round(self.speed_limit_ahead) != round(self.speed_limit))

  def _draw_sign(self, rect: rl.Rectangle, alpha: float) -> None:
    text = self.limit_text()
    color = rl.fade(self.limit_color(), alpha)
    white, black = rl.fade(Colors.WHITE, alpha), rl.fade(Colors.BLACK, alpha)
    mid_x = rect.x + rect.width / 2

    if ui_state.is_metric:
      radius = rect.width / 2
      center = rl.Vector2(mid_x, rect.y + radius)
      rl.draw_circle_v(center, radius, white)
      rl.draw_ring(center, radius * 0.78, radius, 0, 360, 36, rl.fade(Colors.RED, alpha))
      self._draw_text_centered(self.font_bold, text, 30 if len(text) >= 3 else 38, center, color)
      return

    rl.draw_rectangle_rounded(rect, 0.25, 10, white)
    inner = rl.Rectangle(rect.x + 4, rect.y + 4, rect.width - 8, rect.height - 8)
    rl.draw_rectangle_rounded_lines_ex(inner, 0.2, 10, 2, black)
    self._draw_text_centered(self.font_bold, "SPEED", 18, rl.Vector2(mid_x, rect.y + 18), black)
    self._draw_text_centered(self.font_bold, "LIMIT", 18, rl.Vector2(mid_x, rect.y + 35), black)
    self._draw_text_centered(self.font_bold, text, 48, rl.Vector2(mid_x, rect.y + 64), color)

  def _draw_ahead(self, sign_rect: rl.Rectangle, alpha: float) -> None:
    if not self.ahead_visible():
      return

    limit, distance = str(round(self.speed_limit_ahead)), self._format_dist(self.speed_limit_ahead_dist)
    width = max(sign_rect.width, measure_text_cached(self.font_demi, distance, 22).x + 16)
    height = sign_rect.width if ui_state.is_metric else sign_rect.height
    rect = rl.Rectangle(sign_rect.x + sign_rect.width - width, sign_rect.y + height + AHEAD_GAP, width, AHEAD_HEIGHT)
    mid_x = rect.x + rect.width / 2
    rl.draw_rectangle_rounded(rect, 0.3, 10, rl.fade(Colors.BLACK, 0.7 * alpha))
    self._draw_text_centered(self.font_bold, limit, 34, rl.Vector2(mid_x, rect.y + 20), rl.fade(Colors.WHITE, alpha))
    self._draw_text_centered(self.font_demi, distance, 22, rl.Vector2(mid_x, rect.y + 46), rl.fade(Colors.WHITE, 0.8 * alpha))
