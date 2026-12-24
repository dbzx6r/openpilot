"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

Adapted from sunnypilot's blind_spot_indicators.py.
See ../../../selfdrived/mads/LICENSE.md for the license and attribution.
"""
import raylib_nb as rl

from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.widgets import Widget

ICON_SIZE = (76, 90)  # fits under the set speed
MARGIN_X = 8
CONFIDENCE_BALL_WIDTH = 42  # the ball runs along the right edge
MARGIN_BOTTOM = 4


class BlindSpotIndicators(Widget):
  def __init__(self):
    super().__init__()
    self._icons = [gui_app.texture('icons_mici/onroad/blind_spot_left.png', *ICON_SIZE, flip_x=flip) for flip in (False, True)]
    self._alphas = [FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps) for _ in range(2)]
    self._hidden = False

  def set_hidden(self, hidden: bool):
    """Alerts use this space, and a blocked lane change shows its own blind spot icon."""
    self._hidden = hidden

  def _render(self, rect: rl.Rectangle):
    CS = ui_state.sm['carState']
    live = ui_state.blind_spot and not self._hidden and ui_state.sm.alive['carState'] and ui_state.received_since_started('carState')
    y = rect.y + rect.height - ICON_SIZE[1] - MARGIN_BOTTOM
    xs = (rect.x + MARGIN_X, rect.x + rect.width - MARGIN_X - ICON_SIZE[0])
    for icon, alpha, detected, x in zip(self._icons, self._alphas, (CS.leftBlindspot, CS.rightBlindspot), xs, strict=True):
      if alpha.update(float(live and detected)) > 1e-2:
        rl.draw_texture_ex(icon, rl.Vector2(x, y), 0.0, 1.0, rl.Color(255, 255, 255, round(255 * alpha.x)))
