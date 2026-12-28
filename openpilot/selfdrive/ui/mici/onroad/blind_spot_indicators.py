"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

Adapted from sunnypilot's blind_spot_indicators.py.
See ../../../selfdrived/mads/LICENSE.md for the license and attribution.
"""
import time

import raylib_nb as rl

from opendbc.car.structs import car
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.widgets import Widget

ICON_SIZE = (76, 90)  # fits under the set speed
MARGIN_X = 8
CONFIDENCE_BALL_WIDTH = 42  # the ball runs along the right edge
MARGIN_BOTTOM = 4
CROSS_TRAFFIC_BLINK = 0.25  # seconds lit, then the same dark


def cross_traffic(CS, enabled: bool) -> bool:
  """Rear cross traffic. In reverse the car's rear radar reports traffic coming from either side."""
  return enabled and CS.gearShifter == car.CarState.GearShifter.reverse and (CS.leftBlindspot or CS.rightBlindspot)


def blink_lit(now: float) -> bool:
  return int(now / CROSS_TRAFFIC_BLINK) % 2 == 0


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
    fresh = not self._hidden and ui_state.sm.alive['carState'] and ui_state.received_since_started('carState')
    # Both icons flash together for rear cross traffic, whichever side it comes from.
    crossing = fresh and cross_traffic(CS, ui_state.cross_traffic)
    lit = crossing and blink_lit(time.monotonic())
    live = fresh and ui_state.blind_spot
    y = rect.y + rect.height - ICON_SIZE[1] - MARGIN_BOTTOM
    xs = (rect.x + MARGIN_X, rect.x + rect.width - MARGIN_X - ICON_SIZE[0])
    for icon, alpha, detected, x in zip(self._icons, self._alphas, (CS.leftBlindspot, CS.rightBlindspot), xs, strict=True):
      if crossing:
        alpha.x = float(lit)  # a sharp blink, not a fade
      if (alpha.x if crossing else alpha.update(float(live and detected))) > 1e-2:
        rl.draw_texture_ex(icon, rl.Vector2(x, y), 0.0, 1.0, rl.Color(255, 255, 255, round(255 * alpha.x)))
