"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

Adapted from sunnypilot's chevron_metrics.py.
See ../../../selfdrived/mads/LICENSE.md for the license and attribution.
"""
from collections.abc import Callable

import numpy as np
import raylib_nb as rl

from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.selfdrive.ui.mici.onroad.hud_renderer import _draw_text
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget

SPEED_SIZE, UNIT_SIZE = 32, 18
PART_GAP = 14  # between the speed and the seconds
UNIT_GAP, UNIT_DROP = 4, 11  # px, the unit shares the number's baseline
POINTER_HEIGHT = 12
GAP = 6  # below the lead car
TOP, BOTTOM = 108, 154  # between the turn bubble and the torque bar
MARGIN_LEFT, MARGIN_RIGHT = 118, 92  # clear of MAX and the blind spot icons
MIN_GAP_SPEED = 3.0  # m/s, seconds behind mean nothing when nearly stopped
MAX_GAP = 9.9  # s
NEW_LEAD_DISTANCE, NEW_LEAD_OFFSET = 8.0, 2.0  # m, a jump this big is another car


def format_speed(speed: float, metric: bool) -> str:
  return f"{max(0.0, speed) * (CV.MS_TO_KPH if metric else CV.MS_TO_MPH):.0f}"


def format_gap(distance: float, speed: float) -> str:
  """Seconds until you reach where the lead car is now, at your speed"""
  return f"{min(max(0.0, distance) / speed, MAX_GAP):.1f}" if speed >= MIN_GAP_SPEED else ""


def draw_pointer(x: float, y: float, alpha: float) -> None:
  """A triangle pointing up at the lead car, over a soft dark edge so it shows on snow and bright cars"""
  for grow, color in ((3, rl.Color(0, 0, 0, int(70 * alpha))), (1.5, rl.Color(0, 0, 0, int(90 * alpha))), (0, rl.Color(255, 255, 255, int(255 * alpha)))):
    top, height = y - 1.5 * grow, POINTER_HEIGHT + 2.5 * grow
    for i in range(round(height)):
      half = (i + 1) * (POINTER_HEIGHT + grow) / height
      rl.draw_rectangle_rec(rl.Rectangle(x - half, top + i, 2 * half, 1), color)


class LeadSpeed(Widget):
  """The lead car's speed and how many seconds you are behind it, with a pointer to the car. Doesn't need openpilot longitudinal control."""

  def __init__(self, project: Callable[[float, float], tuple[float, float] | None]):
    super().__init__()
    self._project = project
    self._font, self._unit_font = gui_app.font(FontWeight.BOLD), gui_app.font(FontWeight.SEMI_BOLD)
    dt = 1 / gui_app.target_fps
    self._alpha = FirstOrderFilter(0.0, 0.1, dt)
    # the camera's estimate moves a little every frame
    self._speed, self._distance, self._x, self._y = (FirstOrderFilter(0.0, rc, dt, initialized=False) for rc in (0.5, 0.5, 0.15, 0.15))
    self._last: tuple[float, float] | None = None
    self._parts: list[tuple[str, str]] = []  # (number, unit)
    self._hidden = False

  def set_hidden(self, hidden: bool):
    """Alerts use this space, and comma's navigation panel leaves no room for it."""
    self._hidden = hidden

  def _update_lead(self) -> bool:
    sm = ui_state.sm
    if not ((ui_state.lead_speed or ui_state.lead_gap) and sm.alive['radarState'] and sm.valid['radarState'] and ui_state.received_since_started('radarState')):
      return False
    lead = sm['radarState'].leadOne
    point = self._project(lead.dRel, lead.yRel) if lead.present else None
    if point is None:
      return False

    if self._last is None or abs(lead.dRel - self._last[0]) > NEW_LEAD_DISTANCE or abs(lead.yRel - self._last[1]) > NEW_LEAD_OFFSET:
      for f in (self._speed, self._distance, self._x, self._y):
        f.initialized = False
    self._last = (lead.dRel, lead.yRel)
    speed, distance = self._speed.update(lead.vLead), self._distance.update(lead.dRel)
    self._parts = []
    if ui_state.lead_speed:
      self._parts.append((format_speed(speed, ui_state.is_metric), "km/h" if ui_state.is_metric else "mph"))
    if ui_state.lead_gap and sm.alive['carState'] and sm.valid['carState']:
      if gap := format_gap(distance, sm['carState'].vEgo):
        self._parts.append((gap, "sec"))
    if not self._parts:
      return False
    self._x.update(point[0])
    self._y.update(point[1])
    return True

  def _render(self, rect: rl.Rectangle):
    visible = self._update_lead()
    if not visible:
      self._last = None
    if self._alpha.update(float(visible and not self._hidden)) < 1e-2:
      return

    alpha = self._alpha.x
    sizes = [(measure_text_cached(self._font, text, SPEED_SIZE).x, measure_text_cached(self._unit_font, unit, UNIT_SIZE).x) for text, unit in self._parts]
    width = sum(number + UNIT_GAP + unit for number, unit in sizes) + PART_GAP * (len(sizes) - 1)
    x = round(np.clip(self._x.x - width / 2, rect.x + MARGIN_LEFT, rect.x + rect.width - MARGIN_RIGHT - width))
    y = round(np.clip(self._y.x + GAP, rect.y + TOP, rect.y + BOTTOM))
    draw_pointer(np.clip(self._x.x, x + POINTER_HEIGHT, x + width - POINTER_HEIGHT), y, alpha)
    text_y = y + POINTER_HEIGHT
    for (text, unit), (number_width, unit_width) in zip(self._parts, sizes, strict=True):
      _draw_text(self._font, text, rl.Vector2(x, text_y), SPEED_SIZE, alpha, rect)
      _draw_text(self._unit_font, unit, rl.Vector2(x + number_width + UNIT_GAP, text_y + UNIT_DROP), UNIT_SIZE, alpha, rect)
      x += number_width + UNIT_GAP + unit_width + PART_GAP
