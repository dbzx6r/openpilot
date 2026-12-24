"""The navigate button. It stretches to show the arrival time, then grows for the next turn."""
import datetime
import itertools
from collections.abc import Callable
from zoneinfo import ZoneInfo

import numpy as np
import raylib_nb as rl

from openpilot.common.filter_simple import BounceFilter, FirstOrderFilter
from openpilot.selfdrive.ui.mici.onroad.navigation import format_distance
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FontWeight, MousePos, gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.label import UnifiedLabel, gui_label

BUTTON_SIZE = (54, 54)
TRIP_SIZE = (232, 54)
TURN_SIZE = (240, 92)
MARGIN = 12
TOUCH_MARGIN = 14

TURN_SECONDS = 30  # show a turn this long before it
TURN_DISTANCE = (200., 1600.)  # m
ARRIVED_DISTANCE = 30.  # m
NO_ROUTE_SECONDS = 20

BACKGROUND = rl.Color(0, 0, 0, 235)
PRESSED = rl.Color(52, 55, 62, 245)
GREEN = rl.Color(0, 235, 80, 255)
MUTED = (170, 170, 175)

# Maneuver arrows on a 30 px grid, y down. The last point is the tip.
ARROWS = {
  "straight": [(0, 15), (0, -14)],
  "slight right": [(-6, 15), (-6, 2), (9, -13)],
  "right": [(-9, 15), (-9, -4), (13, -4)],
  "sharp right": [(-9, 15), (-9, -12), (10, 8)],
  "uturn": [(10, 15), (10, -5), (6, -12), (0, -14), (-6, -12), (-10, -5), (-10, 10)],
}


def maneuver_arrow(modifier: str) -> list[tuple[float, float]]:
  if "left" in modifier:
    return [(-x, y) for x, y in ARROWS.get(modifier.replace("left", "right"), ARROWS["right"])]
  return ARROWS.get(modifier, ARROWS["straight"])


def format_duration(seconds: float) -> str:
  minutes = max(1, round(seconds / 60))
  return f"{minutes} min" if minutes < 60 else f"{minutes // 60}h {minutes % 60:02d}m"


def format_arrival(seconds: float, zone: str, metric: bool, now: datetime.datetime | None = None) -> str:
  """Clock time at the destination, or nothing until the user picks a time zone. The device clock is UTC."""
  if not zone:
    return ""
  try:
    arrival = ((now or datetime.datetime.now(datetime.UTC)) + datetime.timedelta(seconds=seconds)).astimezone(ZoneInfo(zone))
  except (KeyError, ValueError, OSError):
    return ""
  return f"{arrival.hour}:{arrival.minute:02d}" if metric else f"{arrival.hour % 12 or 12}:{arrival.minute:02d}"


def turn_is_near(instruction, v_ego: float) -> bool:
  if instruction.maneuverModifier in ("", "straight") and instruction.maneuverType != "arrive":
    return False
  return instruction.maneuverDistance < np.clip(v_ego * TURN_SECONDS, *TURN_DISTANCE)


class NavigationBubble(Widget):
  def __init__(self, callback: Callable[[], None] | None):
    super().__init__()
    self._bounds = rl.Rectangle()
    self._hidden = False
    self._destination_time: float | None = None
    dt = 1 / gui_app.target_fps
    self._width = BounceFilter(BUTTON_SIZE[0], 0.1, dt)
    self._height = BounceFilter(BUTTON_SIZE[1], 0.1, dt)
    self._alpha = FirstOrderFilter(1.0, 0.08, dt)
    self._content = "button"
    self._street = UnifiedLabel("", 21, FontWeight.MEDIUM, rl.WHITE, scroll=True)
    self._click_delay = 0.075
    self.set_click_callback(callback)
    self.set_visible(lambda: ui_state.wrx_navigation and ui_state.started and not self._hidden)

  def set_hidden(self, hidden: bool):
    """Alerts use this space."""
    self._hidden = hidden

  def contains(self, pos: MousePos) -> bool:
    return self.is_visible and rl.check_collision_point_rec(rl.Vector2(pos.x, pos.y), self._hit_rect)

  @property
  def _hit_rect(self) -> rl.Rectangle:
    r = self._rect
    return rl.Rectangle(r.x - TOUCH_MARGIN, r.y - TOUCH_MARGIN, r.width + 2 * TOUCH_MARGIN, r.height + 2 * TOUCH_MARGIN)

  @property
  def _routing(self) -> bool:
    return ui_state.sm.valid["navInstruction"] and ui_state.sm.alive["navInstruction"]

  def _wanted_content(self) -> str:
    if not ui_state.nav_destination_set:
      return "button"
    if self._routing and not ui_state.nav_eta_only:
      instruction = ui_state.sm["navInstruction"]
      if instruction.distanceRemaining > ARRIVED_DISTANCE and turn_is_near(instruction, ui_state.sm["carState"].vEgo):
        return "turn"
    return "trip"

  def _update_state(self):
    if not ui_state.nav_destination_set:
      self._destination_time = None
    elif self._destination_time is None or self._routing:
      self._destination_time = rl.get_time()

    # Fade the old content out while the bubble changes shape, then the new one in
    wanted = self._wanted_content()
    if self._alpha.update(float(wanted == self._content)) < 0.1:
      self._content = wanted
    width, height = {"button": BUTTON_SIZE, "trip": TRIP_SIZE, "turn": TURN_SIZE}[wanted]
    self._width.update(width)
    self._height.update(height)

  def render_in(self, bounds: rl.Rectangle):
    """Anchored to the top right corner."""
    width, height = self._width.x, self._height.x
    self.render(rl.Rectangle(bounds.x + bounds.width - MARGIN - width, bounds.y + MARGIN, width, height))

  def _render(self, rect: rl.Rectangle):
    rl.draw_rectangle_rounded(rect, 54 / rect.height, 20, PRESSED if self.is_pressed else BACKGROUND)
    alpha = self._alpha.x
    if self._content == "turn":
      self._draw_turn(rect, alpha)
      return
    self._draw_pointer(rect.x + rect.width - 27, rect.y + 27, GREEN if ui_state.nav_destination_set else rl.WHITE)
    if self._content == "trip":
      self._draw_trip(rect, alpha)

  def _draw_pointer(self, x: float, y: float, color: rl.Color):
    # A navigation arrowhead with a notched base, filled row by row
    for i in range(28):
      half = i * 0.42
      notch = max(0., (i - 19) * 1.3)
      for a, b in (((x - half, x - notch), (x + notch, x + half)) if notch else ((x - half, x + half),)):
        rl.draw_rectangle_rec(rl.Rectangle(a, y - 16 + i, max(0., b - a), 1.2), color)

  def _draw_trip(self, rect: rl.Rectangle, alpha: float):
    white, muted = (rl.Color(*c, round(255 * alpha)) for c in ((255, 255, 255), MUTED))
    x, width = rect.x + 18, rect.width - 70
    if not self._routing:
      waited = 0. if self._destination_time is None else rl.get_time() - self._destination_time
      gui_label(rl.Rectangle(x, rect.y, width, rect.height), "no route yet" if waited > NO_ROUTE_SECONDS else "finding route",
                22, white, FontWeight.SEMI_BOLD)
      return
    instruction = ui_state.sm["navInstruction"]
    remaining, seconds = max(0., instruction.distanceRemaining), max(0., instruction.timeRemaining)
    if remaining < ARRIVED_DISTANCE:
      gui_label(rl.Rectangle(x, rect.y, width, rect.height), "arrived", 28, white, FontWeight.BOLD)
      return
    duration = format_duration(seconds)
    arrival = format_arrival(seconds, ui_state.nav_time_zone, ui_state.is_metric)
    big, small = (arrival, duration) if arrival else (duration, format_distance(remaining))
    big_size = 30 if len(big) + len(small) < 13 else 25
    big_width = measure_text_cached(gui_app.font(FontWeight.BOLD), big, big_size).x
    gui_label(rl.Rectangle(x, rect.y, big_width + 4, rect.height), big, big_size, white, FontWeight.BOLD)
    gui_label(rl.Rectangle(x + big_width + 8, rect.y + 3, width - big_width - 8, rect.height), small, 18, muted, FontWeight.MEDIUM)

  def _draw_turn(self, rect: rl.Rectangle, alpha: float):
    instruction = ui_state.sm["navInstruction"]
    white, muted, green = (rl.Color(*c, round(255 * alpha)) for c in ((255, 255, 255), MUTED, (0, 235, 80)))
    x, y = rect.x + 40, rect.y + 46
    if instruction.maneuverType == "arrive":
      rl.draw_ring(rl.Vector2(x, y), 11, 18, 0, 360, 40, green)
      rl.draw_circle_v(rl.Vector2(x, y), 5, green)
    else:
      self._draw_arrow(x, y, maneuver_arrow(instruction.maneuverModifier), green)
    text_x, text_width = rect.x + 74, rect.width - 90
    gui_label(rl.Rectangle(text_x, rect.y + 10, text_width, 42), format_distance(max(0., instruction.maneuverDistance)), 35, white, FontWeight.BOLD)
    self._street.set_text(instruction.maneuverPrimaryText)
    self._street.set_color(muted)
    self._street.render(rl.Rectangle(text_x, rect.y + 52, text_width, 28))

  @staticmethod
  def _draw_arrow(x: float, y: float, shape: list[tuple[float, float]], color: rl.Color):
    points = [np.array((x + 1.25 * px, y + 1.25 * py)) for px, py in shape]
    direction = points[-1] - points[-2]
    direction = direction / np.linalg.norm(direction)
    side = np.array((-direction[1], direction[0]))
    wings = [(points[-1], points[-1] - 11 * direction + s * 11 * side) for s in (-1, 1)]
    for a, b in [*itertools.pairwise(points), *wings]:
      rl.draw_line_ex(rl.Vector2(*a), rl.Vector2(*b), 7, color)
      for end in (a, b):
        rl.draw_circle_v(rl.Vector2(*end), 3.5, color)
