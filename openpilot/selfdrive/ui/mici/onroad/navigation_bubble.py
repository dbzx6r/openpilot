"""The navigate button in the left column, and the trip bubble that grows for the next turn."""
import datetime
import itertools
import math
from collections.abc import Callable
from zoneinfo import ZoneInfo

import numpy as np
import raylib_nb as rl

from openpilot.common.filter_simple import BounceFilter, FirstOrderFilter
from openpilot.selfdrive.navigation.helpers import latest_gps_source
from openpilot.selfdrive.navigation.resume import OFFER_SECONDS, ResumeTrip
from openpilot.selfdrive.ui.mici.onroad import DIMMED_ICON_ALPHA
from openpilot.selfdrive.ui.mici.onroad.blind_spot_indicators import CONFIDENCE_BALL_WIDTH
from openpilot.selfdrive.ui.mici.onroad.navigation import format_distance
from openpilot.selfdrive.ui.mici.onroad.status import lerp_color
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FontWeight, MousePos, TextAlignment, gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.label import UnifiedLabel, gui_label

BUTTON_SIZE = (54, 54)
BUTTON_Y = 120  # center, in place of the speedometer
TRIP_HEIGHT = 46
TRIP_PADDING = 16
TURN_HEIGHT = 78
TURN_TEXT_X = 66
TURN_PADDING = 18
TURN_WIDTH = (150, 240)  # a longer street name scrolls
RESUME_SIZE = (220, 64)
MARGIN = 12
TOUCH_MARGIN = 14

TURN_SECONDS = 30  # show a turn this long before it
TURN_DISTANCE = (200., 1600.)  # m
ARRIVED_DISTANCE = 30.  # m
NO_ROUTE_SECONDS = 20

BACKGROUND = rl.Color(0, 0, 0, 235)
PRESSED = rl.Color(52, 55, 62, 245)
BUTTON = rl.Color(32, 34, 40, 255)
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

ROUNDABOUTS = ("roundabout", "rotary", "roundabout turn")
# Degrees around the circle from the entrance at the bottom, driving on the right. navd replaces the way in with the way out.
ROUNDABOUT_EXITS = {"sharp right": 45, "right": 90, "slight right": 135, "straight": 180, "slight left": 225, "left": 270, "sharp left": 315, "uturn": 330}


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
  if instruction.maneuverModifier in ("", "straight") and instruction.maneuverType not in ("arrive", *ROUNDABOUTS):
    return False
  return instruction.maneuverDistance < np.clip(v_ego * TURN_SECONDS, *TURN_DISTANCE)


def text_width(text: str, size: int, weight: FontWeight) -> float:
  """Every digit counts as a 0, so a countdown does not make the bubble twitch."""
  return measure_text_cached(gui_app.font(weight), "".join("0" if c.isdigit() else c for c in text), size).x


def expand(r: rl.Rectangle, margin: float) -> rl.Rectangle:
  return rl.Rectangle(r.x - margin, r.y - margin, r.width + 2 * margin, r.height + 2 * margin)


class NavigateButton(Widget):
  """Takes the speedometer's place while wrxPilot navigation is on. Green during a trip."""
  def __init__(self, callback: Callable[[], None] | None):
    super().__init__()
    self._scale = BounceFilter(1.0, 0.1, 1 / gui_app.target_fps)
    self._click_delay = 0.075
    self.set_click_callback(callback)
    self.set_visible(lambda: ui_state.wrx_navigation)

  def contains(self, pos: MousePos) -> bool:
    return self.is_visible and ui_state.started and rl.check_collision_point_rec(rl.Vector2(pos.x, pos.y), self._hit_rect)

  @property
  def _hit_rect(self) -> rl.Rectangle:
    return expand(self._rect, TOUCH_MARGIN)

  def render_in(self, column: rl.Rectangle):
    width, height = BUTTON_SIZE
    self.render(rl.Rectangle(column.x + (column.width - width) / 2, column.y + BUTTON_Y - height / 2, width, height))

  def _render(self, rect: rl.Rectangle):
    scale = self._scale.update(0.88 if self.is_pressed else 1.0)
    rl.draw_rectangle_rounded(expand(rect, rect.width * (scale - 1) / 2), 0.55, 20, PRESSED if self.is_pressed else BUTTON)
    color = GREEN if ui_state.nav_destination_set else rl.WHITE
    if not ui_state.started:
      color = lerp_color(BUTTON, rl.WHITE, DIMMED_ICON_ALPHA)
    # A navigation arrowhead with a notched base, filled row by row
    x, y = rect.x + rect.width / 2, rect.y + rect.height / 2
    for i in range(28):
      half = i * 0.42
      notch = max(0., (i - 19) * 1.3)
      for a, b in (((x - half, x - notch), (x + notch, x + half)) if notch else ((x - half, x + half),)):
        rl.draw_rectangle_rec(rl.Rectangle(a, y - 16 + i, max(0., b - a), 1.2), color)


class NavigationBubble(Widget):
  """Trip, next turn or resume offer in the top right corner. Gone without one."""
  def __init__(self, callback: Callable[[], None] | None):
    super().__init__()
    self._hidden = False
    self._destination_time: float | None = None
    self._resume = ResumeTrip(ui_state.params)
    self._resume_name = ""
    self._resume_left = 0.
    dt = 1 / gui_app.target_fps
    self._width = BounceFilter(BUTTON_SIZE[0], 0.1, dt)
    self._height = BounceFilter(BUTTON_SIZE[1], 0.1, dt)
    self._alpha = FirstOrderFilter(1.0, 0.08, dt)
    self._shown = FirstOrderFilter(0.0, 0.08, dt)
    self._content = "none"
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
    return expand(self._rect, TOUCH_MARGIN) if self._wanted_content() != "none" else rl.Rectangle()

  @property
  def _routing(self) -> bool:
    return ui_state.sm.valid["navInstruction"] and ui_state.sm.alive["navInstruction"]

  def _wanted_content(self) -> str:
    if not ui_state.nav_destination_set:
      return "resume" if self._resume.offer is not None else "none"
    if self._routing and not ui_state.nav_eta_only:
      instruction = ui_state.sm["navInstruction"]
      if instruction.distanceRemaining > ARRIVED_DISTANCE and turn_is_near(instruction, ui_state.sm["carState"].vEgo):
        return "turn"
    return "trip"

  def _update_resume(self):
    if not (ui_state.wrx_navigation and ui_state.started):
      return
    source = latest_gps_source(ui_state.sm)
    gps = ui_state.sm[source] if source is not None else None
    # The driving screen slides in a few seconds after the start
    on_screen = self.is_visible and 0 < self._rect.x and self._rect.x + self._rect.width <= gui_app.width
    self._resume.update(ui_state._started_frame, rl.get_time(), on_screen, ui_state.nav_destination,
                        ui_state.sm["navInstruction"].distanceRemaining if self._routing else None,
                        None if gps is None else (gps.longitude, gps.latitude))
    if self._resume.offer is not None:
      self._resume_name = self._resume.offer.get("name") or "last destination"
      self._resume_left = self._resume.seconds_left

  def _handle_mouse_release(self, mouse_pos: MousePos):
    if self._resume.offer is not None:
      ui_state.nav_destination = self._resume.accept()
      ui_state.nav_destination_set = True
      return
    super()._handle_mouse_release(mouse_pos)

  def _update_state(self):
    self._update_resume()
    if not ui_state.nav_destination_set:
      self._destination_time = None
    elif self._destination_time is None or self._routing:
      self._destination_time = rl.get_time()

    # Fade the old content out while the bubble changes shape, then the new one in
    wanted = self._wanted_content()
    shown = self._shown.update(float(wanted != "none"))
    if wanted == "none":
      if shown < 0.02:
        self._content = wanted
    elif self._content == "none" or self._alpha.update(float(wanted == self._content)) < 0.1:
      self._content = wanted
    width, height = self._wanted_size(wanted)
    self._width.update(width)
    self._height.update(height)

  def _wanted_size(self, content: str) -> tuple[float, float]:
    """Just large enough for the text."""
    if content == "trip":
      big, size, small = self._trip_text()
      width = text_width(big, size, FontWeight.BOLD) + (8 + text_width(small, 18, FontWeight.MEDIUM) if small else 0)
      return width + 2 * TRIP_PADDING + 4, TRIP_HEIGHT
    if content == "turn":
      instruction = ui_state.sm["navInstruction"]
      width = max(text_width(format_distance(max(0., instruction.maneuverDistance)), 35, FontWeight.BOLD),
                  text_width(instruction.maneuverPrimaryText, 21, FontWeight.MEDIUM))
      return float(np.clip(TURN_TEXT_X + width + 4 + TURN_PADDING, *TURN_WIDTH)), TURN_HEIGHT
    return RESUME_SIZE if content == "resume" else BUTTON_SIZE

  def render_in(self, bounds: rl.Rectangle):
    """Anchored to the top right corner, clear of the confidence ball."""
    width, height = self._width.x, self._height.x
    self.render(rl.Rectangle(bounds.x + bounds.width - CONFIDENCE_BALL_WIDTH - 6 - width, bounds.y + MARGIN, width, height))

  def _render(self, rect: rl.Rectangle):
    if self._content == "none":
      return
    background = PRESSED if self.is_pressed else BACKGROUND
    rl.draw_rectangle_rounded(rect, min(1., 54 / rect.height), 20, rl.Color(background.r, background.g, background.b, round(background.a * self._shown.x)))
    alpha = self._alpha.x * self._shown.x
    if self._content == "turn":
      self._draw_turn(rect, alpha)
    elif self._content == "trip":
      self._draw_trip(rect, alpha)
    elif self._content == "resume":
      self._draw_resume(rect, alpha)

  def _draw_resume(self, rect: rl.Rectangle, alpha: float):
    white, muted, green = (rl.Color(*c, round(255 * alpha)) for c in ((255, 255, 255), MUTED, (0, 235, 80)))
    track = rl.Color(255, 255, 255, round(45 * alpha))
    middle = rect.y + rect.height / 2
    center = rl.Vector2(rect.x + 33, middle)
    rl.draw_ring(center, 18, 22, 0, 360, 48, track)
    rl.draw_ring(center, 18, 22, -90, -90 + 360 * float(np.clip(self._resume_left / OFFER_SECONDS, 0, 1)), 48, green)
    gui_label(rl.Rectangle(center.x - 18, middle - 18, 36, 36), str(max(1, math.ceil(self._resume_left))), 20, white, FontWeight.BOLD, TextAlignment.CENTER)
    x, width = rect.x + 66, rect.width - 78
    gui_label(rl.Rectangle(x, middle - 26, width, 28), "resume trip", 24, white, FontWeight.BOLD)
    gui_label(rl.Rectangle(x, middle + 1, width, 22), self._resume_name, 18, muted, FontWeight.MEDIUM)

  def _trip_text(self) -> tuple[str, int, str]:
    """Large text, its size and the small text after it."""
    if not self._routing:
      waited = 0. if self._destination_time is None else rl.get_time() - self._destination_time
      return "no route yet" if waited > NO_ROUTE_SECONDS else "finding route", 22, ""
    instruction = ui_state.sm["navInstruction"]
    remaining, seconds = max(0., instruction.distanceRemaining), max(0., instruction.timeRemaining)
    if remaining < ARRIVED_DISTANCE:
      return "arrived", 26, ""
    duration = format_duration(seconds)
    arrival = format_arrival(seconds, ui_state.nav_time_zone, ui_state.is_metric)
    big, small = (arrival, duration) if arrival else (duration, format_distance(remaining))
    return big, 30 if len(big) + len(small) < 13 else 25, small

  def _draw_trip(self, rect: rl.Rectangle, alpha: float):
    white, muted = (rl.Color(*c, round(255 * alpha)) for c in ((255, 255, 255), MUTED))
    big, size, small = self._trip_text()
    # The digits are not equally wide, so keep the text centered in the bubble
    big_width = measure_text_cached(gui_app.font(FontWeight.BOLD), big, size).x
    small_width = measure_text_cached(gui_app.font(FontWeight.MEDIUM), small, 18).x if small else 0
    x = rect.x + (rect.width - big_width - (8 + small_width if small else 0)) / 2
    gui_label(rl.Rectangle(x, rect.y, big_width + 4, rect.height), big, size, white, FontWeight.BOLD)
    if small:
      gui_label(rl.Rectangle(x + big_width + 8, rect.y + 3, small_width + 4, rect.height), small, 18, muted, FontWeight.MEDIUM)

  def _draw_turn(self, rect: rl.Rectangle, alpha: float):
    instruction = ui_state.sm["navInstruction"]
    white, muted, green = (rl.Color(*c, round(255 * alpha)) for c in ((255, 255, 255), MUTED, (0, 235, 80)))
    x, y = rect.x + 36, rect.y + rect.height / 2
    if instruction.maneuverType == "arrive":
      rl.draw_ring(rl.Vector2(x, y), 11, 18, 0, 360, 40, green)
      rl.draw_circle_v(rl.Vector2(x, y), 5, green)
    elif instruction.maneuverType in ROUNDABOUTS:
      self._draw_roundabout(x, y, ROUNDABOUT_EXITS.get(instruction.maneuverModifier), green, rl.Color(255, 255, 255, round(70 * alpha)))
    else:
      self._draw_arrow(x, y, maneuver_arrow(instruction.maneuverModifier), green)
    text_x, width = rect.x + TURN_TEXT_X, rect.width - TURN_TEXT_X - TURN_PADDING + 2
    gui_label(rl.Rectangle(text_x, rect.y + 5, width, 40), format_distance(max(0., instruction.maneuverDistance)), 35, white, FontWeight.BOLD)
    self._street.set_text(instruction.maneuverPrimaryText)
    self._street.set_color(muted)
    self._street.render(rl.Rectangle(text_x, rect.y + 43, width, 28))

  @staticmethod
  def _draw_roundabout(x: float, y: float, exit_angle: int | None, color: rl.Color, dim: rl.Color):
    """The circle with the way through it lit. Without a known exit the whole circle is lit and nothing points out."""
    radius, half, reach = 11, 2.75, 23
    out = np.zeros(2)
    if exit_angle is not None:
      out = np.array((math.cos(math.radians(90 - exit_angle)), math.sin(math.radians(90 - exit_angle))))
    # Center the whole sign, not the circle
    x, y = x - 6 * out[0], y - 1
    rl.draw_ring(rl.Vector2(x, y), radius - half, radius + half, 0, 360, 48, color if exit_angle is None else dim)
    entry = rl.Vector2(x, y + radius)
    rl.draw_line_ex(entry, rl.Vector2(x, y + reach), 2 * half, color)
    for point in (entry, rl.Vector2(x, y + reach)):
      rl.draw_circle_v(point, half, color)
    if exit_angle is None:
      return
    # Counterclockwise from the bottom. raylib counts clockwise from the right.
    rl.draw_ring(rl.Vector2(x, y), radius - half, radius + half, 90 - exit_angle, 90, 48, color)
    side = np.array((-out[1], out[0]))
    center = np.array((x, y))
    tip = center + reach * out
    for a, b in ((center + radius * out, tip), (tip, tip - 7 * out + 7 * side), (tip, tip - 7 * out - 7 * side)):
      rl.draw_line_ex(rl.Vector2(*a), rl.Vector2(*b), 2 * half, color)
      for end in (a, b):
        rl.draw_circle_v(rl.Vector2(*end), half, color)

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
