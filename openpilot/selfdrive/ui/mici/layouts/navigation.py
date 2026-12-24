"""Destination picker for wrxPilot navigation: home, work or a typed address."""
import threading
from collections.abc import Callable

import raylib_nb as rl

from openpilot.common.filter_simple import BounceFilter
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.navigation.address_search import ATTRIBUTION, search_address
from openpilot.selfdrive.navigation.helpers import latest_gps_source
from openpilot.selfdrive.ui.mici.widgets.button import BigButton, GreyBigButton
from openpilot.selfdrive.ui.mici.widgets.dialog import BigInputDialog
from openpilot.selfdrive.ui.ui_state import device, ui_state
from openpilot.system.ui.lib.application import FontWeight, TextAlignment, gui_app
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.label import gui_label
from openpilot.system.ui.widgets.scroller import NavScroller

CARD_COLOR = rl.Color(34, 36, 40, 255)
CARD_PRESSED = rl.Color(58, 61, 68, 255)
MUTED = rl.Color(170, 170, 175, 255)
RED = rl.Color(255, 74, 74, 255)
PICKER_TIMEOUT = 30  # seconds without a touch; the usual 5 are too short to type an address


def set_destination(place: dict):
  ui_state.params.put("NavDestination", {k: place[k] for k in ("latitude", "longitude")}, block=True)


def clear_destination():
  ui_state.params.remove("NavDestination")


def open_address_search(hint: str, callback: Callable[[dict], None]):
  gui_app.push_widget(BigInputDialog(hint, confirm_callback=lambda text: gui_app.push_widget(SearchResults(text, callback)),
                                     text_validator=lambda text: len(text.strip()) >= 3))


def save_place(param: str, callback: Callable[[dict], None] | None = None):
  """Ask for an address and remember it as home or work."""
  def save(place):
    ui_state.params.put(param, place, block=True)
    if callback is not None:
      callback(place)
  open_address_search("home address..." if param == "NavHome" else "work address...", save)


class SearchResults(NavScroller):
  def __init__(self, query: str, callback: Callable[[dict], None]):
    super().__init__()
    self._callback = callback
    self._places: tuple[dict, ...] | None = None
    self._error = False
    self._shown = False
    self._status = GreyBigButton("searching...", ATTRIBUTION)
    self._scroller.add_widget(self._status)

    source = latest_gps_source(ui_state.sm)
    gps = ui_state.sm[source] if source is not None else None
    position = None if gps is None else (gps.latitude, gps.longitude)
    threading.Thread(target=self._search, args=(query, position), daemon=True).start()

  def _search(self, query, position):
    try:
      self._places = search_address(query, position)
    except Exception:
      cloudlog.exception("address search failed")
      self._error = True

  def _update_state(self):
    super()._update_state()
    if self._shown or not (self._error or self._places is not None):
      return
    self._shown = True
    if self._places:
      self._status.set_visible(False)
      for place in self._places:
        button = BigButton(place["name"], place["detail"] or ATTRIBUTION, scroll=True)
        button.set_click_callback(lambda p=place: self.dismiss(lambda: self._callback(p)))
        self._scroller.add_widget(button)
      self._scroller.add_widget(GreyBigButton("map data", ATTRIBUTION))
    elif self._error:
      self._status.set_text("search unavailable")
      self._status.set_value("check the connection\nand try again")
    else:
      self._status.set_text("no address found")
      self._status.set_value("try adding the city")


def draw_house(x: float, y: float, color: rl.Color, background: rl.Color):
  for i in range(30):
    rl.draw_rectangle_rec(rl.Rectangle(x - i * 1.1, y - 30 + i, i * 2.2, 1.5), color)
  rl.draw_rectangle_rec(rl.Rectangle(x - 22, y - 1, 44, 28), color)
  rl.draw_rectangle_rounded(rl.Rectangle(x - 6, y + 8, 12, 19), 0.4, 6, background)


def draw_briefcase(x: float, y: float, color: rl.Color, background: rl.Color):
  rl.draw_rectangle_rounded_lines_ex(rl.Rectangle(x - 11, y - 25, 22, 18), 0.5, 8, 5, color)
  rl.draw_rectangle_rounded(rl.Rectangle(x - 31, y - 14, 62, 41), 0.3, 8, color)
  rl.draw_rectangle_rec(rl.Rectangle(x - 31, y + 3, 62, 4), background)


def draw_magnifier(x: float, y: float, color: rl.Color, _):
  rl.draw_ring(rl.Vector2(x - 5, y - 5), 14, 21, 0, 360, 40, color)
  rl.draw_line_ex(rl.Vector2(x + 11, y + 11), rl.Vector2(x + 23, y + 23), 8, color)
  rl.draw_circle_v(rl.Vector2(x + 23, y + 23), 4, color)


def draw_cross(x: float, y: float, color: rl.Color, _):
  for sign in (-1, 1):
    a, b = rl.Vector2(x - 20, y - 20 * sign), rl.Vector2(x + 20, y + 20 * sign)
    rl.draw_line_ex(a, b, 9, color)
    for end in (a, b):
      rl.draw_circle_v(end, 4.5, color)


class PlaceCard(Widget):
  def __init__(self, text: str, draw_icon: Callable, subtitle: Callable[[], str], callback: Callable[[], None], color: rl.Color = rl.WHITE):
    super().__init__()
    self.set_rect(rl.Rectangle(0, 0, 152, 180))
    self._text = text
    self._draw_icon = draw_icon
    self._subtitle = subtitle
    self._color = color
    self._scale = BounceFilter(1.0, 0.1, 1 / gui_app.target_fps)
    self._click_delay = 0.075
    self.set_click_callback(callback)

  def _render(self, rect: rl.Rectangle):
    scale = self._scale.update(1.05 if self.is_pressed else 1.0)
    background = CARD_PRESSED if self.is_pressed else CARD_COLOR
    w, h = rect.width * scale, rect.height * scale
    rl.draw_rectangle_rounded(rl.Rectangle(rect.x + (rect.width - w) / 2, rect.y + (rect.height - h) / 2, w, h), 0.26, 16, background)
    self._draw_icon(rect.x + rect.width / 2, rect.y + 58, self._color, background)
    gui_label(rl.Rectangle(rect.x + 8, rect.y + 98, rect.width - 16, 38), self._text, 30, self._color, FontWeight.BOLD, TextAlignment.CENTER)
    gui_label(rl.Rectangle(rect.x + 12, rect.y + 136, rect.width - 24, 26), self._subtitle(), 20, MUTED, FontWeight.MEDIUM, TextAlignment.CENTER)


class NavigationPicker(NavScroller):
  """Opens from the driving screen. A passenger can type while the car moves, so motion doesn't close it."""

  def __init__(self):
    super().__init__()
    self._places: dict[str, dict | None] = {}
    end_trip = PlaceCard("end trip", draw_cross, lambda: "", self._end_trip, RED)
    end_trip.set_visible(lambda: ui_state.nav_destination_set)
    self._scroller.add_widgets([
      end_trip,
      PlaceCard("home", draw_house, lambda: self._subtitle("NavHome"), lambda: self._go("NavHome")),
      PlaceCard("work", draw_briefcase, lambda: self._subtitle("NavWork"), lambda: self._go("NavWork")),
      PlaceCard("custom", draw_magnifier, lambda: "address", lambda: open_address_search("where to?", self._start)),
    ])

  def show_event(self):
    super().show_event()
    self._load_places()
    device.set_override_interactive_timeout(PICKER_TIMEOUT)

  def hide_event(self):
    super().hide_event()
    device.set_override_interactive_timeout(None)

  def _load_places(self):
    self._places = {key: ui_state.params.get(key) for key in ("NavHome", "NavWork")}

  def _subtitle(self, key: str) -> str:
    place = self._places.get(key)
    return place["name"] if place else "tap to set"

  def _go(self, key: str):
    place = self._places.get(key)
    if place:
      self._start(place)
    else:
      save_place(key, self._start)

  def _start(self, place: dict):
    set_destination(place)
    self.dismiss()

  def _end_trip(self):
    clear_destination()
    self.dismiss()
