from openpilot.selfdrive.navigation.address_search import ATTRIBUTION
from openpilot.selfdrive.ui.mici.layouts.navigation import save_place
from openpilot.selfdrive.ui.mici.scenery.wrx import PAINTS
from openpilot.selfdrive.ui.mici.widgets.button import BigButton, BigMultiToggle, BigParamControl, GreyBigButton
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import MousePos, gui_app
from openpilot.system.ui.widgets.scroller import NavScroller

DIRECTIONS = ("turns + eta", "eta only")
TIME_ZONES = {
  "not set": "",
  "pacific": "America/Los_Angeles",
  "arizona": "America/Phoenix",
  "mountain": "America/Denver",
  "central": "America/Chicago",
  "eastern": "America/New_York",
  "alaska": "America/Anchorage",
  "hawaii": "Pacific/Honolulu",
}


def exclusive_navigation(param: str):
  """comma's map panel and the wrxPilot bubble share the screen, so turning one on turns the other off."""
  def callback(checked: bool):
    if checked:
      ui_state.params.put_bool(param, False, block=True)
  return callback


class PlaceButton(BigButton):
  def __init__(self, text: str, param: str):
    super().__init__(text, "not set", description="Search for the address with OpenStreetMap. It is saved only on this device.\n" +
                                                  "What you type is sent to OpenStreetMap's public search. " + ATTRIBUTION)
    self._param = param
    self.set_click_callback(lambda: save_place(param, lambda _: self.refresh()))
    self.refresh()

  def refresh(self):
    place = ui_state.params.get(self._param)
    self.set_value(place["name"] if place else "not set")


class DirectionsToggle(BigMultiToggle):
  def __init__(self):
    super().__init__("directions", list(DIRECTIONS), description="Show the next turn as you get close, or only when you will arrive.")
    self.refresh()

  def refresh(self):
    self.set_value(DIRECTIONS[ui_state.params.get_bool("NavEtaOnly")])

  def _handle_mouse_release(self, mouse_pos: MousePos):
    super()._handle_mouse_release(mouse_pos)
    ui_state.params.put_bool("NavEtaOnly", self.value == DIRECTIONS[1], block=True)


class TimeZoneButton(BigButton):
  """Too many choices for pills. Each tap moves to the next zone."""
  def __init__(self):
    super().__init__("time zone", "not set", description="Shows the arrival time on the clock.\nThe wrxPilot home screen uses it for its greeting.")
    self.set_click_callback(self._next)
    self.refresh()

  def refresh(self):
    zone = ui_state.params.get("NavTimeZone") or ""
    self.set_value(next((name for name, z in TIME_ZONES.items() if z == zone), "not set"))

  def _next(self):
    names = list(TIME_ZONES)
    self.set_value(names[(names.index(self.value) + 1) % len(names)])
    ui_state.params.put("NavTimeZone", TIME_ZONES[self.value], block=True)


class CarColorButton(BigButton):
  """Each tap moves to the next color."""
  def __init__(self):
    super().__init__("car color", "", description="The color of the WRX on the wrxPilot screens.")
    self.set_click_callback(self._next)
    self.refresh()

  def refresh(self):
    self.set_value(ui_state.params.get("WrxCarColor", return_default=True))

  def _next(self):
    names = list(PAINTS)
    self.set_value(names[(names.index(self.value) + 1) % len(names) if self.value in names else 0])
    ui_state.params.put("WrxCarColor", self.value, block=True)


class HomeScreenLayoutMici(NavScroller):
  """The animated home screen and its effects."""

  def __init__(self):
    super().__init__()
    note = GreyBigButton("good to know", "may cause lag or use\nslightly more power", gui_app.texture("icons_mici/setup/green_info.png", 64, 64))
    self._home = BigParamControl("wrxPilot home", "WrxHome",
                                 description="Your WRX on an animated road, under the sky as it is right now.\n" +
                                             "It may use slightly more power while the screen is on, or cause some lag.\n" +
                                             "Nothing is drawn once the screen is off.")
    self._effects = (
      BigParamControl("moving road", "WrxHomeRoad", description="The road slides past under the car."),
      BigParamControl("stars", "WrxHomeStars", description="Twinkling stars at night, and now and then a shooting star."),
      BigParamControl("clouds", "WrxHomeClouds", description="Clouds that drift across the sky."),
      BigParamControl("car motion", "WrxHomeCarMotion", description="The car pulls up when the screen wakes, and sways a little."),
      CarColorButton(),
    )
    for effect in self._effects:
      effect.set_enabled(lambda: self._home._checked)
    self._scroller.add_widgets([note, self._home, *self._effects])

  def show_event(self):
    super().show_event()
    for widget in (self._home, *self._effects):
      widget.refresh()


class WrxPilotLayoutMici(NavScroller):
  """Features made for this fork."""

  def __init__(self):
    super().__init__()
    self._navigation = BigParamControl("navigation", "WrxNavigation", toggle_callback=exclusive_navigation("NavigationEnabled"),
                                       description="Adds a navigate button to the driving screen for home, work or any address.\n" +
                                                   "Directions only. It does not steer or change lanes for you.\n" +
                                                   "Needs comma prime and a connection. Replaces comma's navigation (alpha).")
    self._home_screen = HomeScreenLayoutMici()
    home = BigButton("home screen", "", description="Turn on the wrxPilot home screen, and choose its effects and car color.")
    home.set_click_callback(lambda: gui_app.push_widget(self._home_screen))
    drive_card = BigParamControl("after-drive card", "WrxDriveCard",
                                 description="A smoothness score and your route as a line of light, after you park.\n" +
                                             "It covers the whole drive, whoever steered. No map or location is saved with it.")
    self._screens = (drive_card, TimeZoneButton())
    self._options = (PlaceButton("home", "NavHome"), PlaceButton("work", "NavWork"), DirectionsToggle())
    for option in self._options:
      option.set_enabled(lambda: self._navigation._checked)
    self._scroller.add_widgets([home, *self._screens, self._navigation, *self._options])

  def show_event(self):
    super().show_event()
    for widget in (*self._screens, self._navigation, *self._options):
      widget.refresh()
