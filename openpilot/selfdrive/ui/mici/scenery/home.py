"""A home screen that shows the car, on a drawn road under the real sky."""
import datetime
import math
from collections.abc import Callable
from zoneinfo import ZoneInfo

import raylib_nb as rl

from openpilot.cereal import log
from opendbc.car.subaru.values import WRX_CARS
from openpilot.selfdrive.ui.mici.layouts.home import ALERTS_ZONE_WIDTH, MiciHomeLayout
from openpilot.selfdrive.ui.mici.onroad.hud_renderer import _draw_text
from openpilot.selfdrive.ui.mici.scenery import sky
from openpilot.selfdrive.ui.mici.scenery.layer import draw_dot
from openpilot.selfdrive.ui.mici.scenery.scene import Scene
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FontWeight, MousePos, gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached

SKY_UPDATE = 20.  # s
VALID_TIME = 1735689600  # 2025, the clock starts far in the past without a connection
DEFAULT_POSITION = (39.8, -98.6)  # middle of the US, until there has been a GPS fix

WAKE_TIME = 1.6
GREEN, AMBER, GRAY = (76, 217, 120), (255, 176, 60), (150, 154, 168)


def is_wrx() -> bool:
  return ui_state.CP is not None and ui_state.CP.carFingerprint in WRX_CARS


def greeting(hour: float) -> str:
  if 4 <= hour < 12:
    return "Good morning"
  return "Good afternoon" if 12 <= hour < 17 else "Good evening"


def local_hour(unix: float, zone: str, longitude: float) -> float:
  """By the time zone from the settings. Without one, by the sun, which is within an hour or two"""
  if zone:
    now = datetime.datetime.fromtimestamp(unix, ZoneInfo(zone))
    return now.hour + now.minute / 60
  return (unix / 3600 + longitude / 15) % 24


def last_position() -> tuple[float, float]:
  """(latitude, longitude) of the last GPS fix, which only moves the sun and moon"""
  data = ui_state.params.get("LastGPSPosition")
  if data:
    try:
      with log.Event.from_bytes(data) as event:
        gps = event.gpsLocationExternal
        return gps.latitude, gps.longitude
    except Exception:  # a damaged file must not stop the home screen
      pass
  return DEFAULT_POSITION


def ready_status(alerts: int) -> tuple[str, tuple]:
  if ui_state.started:
    return "On the road", GREEN
  if ui_state.panda_type == log.PandaState.PandaType.unknown:
    return "Not connected to the car", GRAY
  if alerts > 0:
    return "Check alerts", AMBER
  return "Ready to drive", GREEN


def ease(t: float) -> float:
  return 1 - (1 - min(max(t, 0.), 1.)) ** 3


def arrival(wake: float) -> float:
  """How far the car has pulled up. Exactly 1 at the end, since only then can finished pictures be reused"""
  return 1. if wake >= 1 else max((wake - .13) / .87, 0.)


class WrxHomeLayout(MiciHomeLayout):
  """Falls back to the standard home screen when it is off, or in any other car"""

  def __init__(self):
    super().__init__()
    self._scene: Scene | None = None
    self._sky_time: float | None = None
    self._stars = True
    self._greeting = "Hello"
    self._on_car_click: Callable[[], None] | None = None

  def set_car_click_callback(self, callback: Callable[[], None]):
    self._on_car_click = callback

  @property
  def _scenic(self) -> bool:
    return ui_state.wrx_home and is_wrx()

  def _handle_mouse_release(self, mouse_pos: MousePos):
    alerts = self._alert_count_callback() if self._alert_count_callback else 0
    if self._scenic and not alerts and self._on_car_click and mouse_pos.x - self.rect.x > self.rect.width - ALERTS_ZONE_WIDTH:
      self._on_car_click()
    else:
      super()._handle_mouse_release(mouse_pos)

  def _update_sky(self):
    now = rl.get_time()
    stars = "stars" in ui_state.wrx_effects
    if self._sky_time is not None and now - self._sky_time < SKY_UPDATE and stars == self._stars:
      return
    self._sky_time, self._stars = now, stars
    unix = datetime.datetime.now(datetime.UTC).timestamp()
    if self._scene is None:
      self._scene = Scene()
    if unix < VALID_TIME:
      self._scene.set_sky(-18., stars=stars)
      self._greeting = "Hello"
      return
    latitude, longitude = last_position()
    altitude, rising = sky.sun(unix, latitude, longitude)
    self._scene.set_sky(altitude, rising, sky.moon(unix, latitude, longitude)[0], sky.moon_phase(unix), stars)
    self._greeting = greeting(local_hour(unix, ui_state.nav_time_zone, longitude))

  def _render(self, rect: rl.Rectangle):
    if not self._scenic:
      super()._render(rect)
      return
    if self._wake_pending and abs(self.rect.x) < self.rect.width / 2:
      self._wake_pending = False
      self._wake_start = rl.get_time()

    self._update_sky()
    assert self._scene is not None
    t = rl.get_time()
    x, y = self.rect.x, self.rect.y
    wake = (t - self._wake_start) / WAKE_TIME if self._wake_start is not None else 1.
    if wake >= 1:
      self._wake_start = None

    rl.begin_scissor_mode(int(x), int(y), int(self.rect.width), int(self.rect.height))
    self._scene.draw(x, y, t, ui_state.wrx_color, arrival(wake), ui_state.wrx_effects)
    if wake < .5:
      rl.draw_rectangle_rec(self.rect, rl.Color(0, 0, 0, int(255 * (1 - wake * 2))))

    clip = self.rect
    title = ease(wake * 1.6)
    _draw_text(gui_app.font(FontWeight.DISPLAY), self._greeting, rl.Vector2(x + 18, y + 4 + 26 * (1 - title)), 60, title, clip)
    name = ease(wake * 1.6 - .25)
    _draw_text(gui_app.font(FontWeight.MEDIUM), "Subaru WRX", rl.Vector2(x + 21, y + 66 + 18 * (1 - name)), 28, .78 * name, clip)
    self._draw_status(x + 20, y + 106, ease(wake * 1.6 - .5), t)
    self._render_footer()
    rl.end_scissor_mode()

  def _draw_status(self, x: float, y: float, alpha: float, t: float):
    text, color = ready_status(self._alert_count_callback() if self._alert_count_callback else 0)
    font = gui_app.font(FontWeight.SEMI_BOLD)
    width, height = measure_text_cached(font, text, 26).x + 54, 42
    pill = rl.Rectangle(x, y, width, height)
    rl.draw_rectangle_rounded(pill, 1., 12, rl.Color(8, 9, 20, int(140 * alpha)))
    center = (x + 22, y + height / 2)
    if color != GRAY:  # a slow ripple out of the dot
      ripple = (t * .5) % 1
      draw_dot(*center, 6 + 9 * ripple, color, .43 * alpha * (1 - ripple) ** 2)
    draw_dot(*center, 6 + .5 * math.sin(t * math.pi), color, alpha)
    rl.draw_text_ex(font, text, rl.Vector2(x + 38, y + (height - 26) / 2 - 1), 26, 0, rl.Color(255, 255, 255, int(235 * alpha)))
