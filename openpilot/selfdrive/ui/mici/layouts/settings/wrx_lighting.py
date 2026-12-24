"""Offroad, display-only selector for WRX hazard previews."""
import time

import raylib_nb as rl

from opendbc.car.subaru.values import WRX_CARS
from openpilot.selfdrive.ui.mici.layouts.settings.hazard_patterns import FACTORY, OFF, PATTERNS, lamps_at
from openpilot.selfdrive.ui.mici.widgets.button import BigButton
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FontWeight, TextAlignment, gui_app
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.label import gui_label
from openpilot.system.ui.widgets.nav_widget import NavWidget

KEY = "WrxHazardPreview"
AMBER = rl.Color(255, 180, 56, 255)
DARK = rl.Color(37, 40, 45, 255)
MUTED = rl.Color(174, 180, 190, 255)


def available() -> bool:
  return ui_state.is_offroad() and not ui_state.ignition and ui_state.CP is not None and ui_state.CP.carFingerprint in WRX_CARS


class SubaruLightingButton(BigButton):
  def __init__(self):
    super().__init__("Subaru lighting", "Hazard previews",
                     description="Tap to preview. Exterior lights stay factory.\n" +
                                 "For stationary shows on private property where permitted.")
    self.set_enabled(available)
    self.set_click_callback(lambda: gui_app.push_widget(LightingLayout()))

  def _draw_content(self, btn_y: float):
    super()._draw_content(btn_y)
    x, y = self.rect.x + self.rect.width - 73, btn_y + 66
    for size in (34, 17):
      top = rl.Vector2(x, y - size)
      left = rl.Vector2(x - size, y + size * 0.7)
      right = rl.Vector2(x + size, left.y)
      for a, b in ((top, left), (left, right), (right, top)):
        rl.draw_line_ex(a, b, 6, AMBER)


class PatternButton(Widget):
  def __init__(self, name: str):
    super().__init__()
    self.lines = ("Alternating", "Double Flash") if name == "Alternating Double Flash" else (name,)
    self.selected = False

  def _render(self, rect):
    background = AMBER if self.selected else DARK
    rl.draw_rectangle_rounded(rect, 0.47, 8, rl.Color(97, 76, 45, 255) if self.is_pressed else background)
    ink = rl.BLACK if self.selected and not self.is_pressed else rl.WHITE
    for i, line in enumerate(self.lines):
      y = rect.y + (i - (len(self.lines) - 1) / 2) * 26
      gui_label(rl.Rectangle(rect.x, y, rect.width, rect.height), line, 24, ink, FontWeight.SEMI_BOLD, TextAlignment.CENTER)


def draw_lamp(x: float, y: float, direction: int, lit: bool):
  # Two small mirrored lamp clusters keep the rest of the screen steady.
  color = AMBER if lit else rl.Color(84, 68, 47, 255)
  for i in range(3):
    tip = x + direction * i * 22
    for dy in (-14, 14):
      rl.draw_line_ex(rl.Vector2(tip - direction * 14, y + dy), rl.Vector2(tip + direction * 2, y), 8, color)


class LightingLayout(NavWidget):
  def __init__(self):
    super().__init__()
    self._selected = FACTORY
    self._start: float | None = None
    self._buttons = {name: self._child(PatternButton(name)) for name in PATTERNS}
    for name, button in self._buttons.items():
      button.set_click_callback(lambda pattern=name: self._select(pattern))
      button.set_enabled(lambda: self.enabled and not self.is_dismissing)

  def show_event(self):
    super().show_event()
    saved = ui_state.params.get(KEY, return_default=True)
    self._selected = saved if saved in PATTERNS else FACTORY
    self._start = None  # Reopening settings never starts a flashing animation.

  def _select(self, name: str):
    if not available() or self.is_dismissing:
      return
    if name != self._selected:
      ui_state.params.put(KEY, name, block=True)
      self._selected = name
    self._start = time.monotonic()

  def _render(self, rect):
    if not available():
      self._start = None
      if self.enabled:
        self.dismiss()
      return

    elapsed = int((time.monotonic() - self._start) * 1000) if self._start is not None else -1
    left, right = lamps_at(self._selected, elapsed) if self.enabled and 0 <= elapsed < 3000 else OFF
    draw_lamp(rect.x + 87, rect.y + 47, -1, left)
    draw_lamp(rect.x + rect.width - 87, rect.y + 47, 1, right)
    gui_label(rl.Rectangle(rect.x, rect.y + 16, rect.width, 34), "Hazards", 30, rl.WHITE, FontWeight.BOLD, TextAlignment.CENTER)
    gui_label(rl.Rectangle(rect.x, rect.y + 48, rect.width, 24), "Preview only", 21, MUTED, FontWeight.MEDIUM, TextAlignment.CENTER)

    width = (rect.width - 48) / 3
    for i, (name, button) in enumerate(self._buttons.items()):
      button.selected = name == self._selected
      button.render(rl.Rectangle(rect.x + 14 + (i % 3) * (width + 10), rect.y + 82 + (i // 3) * 76, width, 66))
