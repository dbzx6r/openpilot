import math
from collections.abc import Callable

import raylib_nb as rl

from openpilot.cereal import log
from opendbc.car.subaru.values import WRX_CARS

from openpilot.system.ui.widgets.scroller import NavScroller
from openpilot.selfdrive.ui.mici.widgets.button import BigButton, BigParamControl, BigMultiParamToggle
from openpilot.system.ui.lib.application import gui_app
from openpilot.selfdrive.ui.layouts.settings.common import restart_needed_callback
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.selfdrive.ui.mici.layouts.settings.initial_cruise_speed import InitialCruiseSpeedButton
from openpilot.selfdrive.ui.mici.layouts.settings.sunnypilot import SunnypilotLayoutMici
from openpilot.selfdrive.ui.mici.layouts.settings.wrxpilot import WrxPilotLayoutMici

PERSONALITY_TO_INT = log.LongitudinalPersonality.schema.enumerants


ICON_COLOR = rl.Color(255, 255, 255, int(255 * 0.9))


def draw_sun(x: float, y: float):
  center = rl.Vector2(x, y)
  rl.draw_circle_v(center, 13, ICON_COLOR)
  for i in range(8):
    dx, dy = math.cos(i * math.pi / 4), math.sin(i * math.pi / 4)
    start, end = rl.Vector2(x + 21 * dx, y + 21 * dy), rl.Vector2(x + 29 * dx, y + 29 * dy)
    rl.draw_line_ex(start, end, 6, ICON_COLOR)
    rl.draw_circle_v(start, 3, ICON_COLOR)
    rl.draw_circle_v(end, 3, ICON_COLOR)


def draw_shift_pattern(x: float, y: float):
  rl.draw_line_ex(rl.Vector2(x - 24, y), rl.Vector2(x + 24, y), 6, ICON_COLOR)
  for dx in (-24, 0, 24):
    rl.draw_line_ex(rl.Vector2(x + dx, y - 22), rl.Vector2(x + dx, y + 22), 6, ICON_COLOR)
    for dy in (-22, 22):
      rl.draw_circle_v(rl.Vector2(x + dx, y + dy), 6, ICON_COLOR)


class SubmenuButton(BigButton):
  def __init__(self, text: str, draw_icon: Callable[[float, float], None]):
    super().__init__(text)
    self._draw_icon = draw_icon

  def _get_label_font_size(self):
    return 64

  def _draw_content(self, btn_y: float):
    super()._draw_content(btn_y)
    self._draw_icon(self._rect.x + self._rect.width - 72, btn_y + 56)


class DrivingLayoutMici(NavScroller):
  def __init__(self):
    super().__init__()

    self._personality_toggle = BigMultiParamToggle("driving personality", "LongitudinalPersonality", ["aggressive", "standard", "relaxed"],
                                                   description="Standard is recommended.\n" +
                                                               "Aggressive follows closer, with firmer gas and braking.\n" +
                                                               "Relaxed follows at the same distance as Standard, with gentler acceleration.\n" +
                                                               "Use the steering wheel distance button on supported cars.")
    self._initial_cruise_speed = InitialCruiseSpeedButton()
    self._initial_cruise_speed.set_visible(lambda: ui_state.CP is not None and ui_state.has_longitudinal_control and not ui_state.CP.pcmCruise)
    ldw_toggle = BigParamControl("lane departure warnings", "IsLdwEnabled",
                                 description="Warn when you drift across a detected lane line.\n" +
                                             "Only above 31 mph (50 km/h), with no turn signal.")
    always_on_dm_toggle = BigParamControl("always-on driver monitor", "AlwaysOnDM", description="Monitor the driver even when openpilot is not engaged.")
    enable_openpilot = BigParamControl("enable openpilot", "OpenpilotEnabledToggle", toggle_callback=restart_needed_callback,
                                       description="Enable to use openpilot driver assistance.\n" +
                                                   "Disable to use your car's stock driver assistance.")

    sunnypilot_panel = SunnypilotLayoutMici()
    sunnypilot_btn = SubmenuButton("sunnypilot", draw_sun)
    sunnypilot_btn.set_click_callback(lambda: gui_app.push_widget(sunnypilot_panel))

    wrxpilot_panel = WrxPilotLayoutMici()
    wrxpilot_btn = SubmenuButton("wrxPilot", draw_shift_pattern)
    wrxpilot_btn.set_click_callback(lambda: gui_app.push_widget(wrxpilot_panel))
    wrxpilot_btn.set_visible(lambda: ui_state.CP is not None and ui_state.CP.carFingerprint in WRX_CARS)

    self._scroller.add_widgets([
      sunnypilot_btn,
      wrxpilot_btn,
      self._personality_toggle,
      self._initial_cruise_speed,
      always_on_dm_toggle,
      ldw_toggle,
      enable_openpilot,
    ])

    # Toggle lists
    self._refresh_toggles = (
      ("IsLdwEnabled", ldw_toggle),
      ("AlwaysOnDM", always_on_dm_toggle),
      ("OpenpilotEnabledToggle", enable_openpilot),
    )

    enable_openpilot.set_enabled(lambda: not ui_state.engaged)
    always_on_dm_toggle.set_enabled(not ui_state.params.get_bool("AlwaysOnDMLock"))

    if ui_state.params.get_bool("ShowDebugInfo"):
      gui_app.set_show_touches(True)
      gui_app.set_show_fps(True)

    ui_state.add_engaged_transition_callback(self._update_toggles)

  def _update_state(self):
    super()._update_state()

    if ui_state.sm.updated["selfdriveState"]:
      personality = PERSONALITY_TO_INT[ui_state.sm["selfdriveState"].personality]
      if personality != ui_state.personality and ui_state.started:
        self._personality_toggle.set_value(self._personality_toggle._options[personality])
      ui_state.personality = personality

  def show_event(self):
    super().show_event()
    self._update_toggles()

  def _update_toggles(self):
    ui_state.update_params()
    self._initial_cruise_speed.refresh()

    if ui_state.CP is not None:
      self._personality_toggle.set_visible(ui_state.has_longitudinal_control)

    # Refresh toggles from params to mirror external changes
    for key, item in self._refresh_toggles:
      item.set_checked(ui_state.params.get_bool(key))
