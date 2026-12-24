import time
import raylib_nb as rl
import openpilot.cereal.messaging as messaging
from openpilot.cereal import log
from openpilot.selfdrive.navigation.helpers import latest_gps_source
from openpilot.selfdrive.ui.mici.layouts.navigation import NavigationPicker
from openpilot.selfdrive.ui.mici.layouts.settings.settings import SettingsLayout
from openpilot.selfdrive.ui.mici.layouts.offroad_alerts import MiciOffroadAlerts
from openpilot.selfdrive.ui.mici.onroad.augmented_road_view import AugmentedRoadView
from openpilot.selfdrive.ui.mici.scenery.drive import DriveRecorder
from openpilot.selfdrive.ui.mici.scenery.drive_card import DriveCard
from openpilot.selfdrive.ui.mici.scenery.home import WrxHomeLayout, is_wrx
from openpilot.selfdrive.ui.ui_state import device, ui_state
from openpilot.selfdrive.ui.mici.layouts.onboarding import OnboardingWindow
from openpilot.selfdrive.ui.body.layouts.onroad import BodyLayout
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.scroller import Scroller
from openpilot.system.ui.lib.application import gui_app


ONROAD_DELAY = 2.5  # seconds
GREET_IGNITION_OFF_TIME = 60 * 60  # greet again when the car turns on after being off this long


class MiciMainLayout(Scroller):
  def __init__(self):
    super().__init__(snap_items=True, spacing=0, pad=0, scroll_indicator=False, edge_shadows=False)

    self._pm = messaging.PubMaster(['bookmarkButton', 'userBookmark'])

    self._prev_onroad = False
    self._prev_standstill = False
    self._onroad_time_delay: float | None = None
    self._prev_ignition = False
    self._ignition_off_time = time.monotonic()  # home already greets on boot

    # Initialize widgets
    self._home_layout = WrxHomeLayout()
    self._alerts_layout = MiciOffroadAlerts()
    self._settings_layout = SettingsLayout()
    self._navigation_picker = NavigationPicker()
    self._drive_recorder = DriveRecorder()
    self._drive_card = DriveCard()
    self._car_onroad_layout = AugmentedRoadView(bookmark_callback=self._on_bookmark_clicked,
                                                 navigate_callback=lambda: gui_app.push_widget(self._navigation_picker))
    self._body_onroad_layout = BodyLayout()

    # Initialize widget rects
    for widget in (self._home_layout, self._alerts_layout, self._settings_layout,
                   self._car_onroad_layout, self._body_onroad_layout):
      # TODO: set parent rect and use it if never passed rect from render (like in Scroller)
      widget.set_rect(rl.Rectangle(0, 0, gui_app.width, gui_app.height))

    self._scroller.add_widgets([
      self._home_layout,
      self._car_onroad_layout,
      self._body_onroad_layout,
    ])
    self._scroller.set_reset_scroll_at_show(False)

    # Disable scrolling when onroad is interacting with bookmark
    self._scroller.set_scrolling_enabled(lambda: not self._car_onroad_layout.is_swiping_left())

    # Set callbacks
    self._setup_callbacks()

    gui_app.add_nav_stack_tick(self._handle_transitions)
    gui_app.add_nav_stack_tick(self._record_drive)
    ui_state.add_offroad_transition_callback(self._on_offroad_transition)
    gui_app.push_widget(self)

    # Start onboarding if terms or training not completed, make sure to push after self
    self._onboarding_window = OnboardingWindow(lambda: gui_app.pop_widgets_to(self))
    if not self._onboarding_window.completed:
      gui_app.push_widget(self._onboarding_window)

    # initialize correct onroad layout
    self._on_body_changed()

  @property
  def _onroad_layout(self) -> Widget:
    # For scroll_to
    return self._body_onroad_layout if ui_state.is_body else self._car_onroad_layout

  def _setup_callbacks(self):
    self._alerts_layout.set_pairing_callback(self._settings_layout.show_pairing)
    self._home_layout.set_callbacks(
      on_settings=lambda: gui_app.push_widget(self._settings_layout),
      on_alerts=lambda: gui_app.push_widget(self._alerts_layout),
      alert_count_callback=self._alerts_layout.active_alerts,
      alert_icon_callback=self._alerts_layout.highest_severity_icon,
    )
    self._home_layout.set_car_click_callback(self._show_last_drive)
    for layout in (self._car_onroad_layout, self._body_onroad_layout):
      layout.set_click_callback(lambda: self._scroll_to(self._home_layout))

    device.add_interactive_timeout_callback(self._on_interactive_timeout)
    ui_state.add_on_body_changed_callbacks(self._on_body_changed)

  def _scroll_to(self, layout: Widget):
    layout_x = int(layout.rect.x)
    self._scroller.scroll_to(layout_x, smooth=True)

  def _handle_transitions(self):
    # greet when getting in the car after it's been off for a while
    if ui_state.ignition != self._prev_ignition:
      self._prev_ignition = ui_state.ignition
      if not ui_state.ignition:
        self._ignition_off_time = time.monotonic()
      elif time.monotonic() - self._ignition_off_time > GREET_IGNITION_OFF_TIME:
        self._home_layout.play_wake_animation()

    # Don't pop if onboarding
    if gui_app.widget_in_stack(self._onboarding_window):
      return

    if ui_state.started != self._prev_onroad:
      self._prev_onroad = ui_state.started

      # onroad: after delay, pop nav stack and scroll to onroad
      # offroad: immediately scroll to home, but don't pop nav stack (can stay in settings)
      if ui_state.started:
        self._onroad_time_delay = rl.get_time()
      else:
        self._onroad_time_delay = None
        self._scroll_to(self._home_layout)

    # FIXME: these two pops can interrupt user interacting in the settings
    if self._onroad_time_delay is not None and rl.get_time() - self._onroad_time_delay >= ONROAD_DELAY:
      gui_app.pop_widgets_to(self, lambda: self._scroll_to(self._onroad_layout))
      self._onroad_time_delay = None

    # When car leaves standstill, pop nav stack and scroll to onroad
    CS = ui_state.sm["carState"]
    # A passenger may be typing an address, so the navigation picker stays open until an alert needs the screen
    picking = gui_app.widget_in_stack(self._navigation_picker)
    if picking and ui_state.started and ui_state.sm["selfdriveState"].alertStatus != log.SelfdriveState.AlertStatus.normal:
      gui_app.pop_widgets_to(self, lambda: self._scroll_to(self._onroad_layout))
    elif not CS.standstill and self._prev_standstill and not picking:
      gui_app.pop_widgets_to(self, lambda: self._scroll_to(self._onroad_layout))
    self._prev_standstill = CS.standstill

  def _record_drive(self):
    sm = ui_state.sm
    if not (ui_state.started and ui_state.wrx_drive_card and is_wrx()):
      return
    if sm.updated["carState"] and sm.valid["carState"]:
      CS = sm["carState"]
      curvature = sm["controlsState"].curvature if sm.valid["controlsState"] else 0.
      self._drive_recorder.update(sm.logMonoTime["carState"] * 1e-9, CS.vEgo, CS.aEgo, curvature)
      source = latest_gps_source(sm)
      if source is not None and sm.updated[source] and CS.vEgo > 1:
        gps = sm[source]
        self._drive_recorder.update_position(gps.longitude, gps.latitude, gps.horizontalAccuracy)

  def _on_offroad_transition(self):
    if ui_state.started:
      self._drive_recorder.reset()
      return
    drive = self._drive_recorder.finish(ui_state.params.get("WrxBestDrive", return_default=True))
    if drive is None or not ui_state.wrx_drive_card:
      return
    ui_state.params.put("WrxBestDrive", drive["best"])
    ui_state.params.put("WrxLastDrive", drive)
    # settings and onboarding stay as they are
    if gui_app.get_active_widget() == self:
      self._drive_card.show(drive)

  def _show_last_drive(self):
    drive = ui_state.params.get("WrxLastDrive") if ui_state.wrx_drive_card and not ui_state.started else None
    if drive:
      self._drive_card.show(drive)

  def _on_interactive_timeout(self):
    # Don't pop if onboarding
    if gui_app.widget_in_stack(self._onboarding_window):
      return

    if ui_state.started:
      # Don't pop if at standstill
      if not ui_state.sm["carState"].standstill:
        gui_app.pop_widgets_to(self, lambda: self._scroll_to(self._onroad_layout))
    else:
      # Screen turns off on timeout offroad, so pop immediately without animation
      gui_app.pop_widgets_to(self, instant=True)
      self._scroll_to(self._home_layout)

  def _on_bookmark_clicked(self):
    for service in ('bookmarkButton', 'userBookmark'):
      msg = messaging.new_message(service, valid=True)
      self._pm.send(service, msg)

  def _on_body_changed(self):
    self._car_onroad_layout.set_visible(not ui_state.is_body)
    self._body_onroad_layout.set_visible(bool(ui_state.is_body))
