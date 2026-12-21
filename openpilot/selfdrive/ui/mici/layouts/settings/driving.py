import time
from collections.abc import Callable

from opendbc.car import structs
from opendbc.car.subaru.values import CAR as SUBARU
from openpilot.cereal import log
from openpilot.sunnypilot.mads.wrx_test_drive import valid_session_id, wrx_test_enabled

from openpilot.system.ui.widgets.scroller import NavScroller
from openpilot.selfdrive.ui.mici.widgets.button import BigParamControl, BigMultiParamToggle, BigToggle, GreyBigButton
from openpilot.selfdrive.ui.mici.widgets.dialog import BigConfirmationCircleButton
from openpilot.system.ui.lib.application import gui_app
from openpilot.selfdrive.ui.layouts.settings.common import restart_needed_callback
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.selfdrive.ui.mici.layouts.settings.initial_cruise_speed import InitialCruiseSpeedButton

PERSONALITY_TO_INT = log.LongitudinalPersonality.schema.enumerants


class WrxTestConfirmation(NavScroller):
  def __init__(self, on_confirm: Callable[[], None]):
    super().__init__()
    accept = BigConfirmationCircleButton("request one\nWRX test", gui_app.texture("icons_mici/settings/device/lkas.png", 110, 110),
                                         lambda: self.dismiss(on_confirm), red=True)
    self._scroller.add_widgets([
      GreyBigButton("WRX steering test", "scroll to continue", gui_app.texture("icons_mici/setup/warning.png", 64, 64)),
      GreyBigButton("", "Closed course only.\nComms OK confirms\nPanda timing only."),
      GreyBigButton("", "Calibration required.\nSelect when Ready\nto request steering."),
      GreyBigButton("", "Wait for 'next ignition'\nbefore starting.\nTap again to cancel."),
      GreyBigButton("", "Cruise main can start\nautomatic steering\nwithout a set speed."),
      GreyBigButton("", "Keep hands on the wheel.\nTurn cruise main off\nto stop steering."),
      accept,
    ])


class WrxSteeringTest(BigToggle):
  def __init__(self):
    super().__init__("WRX\nMADS test", toggle_callback=self._toggle,
                     description="Closed course only. With MADS off, steering requires set cruise.\n" +
                                 "A request before Ready collects diagnostics only.\n" +
                                 "Select while parked when Ready. Steering requires calibration.\n" +
                                 "Request one run on the next ignition cycle. Tap again before starting to cancel.\n" +
                                 "MADS can steer automatically when cruise main is on, even without a set speed.")
    self.set_visible(self._supported)
    self.refresh()

  @staticmethod
  def _supported() -> bool:
    # The previous drive can be passive. Identification and Panda approval
    # still run independently on the next ignition.
    cp = ui_state.CP
    return cp is not None and cp.carFingerprint == SUBARU.SUBARU_WRX_2024 and cp.transmissionType == structs.CarParams.TransmissionType.manual

  def _parked(self) -> bool:
    return (self._supported() and ui_state.is_offroad() and not ui_state.ignition and not ui_state.engaged and
            ui_state.params.get_bool("IsOffroad"))

  @staticmethod
  def _ready() -> bool:
    params = ui_state.params
    return params.get_bool("WrxTestReady") and wrx_test_enabled(params)

  def refresh(self):
    parked = self._parked()
    request = ui_state.params.get("WrxTestRequested") if self._supported() else None
    requested = bool(request)
    ready = parked and self._ready()
    self.set_checked(parked and requested)
    self.set_enabled(parked)
    status = "Ready" if ready else "Not Ready"
    sm = ui_state.sm
    if (not ready and self._supported() and sm.alive["managerState"] and sm.valid["managerState"] and
        sm["managerState"].wrxCommsReady and wrx_test_enabled(ui_state.params)):
      status = "Comms OK"
    if requested and ready:
      status = "pending" if valid_session_id(request) else "reselect"
      if valid_session_id(request) and ui_state.params.get("WrxTestAccepted") == request:
        status = "next ignition"
    if self.value != status:
      self.set_value(status)

  def _confirm(self, ready: bool):
    # A parked selection is a request only. Manager requires a confirmation
    # newer than successful diagnostics. Never carry a tap across a change
    # in readiness during either asynchronous dismissal.
    if self._parked() and self._ready() == ready and not ui_state.params.get("WrxTestRequested"):
      # Only a ready confirmation carries an eligible timestamp. Enabling
      # a missing setting later cannot silently arm a parked selection.
      request = str(time.monotonic_ns()) if ready else "notReady"
      ui_state.params.put("WrxTestRequested", request, block=True)
    self.refresh()

  def _toggle(self, requested: bool):
    # BigToggle changes its display on release. Reflect only saved state.
    displayed = self.value
    self.refresh()
    if not self._parked() or requested == bool(ui_state.params.get("WrxTestRequested")):
      return
    if not requested:
      ui_state.params.remove("WrxTestRequested")
      self.refresh()
    elif displayed == self.value:
      ready = self._ready()
      gui_app.push_widget(WrxTestConfirmation(lambda: self._confirm(ready)))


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
    always_on_dm_toggle = BigParamControl("always-on driver monitor", "AlwaysOnDM", description="Monitor the driver even when sunnypilot is not engaged.")
    enable_openpilot = BigParamControl("enable sunnypilot", "OpenpilotEnabledToggle", toggle_callback=restart_needed_callback,
                                       description="Enable to use sunnypilot driver assistance.\n" +
                                                   "Disable to use your car's stock driver assistance.")


    self._wrx_test = WrxSteeringTest()
    self._scroller.add_widgets([
      self._personality_toggle,
      self._initial_cruise_speed,
      always_on_dm_toggle,
      ldw_toggle,
      enable_openpilot,
      self._wrx_test,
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

    sm = ui_state.sm
    stale = self._wrx_test.value == "Comms OK" and not sm.alive["managerState"]
    # On release, _toggle compares the displayed status with a fresh read.
    if sm.updated["deviceState"] or sm.updated["managerState"] or (stale and not self._wrx_test.is_pressed):
      self._wrx_test.refresh()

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
    self._wrx_test.refresh()

    if ui_state.CP is not None:
      self._personality_toggle.set_visible(ui_state.has_longitudinal_control)

    # Refresh toggles from params to mirror external changes
    for key, item in self._refresh_toggles:
      item.set_checked(ui_state.params.get_bool(key))
