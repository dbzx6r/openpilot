from opendbc.car.subaru.values import SubaruFlags
from openpilot.common.constants import CV
from openpilot.selfdrive.car.wrx_mads import wrx_mads_build
from openpilot.selfdrive.ui.mici.widgets.button import BigMultiToggle, BigParamControl
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import MousePos
from openpilot.system.ui.widgets.scroller import NavScroller

PAUSE_SPEEDS = (10, 15, 20)  # mph


def has_blind_spot_monitor() -> bool:
  CP = ui_state.CP
  # Other brands keep this in their own flags. The display stays empty there if the car has none.
  return CP is not None and (CP.brand != "subaru" or bool(CP.flags & SubaruFlags.HAS_BSM))


class PauseSpeedToggle(BigMultiToggle):
  KEY = "BlinkerMinLateralControlSpeed"

  def __init__(self):
    super().__init__("pause below", self._labels(), description="Steering pauses below this speed while one turn signal is on.\n" +
                                                                "Turn on \"pause when signaling\" to use it.")
    self.refresh()

  @staticmethod
  def _labels() -> list[str]:
    return [f"{round(s * CV.MPH_TO_KPH)} km/h" if ui_state.is_metric else f"{s} mph" for s in PAUSE_SPEEDS]

  def refresh(self):
    self._options = self._labels()
    speed = ui_state.params.get(self.KEY, return_default=True)
    self.set_value(self._options[PAUSE_SPEEDS.index(speed) if speed in PAUSE_SPEEDS else -1])

  def _handle_mouse_release(self, mouse_pos: MousePos):
    super()._handle_mouse_release(mouse_pos)
    ui_state.params.put(self.KEY, PAUSE_SPEEDS[self._options.index(self.value)], block=True)


class SunnypilotLayoutMici(NavScroller):
  def __init__(self):
    super().__init__()

    self._toggles: list[BigParamControl] = []
    if wrx_mads_build():
      mads = BigParamControl("MADS", "WrxMads",
                             description="Experimental for the 2024 and 2026 WRX manual. Not yet tested on a 2026. Takes effect next ignition.\n" +
                                         "Steering can stay on without set cruise and while braking. Use cruise main to turn it off.")
      mads.set_enabled(ui_state.is_offroad)
      self._toggles.append(mads)

    self._blinker_pause = BigParamControl("pause when signaling", "BlinkerPauseLateralControl",
                                          description="Release the wheel for low speed turns while one turn signal is on.\n" +
                                                      "Steer the turn yourself. Steering returns after the signal, once MADS or cruise allows it.")
    self._pause_speed = PauseSpeedToggle()
    self._pause_speed.set_enabled(lambda: self._blinker_pause._checked)

    green_light = BigParamControl("green light alert", "GreenLightAlert",
                                  description="Chime when you are stopped and the light may have turned green.\n" +
                                              "This is a guess from the camera and can be wrong. Always check the light.")
    lead_depart = BigParamControl("lead car alert", "LeadDepartAlert",
                                  description="Chime when you are stopped and the car ahead drives away.")
    road_edge = BigParamControl("road edge check", "RoadEdgeLaneChangeEnabled",
                                description="Block a lane change when the camera sees a road edge there.\n" +
                                            "It can miss an edge or be wrong. Always check yourself.")
    lead_speed = BigParamControl("lead car speed", "LeadCarSpeed",
                                 description="Show the speed of the car ahead on the driving screen.\n" +
                                             "On cars without radar support this is estimated from the camera.")
    lead_gap = BigParamControl("seconds behind", "LeadCarGap",
                               description="Show how many seconds you are behind the car ahead.\n" +
                                           "On cars without radar support this is estimated from the camera.")
    blind_spot = BigParamControl("blind spot display", "BlindSpot",
                                 description="Show a warning on the driving screen when the car detects something in your blind spot.\n" +
                                             "Needs a car with blind spot monitoring. Always check yourself.")
    blind_spot.set_enabled(has_blind_spot_monitor)
    quiet_mode = BigParamControl("quiet mode", "QuietMode",
                                 description="Mute the engage, disengage and can't engage sounds.\n" +
                                             "Warnings, driver monitoring and the alerts you turn on here still play.")
    self._toggles += [self._blinker_pause, road_edge, green_light, lead_depart, lead_speed, lead_gap, blind_spot, quiet_mode]

    widgets = list(self._toggles)
    widgets.insert(widgets.index(self._blinker_pause) + 1, self._pause_speed)
    self._scroller.add_widgets(widgets)

  def show_event(self):
    super().show_event()
    # Mirror external changes
    for toggle in self._toggles:
      toggle.refresh()
    self._pause_speed.refresh()
