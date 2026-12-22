"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is adapted for WRX state reporting.
See the accompanying LICENSE.md for the custom license and attribution.
"""

from enum import Enum, auto

from openpilot.selfdrive.selfdrived.events import EVENTS, ET


# Only the MADS event types used by the WRX. Keep the stock events and
# alert manager untouched when sunnypilot reclassifies an event.
class EventNameSP(Enum):
  lkasEnable = auto()
  lkasDisable = auto()
  silentLkasEnable = auto()
  silentLkasDisable = auto()
  silentBrakeHold = auto()
  silentWrongGear = auto()
  silentReverseGear = auto()
  silentDoorOpen = auto()
  silentSeatbeltNotLatched = auto()
  silentParkBrake = auto()
  controlsMismatchLateral = auto()


EVENTS_SP = {
  EventNameSP.lkasEnable: (ET.ENABLE,),
  EventNameSP.lkasDisable: (ET.USER_DISABLE,),
  EventNameSP.silentLkasEnable: (ET.ENABLE,),
  EventNameSP.silentLkasDisable: (ET.USER_DISABLE,),
  EventNameSP.silentBrakeHold: (ET.WARNING, ET.NO_ENTRY),
  EventNameSP.silentWrongGear: (ET.WARNING, ET.NO_ENTRY),
  EventNameSP.silentReverseGear: (ET.PERMANENT, ET.NO_ENTRY),
  EventNameSP.silentDoorOpen: (ET.WARNING, ET.NO_ENTRY),
  EventNameSP.silentSeatbeltNotLatched: (ET.WARNING, ET.NO_ENTRY),
  EventNameSP.silentParkBrake: (ET.WARNING, ET.NO_ENTRY),
  EventNameSP.controlsMismatchLateral: (ET.IMMEDIATE_DISABLE, ET.NO_ENTRY),
}


class MadsEvents(set):
  def contains(self, event_type: str) -> bool:
    return any(event_type in (EVENTS_SP[e] if isinstance(e, EventNameSP) else EVENTS.get(e, {})) for e in self)

  def contains_in_list(self, events) -> bool:
    return not self.isdisjoint(events)
