"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is adapted for WRX state reporting.
See the accompanying LICENSE.md for the custom license and attribution.
"""

from openpilot.cereal import log, custom
from openpilot.selfdrive.selfdrived.events import ET
from openpilot.selfdrive.selfdrived.mads.events import EventNameSP
from openpilot.selfdrive.selfdrived.state import SOFT_DISABLE_TIME
from openpilot.common.realtime import DT_CTRL

State = custom.ModularAssistiveDrivingSystem.ModularAssistiveDrivingSystemState
EventName = log.OnroadEvent.EventName

ACTIVE_STATES = (State.enabled, State.softDisabling, State.overriding)
ENABLED_STATES = (State.paused, *ACTIVE_STATES)

GEARS_ALLOW_PAUSED_SILENT = [EventNameSP.silentWrongGear, EventNameSP.silentReverseGear, EventNameSP.silentBrakeHold,
                             EventNameSP.silentDoorOpen, EventNameSP.silentSeatbeltNotLatched, EventNameSP.silentParkBrake]
GEARS_ALLOW_PAUSED = [EventName.wrongGear, EventName.reverseGear, EventName.brakeHold,
                      EventName.doorOpen, EventName.seatbeltNotLatched, EventName.parkBrake]


class StateMachine:
  def __init__(self, mads):
    self.selfdrive = mads.selfdrive
    self._events = mads.events
    self._events_sp = mads.events_sp
    self.soft_disable_timer = 0

    self.state = State.disabled

  def check_contains(self, event_type: str) -> bool:
    return bool(self._events.contains(event_type) or self._events_sp.contains(event_type))

  def check_contains_in_list(self) -> bool:
    return bool(self._events.contains_in_list(GEARS_ALLOW_PAUSED) or self._events_sp.contains_in_list(GEARS_ALLOW_PAUSED_SILENT))

  def update(self):
    # The stock state machine owns its own timer and alerts.
    self.soft_disable_timer = max(0, self.soft_disable_timer - 1)

    # A hard disengagement wins even when a pause and an enable coincide.
    if self.check_contains(ET.IMMEDIATE_DISABLE) or self._events.contains(ET.USER_DISABLE) or EventNameSP.lkasDisable in self._events_sp:
      self.state = State.disabled
    elif EventNameSP.silentLkasDisable in self._events_sp:
      if self.state != State.disabled or self.check_contains(ET.ENABLE):
        self.state = State.paused

    # ENABLED
    elif self.state == State.enabled:
      if self.check_contains(ET.SOFT_DISABLE):
        self.state = State.softDisabling
        self.soft_disable_timer = (self.selfdrive.state_machine.soft_disable_timer if self.selfdrive.enabled
                                   else int(SOFT_DISABLE_TIME / DT_CTRL))

      elif self.check_contains(ET.OVERRIDE_LATERAL):
        self.state = State.overriding

    # SOFT DISABLING
    elif self.state == State.softDisabling:
      if not self.check_contains(ET.SOFT_DISABLE):
        # no more soft disabling condition, so go back to ENABLED
        self.state = State.enabled

      elif self.soft_disable_timer <= 0:
        self.state = State.disabled

    # PAUSED
    elif self.state == State.paused:
      if self.check_contains(ET.ENABLE) and not self.check_contains(ET.NO_ENTRY):
        self.state = State.overriding if self.check_contains(ET.OVERRIDE_LATERAL) else State.enabled

    # OVERRIDING
    elif self.state == State.overriding:
      if self.check_contains(ET.SOFT_DISABLE):
        self.state = State.softDisabling
        self.soft_disable_timer = (self.selfdrive.state_machine.soft_disable_timer if self.selfdrive.enabled
                                   else int(SOFT_DISABLE_TIME / DT_CTRL))
      elif not self.check_contains(ET.OVERRIDE_LATERAL):
        self.state = State.enabled

    # DISABLED
    elif self.state == State.disabled:
      if self.check_contains(ET.ENABLE):
        if self.check_contains(ET.NO_ENTRY):
          if self.check_contains_in_list():
            self.state = State.paused

        else:
          if self.check_contains(ET.OVERRIDE_LATERAL):
            self.state = State.overriding
          else:
            self.state = State.enabled

    # check if MADS is engaged and actuators are enabled
    enabled = self.state in ENABLED_STATES
    active = self.state in ACTIVE_STATES
    return enabled, active
