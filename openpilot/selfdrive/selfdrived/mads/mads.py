"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is adapted for WRX state reporting.
See the accompanying LICENSE.md for the custom license and attribution.
"""

from opendbc.car import structs
from opendbc.car.subaru.values import wrx_mads_shift
from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.selfdrive.car.wrx_mads import IGNORED_SAFETY_MODES, panda_state_valid, wrx_mads_profile
from openpilot.selfdrive.selfdrived.events import ET
from openpilot.selfdrive.selfdrived.mads.events import EventNameSP, MadsEvents
from openpilot.selfdrive.selfdrived.mads.state import GEARS_ALLOW_PAUSED_SILENT, State, StateMachine

ButtonType = structs.CarState.ButtonEvent.Type
EventName = log.OnroadEvent.EventName
GearShifter = structs.CarState.GearShifter


class MadsSteeringModeOnBrake:
  REMAIN_ACTIVE = 0
  PAUSE = 1
  DISENGAGE = 2


class ModularAssistiveDrivingSystem:
  """WRX subset of sunnypilot 5e47de5. This publishes session state only."""

  def __init__(self, selfdrive):
    self.selfdrive = selfdrive
    params = selfdrive.params
    self.main_enabled_toggle = params.get("MadsMainCruiseAllowed", return_default=True)
    self.unified_engagement_mode = params.get("MadsUnifiedEngagementMode", return_default=True)
    self.steering_mode_on_brake = params.get("MadsSteeringMode")
    self.enabled_toggle = params.get_bool("WrxMads") and wrx_mads_profile(selfdrive.CP, self.steering_mode_on_brake)
    self.events = MadsEvents()
    self.events_sp = MadsEvents()
    self.state_machine = StateMachine(self)
    self.valid = False
    self.enabled_prev = False
    self.enabled = False
    self.active = False
    self.lateral_mismatch_counter = 0

  def data_sample(self):
    # The native mismatch count is in selfdrived ticks, including repeated
    # observations of the same 10 Hz health packet. It is never a TX grant.
    if not self.active or self.selfdrive.enabled:
      self.lateral_mismatch_counter = 0
    elif any(not ps.controlsAllowedLateral for ps in self.selfdrive.sm['pandaStates']
             if ps.safetyModel not in IGNORED_SAFETY_MODES):
      self.lateral_mismatch_counter += 1

  def transition_paused_state(self):
    if self.state_machine.state != State.paused:
      self.events_sp.add(EventNameSP.silentLkasDisable)

  def pause_for(self, event, silent):
    if event in self.events:
      self.events.remove(event)
      self.events_sp.add(silent)
      self.transition_paused_state()

  def update_events(self, CS: structs.CarState):
    sd = self.selfdrive
    # Adjust only the session's event copy. A shift may continue an active
    # independent session, never create a new one or reclassify the gear.
    confirmed_drive = not CS.cruiseState.enabled and CS.gearShifter == GearShifter.unknown and CS.wrxStandbyDrive
    neutral_pause = CS.wrxShiftPause and CS.blockPcmEnable and CS.gearShifter == GearShifter.neutral and not CS.carNotReady
    if confirmed_drive or (self.active and not sd.enabled and (wrx_mads_shift(CS) or neutral_pause)):
      self.events.discard(EventName.wrongGear)

    pedal = EventName.pedalPressed in self.events and not (
      CS.gasPressed and not sd.CS_prev.gasPressed and sd.disengage_on_accelerator)
    braking = CS.brakePressed or CS.regenBraking or pedal
    pause_brake = self.steering_mode_on_brake == MadsSteeringModeOnBrake.PAUSE and braking
    if not sd.enabled and self.enabled:
      if CS.standstill:
        self.pause_for(EventName.doorOpen, EventNameSP.silentDoorOpen)
        self.pause_for(EventName.seatbeltNotLatched, EventNameSP.silentSeatbeltNotLatched)
      # Coasting to a stop in neutral can outlast the wrong-gear timeout.
      # Pause only an existing manual session below the WRX steering floor.
      # Forward drive, starting speed and live Panda permission still gate TX.
      stopping = (sd.CP.transmissionType == structs.CarParams.TransmissionType.manual and not CS.cruiseState.enabled and
                  CS.canValid and not CS.canTimeout and CS.blockPcmEnable and not CS.wrxStandbyDrive and
                  0 <= CS.vEgo < 16 * CV.MPH_TO_MS and
                  (CS.gearShifter == GearShifter.neutral or (CS.gearShifter == GearShifter.unknown and CS.carNotReady)) and
                  not MadsEvents(self.events - {EventName.wrongGear}).contains(ET.SOFT_DISABLE))
      if CS.vEgo < 2.5 or CS.gearShifter == GearShifter.reverse or stopping:
        self.pause_for(EventName.wrongGear, EventNameSP.silentWrongGear)
      self.pause_for(EventName.reverseGear, EventNameSP.silentReverseGear)
      self.pause_for(EventName.brakeHold, EventNameSP.silentBrakeHold)
      self.pause_for(EventName.parkBrake, EventNameSP.silentParkBrake)
      self.events.difference_update((EventName.preEnableStandstill, EventName.belowEngageSpeed, EventName.speedTooLow,
                                     EventName.cruiseDisabled, EventName.manualRestart, EventName.espActive))

    # The WRX cruise switch produces one qualified edge after the shared
    # cancel pulse clears. The dashboard bit cannot start a session.
    self.events.discard(EventName.wrongCarMode)
    if EventName.pcmEnable in self.events or EventName.buttonEnable in self.events:
      if not self.unified_engagement_mode or self.enabled or (sd.enabled and self.enabled_prev):
        self.events.difference_update((EventName.pcmEnable, EventName.buttonEnable))
    elif self.main_enabled_toggle and CS.cruiseState.wrxMainQualified and not sd.CS_prev.cruiseState.wrxMainQualified:
      self.events_sp.add(EventNameSP.lkasEnable)

    for be in CS.buttonEvents:
      if be.type == ButtonType.lkas and be.pressed and CS.cruiseState.wrxMainQualified:
        self.events_sp.add(EventNameSP.lkasDisable if self.enabled else EventNameSP.lkasEnable)

    # Account for a brake held through the initial enable edge too.
    if pause_brake and not sd.enabled:
      self.transition_paused_state()
    if self.steering_mode_on_brake == MadsSteeringModeOnBrake.DISENGAGE and braking:
      self.events_sp.add(EventNameSP.lkasDisable)
    if self.state_machine.state == State.paused and not pause_brake and not self.events_sp.contains_in_list(GEARS_ALLOW_PAUSED_SILENT):
      self.events_sp.add(EventNameSP.silentLkasEnable)

    if self.lateral_mismatch_counter >= 200:
      self.events_sp.add(EventNameSP.controlsMismatchLateral)

    self.events.difference_update((EventName.pcmDisable, EventName.buttonCancel, EventName.pedalPressed, EventName.wrongCruiseMode))

  def update(self, CS: structs.CarState, car_state_valid: bool):
    sd = self.selfdrive
    self.valid = car_state_valid and sd.initialized and not sd.CP.passive and panda_state_valid(sd.sm, sd.CP)
    if not (self.valid and self.enabled_toggle and CS.cruiseState.wrxMainQualified):
      self.enabled = self.active = False
      self.state_machine.state = State.disabled
      self.state_machine.soft_disable_timer = 0
      self.lateral_mismatch_counter = 0
    else:
      self.events.clear()
      self.events.update(sd.events.names)
      self.events_sp.clear()
      self.data_sample()
      self.update_events(CS)
      self.enabled, self.active = self.state_machine.update()
    self.enabled_prev = sd.enabled
