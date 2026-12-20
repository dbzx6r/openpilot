"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

import time

from openpilot.cereal import log, custom

from opendbc.car import structs
from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.car.subaru.values import CAR, WRX_CARS, WRX_INPUT_TIMEOUT_NS, is_wrx_angle_candidate
from opendbc.car.subaru.wrx_angle import WrxAngleLimits
from opendbc.car.subaru.wrx_controller import wrx_shift_continuation
from openpilot.common.params import Params
from openpilot.selfdrive.selfdrived.events import ET
from openpilot.sunnypilot.mads.helpers import MadsSteeringModeOnBrake, read_steering_mode_param, MADS_NO_ACC_MAIN_BUTTON
from openpilot.sunnypilot.mads.state import StateMachine, GEARS_ALLOW_PAUSED_SILENT

State = custom.ModularAssistiveDrivingSystem.ModularAssistiveDrivingSystemState
ButtonType = structs.CarState.ButtonEvent.Type
EventName = log.OnroadEvent.EventName
EventNameSP = custom.OnroadEventSP.EventName
GearShifter = structs.CarState.GearShifter
SafetyModel = structs.CarParams.SafetyModel

SET_SPEED_BUTTONS = (ButtonType.accelCruise, ButtonType.resumeCruise, ButtonType.decelCruise, ButtonType.setCruise)
IGNORED_SAFETY_MODES = (SafetyModel.silent, SafetyModel.noOutput)


class ModularAssistiveDrivingSystem:
  def __init__(self, selfdrive):
    self.CP = selfdrive.CP
    self.CP_SP = selfdrive.CP_SP
    self.wrx_angle_limits = WrxAngleLimits(self.CP) if self.CP.carFingerprint in WRX_CARS else None
    self.wrx_main_request_ns = 0
    self.wrx_main_pulse_ns = 0
    self.wrx_release_report_ns = 0
    self.wrx_candidate = is_wrx_angle_candidate(self.CP)
    # Original request time, target base grant, in-shift transfer, earliest valid report.
    self.wrx_pending: tuple[int, bool, bool, int] | None = None
    self.wrx_confirmed_ns = 0
    self.wrx_last_report_ns = 0
    self.params = selfdrive.params

    self.enabled = False
    self.active = False
    self.available = False
    self.lateral_mismatch_counter = 0
    self.allow_always = False
    self.no_main_cruise = False
    self.selfdrive = selfdrive
    self.selfdrive.enabled_prev = False
    self.state_machine = StateMachine(self)
    self.events = self.selfdrive.events
    self.events_sp = self.selfdrive.events_sp
    self.disengage_on_accelerator = Params().get_bool("DisengageOnAccelerator")
    if self.CP.brand == "hyundai":
      if self.CP.flags & (HyundaiFlags.HAS_LDA_BUTTON | HyundaiFlags.CANFD):
        self.allow_always = True
    if self.CP.brand == "tesla":
      self.allow_always = True

    if self.CP.brand in MADS_NO_ACC_MAIN_BUTTON:
      self.no_main_cruise = True

    # read params on init
    self.enabled_toggle = self.params.get_bool("Mads")
    self.main_enabled_toggle = self.params.get_bool("MadsMainCruiseAllowed")
    self.steering_mode_on_brake = read_steering_mode_param(self.CP, self.CP_SP, self.params)
    self.unified_engagement_mode = self.params.get_bool("MadsUnifiedEngagementMode")

  def read_params(self):
    self.main_enabled_toggle = self.params.get_bool("MadsMainCruiseAllowed")
    self.unified_engagement_mode = self.params.get_bool("MadsUnifiedEngagementMode")

  def pedal_pressed_non_gas_pressed(self, CS: structs.CarState) -> bool:
    # ignore `pedalPressed` events caused by gas presses
    if self.events.has(EventName.pedalPressed) and not (CS.gasPressed and not self.selfdrive.CS_prev.gasPressed and self.disengage_on_accelerator):
      return True

    return False

  def should_silent_lkas_enable(self, CS: structs.CarState) -> bool:
    if self.steering_mode_on_brake == MadsSteeringModeOnBrake.PAUSE and (CS.brakePressed or CS.regenBraking or self.pedal_pressed_non_gas_pressed(CS)):
      return False

    if self.events_sp.contains_in_list(GEARS_ALLOW_PAUSED_SILENT):
      return False

    return True

  def block_unified_engagement_mode(self) -> bool:
    # UEM disabled
    if not self.unified_engagement_mode:
      return True

    if self.enabled:
      return True

    if self.selfdrive.enabled and self.selfdrive.enabled_prev:
      return True

    return False

  def get_wrong_car_mode(self, alert_only: bool) -> None:
    if alert_only:
      if self.events.has(EventName.wrongCarMode):
        self.replace_event(EventName.wrongCarMode, EventNameSP.wrongCarModeAlertOnly)
    else:
      self.events.remove(EventName.wrongCarMode)

  def transition_paused_state(self):
    if self.state_machine.state != State.paused:
      self.events_sp.add(EventNameSP.silentLkasDisable)

  def replace_event(self, old_event: int, new_event: int):
    self.events.remove(old_event)
    self.events_sp.add(new_event)

  def data_sample(self):
    # When the safety and selfdrived do not agree on controls_allowed_lateral
    # we want to disengage sunnypilot. However the status from the panda goes through
    # another socket other than the CAN messages and one can arrive earlier than the other.
    # Therefore we allow a mismatch for two samples, then we trigger the disengagement.
    if not self.active or self.selfdrive.enabled:
      self.lateral_mismatch_counter = 0
    elif any(not ps.controlsAllowedLateral for ps in self.selfdrive.sm['pandaStates']
             if ps.safetyModel not in IGNORED_SAFETY_MODES):
      self.lateral_mismatch_counter += 1

  def wrx_message_fresh(self, service: str) -> bool:
    # SubMaster's alive check allows ten missed reports. Bound the age of
    # cached permission and output by the WRX input timeout as well.
    sm = self.selfdrive.sm
    return sm.all_checks([service]) and 0 <= time.monotonic() - sm.recv_time[service] <= WRX_INPUT_TIMEOUT_NS * 1e-9

  def wrx_steering_entry_conflict(self, CS: structs.CarState) -> bool:
    if self.wrx_angle_limits is None:
      return False
    # The candidate yields for the full duration of driver input, even
    # when carControl still reflects a previous active request.
    if self.wrx_candidate and (CS.steeringPressed or CS.steerFaultTemporary or CS.stockAeb or CS.espActive or CS.espDisabled):
      return True
    # controlsd can suspend output independently of MADS, e.g. on an EPS
    # warning. An idle request follows the wheel, so recheck on recovery.
    prev = self.selfdrive.CS_prev
    active = self.active if self.enabled_toggle else self.selfdrive.enabled
    if (active and not prev.steerFaultTemporary and not prev.steerFaultPermanent and
        self.wrx_message_fresh("carControl") and self.selfdrive.sm["carControl"].latActive):
      return False
    # Check driver input before starting or restoring angle assistance.
    # Contact alone is not a disengage request during continuous steering.
    if self.CP.carFingerprint == CAR.SUBARU_WRX_2024 and CS.steeringPressed:
      # Brake and gear pauses are still in effect until the resume tick.
      paused = self.state_machine.state == State.paused
      if not paused or (self.should_silent_lkas_enable(CS) and not self.state_machine.check_contains_in_list()):
        return True
    return self.wrx_angle_limits.entry_conflict(CS.vEgo, CS.steeringAngleDeg, prev.steeringAngleDeg)

  def wrx_panda_valid(self) -> bool:
    pandas = self.selfdrive.sm["pandaStates"]
    if not self.wrx_message_fresh("pandaStates") or not len(pandas) or not len(self.CP.safetyConfigs):
      return False
    # recv_time measures socket delivery. A queued report can have a
    # recent delivery time even though the underlying permission expired.
    now = self.selfdrive.wrx_panda_now_ns
    if now and not 0 <= now - self.selfdrive.sm.logMonoTime["pandaStates"] <= WRX_INPUT_TIMEOUT_NS:
      return False
    ps = pandas[0]
    config = self.CP.safetyConfigs[0]
    # An older daemon can report a valid board grant without having a
    # matching command session. Transport readiness alone is never a grant.
    if self.wrx_candidate and (ps.wrxCommandState != log.PandaState.WrxCommandState.ready or ps.heartbeatLost or
                               len(ps.faults) or ps.controlsAllowed != ps.controlsAllowedLongitudinal or
                               (ps.controlsAllowed and not ps.controlsAllowedLateral)):
      return False
    return (ps.safetyModel == config.safetyModel == SafetyModel.subaru and ps.safetyParam == config.safetyParam and
            ps.alternativeExperience == self.CP.alternativeExperience and not ps.safetyRxChecksInvalid)

  def wrx_sync_acc(self, CS: structs.CarState) -> None:
    # The base state machine consumes pcmEnable once. Preserve only that
    # real edge (or a transfer from an existing MADS session) until the
    # first matching health report. Never carry steering across the wait.
    sm = self.selfdrive.sm
    stamp = self.selfdrive.wrx_car_state_ns
    previous = self.wrx_last_report_ns
    report = sm.logMonoTime["pandaStates"] if self.wrx_panda_valid() else 0
    fresh = sm.updated["pandaStates"]
    self.wrx_last_report_ns = report if fresh or report == previous else 0
    self.wrx_confirmed_ns = 0
    pending, self.wrx_pending = self.wrx_pending, None
    rising = self.events.has(EventName.pcmEnable)
    base = CS.cruiseState.enabled and not CS.brakePressed
    remain = self.steering_mode_on_brake == MadsSteeringModeOnBrake.REMAIN_ACTIVE
    leaving = self.enabled and self.selfdrive.enabled and not base and (not CS.brakePressed or remain)
    resume = self.enabled and not self.active and not base and not CS.brakePressed and self.selfdrive.CS_prev.brakePressed
    # A brake can withdraw the base grant before EyeSight clears its ACC
    # bit. Recheck an already paused shift at that second edge as well.
    prev = self.selfdrive.CS_prev
    shift_drop = (remain and self.enabled and not self.active and prev.brakePressed and prev.cruiseState.enabled and
                  not CS.cruiseState.enabled and wrx_shift_continuation(CS))
    if not (pending or rising or leaving or resume or shift_drop):
      return

    start, target, shifting, required_since = pending or (stamp, rising, False, stamp)
    # A brake press may start the transfer before ACC drops. Discard
    # pre-transition reports without extending the original deadline.
    if pending and not target and ((prev.cruiseState.enabled and not CS.cruiseState.enabled) or (prev.brakePressed and not CS.brakePressed)):
      required_since = stamp
    # Only an existing session may wait for a lateral-only grant in
    # a shift. A SET cannot start here. Any interruption requires Drive.
    if not pending:
      shifting = (leaving and self.active and self.selfdrive.CS_prev.cruiseState.enabled and
                  self.wrx_message_fresh("carControl") and sm["carControl"].latActive)
      shifting = shifting or shift_drop or (resume and remain)
    shifting = shifting and not target and (not CS.brakePressed or remain) and wrx_shift_continuation(CS)
    # pcmDisable is continuous throughout standby. A brake may transfer
    # an existing Remain Active session, but can never start one.
    ignored = {EventName.pcmDisable} if not target else set()
    if shifting:
      ignored.update((EventName.carNotReady, EventName.wrongGear))
    if not target and CS.brakePressed and remain and self.enabled:
      ignored.add(EventName.pedalPressed)
    mapping = self.events.get_events_mapping()
    vetoes = (ET.USER_DISABLE, ET.NO_ENTRY, ET.SOFT_DISABLE, ET.IMMEDIATE_DISABLE)
    blocked = any(t in mapping.get(e, {}) for e in self.events.names if e not in ignored for t in vetoes)
    if (target != base or (pending and rising) or not CS.canValid or CS.canTimeout or CS.vehicleSensorsInvalid or
        CS.standstill or ((CS.carNotReady or CS.gearShifter != GearShifter.drive) and not shifting) or
        CS.blockPcmEnable or self.selfdrive.CS_prev.blockPcmEnable or
        not CS.cruiseState.available or CS.stockLkas or CS.invalidLkasSetting or self.wrx_steering_entry_conflict(CS) or
        blocked or any(self.events_sp.contains(t) for t in vetoes)):
      self.events.remove(EventName.pcmEnable)
      if self.enabled or CS.cruiseState.enabled:
        self.events_sp.add(EventNameSP.manualSteeringRequired)
      return

    in_time = (start > 0 and 0 <= stamp - start <= WRX_INPUT_TIMEOUT_NS and
               (not self.selfdrive.wrx_panda_now_ns or 0 <= self.selfdrive.wrx_panda_now_ns - start <= WRX_INPUT_TIMEOUT_NS))
    if in_time and fresh and required_since <= report <= start + WRX_INPUT_TIMEOUT_NS and report > previous:
      ps = sm["pandaStates"][0]
      if ps.controlsAllowed == target and ps.controlsAllowedLateral:
        self.wrx_confirmed_ns = required_since
        if target and pending:
          self.events.add(EventName.pcmEnable)
        return
    elif in_time and not fresh and 0 < report == previous < start and stamp - report <= WRX_INPUT_TIMEOUT_NS:
      # Only an unchanged, previously observed report may bridge the
      # socket gap. A new denial, invalid report or timeout consumes it.
      self.events.remove(EventName.pcmEnable)
      self.wrx_pending = start, target, shifting, required_since
      return

    if not self.events.has(EventName.controlsMismatch):
      self.events.add(EventName.controlsMismatch)

  def wrx_main_request(self, CS: structs.CarState, rising: bool) -> bool:
    # carState runs at 100 Hz, pandaStates at 10 Hz. An all-clear status
    # from before a valid main edge is neither a grant nor a new denial.
    # Stay disabled until the first report for this request. An ACC
    # transfer is separate. Never defer a cancel or a denied start.
    pending = self.wrx_main_request_ns
    pulse = self.wrx_main_pulse_ns
    release_report = self.wrx_release_report_ns
    self.wrx_main_request_ns = 0
    self.wrx_main_pulse_ns = 0
    self.wrx_release_report_ns = 0
    if not (rising or pending or pulse) or self.enabled or self.selfdrive.enabled or CS.cruiseState.enabled:
      return False  # A separate ACC start follows the existing unified policy.
    # CarEvents emits pcmDisable on every ACC-off update. Preserve every
    # other user disable, including a cancel in the same update.
    mapping = self.events.get_events_mapping()
    disabled = any(ET.USER_DISABLE in mapping.get(e, {}) for e in self.events.names if e != EventName.pcmDisable)
    if (not self.main_enabled_toggle or not self.selfdrive.initialized or CS.steeringPressed or CS.stockLkas or
        CS.invalidLkasSetting or CS.steerFaultTemporary or CS.steerFaultPermanent or self.wrx_entry_blocked(CS) or
        disabled or self.events_sp.contains(ET.USER_DISABLE) or self.state_machine.check_contains(ET.NO_ENTRY) or
        self.state_machine.check_contains(ET.SOFT_DISABLE)):
      return False

    stamp = self.selfdrive.wrx_car_state_ns
    prev = self.selfdrive.CS_prev
    # On the 2024 manual, main rises during a paired cancel pulse. Observe
    # that edge without requesting controls. Only the decoder's matching
    # release followed by a new clean sample can start a Panda check.
    if self.CP.carFingerprint == CAR.SUBARU_WRX_2024 and (
        CS.vehicleSensorsInvalid or CS.carNotReady or CS.standstill or CS.accFaulted or CS.espDisabled or CS.espActive or CS.stockAeb):
      return False
    if not pending and self.CP.carFingerprint == CAR.SUBARU_WRX_2024:
      if self.CP.transmissionType != structs.CarParams.TransmissionType.manual or (not pulse and not CS.blockPcmEnable):
        return False
      if not stamp or (pulse and not 0 < stamp - pulse <= WRX_INPUT_TIMEOUT_NS):
        return False
      if not pulse or not any(b.type == ButtonType.mainCruise and not b.pressed for b in prev.buttonEvents):
        if not self.wrx_panda_valid():
          return False
        # The cancel bits can clear before all three switch frames arrive.
        # Never extend the wait on an unmarked, clear main-high sample.
        released = any(b.type == ButtonType.mainCruise and not b.pressed for b in CS.buttonEvents)
        self.wrx_main_pulse_ns = stamp if CS.blockPcmEnable or released else pulse
        if released and pulse and not CS.blockPcmEnable:
          # pandad can publish between receiving the last pulse frame and
          # card publishing its release. Remember only that report's ID.
          sm = self.selfdrive.sm
          report = sm.logMonoTime["pandaStates"]
          if sm.updated["pandaStates"] and pulse < report < stamp:
            self.wrx_release_report_ns = report
          elif self.wrx_candidate and sm.updated["pandaStates"] and report >= stamp:
            # A report can also arrive *after* publication in this same
            # tick. Consume a denial now. A grant is still contingent on
            # the next clean update and the original request deadline.
            ps = sm["pandaStates"][0]
            if ps.controlsAllowed or not ps.controlsAllowedLateral:
              self.wrx_main_pulse_ns = 0
              self.events_sp.add(EventNameSP.controlsMismatchLateral)
            else:
              self.wrx_release_report_ns = report
        return False
    if CS.blockPcmEnable or prev.blockPcmEnable:
      return False
    # The first unblocked update follows the paired release. A fresh
    # report can arrive in between, so date the request to the release,
    # not the later check. A pre-release grant is still ineligible.
    start = pending or pulse or stamp
    if not stamp or not 0 <= stamp - start <= WRX_INPUT_TIMEOUT_NS or not self.wrx_panda_valid():
      self.events_sp.add(EventNameSP.controlsMismatchLateral)
      return False

    sm = self.selfdrive.sm
    report = sm.logMonoTime["pandaStates"]
    if (sm.updated["pandaStates"] or (self.wrx_candidate and report == release_report)) and start <= report <= start + WRX_INPUT_TIMEOUT_NS:
      return True  # wrx_lateral_permission_lost checks this report below.
    ps = sm["pandaStates"][0]
    # A pre-release report cannot authorize steering. Stay off until a
    # new post-release report or timeout.
    waiting = report == release_report and not sm.updated["pandaStates"]
    if (0 < report < start and stamp - report <= WRX_INPUT_TIMEOUT_NS and not ps.controlsAllowed and
        not ps.controlsAllowedLongitudinal and (not ps.controlsAllowedLateral or waiting)):
      self.wrx_main_request_ns = start
      self.wrx_release_report_ns = release_report
    else:
      self.events_sp.add(EventNameSP.controlsMismatchLateral)
    return False

  def wrx_lateral_permission_lost(self, CS: structs.CarState, main_request: bool) -> bool:
    # Steering alone needs its own grant on main entry, on loss of ACC
    # and throughout standby. The brake preference does not grant it.
    prev = self.selfdrive.CS_prev
    if (self.wrx_candidate and (CS.steeringDisengage or (self.selfdrive.enabled_prev and CS.cruiseState.enabled and
        self.events.has(EventName.tooDistracted))) and self.wrx_panda_valid()):
      return False  # Deliberate disengagement. A retained base grant is not a standby mismatch.
    if (self.enabled and self.selfdrive.enabled and CS.cruiseState.enabled and not prev.cruiseState.enabled and
        not (CS.brakePressed or CS.blockPcmEnable or self.events.has(EventName.buttonCancel))):
      # Leaving standby changes the source of permission. A cached
      # lateral-only grant or a queued pre-ACC report cannot cover it.
      sm = self.selfdrive.sm
      stamp = self.wrx_confirmed_ns or self.selfdrive.wrx_car_state_ns
      return not (stamp and self.wrx_panda_valid() and sm.updated["pandaStates"] and sm["pandaStates"][0].controlsAllowed and
                  0 <= sm.logMonoTime["pandaStates"] - stamp <= WRX_INPUT_TIMEOUT_NS)
    if ((self.selfdrive.enabled and CS.cruiseState.enabled) or
        not (self.enabled or main_request) or not CS.cruiseState.available or
        CS.blockPcmEnable or prev.blockPcmEnable or self.events.has(EventName.buttonCancel)):
      return False
    if self.steering_mode_on_brake == MadsSteeringModeOnBrake.DISENGAGE and CS.brakePressed:
      return False  # wrx_engagement_blocked ends the session on this pedal press.
    if not self.wrx_panda_valid():
      return True

    pause_mode = self.steering_mode_on_brake == MadsSteeringModeOnBrake.PAUSE
    if pause_mode and (CS.brakePressed or CS.regenBraking):
      return False  # Pause deliberately withdraws steering while braking.

    # The C4 health packet reports base OR independent permission in
    # controlsAllowedLateral. A base grant cannot prove stand-alone steering.
    sm = self.selfdrive.sm
    ps = sm["pandaStates"][0]
    if ps.controlsAllowed or ps.controlsAllowedLongitudinal or not ps.controlsAllowedLateral:
      return True
    # Main entry uses its original request time above. A transfer or
    # resume must not inherit a queued report from the previous state.
    # A held brake may precede ACC falling. The confirmed lateral-only
    # report above keeps this shift paused, never active. Require a new
    # report again on the actual drop and on brake release.
    if (self.wrx_candidate and self.enabled and not self.active and self.steering_mode_on_brake == MadsSteeringModeOnBrake.REMAIN_ACTIVE and
        prev.brakePressed and CS.brakePressed and prev.cruiseState.enabled and CS.cruiseState.enabled and wrx_shift_continuation(CS)):
      return False
    if prev.cruiseState.enabled or (pause_mode and (prev.brakePressed or prev.regenBraking)):
      stamp = self.wrx_confirmed_ns or self.selfdrive.wrx_car_state_ns
      return not (stamp and sm.updated["pandaStates"] and 0 <= sm.logMonoTime["pandaStates"] - stamp <= WRX_INPUT_TIMEOUT_NS)
    return False

  def wrx_base_permission_lost(self) -> bool:
    # An old denial may predate SET, but it cannot stand in for a grant.
    # In particular, unified engagement must not indicate active steering
    # for the interval before the first affirmative base report.
    sm = self.selfdrive.sm
    if not self.wrx_panda_valid():
      return True
    if self.CP.carFingerprint != CAR.SUBARU_WRX_2024:
      return sm.updated["pandaStates"] and not sm["pandaStates"][0].controlsAllowed
    if self.events.has(EventName.pcmEnable):
      stamp = self.wrx_confirmed_ns or self.selfdrive.wrx_car_state_ns
      if not stamp or not sm.updated["pandaStates"] or not 0 <= sm.logMonoTime["pandaStates"] - stamp <= WRX_INPUT_TIMEOUT_NS:
        return True
    return not sm["pandaStates"][0].controlsAllowed

  def wrx_engagement_blocked(self, CS: structs.CarState) -> bool:
    return CS.blockPcmEnable or self.selfdrive.CS_prev.blockPcmEnable or self.wrx_entry_blocked(CS)

  def wrx_entry_blocked(self, CS: structs.CarState) -> bool:
    prev = self.selfdrive.CS_prev
    if self.wrx_candidate and self.events_sp.has(EventNameSP.manualSteeringRequired):
      return True
    # Reverse and immediate faults must end a gear or brake pause, even
    # when both events arrive together. Clearing them is not a new request.
    if CS.steeringDisengage or CS.gearShifter == GearShifter.reverse or self.state_machine.check_contains(ET.IMMEDIATE_DISABLE):
      return True
    if not CS.cruiseState.available or self.events.has(EventName.buttonCancel):
      return True
    # A pause still counts as enabled. Consume a conflicting restart so
    # a subsequent change in speed or angle cannot resume it silently.
    if self.wrx_steering_entry_conflict(CS):
      return True
    # Main already high at startup is not a switch edge. A new request
    # outside a forward gear must not become a deferred start on shifting.
    if not self.enabled:
      if not prev.canValid or prev.canTimeout or prev.vehicleSensorsInvalid:
        return True
      if not CS.canValid or CS.canTimeout or CS.gearShifter != GearShifter.drive:
        return True
      # Unified engagement follows an accepted ACC start. Removing the
      # pedal event below must not undo a base no-entry decision.
      if self.events.has(EventName.pcmEnable) and not self.selfdrive.enabled:
        return True
      # Remain Active can retain an existing session on the pedal. A
      # first main transition during a brake hold must not initiate one.
      if CS.brakePressed:
        return True
    # Disengagement wins over a simultaneous gear pause or gas input.
    return self.steering_mode_on_brake == MadsSteeringModeOnBrake.DISENGAGE and CS.brakePressed

  def update_base_events(self, CS: structs.CarState):
    # CarEvents reports the rising edge. Keep an explicit takeover in
    # effect across a later ACC start while the signal is still asserted.
    if (self.CP.carFingerprint in WRX_CARS and (CS.steeringDisengage or (self.wrx_candidate and CS.steeringPressed)) and
        not self.events.has(EventName.steerDisengage)):
      self.events.add(EventName.steerDisengage)

    if self.wrx_candidate:
      self.wrx_sync_acc(CS)
      # The WRX interface bounds a previously confirmed forward shift,
      # including double-clutch neutral. A timeout sets blockPcmEnable.
      # A clutch-up neutral gap preserves the session but pauses output.
      if ((self.selfdrive.enabled or self.enabled) and CS.canValid and not CS.canTimeout and not CS.vehicleSensorsInvalid and
          not CS.blockPcmEnable and CS.gearShifter in (GearShifter.neutral, GearShifter.unknown)):
        self.events.remove(EventName.wrongGear)

    # The base machine hasn't consumed pcmEnable yet. Check for a fresh
    # denial on that same tick as well as throughout the ACC session.
    # ACC loss, braking and a matched takeover follow their own disable
    # paths. A malformed health packet still reports a mismatch.
    if (self.CP.carFingerprint in WRX_CARS and (self.selfdrive.enabled or self.events.has(EventName.pcmEnable)) and
        not self.events.has(EventName.controlsMismatch) and
        CS.cruiseState.enabled and not CS.brakePressed and not CS.blockPcmEnable and self.wrx_base_permission_lost() and
        not (self.wrx_candidate and CS.steeringDisengage and self.wrx_panda_valid())):
      self.events.add(EventName.controlsMismatch)

    # The base state machine runs before MADS. Reject a conflicting
    # steering start here too, without requesting an EyeSight cancellation.
    if ((not self.enabled_toggle or self.unified_engagement_mode) and self.events.has(EventName.pcmEnable) and
        self.wrx_steering_entry_conflict(CS)):
      self.events.remove(EventName.pcmEnable)
      self.events_sp.add(EventNameSP.manualSteeringRequired)

    # With MADS off, controlsd takes lateral activity from the base state.
    # End that session on a WRX veto even if ACC stays on. Clearing the
    # veto cannot restart it without another accepted ACC rising edge.
    if self.CP.carFingerprint in WRX_CARS and not self.enabled_toggle and self.selfdrive.enabled:
      if CS.cruiseState.enabled and (CS.blockPcmEnable or self.wrx_steering_entry_conflict(CS)):
        self.events.add(EventName.pcmDisable)
        self.events_sp.add(EventNameSP.manualSteeringRequired)
      elif CS.stockLkas or CS.invalidLkasSetting:
        self.events_sp.add(EventNameSP.manualSteeringRequired)

    # tooDistracted normally prevents entry only. A monitoring veto
    # (including one reported by card) must also end ongoing or paused
    # steering and its heartbeat, even with factory ACC still running.
    if self.wrx_candidate and (self.selfdrive.enabled or self.enabled) and (CS.blockPcmEnable or self.events.has(EventName.tooDistracted)):
      if self.selfdrive.enabled and not self.events.has(EventName.pcmDisable):
        self.events.add(EventName.pcmDisable)
      if not self.events_sp.has(EventNameSP.manualSteeringRequired):
        self.events_sp.add(EventNameSP.manualSteeringRequired)

  def update_events(self, CS: structs.CarState):
    main_request = self.main_enabled_toggle and CS.cruiseState.available and not self.selfdrive.CS_prev.cruiseState.available
    if self.wrx_angle_limits is not None:
      main_request = self.wrx_main_request(CS, main_request)
    if self.lateral_mismatch_counter >= 200:
      self.wrx_pending = None
    if self.wrx_pending:
      # No enable event, no latActive and no engagement chime before
      # confirmation. Recheck every veto, including DM, on each tick.
      if self.enabled:
        self.transition_paused_state()
        self.events.remove(EventName.pcmDisable)
        self.events.remove(EventName.pedalPressed)
      return
    # Evaluate before any WRX pause or early return can mask the fault.
    if self.lateral_mismatch_counter >= 200 or (self.wrx_angle_limits is not None and self.wrx_lateral_permission_lost(CS, main_request)):
      self.events_sp.add(EventNameSP.controlsMismatchLateral)

    if self.CP.carFingerprint in WRX_CARS and self.wrx_engagement_blocked(CS):
      self.events.remove(EventName.pcmEnable)
      self.events.remove(EventName.buttonEnable)
      if self.enabled:
        # MADS processes USER_DISABLE first. Keep the fault alert visible
        # when cruise was already off and the base machine didn't raise it.
        if self.state_machine.check_contains(ET.IMMEDIATE_DISABLE) and ET.IMMEDIATE_DISABLE not in self.selfdrive.state_machine.current_alert_types:
          self.state_machine.add_current_alert_types(ET.IMMEDIATE_DISABLE)
        # A camera request or selection does not confirm EyeSight has
        # taken over. Show the steering warning even when ACC is off.
        takeover = self.selfdrive.enabled or CS.stockLkas or CS.invalidLkasSetting or (self.wrx_candidate and CS.cruiseState.enabled)
        if not (self.wrx_candidate and self.events_sp.has(EventNameSP.manualSteeringRequired)):
          self.events_sp.add(EventNameSP.manualSteeringRequired if takeover else EventNameSP.lkasDisable)
      return

    if self.wrx_candidate and self.enabled and (CS.carNotReady or CS.gearShifter in (GearShifter.neutral, GearShifter.unknown)):
      # Only uninterrupted steering can continue. A neutral gap, pause
      # or change of grant requires confirmed Drive before resuming.
      if not (self.active and not self.wrx_confirmed_ns and wrx_shift_continuation(CS) and
              self.wrx_message_fresh("carControl") and self.selfdrive.sm["carControl"].latActive):
        self.replace_event(EventName.wrongGear, EventNameSP.silentWrongGear)
        self.transition_paused_state()

    if (self.wrx_candidate and self.enabled and CS.brakePressed and self.steering_mode_on_brake == MadsSteeringModeOnBrake.REMAIN_ACTIVE and
        (CS.cruiseState.enabled or not self.active)):
      # Remain Active retains continuous steering only. A transfer that
      # interrupted output cannot restart steering with the brake held.
      self.transition_paused_state()
      self.events.remove(EventName.pcmDisable)
      self.events.remove(EventName.pedalPressed)
      return

    if not self.selfdrive.enabled and self.enabled:
      if CS.standstill:
        if self.events.has(EventName.doorOpen):
          self.replace_event(EventName.doorOpen, EventNameSP.silentDoorOpen)
          self.transition_paused_state()
        if self.events.has(EventName.seatbeltNotLatched):
          self.replace_event(EventName.seatbeltNotLatched, EventNameSP.silentSeatbeltNotLatched)
          self.transition_paused_state()
      if self.events.has(EventName.wrongGear) and (CS.vEgo < 2.5 or CS.gearShifter == GearShifter.reverse):
        self.replace_event(EventName.wrongGear, EventNameSP.silentWrongGear)
        self.transition_paused_state()
      if self.events.has(EventName.reverseGear):
        self.replace_event(EventName.reverseGear, EventNameSP.silentReverseGear)
        self.transition_paused_state()
      if self.events.has(EventName.brakeHold):
        self.replace_event(EventName.brakeHold, EventNameSP.silentBrakeHold)
        self.transition_paused_state()
      if self.events.has(EventName.parkBrake):
        self.replace_event(EventName.parkBrake, EventNameSP.silentParkBrake)
        self.transition_paused_state()

      if self.steering_mode_on_brake == MadsSteeringModeOnBrake.PAUSE:
        if CS.brakePressed or CS.regenBraking or self.pedal_pressed_non_gas_pressed(CS):
          self.transition_paused_state()

      self.events.remove(EventName.preEnableStandstill)
      self.events.remove(EventName.belowEngageSpeed)
      self.events.remove(EventName.speedTooLow)
      self.events.remove(EventName.cruiseDisabled)
      self.events.remove(EventName.manualRestart)
      self.events.remove(EventName.espActive)

    selfdrive_enable_events = self.events.has(EventName.pcmEnable) or self.events.has(EventName.buttonEnable)
    set_speed_btns_enable = any(be.type in SET_SPEED_BUTTONS for be in CS.buttonEvents)

    # wrongCarMode alert only or actively block control
    self.get_wrong_car_mode(selfdrive_enable_events or set_speed_btns_enable)

    if selfdrive_enable_events:
      if self.pedal_pressed_non_gas_pressed(CS):
        self.events_sp.add(EventNameSP.pedalPressedAlertOnly)

      if self.block_unified_engagement_mode():
        self.events.remove(EventName.pcmEnable)
        self.events.remove(EventName.buttonEnable)
    elif main_request:
      self.events_sp.add(EventNameSP.lkasEnable)

    for be in CS.buttonEvents:
      if be.type == ButtonType.cancel:
        if not self.selfdrive.enabled and self.selfdrive.enabled_prev:
          self.events_sp.add(EventNameSP.manualLongitudinalRequired)
      if be.type == ButtonType.lkas and be.pressed and (CS.cruiseState.available or self.allow_always):
        if self.enabled:
          if self.selfdrive.enabled:
            self.events_sp.add(EventNameSP.manualSteeringRequired)
          else:
            self.events_sp.add(EventNameSP.lkasDisable)
        else:
          self.events_sp.add(EventNameSP.lkasEnable)

    if not CS.cruiseState.available and not self.no_main_cruise:
      self.events.remove(EventName.buttonEnable)
      if self.selfdrive.CS_prev.cruiseState.available:
        self.events_sp.add(EventNameSP.lkasDisable)

    if self.steering_mode_on_brake == MadsSteeringModeOnBrake.DISENGAGE:
      if self.pedal_pressed_non_gas_pressed(CS):
        if self.enabled:
          self.events_sp.add(EventNameSP.lkasDisable)
        else:
          # block lkasEnable if being sent, then send pedalPressedAlertOnly event
          if self.events_sp.contains(EventNameSP.lkasEnable):
            self.events_sp.remove(EventNameSP.lkasEnable)
            self.events_sp.add(EventNameSP.pedalPressedAlertOnly)

    if self.should_silent_lkas_enable(CS):
      if self.state_machine.state == State.paused:
        self.events_sp.add(EventNameSP.silentLkasEnable)

    self.events.remove(EventName.pcmDisable)
    self.events.remove(EventName.buttonCancel)
    self.events.remove(EventName.pedalPressed)
    self.events.remove(EventName.wrongCruiseMode)

  def update(self, CS: structs.CarState):
    # A refused PCM start leaves the base machine disabled, so it cannot
    # supply the alert type for the steering warning on its own.
    if self.wrx_angle_limits is not None and self.events_sp.has(EventNameSP.manualSteeringRequired):
      if ET.USER_DISABLE not in self.selfdrive.state_machine.current_alert_types:
        self.selfdrive.state_machine.current_alert_types.append(ET.USER_DISABLE)

    if not self.enabled_toggle:
      self.wrx_main_request_ns = 0
      self.wrx_main_pulse_ns = 0
      self.wrx_release_report_ns = 0
      # Suppress only the synthetic disable after the base machine consumed it.
      if self.CP.carFingerprint in WRX_CARS and CS.cruiseState.enabled and self.events_sp.has(EventNameSP.manualSteeringRequired):
        self.events.remove(EventName.pcmDisable)
      return

    self.data_sample()

    self.update_events(CS)

    if not self.CP.passive and self.selfdrive.initialized:
      self.enabled, self.active = self.state_machine.update()

    # Copy of previous SelfdriveD states for MADS events handling
    self.selfdrive.enabled_prev = self.selfdrive.enabled
