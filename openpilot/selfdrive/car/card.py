#!/usr/bin/env python3
import os
import time
import threading

import openpilot.cereal.messaging as messaging

from openpilot.cereal import log, custom
from opendbc.car.structs import car

from openpilot.common.hardware import COMMA_HARDWARE, HARDWARE
from openpilot.common.params import Params
from openpilot.common.realtime import config_realtime_process, Priority, Ratekeeper
from openpilot.common.swaglog import cloudlog, ForwardingHandler

from opendbc.car import DT_CTRL, structs
from opendbc.car.can_definitions import CanData, CanRecvCallable, CanSendCallable
from opendbc.car.carlog import carlog
from opendbc.car.fw_versions import ObdCallback
from opendbc.car.car_helpers import get_car, interfaces
from opendbc.car.interfaces import CarInterfaceBase, RadarInterfaceBase
from opendbc.car.subaru.subarucan import subaru_checksum
from opendbc.car.subaru.values import CAR as SUBARU, WRX_CARS, WRX_INPUT_TIMEOUT_NS, is_wrx_angle_candidate
from opendbc.car.subaru.wrx_controller import CAMERA_NS, CONTROL_NS, WrxController
from opendbc.safety import ALTERNATIVE_EXPERIENCE as AE
from openpilot.selfdrive.pandad import can_capnp_to_list, can_list_to_can_capnp
from openpilot.selfdrive.car.cruise import VCruiseHelper
from openpilot.sunnypilot.mads.wrx_test_drive import is_acc_session, is_wrx_diagnostic, wrx_session_enabled
from openpilot.selfdrive.car.wrx_confirmation import WrxConfirmation, reconcile_wrx_selection, reset_wrx_reference
from openpilot.selfdrive.car.helpers import convert_to_capnp

from openpilot.sunnypilot.mads.helpers import set_alternative_experience, set_car_specific_params
from openpilot.sunnypilot.selfdrive.car import interfaces as sunnypilot_interfaces

REPLAY = "REPLAY" in os.environ

EventName = log.OnroadEvent.EventName

# forward
carlog.addHandler(ForwardingHandler(cloudlog))


def obd_callback(params: Params) -> ObdCallback:
  def set_obd_multiplexing(obd_multiplexing: bool):
    if params.get_bool("ObdMultiplexingEnabled") != obd_multiplexing:
      cloudlog.warning(f"Setting OBD multiplexing to {obd_multiplexing}")
      params.remove("ObdMultiplexingChanged")
      params.put_bool("ObdMultiplexingEnabled", obd_multiplexing, block=True)
      params.get_bool("ObdMultiplexingChanged", block=True)
      cloudlog.warning("OBD multiplexing set successfully")
  return set_obd_multiplexing


def can_comm_callbacks(logcan: messaging.SubSocket, sendcan: messaging.PubSocket) -> tuple[CanRecvCallable, CanSendCallable]:
  def can_recv(wait_for_one: bool = False) -> list[list[CanData]]:
    """
    wait_for_one: wait the normal logcan socket timeout for a CAN packet, may return empty list if nothing comes

    Returns: CAN packets comprised of CanData objects for easy access
    """
    ret = []
    for can in messaging.drain_sock(logcan, wait_for_one=wait_for_one):
      ret.append([CanData(msg.address, msg.dat, msg.src) for msg in can.can])
    return ret

  def can_send(msgs: list[CanData]) -> None:
    sendcan.send(can_list_to_can_capnp(msgs, msgtype='sendcan'))

  return can_recv, can_send


def _wrx_integration_platform(params: Params, session: str | None) -> bool:
  # Replay can identify the car on a PC, but cannot open a command session.
  # The integration branch supports only the comma four in normal operation.
  if REPLAY:
    return not COMMA_HARDWARE
  if not COMMA_HARDWARE or any(key in os.environ for key in (
    "FAKESEND", "STARTED", "BOARDD_LOOPBACK", "PANDAD_MAXOUT", "BOARDD_SKIP_FW_CHECK",
  )):
    return False
  try:
    return HARDWARE.get_device_type() == "mici" and wrx_session_enabled(params, session)
  except OSError:
    return False


def _wrx_controller(ci: CarInterfaceBase) -> WrxController | None:
  # Both objects select their WRX paths when the interface is built. A
  # subsequent change to CarParams alone cannot enable the transport.
  controller = getattr(ci.CC, "wrx", None)
  if isinstance(controller, WrxController) and getattr(ci.CS, "wrx_candidate", False) is True:
    return controller
  return None


def _wrx_sendcan(sends: list[CanData], valid: bool, camera_ns: int, decision_ns: int, published_ns: int,
                 previous_counter: int | None, expected_counter: int | None) -> bytes:
  # The WRX controller has no ordinary CAN output. Idle events omit the
  # sidecar. An invalid, present but empty sidecar retires an ambiguous request.
  event = log.Event.new_message(valid=valid, logMonoTime=published_ns)
  event.init('sendcan', 0)
  if isinstance(sends, list) and not sends:
    return event.to_bytes()
  command = event.init('wrxCommand')
  event.valid = False
  if (isinstance(sends, list) and len(sends) == 1 and isinstance(sends[0], tuple) and len(sends[0]) == 3 and
      isinstance(camera_ns, int) and 0 < camera_ns <= decision_ns <= published_ns):
    addr, data, bus = sends[0]
    if (addr == 0x124 and bus == 0 and isinstance(data, bytes) and len(data) == 8 and
        data[0] == subaru_checksum(addr, None, bytearray(data))):
      counter = data[1] & 15
      proposal = (valid and previous_counter is None and expected_counter == counter and
                  CONTROL_NS <= decision_ns - camera_ns and published_ns - camera_ns < CAMERA_NS and
                  data[1] >> 4 == 1 and data[2:5] == bytes(3) and data[7] & 0xfe == 0x30)
      # A withdrawal can be caused by a failed sensor, control or DM check.
      # Preserve its original camera and counter even on an invalid event.
      withdrawal = previous_counter == counter and expected_counter is None and data[1] < 16 and data[2:] == bytes(6)
      if proposal or withdrawal:
        command.cameraMonoTime = camera_ns
        command.decisionMonoTime = decision_ns
        command.data = data
        event.valid = valid
  return event.to_bytes()


class Car:
  CI: CarInterfaceBase
  RI: RadarInterfaceBase
  CP: car.CarParams
  CP_SP: structs.CarParamsSP
  CP_SP_capnp: custom.CarParamsSP

  def __init__(self, CI=None, RI=None) -> None:
    self.can_sock = messaging.sub_sock('can', timeout=20)
    self.sm = messaging.SubMaster(['pandaStates', 'carControl', 'onroadEvents'] + ['carControlSP', 'longitudinalPlanSP'])
    self.pm = messaging.PubMaster(['sendcan', 'carState', 'carParams', 'carOutput', 'radarTracks'] + ['carParamsSP', 'carStateSP'])

    self.can_rcv_cum_timeout_counter = 0
    self.can_log_mono_time = 0

    self.CC_prev = car.CarControl.new_message()
    self.CS_prev = car.CarState.new_message()
    self.CS_SP_prev = custom.CarStateSP.new_message()
    self.initialized_prev = False

    self.last_actuators_output = structs.CarControl.Actuators()

    self.params = Params()

    self.can_callbacks = can_comm_callbacks(self.can_sock, self.pm.sock['sendcan'])

    is_release = False  # self.params.get_bool("IsReleaseBranch")
    is_release_sp = self.params.get_bool("IsReleaseSpBranch")

    wrx_session = None
    if CI is None:
      # wait for one pandaState and one CAN packet
      print("Waiting for CAN messages...")
      while True:
        can = messaging.recv_one_retry(self.can_sock)
        if len(can.can) > 0:
          break

      alpha_long_allowed = self.params.get_bool("AlphaLongitudinalEnabled")

      cached_params = None
      cached_params_raw = self.params.get("CarParamsCache")
      if cached_params_raw is not None:
        with car.CarParams.from_bytes(cached_params_raw) as _cached_params:
          cached_params = _cached_params

      fixed_fingerprint = (self.params.get("CarPlatformBundle") or {}).get("platform", None)
      init_params_list_sp = sunnypilot_interfaces.initialize_params(self.params)
      # Request identification only. opendbc checks the exact manual firmware
      # and pandad separately requires the matched Cuatro and both safety profiles.
      if COMMA_HARDWARE and not REPLAY:
        wrx_session = self.params.get("WrxTestSession")
      if not is_release_sp and not self.params.get_bool("IsReleaseBranch") and _wrx_integration_platform(self.params, wrx_session):
        init_params_list_sp.append({"WrxAngleIntegration": "1"})

      self.CI = get_car(*self.can_callbacks, obd_callback(self.params), alpha_long_allowed, is_release, cached_params,
                        fixed_fingerprint, init_params_list_sp, is_release_sp)
      sunnypilot_interfaces.setup_interfaces(self.CI, self.params)
      self.RI = interfaces[self.CI.CP.carFingerprint].RadarInterface(self.CI.CP, self.CI.CP_SP)
      self.CP = self.CI.CP
      self.CP_SP = self.CI.CP_SP

      # continue onto next fingerprinting step in pandad
      self.params.put_bool("FirmwareQueryDone", True, block=True)
    else:
      assert RI is not None
      self.CI, self.CP, self.CP_SP = CI, CI.CP, CI.CP_SP
      self.RI = RI

    self.CP.alternativeExperience = 0
    # A saved global Mads preference cannot upgrade an ACC-only WRX start.
    if not (is_wrx_angle_candidate(self.CP) and is_acc_session(wrx_session)):
      set_alternative_experience(self.CP, self.CP_SP, self.params)
    set_car_specific_params(self.CP, self.CP_SP, self.params)

    openpilot_enabled_toggle = self.params.get_bool("OpenpilotEnabledToggle")
    controller_available = self.CI.CC is not None and openpilot_enabled_toggle and not self.CP.dashcamOnly
    self.CP.passive = not controller_available or self.CP.dashcamOnly
    if is_wrx_angle_candidate(self.CP):
      session_changed = wrx_session is not None and (self.params.get("WrxTestSession") != wrx_session or
                                                     not wrx_session_enabled(self.params, wrx_session))
      if _wrx_controller(self.CI) is None or session_changed:
        self.CP.passive = True
    if self.CP.passive:
      safety_config = structs.CarParams.SafetyConfig()
      safety_config.safetyModel = structs.CarParams.SafetyModel.noOutput
      self.CP.safetyConfigs = [safety_config]

    if self.CP.secOcRequired:
      # Copy user key if available
      try:
        with open("/cache/params/SecOCKey") as f:
          user_key = f.readline().strip()
          if len(user_key) == 32:
            self.params.put("SecOCKey", user_key, block=True)
      except Exception:
        pass

      secoc_key = self.params.get("SecOCKey")
      if secoc_key is not None:
        saved_secoc_key = bytes.fromhex(secoc_key.strip())
        if len(saved_secoc_key) == 16:
          self.CP.secOcKeyAvailable = True
          self.CI.CS.secoc_key = saved_secoc_key
          if controller_available:
            self.CI.CC.secoc_key = saved_secoc_key
        else:
          cloudlog.warning("Saved SecOC key is invalid")

    # Write previous route's CarParams
    prev_cp = self.params.get("CarParamsPersistent")
    if prev_cp is not None:
      self.params.put("CarParamsPrevRoute", prev_cp, block=True)

    # Write CarParams for controls and radard
    cp_bytes = self.CP.to_bytes()
    self.params.put("CarParams", cp_bytes, block=True)
    self.params.put("CarParamsCache", cp_bytes)
    self.params.put("CarParamsPersistent", cp_bytes)

    # Write CarParamsSP for controls
    # convert to pycapnp representation for caching and logging
    self.CP_SP_capnp = convert_to_capnp(self.CP_SP)
    cp_sp_bytes = self.CP_SP_capnp.to_bytes()
    self.params.put("CarParamsSP", cp_sp_bytes, block=True)
    self.params.put("CarParamsSPCache", cp_sp_bytes)
    self.params.put("CarParamsSPPersistent", cp_sp_bytes)

    self.v_cruise_helper = VCruiseHelper(self.CP, self.CP_SP)

    self.is_metric = self.params.get_bool("IsMetric")
    self.initial_cruise_speed = self.params.get("InitialCruiseSpeedKph", return_default=True)

    # Only the exact 2024 angle profile checks DM again at application.
    # The passive observer has its own subscriptions and cannot actuate.
    self.wrx_monitor = messaging.SubMaster(['driverMonitoringState']) if is_wrx_angle_candidate(self.CP) else None
    self.wrx_confirmation = WrxConfirmation(self.can_sock) if self.wrx_monitor is not None and not REPLAY else None
    self.wrx_control_after_ns = 0
    self.wrx_monitor_blocked = False

    # A private, read-only observer. No subscriptions or imports on other cars.
    self.wrx_shadow = None
    if self.CP.carFingerprint == SUBARU.SUBARU_WRX_2024 and self.CP.passive and self.CP.dashcamOnly:
      try:
        from openpilot.sunnypilot.mads.wrx_shadow import WrxShadow
        self.wrx_shadow = WrxShadow(self.CP, messaging.SubMaster(WrxShadow.SERVICES))
      except Exception:
        cloudlog.exception("WRX shadow initialization failed")

    # card is driven by can recv, expected at 100Hz
    self.rk = Ratekeeper(100, print_delay_threshold=None)

  def state_update(self) -> tuple[car.CarState, custom.CarStateSP, structs.RadarDataT | None]:
    """carState update loop, driven by can"""

    gate = self.wrx_confirmation
    if gate is not None and gate.pending is not None:
      gate.committed = None
      stage, gate.pending = gate.pending, None
      # Split the usual 20 ms wait. No second apply(), busy loop or
      # automatic confirmation from pandad.
      deadline = time.monotonic_ns() + 20_000_000
      can_strs = []

      def read_can() -> list[bytes]:
        # Preserve the interrupting batch for the regular decoder.
        can_strs.extend(messaging.drain_sock_raw(self.can_sock))
        return can_strs

      result = None
      controller = _wrx_controller(self.CI)
      if (self.wrx_monitor is not None and not self.wrx_monitor_blocked and self.initialized_prev and
          is_wrx_angle_candidate(self.CP) and controller is not None):
        staged_dm = self.wrx_monitor['driverMonitoringState'] if self.wrx_monitor.updated['driverMonitoringState'] else None
        result = gate.check(stage, self.wrx_control_after_ns, self.wrx_monitor.logMonoTime['driverMonitoringState'],
                            self.CC_prev.enabled, read_can, staged_dm=staged_dm)
      if result is None:
        self._retire_wrx()
      else:
        self.pm.send('sendcan', result)
        if gate.provisional is not None:
          # CONFIRM is inert even if its reply disappears. Only card
          # can issue a final vote after another check of all vetoes.
          commit = gate.commit(read_can)
          if commit is None:
            self._retire_wrx()
          else:
            self.pm.send('sendcan', commit)
            gate.committed = commit
        if can_strs and controller is not None:
          reset_wrx_reference(controller)
      if not can_strs:
        gate.poller.poll(max(0, (deadline - time.monotonic_ns()) // 1_000_000))
        read_can()
    else:
      can_strs = messaging.drain_sock_raw(self.can_sock, wait_for_one=True)
    # A failed Panda receive can contain a prefix of decoded frames. Do
    # not use partial WRX updates or hide them behind a later good event.
    can_list = can_capnp_to_list(can_strs, skip_invalid=self.CP.carFingerprint in WRX_CARS)

    # Update carState from CAN
    CS, CS_SP = self.CI.update(can_list)
    if len(can_list) != len(can_strs):
      CS.canValid = False
    if gate is not None:
      controller = _wrx_controller(self.CI)
      camera = self.CI.CS.wrx_camera if controller is not None else None
      angle = reconcile_wrx_selection(controller, camera, can_strs, gate.committed) if controller is not None else 0.
      # Hold a selected angle only between adjacent 50 Hz camera slots.
      # Each camera consumes the outstanding commit, including fallback.
      if (controller is None or camera is not None or not controller.active or self.CI.CS.wrx_camera_ambiguous or
          not CS.canValid or CS.canTimeout or not can_list or not 0 < can_list[-1][0] - controller.last_camera < CAMERA_NS):
        gate.committed = None
        valid = controller is not None and CS.canValid and not CS.canTimeout and not self.CI.CS.wrx_camera_ambiguous
        self.last_actuators_output = structs.CarControl.Actuators(steeringAngleDeg=angle if valid else 0.)
    CS_SP = convert_to_capnp(CS_SP)

    # Update radar tracks from CAN
    RD: structs.RadarDataT | None = self.RI.update(can_list)

    self.sm.update(0)

    can_rcv_valid = len(can_list) > 0

    if self.wrx_shadow is not None and (switch := getattr(self.CI, "wrx_switch", None)) is not None:
      try:
        stamp = can_list[-1][0] if can_rcv_valid else 0
        CS_SP.wrxShadow = self.wrx_shadow.observe(CS, switch.outcome, stamp, self.sm, can_list=can_list)
      except Exception:
        # Losing diagnostics must not interrupt carState or raw CAN logging.
        self.wrx_shadow = None
        cloudlog.exception("WRX shadow disabled for this drive")

    # Check for CAN timeout
    if not can_rcv_valid:
      self.can_rcv_cum_timeout_counter += 1

    if can_rcv_valid and REPLAY:
      self.can_log_mono_time = can_list[-1 if is_wrx_angle_candidate(self.CP) else 0][0]

    self.v_cruise_helper.update_speed_limit_assist(self.is_metric, self.sm['longitudinalPlanSP'])
    self.v_cruise_helper.update_v_cruise(CS, self.sm['carControl'].enabled, self.is_metric)
    if self.sm['carControl'].enabled and not self.CC_prev.enabled:
      # Use CarState w/ buttons from the step selfdrived enables on
      self.v_cruise_helper.initialize_v_cruise(self.CS_prev, self.initial_cruise_speed)

    # TODO: mirror the carState.cruiseState struct?
    CS.vCruise = float(self.v_cruise_helper.v_cruise_kph)
    CS.vCruiseCluster = float(self.v_cruise_helper.v_cruise_cluster_kph)

    return CS, CS_SP, RD

  def state_publish(self, CS: car.CarState, CS_SP: custom.CarStateSP, RD: structs.RadarDataT | None, *, stage_wrx: bool = False):
    """carState and carParams publish loop"""

    # carParams - logged every 50 seconds (> 1 per segment)
    if self.sm.frame % int(50. / DT_CTRL) == 0:
      cp_send = messaging.new_message('carParams')
      cp_send.valid = True
      cp_send.carParams = self.CP
      self.pm.send('carParams', cp_send)

    # publish new carOutput
    co_send = messaging.new_message('carOutput')
    co_send.valid = self.sm.all_checks(['carControl'])
    co_send.carOutput.actuatorsOutput = self.last_actuators_output
    self.pm.send('carOutput', co_send)

    # kick off controlsd step while we actuate the latest carControl packet
    cs_send = messaging.new_message('carState')
    cs_send.valid = CS.canValid
    cs_send.carState = CS
    was_blocked = self.wrx_monitor is not None and self.wrx_monitor_blocked
    if self.wrx_confirmation is not None:
      self.wrx_confirmation.begin(cs_send.logMonoTime)
      if stage_wrx:
        # A fast controlsd can answer as soon as carState is sent. Freeze
        # the preceding decision first so that reply is strictly newer.
        # STAGE alone is inert. Both later votes still require fresh inputs.
        self.controls_update(CS, self.sm['carControl'], self.sm['carControlSP'])
    if was_blocked or (self.wrx_monitor is not None and self.wrx_monitor_blocked):
      # A veto seen between the selfdrived and card samples must end
      # the session too. Preserve the decoder's original cancel bits.
      cs_send.carState.blockPcmEnable = True
    cs_send.carState.canErrorCounter = self.can_rcv_cum_timeout_counter
    cs_send.carState.cumLagMs = -self.rk.remaining * 1000.
    self.pm.send('carState', cs_send)

    if RD is not None:
      tracks_msg = messaging.new_message('radarTracks')
      # only CAN errors are invalid like carState, selfdrived handles the radar's own errors
      tracks_msg.valid = not RD.errors.canError
      tracks_msg.radarTracks = RD
      self.pm.send('radarTracks', tracks_msg)

    # carParamsSP - logged every 50 seconds (> 1 per segment)
    if self.sm.frame % int(50. / DT_CTRL) == 0:
      cp_sp_send = messaging.new_message('carParamsSP')
      cp_sp_send.valid = True
      cp_sp_send.carParamsSP = self.CP_SP_capnp
      self.pm.send('carParamsSP', cp_sp_send)
      if self.sm.frame == 0 and COMMA_HARDWARE and not REPLAY and is_wrx_diagnostic(self.CP):
        # Finish fingerprinting with the stored noOutput profile so the
        # receive-only timing observer can run without a control loop.
        self.params.put_bool("ControlsReady", True, block=True)

    cs_sp_send = messaging.new_message('carStateSP')
    cs_sp_send.valid = CS.canValid
    cs_sp_send.carStateSP = CS_SP
    self.pm.send('carStateSP', cs_sp_send)

  def _retire_wrx(self):
    # If the initialized controller disappears we cannot reconstruct the
    # pending counter. Retire the session instead of silently skipping apply.
    stamp = self.can_log_mono_time
    if not REPLAY:
      stamp = time.clock_gettime_ns(time.CLOCK_BOOTTIME) if hasattr(time, 'CLOCK_BOOTTIME') else 0
    event = log.Event.new_message(valid=False, logMonoTime=stamp)
    event.init('sendcan', 0)
    event.init('wrxCommand')
    self.pm.send('sendcan', event.to_bytes())
    if self.wrx_confirmation is not None:
      self.wrx_confirmation.committed = None
      self.last_actuators_output = structs.CarControl.Actuators()

  def controls_update(self, CS: car.CarState, CC: car.CarControl, CC_SP: custom.CarControlSP):
    """control update loop, driven by carControl"""

    wrx = is_wrx_angle_candidate(self.CP)
    controller = _wrx_controller(self.CI) if wrx else None
    if self.CP.passive or wrx != (self.wrx_monitor is not None) or (wrx and controller is None):
      # The application profile cannot change after subscriptions are set.
      # Never fall back to the ordinary transmitter on a mismatched setup.
      if self.initialized_prev and (wrx or self.wrx_monitor is not None):
        self._retire_wrx()
      return

    if not self.initialized_prev:
      # Initialize CarInterface, once controls are ready
      # TODO: this can make us miss at least a few cycles when doing an ECU knockout
      self.CI.init(self.CP, self.CP_SP, *self.can_callbacks)
      # signal pandad to switch to car safety mode
      self.params.put_bool("ControlsReady", True)

    if self.wrx_monitor is not None or self.sm.all_alive(['carControl']):
      # send car controls over can
      if self.wrx_monitor is not None:
        self.wrx_monitor.update(0)
      now_nanos = self.can_log_mono_time if REPLAY else int(time.monotonic() * 1e9)
      if self.wrx_monitor is not None and controller is not None:
        # dmonitoringd and controlsd both publish on CLOCK_MONOTONIC.
        # DM is slower than card. Its latest fresh sample can span several
        # decisions, but each control decision needs a new publication.
        dm = self.wrx_monitor['driverMonitoringState']
        dm_ns = self.wrx_monitor.logMonoTime['driverMonitoringState']
        control_ns = self.sm.logMonoTime['carControl']
        monitoring_ok = (self.wrx_monitor.all_checks() and dm_ns > 0 and 0 <= now_nanos - dm_ns <= WRX_INPUT_TIMEOUT_NS and
                         not (dm.lockout or dm.alwaysOnLockout or dm.noResponseForceDecel))
        valid = (monitoring_ok and CS.canValid and not CS.canTimeout and self.sm.updated['carControl'] and
                 self.sm.all_checks(['carControl']) and control_ns > self.wrx_control_after_ns and
                 0 <= now_nanos - control_ns <= WRX_INPUT_TIMEOUT_NS)
        # Consume rejected commands too. A queued control published before
        # this decision cannot affirm a staged angle on the next tick.
        self.wrx_control_after_ns = max(self.wrx_control_after_ns, control_ns, now_nanos)
        if not monitoring_ok:
          self.wrx_monitor_blocked = True
        if self.wrx_monitor_blocked:
          # A blinker or shift pause can drop latActive without ending
          # the session. controlsd publishes carControlSP after carControl.
          # Require both fresh disabled states after monitoring recovers.
          sp_ns = self.sm.logMonoTime['carControlSP']
          if (valid and self.sm.updated['carControlSP'] and self.sm.all_checks(['carControlSP']) and
              dm_ns < control_ns <= sp_ns <= now_nanos and sp_ns - control_ns < int(DT_CTRL * 1e9) and
              CC_SP.mads.available == bool(self.CP.alternativeExperience & AE.ENABLE_MADS) and
              not (CC.enabled or CC.latActive or CC_SP.mads.enabled or CC_SP.mads.active) and CC_SP.mads.state == "disabled"):
            self.wrx_monitor_blocked = False
          valid = False
        # The camera is timestamped by pandad on CLOCK_BOOTTIME, which
        # includes suspend. Replay uses the recorded common time.
        if not REPLAY:
          now_nanos = time.clock_gettime_ns(time.CLOCK_BOOTTIME) if hasattr(time, 'CLOCK_BOOTTIME') else 0
        valid = valid and now_nanos > 0
        if not valid:
          # Drive the existing withdrawal path even on control socket loss.
          CC = car.CarControl.new_message()
        # apply consumes a pending confirmation or withdrawal. Capture its
        # originating batch before the controller can advance to another one.
        camera_ns = controller.last_camera
        previous_counter = controller.expected_camera
        # apply returns a proposal. Only a later matching Panda selection
        # can update carOutput, independently of the controller's filter.
        _, can_sends = self.CI.apply(CC, CC_SP, now_nanos)
        published_ns = now_nanos if REPLAY or not now_nanos else time.clock_gettime_ns(time.CLOCK_BOOTTIME)
        origin = camera_ns if camera_ns == controller.last_camera else 0
        payload = _wrx_sendcan(can_sends, valid, origin, now_nanos, published_ns, previous_counter, controller.expected_camera)
        if self.wrx_confirmation is not None:
          staged = valid and previous_counter is None and controller.expected_camera is not None and can_sends
          self.wrx_confirmation.pending = payload if staged else None
      else:
        self.last_actuators_output, can_sends = self.CI.apply(CC, CC_SP, now_nanos)
        payload = can_list_to_can_capnp(can_sends, msgtype='sendcan', valid=CS.canValid)
      self.pm.send('sendcan', payload)

      self.CC_prev = CC

  def step(self):
    CS, CS_SP, RD = self.state_update()

    initialized = (not any(e.name == EventName.selfdriveInitializing for e in self.sm['onroadEvents']) and
                   self.sm.seen['onroadEvents'])
    actuate = not self.CP.passive and initialized
    stage_wrx = actuate and self.initialized_prev and self.wrx_confirmation is not None
    self.state_publish(CS, CS_SP, RD, stage_wrx=stage_wrx)

    if actuate and not stage_wrx:
      self.controls_update(CS, self.sm['carControl'], self.sm['carControlSP'])
    elif not actuate and self.wrx_monitor is not None and self.initialized_prev:
      self._retire_wrx()

    self.initialized_prev = initialized
    self.CS_prev = CS
    self.CS_SP_prev = CS_SP

  def params_thread(self, evt):
    while not evt.is_set():
      self.is_metric = self.params.get_bool("IsMetric")
      self.initial_cruise_speed = self.params.get("InitialCruiseSpeedKph", return_default=True)

      # sunnypilot
      self.v_cruise_helper.read_custom_set_speed_params()

      time.sleep(0.1)

  def card_thread(self):
    e = threading.Event()
    t = threading.Thread(target=self.params_thread, args=(e, ))
    try:
      t.start()
      while True:
        self.step()
        self.rk.monitor_time()
    finally:
      e.set()
      t.join()


def main():
  config_realtime_process(4, Priority.CTRL_HIGH)
  car = Car()
  car.card_thread()


if __name__ == "__main__":
  main()
