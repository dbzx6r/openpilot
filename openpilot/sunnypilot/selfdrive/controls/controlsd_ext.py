"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import time

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log, custom

from opendbc.car import structs
from opendbc.car.subaru.values import CAR as SUBARU, is_wrx_angle_candidate
from opendbc.car.subaru.wrx_controller import wrx_shift_continuation
from opendbc.safety import ALTERNATIVE_EXPERIENCE as AE
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD
from openpilot.sunnypilot.livedelay.helpers import get_lat_delay
from openpilot.sunnypilot.modeld_v2.modeld_base import ModelStateBase
from openpilot.sunnypilot.selfdrive.controls.lib.blinker_pause_lateral import BlinkerPauseLateral
from openpilot.sunnypilot.selfdrive.controls.lib.latcontrol_torque_v0 import LatControlTorque as LatControlTorqueV0


class ControlsExt(ModelStateBase):
  def __init__(self, CP: structs.CarParams, params: Params):
    ModelStateBase.__init__(self)
    self.CP = CP
    self.params = params
    self._param_update_time: float = 0.0
    self.blinker_pause_lateral = BlinkerPauseLateral()
    self.lat_active = False
    self.wrx_prev_acc: bool | None = None
    self.wrx_control_state_ns = 0
    self._lead_frame = -1
    self._leads: tuple[dict, dict] = ({}, {})

    cloudlog.info("controlsd_ext is waiting for CarParamsSP")
    self.CP_SP = messaging.log_from_bytes(params.get("CarParamsSP", block=True), custom.CarParamsSP)
    cloudlog.info("controlsd_ext got CarParamsSP")

    self.sm_services_ext = ['radarState', 'selfdriveStateSP']
    self.pm_services_ext = ['carControlSP']

  def initialize_lateral_control(self, lac, CI, dt):
    if self.CP.lateralTuning.which() == 'torque' and self.params.get("TorqueControlTune") == 0.0:
      return LatControlTorqueV0(self.CP, self.CP_SP, CI, dt)
    return lac

  def get_params_sp(self, sm: messaging.SubMaster) -> None:
    if time.monotonic() - self._param_update_time > PARAMS_UPDATE_PERIOD:
      self.blinker_pause_lateral.get_params()

      if self.CP.lateralTuning.which() == 'torque':
        self.lat_delay = get_lat_delay(self.params, sm["lateralDelay"].lateralDelay)

      self._param_update_time = time.monotonic()

  def get_lat_active(self, sm: messaging.SubMaster) -> bool:
    self.wrx_control_state_ns = 0
    self.lat_active = self._get_lat_active(sm)
    return self.lat_active

  def _get_lat_active(self, sm: messaging.SubMaster) -> bool:
    CS = sm['carState']
    if self.blinker_pause_lateral.update(CS):
      return False

    # A WRX cancel can precede the ACC drop by 50 ms. EyeSight may still
    # request steering after its display turns off. Respect the latest
    # carState veto while both engagement messages can still say active.
    if self.CP.carFingerprint == SUBARU.SUBARU_WRX_2024:
      # Do not wait for selfdrived to process a takeover or invalid input.
      # A clutch-in gear change can report neutral or unknown in motion.
      if (not CS.canValid or CS.canTimeout or CS.vehicleSensorsInvalid or
          CS.steeringDisengage or CS.gearShifter == structs.CarState.GearShifter.reverse):
        return False
      if CS.blockPcmEnable or CS.invalidLkasSetting or CS.stockLkas or not CS.cruiseState.available:
        return False
      if is_wrx_angle_candidate(self.CP):
        if (CS.steeringPressed or CS.steerFaultTemporary or CS.steerFaultPermanent or CS.standstill or
            abs(CS.vEgo) <= max(self.CP.minSteerSpeed, 0.3) or CS.accFaulted or CS.stockAeb or CS.espActive or CS.espDisabled):
          return False
        # A pause or change of grant interrupts the shift even if an old
        # active MADS indication arrives alongside the new base state.
        previous_acc, self.wrx_prev_acc = self.wrx_prev_acc, CS.cruiseState.enabled
        if CS.carNotReady or CS.gearShifter != structs.CarState.GearShifter.drive:
          if not (self.lat_active and previous_acc == CS.cruiseState.enabled and wrx_shift_continuation(CS)):
            return False
        # Publication order alone allows a delayed result computed from
        # CS_prev to appear newer than carState. Require both consumers
        # of the permission snapshot to refer to the same input.
        if not sm.all_checks(['selfdriveState', 'selfdriveStateSP', 'carState']):
          return False
        source = sm.logMonoTime['carState']
        if not (0 < source == sm['selfdriveState'].wrxCarStateMonoTime == sm['selfdriveStateSP'].wrxCarStateMonoTime and
                source <= sm.logMonoTime['selfdriveStateSP'] <= sm.logMonoTime['selfdriveState']):
          return False
        self.wrx_control_state_ns = source
        if bool(sm['selfdriveState'].enabled) != (CS.cruiseState.enabled and not CS.brakePressed):
          return False
        if CS.brakePressed:
          modes = AE.ENABLE_MADS | AE.MADS_PAUSE_LATERAL_ON_BRAKE | AE.MADS_DISENGAGE_LATERAL_ON_BRAKE
          if not sm['selfdriveStateSP'].mads.available or (self.CP.alternativeExperience & modes) != AE.ENABLE_MADS:
            return False
      elif CS.brakePressed:
        return False

    ss_sp = sm['selfdriveStateSP']
    if ss_sp.mads.available:
      return bool(ss_sp.mads.active)

    # MADS not available, use stock state to engage
    return bool(sm['selfdriveState'].active)

  @staticmethod
  def get_lead_data(src: log.RadarState.LeadData) -> dict:
    return {
      'dRel': src.dRel,
      'yRel': src.yRel,
      'vRel': src.vRel,
      'aRel': src.deprecated.aRel,
      'vLead': src.vLead,
      'dPath': src.deprecated.dPath,
      'vLat': src.deprecated.vLat,
      'vLeadK': src.vLeadK,
      'aLeadK': src.aLeadK,
      'fcw': src.deprecated.fcw,
      'status': src.present,
      'aLeadTau': src.aLeadTau,
      'modelProb': src.modelProb,
      'radar': src.radar,
      'radarTrackId': src.radarTrackId,
    }

  def state_control_ext(self, sm: messaging.SubMaster) -> custom.CarControlSP:
    if sm.recv_frame['radarState'] != self._lead_frame:
      self._lead_frame = sm.recv_frame['radarState']
      self._leads = (self.get_lead_data(sm['radarState'].leadOne), self.get_lead_data(sm['radarState'].leadTwo))

    # MADS state
    mads_src = sm['selfdriveStateSP'].mads
    mads = {
      'state': mads_src.state,
      'enabled': mads_src.enabled,
      'active': mads_src.active,
      'available': mads_src.available,
    }

    # ICBM state
    icbm_src = sm['selfdriveStateSP'].intelligentCruiseButtonManagement
    icbm = {
      'state': icbm_src.state,
      'sendButton': icbm_src.sendButton,
      'vTarget': icbm_src.vTarget,
    }

    return custom.CarControlSP.new_message(leadOne=self._leads[0], leadTwo=self._leads[1], mads=mads,
                                           intelligentCruiseButtonManagement=icbm)

  @staticmethod
  def publish_ext(CC_SP: custom.CarControlSP, sm: messaging.SubMaster, pm: messaging.PubMaster) -> None:
    cc_sp_send = messaging.new_message('carControlSP')
    cc_sp_send.valid = sm['carState'].canValid
    cc_sp_send.carControlSP = CC_SP

    pm.send('carControlSP', cc_sp_send)

  def run_ext(self, sm: messaging.SubMaster, pm: messaging.PubMaster) -> None:
    CC_SP = self.state_control_ext(sm)
    self.publish_ext(CC_SP, sm, pm)
