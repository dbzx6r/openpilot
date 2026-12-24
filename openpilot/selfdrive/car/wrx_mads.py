"""A running WRX lateral session alone never authorizes an angle."""
from pathlib import Path

from opendbc.car import structs
from opendbc.car.subaru.values import wrx_mads_shift
from opendbc.car.subaru.wrx_cruise import WRX_INPUT_TIMEOUT_NS
from opendbc.car.subaru.wrx_mads import (WRX_MADS_MODES, WrxC2Interface, WrxC3Interface, WrxContinuityInterface,
                                         WrxMadsInterface, WrxTouchInterface, wrx_mads_param)
from openpilot.cereal import custom, log
from openpilot.common.basedir import BASEDIR
from openpilot.common.hardware import HARDWARE

SafetyModel = structs.CarParams.SafetyModel
IGNORED_SAFETY_MODES = (SafetyModel.silent, SafetyModel.noOutput)
State = custom.ModularAssistiveDrivingSystem.ModularAssistiveDrivingSystemState
STATE_TIMEOUT_NS = 100_000_000


def _wrx_build_interface() -> type[WrxMadsInterface] | None:
  # Build selection only. pandad checks the installed firmware signature and
  # standby steering still requires the live matching Panda readback.
  if HARDWARE.get_device_type() != "mici":
    return None
  obj = Path(BASEDIR, "panda/board/obj")
  try:
    version = (obj / "version").read_bytes()
    if not version.endswith(b"-DEBUG-WRX-MADS") or version + b"\x00" not in (obj / "panda_h7.bin.signed").read_bytes():
      return None
  except OSError:
    return None
  if version.endswith(b"-C5-DEBUG-WRX-MADS"):
    return WrxTouchInterface
  if version.endswith(b"-C4-DEBUG-WRX-MADS"):
    return WrxContinuityInterface
  if version.endswith(b"-C3-DEBUG-WRX-MADS"):
    return WrxC3Interface
  if version.endswith(b"-C2-DEBUG-WRX-MADS"):
    return WrxC2Interface
  return WrxMadsInterface


def wrx_mads_build(*, continuity=False) -> bool:
  interface = _wrx_build_interface()
  return interface is not None and (not continuity or interface is not WrxMadsInterface)


def wrx_mads_profile(cp, mode):
  return (mode in (0, 1, 2) and cp.alternativeExperience == WRX_MADS_MODES[mode] and
          not cp.passive and not cp.dashcamOnly and len(cp.safetyConfigs) == 1 and
          cp.safetyConfigs[0].safetyModel == SafetyModel.subaru and cp.safetyConfigs[0].safetyParam == wrx_mads_param(cp))


def wrx_mads_configured(ci, params):
  return (getattr(ci, 'wrx_main_switch', None) is not None and params.get_bool("WrxMads") and
          wrx_mads_profile(ci.CP, params.get("MadsSteeringMode")))


def configure_wrx_mads(ci, params) -> type[WrxMadsInterface] | None:
  # Only card may select a profile, once per ignition after firmware identification.
  # Param 9 is shared with other cars. wrx_main_switch requires an exact 2024 or 2026 6MT.
  cp = ci.CP
  if (getattr(ci, 'wrx_main_switch', None) is None or ci.CC is None or cp.passive or cp.dashcamOnly or
      cp.alternativeExperience != 0 or len(cp.safetyConfigs) != 1 or cp.safetyConfigs[0].safetyModel != SafetyModel.subaru or
      cp.safetyConfigs[0].safetyParam != 9 or not params.get_bool("WrxMads")):
    return None
  interface = _wrx_build_interface()
  mode = params.get("MadsSteeringMode")
  if interface is None or mode not in (0, 1, 2):
    return None
  cp.safetyConfigs[0].safetyParam = wrx_mads_param(cp)
  cp.alternativeExperience = WRX_MADS_MODES[mode]
  return interface


def panda_state_valid(sm, CP) -> bool:
  states = sm['pandaStates']
  if not (sm.valid['pandaStates'] and sm.alive['pandaStates'] and states and CP.safetyConfigs):
    return False
  ps, cfg = states[0], CP.safetyConfigs[0]
  return (ps.safetyModel == cfg.safetyModel == SafetyModel.subaru and ps.safetyParam == cfg.safetyParam and
          ps.alternativeExperience == CP.alternativeExperience and not ps.safetyRxChecksInvalid and
          not ps.heartbeatLost and not ps.faults and
          all(p.safetyModel in IGNORED_SAFETY_MODES for i, p in enumerate(states) if i > 0))


def fresh(sm, service, now, timeout=STATE_TIMEOUT_NS):
  stamp = sm.logMonoTime[service]
  return sm.valid[service] and sm.alive[service] and 0 < stamp <= now and now - stamp < timeout


def mads_authorized(sm, CP, now):
  # controlsAllowedLateral includes ordinary ACC. Only the independent
  # readback may authorize a standby request, even during the mismatch grace.
  return (CP.alternativeExperience in WRX_MADS_MODES and not CP.passive and not CP.dashcamOnly and
          len(CP.safetyConfigs) == 1 and CP.safetyConfigs[0].safetyParam == wrx_mads_param(CP) and
          panda_state_valid(sm, CP) and fresh(sm, 'pandaStates', now, WRX_INPUT_TIMEOUT_NS) and
          sm['pandaStates'][0].controlsAllowedMads and sm['pandaStates'][0].controlsAllowedLateral)


def mads_active(sm, now, expected=State.enabled):
  mads = sm['selfdriveStateSP'].mads
  return (fresh(sm, 'selfdriveStateSP', now) and mads.available and mads.enabled and mads.active and
          mads.state == expected)


def _confirmed_drive(cs):
  # A stale shift flag must not qualify through the ordinary in-gear path.
  return cs.wrxStandbyDrive and not cs.wrxStandbyShift and not cs.wrxShiftRelease and not cs.wrxShiftPause


def standby_status(sm, CP, now):
  """Return a steering source timestamp or a planning-only driver override, never both."""
  cs, sd = sm['carState'], sm['selfdriveState']
  dm = sm['driverMonitoringState']
  if (sd.wrxMadsEngaged and not sd.enabled and not sd.active and not cs.cruiseState.enabled and cs.cruiseState.wrxMainQualified and
      not cs.blockPcmEnable and not cs.stockLkas and not cs.invalidLkasSetting and not cs.stockAeb and
      (_confirmed_drive(cs) or wrx_mads_shift(cs)) and cs.canValid and not cs.canTimeout and not cs.steeringDisengage and
      sm.updated['selfdriveState'] and sm.logMonoTime['selfdriveStateSP'] == sm.logMonoTime['selfdriveState'] and
      all(fresh(sm, service, now) for service in ('selfdriveState', 'carState', 'modelV2', 'driverMonitoringState')) and
      (not sm.valid['lateralManeuverPlan'] or fresh(sm, 'lateralManeuverPlan', now)) and
      not dm.lockout and not dm.alwaysOnLockout and not dm.noResponseForceDecel and
      dm.alertLevel != log.DriverMonitoringState.AlertLevel.three and
      mads_active(sm, now, State.overriding if cs.steeringPressed else State.enabled) and mads_authorized(sm, CP, now)):
    if cs.steeringPressed:
      return 0, True
    return sm.logMonoTime['selfdriveStateSP'], False
  return 0, False


def lane_change_inputs(sm, now, wrx_nudge=False):
  """DesireHelper inputs only. The model's curvature reset still uses actual latActive."""
  cc, cs = sm['carControl'], sm['carState']
  override = sm['controlsState'].wrxLaneChangeOverride
  if not (cc.wrxMadsMonoTime or override):
    return cc.latActive and not wrx_nudge, False
  if (cc.enabled or cs.cruiseState.enabled or not cs.cruiseState.wrxMainQualified or not _confirmed_drive(cs) or cs.blockPcmEnable or
      not cs.canValid or cs.canTimeout or cs.standstill or cs.invalidLkasSetting or cc.driverMonitoringEscalation or
      cs.steerFaultTemporary or cs.steerFaultPermanent or cs.steeringDisengage or cs.stockLkas or cs.stockAeb or
      not all(fresh(sm, k, now) for k in ('carControl', 'controlsState', 'carState'))):
    return False, False
  if cc.wrxMadsMonoTime:
    if not (cc.wrxMadsMonoTime <= sm.logMonoTime['carControl'] and now - cc.wrxMadsMonoTime < STATE_TIMEOUT_NS):
      return False, False
    return cc.latActive and not cs.steeringPressed, cc.latActive and cs.steeringPressed
  return False, override and not cc.latActive


def update_permission(ci, sm, now):
  # Recheck after processing this tick's CAN batch. Never renew a cached command.
  stamp = sm['carControl'].wrxMadsMonoTime
  ci.mads_active = (sm.updated['carControl'] and fresh(sm, 'carControl', now) and mads_active(sm, now) and
                    ci.CS.out.cruiseState.wrxMainQualified and
                    (not stamp or (stamp <= sm.logMonoTime['carControl'] and stamp <= sm.logMonoTime['selfdriveStateSP'])))
  ci.lateral_allowed = mads_authorized(sm, ci.CP, now)
