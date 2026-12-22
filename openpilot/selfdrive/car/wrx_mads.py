"""A running WRX lateral session alone never authorizes an angle."""
from opendbc.car import structs
from opendbc.car.subaru.wrx_cruise import WRX_INPUT_TIMEOUT_NS
from opendbc.car.subaru.wrx_mads import WRX_MADS_MODES, wrx_mads_param
from openpilot.cereal import custom, log

SafetyModel = structs.CarParams.SafetyModel
IGNORED_SAFETY_MODES = (SafetyModel.silent, SafetyModel.noOutput)
State = custom.ModularAssistiveDrivingSystem.ModularAssistiveDrivingSystemState
STATE_TIMEOUT_NS = 100_000_000


def wrx_mads_configured(ci, params):
  # The car interface must identify the exact WRX and supply a compatible
  # safety profile. A stored toggle alone cannot select the policy.
  cp = ci.CP
  if (getattr(ci, 'wrx_main_switch', None) is None or cp.passive or cp.dashcamOnly or
      cp.alternativeExperience not in WRX_MADS_MODES or not params.get_bool("Mads")):
    return False
  mode = params.get("MadsSteeringMode", return_default=True)
  return (mode in (0, 1, 2) and cp.alternativeExperience == WRX_MADS_MODES[mode] and len(cp.safetyConfigs) == 1 and
          cp.safetyConfigs[0].safetyModel == SafetyModel.subaru and cp.safetyConfigs[0].safetyParam == wrx_mads_param(cp))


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


def mads_active(sm, now):
  mads = sm['selfdriveStateSP'].mads
  return (fresh(sm, 'selfdriveStateSP', now) and mads.available and mads.enabled and mads.active and
          mads.state == State.enabled)


def standby_source(sm, CP, now):
  cs, sd = sm['carState'], sm['selfdriveState']
  dm = sm['driverMonitoringState']
  if (sd.wrxMadsEngaged and not sd.enabled and not sd.active and not cs.cruiseState.enabled and cs.cruiseState.wrxMainQualified and
      not cs.blockPcmEnable and not cs.stockLkas and not cs.invalidLkasSetting and not cs.stockAeb and
      cs.wrxStandbyDrive and cs.canValid and not cs.canTimeout and not cs.steeringPressed and not cs.steeringDisengage and
      sm.updated['selfdriveState'] and sm.logMonoTime['selfdriveStateSP'] == sm.logMonoTime['selfdriveState'] and
      all(fresh(sm, service, now) for service in ('selfdriveState', 'carState', 'modelV2', 'driverMonitoringState')) and
      (not sm.valid['lateralManeuverPlan'] or fresh(sm, 'lateralManeuverPlan', now)) and
      not dm.lockout and not dm.alwaysOnLockout and not dm.noResponseForceDecel and
      dm.alertLevel != log.DriverMonitoringState.AlertLevel.three and
      mads_active(sm, now) and mads_authorized(sm, CP, now)):
    return sm.logMonoTime['selfdriveStateSP']
  return 0


def update_permission(ci, sm, now):
  # Recheck after processing this tick's CAN batch. Never renew a cached command.
  stamp = sm['carControl'].wrxMadsMonoTime
  ci.mads_active = (sm.updated['carControl'] and fresh(sm, 'carControl', now) and mads_active(sm, now) and
                    ci.CS.out.cruiseState.wrxMainQualified and
                    (not stamp or (stamp <= sm.logMonoTime['carControl'] and stamp <= sm.logMonoTime['selfdriveStateSP'])))
  ci.lateral_allowed = mads_authorized(sm, ci.CP, now)
