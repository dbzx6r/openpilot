"""Receive-only cruise-main experiment for the 2024 WRX manual.

This is a counterfactual on the driver's recorded trajectory. It never owns a
publisher, a CarControl, or an engagement state used by the vehicle. In
particular it does not synthesize a Panda grant. Read the observed Panda
fields separately from the 50 Hz numerical limit comparison.
"""
import math
import time

from opendbc.car import structs
from opendbc.car.subaru.subarucan import subaru_checksum
from opendbc.car.subaru.values import CAR, WRX_INPUT_TIMEOUT_NS, CanBus
from opendbc.car.subaru.wrx_angle_replay import WrxAngleReplay
from opendbc.car.subaru.wrx_cruise import CruiseOutcome
from opendbc.car.vehicle_model import VehicleModel
from openpilot.cereal import custom, log
from openpilot.selfdrive.controls.lib.drive_helpers import clip_curvature


def fresh(sm, service: str, now: int, timeout: int = WRX_INPUT_TIMEOUT_NS) -> bool:
  stamp = sm.logMonoTime[service]
  return sm.valid[service] and stamp > 0 and 0 <= now - stamp <= timeout


class WrxShadow:
  SERVICES = ['modelV2', 'vehicleParameters', 'driverMonitoringState', 'extrinsicsCalibration']

  def __init__(self, cp: structs.CarParams, sm):
    if (cp.carFingerprint != CAR.SUBARU_WRX_2024 or not cp.dashcamOnly or not cp.passive or
        not cp.safetyConfigs or any(c.safetyModel != structs.CarParams.SafetyModel.noOutput for c in cp.safetyConfigs)):
      raise ValueError("WRX diagnostics require passive no-output configuration")
    self.manual = cp.transmissionType == structs.CarParams.TransmissionType.manual
    self.sm = sm
    self.vm = VehicleModel(cp)
    self.replay = WrxAngleReplay(cp)
    self.last_stamp = 0
    self.last_angle = 0.
    self.curvature = 0.
    self.pending_ns = 0
    self.candidate = False
    self.projecting = False
    self.camera: tuple[int, int] | None = None
    self.last_batch_ns = 0
    self.probe_ns = 0

  def _observe_camera(self, cs, row, can_list):
    # This clock comparison also works parked. It is independent of
    # cruise selection, the angle model and any steering permission.
    pending, self.probe_ns = self.probe_ns, 0
    previous, self.camera = self.camera, None
    if (not self.manual or not can_list or row.canMonoTime != can_list[-1][0] or not cs.canValid or cs.canTimeout or
        cs.vehicleSensorsInvalid or cs.stockLkas or cs.invalidLkasSetting):
      return

    camera = None
    for batch, frames in can_list:
      if not self.last_batch_ns < batch <= row.observedBootTime:
        return
      self.last_batch_ns = batch
      for address, data, bus in frames:
        if bus == CanBus.camera and address == 0x124:
          if (camera is not None or len(data) != 8 or data[1] & 0x10 or
              subaru_checksum(address, None, bytearray(data)) != data[0]):
            return
          camera = batch, data[1] & 0xf

    if camera is None:
      self.camera = previous
      if pending and 10_000_000 <= row.observedBootTime - pending < 20_000_000:
        row.probeBatchTime = pending
      return

    # Require two consecutive idle packets. A new frame always consumes
    # the previous opportunity, including a bad or late replacement.
    stamp, counter = camera
    if row.observedBootTime - stamp < 10_000_000:
      self.camera = camera
      if previous and 0 < stamp - previous[0] < 40_000_000 and counter == (previous[1] + 1) % 16:
        row.cameraBatchTime = self.probe_ns = stamp

  def _veto(self, cs, row, continuous: bool) -> str:
    if not self.manual:
      return "unverifiedTransmission"
    if not continuous or not cs.canValid or cs.canTimeout or cs.vehicleSensorsInvalid:
      return "invalidInput"
    if cs.accFaulted or cs.steerFaultTemporary or cs.steerFaultPermanent:
      return "fault"
    if cs.steeringDisengage:
      return "driverCancel"
    if cs.brakePressed:
      return "brake"
    if not cs.cruiseState.available:
      return "mainOff"
    if cs.invalidLkasSetting or cs.stockLkas:
      return "eyeSight"
    if cs.seatbeltUnlatched or cs.doorOpen or cs.parkingBrake or cs.espDisabled or cs.espActive or cs.stockAeb:
      return "vehicleState"
    if cs.gearShifter != structs.CarState.GearShifter.drive or cs.carNotReady or cs.standstill or cs.vEgo <= 0.3:
      return "notInDrive"
    if not row.calibrated:
      return "calibration"
    if not row.monitoringValid:
      return "monitoringUnavailable"
    if row.monitoringLockout:
      return "monitoringLockout"
    if not row.modelValid:
      return "missingModel"
    return ""

  def _entry_veto(self, cs) -> str:
    if cs.steeringPressed:
      return "driverInputAtEntry"
    if self.replay.entry_conflict(cs.vEgo, cs.steeringAngleDeg, self.last_angle):
      return "angleAtEntry"
    return ""

  def _transition(self, cs, switch: CruiseOutcome, row, veto: str) -> str:
    # Main-on shares the two cancel bits. The counter-matched decoder must
    # see the whole pulse end in standby. Never start on cached main-high,
    # a brake release, an ACC drop or the end of a camera request.
    if not veto and row.acc:
      veto = "accActive"
    if not veto and not self.candidate:
      veto = self._entry_veto(cs)
    if veto:
      self.pending_ns = 0
      self.candidate = False
      return veto
    if switch == CruiseOutcome.MAIN_ON and not self.candidate:
      self.pending_ns = row.canMonoTime
      return "mainPulse"
    # The two cancel bits can clear one batch before the third message
    # completes the counter-matched release. Never infer release from the
    # individual bits or keep a pending start after losing the sequence.
    if self.pending_ns and row.canMonoTime - self.pending_ns > WRX_INPUT_TIMEOUT_NS:
      self.pending_ns = 0
    if self.pending_ns and switch == CruiseOutcome.NONE:
      if cs.blockPcmEnable:
        self.pending_ns = row.canMonoTime
      return "mainPulse"
    released = bool(self.pending_ns) and switch == CruiseOutcome.MAIN_ON_RELEASE
    self.pending_ns = 0
    if cs.blockPcmEnable:
      self.candidate = False
      return "cancelOrInvalid"
    if released:
      self.candidate = True
    return "candidate" if self.candidate else "awaitMainEdge"

  def observe(self, cs: structs.CarState, switch: CruiseOutcome, stamp: int, panda_sm, now: int | None = None, *, can_list=()):
    self.sm.update(0)
    # pandad timestamps its CAN batches and status in the boot clock domain.
    # Python services use monotonic time. Replay supplies a common log clock.
    if now is None:
      now = time.monotonic_ns()
      bus_now = time.clock_gettime_ns(time.CLOCK_BOOTTIME) if hasattr(time, 'CLOCK_BOOTTIME') else now
    else:
      bus_now = now
    sm = self.sm
    lp = sm['vehicleParameters']
    model = sm['modelV2'].action.desiredCurvature
    angle = cs.steeringAngleDeg
    finite = all(math.isfinite(v) for v in (cs.vEgo, angle))
    valid_motion = finite and cs.vEgo >= 0
    continuous = (valid_motion and 0 < self.last_stamp < stamp and stamp - self.last_stamp <= WRX_INPUT_TIMEOUT_NS and
                  0 <= bus_now - stamp <= WRX_INPUT_TIMEOUT_NS)
    row = custom.CarStateSP.WrxShadow.new_message(
      version=3, canMonoTime=stamp, switchEvent=switch.name, pairedRelease=switch == CruiseOutcome.MAIN_ON_RELEASE,
      main=cs.cruiseState.available, acc=cs.cruiseState.enabled, brake=cs.brakePressed,
      driverInput=cs.steeringPressed, cameraSelected=cs.invalidLkasSetting, cameraRequest=cs.stockLkas,
      measuredDeg=angle if math.isfinite(angle) else 0., modelMonoTime=sm.logMonoTime['modelV2'], paramsMonoTime=sm.logMonoTime['vehicleParameters'],
      pandaMonoTime=panda_sm.logMonoTime['pandaStates'], monitoringMonoTime=sm.logMonoTime['driverMonitoringState'],
      observedMonoTime=now, observedBootTime=bus_now)
    self._observe_camera(cs, row, can_list)
    row.modelValid = (fresh(sm, 'modelV2', now) and fresh(sm, 'vehicleParameters', now) and lp.valid and lp.sensorValid and
                      all(math.isfinite(v) for v in (model, lp.roll, lp.angleOffsetDeg, lp.stiffnessFactor, lp.steerRatio)) and
                      lp.steerRatio > 0 and lp.stiffnessFactor > 0)
    row.calibrated = (fresh(sm, 'extrinsicsCalibration', now, 1_000_000_000) and
                      sm['extrinsicsCalibration'].calStatus == log.ExtrinsicsCalibration.Status.calibrated)
    row.monitoringValid = fresh(sm, 'driverMonitoringState', now)
    dm = sm['driverMonitoringState']
    row.monitoringLockout = row.monitoringValid and (dm.lockout or dm.alwaysOnLockout or dm.noResponseForceDecel)
    if fresh(panda_sm, 'pandaStates', bus_now) and len(panda_sm['pandaStates']):
      ps = panda_sm['pandaStates'][0]
      row.pandaFresh = True
      row.pandaMode = str(ps.safetyModel)
      row.pandaNoOutput = ps.safetyModel == structs.CarParams.SafetyModel.noOutput
      row.pandaLateralAllowed = ps.controlsAllowedLateral

    # Main selects steering. SET adds factory ACC, and canceling just ACC
    # returns to standby without a second main edge. A requested mode can
    # persist through a brake press or a shift even while projection stops.
    row.requestedMode = "off" if not row.main else "combined" if row.acc else "standby"
    veto = self._veto(cs, row, continuous)
    row.reason = self._transition(cs, switch, row, veto)
    row.pending, row.candidate = bool(self.pending_ns), self.candidate
    # Keep the strict paired-edge candidate as a separate comparison.
    # Resuming a numerical projection never synthesizes a driver request.
    if not veto and cs.blockPcmEnable:
      veto = "cancelOrInvalid"
    if not veto and not self.projecting:
      veto = self._entry_veto(cs)
    row.projectionVeto = veto
    self.projecting = not veto
    row.projecting = self.projecting
    self.last_stamp, self.last_angle = (stamp, angle) if valid_motion and cs.canValid and not cs.canTimeout else (0, 0.)
    if not finite:
      return row
    if not valid_motion:
      # A slightly negative filtered speed at rest invalidates projection.
      # Still advance the idle 50 Hz clock so later samples stay in phase.
      self.replay.observe(0., angle, angle, False)
      self.curvature = 0.
      row.targetDeg = angle
      return row

    # Match controlsd and LatControlAngle on the standard model path.
    # Hold the measured angle while idle. Reject a stale prediction rather
    # than extending the previous session through an input dropout.
    target = angle
    if row.modelValid:
      self.vm.update_params(max(lp.stiffnessFactor, 0.1), max(lp.steerRatio, 0.1))
      measured = -self.vm.calc_curvature(math.radians(angle - lp.angleOffsetDeg), cs.vEgo, lp.roll)
      self.curvature, _ = clip_curvature(cs.vEgo, self.curvature, model if self.projecting else measured, lp.roll)
      if self.projecting:
        target = math.degrees(self.vm.get_steer_from_curvature(-self.curvature, cs.vEgo, lp.roll)) + lp.angleOffsetDeg
    else:
      self.curvature = 0.
    row.targetDeg = float(target)
    previous = self.replay.last_angle
    sample = self.replay.observe(cs.vEgo, angle, target, self.projecting)
    if sample is not None and self.projecting:
      row.angleSample = True
      row.projectedDeg = sample.angle_deg
      row.maxAngleDeg, row.maxDeltaDeg = float(sample.max_angle_deg), float(sample.max_delta_deg)
      row.limitsOk = bool(sample.bounds_overlap and abs(sample.angle_deg) <= sample.max_angle_deg + 1e-6 and
                          abs(sample.angle_deg - previous) <= sample.max_delta_deg + 1e-6)
      row.conflictSinceStart = bool(sample.conflict_since_start)
    return row
