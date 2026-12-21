"""Select cruise-linked steering or an explicitly requested WRX MADS test for one ignition."""
import time

from opendbc.car.subaru.values import CAR, WRX_INPUT_TIMEOUT_NS


def valid_session_id(value) -> bool:
  return (isinstance(value, str) and 0 < len(value) <= 20 and value[0] != "0" and
          value.isascii() and value.isdecimal() and int(value) < 2**64)


def is_acc_session(value) -> bool:
  return isinstance(value, str) and value.startswith("acc:") and valid_session_id(value[4:])


def is_wrx_diagnostic(cp) -> bool:
  return (cp.carFingerprint == CAR.SUBARU_WRX_2024 and str(cp.transmissionType) == "manual" and
          str(cp.fingerprintSource) == "fw" and not cp.fuzzyFingerprint and bool(cp.carFw) and
          cp.passive and cp.dashcamOnly and not cp.openpilotLongitudinalControl and len(cp.safetyConfigs) == 1 and
          str(cp.safetyConfigs[0].safetyModel) == "noOutput" and cp.safetyConfigs[0].safetyParam == 0)


def _healthy(ps) -> bool:
  return (ps.pandaType == "cuatro" and ps.harnessStatus in ("normal", "flipped") and ps.faultStatus == "none" and
          not ps.faults and not ps.nmiReset and not ps.hardfaultReset and not ps.heartbeatLost and
          not ps.safetyRxChecksInvalid and not ps.controlsAllowed and not ps.controlsAllowedLateral and
          not ps.controlsAllowedLongitudinal)


def _no_output(ps) -> bool:
  return ps.safetyModel == "noOutput" and ps.safetyParam == 0


def _communication_sample(sm, ps, epoch, now):
  # Check the passive exchange even before the camera is calibrated.
  # Calibration for both samples is enforced separately in update().
  if not (_no_output(ps) and not ps.powerSaveEnabled and sm.valid["carParams"] and
          epoch <= sm.logMonoTime["carParams"] <= now and is_wrx_diagnostic(sm["carParams"]) and
          sm.updated["carStateSP"] and sm.valid["carStateSP"] and
          0 <= now - sm.logMonoTime["carStateSP"] <= WRX_INPUT_TIMEOUT_NS):
    return None
  row = sm["carStateSP"].wrxShadow
  obs = ps.wrxObservation
  if (row.version != 3 or not row.monitoringValid or row.monitoringLockout or not row.modelValid or
      not row.pandaNoOutput or not row.pandaFresh or row.pandaLateralAllowed or row.cameraSelected or row.cameraRequest or
      row.reason in ("", "invalidInput", "fault", "unverifiedTransmission") or not obs.active or obs.errors or obs.slotInvalid or
      not (0 < obs.fresh <= obs.checks and 0 < obs.slotInTime <= obs.tagged)):
    return None
  return obs.fresh, obs.slotInTime


def wrx_controls_enabled(params) -> bool:
  return (params.get_bool("OpenpilotEnabledToggle") and
          not any(params.get_bool(k) for k in ("OffroadMode", "IsReleaseBranch", "IsReleaseSpBranch",
                                                "JoystickDebugMode", "LateralManeuverMode", "LongitudinalManeuverMode")))


def wrx_test_enabled(params) -> bool:
  return wrx_controls_enabled(params) and params.get_bool("Mads") and params.get_bool("MadsMainCruiseAllowed")


def wrx_session_enabled(params, session) -> bool:
  if is_acc_session(session):
    return wrx_controls_enabled(params)
  return valid_session_id(session) and wrx_test_enabled(params)


class WrxTestDrive:
  def __init__(self, params):
    self.params = params
    self.epoch = 0
    self.after_ns = 0
    self.accepted: str | None = None
    self.progress = None
    self.comms_ready = self.previous_calibrated = False
    self.passed = self.ready = False
    self.request_ns = 0
    self.pending: tuple[str, int] | None = None
    self.acc_parked = self.acc_pending = False
    self.board = None

  def _clear(self, *, ignition_start=False):
    if ignition_start or self.ready or self.request_ns:
      self.params.remove("WrxTestReady")
      # Keep an outstanding request visible but unapproved across a fault
      # or an interrupted ignition. Losing the approval is not cancellation.
      self.params.remove("WrxTestAccepted")
    self.accepted = None
    self.progress = None
    self.comms_ready = self.previous_calibrated = False
    self.passed = self.ready = False
    self.request_ns = 0
    self.pending = None
    self.acc_parked = self.acc_pending = False
    self.board = None

  def _observe_request(self, sample_ns: int, now: int):
    request = self.params.get("WrxTestRequested")
    enabled = bool(request and wrx_test_enabled(self.params))
    if self.accepted is not None:
      if enabled and request == self.accepted == self.params.get("WrxTestAccepted"):
        return
      self.params.remove("WrxTestAccepted")
      self.accepted, self.request_ns = None, 0

    # Only a newer confirmation followed by a parked device sample can
    # earn an acknowledgement. Never recreate a cancelled or lost one.
    if enabled and valid_session_id(request) and self.after_ns < int(request) < sample_ns <= now:
      self.params.put("WrxTestAccepted", request, block=True)
      self.accepted = request
      self.after_ns, self.request_ns = int(request), now

  def update(self, sm, started_prev: bool, ignition_prev: bool):
    device = sm["deviceState"]
    epoch = device.startedMonoTime
    now = time.monotonic_ns()
    # Device state can arrive before the first board sample. Remember the
    # start for passive collection only. Issuance still requires both now.
    new_start = (not started_prev and device.started and sm.valid["deviceState"] and sm.updated["deviceState"] and
                 self.epoch < epoch <= now)
    request = self.params.get("WrxTestRequested") if new_start else None
    if new_start:
      # Consume even on an invalid board sample. Until this actual start,
      # an interrupted ignition must not turn a failed request into ACC.
      self.params.remove("WrxTestRequested")
      self.epoch = epoch
      self.progress, self.passed = None, False
      self.comms_ready = self.previous_calibrated = False
    if (not all(sm.valid[k] and sm.updated[k] for k in ("deviceState", "pandaStates")) or len(sm["pandaStates"]) != 1 or
        not 0 <= time.clock_gettime_ns(time.CLOCK_BOOTTIME) - sm.logMonoTime["pandaStates"] <= WRX_INPUT_TIMEOUT_NS or
        bool(epoch) != device.started or epoch > now):
      self._clear()
      return

    ps = sm["pandaStates"][0]
    ignition = ps.ignitionLine or ps.ignitionCan
    board = (ps.harnessStatus, ps.spiErrorCount, ps.rxBufferOverflow, ps.txBufferOverflow, ps.safetyRxInvalid, ps.safetyTxBlocked)
    if not _healthy(ps) or (self.board and (ps.uptime < self.board[0] or board != self.board[1])):
      self._clear()
      return
    self.board = (ps.uptime, board)

    if not ignition:
      self.acc_parked = self.acc_pending = False
      self.pending = None
      if not _no_output(ps) or ps.wrxObservation.errors or ps.wrxObservation.slotInvalid:
        self._clear()
      elif not device.started:
        if started_prev:
          # Keep the last communication result visible while parked.
          # Only a calibrated pair can enable the one-ignition request.
          self.ready = self.passed
          self.progress, self.passed = None, False
          if self.ready:
            self.after_ns = now
            self.params.put_bool("WrxTestReady", True, block=True)
        if self.ready:
          self._observe_request(sm.logMonoTime["deviceState"], now)
        # Only a clean parked sample can select conventional operation.
        # A pending or failed MADS request never falls through to ACC.
        self.acc_parked = (not self.params.get("WrxTestRequested") and not self.params.get("WrxTestAccepted") and
                           wrx_controls_enabled(self.params))
      return

    if not new_start and (not ignition_prev or self.acc_pending or self.pending is not None):
      request = self.params.get("WrxTestRequested")
    if not ignition_prev:
      pending = None
      if (not started_prev and self.accepted is not None and wrx_test_enabled(self.params) and
          request == self.accepted == self.params.get("WrxTestAccepted")):
        pending = (self.accepted, self.request_ns)
      acc = (self.acc_parked and not started_prev and not self.accepted and not request and
             not self.params.get("WrxTestAccepted") and wrx_controls_enabled(self.params))
      # A parked selection is for one ignition, even when it was never
      # acknowledged. Only the accepted request above can start a session.
      self._clear(ignition_start=True)
      self.pending = pending
      self.acc_pending = acc
      self.board = (ps.uptime, board)
    # Both modes can see the diagnostic safety profile when startup and
    # ignition arrive together. A fault cancels this ignition's selection.
    if self.pending is not None or self.acc_pending:
      startup_profile = _no_output(ps) or (ps.safetyModel == "elm327" and ps.safetyParam == 1)
      if ps.wrxObservation.errors or ps.wrxObservation.slotInvalid or not startup_profile or self.params.get("WrxTestAccepted"):
        self.pending = None
        self.acc_pending = False
      elif self.pending is not None:
        if request != self.pending[0] or not wrx_test_enabled(self.params):
          self.pending = None
      elif request or not wrx_controls_enabled(self.params):
        self.acc_pending = False
    if not device.started:
      if started_prev or not _no_output(ps):
        self._clear()
      return

    if not started_prev:
      if new_start and self.pending is not None and 0 < self.pending[1] < epoch:
        # Runs before ensure_running starts card. pandad consumes this once
        # and independently compares it with hardwared's current start.
        self.params.put("WrxTestSession", str(epoch), block=True)
      elif new_start and self.acc_pending:
        # A different prefix binds this start to alternativeExperience=0.
        # The vehicle must still match in card and again in pandad.
        self.params.put("WrxTestSession", f"acc:{epoch}", block=True)
      self.acc_pending = False
      self.pending = None
    if epoch != self.epoch:
      self._clear()
      return
    progress = _communication_sample(sm, ps, epoch, now)
    calibrated = bool(progress and sm["carStateSP"].wrxShadow.calibrated)
    self.comms_ready = bool(progress and self.progress and all(v > p for v, p in zip(progress, self.progress, strict=True)))
    self.passed = self.comms_ready and self.previous_calibrated and calibrated
    self.progress, self.previous_calibrated = progress, calibrated
