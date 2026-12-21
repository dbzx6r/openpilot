import time
import unittest
from unittest.mock import MagicMock

from opendbc.car.structs import car
from opendbc.car.subaru.values import WRX_INPUT_TIMEOUT_NS
from openpilot.cereal import custom, log
from openpilot.sunnypilot.mads.wrx_test_drive import WrxTestDrive


class Messages(dict):
  def __init__(self):
    super().__init__(
      deviceState=log.DeviceState.new_message(),
      carParams=car.CarParams.new_message(carFingerprint="SUBARU_WRX_2024", transmissionType="manual", fingerprintSource="fw",
                                          carFw=[{}], passive=True, dashcamOnly=True, safetyConfigs=[{"safetyModel": "noOutput"}]),
      pandaStates=[log.PandaState.new_message(pandaType="cuatro", harnessStatus="normal", safetyModel="noOutput", uptime=20)],
      carStateSP=custom.CarStateSP.new_message())
    self.updated = dict.fromkeys(self, True)
    self.valid = dict.fromkeys(self, True)
    self.logMonoTime = dict.fromkeys(self, time.monotonic_ns())


class Drive:
  def __init__(self):
    self.sm = Messages()
    self.ps = self.sm["pandaStates"][0]
    self.obs = self.ps.wrxObservation
    self.row = self.sm["carStateSP"].init("wrxShadow")
    self.row.version = 3
    self.row.monitoringValid = self.row.modelValid = self.row.calibrated = self.row.pandaNoOutput = self.row.pandaFresh = True
    self.row.reason = "mainOff"
    self.data = {"OpenpilotEnabledToggle": True, "Mads": True, "MadsMainCruiseAllowed": True}
    self.params = MagicMock()
    self.params.get.side_effect = self.data.get
    self.params.get_bool.side_effect = lambda key: bool(self.data.get(key))
    self.params.put_bool.side_effect = self.params.put.side_effect = lambda k, v, block: self.data.update({k: v})
    self.params.remove.side_effect = lambda key: self.data.pop(key, None)
    self.manager = WrxTestDrive(self.params)
    self.started = self.ignition = False
    self.delay = 0

  @property
  def session_writes(self):
    return [c.args[1] for c in self.params.put.call_args_list if c.args[0] == "WrxTestSession"]

  def tick(self, started, ignition, count=0):
    ds = self.sm["deviceState"]
    ds.started = started
    if not started:
      ds.startedMonoTime = 0
    elif not self.started:
      ds.startedMonoTime = time.monotonic_ns()
      self.sm.logMonoTime["carParams"] = ds.startedMonoTime
    self.sm.logMonoTime["deviceState"] = time.monotonic_ns()
    self.sm.logMonoTime["pandaStates"] = time.clock_gettime_ns(time.CLOCK_BOOTTIME) - self.delay
    self.sm.logMonoTime["carStateSP"] = time.monotonic_ns()
    self.ps.ignitionLine = ignition
    self.obs.active = bool(count)
    if count:
      self.obs.fresh = self.obs.slotInTime = self.obs.checks = self.obs.tagged = count
    self.manager.update(self.sm, self.started, self.ignition)
    self.started, self.ignition = started, ignition
    return ds.startedMonoTime

  def diagnostics(self):
    # A request before Ready selects one passive run even with assistance on.
    self.data["WrxTestRequested"] = "notReady"
    self.tick(False, False)
    self.tick(True, True, 10)
    self.tick(True, True, 20)

  def park(self, request=False):
    self.diagnostics()
    self.tick(True, False)
    self.tick(False, False)
    if request:
      self.data["WrxTestRequested"] = str(time.monotonic_ns())
      self.tick(False, False)


class TestWrxTestDrive(unittest.TestCase):
  def test_default_and_one_ignition(self):
    for delayed in (False, True):
      for request in (False, True):
        d = Drive()
        d.park(request)
        self.assertTrue(d.data.get("WrxTestReady"))
        self.assertEqual(d.data.get("WrxTestAccepted"), d.data.get("WrxTestRequested"))
        self.assertFalse(d.session_writes)
        if delayed:
          d.tick(False, True)
        epoch = d.tick(True, True)
        self.assertFalse(d.data.get("WrxTestRequested"))
        self.assertFalse(d.data.get("WrxTestAccepted"))
        self.assertFalse(d.data.get("WrxTestReady"))
        expected = str(epoch) if request else f"acc:{epoch}"
        self.assertEqual(d.data.pop("WrxTestSession", None), expected)
        d.tick(True, True)
        self.assertEqual(d.session_writes, [expected])
        d.tick(False, False)
        next_epoch = d.tick(True, True)
        self.assertEqual(d.session_writes, [expected, f"acc:{next_epoch}"])

  def test_cruise_needs_no_mads_settings_or_previous_request(self):
    for mads in (False, True):
      for main in (False, True):
        d = Drive()
        d.data.update(Mads=mads, MadsMainCruiseAllowed=main)
        d.tick(False, False)
        d.tick(False, True)
        epoch = d.tick(True, True)
        self.assertEqual(d.session_writes, [f"acc:{epoch}"])
        d.data.update(Mads=True, MadsMainCruiseAllowed=True, WrxTestRequested=str(time.monotonic_ns()))
        d.tick(True, True)
        self.assertEqual(d.session_writes, [f"acc:{epoch}"])

  def test_conventional_start_requires_healthy_parked_transition(self):
    for failure in ("already_on", "lost", "stale", "reset", "overflow", "observer", "heartbeat", "grant", "wrong_model",
                    "disabled", "debug", "release", "late_request", "lost_request", "interrupted"):
      with self.subTest(failure=failure):
        d = Drive()
        if failure != "already_on":
          if failure == "lost_request":
            d.data["WrxTestRequested"] = "notReady"
          d.tick(False, False)
          d.data.pop("WrxTestRequested", None)
        d.tick(False, True)
        d.sm.valid["pandaStates"] = failure != "lost"
        d.delay = WRX_INPUT_TIMEOUT_NS + 1 if failure == "stale" else 0
        d.ps.uptime = 1 if failure == "reset" else 20
        d.ps.txBufferOverflow = int(failure == "overflow")
        d.obs.errors = int(failure == "observer")
        d.ps.heartbeatLost = failure == "heartbeat"
        d.ps.controlsAllowed = failure == "grant"
        if failure == "wrong_model":
          d.ps.safetyModel = "subaru"
        d.data.update(OpenpilotEnabledToggle=failure != "disabled", JoystickDebugMode=failure == "debug",
                      IsReleaseSpBranch=failure == "release")
        if failure == "late_request":
          d.data["WrxTestRequested"] = "notReady"
        if failure == "interrupted":
          d.tick(True, False)
        d.tick(True, True)
        self.assertFalse(d.session_writes)

  def test_startup_board_checks_apply_to_both_modes(self):
    for mads in (False, True):
      for phase in ("immediate", "ignition", "waiting", "start"):
        for obj, key, value in (("obs", "errors", 1), ("obs", "slotInvalid", 1),
                                ("ps", "safetyModel", "subaru"), ("ps", "safetyParam", 25)):
          with self.subTest(mads=mads, phase=phase, fault=key):
            d = Drive()
            d.park(mads)
            if phase in ("waiting", "start"):
              d.tick(False, True)
            target = getattr(d, obj)
            original = getattr(target, key)
            setattr(target, key, value)
            d.tick(phase in ("immediate", "start"), True)
            setattr(target, key, original)
            d.tick(True, True)
            self.assertFalse(d.session_writes)

  def test_startup_diagnostic_mode_at_start(self):
    for mads in (False, True):
      for param in (0, 1):
        d = Drive()
        d.park(mads)
        d.ps.safetyModel, d.ps.safetyParam = "elm327", param
        epoch = d.tick(True, True)
        expected = str(epoch) if mads else f"acc:{epoch}"
        self.assertEqual(d.session_writes, [expected] if param == 1 else [])

  def test_interrupted_pending_request_stays_cancelled(self):
    for key in ("OpenpilotEnabledToggle", "Mads", "MadsMainCruiseAllowed", "WrxTestRequested"):
      with self.subTest(key=key):
        d = Drive()
        d.park(True)
        d.tick(False, True)
        original = d.data.pop(key)
        d.tick(False, True)
        d.data[key] = original
        d.tick(True, True)
        self.assertFalse(d.session_writes)

  def test_failed_mads_attempt_stays_passive_until_new_ignition(self):
    d = Drive()
    d.tick(False, False)
    d.data["WrxTestRequested"] = "notReady"
    d.tick(True, True)
    d.tick(True, True)
    self.assertFalse(d.session_writes)
    d.tick(False, False)
    epoch = d.tick(True, True)
    self.assertEqual(d.session_writes, [f"acc:{epoch}"])

  def test_parked_fault_recovery_does_not_convert_request_to_acc(self):
    d = Drive()
    d.park(True)
    d.ps.heartbeatLost = True
    d.tick(False, False)
    d.ps.heartbeatLost = False
    d.tick(False, False)
    self.assertFalse(d.data.get("WrxTestAccepted"))
    d.tick(True, True)
    self.assertFalse(d.session_writes)
    self.assertFalse(d.data.get("WrxTestRequested"))

  def test_cancel_or_change_during_delayed_start(self):
    for replacement in (None, "notReady", "1234"):
      d = Drive()
      d.park(True)
      d.tick(False, True)
      d.data["WrxTestRequested"] = replacement
      d.tick(True, True)
      self.assertFalse(d.session_writes)

  def test_communication_result_before_calibration(self):
    d = Drive()
    d.row.calibrated = False
    d.tick(True, True, 10)
    self.assertFalse(d.manager.comms_ready)
    d.tick(True, True, 20)
    self.assertTrue(d.manager.comms_ready)
    self.assertFalse(d.manager.passed)
    d.tick(True, False)
    d.tick(False, False)
    self.assertTrue(d.manager.comms_ready)
    self.assertFalse(d.data.get("WrxTestReady"))
    d.data["WrxTestRequested"] = str(time.monotonic_ns())
    d.tick(False, False)
    self.assertFalse(d.data.get("WrxTestAccepted"))
    d.tick(True, True, 30)
    self.assertFalse(d.manager.comms_ready)
    self.assertFalse(d.session_writes)

  def test_both_samples_still_require_calibration(self):
    for first, second in ((False, True), (True, False), (True, True)):
      with self.subTest(first=first, second=second):
        d = Drive()
        d.row.calibrated = first
        d.tick(True, True, 10)
        d.row.calibrated = second
        d.tick(True, True, 20)
        d.tick(False, False)
        self.assertTrue(d.manager.comms_ready)
        self.assertEqual(bool(d.data.get("WrxTestReady")), first and second)
        d.ps.heartbeatLost = True
        d.tick(False, False)
        self.assertFalse(d.manager.comms_ready)
        self.assertFalse(d.data.get("WrxTestReady"))

  def test_unready_selection_expires_on_ignition(self):
    d = Drive()
    d.row.calibrated = False
    d.park(request=True)
    self.assertTrue(d.data.get("WrxTestRequested"))
    self.assertFalse(d.data.get("WrxTestAccepted"))
    d.tick(True, True)
    self.assertFalse(d.data.get("WrxTestRequested"))
    self.assertFalse(d.session_writes)

  def test_cannot_arm_from_files_or_while_running(self):
    for started in (False, True):
      d = Drive()
      d.tick(started, started)
      stale = str(time.monotonic_ns())
      d.data.update(WrxTestReady=True, WrxTestRequested=stale, WrxTestAccepted=stale)
      d.manager = WrxTestDrive(d.params)
      d.tick(started, started)
      d.tick(True, True)
      self.assertFalse(d.session_writes)

  def test_request_must_be_observed_offroad_and_still_wanted(self):
    for request in (False, True):
      d = Drive()
      d.park(request)
      if request:
        d.data.pop("WrxTestRequested")
      else:
        d.data["WrxTestRequested"] = str(time.monotonic_ns())
      d.tick(True, True)
      self.assertFalse(d.session_writes)

  def test_reconfirmation_needs_a_new_parked_sample(self):
    for sampled in (False, True):
      d = Drive()
      d.park(True)
      old = d.data.pop("WrxTestRequested")
      self.assertEqual(d.data["WrxTestAccepted"], old)
      new = d.data["WrxTestRequested"] = str(time.monotonic_ns())
      self.assertNotEqual(old, new)
      if sampled:
        d.tick(False, False)
        self.assertEqual(d.data["WrxTestAccepted"], new)
      epoch = d.tick(True, True)
      self.assertEqual(d.session_writes, [str(epoch)] if sampled else [])

  def test_lost_or_cancelled_acknowledgement_cannot_be_reused(self):
    for loss in ("cancel", "missing", "changed", "settings", "board"):
      with self.subTest(loss=loss):
        d = Drive()
        d.park(True)
        original = d.data["WrxTestRequested"]
        if loss == "cancel":
          d.data.pop("WrxTestRequested")
        elif loss == "missing":
          d.data.pop("WrxTestAccepted")
        elif loss == "changed":
          d.data["WrxTestAccepted"] = str(time.monotonic_ns())
        elif loss == "settings":
          d.data["Mads"] = False
        else:
          d.ps.heartbeatLost = True
        d.tick(False, False)
        self.assertNotIn("WrxTestAccepted", d.data)
        d.ps.heartbeatLost = False
        d.data.update(Mads=True, WrxTestRequested=original)
        d.tick(False, False)
        self.assertNotIn("WrxTestAccepted", d.data)
        d.data["WrxTestAccepted"] = original
        d.tick(True, True)
        self.assertFalse(d.session_writes)

  def test_request_after_sample_or_before_readiness_is_not_accepted(self):
    d = Drive()
    stale = str(time.monotonic_ns())
    d.park()
    for invalid in (stale, "1", "0", "-3", "01", str(2**64), True):
      d.data["WrxTestRequested"] = invalid
      d.tick(False, False)
      self.assertNotIn("WrxTestAccepted", d.data)
    d.data["WrxTestRequested"] = str(time.monotonic_ns())
    # A parked sample queued before the confirmation cannot attest to it.
    d.manager.update(d.sm, False, False)
    self.assertNotIn("WrxTestAccepted", d.data)
    d.tick(True, True)
    self.assertFalse(d.session_writes)

  def test_debug_release_and_user_settings_rechecked(self):
    for key in ("Mads", "MadsMainCruiseAllowed", "OpenpilotEnabledToggle", "IsReleaseBranch", "IsReleaseSpBranch",
                "JoystickDebugMode", "LateralManeuverMode", "LongitudinalManeuverMode", "OffroadMode"):
      with self.subTest(key=key):
        d = Drive()
        d.park(True)
        d.tick(False, True)
        d.data[key] = not d.data.get(key)
        d.tick(True, True)
        self.assertFalse(d.session_writes)

  def test_failed_final_observation_blocks_request(self):
    for obj, key, value in (
      ("row", "monitoringLockout", True), ("row", "monitoringValid", False), ("row", "modelValid", False),
      ("row", "cameraRequest", True), ("row", "calibrated", False), ("row", "reason", "fault"),
      ("row", "pandaFresh", False), ("row", "reason", "invalidInput"), ("ps", "safetyParam", 25),
      ("ps", "pandaType", "tres"), ("ps", "controlsAllowedLateral", True), ("ps", "heartbeatLost", True),
      ("ps", "faultStatus", "faultTemp"), ("ps", "safetyModel", "elm327"), ("ps", "spiErrorCount", 1),
      ("ps", "harnessStatus", "flipped"), ("ps", "uptime", 1), ("obs", "errors", 1), ("obs", "slotInvalid", 1),
      ("cp", "transmissionType", "automatic"), ("cp", "fuzzyFingerprint", True), ("cp", "passive", False),
      ("cp", "fingerprintSource", "can"), ("cp", "openpilotLongitudinalControl", True),
    ):
      with self.subTest(obj=obj, key=key):
        d = Drive()
        d.diagnostics()
        setattr(d.sm["carParams"] if obj == "cp" else getattr(d, obj), key, value)
        d.tick(True, True, 30)
        d.tick(False, False)
        self.assertFalse(d.data.get("WrxTestReady"))
        self.assertEqual(d.manager.comms_ready, key == "calibrated")

  def test_frozen_or_stopped_observer_and_stale_samples(self):
    for failure in ("frozen", "inactive", "old_profile", "old_board", "missing_shadow", "no_board"):
      with self.subTest(failure=failure):
        d = Drive()
        d.diagnostics()
        if failure == "old_profile":
          d.sm.logMonoTime["carParams"] -= 1
        elif failure == "old_board":
          d.delay = WRX_INPUT_TIMEOUT_NS + 1
        elif failure == "missing_shadow":
          d.sm.updated["carStateSP"] = False
        elif failure == "no_board":
          d.sm["pandaStates"] = []
        d.tick(True, True, {"frozen": 20, "inactive": 0}.get(failure, 30))
        d.tick(False, False)
        self.assertFalse(d.data.get("WrxTestReady"))
        self.assertFalse(d.manager.comms_ready)

  def test_late_first_board_sample_allows_only_passive_collection(self):
    d = Drive()
    d.park(True)
    d.sm.updated["pandaStates"] = False
    d.tick(True, True)
    d.sm.updated["pandaStates"] = True
    d.tick(True, True, 10)
    d.tick(True, True, 20)
    d.tick(False, False)
    self.assertFalse(d.session_writes)
    self.assertTrue(d.data.get("WrxTestReady"))

  def test_discard_pending_on_loss_or_interrupted_start(self):
    for failure in ("off", "lost", "missing_device", "overflow"):
      d = Drive()
      d.park(True)
      d.tick(False, True)
      d.sm.valid["pandaStates"] = failure != "lost"
      d.sm.updated["deviceState"] = failure != "missing_device"
      d.ps.txBufferOverflow = int(failure == "overflow")
      d.tick(False, failure != "off")
      d.sm.valid["pandaStates"] = d.sm.updated["deviceState"] = True
      d.tick(True, True)
      self.assertFalse(d.session_writes)
