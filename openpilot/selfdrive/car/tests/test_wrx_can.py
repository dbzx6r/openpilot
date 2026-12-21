import unittest
from unittest.mock import MagicMock, patch

from opendbc.car import car_helpers, gen_empty_fingerprint, structs
from opendbc.car.subaru.fingerprints import FW_VERSIONS
from opendbc.car.subaru.subarucan import subaru_checksum
from opendbc.car.subaru.values import CAR
from opendbc.car.subaru.wrx_cruise import CruiseOutcome
from opendbc.safety.tests.test_wrx_candidate import candidate_interface
from openpilot.cereal import custom, log
from openpilot.selfdrive.car import card
from openpilot.selfdrive.pandad import can_capnp_to_list, can_list_to_can_capnp


class TestWrxCan(unittest.TestCase):
  @staticmethod
  def construct_daemon(ci, enabled=True, release="", session=None):
    params = MagicMock()
    params.get_bool.side_effect = lambda k: k in ("Mads", "MadsMainCruiseAllowed", release) or (enabled and k == "OpenpilotEnabledToggle")
    params.get.side_effect = lambda k, **kw: {"MadsSteeringMode": 0, "WrxTestSession": session}.get(k)
    with (patch.object(card.messaging, "sub_sock"), patch.object(card.messaging, "Poller"), patch.object(card.messaging, "PubMaster"),
          patch.object(card.messaging, "SubMaster"), patch.object(card, "Params", return_value=params),
          patch.object(card, "Ratekeeper"), patch.object(card, "VCruiseHelper")):
      return card.Car(ci, MagicMock())

  def test_wrx_firmware_startup(self):
    car = CAR.SUBARU_WRX_2024
    fw = [structs.CarParams.CarFw(brand="subaru", ecu=e, address=a, fwVersion=v[0]) for (e, a, _), v in FW_VERSIONS[car].items()]
    fp = gen_empty_fingerprint()
    fp[0][0x228] = 8
    identity = (car, fp, car_helpers.VIN_UNKNOWN, fw, structs.CarParams.FingerprintSource.fw, True)
    batch = MagicMock()
    batch.can = [object()]
    cases = [
      # replay, model, system toggle, release parameter, simulation override, expected profile
      (False, "", True, "", "", False),
      (True, "mici", True, "", "", False),
      (True, "", False, "", "", False),
      (True, "", True, "", "", True),
      (False, "mici", True, "", "", True),
      (False, "mici", False, "", "", False),
      (False, "tizi", True, "", "", False),
      (False, "mici", True, "IsReleaseBranch", "", False),
      (False, "mici", True, "IsReleaseSpBranch", "", False),
    ]
    for key in ("FAKESEND", "STARTED", "BOARDD_LOOPBACK", "PANDAD_MAXOUT", "BOARDD_SKIP_FW_CHECK"):
      cases.append((False, "mici", True, "", key, False))
    cases = [(*case, None if case[0] else "123456") for case in cases]
    cases.extend([(False, "mici", True, "", "", True, "acc:123456"),
                  (False, "mici", False, "", "", False, "acc:123456"),
                  (False, "mici", True, "IsReleaseBranch", "", False, "acc:123456")])
    for invalid in ("acc:", "acc:0", "acc:01", "acc:1 ", "acc:acc:1", "acc:18446744073709551616",
                    None, "", "0", "01", "-1", "1 ", "18446744073709551616", b"1", True):
      cases.append((False, "mici", True, "", "", False, invalid))
    for replay, model, enabled, release, override, selected, session in cases:
      with (self.subTest(replay=replay, model=model, enabled=enabled, release=release, override=override, session=session),
            patch.object(card, "REPLAY", replay), patch.object(card, "COMMA_HARDWARE", bool(model)),
            patch.object(card.HARDWARE, "get_device_type", return_value=model),
            patch.dict(card.os.environ, {override: "0"} if override else {}, clear=True),
            patch.object(card.messaging, "recv_one_retry", return_value=batch),
            patch.object(card.sunnypilot_interfaces, "initialize_params", return_value=[]),
            patch.object(card.sunnypilot_interfaces, "setup_interfaces"),
            patch.object(car_helpers, "fingerprint", return_value=identity)):
        daemon = self.construct_daemon(None, enabled, release, session)
        self.assertEqual(daemon.CP.passive, not selected)
        self.assertEqual(daemon.wrx_monitor is not None, selected)
        self.assertEqual(daemon.wrx_confirmation is not None, selected and not replay)
        self.assertFalse(daemon.CP.openpilotLongitudinalControl)
        self.assertEqual(str(daemon.CP.safetyConfigs[0].safetyModel), "subaru" if selected else "noOutput")
        if selected:
          self.assertTrue(daemon.CI.CS.wrx_candidate)
          self.assertIsNotNone(daemon.CI.CC.wrx)
          self.assertEqual(daemon.CP.safetyConfigs[0].safetyParam, 25)
          self.assertEqual(daemon.CP_SP.safetyParam, 6)
          self.assertEqual(daemon.CP.alternativeExperience, 0 if session == "acc:123456" else card.AE.ENABLE_MADS)
          self.assertIsNone(daemon.wrx_shadow)
        if model == "mici" and not replay and session is None:
          self.assertTrue(card.is_wrx_diagnostic(daemon.CP))
          self.assertIsNotNone(daemon.wrx_shadow)
          daemon.sm.frame = 0
          daemon.rk.remaining = 0.
          daemon.sm.all_checks.return_value = False
          daemon.state_publish(structs.CarState(), custom.CarStateSP.new_message(), None)
          daemon.params.put_bool.assert_any_call("ControlsReady", True, block=True)
          self.assertEqual([c.args[0] for c in daemon.pm.send.call_args_list],
                           ["carParams", "carOutput", "carState", "carParamsSP", "carStateSP"])

  def test_candidate_startup_respects_system_toggle(self):
    for enabled in (True, False):
      daemon = self.construct_daemon(candidate_interface(), enabled)
      self.assertEqual(daemon.CP.passive, not enabled)
      self.assertFalse(daemon.CP.openpilotLongitudinalControl)
      self.assertEqual(str(daemon.CP.safetyConfigs[0].safetyModel), "subaru" if enabled else "noOutput")
      self.assertIsNone(daemon.wrx_shadow)
      self.assertEqual(daemon.wrx_monitor is not None, enabled)
      self.assertFalse(daemon.wrx_monitor_blocked)
      self.assertEqual(daemon.wrx_control_after_ns, 0)

  def test_candidate_requires_matching_decoder_and_controller(self):
    for fault in ("missing", "controller", "decoder"):
      for before_startup in (True, False):
        with self.subTest(fault=fault, before_startup=before_startup):
          ci = candidate_interface()
          if not before_startup:
            daemon = self.construct_daemon(ci)
          if fault == "missing":
            del ci.CC.wrx
          elif fault == "controller":
            ci.CC.wrx = None
          else:
            ci.CS.wrx_candidate = False
          if before_startup:
            daemon = self.construct_daemon(ci)
            self.assertTrue(daemon.CP.passive)
            self.assertEqual(str(daemon.CP.safetyConfigs[0].safetyModel), "noOutput")
            self.assertIsNone(daemon.wrx_monitor)
          with patch.object(ci, "init") as init, patch.object(ci, "apply") as apply:
            daemon.controls_update(structs.CarState(canValid=True), structs.CarControl(latActive=True), structs.CarControlSP())
            init.assert_not_called()
            apply.assert_not_called()
          daemon.params.put_bool.assert_not_called()
          daemon.pm.send.assert_not_called()

  @staticmethod
  def candidate_daemon():
    daemon = card.Car.__new__(card.Car)
    daemon.CI = candidate_interface()
    daemon.CP = daemon.CI.CP
    daemon.initialized_prev = True
    daemon.sm, daemon.pm, daemon.wrx_monitor = MagicMock(), MagicMock(), MagicMock()
    daemon.sm.updated = {"carControl": True, "carControlSP": True}
    daemon.sm.all_alive.return_value = daemon.sm.all_checks.return_value = True
    daemon.wrx_monitor.all_checks.return_value = True
    daemon.wrx_monitor.__getitem__.return_value = log.DriverMonitoringState.new_message()
    daemon.wrx_confirmation = None
    daemon.last_actuators_output = structs.CarControl.Actuators()
    daemon.wrx_control_after_ns = 0
    daemon.wrx_monitor_blocked = False
    return daemon

  def test_candidate_command_clock_and_expiry(self):
    daemon = self.candidate_daemon()
    apply = MagicMock(return_value=(structs.CarControl.Actuators(), []))
    daemon.can_log_mono_time = 42_000_000_000
    cc = structs.CarControl(latActive=True)
    with patch.object(daemon.CI, "apply", apply), patch.object(card.time, "monotonic", return_value=1.), \
         patch.object(card.time, "CLOCK_BOOTTIME", 7, create=True), \
         patch.object(card.time, "clock_gettime_ns", return_value=3_000_000_000, create=True):
      for replay, valid, stamp, expected in ((False, True, 990_000_000, True), (False, False, 990_000_000, False),
                                             (False, True, 800_000_000, False), (False, True, 1_000_000_001, False),
                                             (True, True, 42_000_000_000, True)):
        with patch.object(card, "REPLAY", replay):
          daemon.wrx_control_after_ns = 0
          daemon.wrx_monitor.logMonoTime = {"driverMonitoringState": daemon.can_log_mono_time if replay else 990_000_000}
          daemon.sm.logMonoTime = {"carControl": stamp}
          daemon.controls_update(structs.CarState(canValid=valid), cc, structs.CarControlSP())
          request, _, now = apply.call_args.args
          self.assertEqual(now, daemon.can_log_mono_time if replay else 3_000_000_000)
          self.assertEqual(request.latActive, expected)
          self.assertTrue(cc.latActive)

  def test_candidate_affirmation_checks_latest_monitoring(self):
    # Reproduce the ordering around the route 10 always-on lockout. Give
    # both control publications latActive=True, then observe DM between
    # the first decision and the potential confirmation of camera slot 11.
    for veto in (None, "lockout", "alwaysOnLockout", "noResponseForceDecel", "stale", "future", "missing", "invalid",
                 "unupdated", "duplicate", "delayed", "offline"):
      with self.subTest(veto=veto):
        self._check_candidate_affirmation(veto)

  def _check_candidate_affirmation(self, veto):
    daemon = self.candidate_daemon()
    cs = structs.CarState(canValid=True, gearShifter="drive", vEgo=12., vEgoRaw=12.)
    cs.cruiseState.available = True
    daemon.CI.CS.out = cs
    cc = structs.CarControl(latActive=True)
    cc_sp = custom.CarControlSP.new_message()
    cc_sp.mads.available = True
    cc_sp.mads.state = "enabled"
    cc_sp.mads.enabled = cc_sp.mads.active = True
    cc.actuators.steeringAngleDeg = 1.
    monitor = daemon.wrx_monitor
    dm = monitor["driverMonitoringState"]
    monitor.logMonoTime = {"driverMonitoringState": 304_673_548_657}
    offset = 2_000_000_000

    def decide(now, publication, sp_stamp=None):
      daemon.sm.logMonoTime = {"carControl": publication, "carControlSP": publication + 50_000 if sp_stamp is None else sp_stamp}
      with patch.object(card, "REPLAY", False), patch.object(card.time, "monotonic", return_value=now * 1e-9), \
           patch.object(card.time, "CLOCK_BOOTTIME", 7, create=True), patch.object(card.time, "clock_gettime_ns", return_value=now + offset, create=True):
        daemon.controls_update(cs, cc, cc_sp)
      monitor.update.assert_called_with(0)
      with log.Event.from_bytes(daemon.pm.send.call_args.args[1]) as e:
        self.assertEqual(e.which(), "sendcan")
        self.assertEqual(len(e.sendcan), 0)
        self.assertEqual(e.logMonoTime, now + offset)
        if not e._has("wrxCommand"):
          return []
        self.assertTrue(e.valid)
        self.assertEqual(e.wrxCommand.cameraMonoTime, daemon.CI.CC.wrx.last_camera)
        self.assertEqual(e.wrxCommand.decisionMonoTime, now + offset)
        return [bytes(e.wrxCommand.data)]

    daemon.CI.CS.wrx_camera = (304_718_829_317 + offset, 10)
    self.assertFalse(decide(304_720_292_498, 304_714_432_846))
    self.assertTrue(daemon.CC_prev.latActive)
    daemon.CI.CS.wrx_camera = None
    daemon.sm.updated["carControl"] = veto != "unupdated"
    daemon.sm.all_alive.return_value = daemon.sm.all_checks.return_value = veto != "offline"
    publication = {"duplicate": 304_714_432_846, "delayed": 304_716_000_000}.get(veto, 304_723_627_895)

    def receive_monitoring(timeout):
      self.assertEqual(timeout, 0)
      monitor.logMonoTime["driverMonitoringState"] = {"missing": 0, "stale": 304_580_372_903,
                                                      "future": 304_730_372_905}.get(veto, 304_723_857_150)
      monitor.all_checks.return_value = veto != "invalid"
      if veto in ("lockout", "alwaysOnLockout", "noResponseForceDecel"):
        setattr(dm, veto, True)

    monitor.update.side_effect = receive_monitoring
    sends = decide(304_730_372_904, publication)
    self.assertEqual(daemon.CC_prev.latActive, veto is None)
    self.assertEqual(len(sends), int(veto is None))
    if sends:
      self.assertEqual(sends[0][1] & 31, 16 | 11)
    if veto == "alwaysOnLockout":
      monitor.update.side_effect = None
      dm.alwaysOnLockout = False
      monitor.logMonoTime["driverMonitoringState"] = 304_739_000_000
      daemon.CI.CS.wrx_camera = (304_738_689_055 + offset, 11)
      self.assertFalse(decide(304_740_000_000, publication))
      self.assertFalse(daemon.CC_prev.latActive)
      daemon.CI.CS.wrx_camera = None
      self.assertFalse(decide(304_750_000_000, 304_746_000_000))
      self.assertFalse(daemon.CC_prev.latActive)
      # New controls still advertising active are not a new request.
      daemon.CI.CS.wrx_camera = (304_758_000_000 + offset, 12)
      self.assertFalse(decide(304_760_000_000, 304_756_000_000))
      self.assertTrue(daemon.wrx_monitor_blocked)
      cc.latActive = False
      daemon.CI.CS.wrx_camera = None
      # A fresh inactive latActive can be a blinker pause, a suspended
      # MADS session or an override with the base machine still enabled.
      for i, state in enumerate(("enabled", "paused", "disabled")):
        cc_sp.mads.state = state
        cc_sp.mads.enabled = state != "disabled"
        cc_sp.mads.active = state == "enabled"
        cc.enabled = state == "disabled"
        now = 304_770_000_000 + i * 10_000_000
        self.assertFalse(decide(now, now - 4_000_000))
        self.assertTrue(daemon.wrx_monitor_blocked)
      cc.enabled = False
      self.assertFalse(decide(304_800_000_000, 304_796_000_000, sp_stamp=304_786_050_000))
      self.assertTrue(daemon.wrx_monitor_blocked)
      daemon.sm.updated["carControlSP"] = False
      self.assertFalse(decide(304_810_000_000, 304_806_000_000))
      self.assertTrue(daemon.wrx_monitor_blocked)
      daemon.sm.updated["carControlSP"] = True
      cc_sp.mads.available = False
      self.assertFalse(decide(304_820_000_000, 304_816_000_000))
      self.assertTrue(daemon.wrx_monitor_blocked)
      cc_sp.mads.available = True
      self.assertFalse(decide(304_825_000_000, 304_822_000_000))
      self.assertFalse(daemon.wrx_monitor_blocked)
      cc.latActive = True
      cc_sp.mads.enabled = cc_sp.mads.active = True
      cc_sp.mads.state = "enabled"
      daemon.CI.CS.wrx_camera = (304_828_000_000 + offset, 13)
      self.assertFalse(decide(304_830_000_000, 304_826_000_000))
      self.assertTrue(daemon.CC_prev.latActive)
      daemon.CI.CS.wrx_camera = None
      self.assertEqual(len(decide(304_840_000_000, 304_836_000_000)), 1)

  def camera_session(self, origin):
    daemon = self.candidate_daemon()
    cs = structs.CarState(canValid=True, gearShifter="drive", vEgo=12., vEgoRaw=12.)
    cs.cruiseState.available = True
    daemon.CI.CS.out = cs
    daemon.CI.CS.wrx_camera = (origin, 15)
    cc = structs.CarControl(latActive=True)
    cc.actuators.steeringAngleDeg = 1.
    return daemon, cs, cc

  def decision(self, daemon, cs, cc, stamp, *, dm=None, clocks=None):
    # Replay uses the last CAN time. Live control and DM publication use
    # MONOTONIC, independent of the two BOOTTIME readings around apply.
    daemon.can_log_mono_time = stamp
    daemon.sm.logMonoTime = {"carControl": stamp - 100_000, "carControlSP": stamp - 50_000}
    daemon.wrx_monitor.logMonoTime = {"driverMonitoringState": stamp - 500_000 if dm is None else dm}
    with patch.object(card, "REPLAY", clocks is None), patch.object(card.time, "monotonic", return_value=stamp / 1e9), \
         patch.object(card.time, "CLOCK_BOOTTIME", 7, create=True), patch.object(card.time, "clock_gettime_ns", side_effect=clocks, create=True) as clock:
      daemon.controls_update(cs, cc, custom.CarControlSP.new_message())
      if clocks is None:
        clock.assert_not_called()
    daemon.CI.CS.wrx_camera = None
    service, data = daemon.pm.send.call_args.args
    self.assertEqual(service, "sendcan")
    with log.Event.from_bytes(data) as event:
      self.assertEqual(event.which(), "sendcan")
      self.assertEqual(len(event.sendcan), 0)
      self.assertEqual(event.logMonoTime, stamp if clocks is None else clocks[1])
      if not event._has("wrxCommand"):
        return event.valid, None
      cmd = event.wrxCommand
      return event.valid, (cmd.cameraMonoTime, cmd.decisionMonoTime, bytes(cmd.data))

  def test_camera_selection_feedback(self):
    for fault in ("none", "no_receipt", "invalid", "wrong_origin", "wrong_counter", "wrong_batch", "multiple"):
      with self.subTest(fault=fault):
        origin = 42_000_000_000
        daemon, cs, cc = self.camera_session(origin)
        self.decision(daemon, cs, cc, origin + 1_000_000)
        self.decision(daemon, cs, cc, origin + 11_000_000)
        controller = daemon.CI.CC.wrx
        self.assertTrue(controller.active and controller.expected_camera == 0)
        stamp = origin + 20_880_000
        camera = (stamp, int(fault == "wrong_counter"))
        event = card.messaging.new_message("can", size=1, valid=fault != "invalid", logMonoTime=stamp + int(fault == "wrong_batch"))
        event.can[0].address, event.can[0].src = 0x124, 2
        event.wrxSelectedCameraMonoTime = 0 if fault == "no_receipt" else origin - int(fault == "wrong_origin")
        card.reconcile_wrx_selection(controller, camera, [event.to_bytes()] * (2 if fault == "multiple" else 1))
        self.assertEqual(controller.active, fault == "none")
        self.assertEqual(controller.expected_camera, 0 if fault == "none" else None)
        daemon.CI.CS.wrx_camera = camera
        cs.steeringAngleDeg = -0.62
        self.decision(daemon, cs, cc, stamp + 1_000_000)
        if fault != "none":
          self.assertAlmostEqual(controller.last, cs.steeringAngleDeg)

  def test_candidate_car_output_requires_selected_commit(self):
    def publish(daemon, cs, event, camera):
      daemon.CI.CS.wrx_camera = camera
      with (patch.object(card.messaging, "drain_sock_raw", return_value=[event.to_bytes()]),
            patch.object(daemon.CI, "update", return_value=(cs, structs.CarStateSP()))):
        daemon.state_publish(*daemon.state_update())
      sent = dict(call.args for call in daemon.pm.send.call_args_list)
      return sent["carOutput"].carOutput.actuatorsOutput.steeringAngleDeg

    for case in ("positive", "negative", "fallback", "skip", "wrong_receipt", "lost_commit", "withdrawal", "wrong_commit",
                 "invalid_can", "timeout", "ambiguous", "no_controller"):
      with self.subTest(case=case):
        origin = 42_000_000_000
        daemon, cs, cc = self.camera_session(origin)
        daemon.can_sock, daemon.RI, daemon.v_cruise_helper = MagicMock(), MagicMock(), MagicMock()
        daemon.RI.update.return_value = None
        daemon.is_metric, daemon.wrx_shadow = True, None
        daemon.sm.frame, daemon.rk, daemon.can_rcv_cum_timeout_counter = 1, MagicMock(remaining=0.), 0
        daemon.sm.__getitem__.return_value = cc
        gate = daemon.wrx_confirmation = MagicMock()
        cc.actuators.steeringAngleDeg = -1.234 if case == "negative" else 1.234
        self.decision(daemon, cs, cc, origin + 1_000_000)
        _, proposal = self.decision(daemon, cs, cc, origin + 11_000_000)
        self.assertIsNotNone(proposal)
        self.assertEqual(daemon.last_actuators_output.steeringAngleDeg, 0.)
        with log.Event.from_bytes(gate.pending) as stage:
          commit = stage.as_builder()
        commit.wrxCommand.cameraMonoTime -= int(case == "wrong_commit")
        commit.wrxCommand.confirmMonoTime = origin + 19_100_000
        gate.check.return_value = commit.to_bytes()
        commit.clear_write_flag()
        gate.provisional = None if case == "withdrawal" else object()
        commit.logMonoTime = commit.wrxCommand.commitMonoTime = origin + 19_500_000
        gate.commit.return_value = None if case == "lost_commit" else commit.to_bytes()

        stamp = origin + 20_000_000
        batch = card.messaging.new_message("can", size=1, valid=True, logMonoTime=stamp)
        batch.can[0].address, batch.can[0].src, batch.can[0].dat = 0x124, 2, b"\x25" + bytes(7)
        batch.wrxSelectedCameraMonoTime = 0 if case == "fallback" else origin - int(case == "wrong_receipt")
        batch.wrxSkippedCameraMonoTime = origin if case == "skip" else 0
        cs.canValid = case != "invalid_can"
        cs.canTimeout = case == "timeout"
        daemon.CI.CS.wrx_camera_ambiguous = case == "ambiguous"
        if case == "no_controller":
          daemon.CI.CC.wrx = None
          del daemon.CI.CS.wrx_camera_ambiguous
        expected = round(daemon.CI.CC.wrx.last, 2) if case in ("positive", "negative") else 0.
        self.assertAlmostEqual(publish(daemon, cs, batch, (stamp, 0)), expected)
        self.assertIsNone(gate.committed)
        if expected:
          self.assertNotEqual(expected, daemon.CI.CC.wrx.last)
          self.decision(daemon, cs, cc, stamp + 1_000_000)
          tick = card.messaging.new_message("can", size=1, valid=True, logMonoTime=stamp + 10_000_000)
          self.assertAlmostEqual(publish(daemon, cs, tick, None), expected)
          expired = card.messaging.new_message("can", size=1, valid=True, logMonoTime=stamp + 20_000_000)
          self.assertEqual(publish(daemon, cs, expired, None), 0.)

  @staticmethod
  def receipt(origin, confirm=0, *, age=None, end=None, **fields):
    end = end if end is not None else (confirm + 200_000 if confirm else origin + 11_500_000)
    ack = card.messaging.new_message("wrxStageReceipt", valid=True, logMonoTime=end)
    r = ack.wrxStageReceipt
    r.cameraMonoTime, r.decisionMonoTime, r.confirmMonoTime = origin, origin + 11_000_000, confirm
    r.spiStartNs, r.spiEndNs = end - 150_000, end
    r.ageUs = age if age is not None else (19_300 if confirm else 11_500)
    for name, value in fields.items():
      setattr(r, name, value)
    return ack.to_bytes()

  def test_interrupted_vote(self):
    # A real carControl vote is still required on a short slot. CAN wins
    # absolutely. The only allowed responses contain no steering request.
    for fault in ("skip", "skip_after_sleep", "withdraw", "missing_tag", "wrong_origin", "conflict", "duplicate", "checksum", "counter",
                  "factory", "invalid_batch", "early_batch", "future_batch", "orphan_tag", "empty", "wrong_bus", "late", "missing_vote", "veto", "dm"):
      with self.subTest(fault=fault):
        self._interrupted_vote(fault)

  def _interrupted_vote(self, fault):
    origin = 42_000_000_000
    daemon, cs, cc = self.camera_session(origin)
    self.decision(daemon, cs, cc, origin + 1_000_000)
    self.decision(daemon, cs, cc, origin + 11_000_000)
    stage = daemon.pm.send.call_args.args[1]
    next_ns = origin + {"early_batch": 17_999_999, "future_batch": 19_100_000}.get(fault, 18_958_395)
    batch = card.messaging.new_message("can", size=int(fault != "empty"), valid=fault != "invalid_batch", logMonoTime=next_ns)
    if fault != "empty":
      frame = batch.can[0]
      frame.address = 0x100 if fault in ("withdraw", "orphan_tag") else 0x124
      frame.src = 1 if fault == "wrong_bus" else 2
      data = bytearray(8)
      data[1] = 16 if fault == "factory" else int(fault == "counter")
      data[0] = subaru_checksum(0x124, None, data) ^ int(fault == "checksum")
      frame.dat = bytes(data)
    if fault not in ("missing_tag", "withdraw", "empty"):
      batch.wrxSkippedCameraMonoTime = origin + int(fault == "wrong_origin")
    if fault == "conflict":
      batch.wrxSelectedCameraMonoTime = origin
    read_can = MagicMock(return_value=[batch.to_bytes()] * (2 if fault == "duplicate" else 1))
    with patch.object(card.messaging, "sub_sock", side_effect=[MagicMock(), MagicMock(), MagicMock()]), patch.object(card.messaging, "Poller"):
      gate = card.WrxConfirmation(MagicMock())
    gate.cc.receive.return_value = gate.dm.receive.return_value = None
    gate.receipts.receive.side_effect = [None, self.receipt(origin), None]
    gate.begin(origin + 10_000_000)
    control = card.messaging.new_message("carControl", valid=True, logMonoTime=origin + 14_000_000)
    control.wrxControlStateMonoTime = gate.state_ns
    control.carControl.latActive = fault != "veto"
    dm = card.messaging.new_message("driverMonitoringState", valid=True, logMonoTime=origin + 16_000_000)
    dm.driverMonitoringState.lockout = fault == "dm"
    gate.cc.receive.side_effect = [control.to_bytes() if fault != "missing_vote" else None, None]
    gate.dm.receive.side_effect = [dm.to_bytes(), None]
    gate.poller.poll.side_effect = [fault != "skip_after_sleep", True]
    observed = origin + (19_050_000 if fault == "skip_after_sleep" else 18_970_000)
    published = origin + (20_000_000 if fault == "late" else 19_120_000)
    with (patch.object(card.time, "CLOCK_BOOTTIME", 7, create=True),
          patch.object(card.time, "clock_gettime_ns", side_effect=[origin + 12_000_000, observed, published], create=True),
          patch.object(card.time, "monotonic_ns", return_value=observed)):
      result = gate.check(stage, origin + 11_000_000, origin + 8_000_000, False, read_can)
      self.assertIsNone(gate.check(stage, origin + 11_000_000, origin + 8_000_000, False, read_can))
    if fault not in ("skip", "skip_after_sleep", "withdraw"):
      self.assertIsNone(result)
      return
    read_can.assert_called_once()
    with log.Event.from_bytes(result) as event:
      cmd = event.wrxCommand
      self.assertTrue(event.valid)
      self.assertEqual((event.logMonoTime, len(event.sendcan), cmd.cameraMonoTime, cmd.confirmMonoTime), (published, 0, origin, 0))
      if fault == "withdraw":
        self.assertEqual((cmd.skipMonoTime, cmd.decisionMonoTime, bytes(cmd.data)), (0, observed, b"\x25" + bytes(7)))
      else:
        self.assertEqual((cmd.skipMonoTime, cmd.decisionMonoTime, len(cmd.data)), (next_ns, origin + 11_000_000, 0))

  def test_final_vote(self):
    for fault in ("clean", "fresh_dm", "fraction", "late_fraction", "no_vote", "invalid", "stale", "future", "wrong_state", "no_state", "lat", "long",
                  "cancel", "mode", "nan", "escalation", "stale_dm", "dm_invalid", "dm_future", "dm_old", "lockout",
                  "alwaysOnLockout", "noResponseForceDecel", "more_dm", "more_cc", "can", "late_can", "early", "late",
                  "oversleep", "before_stage", "backlog", "withdrawn", "reused"):
      with self.subTest(fault=fault):
        self._final_vote(fault)

  def test_overlapping_driver_monitor_reads(self):
    for case in ("same", "unseen", "changed", "old", "late", "invalid", "lockout", "alwaysOnLockout", "noResponseForceDecel", "extra"):
      with self.subTest(case=case):
        self._final_vote("overlap_" + case)

  def _final_vote(self, fault):
    # Exercise the controller, independent approval readers and sidecar.
    # Give each clock its own origin, as on a host that has suspended.
    origin, mono = 42_000_000_000, 5_000_000_000
    daemon, cs, cc = self.camera_session(origin)
    self.decision(daemon, cs, cc, mono, clocks=(origin + 1_000_000, origin + 1_100_000))
    with patch.object(card.messaging, "sub_sock", side_effect=[MagicMock(), MagicMock(), MagicMock()]), patch.object(card.messaging, "Poller"):
      gate = daemon.wrx_confirmation = card.WrxConfirmation(MagicMock())
    gate.poller.poll.side_effect = [fault == "can", fault == "late_can"]
    gate.cc.receive.return_value = b"previous" if fault == "backlog" else None
    gate.dm.receive.return_value = None
    state_ns = mono + 9_000_000
    gate.receipts.receive.side_effect = [None, self.receipt(origin), None]
    gate.begin(state_ns)
    _, proposal = self.decision(daemon, cs, cc, mono + 10_000_000, clocks=(origin + 11_000_000, origin + 11_100_000))
    stage = gate.pending
    self.assertEqual(stage, daemon.pm.send.call_args.args[1])
    if fault == "withdrawn":
      cc.latActive = False
      self.decision(daemon, cs, cc, mono + 12_000_000, clocks=(origin + 13_000_000, origin + 13_100_000))
      self.assertIsNone(gate.pending)
      stage = daemon.pm.send.call_args.args[1]
    if fault == "reused":
      with log.Event.from_bytes(stage) as event:
        old = event.as_builder()
        old.wrxCommand.confirmMonoTime = origin + 19_000_000
        stage = old.to_bytes()

    stamp = mono + {"stale": 10_000_000, "future": 19_000_000}.get(fault, 14_000_000)
    control = card.messaging.new_message("carControl", valid=fault != "invalid", logMonoTime=stamp)
    control.wrxControlStateMonoTime = 0 if fault == "no_state" else state_ns + int(fault == "wrong_state")
    command = control.carControl
    command.latActive = fault != "lat"
    command.longActive = fault == "long"
    command.cruiseControl.cancel = fault == "cancel"
    command.enabled = fault == "mode"
    command.driverMonitoringEscalation = fault == "escalation"
    command.actuators.steeringAngleDeg = float('nan') if fault == "nan" else 2.
    dm = card.messaging.new_message("driverMonitoringState", valid=fault != "dm_invalid", logMonoTime=mono + 15_000_000)
    if fault in ("lockout", "alwaysOnLockout", "noResponseForceDecel"):
      setattr(dm.driverMonitoringState, fault, True)
    if fault in ("dm_future", "dm_old"):
      dm.logMonoTime = mono + 22_000_000 if fault == "dm_future" else mono
    gate.cc.receive.side_effect = [None if fault == "no_vote" else control.to_bytes(), b"extra" if fault == "more_cc" else None]
    gate.dm.receive.side_effect = [None if fault in ("clean", "stale_dm") else dm.to_bytes(), b"extra" if fault == "more_dm" else None]
    last_dm = mono - 150_000_000 if fault == "stale_dm" else mono + 8_000_000
    staged_dm = None
    if fault.startswith("overlap_"):
      case = fault.removeprefix("overlap_")
      last_dm = {"old": state_ns, "late": daemon.wrx_control_after_ns + 1}.get(case, mono + 9_500_000)
      sample = card.messaging.new_message("driverMonitoringState", valid=case != "invalid", logMonoTime=last_dm)
      if case in ("lockout", "alwaysOnLockout", "noResponseForceDecel"):
        setattr(sample.driverMonitoringState, case, True)
      if case != "unseen":
        staged_dm = card.messaging.log_from_bytes(sample.to_bytes()).driverMonitoringState
      other = sample.as_reader().as_builder()
      if case == "changed":
        other.driverMonitoringState.lockoutCount = 1
      gate.dm.receive.side_effect = [other.to_bytes(), b"extra" if case == "extra" else None]
    times = [origin + (10_000_000 if fault == "before_stage" else 12_000_000),
             origin + {"early": 18_999_999, "late": 20_000_000}.get(fault, 19_150_000),
             origin + (20_000_000 if fault == "oversleep" else 19_210_000)]
    fractional = fault in ("fraction", "late_fraction")
    if fractional:
      times = [origin + 12_250_000, origin + 18_300_000, origin + (20_000_000 if fault == "late_fraction" else 19_150_000), times[-1]]
    with (patch.object(card.time, "sleep") as sleep, patch.object(card.time, "CLOCK_BOOTTIME", 7, create=True),
          patch.object(card.time, "clock_gettime_ns", side_effect=times, create=True),
          patch.object(card.time, "monotonic_ns", return_value=mono + 18_150_000)):
      payload = gate.check(stage, daemon.wrx_control_after_ns, last_dm, cc.enabled, staged_dm=staged_dm)
      self.assertIsNone(gate.check(stage, daemon.wrx_control_after_ns, last_dm, cc.enabled))
    if fractional:
      sleep.assert_called_once()
      self.assertAlmostEqual(sleep.call_args.args[0], 0.0007)
    else:
      sleep.assert_not_called()
    if fault in ("clean", "fresh_dm", "fraction", "overlap_same"):
      with log.Event.from_bytes(payload) as result:
        self.assertTrue(result.valid)
        self.assertEqual(len(result.sendcan), 0)
        cmd = result.wrxCommand
        self.assertEqual((cmd.cameraMonoTime, cmd.decisionMonoTime, bytes(cmd.data)), proposal)
        self.assertEqual(result.wrxControlStateMonoTime, state_ns)
        self.assertEqual((cmd.confirmMonoTime, result.logMonoTime), tuple(times[-2:]))
    else:
      self.assertIsNone(payload)

  def test_receipt_relative_commit(self):
    # A 5 ms lag makes a K+19 ms vote impossible. The board witness,
    # not the scheduled wakeup, establishes the final millisecond.
    k = 42_000_000_000
    for fault in ("clean", "drain", "drain_veto", "missing", "stage_backlog", "old_stage", "bad_stage_age", "delayed_stage", "lost_confirm", "repeated",
                  "wrong_camera", "expiring_dm",
                  "wrong_decision", "early_board", "expired_board", "future_reply", "reversed", "duplicate", "other_confirm", "control", "dm", "can", "late"):
      with self.subTest(fault=fault):
        daemon, cs, cc = self.camera_session(k)
        self.decision(daemon, cs, cc, k + 1_000_000)
        self.decision(daemon, cs, cc, k + 11_000_000)
        stage = daemon.pm.send.call_args.args[1]
        with (patch.object(card.messaging, "sub_sock", side_effect=[MagicMock(), MagicMock(), MagicMock()]),
              patch.object(card.messaging, "Poller", side_effect=[MagicMock(), MagicMock()])):
          gate = card.WrxConfirmation(MagicMock())
        confirm = k + 14_100_000
        control = card.messaging.new_message("carControl", valid=True, logMonoTime=k + 13_700_000)
        control.carControl.latActive = True
        control.wrxControlStateMonoTime = k + 10_000_000
        r1 = self.receipt(k, age=9999 if fault == "bad_stage_age" else 16_500, cameraMonoTime=k - int(fault == "old_stage"),
                          spiStartNs=k + (10_500_000 if fault == "delayed_stage" else 11_350_000))
        r2 = self.receipt(k, confirm, age={"early_board": 18_999, "expired_board": 20_000}.get(fault, 19_300),
                          cameraMonoTime=k + int(fault == "wrong_camera"), decisionMonoTime=k + 11_000_000 + int(fault == "wrong_decision"),
                          spiStartNs=confirm + (220_000 if fault == "reversed" else 50_000))
        if fault == "other_confirm":
          r2 = self.receipt(k, confirm + 1)
        if fault == "repeated":
          r2 = r1
        gate.poller.poll.side_effect = [False, False, fault == "can"]
        gate.receipt_poller.poll.return_value = False
        gate.cc.receive.side_effect = [None, control.to_bytes(), None, b"veto" if fault == "control" else None]
        gate.dm.receive.side_effect = [None, None, None, b"veto" if fault == "dm" else None]
        gate.receipts.receive.side_effect = [None, None if fault == "missing" else r1, r1 if fault == "stage_backlog" else None,
                                             None if fault == "lost_confirm" else r2, r2 if fault == "duplicate" else None]
        gate.begin(control.wrxControlStateMonoTime)
        commit = confirm + {"future_reply": 190_000, "late": 1_000_000}.get(fault, 300_000)
        with (patch.object(card.time, "CLOCK_BOOTTIME", 7, create=True),
              patch.object(card.time, "clock_gettime_ns", side_effect=[k + 12_000_000, confirm, confirm + 20_000, commit], create=True),
              patch.object(card.time, "monotonic_ns", return_value=k + 14_100_000)):
          # Production drains without a zero-duration poll. Also retain
          # the polling path for callers without a raw CAN buffer.
          read_can = MagicMock(side_effect=[[], [b"veto"] if fault == "drain_veto" else []]) if fault.startswith("drain") else None
          dm_ns = confirm - 149_000_000 if fault == "expiring_dm" else k + 8_000_000
          first = gate.check(stage, k + 11_000_000, dm_ns, False, read_can)
          if fault in ("missing", "stage_backlog", "old_stage", "bad_stage_age", "delayed_stage"):
            self.assertIsNone(first)
          else:
            self.assertIsNotNone(first)
            gate.poller.poll.assert_any_call(2)
          final = gate.commit(read_can)
          self.assertIsNone(gate.commit(read_can))
          if read_can is not None:
            self.assertEqual(read_can.call_count, 2)
            gate.poller.poll.assert_called_once_with(2)
        if fault not in ("clean", "drain"):
          self.assertIsNone(final)
        else:
          with log.Event.from_bytes(first) as provisional, log.Event.from_bytes(final) as vote:
            self.assertEqual(provisional.wrxCommand.receiptEndNs, k + 11_500_000)
            self.assertEqual(provisional.wrxCommand.commitMonoTime, 0)
            self.assertEqual(vote.wrxCommand.receiptEndNs, confirm + 200_000)
            self.assertEqual(vote.wrxCommand.confirmMonoTime, confirm)
            self.assertEqual(vote.wrxCommand.commitMonoTime, commit)
            self.assertEqual(vote.wrxCommand.data, provisional.wrxCommand.data)
            self.assertEqual(vote.wrxControlStateMonoTime, control.wrxControlStateMonoTime)
            self.assertEqual(provisional.wrxControlStateMonoTime, control.wrxControlStateMonoTime)

  def test_commit_veto_preserves_can_batch(self):
    daemon = self.candidate_daemon()
    daemon.can_sock = MagicMock()
    daemon.can_log_mono_time = 42_000_000_000
    daemon.CC_prev = structs.CarControl()
    gate = daemon.wrx_confirmation = MagicMock()
    gate.pending = b"stage"
    gate.check.return_value = b"preliminary"
    gate.provisional = object()
    packets = [b"first", b"second"]

    def veto(read_can):
      self.assertEqual(read_can(), packets)
      return None

    gate.commit.side_effect = veto
    # Stop at the regular decoder. The veto must retire the proposal,
    # preserving all received bytes in order without waiting or rereading.
    with (patch.object(card.messaging, "drain_sock_raw", return_value=packets) as drain,
          patch.object(card, "can_capnp_to_list", side_effect=StopIteration) as decode,
          patch.object(daemon, "_retire_wrx") as retire, self.assertRaises(StopIteration)):
      daemon.state_update()
    drain.assert_called_once_with(daemon.can_sock)
    decode.assert_called_once_with(packets, skip_invalid=True)
    gate.poller.poll.assert_not_called()
    retire.assert_called_once_with()
    daemon.pm.send.assert_called_once_with("sendcan", b"preliminary")

  def test_candidate_withdrawal_preserves_origin_even_on_invalid_input(self):
    origin = 42_000_000_000
    for veto in ("disabled", "bad_can", "can_timeout", "no_control", "stale_dm", "lockout"):
      with self.subTest(veto=veto):
        daemon, cs, cc = self.camera_session(origin)
        self.assertEqual(self.decision(daemon, cs, cc, origin + 1_000_000), (True, None))
        valid, cmd = self.decision(daemon, cs, cc, origin + 11_000_000)
        self.assertTrue(valid)
        self.assertEqual(cmd[:2], (origin, origin + 11_000_000))
        self.assertEqual(cmd[2][1], 0x10)  # counter 15 wraps to 0
        self.assertEqual(cmd[2][0], subaru_checksum(0x124, None, bytearray(cmd[2])))

        cc.latActive = veto != "disabled"
        cs.canValid = veto != "bad_can"
        cs.canTimeout = veto == "can_timeout"
        daemon.sm.updated["carControl"] = veto != "no_control"
        daemon.wrx_monitor["driverMonitoringState"].lockout = veto == "lockout"
        dm = origin - 150_000_000 if veto == "stale_dm" else None
        valid, cmd = self.decision(daemon, cs, cc, origin + 13_000_000, dm=dm)
        self.assertEqual(valid, veto == "disabled")
        self.assertEqual(cmd, (origin, origin + 13_000_000, b"\x25" + bytes(7)))
        self.assertIsNone(self.decision(daemon, cs, cc, origin + 14_000_000)[1])

  def test_wrx_state_reply_order(self):
    # The carState send may wake controlsd before card gets another cycle.
    # A prompt reply must follow this decision, including on the first
    # eligible tick. Never advance the clock to stage an early proposal.
    for offset, veto, initialized in ((9_999_999, False, True), (10_000_000, False, True), (11_000_000, True, True), (11_000_000, False, False)):
      with self.subTest(offset=offset, veto=veto, initialized=initialized):
        self._check_wrx_reply_order(offset, veto, initialized)

  def _check_wrx_reply_order(self, offset, veto, initialized):
    origin = 42_000_000_000
    daemon, cs, cc = self.camera_session(origin)
    self.decision(daemon, cs, cc, origin + 1_000_000)
    daemon.pm.send.reset_mock()
    daemon.sm.frame, daemon.rk, daemon.can_rcv_cum_timeout_counter = 1, MagicMock(remaining=0.), 0
    daemon.sm.seen = {"onroadEvents": initialized}
    daemon.sm.__getitem__.side_effect = {"onroadEvents": [], "carControl": cc, "carControlSP": custom.CarControlSP.new_message()}.__getitem__
    daemon.sm.logMonoTime = {"carControl": origin + 8_000_000, "carControlSP": origin + 8_100_000}
    daemon.wrx_monitor.logMonoTime = {"driverMonitoringState": origin + 7_000_000}
    daemon.wrx_monitor["driverMonitoringState"].lockout = veto
    gate = daemon.wrx_confirmation = MagicMock()
    gate.pending = None
    order = []
    gate.begin.side_effect = lambda stamp: order.append("begin")

    def send(name, msg):
      order.append(name)
      if name == "carState":
        gate.begin.assert_called_once_with(msg.logMonoTime)
        self.assertEqual(msg.carState.blockPcmEnable, veto)
        if initialized:
          self.assertEqual(daemon.wrx_control_after_ns, origin + 9_000_000)
      if name == "sendcan":
        with log.Event.from_bytes(msg) as event:
          if not initialized:
            self.assertFalse(event.valid)
            self.assertFalse(event.wrxCommand.data)
          elif not veto and offset == 10_000_000:
            self.assertTrue(event.valid)
            self.assertEqual(event.wrxCommand.decisionMonoTime, origin + offset)
            self.assertEqual(gate.pending, msg)
          else:
            self.assertFalse(event._has("wrxCommand"))
            self.assertIsNone(gate.pending)

    daemon.pm.send.side_effect = send
    with (patch.object(daemon, "state_update", return_value=(cs, custom.CarStateSP.new_message(), None)),
          patch.object(card, "REPLAY", False), patch.object(card.time, "monotonic", return_value=(origin + 9_000_000) / 1e9),
          patch.object(card.time, "CLOCK_BOOTTIME", 7, create=True), patch.object(card.time, "clock_gettime_ns", return_value=origin + offset, create=True)):
      daemon.step()
    expected = ["sendcan", "carState", "carStateSP"] if initialized else ["carState", "carStateSP", "sendcan"]
    self.assertEqual(order, ["carOutput", "begin", *expected])
    if initialized:
      self.assertEqual(daemon.CC_prev.latActive, not veto)

  def test_candidate_frozen_decision_and_expiry(self):
    origin = 42_000_000_000
    for decision, publication, result in ((9_999_999, 10_000_000, "idle"), (10_000_000, 11_000_000, "proposal"),
                                           (19_999_999, 19_999_999, "proposal"), (20_000_000, 20_000_000, "idle"),
                                           (11_000_000, 20_000_000, "retire"), (11_000_000, 10_999_999, "retire")):
      with self.subTest(decision=decision, publication=publication):
        daemon, cs, cc = self.camera_session(origin)
        first = (origin + 1_000_000, origin + 1_200_000)
        self.assertEqual(self.decision(daemon, cs, cc, 1_000_000_000, clocks=first), (True, None))
        valid, cmd = self.decision(daemon, cs, cc, 1_010_000_000, clocks=(origin + decision, origin + publication))
        self.assertEqual(valid, result != "retire")
        if result == "proposal":
          self.assertEqual(cmd[:2], (origin, origin + decision))
          self.assertEqual(len(cmd[2]), 8)
        elif result == "idle":
          self.assertIsNone(cmd)
        else:
          self.assertEqual(cmd, (0, 0, b""))

  def test_candidate_lost_controller_retires_pending_session(self):
    origin = 42_000_000_000
    for fault in ("decoder", "controller", "initialization"):
      with self.subTest(fault=fault):
        daemon, cs, cc = self.camera_session(origin)
        self.assertEqual(self.decision(daemon, cs, cc, origin + 1_000_000), (True, None))
        valid, cmd = self.decision(daemon, cs, cc, origin + 11_000_000)
        self.assertTrue(valid and cmd[2][1] & 0x10)
        daemon.pm.send.reset_mock()
        if fault == "initialization":
          daemon.sm.seen = {"onroadEvents": False}
          with (patch.object(daemon, "state_update", return_value=(cs, None, None)), patch.object(daemon, "state_publish"),
                patch.object(card, "REPLAY", True)):
            daemon.step()
          with log.Event.from_bytes(daemon.pm.send.call_args.args[1]) as event:
            self.assertFalse(event.valid)
            self.assertTrue(event._has("wrxCommand"))
            self.assertEqual((len(event.sendcan), len(event.wrxCommand.data)), (0, 0))
        else:
          if fault == "controller":
            daemon.CI.CC.wrx = None
          else:
            daemon.CI.CS.wrx_candidate = False
          self.assertEqual(self.decision(daemon, cs, cc, origin + 12_000_000), (False, (0, 0, b"")))
        daemon.pm.send.assert_called_once()

  def test_candidate_malformed_sends_retire_without_raw_output(self):
    origin = 42_000_000_000
    for fault in ("batch", "address", "bus", "length", "checksum", "layout", "counter", "origin", "tuple"):
      with self.subTest(fault=fault):
        daemon, cs, cc = self.camera_session(origin)
        self.assertEqual(self.decision(daemon, cs, cc, origin + 1_000_000), (True, None))

        def corrupt(*args, reason=fault, original=daemon.CI.apply, controller=daemon.CI.CC.wrx):
          actuators, sends = original(*args)
          (addr, payload, bus), = sends
          data = bytearray(payload)
          if reason == "layout":
            data[3] = 1
          elif reason == "counter":
            data[1] ^= 1
          elif reason == "origin":
            controller.last_camera += 1
          data[0] = subaru_checksum(addr, None, data) ^ int(reason == "checksum")
          bad = (0x122 if reason == "address" else addr, bytes(data[:7] if reason == "length" else data), 2 if reason == "bus" else bus)
          return actuators, [bad[:2] if reason == "tuple" else bad] * (2 if reason == "batch" else 1)

        with patch.object(daemon.CI, "apply", side_effect=corrupt):
          self.assertEqual(self.decision(daemon, cs, cc, origin + 11_000_000), (False, (0, 0, b"")))

  def test_normal_car_keeps_ordinary_sendcan(self):
    daemon = self.candidate_daemon()
    daemon.CP = structs.CarParams(carFingerprint=CAR.SUBARU_FORESTER)
    daemon.wrx_monitor = None
    daemon.CI = MagicMock()
    daemon.CI.apply.return_value = structs.CarControl.Actuators(steeringAngleDeg=1.5), [(0x122, b"ordinary", 0)]
    with patch.object(card, "REPLAY", False):
      daemon.controls_update(structs.CarState(canValid=True), structs.CarControl(), structs.CarControlSP())
    self.assertEqual(daemon.last_actuators_output.steeringAngleDeg, 1.5)
    with log.Event.from_bytes(daemon.pm.send.call_args.args[1]) as event:
      self.assertTrue(event.valid)
      self.assertFalse(event._has("wrxCommand"))
      self.assertEqual([(m.address, bytes(m.dat), m.src) for m in event.sendcan], [(0x122, b"ordinary", 0)])

  def test_candidate_monitoring_block_is_published(self):
    daemon = self.candidate_daemon()
    daemon.sm.frame = 1
    daemon.rk = MagicMock(remaining=0.)
    daemon.can_rcv_cum_timeout_counter = 0
    daemon.last_actuators_output = structs.CarControl.Actuators()
    cs = structs.CarState(canValid=True)
    for veto, cancel in ((False, False), (True, False), (True, True), (False, True)):
      daemon.wrx_monitor_blocked = veto
      cs.blockPcmEnable = cancel
      daemon.state_publish(cs, custom.CarStateSP.new_message(), None)
      sent = dict(call.args for call in daemon.pm.send.call_args_list)
      self.assertEqual(sent["carState"].carState.blockPcmEnable, veto or cancel)
      self.assertEqual(cs.blockPcmEnable, cancel)

  def test_shadow_never_drives_controls(self):
    # Exercise the ordinary card publisher, even with downstream controls
    # initialized and the observer reporting a positive candidate.
    car = card.Car.__new__(card.Car)
    car.wrx_confirmation = None
    car.CP = structs.CarParams(carFingerprint=CAR.SUBARU_WRX_2024, passive=True, dashcamOnly=True)
    car.wrx_monitor = None
    car.CI = MagicMock()
    car.CI.wrx_switch.outcome = CruiseOutcome.MAIN_ON_RELEASE
    car.CI.update.return_value = (structs.CarState(canValid=True), structs.CarStateSP())
    car.RI = MagicMock()
    car.RI.update.return_value = None
    car.can_sock, car.pm, car.sm, car.rk = MagicMock(), MagicMock(), MagicMock(), MagicMock()
    car.sm.frame, car.rk.remaining = 1, 0.
    car.sm.__getitem__.side_effect = {'carControl': structs.CarControl(), 'longitudinalPlanSP': None, 'onroadEvents': []}.__getitem__
    car.sm.seen = {'onroadEvents': True}
    car.sm.all_checks.return_value = True
    car.can_rcv_cum_timeout_counter = 0
    car.v_cruise_helper = MagicMock()
    car.v_cruise_helper.v_cruise_kph = car.v_cruise_helper.v_cruise_cluster_kph = 0
    car.is_metric = True
    car.last_actuators_output = structs.CarControl.Actuators()
    car.wrx_shadow = MagicMock()
    car.wrx_shadow.observe.return_value = custom.CarStateSP.WrxShadow.new_message(version=3, candidate=True, probeBatchTime=100)
    can = can_list_to_can_capnp([(0x22c, bytes(8), 1)])
    with patch.object(card.messaging, 'drain_sock_raw', return_value=[can]):
      car.step()
      self.assertTrue(car.initialized_prev)
      self.assertEqual(car.wrx_shadow.observe.call_args.kwargs["can_list"], can_capnp_to_list([can]))
      sent = dict(call.args for call in car.pm.send.call_args_list)
      self.assertEqual(set(sent), {'carState', 'carStateSP', 'carOutput'})
      with log.Event.from_bytes(sent['carStateSP'].to_bytes()) as e:
        self.assertTrue(e.valid and e.carStateSP.wrxShadow.candidate)
        self.assertEqual(e.carStateSP.wrxShadow.probeBatchTime, 100)
      self.assertTrue(car.CP.passive and car.CP.dashcamOnly)
      car.pm.reset_mock()
      car.wrx_shadow.observe.side_effect = ValueError('missing sample')
      with patch.object(card.cloudlog, 'exception'):
        car.step()
      self.assertIsNone(car.wrx_shadow)
      sent = dict(call.args for call in car.pm.send.call_args_list)
      self.assertEqual(set(sent), {'carState', 'carStateSP', 'carOutput'})
      self.assertFalse(sent['carStateSP'].carStateSP._has('wrxShadow'))
    car.CI.apply.assert_not_called()
    car.CI.init.assert_not_called()

  def test_partial_panda_receive(self):
    good = can_list_to_can_capnp([(0x13c, bytes(8), 1)])
    bad = can_list_to_can_capnp([(0x22c, bytes(8), 1)], valid=False)
    self.assertEqual(len(can_capnp_to_list([bad, good])), 2)

    for envelopes in ([bad], [bad, good], [good, bad], [good]):
      with self.subTest(count=len(envelopes), valid_first=envelopes[0] == good):
        car = MagicMock()
        car.wrx_shadow = None
        car.wrx_confirmation = None
        car.CP.carFingerprint = CAR.SUBARU_WRX_2024
        car.CI.update.return_value = (structs.CarState(canValid=True), structs.CarStateSP())
        car.can_rcv_cum_timeout_counter = 0
        car.v_cruise_helper.v_cruise_kph = car.v_cruise_helper.v_cruise_cluster_kph = 0
        car.sm['carControl'].enabled = False
        with patch.object(card.messaging, "drain_sock_raw", return_value=envelopes), patch.object(card, "REPLAY", True):
          cs, _, _ = card.Car.state_update(car)

        expected = can_capnp_to_list([good]) if good in envelopes else []
        car.CI.update.assert_called_once_with(expected)
        car.RI.update.assert_called_once_with(expected)
        self.assertEqual(cs.canValid, bad not in envelopes)
        self.assertEqual(car.can_rcv_cum_timeout_counter, int(not expected))
        if expected:
          self.assertEqual(car.can_log_mono_time, expected[0][0])
