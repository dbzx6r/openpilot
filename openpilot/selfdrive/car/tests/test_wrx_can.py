import unittest
from unittest.mock import MagicMock, patch

from opendbc.car import structs
from opendbc.car.subaru.values import CAR
from opendbc.car.subaru.wrx_cruise import CruiseOutcome
from opendbc.safety.tests.test_wrx_candidate import candidate_interface
from openpilot.cereal import custom, log
from openpilot.selfdrive.car import card
from openpilot.selfdrive.pandad import can_capnp_to_list, can_list_to_can_capnp


class TestWrxCan(unittest.TestCase):
  def test_candidate_startup_respects_system_toggle(self):
    for enabled in (True, False):
      ci = candidate_interface()
      params = MagicMock()
      params.get_bool.side_effect = lambda k, on=enabled: k == "Mads" or (on and k == "OpenpilotEnabledToggle")
      params.get.side_effect = lambda k, **kw: 0 if k == "MadsSteeringMode" else None
      with patch.object(card.messaging, "sub_sock"), patch.object(card.messaging, "PubMaster"), patch.object(card.messaging, "SubMaster"), \
           patch.object(card, "Params", return_value=params), patch.object(card, "Ratekeeper"), patch.object(card, "VCruiseHelper"):
        daemon = card.Car(ci, MagicMock())
      self.assertEqual(daemon.CP.passive, not enabled)
      self.assertFalse(daemon.CP.openpilotLongitudinalControl)
      self.assertEqual(str(daemon.CP.safetyConfigs[0].safetyModel), "subaru" if enabled else "noOutput")
      self.assertIsNone(daemon.wrx_shadow)
      self.assertEqual(daemon.wrx_monitor is not None, enabled)
      self.assertFalse(daemon.wrx_monitor_blocked)
      self.assertEqual(daemon.wrx_control_after_ns, 0)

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
    daemon.wrx_control_after_ns = 0
    daemon.wrx_monitor_blocked = False
    return daemon

  def test_candidate_command_clock_and_expiry(self):
    daemon = self.candidate_daemon()
    daemon.CI = MagicMock()
    daemon.CI.apply.return_value = structs.CarControl.Actuators(), []
    daemon.can_log_mono_time = 42_000_000_000
    cc = structs.CarControl(latActive=True)
    with patch.object(card.time, "monotonic", return_value=1.), patch.object(card.time, "CLOCK_BOOTTIME", 7, create=True), \
         patch.object(card.time, "clock_gettime_ns", return_value=3_000_000_000, create=True):
      for replay, valid, stamp, expected in ((False, True, 990_000_000, True), (False, False, 990_000_000, False),
                                             (False, True, 800_000_000, False), (False, True, 1_000_000_001, False),
                                             (True, True, 42_000_000_000, True)):
        with patch.object(card, "REPLAY", replay):
          daemon.wrx_control_after_ns = 0
          daemon.wrx_monitor.logMonoTime = {"driverMonitoringState": daemon.can_log_mono_time if replay else 990_000_000}
          daemon.sm.logMonoTime = {"carControl": stamp}
          daemon.controls_update(structs.CarState(canValid=valid), cc, structs.CarControlSP())
          request, _, now = daemon.CI.apply.call_args.args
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
        return [bytes(m.dat) for m in e.sendcan]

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
