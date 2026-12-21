"""WRX alert selection with passive CAN inputs and no device or messaging sockets."""
import time
import unittest
from typing import cast
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD
from openpilot.sunnypilot.mads.helpers import MadsSteeringModeOnBrake
from openpilot.sunnypilot.mads.tests import test_wrx_mads


class TestWrxAlerts(unittest.TestCase):
  def test_sensor_alert_after_reverse_does_not_claim_calibration(self):
    events = test_wrx_mads.Events()
    events.add(test_wrx_mads.EventName.vehicleSensorsInvalid)
    et = test_wrx_mads.ET
    cs = car.CarState.new_message(gearShifter="neutral", vehicleSensorsInvalid=True, canValid=True, vEgoRaw=1.03)
    for fingerprint, transmission, wrx in (("SUBARU_WRX_2024", "manual", True), ("SUBARU_WRX_2024", "automatic", False),
                                           ("SUBARU_FORESTER", "manual", False)):
      with self.subTest(fingerprint=fingerprint, transmission=transmission):
        cp = car.CarParams.new_message(carFingerprint=fingerprint, transmissionType=transmission)
        permanent, refusal, disable = events.create_alerts([et.PERMANENT, et.NO_ENTRY, et.IMMEDIATE_DISABLE],
                                                           [cp, cs, MagicMock(), False, 0, log.LongitudinalPersonality.standard])
        text = "Gear or Direction Unverified" if wrx else "Vehicle Sensors Calibrating"
        self.assertEqual(permanent.alert_text_1, text)
        self.assertEqual(permanent.alert_text_2, "Manual Steering Required" if wrx else "Drive to Calibrate")
        self.assertIn(text, (refusal.alert_text_1, refusal.alert_text_2))
        self.assertIn("Vehicle Sensors Invalid", (disable.alert_text_1, disable.alert_text_2))

  def test_origin_times_across_suspend(self):
    # A two-second boot clock offset must not qualify the queued report
    # that predates main-on, or exclude the first genuinely new report.
    policy = test_wrx_mads.TestWrxMads()
    policy.setUp()
    sd = policy.sd
    sd.car_state_sock = object()
    sd.last_wrx_can_ns = 0
    sd.sm = MagicMock()
    sd.sm.__getitem__.side_effect = lambda key: [policy.panda] if key == "pandaStates" else MagicMock()
    cs = car.CarState.new_message(canValid=True, gearShifter="drive", vEgo=12.)
    cs.cruiseState.available = cs.cruiseState.enabled = True
    stamp = 1_000_000_000
    with patch("openpilot.selfdrive.selfdrived.selfdrived.messaging.recv_one", create=True) as recv, \
         patch("openpilot.selfdrive.selfdrived.selfdrived.REPLAY", False), \
         patch("time.monotonic_ns", return_value=stamp + 10_000_000), \
         patch("time.CLOCK_BOOTTIME", 7, create=True), \
         patch("time.clock_gettime_ns", return_value=3_010_000_000, create=True):
      recv.return_value = SimpleNamespace(valid=True, carState=cs.as_reader(), logMonoTime=stamp)
      self.assertTrue(SelfdriveD.data_sample(cast(SelfdriveD, sd)).canValid)
      self.assertEqual(sd.wrx_car_state_ns, 3_000_000_000)
      self.assertEqual(sd.wrx_source_ns, stamp)
      recv.return_value.valid = False
      SelfdriveD.data_sample(cast(SelfdriveD, sd))
      self.assertEqual(sd.wrx_source_ns, 0)
      sd.events.add(test_wrx_mads.EventName.pcmEnable)
      sd.sm.updated = {"pandaStates": True}
      sd.sm.all_checks.return_value = True
      policy.panda.controlsAllowed = True
      for report, lost in ((2_999_000_000, True), (3_001_000_000, False), (3_011_000_000, True)):
        sd.sm.logMonoTime = {"pandaStates": report}
        sd.sm.recv_time = {"pandaStates": time.monotonic()}
        self.assertEqual(policy.mads.wrx_base_permission_lost(), lost)
      sd.sm.logMonoTime = {"pandaStates": 2_800_000_000}
      self.assertFalse(policy.mads.wrx_panda_valid())
      for bad in (stamp - 200_000_000, stamp + 20_000_000):
        recv.return_value = SimpleNamespace(valid=True, carState=cs.as_reader(), logMonoTime=bad)
        self.assertFalse(SelfdriveD.data_sample(cast(SelfdriveD, sd)).canValid)
        self.assertEqual(sd.wrx_car_state_ns, 0)
        self.assertEqual(sd.wrx_source_ns, 0)

  def test_socket_silence_cannot_keep_last_sample_valid(self):
    # card increments canErrorCounter when it publishes cached data after
    # a CAN socket timeout. The carState socket can itself time out too.
    for missing in ("carState", "can"):
      with self.subTest(missing=missing):
        policy = test_wrx_mads.TestWrxMads()
        policy.setUp()
        sd = policy.sd
        sd.sm = MagicMock()
        sd.sm.__getitem__.side_effect = lambda key, ps=policy.panda: [ps] if key == "pandaStates" else MagicMock()
        sd.car_state_sock = object()
        sd.last_wrx_can_ns = 0
        with patch("openpilot.selfdrive.selfdrived.selfdrived.messaging.recv_one", create=True) as recv, \
             patch("openpilot.selfdrive.selfdrived.selfdrived.REPLAY", False), \
             patch("openpilot.selfdrive.selfdrived.selfdrived.time.monotonic_ns") as clock, \
             patch("time.clock_gettime_ns", side_effect=lambda _: clock.return_value, create=True):
          # Establish the paired main release before the socket outage.
          for i in range(-2, 14):
            clock.return_value = (1_000 + 20 * i) * 1_000_000
            silent = 3 <= i < 12
            cs = car.CarState.new_message(canValid=True, gearShifter="drive", vEgo=12.)
            cs.cruiseState.available = i >= -1
            cs.blockPcmEnable = i == -1
            if i == 0:
              cs.buttonEvents = [{"type": "mainCruise", "pressed": False}]
            cs.cruiseState.enabled = i >= 2
            cs.canErrorCounter = max(0, min(9, i - 2)) if missing == "can" else 0
            sample_msg = SimpleNamespace(valid=True, carState=cs.as_reader(), logMonoTime=clock.return_value)
            recv.return_value = None if silent and missing == "carState" else sample_msg
            sample = SelfdriveD.data_sample(cast(SelfdriveD, sd))
            self.assertEqual(sd.wrx_car_state_ns, 0 if silent else clock.return_value)
            self.assertEqual(sd.wrx_source_ns, 0 if silent else clock.return_value)
            self.assertEqual(sample.canTimeout, 10 <= i < 12, i)
            self.assertEqual(sample.canValid, not (10 <= i < 12), i)
            self.assertTrue(cs.canValid)
            self.assertEqual(policy.step(sample, car_ns=clock.return_value), 1 <= i < 10, i)
            self.assertEqual(sd.enabled, 2 <= i < 10, i)

  @staticmethod
  def alert_fixture():
    policy = test_wrx_mads.TestWrxMads()
    policy.setUp()
    policy.ci.CS.update(policy.ci.can_parsers)
    # Supply update_alerts with the policy fixture instead of opening
    # the real daemon's sockets in SelfdriveD.__init__.
    sd = cast(SelfdriveD, policy.sd)
    sd.mads = policy.mads
    sd.sm = MagicMock()
    sd.sm.__getitem__.side_effect = lambda key: [policy.panda] if key == "pandaStates" else MagicMock()
    sd.AM = AlertManager()
    sd.personality = log.LongitudinalPersonality.standard
    sd.is_metric = True
    return policy, sd

  def test_takeover_clears_only_when_steering_reengages(self):
    # The 1 s warning can otherwise return after the 200 ms chime. A
    # speed-only restart must keep it, even when ACC is active again.
    for mads, unified in ((False, False), (True, True), (True, False)):
      with self.subTest(mads=mads, unified=unified):
        policy, sd = self.alert_fixture()
        sd.mads.enabled_toggle = mads
        for frame in range(1, 54):
          sd.sm.frame = frame
          if frame == 15:
            sd.mads.unified_engagement_mode = unified
          _, batch = policy.wrx_sample(frame, main=frame >= 2, cancel=frame == 2, acc=4 <= frame <= 10 or frame >= 26,
                                       brake=False, camera=frame in (8, 52))
          cs, _ = policy.ci.update([(frame * 10_000_000, batch)])
          policy.step(cs)
          SelfdriveD.update_alerts(sd, cs)
          takeover = sd.AM.current_alert.alert_type == "manualSteeringRequired/userDisable"
          if frame in (8, 9, 52, 53):
            self.assertTrue(takeover, frame)
          elif 26 <= frame < 52:
            self.assertTrue(sd.active, frame)
            self.assertEqual(sd.mads.active, mads and unified, frame)
            self.assertEqual(takeover, mads and not unified, frame)

  def test_eyesight_takeover_during_independent_braking(self):
    # A selection can precede the first camera angle request. Neither
    # indicates that the rack has accepted a command from EyeSight.
    for selection, takeover in ((True, 5), (False, 5), (True, 6), (False, 6)):
      with self.subTest(selection=selection, takeover=takeover):
        policy, sd = self.alert_fixture()
        policy.set_brake_mode(MadsSteeringModeOnBrake.REMAIN_ACTIVE)
        for frame in range(1, 12):
          sd.sm.frame = frame
          _, batch = policy.wrx_sample(frame, main=frame >= 2, cancel=frame == 2, acc=frame == 4, brake=5 <= frame <= 8,
                                       selection=int(selection and frame == takeover), camera=not selection and frame == takeover)
          cs, _ = policy.ci.update([(frame * 10_000_000, batch)])
          policy.step(cs)
          SelfdriveD.update_alerts(sd, cs)
          self.assertEqual(sd.mads.active, 4 <= frame < takeover)
          if frame == takeover:
            self.assertFalse(sd.enabled)
            self.assertEqual(sd.AM.current_alert.alert_type, "manualSteeringRequired/userDisable")

  def test_eyesight_warning_outlasts_acc_drop(self):
    for mads in (False, True):
      for brake in (5, 6):
        with self.subTest(mads=mads, brake=brake):
          policy, sd = self.alert_fixture()
          sd.mads.enabled_toggle = mads
          for frame in range(1, 30):
            sd.sm.frame = frame
            _, batch = policy.wrx_sample(frame, main=frame >= 2, cancel=frame == 2, acc=4 <= frame < brake,
                                         brake=frame >= brake, camera=frame == 5)
            cs, _ = policy.ci.update([(frame * 10_000_000, batch)])
            policy.step(cs)
            SelfdriveD.update_alerts(sd, cs)
            if frame >= 5:
              self.assertEqual(sd.AM.current_alert.alert_type, "manualSteeringRequired/userDisable", frame)
              expected = "Factory Cruise Still Active" if frame < brake else "Automatic Lane Centering is OFF"
              self.assertEqual(sd.AM.current_alert.alert_text_1, expected, frame)

  def test_takeover_reports_current_cruise_state(self):
    # The alert can outlive ACC. A cached cruise bit on a missing CAN
    # sample must not be shown as a confirmed current speed-control state.
    for mads in (False, True):
      with self.subTest(mads=mads):
        policy, sd = self.alert_fixture()
        sd.mads.enabled_toggle = mads
        for frame in range(1, 12):
          sd.sm.frame = frame
          _, batch = policy.wrx_sample(frame, main=frame >= 2, cancel=frame == 2, acc=4 <= frame < 9,
                                       brake=False, camera=frame == 5)
          cs, _ = policy.ci.update([(frame * 10_000_000, batch)])
          policy.step(cs)
          if frame == 6:
            cs.canValid = False
          if frame == 7:
            cs.canTimeout = True
          SelfdriveD.update_alerts(sd, cs)
          if frame >= 5:
            alert = sd.AM.current_alert
            self.assertEqual(alert.alert_type, "manualSteeringRequired/userDisable", frame)
            self.assertEqual(alert.alert_text_2, "Manual Steering Required")
            expected = "Factory Cruise Still Active" if frame in (5, 8) else "Automatic Lane Centering is OFF"
            self.assertEqual(alert.alert_text_1, expected, frame)

  def test_eyesight_request_supersedes_engagement(self):
    # Four observed camera requests followed ACC activation by 40 or 50 ms,
    # while the 200 ms engagement sound was still selected.
    for delay, selection_first in ((4, False), (5, False), (25, False), (4, True)):
      with self.subTest(delay=delay, selection_first=selection_first):
        policy, sd = self.alert_fixture()
        takeover = 4 + delay
        for frame in range(1, takeover + 3):
          sd.sm.frame = frame
          _, batch = policy.wrx_sample(frame, main=frame >= 2, cancel=frame == 2, acc=frame >= 4, brake=False,
                                       selection=int(selection_first and frame >= takeover), camera=frame == takeover + int(selection_first))
          cs, _ = policy.ci.update([(frame * 10_000_000, batch)])
          cs.steerFaultPermanent = frame == takeover + 2
          policy.step(cs)
          SelfdriveD.update_alerts(sd, cs)
          if frame == 4:
            self.assertEqual(sd.AM.current_alert.alert_type, "pcmEnable/enable")
          elif frame in (takeover, takeover + 1):
            self.assertTrue(sd.enabled)
            self.assertFalse(policy.mads.active)
            self.assertEqual(sd.AM.current_alert.alert_type, "manualSteeringRequired/userDisable")
          elif frame == takeover + 2:
            self.assertEqual(sd.AM.current_alert.alert_type, "steerUnavailable/immediateDisable")
