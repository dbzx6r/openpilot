"""WRX lateral intent with independently timed carState and engagement messages."""
import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock

from opendbc.car import structs
from opendbc.car.subaru.values import CAR
from opendbc.car.subaru.wrx_cruise import CruiseOutcome
from opendbc.car.toyota.values import CAR as TOYOTA
from opendbc.safety.tests.libsafety import libsafety_py
from openpilot.sunnypilot.mads.helpers import MadsSteeringModeOnBrake
from openpilot.sunnypilot.mads.tests import test_wrx_mads
from openpilot.sunnypilot.selfdrive.controls.controlsd_ext import ControlsExt


class TestWrxLateral(unittest.TestCase):
  def setUp(self):
    # Only exercise the intent selector. No Params, subscription or CAN output.
    self.ctrl = ControlsExt.__new__(ControlsExt)
    self.ctrl.CP = structs.CarParams(carFingerprint=CAR.SUBARU_WRX_2024)
    self.ctrl.blinker_pause_lateral = MagicMock()
    self.ctrl.blinker_pause_lateral.update.return_value = False
    self.sm = MagicMock()
    self.base = SimpleNamespace(active=True)
    self.mads = SimpleNamespace(available=True, active=True)
    self.messages = {"selfdriveState": self.base, "selfdriveStateSP": SimpleNamespace(mads=self.mads)}
    self.sm.__getitem__.side_effect = self.messages.__getitem__

  def test_camera_veto_precedes_state_update(self):
    # A newer camera sample can arrive while both state messages still
    # indicate active steering. Selection and request need separate checks.
    for mads in (False, True):
      self.mads.available = mads
      for selected, request in ((True, False), (True, True), (False, True)):
        with self.subTest(mads=mads, selected=selected, request=request):
          cs = structs.CarState(canValid=True, gearShifter="drive", invalidLkasSetting=selected, stockLkas=request)
          cs.cruiseState.available = True
          self.messages["carState"] = cs
          self.assertFalse(self.ctrl.get_lat_active(self.sm))
          self.assertFalse(self.ctrl.lat_active)
    self.assertEqual(self.ctrl.blinker_pause_lateral.update.call_count, 6)

  def test_immediate_veto_precedes_state_update(self):
    # The car can report a takeover or invalid direction while both
    # selfdrive state messages still describe the previous good sample.
    for mads in (False, True):
      self.mads.available = mads
      for field, value in (("canValid", False), ("canTimeout", True), ("vehicleSensorsInvalid", True),
                           ("steeringDisengage", True), ("gearShifter", "reverse")):
        with self.subTest(mads=mads, field=field):
          cs = structs.CarState(canValid=True, gearShifter="drive", vEgo=12.)
          cs.cruiseState.available = True
          self.messages["carState"] = cs
          self.assertTrue(self.ctrl.get_lat_active(self.sm))
          setattr(cs, field, value)
          self.assertFalse(self.ctrl.get_lat_active(self.sm))
          self.assertFalse(self.ctrl.lat_active)

  def test_shift_and_steering_contact_are_not_takeover_requests(self):
    for gear in ("drive", "neutral", "unknown", "drive"):
      cs = structs.CarState(canValid=True, gearShifter=gear, vEgo=12., carNotReady=gear != "drive", steeringPressed=True)
      cs.cruiseState.available = True
      self.messages["carState"] = cs
      self.assertTrue(self.ctrl.get_lat_active(self.sm), gear)

  def test_standby_policy_intent_and_controller_output(self):
    # Decode the same switch frames on both sides, then sample an isolated
    # copy of sunnypilot's C MADS state at 10 Hz. Never assign a grant from
    # the expected result or modify the registered safety profile.
    lib = libsafety_py.libsafety
    for mode in (MadsSteeringModeOnBrake.DISENGAGE, MadsSteeringModeOnBrake.REMAIN_ACTIVE):
      for takeover in (False, True):
        with self.subTest(mode=mode, takeover=takeover):
          policy = test_wrx_mads.TestWrxMads()
          policy.setUp()
          policy.set_brake_mode(mode)
          policy.ci.CS.update(policy.ci.can_parsers)
          self.assertTrue(policy.ci.CP.dashcamOnly and policy.ci.CP.passive)
          fixture = libsafety_py.ffi.new("SafetyCopy *")
          monitor = libsafety_py.ffi.new("WrxCruiseMonitor *")
          lib.wrx_mads_init_mode(fixture, policy.sd.CP.alternativeExperience)
          selected = False
          report = 0
          for i in range(1, 13):
            # Main with the paired pulse, a normal brake hold, then main off.
            # ACC is never set and there is no separate LKAS button event.
            sample = policy.wrx_sample(i, main=2 <= i < 11, cancel=i in (2, 3, 11), brake=7 <= i <= 8)
            cs, _ = policy.ci.update([sample])
            self.assertTrue(cs.canValid and not cs.cruiseState.enabled)
            observed = []
            for addr, dat, bus in sample[1]:
              pkt = libsafety_py.make_CANPacket(addr, bus, dat)
              outcome = lib.wrx_observe_cruise_frame(monitor, pkt, sample[0] // 1000)
              if outcome:
                observed.append(CruiseOutcome(outcome))
            decoded = policy.ci.wrx_switch.outcome
            self.assertEqual(observed, [decoded] if decoded else [], i)
            self.assertTrue(monitor.previous_valid and not monitor.seen)
            selected = monitor.previous_main and (selected or CruiseOutcome.MAIN_ON_RELEASE in observed)
            # Simulate a takeover already held before the main request.
            # Releasing it with main still high must not enable steering.
            lib.wrx_mads_step(fixture, not cs.standstill, selected, monitor.previous_acc, cs.brakePressed, takeover and i <= 5)
            self.assertFalse(fixture.state.controls_allowed)
            policy.sd.sm.updated["pandaStates"] = i % 2 == 1
            if policy.sd.sm.updated["pandaStates"]:
              report = sample[0]
              policy.panda.controlsAllowedLateral = fixture.state.controls_allowed_lateral
            policy.sd.wrx_panda_now_ns = sample[0]
            policy.panda_age = (sample[0] - report) * 1e-9
            remain = mode == MadsSteeringModeOnBrake.REMAIN_ACTIVE
            self.mads.active = policy.step(cs, car_ns=sample[0], panda_ns=report)
            self.base.active = policy.sd.active
            self.messages["carState"] = cs
            self.assertFalse(self.base.active)
            self.assertEqual(self.mads.active, not takeover and 5 <= i < 11 and (i < 7 or remain), i)
            intent = self.ctrl.get_lat_active(self.sm)
            self.assertEqual(intent, self.mads.active and not cs.brakePressed, i)
            # controlsd uses the base engagement for CC.enabled even when
            # the MADS policy requests independent lateral control.
            cc = structs.CarControl(enabled=policy.sd.enabled, latActive=intent)
            self.assertFalse(cc.enabled or cc.longActive, i)
            self.assertEqual(policy.sd.sm["carControl"].latActive, cc.latActive, i)
            policy.sd.sm["carControl"] = cc
            cc.actuators.steeringAngleDeg = 1.
            applied, frames = policy.ci.apply(cc, structs.CarControlSP(), sample[0])
            self.assertFalse(frames, i)
            self.assertEqual(applied.steeringAngleDeg, 0., i)

  def test_driver_input_after_brake_veto(self):
    # Even with a retained simulated grant, an interrupted steering
    # request must pass the entry check again before it can resume.
    policy = test_wrx_mads.TestWrxMads()
    policy.setUp()
    policy.set_brake_mode(MadsSteeringModeOnBrake.REMAIN_ACTIVE)
    policy.ci.CS.update(policy.ci.can_parsers)
    for i in range(1, 12):
      sample = policy.wrx_sample(i, main=i >= 2, cancel=i in (2, 3), brake=i == 7, torque=100 if i == 8 else 0)
      cs, _ = policy.ci.update([sample])
      policy.panda.controlsAllowedLateral = i >= 4
      self.messages["carState"] = cs
      self.mads.active = policy.step(cs, car_ns=sample[0])
      self.assertFalse(policy.sd.enabled)
      self.assertEqual(self.mads.active, 5 <= i <= 7, i)
      self.assertEqual(self.ctrl.get_lat_active(self.sm), 5 <= i < 7, i)

  def test_cancel_precedes_acc_drop(self):
    # The switch pulse led the ACC fall by one 50 ms sample in the drive.
    # Leave both engagement messages active on purpose until the next tick.
    for mads in (False, True):
      self.mads.available = mads
      policy = test_wrx_mads.TestWrxMads()
      policy.setUp()
      policy.ci.CS.update(policy.ci.can_parsers)
      policy.mads.enabled_toggle = mads
      for i in range(1, 14):
        sample = policy.wrx_sample(i, main=i >= 2, brake=False, acc=4 <= i <= 7, cancel=i == 2 or 7 <= i < 10)
        cs, _ = policy.ci.update([sample])
        self.messages["carState"] = cs
        if i == 7:
          self.assertTrue(cs.cruiseState.enabled)
          self.assertTrue(cs.blockPcmEnable)
          self.assertFalse(cs.invalidLkasSetting or cs.stockLkas)
          self.assertTrue(self.mads.active if mads else self.base.active)
          self.assertFalse(self.ctrl.get_lat_active(self.sm))
        policy.step(cs)
        self.base.active = policy.sd.active
        self.mads.active = policy.mads.active
        self.assertEqual(self.ctrl.get_lat_active(self.sm), 4 <= i < 7, i)

  def test_camera_tail_and_driver_input(self):
    for mads in (False, True):
      policy = test_wrx_mads.TestWrxMads()
      policy.setUp()
      policy.ci.CS.update(policy.ci.can_parsers)
      policy.mads.enabled_toggle = self.mads.available = mads
      self.base.active = self.mads.active = False
      # Representative 50 Hz torque runs with the measured peak and length.
      # Compress the interval of steady selection. Keep the 20 ms lead and
      # the observed 811 ms between deselection and the first clear request.
      torques = [0] * 6 + [197] * 57 + [0] * 38 + [-179] * 85 + [0] * 2
      select = len(torques)
      clear = select + 3
      release = clear + 41
      for i in range(1, release + 6):
        torque = torques[i] if i < select else 0
        selection = 1 if i == select else 2 if select < i < clear else 0
        _, batch = policy.wrx_sample(i, main=i >= 2, cancel=i == 2, acc=4 <= i < release + 2 or i >= release + 4,
                                     brake=False, torque=torque, selection=selection, camera=select < i < release)
        ms = 20 * i if i < release else 20 * clear + 811 + 20 * (i - release)
        cs, _ = policy.ci.update([(ms * 1_000_000, batch)])
        self.messages["carState"] = cs
        self.assertEqual(cs.invalidLkasSetting, select <= i < clear)
        self.assertEqual(cs.stockLkas, select < i < release)
        self.assertEqual(cs.steeringTorque, torque)
        self.assertEqual(cs.steeringPressed, bool(torque))
        self.assertFalse(cs.steeringDisengage)
        if i == select:
          self.assertFalse(self.ctrl.get_lat_active(self.sm))  # previous active state
        policy.step(cs)
        self.base.active = policy.sd.active
        self.mads.active = policy.mads.active
        self.assertEqual(self.ctrl.get_lat_active(self.sm), 4 <= i < select or i >= release + 4, i)

  def test_other_profiles_and_blinker_pause(self):
    self.messages["carState"] = structs.CarState(stockLkas=True, invalidLkasSetting=True)
    for car in (CAR.SUBARU_WRX_2026, CAR.SUBARU_OUTBACK, TOYOTA.TOYOTA_PRIUS):
      self.ctrl.CP.carFingerprint = car
      self.assertTrue(self.ctrl.get_lat_active(self.sm))
    self.ctrl.CP.carFingerprint = CAR.SUBARU_WRX_2024
    cs = structs.CarState(canValid=True, gearShifter="drive")
    self.messages["carState"] = cs
    self.assertFalse(self.ctrl.get_lat_active(self.sm))  # main off
    cs.cruiseState.available = True
    cs.brakePressed = True
    self.assertFalse(self.ctrl.get_lat_active(self.sm))
    cs.brakePressed = False
    self.assertTrue(self.ctrl.get_lat_active(self.sm))  # selector follows the supplied active state
    self.ctrl.blinker_pause_lateral.update.return_value = True
    self.assertFalse(self.ctrl.get_lat_active(self.sm))
