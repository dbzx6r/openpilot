"""WRX lateral intent with independently timed carState and engagement messages."""
import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock

from opendbc.car import structs
from opendbc.car.subaru.values import CAR
from opendbc.car.toyota.values import CAR as TOYOTA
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
          cs = structs.CarState(invalidLkasSetting=selected, stockLkas=request)
          cs.cruiseState.available = True
          self.messages["carState"] = cs
          self.assertFalse(self.ctrl.get_lat_active(self.sm))
          self.assertFalse(self.ctrl.lat_active)
    self.assertEqual(self.ctrl.blinker_pause_lateral.update.call_count, 6)

  def test_standby_policy_intent_and_controller_output(self):
    # A synthetic lateral grant exercises the MADS policy in isolation.
    # Check the separate intent filter and the real controller, too. The
    # passive WRX must never turn a simulated grant into a CAN command.
    for mode in (MadsSteeringModeOnBrake.DISENGAGE, MadsSteeringModeOnBrake.REMAIN_ACTIVE):
      for grant in (False, True):
        with self.subTest(mode=mode, grant=grant):
          policy = test_wrx_mads.TestWrxMads()
          policy.setUp()
          policy.set_brake_mode(mode)
          policy.ci.CS.update(policy.ci.can_parsers)
          self.assertTrue(policy.ci.CP.dashcamOnly and policy.ci.CP.passive)
          for i in range(1, 13):
            # Main with the paired pulse, a normal brake hold, then main off.
            # ACC is never set and there is no separate LKAS button event.
            sample = policy.wrx_sample(i, main=2 <= i < 11, cancel=i in (2, 3, 11), brake=7 <= i <= 8)
            cs, _ = policy.ci.update([sample])
            self.assertTrue(cs.canValid and not cs.cruiseState.enabled)
            remain = mode == MadsSteeringModeOnBrake.REMAIN_ACTIVE
            policy.panda.controlsAllowedLateral = grant and 4 <= i < 11 and (i < 7 or remain)
            self.mads.active = policy.step(cs, car_ns=sample[0])
            self.base.active = policy.sd.active
            self.messages["carState"] = cs
            self.assertFalse(self.base.active)
            self.assertEqual(self.mads.active, grant and 5 <= i < 11 and (i < 7 or remain), i)
            intent = self.ctrl.get_lat_active(self.sm)
            self.assertEqual(intent, self.mads.active and not cs.brakePressed, i)
            cc = structs.CarControl(enabled=self.mads.active, latActive=intent)
            cc.actuators.steeringAngleDeg = 1.
            applied, frames = policy.ci.apply(cc, structs.CarControlSP(), sample[0])
            self.assertFalse(frames, i)
            self.assertEqual(applied.steeringAngleDeg, 0., i)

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
    cs = structs.CarState()
    self.messages["carState"] = cs
    self.assertFalse(self.ctrl.get_lat_active(self.sm))  # main off
    cs.cruiseState.available = True
    cs.brakePressed = True
    self.assertFalse(self.ctrl.get_lat_active(self.sm))
    cs.brakePressed = False
    self.assertTrue(self.ctrl.get_lat_active(self.sm))  # selector follows the supplied active state
    self.ctrl.blinker_pause_lateral.update.return_value = True
    self.assertFalse(self.ctrl.get_lat_active(self.sm))
