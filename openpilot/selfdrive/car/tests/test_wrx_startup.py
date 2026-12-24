"""Start from unmodified WRX identification and inspect the parameters consumed by pandad."""
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from opendbc.car import gen_empty_fingerprint
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.structs import car
from opendbc.car.subaru.fingerprints import FW_VERSIONS
from opendbc.car.subaru.interface import CarInterface
from opendbc.car.subaru.values import CAR
from opendbc.car.subaru.wrx_mads import WrxC2Interface, WrxC3Interface, WrxContinuityInterface, WrxMadsInterface, WrxTouchInterface
from openpilot.cereal import messaging
from openpilot.selfdrive.car import card, wrx_mads


class TestWrxStartup(unittest.TestCase):
  model = CAR.SUBARU_WRX_2024

  def setUp(self):
    self.settings = {"OpenpilotEnabledToggle": True, "WrxMads": True, "MadsSteeringMode": 0}
    self.params = SimpleNamespace(get_bool=lambda k: self.settings.get(k, False), get=lambda k, **kw: self.settings.get(k),
                                  put=lambda k, v, **kw: self.settings.update({k: v}))
    self.temp = tempfile.TemporaryDirectory()
    self.addCleanup(self.temp.cleanup)
    self.obj = Path(self.temp.name, "panda/board/obj")
    self.obj.mkdir(parents=True)
    version = b"DEV-12345678-DEBUG-WRX-MADS"
    (self.obj / "version").write_bytes(version)
    (self.obj / "panda_h7.bin.signed").write_bytes(version + b"\x00")
    self.enterContext(patch.object(wrx_mads, 'BASEDIR', self.temp.name))
    self.device = self.enterContext(patch.object(wrx_mads.HARDWARE, 'get_device_type', return_value='mici'))
    self.enterContext(patch.object(card, 'Params', return_value=self.params))
    for sock in ('sub_sock', 'PubMaster', 'SubMaster'):
      self.enterContext(patch.object(messaging, sock))

  def stock(self, bsd=False):
    model = self.model
    fw = [car.CarParams.CarFw.new_message(brand="subaru", ecu=ecu, address=addr, fwVersion=versions[0])
          for (ecu, addr, _), versions in FW_VERSIONS[model].items()]
    fp = gen_empty_fingerprint()
    if bsd:
      fp[0][0x228] = 8
    cp = CarInterface.get_params(model, fp, fw, False, False, False)
    cp.carFw, cp.fingerprintSource = fw, "fw"
    self.assertEqual((cp.safetyConfigs[0].safetyParam, cp.alternativeExperience), (9, 0))
    return cp

  def start(self, cp, expected=(9, 0)):
    ci = CarInterface(cp)
    device = card.Car(ci, ci.RadarInterface(cp))
    with car.CarParams.from_bytes(self.settings['CarParams']) as saved:
      self.assertEqual((saved.safetyConfigs[0].safetyParam, saved.alternativeExperience), expected)
      self.assertEqual(device.wrx_mads, bool(expected[1]))
      self.assertEqual(isinstance(device.CI, WrxMadsInterface), device.wrx_mads)
      self.assertEqual(wrx_mads.wrx_mads_configured(CarInterface(saved), self.params), device.wrx_mads)
      if expected == (0, 0):
        self.assertTrue(saved.passive)
        self.assertEqual(saved.safetyConfigs[0].safetyModel, car.CarParams.SafetyModel.noOutput)
      else:
        self.assertFalse(saved.passive)
        self.assertEqual(saved.safetyConfigs[0].safetyModel, car.CarParams.SafetyModel.subaru)

    return device.CI

  def test_continuity_requires_matching_firmware_and_opt_in(self):
    self.assertIs(type(self.start(self.stock(), (0x209, 1024))), WrxMadsInterface)
    previous = b"DEV-12345678-C1-DEBUG-WRX-MADS"
    (self.obj / "version").write_bytes(previous)
    (self.obj / "panda_h7.bin.signed").write_bytes(previous + b"\x00")
    self.assertIs(type(self.start(self.stock(), (0x209, 1024))), WrxMadsInterface)
    for marker, interface, shift_mph in (("C2", WrxC2Interface, 16), ("C3", WrxC3Interface, 10), ("C4", WrxContinuityInterface, 10),
                                         ("C5", WrxTouchInterface, 10)):
      self.settings["WrxMads"] = True
      version = f"DEV-12345678-{marker}-DEBUG-WRX-MADS".encode()
      (self.obj / "version").write_bytes(version)
      # The signed image still belongs to the previous build.
      self.assertIs(type(self.start(self.stock())), CarInterface)
      self.assertFalse(wrx_mads.wrx_mads_build(continuity=True))
      (self.obj / "panda_h7.bin.signed").write_bytes(version + b"\x00")
      self.assertTrue(wrx_mads.wrx_mads_build(continuity=True))
      for bsd, param in ((False, 0x209), (True, 0x109)):
        ci = self.start(self.stock(bsd), (param, 1024))
        self.assertIs(type(ci), interface)
        self.assertEqual(ci.SHIFT_SPEED, shift_mph * CV.MPH_TO_MS)
      self.settings["WrxMads"] = False
      self.assertIs(type(self.start(self.stock())), CarInterface)

  def test_bsd_and_brake_policy(self):
    for bsd, param in ((False, 0x209), (True, 0x109)):
      for mode, features in enumerate((1024, 5120, 3072)):
        self.settings["MadsSteeringMode"] = mode
        self.start(self.stock(bsd), (param, features))

  def test_ordinary_startup(self):
    self.settings["Mads"] = True  # inherited from a different fork
    del self.settings["WrxMads"]
    self.start(self.stock())
    self.settings["WrxMads"] = True
    for mode in (-1, 3, None):
      self.settings["MadsSteeringMode"] = mode
      self.start(self.stock())
    self.settings["MadsSteeringMode"] = 0
    cp = self.stock()
    cp.fuzzyFingerprint = True
    self.start(cp)
    self.device.return_value = 'tici'
    self.start(self.stock())
    self.device.return_value = 'mici'
    (self.obj / "panda_h7.bin.signed").write_bytes(b"DEV-12345678-DEBUG\x00")
    self.start(self.stock())
    (self.obj / "version").unlink()
    self.start(self.stock())

  def test_never_accept_a_preselected_profile(self):
    cp = self.stock()
    cp.safetyConfigs[0].safetyParam, cp.alternativeExperience = 0x209, 1024
    self.start(cp, (0, 0))
    for field in ('dashcamOnly', 'passive'):
      cp = self.stock()
      setattr(cp, field, True)
      self.start(cp, (0, 0))
    self.settings["OpenpilotEnabledToggle"] = False
    self.start(self.stock(), (0, 0))


class TestWrx2026Startup(TestWrxStartup):
  """The 2026 tS selects the same profiles, only with the opt-in and matching firmware."""
  model = CAR.SUBARU_WRX_2026

  def test_driveline_signals_only_apply_to_the_independent_profile(self):
    for enabled in (True, False):
      self.settings["WrxMads"] = enabled
      ci = self.start(self.stock(), (0x209, 1024) if enabled else (9, 0))
      for part in (ci, ci.CS, ci.CC):
        self.assertEqual(part.wrx_driveline, enabled)

  def test_other_firmware_is_not_recognized(self):
    donor = FW_VERSIONS[CAR.SUBARU_WRX_2024]
    fw = [car.CarParams.CarFw.new_message(brand="subaru", ecu=ecu, address=addr, fwVersion=versions[0])
          for (ecu, addr, _), versions in donor.items()]
    self.assertTrue(CarInterface.get_params(self.model, gen_empty_fingerprint(), fw, False, False, False).dashcamOnly)
