import unittest

from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.subaru.fingerprints import FW_VERSIONS
from opendbc.car.subaru.interface import CarInterface
from opendbc.car.subaru.values import CAR
from opendbc.car.subaru.wrx_cruise import CruiseOutcome as Switch
from openpilot.cereal import custom, log
from openpilot.sunnypilot.mads.wrx_shadow import WrxShadow


class ShadowInputs(dict):
  def __init__(self):
    super().__init__()
    self.valid = dict.fromkeys([*WrxShadow.SERVICES, 'pandaStates'], True)
    self.logMonoTime = dict.fromkeys(self.valid, 0)
    for service in WrxShadow.SERVICES:
      self[service] = log.Event.new_message().init(service)
    self['modelV2'].action.desiredCurvature = 0.001
    lp = self['vehicleParameters']
    lp.valid = lp.sensorValid = True
    lp.stiffnessFactor, lp.steerRatio = 1., 13.
    self['extrinsicsCalibration'].calStatus = 'calibrated'
    self['pandaStates'] = [log.PandaState.new_message(safetyModel='noOutput')]

  def update(self, timeout):
    assert timeout == 0


class TestWrxShadow(unittest.TestCase):
  def setUp(self):
    car = CAR.SUBARU_WRX_2024
    fw = [structs.CarParams.CarFw(brand="subaru", ecu=ecu, address=addr, fwVersion=versions[0])
          for (ecu, addr, _), versions in FW_VERSIONS[car].items() if ecu != structs.CarParams.Ecu.engine]
    self.cp = CarInterface.get_params(car, gen_empty_fingerprint(), fw, alpha_long=False, is_release=False, docs=False)
    self.cp.passive = True
    self.cp.safetyConfigs = [structs.CarParams.SafetyConfig(safetyModel="noOutput")]
    self.sm = ShadowInputs()
    self.cs = structs.CarState(canValid=True, gearShifter='drive', vEgo=24., gasPressed=True)
    self.t = 1_000_000_000
    self.shadow = WrxShadow(self.cp, self.sm)

  def tick(self, switch=Switch.NONE, stale=None, step=10_000_000):
    self.t += step
    self.sm.logMonoTime = dict.fromkeys(self.sm.valid, self.t)
    if stale:
      self.sm.logMonoTime[stale] -= 150_000_001
    return self.shadow.observe(self.cs, switch, self.t, self.sm, now=self.t)

  def pulse(self):
    self.cs.cruiseState.available = False
    self.assertFalse(self.tick().candidate)
    self.cs.cruiseState.available = True
    self.cs.blockPcmEnable = True
    self.assertTrue(self.tick(Switch.MAIN_ON).pending)
    for _ in range(14):
      self.assertTrue(self.tick().pending)
    self.cs.blockPcmEnable = False

  def test_passive_only(self):
    for field, value in (('passive', False), ('dashcamOnly', False), ('carFingerprint', CAR.SUBARU_WRX_2026),
                         ('safetyConfigs', []), ('safetyConfigs', [structs.CarParams.SafetyConfig(safetyModel='subaru')])):
      cp = self.cp.as_reader().as_builder()
      setattr(cp, field, value)
      with self.assertRaises(ValueError):
        WrxShadow(cp, self.sm)

  def test_recorded_standby_window(self):
    self.pulse()
    # 2.65 seconds of ACC-off standby. Contact after entry is not cancel.
    rows = []
    for i in range(265):
      self.cs.steeringPressed = 45 <= i < 87
      rows.append(self.tick(Switch.MAIN_ON_RELEASE if i == 0 else Switch.NONE))
    self.assertTrue(all(r.candidate and not r.acc and r.main for r in rows))
    self.assertEqual(sum(r.driverInput for r in rows), 42)
    projected = [r for r in rows if r.angleSample]
    self.assertIn(len(projected), (132, 133))
    self.assertTrue(all(r.limitsOk and not r.conflictSinceStart for r in projected))
    self.assertTrue(any(abs(r.projectedDeg) > 0.01 for r in projected))
    self.assertTrue(all(r.pandaNoOutput and not r.pandaLateralAllowed for r in rows))
    self.cs.cruiseState.enabled = True
    self.assertEqual(self.tick().reason, "accActive")
    self.cs.cruiseState.enabled = False
    self.assertFalse(self.tick(Switch.ACC_TO_STANDBY).candidate)
    self.assertFalse(self.tick().candidate)

  def test_no_deferred_start(self):
    self.cs.cruiseState.available = True
    self.assertFalse(self.tick().candidate)
    self.assertFalse(self.tick(Switch.MAIN_ON_RELEASE).candidate)
    for field, value in (('brakePressed', True), ('steeringPressed', True), ('stockLkas', True),
                         ('invalidLkasSetting', True), ('carNotReady', True), ('gearShifter', 'neutral'),
                         ('steeringAngleDeg', 180.), ('canValid', False)):
      self.pulse()
      original = getattr(self.cs, field)
      setattr(self.cs, field, value)
      self.assertFalse(self.tick(Switch.MAIN_ON_RELEASE).candidate, field)
      setattr(self.cs, field, original)
      self.assertFalse(self.tick().candidate, field)
    self.pulse()
    self.cs.brakePressed = True
    self.tick()
    self.cs.brakePressed = False
    self.assertFalse(self.tick(Switch.MAIN_ON_RELEASE).candidate)

  def test_incomplete_release(self):
    self.pulse()
    # Both cancel fields cleared. Still waiting for the matching status.
    self.assertTrue(self.tick().pending)
    self.assertTrue(self.tick(Switch.MAIN_ON_RELEASE).candidate)
    self.pulse()
    for _ in range(16):
      row = self.tick()
      self.assertFalse(row.candidate)
    self.assertFalse(row.pending)
    self.assertFalse(self.tick(Switch.MAIN_ON_RELEASE).candidate)

  def test_veto_and_no_restart(self):
    for field, value in (('brakePressed', True), ('steeringDisengage', True), ('blockPcmEnable', True),
                         ('stockLkas', True), ('invalidLkasSetting', True), ('gearShifter', 'reverse'),
                         ('steerFaultTemporary', True), ('steerFaultPermanent', True), ('vehicleSensorsInvalid', True),
                         ('canTimeout', True), ('carNotReady', True), ('steeringAngleDeg', float('nan'))):
      self.pulse()
      self.assertTrue(self.tick(Switch.MAIN_ON_RELEASE).candidate)
      original = getattr(self.cs, field)
      setattr(self.cs, field, value)
      row = self.tick()
      self.assertFalse(row.candidate or row.angleSample, field)
      setattr(self.cs, field, original)
      self.assertFalse(self.tick().candidate, field)
    self.pulse()
    self.assertTrue(self.tick(Switch.MAIN_ON_RELEASE).candidate)
    self.cs.cruiseState.available = False
    self.assertFalse(self.tick(Switch.MAIN_OFF).candidate)

  def test_input_age_and_panda_independence(self):
    for service in ('modelV2', 'vehicleParameters', 'driverMonitoringState'):
      self.pulse()
      self.assertFalse(self.tick(Switch.MAIN_ON_RELEASE, stale=service).candidate)
      self.assertFalse(self.tick().candidate)
    self.pulse()
    self.sm['pandaStates'][0].safetyModel = 'elm327'
    self.assertTrue(self.tick(Switch.MAIN_ON_RELEASE).candidate)
    self.assertEqual(self.tick().pandaMode, 'elm327')
    self.assertFalse(self.tick(stale='pandaStates').pandaFresh)
    self.assertFalse(self.tick(step=150_000_001).candidate)
    self.assertFalse(self.tick().candidate)
    self.pulse()
    self.sm['vehicleParameters'].sensorValid = False
    self.assertFalse(self.tick(Switch.MAIN_ON_RELEASE).modelValid)

  def test_wire_is_diagnostic_only(self):
    self.pulse()
    row = self.tick(Switch.MAIN_ON_RELEASE)
    self.assertTrue(row.candidate)
    packet = log.Event.new_message(valid=True, carStateSP=custom.CarStateSP.new_message(wrxShadow=row))
    with log.Event.from_bytes(packet.to_bytes()) as e:
      self.assertEqual(e.which(), 'carStateSP')
      self.assertEqual(e.carStateSP.wrxShadow.to_dict(), row.to_dict())
    self.assertFalse(custom.CarStateSP.new_message()._has('wrxShadow'))
    self.assertTrue(self.cp.dashcamOnly and self.cp.passive)
    self.assertEqual(self.cp.safetyConfigs[0].safetyModel, structs.CarParams.SafetyModel.noOutput)
