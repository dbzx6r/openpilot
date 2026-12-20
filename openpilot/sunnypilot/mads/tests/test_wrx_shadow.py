import unittest
from unittest.mock import patch

from opendbc.can import CANPacker
from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.subaru.fingerprints import FW_VERSIONS
from opendbc.car.subaru.interface import CarInterface
from opendbc.car.subaru.values import CAR
from opendbc.car.subaru.wrx_cruise import CruiseOutcome as Switch
from openpilot.cereal import custom, log
from openpilot.sunnypilot.mads.wrx_shadow import WrxShadow


class ShadowInputs:
  def __init__(self):
    self.valid = dict.fromkeys([*WrxShadow.SERVICES, 'pandaStates'], True)
    self.logMonoTime = dict.fromkeys(self.valid, 0)
    self.messages = {service: log.Event.new_message().init(service) for service in WrxShadow.SERVICES}
    self['modelV2'].action.desiredCurvature = 0.001
    lp = self['vehicleParameters']
    lp.valid = lp.sensorValid = True
    lp.stiffnessFactor, lp.steerRatio = 1., 13.
    self['extrinsicsCalibration'].calStatus = 'calibrated'
    self.messages['pandaStates'] = [log.PandaState.new_message(safetyModel='noOutput')]

  def __getitem__(self, service):
    return self.messages[service]

  def update(self, timeout):
    assert timeout == 0


class TestWrxShadow(unittest.TestCase):
  pack = CANPacker("subaru_global_2017_generated").make_can_msg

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

  def test_cruise_main_selection(self):
    self.assertEqual(self.tick().requestedMode, "off")
    self.pulse()
    row = self.tick(Switch.MAIN_ON_RELEASE)
    self.assertEqual(row.version, 3)
    self.assertTrue(row.requestedMode == "standby" and row.candidate and row.projecting)
    for _ in range(9):
      self.cs.cruiseState.enabled = True
      row = self.tick()
      self.assertTrue(row.requestedMode == "combined" and row.projecting and not row.candidate)
      self.cs.cruiseState.enabled = False
      self.cs.blockPcmEnable = True
      row = self.tick(Switch.ACC_TO_STANDBY)
      self.assertEqual(row.requestedMode, "standby")
      self.assertFalse(row.projecting or row.candidate or row.pairedRelease)
      self.cs.blockPcmEnable = False
      row = self.tick()
      self.assertTrue(row.requestedMode == "standby" and row.projecting)
      self.assertFalse(row.candidate or row.pandaLateralAllowed)
    self.cs.cruiseState.available = False
    row = self.tick(Switch.MAIN_OFF)
    self.assertEqual(row.requestedMode, "off")
    self.assertFalse(row.projecting or row.angleSample or row.candidate)

  def test_braking_preserves_selection_and_references_measurement(self):
    self.pulse()
    self.tick(Switch.MAIN_ON_RELEASE)
    for _ in range(40):
      self.tick()
    self.cs.brakePressed = True
    self.cs.steeringAngleDeg = 0.18
    for _ in range(4):
      row = self.tick()
      self.assertEqual(row.requestedMode, "standby")
      self.assertEqual(row.projectionVeto, "brake")
      self.assertFalse(row.projecting or row.angleSample or row.candidate)
    self.assertAlmostEqual(self.shadow.replay.last_angle, self.cs.steeringAngleDeg)
    self.cs.brakePressed = False
    self.cs.steeringPressed = True
    self.assertEqual(self.tick().projectionVeto, "driverInputAtEntry")
    self.cs.steeringPressed = False
    rows = [self.tick() for _ in range(4)]
    self.assertTrue(all(r.projecting and not r.candidate for r in rows))
    self.assertEqual(sum(r.angleSample and r.limitsOk and not r.conflictSinceStart for r in rows), 2)

  def test_selected_without_usable_inputs(self):
    self.pulse()
    self.tick(Switch.MAIN_ON_RELEASE)
    for field, value in (("stockLkas", True), ("invalidLkasSetting", True), ("gearShifter", "reverse"),
                         ("carNotReady", True), ("canValid", False), ("steerFaultPermanent", True)):
      original = getattr(self.cs, field)
      setattr(self.cs, field, value)
      row = self.tick()
      self.assertEqual(row.requestedMode, "standby")
      self.assertTrue(row.projectionVeto)
      self.assertFalse(row.projecting or row.angleSample)
      setattr(self.cs, field, original)
    # Filtered speed occasionally crosses zero near rest. Preserve a real
    # measurement even when the projection has to reject the speed.
    self.cs.vEgo = -0.002
    self.cs.steeringAngleDeg = 14.5
    frame = self.shadow.replay.frame
    row = self.tick()
    self.assertEqual(row.projectionVeto, "invalidInput")
    self.assertEqual(row.measuredDeg, 14.5)
    self.assertEqual(row.targetDeg, 14.5)
    self.assertEqual(self.shadow.replay.frame, frame + 1)
    self.assertFalse(row.projecting or row.angleSample)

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

  def test_monitoring_source_and_observer_clocks(self):
    # Route 10 segment 5. The first always-on lockout preceded carOutput
    # by 6,515,754 ns. Model that delay with a two-second suspend offset.
    now = 304_730_372_904
    boot = now + 2_000_000_000
    self.sm.logMonoTime = dict.fromkeys(self.sm.valid, now)
    self.sm.logMonoTime["pandaStates"] = boot - 20_996_276
    self.sm.logMonoTime["driverMonitoringState"] = 304_723_857_150
    self.sm["driverMonitoringState"].alwaysOnLockout = True
    self.cs.cruiseState.available = True
    self.shadow.last_stamp = boot - 20_000_000
    with patch("time.monotonic_ns", return_value=now), patch("time.CLOCK_BOOTTIME", 7, create=True), \
         patch("time.clock_gettime_ns", return_value=boot, create=True):
      row = self.shadow.observe(self.cs, Switch.NONE, boot - 10_000_000, self.sm)
    self.assertTrue(row.monitoringValid and row.monitoringLockout and row.pandaFresh and row.pandaNoOutput)
    self.assertEqual(row.projectionVeto, "monitoringLockout")
    self.assertFalse(row.projecting or row.angleSample or row.candidate)
    self.assertEqual(row.observedMonoTime - row.monitoringMonoTime, 6_515_754)
    self.assertEqual(row.observedBootTime - row.pandaMonoTime, 20_996_276)
    self.assertEqual(row.observedBootTime - row.canMonoTime, 10_000_000)

  def test_monitoring_stamp_survives_staleness(self):
    self.sm["driverMonitoringState"].lockout = True
    row = self.tick(stale="driverMonitoringState")
    self.assertFalse(row.monitoringValid or row.monitoringLockout)
    self.assertEqual(row.observedMonoTime - row.monitoringMonoTime, 150_000_001)
    self.assertEqual(row.observedMonoTime, row.observedBootTime)
    legacy = custom.CarStateSP.WrxShadow.new_message(version=2, monitoringValid=True)
    self.assertEqual((legacy.monitoringMonoTime, legacy.observedMonoTime, legacy.observedBootTime), (0, 0, 0))
    self.assertEqual((legacy.cameraBatchTime, legacy.probeBatchTime), (0, 0))

  def camera(self, counter, request=False):
    return self.pack("ES_LKAS_ANGLE", 2, {"COUNTER": counter, "LKAS_Request": request})

  def observe_batches(self, now, *batches):
    return self.shadow.observe(self.cs, Switch.NONE, batches[-1][0] if batches else 0, self.sm, now=now, can_list=batches)

  def test_camera_timing_uses_original_batch_once(self):
    self.cs.standstill = self.cs.parkingBrake = True
    self.cs.vEgo = -0.002
    self.cs.gearShifter = "neutral"
    t = self.t
    seed = self.observe_batches(t - 19_000_000, (t - 20_000_000, [self.camera(15)]))
    self.assertFalse(seed.cameraBatchTime or seed.probeBatchTime)
    unrelated = (0x124, bytes(8), 0)
    row = self.observe_batches(t + 9_999_999, (t, [self.camera(0)]), (t + 2_000_000, [unrelated]))
    self.assertEqual((row.cameraBatchTime, row.canMonoTime, row.probeBatchTime), (t, t + 2_000_000, 0))
    boot = t + 10_000_000
    with patch("time.monotonic_ns", return_value=boot - 50_000_000), patch("time.CLOCK_BOOTTIME", 7, create=True), \
         patch("time.clock_gettime_ns", return_value=boot, create=True):
      row = self.shadow.observe(self.cs, Switch.NONE, boot, self.sm, can_list=[(boot, [unrelated])])
    self.assertEqual((row.cameraBatchTime, row.probeBatchTime), (0, t))
    self.assertFalse(row.candidate or row.angleSample or row.projecting)
    event = log.Event.new_message()
    event.init("carStateSP").wrxShadow = row
    with log.Event.from_bytes(event.to_bytes()) as recorded:
      self.assertEqual(recorded.carStateSP.wrxShadow.probeBatchTime, t)
    self.assertFalse(self.observe_batches(t + 15_000_000, (t + 15_000_000, [unrelated])).probeBatchTime)
    self.cp.transmissionType = "unknown"
    self.shadow = WrxShadow(self.cp, self.sm)
    self.observe_batches(t, (t, [self.camera(0)]))
    self.assertFalse(self.observe_batches(boot, (boot, [self.camera(1)])).cameraBatchTime)

  def test_camera_input_rejections(self):
    t = self.t
    cam = self.camera(1)
    damaged = (0x124, bytes([cam[1][0] ^ 1]) + cam[1][1:], 2)
    for name, frames, gap, age in (
        ("bad checksum", [damaged], 20, 1), ("truncated", [(0x124, cam[1][:7], 2)], 20, 1),
        ("counter", [self.camera(3)], 20, 1), ("gap", [cam], 40, 1), ("stale", [cam], 20, 10),
        ("request", [self.camera(1, True)], 20, 1), ("future", [cam], 20, -1), ("duplicate", [cam, cam], 20, 1)):
      with self.subTest(name=name):
        self.shadow = WrxShadow(self.cp, self.sm)
        prev = t - gap * 1_000_000
        self.observe_batches(prev, (prev, [self.camera(0)]))
        row = self.observe_batches(t + age * 1_000_000, (t, frames))
        self.assertFalse(row.cameraBatchTime or row.probeBatchTime)
        self.assertFalse(self.observe_batches(t + 15_000_000, (t + 12_000_000, [])).probeBatchTime)

  def test_camera_probe_cannot_be_deferred(self):
    t = self.t
    for name in ("early", "late", "missing", "new", "active", "invalid", "selected", "reordered"):
      with self.subTest(name=name):
        self.shadow = WrxShadow(self.cp, self.sm)
        self.observe_batches(t - 20_000_000, (t - 20_000_000, [self.camera(0)]))
        self.cs.vEgo = -0.002
        self.assertEqual(self.observe_batches(t + 2, (t, [self.camera(1)]), (t + 1, [])).cameraBatchTime, t)
        self.cs.canValid = name != "invalid"
        self.cs.invalidLkasSetting = name == "selected"
        frames = [self.camera(2, name == "active")] if name in ("new", "active") else []
        now = t + {"early": 9_999_999, "late": 20_000_000}.get(name, 13_000_000)
        batches = [] if name == "missing" else [(t + 1 if name == "reordered" else now, frames)]
        self.assertFalse(self.observe_batches(now, *batches).probeBatchTime)
        self.cs.canValid, self.cs.invalidLkasSetting = True, False
        self.assertFalse(self.observe_batches(t + 19_999_999, (t + 19_999_999, [])).probeBatchTime)
