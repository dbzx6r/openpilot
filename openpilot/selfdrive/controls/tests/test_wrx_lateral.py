"""Host boundary tests. Panda reports here are inputs. check_mads tests the actual safety hooks."""
import unittest
from unittest.mock import patch
from types import SimpleNamespace

from opendbc.car import gen_empty_fingerprint
from opendbc.car.structs import car
from opendbc.car.subaru.fingerprints import FW_VERSIONS
from opendbc.car.subaru.interface import CarInterface
from opendbc.car.subaru.values import CAR
from opendbc.car.subaru.wrx_mads import WrxMadsInterface
from openpilot.cereal import log, messaging
from openpilot.selfdrive.car.wrx_mads import lane_change_inputs, standby_status, update_permission
from openpilot.selfdrive.controls import controlsd
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.selfdrive.monitoring.policy import DriverMonitoring

NOW = 1_000_000_000


class Subscriptions(dict):
  def __init__(self, services, **kwargs):
    super().__init__()
    for service in services:
      msg = messaging.new_message(service, 1 if service == 'pandaStates' else 0 if service == 'onroadEvents' else None)
      self[service] = getattr(msg, service)
    self.updated = dict.fromkeys(self, True)
    self.alive = dict.fromkeys(self, True)
    self.valid = dict.fromkeys(self, True)
    self.valid['lateralManeuverPlan'] = False
    self.logMonoTime = dict.fromkeys(self, NOW)


class TestWrxLateral(unittest.TestCase):
  def setUp(self):
    model = CAR.SUBARU_WRX_2024
    fw = [car.CarParams.CarFw.new_message(brand="subaru", ecu=ecu, address=addr, fwVersion=versions[0])
          for (ecu, addr, _), versions in FW_VERSIONS[model].items()]
    cp = CarInterface.get_params(model, gen_empty_fingerprint(), fw, False, False, False)
    cp.carFw, cp.fingerprintSource, cp.alternativeExperience = fw, "fw", 1024
    cp.safetyConfigs[0].safetyParam = 0x209
    self.cp = cp
    self.ci = WrxMadsInterface(cp)
    self.ci.update([])
    self.ctrl = self.controls()
    sm = self.sm = self.ctrl.sm
    self.ps = sm['pandaStates'][0]
    self.ps.safetyModel, self.ps.safetyParam, self.ps.alternativeExperience = 'subaru', 0x209, 1024
    self.ps.controlsAllowedMads = self.ps.controlsAllowedLateral = True
    self.mads = sm['selfdriveStateSP'].mads
    self.mads.enabled = self.mads.active = self.mads.available = True
    self.mads.state = 'enabled'
    sm['selfdriveState'].wrxMadsEngaged = True
    self.cs = sm['carState']
    self.cs.canValid = self.cs.wrxStandbyDrive = True
    self.cs.cruiseState.wrxMainQualified = self.cs.cruiseState.available = True
    self.cs.gearShifter = 'drive'
    self.cs.vEgo = self.cs.vEgoRaw = 20.
    sm['modelV2'].action.desiredCurvature = 0.001
    sm['vehicleParameters'].steerRatio = cp.steerRatio
    sm['vehicleParameters'].stiffnessFactor = 1.
    self.ci.CS.out = self.cs
    self.ci._now = self.ci._oldest = NOW
    self.ci._clear = True

  def controls(self, mode=0):
    params = SimpleNamespace(get_bool=lambda key: True, get=lambda k, **kw: self.cp.to_bytes() if k == 'CarParams' else mode)
    with patch.object(controlsd, 'Params', return_value=params), patch.object(messaging, 'SubMaster', Subscriptions), \
         patch.object(messaging, 'PubMaster'):
      return controlsd.Controls()

  def control(self, now=NOW):
    with patch('time.monotonic', return_value=now / 1e9):
      cc, _ = self.ctrl.state_control()
    self.sm['carControl'] = cc
    self.sm.updated['carControl'] = self.sm.valid['carControl'] = self.sm.alive['carControl'] = True
    self.sm.logMonoTime['carControl'] = now
    return cc

  def tick(self, ms):
    now = NOW + ms * 1_000_000
    self.sm.logMonoTime = dict.fromkeys(self.sm, now)
    return self.control(now)

  def test_override_waits_for_stable_release(self):
    self.assertTrue(self.control().latActive)
    self.cs.steeringPressed, self.mads.state = True, 'overriding'
    self.cs.steeringAngleDeg = 7.
    self.assertFalse(self.tick(10).latActive)
    self.assertAlmostEqual(self.ctrl.desired_curvature, self.ctrl.curvature)
    self.cs.steeringPressed, self.mads.state = False, 'enabled'
    for ms in (20, 70, 120, 160):
      self.assertFalse(self.tick(ms).latActive)
    self.cs.steeringPressed, self.mads.state = True, 'overriding'
    self.assertFalse(self.tick(170).latActive)
    self.cs.steeringPressed, self.mads.state = False, 'enabled'
    for ms in (180, 230, 280, 329):
      cc = self.tick(ms)
      self.assertFalse(cc.latActive or cc.wrxMadsMonoTime)
      self.assertEqual(cc.actuators.steeringAngleDeg, self.cs.steeringAngleDeg)
    cc = self.tick(330)
    self.assertTrue(cc.latActive)
    self.assertEqual(cc.wrxMadsMonoTime, NOW + 330_000_000)
    self.assertLess(abs(cc.actuators.steeringAngleDeg - self.cs.steeringAngleDeg), 1.)

  def test_override_resumes_only_after_the_driver_relaxes(self):
    # Recorded on C4 at 13:51:02. Torque fell from 130 to 50-80 while the
    # driver was still unwinding, steering resumed and was overridden again.
    for sign in (1, -1):
      with self.subTest(sign=sign):
        self.setUp()
        self.assertTrue(self.tick(0).latActive)
        self.cs.steeringPressed, self.mads.state, self.cs.steeringTorque = True, 'overriding', 130. * sign
        self.assertFalse(self.tick(10).latActive)
        self.cs.steeringPressed, self.mads.state = False, 'enabled'
        for i, torque in enumerate((61, 19, 21, 35, 44, 50, 50, 61, 70, 80, 78, 68, 60, 57, 58, 58, 56, 54)):
          self.cs.steeringTorque = float(torque * sign)
          cc = self.tick(30 + 20 * i)
          self.assertFalse(cc.latActive or cc.wrxMadsMonoTime, (i, torque))
          self.assertEqual(cc.actuators.steeringAngleDeg, self.cs.steeringAngleDeg)
        # The threshold itself counts as relaxed. The full 150 ms still applies.
        self.cs.steeringTorque = 40. * sign
        for ms in (390, 440, 490, 539):
          self.assertFalse(self.tick(ms).latActive)
        self.assertTrue(self.tick(540).latActive)
        # Torque below the override threshold never interrupts active steering.
        self.cs.steeringTorque = 79. * sign
        self.assertTrue(self.tick(550).latActive)

  def test_brake_interruption_needs_fresh_handback(self):
    self.assertTrue(self.tick(0).latActive)
    self.cs.brakePressed = True
    self.assertTrue(self.tick(10).latActive)  # uninterrupted Remain Active
    self.cs.blockPcmEnable = True  # sender withdrew the request under braking
    self.cs.steeringAngleDeg = 4.
    cc = self.tick(20)
    self.assertFalse(cc.latActive or cc.wrxMadsMonoTime)
    self.assertEqual(cc.actuators.steeringAngleDeg, self.cs.steeringAngleDeg)
    self.cs.steeringPressed, self.mads.state = True, 'overriding'
    self.assertFalse(self.tick(30).latActive)
    self.cs.steeringPressed, self.mads.state = False, 'enabled'
    # Rebraking after 60 ms interrupts the 150 ms handback.
    self.cs.brakePressed = self.cs.blockPcmEnable = False
    self.assertFalse(self.tick(40).latActive)
    self.cs.brakePressed = self.cs.blockPcmEnable = True
    self.assertFalse(self.tick(100).latActive)
    self.cs.brakePressed = self.cs.blockPcmEnable = False
    for ms in (110, 170, 210, 259):
      self.assertFalse(self.tick(ms).latActive)
    cc = self.tick(260)
    self.assertTrue(cc.latActive)
    self.assertEqual(cc.wrxMadsMonoTime, NOW + 260_000_000)

  def test_release_cannot_bridge_stale_data_or_authorize_itself(self):
    self.cs.steeringPressed, self.mads.state = True, 'overriding'
    self.assertFalse(self.tick(0).latActive)
    self.cs.steeringPressed, self.mads.state = False, 'enabled'
    for ms in (10, 60, 60, 60, 270, 320, 370):
      self.assertFalse(self.tick(ms).latActive)
    self.ps.controlsAllowedMads = False
    self.assertFalse(self.tick(420).latActive)
    self.ps.controlsAllowedMads = True
    self.assertFalse(self.tick(430).latActive)
    self.cs.cruiseState.enabled = True
    self.sm['selfdriveState'].active = self.sm['selfdriveState'].enabled = True
    cc = self.tick(440)
    self.assertTrue(cc.latActive and cc.enabled)
    self.assertFalse(cc.wrxMadsMonoTime or self.ctrl.wrx_lane_change_override)

  def lane_inputs(self, helper):
    cc = self.control()
    self.sm['controlsState'] = log.ControlsState.new_message(wrxLaneChangeOverride=self.ctrl.wrx_lane_change_override)
    self.sm.valid['controlsState'] = self.sm.alive['controlsState'] = True
    self.sm.logMonoTime['controlsState'] = NOW
    active, override = lane_change_inputs(self.sm, NOW, helper.wrx_nudge)
    helper.update(self.cs, active, 0., wrx_override=override)
    return cc

  def test_lane_nudge_plans_once_without_steering(self):
    for left in (False, True):
      with self.subTest(left=left):
        helper = DesireHelper()
        self.cs.leftBlinker, self.cs.rightBlinker = left, not left
        self.cs.steeringPressed, self.mads.state = False, 'enabled'
        self.ctrl = self.controls()
        self.ctrl.sm = self.sm
        self.assertTrue(self.lane_inputs(helper).latActive)
        self.assertEqual(helper.lane_change_state, log.LaneChangeState.preLaneChange)
        self.cs.steeringTorque = 120 if left else -120
        self.cs.steeringPressed, self.mads.state = True, 'overriding'
        cc = self.lane_inputs(helper)
        self.assertFalse(cc.latActive or cc.wrxMadsMonoTime)
        self.assertTrue(self.ctrl.wrx_lane_change_override)
        self.assertEqual(helper.desire, log.Desire.laneChangeLeft if left else log.Desire.laneChangeRight)
        for _ in range(15):
          self.assertFalse(self.lane_inputs(helper).latActive)
        self.assertEqual(helper.desire, log.Desire.none)
        self.cs.steeringPressed = False
        helper.update(self.cs, True, 0.)
        self.cs.steeringPressed = True
        helper.update(self.cs, False, 0., wrx_override=True)
        self.assertEqual(helper.lane_change_state, log.LaneChangeState.off)

  def test_lane_override_vetoes(self):
    self.cs.rightBlinker = True
    self.cs.steeringTorque = -120
    self.cs.steeringPressed, self.mads.state = True, 'overriding'
    helper = DesireHelper()
    self.lane_inputs(helper)  # no prior active signal
    self.assertEqual(helper.lane_change_state, log.LaneChangeState.off)
    for obj, key, value in ((self.cs, 'rightBlindspot', True), (self.cs, 'steeringTorque', 120),
                            (self.cs, 'steeringTorque', -80), (self.cs, 'vEgo', 8.), (self.cs, 'leftBlinker', True),
                            (self.ps, 'controlsAllowedMads', False), (self.cs, 'stockLkas', True),
                            (self.mads, 'state', 'softDisabling'), (self.sm['driverMonitoringState'], 'lockout', True)):
      with self.subTest(key=key):
        helper = DesireHelper()
        self.cs.steeringPressed = False
        helper.update(self.cs, True, 0.)
        self.cs.steeringPressed = True
        old = getattr(obj, key)
        setattr(obj, key, value)
        cc = self.lane_inputs(helper)
        self.assertFalse(cc.latActive or cc.wrxMadsMonoTime)
        self.assertEqual(helper.desire, log.Desire.none)
        setattr(obj, key, old)
    self.lane_inputs(helper)
    for service in ('carControl', 'controlsState', 'carState'):
      self.sm.logMonoTime[service] -= 100_000_000
      self.assertEqual(lane_change_inputs(self.sm, NOW), (False, False))
      self.sm.logMonoTime[service] = NOW

  def test_lane_nudge_aborts_on_veto_or_mode_change(self):
    self.cs.leftBlinker = True
    self.cs.steeringTorque = 120
    helper = DesireHelper()
    self.lane_inputs(helper)
    self.cs.steeringPressed, self.mads.state = True, 'overriding'
    self.lane_inputs(helper)
    self.assertTrue(helper.wrx_nudge)
    self.assertTrue(helper.wrx_change_valid(self.cs, True))
    self.cs.leftBlindspot = True
    self.assertFalse(helper.wrx_change_valid(self.cs, True))
    self.cs.leftBlindspot = False
    self.cs.cruiseState.enabled = True
    self.sm['selfdriveState'].active = self.sm['selfdriveState'].enabled = True
    self.assertTrue(self.lane_inputs(helper).latActive)
    self.assertEqual(helper.desire, log.Desire.none)
    self.assertFalse(self.ctrl.wrx_lane_change_override)

  def request(self, now=NOW):
    update_permission(self.ci, self.sm, now)
    _, sends = self.ci.apply(self.sm['carControl'].as_reader(), now)
    requests = [bool(data[1] & 16) for addr, data, bus in sends if addr == 0x124 and bus == 0]
    self.assertEqual(len(requests), 1)
    return requests[0]

  def test_angle_only_and_no_reuse(self):
    cc = self.control()
    self.assertEqual(cc.wrxMadsMonoTime, NOW)
    self.assertTrue(cc.latActive)
    self.assertFalse(cc.enabled or cc.longActive)
    self.assertNotEqual(cc.actuators.steeringAngleDeg, 0)
    self.assertTrue(self.request())
    self.ci.apply(cc.as_reader(), NOW + 10_000_000)
    self.assertFalse(self.request(NOW + 20_000_000))

  def test_stock_and_wrong_brake_mode(self):
    self.assertFalse(self.controls(1).wrx_mads)
    self.cp.alternativeExperience = 0
    self.assertFalse(self.controls().wrx_mads)
    with self.assertRaises(ValueError):
      WrxMadsInterface(self.cp)

  def test_acc_permission_is_separate(self):
    self.ps.controlsAllowedMads = False
    self.ps.controlsAllowed = True
    self.assertFalse(self.control().latActive)
    self.cs.cruiseState.enabled = True
    self.sm['selfdriveState'].active = self.sm['selfdriveState'].enabled = True
    cc = self.control()
    self.assertTrue(cc.enabled and cc.latActive and not cc.longActive)
    self.assertEqual(cc.wrxMadsMonoTime, 0)
    self.assertTrue(self.request())

  def test_standby_into_acc(self):
    self.control()
    self.cs.cruiseState.enabled = True
    self.assertFalse(self.request())
    self.assertEqual(self.ci.CC.angle_filter.x, self.cs.steeringAngleDeg)

  def test_denied_at_sender(self):
    self.assertTrue(self.control().latActive)
    self.ps.controlsAllowedMads = False
    self.assertFalse(self.request())

  def test_low_speed_independent_control(self):
    # The interface determines eligibility and reports it via blockPcmEnable.
    # Feed the first wheel codes above 10 mph and 3 mph through controlsd.
    for ms, code, blocked in ((0, 283, False), (10, 85, False), (20, 84, True), (30, 0, True), (40, 85, False)):
      self.cs.vEgo = self.cs.vEgoRaw = code * 0.057 / 3.6
      self.cs.standstill = code == 0
      self.cs.blockPcmEnable = blocked
      cc = self.tick(ms)
      self.assertEqual(cc.latActive, not blocked)
      self.assertEqual(cc.wrxMadsMonoTime, 0 if blocked else NOW + ms * 1_000_000)
      self.assertFalse(cc.enabled or cc.longActive)
    self.sm['driverMonitoringState'].alertLevel = 'three'
    self.assertFalse(self.tick(50).latActive)
    self.sm['driverMonitoringState'].alertLevel = 'none'
    self.ps.controlsAllowedMads = False
    self.assertFalse(self.tick(60).latActive)

  def test_invalid_cached_control(self):
    self.control()
    self.sm.updated['carControl'] = False
    self.assertFalse(self.request())

  def test_paused_after_calculation(self):
    self.control()
    self.mads.state = 'paused'
    self.assertFalse(self.request())

  def test_expired_source(self):
    self.control()
    self.sm.logMonoTime['carControl'] += 50_000_000
    self.sm.logMonoTime['selfdriveStateSP'] += 50_000_000
    self.assertFalse(self.request(NOW + 100_000_000))

  def test_vetoes(self):
    for obj, field, value in ((self.ps, 'heartbeatLost', True), (self.ps, 'safetyRxChecksInvalid', True),
                              (self.ps, 'alternativeExperience', 0), (self.ps, 'safetyParam', 1),
                              (self.cs, 'stockLkas', True), (self.cs, 'steeringPressed', True), (self.cs, 'wrxStandbyDrive', False),
                              (self.cs.cruiseState, 'wrxMainQualified', False), (self.mads, 'active', False),
                              (self.sm['driverMonitoringState'], 'lockout', True), (self.sm['driverMonitoringState'], 'alertLevel', 'three'),
                              (self.mads, 'state', 'overriding'), (self.mads, 'state', 'softDisabling')):
      with self.subTest(field=field):
        original = getattr(obj, field)
        setattr(obj, field, value)
        self.assertFalse(self.control().latActive)
        setattr(obj, field, original)
        self.assertEqual(standby_status(self.sm, self.cp, NOW), (NOW, False))

  def test_stale_or_mismatched(self):
    for service in ('selfdriveStateSP', 'selfdriveState', 'carState', 'driverMonitoringState', 'pandaStates', 'modelV2'):
      for delta in (-150_000_000, 1):
        self.sm.logMonoTime[service] = NOW + delta
        self.assertFalse(self.control().latActive, service)
      self.sm.logMonoTime[service] = NOW
      self.sm.valid[service] = False
      self.assertFalse(self.control().latActive, service)
      self.sm.valid[service] = True
    self.sm.logMonoTime['selfdriveStateSP'] -= 1
    self.assertFalse(self.control().latActive)

  def test_monitoring_during_independent_shift(self):
    self.cs.gearShifter = 'neutral'
    self.cs.wrxStandbyDrive = False
    self.cs.carNotReady = self.cs.wrxStandbyShift = True
    self.sm['driverStateV2'] = log.DriverStateV2.new_message()
    self.sm['modelV2'].meta.disengagePredictions.brakeDisengageProbs = [0.]
    dm = DriverMonitoring()
    with patch.object(dm, '_update_states'), patch.object(dm, '_update_events') as events:
      dm.run_step(self.sm)
      self.assertTrue(events.call_args.kwargs['op_engaged'])
      self.assertFalse(events.call_args.kwargs['wrong_gear'])
      self.cs.carNotReady = False
      dm.run_step(self.sm)
      self.assertTrue(events.call_args.kwargs['wrong_gear'])
      self.assertFalse(self.control().latActive)

  def test_shift_release_needs_a_consistent_state(self):
    self.cs.gearShifter = 'unknown'
    self.cs.wrxStandbyDrive = False
    self.cs.wrxStandbyShift = True
    self.assertFalse(self.cs.wrxShiftRelease)
    self.assertFalse(self.control().latActive)
    self.cs.wrxShiftRelease = True
    self.sm['driverStateV2'] = log.DriverStateV2.new_message()
    self.sm['modelV2'].meta.disengagePredictions.brakeDisengageProbs = [0.]
    dm = DriverMonitoring()
    with patch.object(dm, '_update_states'), patch.object(dm, '_update_events') as events:
      for field, value in (('gearShifter', 'neutral'), ('gearShifter', 'reverse'), ('carNotReady', True),
                           ('wrxStandbyShift', False), ('brakePressed', True), ('blockPcmEnable', True)):
        with self.subTest(field=field, value=value):
          original = getattr(self.cs, field)
          setattr(self.cs, field, value)
          dm.run_step(self.sm)
          self.assertTrue(events.call_args.kwargs['op_engaged'])
          self.assertTrue(events.call_args.kwargs['wrong_gear'])
          cc = self.control()
          self.assertFalse(cc.latActive or cc.wrxMadsMonoTime)
          setattr(self.cs, field, original)
      dm.run_step(self.sm)
      self.assertTrue(events.call_args.kwargs['op_engaged'])
      self.assertFalse(events.call_args.kwargs['wrong_gear'])
    cc = self.control()
    self.assertTrue(cc.latActive)
    self.assertEqual(cc.wrxMadsMonoTime, NOW)
    self.assertFalse(cc.enabled or cc.longActive)

  def test_shift_release_does_not_replace_live_permission(self):
    self.cs.gearShifter = 'unknown'
    self.cs.wrxStandbyDrive = False
    self.cs.wrxStandbyShift = self.cs.wrxShiftRelease = True
    self.assertTrue(self.control().latActive)
    self.sm.logMonoTime['carState'] = NOW - 100_000_000
    self.assertFalse(self.control().latActive)
    self.sm.logMonoTime['carState'] = NOW
    self.sm['driverMonitoringState'].lockout = True
    self.assertFalse(self.control().latActive)
    self.sm['driverMonitoringState'].lockout = False
    self.ps.controlsAllowedMads = False
    self.assertFalse(self.control().latActive)
    self.ps.controlsAllowedMads = True
    # Expired flags must be cleared before normal drive can replace the wait.
    self.cs.gearShifter = 'drive'
    self.cs.wrxStandbyDrive = True
    self.assertFalse(self.control().latActive)
    self.cs.wrxStandbyShift = False
    self.assertFalse(self.control().latActive)
    self.cs.wrxShiftRelease = False
    self.assertTrue(self.control().latActive)

  def test_shift_pause_cannot_authorize_steering(self):
    self.cs.gearShifter = 'neutral'
    self.cs.wrxStandbyDrive = False
    self.cs.wrxShiftPause = True
    self.cs.blockPcmEnable = True
    self.assertFalse(self.control().latActive)
    # A retained session cannot use conflicting shift or drive signals.
    self.cs.blockPcmEnable = False
    self.cs.gearShifter = 'unknown'
    self.cs.wrxStandbyShift = self.cs.wrxShiftRelease = True
    self.assertFalse(self.control().latActive)
    self.cs.wrxStandbyShift = self.cs.wrxShiftRelease = False
    self.cs.gearShifter = 'drive'
    self.cs.wrxStandbyDrive = True
    self.assertFalse(self.control().latActive)
    self.cs.wrxShiftPause = False
    self.assertTrue(self.control().latActive)

  def test_driver_monitoring_while_overriding(self):
    self.cs.gearShifter = 'unknown'
    self.mads.state = 'overriding'
    self.sm['driverStateV2'] = log.DriverStateV2.new_message()
    self.sm['modelV2'].meta.disengagePredictions.brakeDisengageProbs = [0.]
    dm = DriverMonitoring()
    with patch.object(dm, '_update_states') as states, patch.object(dm, '_update_events') as events:
      dm.run_step(self.sm)
      self.assertTrue(states.call_args.kwargs['op_engaged'])
      self.assertTrue(events.call_args.kwargs['op_engaged'])
      self.assertFalse(events.call_args.kwargs['wrong_gear'])
      self.sm['selfdriveState'].wrxMadsEngaged = False
      dm.run_step(self.sm)
      self.assertFalse(events.call_args.kwargs['op_engaged'])
