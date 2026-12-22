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
from openpilot.selfdrive.car.wrx_mads import standby_source, update_permission
from openpilot.selfdrive.controls import controlsd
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

  def control(self):
    with patch('time.monotonic', return_value=1.0):
      cc, _ = self.ctrl.state_control()
    self.sm['carControl'] = cc
    self.sm.updated['carControl'] = self.sm.valid['carControl'] = self.sm.alive['carControl'] = True
    self.sm.logMonoTime['carControl'] = NOW
    return cc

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
        self.assertEqual(standby_source(self.sm, self.cp, NOW), NOW)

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
