import struct
from types import SimpleNamespace
import unittest

from opendbc.can import CANPacker
from opendbc.car import structs
from opendbc.car.subaru.interface import CarInterface
from opendbc.car.subaru.subarucan import subaru_checksum
from opendbc.car.subaru.values import CAR
from opendbc.car.subaru.wrx_controller import WrxController
from opendbc.safety import ALTERNATIVE_EXPERIENCE as AE
from openpilot.cereal import log
from openpilot.selfdrive.car.tests.wrx_rx_witness import pack_witness, recompute_proposal, snapshot_controller

STATE = 1_000_000_000
ACK = STATE + 1_000_000
CONTROL = ACK + 1
CHECK = STATE + 10_000_000
CAMERA = 7_000_000_000  # Deliberately distinct BOOTTIME epoch.
DECISION = CAMERA + 11_000_000


def control_event(target=1., *, state=STATE, stamp=CONTROL, enabled=False):
  msg = log.Event.new_message(valid=True, logMonoTime=stamp, wrxControlStateMonoTime=state)
  cc = msg.init('carControl')
  cc.latActive = True
  cc.enabled = enabled
  cc.actuators.steeringAngleDeg = target
  return msg


def monitor_event(stamp=CHECK - 150_000_000):
  msg = log.Event.new_message(valid=True, logMonoTime=stamp)
  msg.init('driverMonitoringState')
  return msg


class TestWrxRxWitness(unittest.TestCase):
  def setUp(self):
    cp = CarInterface.get_non_essential_params(CAR.SUBARU_WRX_2024)
    cp.alternativeExperience = AE.ENABLE_MADS
    self.controller = WrxController(cp)
    self.packer = CANPacker('subaru_global_2017_generated')
    cs = structs.CarState(canValid=True, gearShifter='drive', vEgo=25., vEgoRaw=25.)
    cs.cruiseState.available = True
    self.state = SimpleNamespace(out=cs, wrx_camera=(CAMERA, 15), wrx_camera_ambiguous=False)
    original = control_event(stamp=STATE - 1)
    self.assertEqual(self.controller.update(self.packer, original.carControl, self.state, CAMERA + 1)[1], [])
    self.state.wrx_camera = None
    self.snapshot = snapshot_controller(self.controller)
    (addr, self.proposal, bus), = self.controller.update(self.packer, original.carControl, self.state, DECISION)[1]
    self.assertEqual((addr, bus, self.proposal[1]), (0x124, 0, 0x10))
    self.control = control_event().as_reader()
    self.monitor = monitor_event().as_reader()
    self.recomputed = self.repeat()

  def repeat(self, **changes):
    args = {'snapshot': self.snapshot, 'packer': self.packer, 'state': self.state, 'decision_ns': DECISION, 'control': self.control}
    return recompute_proposal(**(args | changes))

  def witness(self, **changes):
    args = {'state_ns': STATE, 'after_ns': STATE, 'ack_ns': ACK, 'checked_ns': CHECK, 'enabled': False,
            'control': self.control, 'monitor': self.monitor, 'stage_age_us': 11000, 'proposal': self.proposal, 'recomputed': self.recomputed}
    return pack_witness(**(args | changes))

  def test_exact_layout_and_inclusive_boundaries(self):
    self.assertEqual(self.recomputed, self.proposal)
    for age in (10000, 19999):
      raw = self.witness(after_ns=ACK, stage_age_us=age)
      self.assertEqual(len(raw), 64)
      self.assertEqual(struct.unpack('<QQQQQQII8s', raw),
                       (STATE, ACK, ACK, CONTROL, CHECK, CHECK - 150_000_000, age, 0x31585257, self.proposal))
    self.assertIsNotNone(self.witness(checked_ns=CONTROL, monitor=monitor_event(CONTROL).as_reader()))
    self.assertIsNotNone(self.witness(control=control_event(enabled=True).as_reader(), enabled=True))

  def test_compare_bounded_bytes_instead_of_float_targets(self):
    controls = [control_event(angle).as_reader() for angle in (10., 30.)]
    proposal, recomputed = [self.repeat(control=c) for c in controls]
    self.assertIsNotNone(self.witness(control=controls[1], proposal=proposal, recomputed=recomputed))

  def test_no_mutation_or_reuse_of_second_update(self):
    self.assertIsNot(self.controller.filter, self.snapshot.filter)
    self.packer.counters[0x124] = 12
    before = (self.controller.last, self.controller.filter.x, self.snapshot.filter.x, self.snapshot.pending)
    self.assertEqual(self.repeat(), self.proposal)
    other = self.repeat(control=control_event(-10.).as_reader())
    self.assertIsNotNone(other)
    self.assertNotEqual(other, self.proposal)
    self.assertIsNone(self.witness(recomputed=other))
    self.assertEqual(self.repeat(), self.proposal)
    self.assertEqual(before, (self.controller.last, self.controller.filter.x, self.snapshot.filter.x, self.snapshot.pending))
    self.assertEqual(self.packer.counters[0x124], 12)
    self.assertIsNone(self.repeat(snapshot=self.controller))

  def test_recomputation_respects_original_limits(self):
    for invalid in (STATE, CAMERA + 9_999_999, CAMERA + 20_000_000):
      self.assertIsNone(self.repeat(decision_ns=invalid))
    self.state.wrx_camera = (CAMERA, 15)
    self.assertIsNone(self.repeat())
    self.state.wrx_camera = None
    self.state.wrx_camera_ambiguous = True
    self.assertIsNone(self.repeat())
    self.state.wrx_camera_ambiguous = False
    self.state.out.steeringPressed = True
    self.assertIsNone(self.repeat())

  def test_time_order_and_epoch(self):
    for field, values in {
      'state_ns': (0, STATE - 1, STATE + 1, float(STATE)),
      'after_ns': (STATE - 1, ACK + 1),
      'ack_ns': (STATE - 1, CONTROL, CONTROL + 1),
      'checked_ns': (CONTROL - 1, CHECK + 1, DECISION, 1 << 64),
      'stage_age_us': (9999, 20000, 10000.0, None),
    }.items():
      for value in values:
        with self.subTest(field=field, value=value):
          self.assertIsNone(self.witness(**{field: value}))
    for control in (control_event(state=STATE + 1), control_event(stamp=ACK), control_event(stamp=CHECK + 1)):
      self.assertIsNone(self.witness(control=control.as_reader()))
    for stamp in (0, CHECK - 150_000_001, CHECK + 1):
      self.assertIsNone(self.witness(monitor=monitor_event(stamp).as_reader()))

  def test_controls_and_monitor_vetoes(self):
    for field in ('latActive', 'longActive', 'cancel', 'driverMonitoringEscalation', 'invalid'):
      msg = control_event()
      if field == 'invalid':
        msg.valid = False
      elif field == 'cancel':
        msg.carControl.cruiseControl.cancel = True
      else:
        setattr(msg.carControl, field, field != 'latActive')
      self.assertIsNone(self.witness(control=msg.as_reader()))
      self.assertIsNone(self.repeat(control=msg.as_reader()))
    for control in (None, self.monitor, control_event(enabled=True), control_event(float('nan')), control_event(float('inf'))):
      self.assertIsNone(self.witness(control=control))
    for field in ('lockout', 'alwaysOnLockout', 'noResponseForceDecel', 'invalid'):
      msg = monitor_event()
      if field == 'invalid':
        msg.valid = False
      else:
        setattr(msg.driverMonitoringState, field, True)
      self.assertIsNone(self.witness(monitor=msg.as_reader()))
    for monitor in (None, self.control):
      self.assertIsNone(self.witness(monitor=monitor))

  def test_corrupt_equal_bytes_cannot_witness(self):
    for pos, mask in ((0, 1), (1, 16), (1, 32), (2, 1), (3, 2), (4, 1), (7, 2), (7, 16)):
      data = bytearray(self.proposal)
      data[pos] ^= mask
      if pos:
        data[0] = subaru_checksum(0x124, None, data)
      self.assertIsNone(self.witness(proposal=bytes(data), recomputed=bytes(data)))
    for angle in (190.01, -190.01):
      _, data, _ = self.packer.make_can_msg('ES_LKAS_ANGLE', 0, {'COUNTER': 0, 'LKAS_Output': angle, 'LKAS_Request': 1, 'SET_3': 3})
      self.assertIsNone(self.witness(proposal=data, recomputed=data))
    for bad in (None, self.proposal[:-1], self.proposal + b'0', bytes(8)):
      self.assertIsNone(self.witness(proposal=bad, recomputed=bad))
    self.assertIsNone(self.witness(recomputed=None))
