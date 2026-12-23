"""Replay through the WRX session, controlsd, angle controller and both C safety copies."""
import unittest

from opendbc.car import structs
from opendbc.car.subaru.wrx_mads import Restart, WrxContinuityInterface
from opendbc.safety.tests.libsafety import libsafety_py
from openpilot.cereal import log
from openpilot.selfdrive.car.car_events import CarEvents
from openpilot.selfdrive.car.wrx_mads import update_permission
from openpilot.selfdrive.controls.tests import test_wrx_lateral
from openpilot.selfdrive.selfdrived.tests import test_wrx_mads
from openpilot.tools.wrx.check_mads import WrxMadsHarness, packet
from openpilot.tools.wrx.check_restart import wheels
from openpilot.tools.wrx.shift_replay import WrxShiftInterface

E = log.OnroadEvent.EventName


class ShiftHarness(WrxMadsHarness):
  mads_interface = WrxShiftInterface

  @classmethod
  def setUpClass(cls):
    cls.safety = libsafety_py.ffi.dlopen(libsafety_py._build_libsafety(wrx_shift_replay=True))

  def safety_library(self):
    return self.safety

  def start(self, mode=0):
    super().start(mode)
    self.start_session()

  def start_session(self):
    self.fx = test_wrx_lateral.TestWrxLateral()
    self.fx.setUp()
    session = test_wrx_mads.TestWrxMads()
    session.setUp()
    self.sd, self.mads_session = session.sd, session.mads
    self.sd.CP = self.ci.CP
    self.sd.sm['pandaStates'] = [self.fx.ps]
    self.car_events = CarEvents(self.sd.CP)

  def session(self, cs, event):
    sd, mads = self.sd, self.mads_session
    self.fx.ps.controlsAllowedLateral = self.lib.get_controls_allowed_lateral()
    self.fx.ps.controlsAllowedMads = self.lib.safety_controls_allowed_mads()
    sd.events = self.car_events.update(cs, sd.CS_prev, structs.CarControl())
    if cs.brakePressed:
      sd.events.add(E.pedalPressed)
    if cs.steeringPressed:
      sd.events.add(E.steerOverride)
    if event['steering_disengage']:
      sd.events.add(E.steerDisengage)
    sd.enabled, sd.active = sd.state_machine.update(sd.events)
    mads.update(cs, event['valid'])
    sd.CS_prev = cs
    return {"enabled": sd.enabled, "mads_enabled": mads.enabled, "mads_active": mads.active, "lat_active": mads.active}

  def control(self, cs):
    fx, session = self.fx, self.mads_session
    # Use the independent readback following this tick's heartbeat.
    fx.ps.controlsAllowedLateral = self.lib.get_controls_allowed_lateral()
    fx.ps.controlsAllowedMads = self.lib.safety_controls_allowed_mads()
    sm = fx.sm
    sm['carState'] = cs
    sm['selfdriveState'].wrxMadsEngaged = fx.mads.enabled = session.enabled
    sm['selfdriveState'].enabled, sm['selfdriveState'].active = self.sd.enabled, self.sd.active
    fx.mads.active, fx.mads.state = session.active, session.state_machine.state
    # Publication precedes controlsd. A zero-latency float clock can round
    # 2.01 seconds down to 2,009,999,999 ns and create a spurious future packet.
    sm.logMonoTime = dict.fromkeys(sm, self.now - 1_000_000)
    cc = fx.control(self.now)
    update_permission(self.ci, sm, self.now)
    return cc

  def moving(self):
    self.engage()
    self.assertTrue(all(self.cycle(True, extra=wheels(72, 3))))

  def check_edge(self, frames, accepted):
    # Deliver distinct packets to Panda in order, then drain them in one host tick.
    packets = []
    for i, frame in enumerate(frames, 1):
      stamp = self.now + i * 1_000_000
      self.lib.set_timer(stamp // 1000)
      self.assertTrue(self.lib.safety_rx_hook(packet(frame)))
      packets.append((stamp, [frame]))
    cs = self.ci.update(packets)
    self.assertTrue(cs.canValid)
    self.assertFalse(cs.wrxStandbyDrive)
    self.assertEqual(self.lib.safety_tx_hook(packet(self.angle)), accepted)
    self.assertEqual(cs.wrxStandbyShift, accepted)


class TestShift(ShiftHarness):
  def test_brake_release_alone_cannot_arm_clutch_entry(self):
    self.moving()
    self.assertTrue(all(self.cycle(True, brake=True)))
    # A brake release can precede clutch-in without a new steering send.
    # The last accepted request was under braking and cannot arm this shift.
    release = self.pack("Brake_Status", 1, {"Brake": 0})
    down = self.pack("Cruise_Status", 1, wheels(72, 3, True)["Cruise_Status"])
    self.check_edge([release, down], False)

  def test_clutch_edge_with_multiple_status_reports(self):
    for before, after, accepted in (((3,), (), True), ((0,), (), False), ((), (0,), False)):
      with self.subTest(before=before, after=after):
        self.moving()

        def status(gear, clutch=False):
          return self.pack("Cruise_Status", 1, wheels(72, gear, clutch)["Cruise_Status"])

        frames = [status(g) for g in before] + [status(0, True)] + [status(g) for g in after]
        self.check_edge(frames, accepted)
        if accepted:
          self.assertEqual(self.ci._shift.wrx_shift_start, self.now + 2_000_000)

  def test_shift(self):
    self.moving()
    for gear, neutral in [(3, False), (0, False), (0, True), (0, False)]:
      for _ in range(6):
        self.assertTrue(all(self.cycle(True, extra=wheels(72, gear, True, neutral))))
        self.assertNotEqual(self.ci.CS.out.gearShifter, 'drive')
        self.assertFalse(self.ci.CS.out.wrxStandbyDrive)
        self.assertTrue(self.ci.CS.out.wrxStandbyShift)
        self.assertIn(E.wrongGear, self.sd.events.names)
        self.assertFalse(self.lib.get_controls_allowed())
        self.assertTrue(any(self.angle[1][5:7]))
    self.assertTrue(all(self.cycle(True, extra=wheels(72, 4))))
    self.assertFalse(self.ci.CS.out.wrxStandbyShift)

  def test_clutch_release_waits_for_indicated_gear(self):
    self.moving()
    self.assertTrue(all(self.cycle(True, extra=wheels(72, 0, True))))
    for _ in range(4):
      self.assertFalse(any(self.cycle(True, extra=wheels(72, 0))))
      self.assertFalse(self.ci.CS.out.wrxStandbyShift)
      self.assertTrue(self.mads_session.enabled)
    self.assertTrue(all(self.cycle(True, extra=wheels(72, 4))))

  def test_double_clutch_no_second_start(self):
    self.moving()
    for neutral in (False, True):
      self.assertTrue(all(self.cycle(True, extra=wheels(72, 0, True, neutral))))
    for clutch, neutral in ((False, True), (False, True), (True, True), (True, False), (False, False)):
      self.assertFalse(any(self.cycle(True, extra=wheels(72, 0, clutch, neutral))))
      self.assertTrue(self.mads_session.enabled)
    self.assertTrue(all(self.cycle(True, extra=wheels(72, 2))))

  def test_timeout(self):
    self.moving()
    for _ in range(60):
      self.assertTrue(all(self.cycle(True, extra=wheels(72, 0, True))))
    for _ in range(4):
      self.assertFalse(any(self.cycle(True, extra=wheels(72, 0, True))))

  def test_no_prior_request(self):
    self.start()
    for _ in range(3):
      self.cycle(False)
    down = wheels(72, 0, True)
    self.cycle(True, pulse=True, extra=down)
    for _ in range(5):
      self.assertFalse(any(self.cycle(True, extra=down)))
      self.assertFalse(self.ci.CS.out.wrxStandbyShift)

  def test_clutch_to_stop(self):
    self.moving()
    self.assertTrue(all(self.cycle(True, extra=wheels(28, 2))))
    self.assertTrue(all(self.cycle(True, extra=wheels(28, 0, True))))
    for speed in (25, 28, 0, 36):
      self.assertFalse(any(self.cycle(True, extra=wheels(speed, 0, True))))
      self.assertFalse(self.ci.CS.out.wrxStandbyShift)

  def test_rejected_angle_requires_recovery_in_gear(self):
    for at_entry in (True, False):
      with self.subTest(at_entry=at_entry):
        self.moving()
        down = wheels(72, 0, True)
        if not at_entry:
          self.assertTrue(all(self.cycle(True, extra=down)))
        self.assertFalse(any(self.cycle(True, extra=down, feedback=[(0x124, self.angle[1], 0xC0)])))
        self.assertFalse(any(self.cycle(True, extra=down, feedback=[(0x124, self.angle[1], 0x80)])))
        self.assertFalse(self.ci.CS.out.wrxStandbyShift)
        self.assertTrue(all(self.cycle(True, extra=wheels(72, 4))))

  def test_expired_request_cannot_start_or_extend_shift(self):
    self.moving()
    down = wheels(72, 0, True)
    self.assertTrue(all(self.cycle(True, extra=down)))
    self.ci._last_request = self.now - 90_000_000  # Next update is exactly 100 ms.
    self.assertFalse(any(self.cycle(True, extra=down)))
    self.assertFalse(self.ci.CS.out.wrxStandbyShift)

  def test_deadline_between_update_and_apply(self):
    self.moving()
    for _ in range(2):
      self.assertTrue(all(self.cycle(True, extra=wheels(72, 0, True))))
    self.assertTrue(self.ci.CS.out.wrxStandbyShift)
    cc = self.fx.sm['carControl']
    cc.wrxMadsMonoTime = self.now
    self.ci._shift.wrx_shift_start = self.now - 2_999_000_000
    _, sends = self.ci.apply(cc.as_reader(), self.now + 1_000_000)
    self.assertEqual([data[1] & 16 for addr, data, _ in sends if addr == 0x124], [0])
    self.assertFalse(self.ci._holding)

  def test_withdrawal_lasts_through_clutch_hold(self):
    for reason in ('brake', 'driver', 'cancel', 'eyesight', 'monitoring', 'main', 'reverse', 'ambiguous'):
      with self.subTest(reason=reason):
        self.moving()
        down = wheels(72, 0, True)
        self.assertTrue(all(self.cycle(True, extra=down)))
        self.assertTrue(all(self.cycle(True, extra=down)))
        self.assertEqual(self.tick % 10, 0)  # BodyInfo is sent at 10 Hz.
        fields = {'driver': {'Steering_Torque': {'Steer_Torque_Sensor': 90}},
                  'eyesight': {'ES_LKAS_ANGLE': {'LKAS_Request': 1}},
                  'reverse': {'BodyInfo': {'WRX_Reverse': 1}},
                  'ambiguous': wheels(72, 0, True, direction=3)}
        self.fx.sm['driverMonitoringState'].lockout = reason == 'monitoring'
        self.assertFalse(any(self.cycle(reason != 'main', extra={**down, **fields.get(reason, {})},
                                        brake=reason == 'brake', cancel=reason == 'cancel')))
        self.fx.sm['driverMonitoringState'].lockout = False
        self.assertFalse(any(self.cycle(True, extra=down)))
        self.assertFalse(self.ci.CS.out.wrxStandbyShift)


CombinedInterface = WrxContinuityInterface


class TestRestartShift(ShiftHarness):
  mads_interface = CombinedInterface

  @classmethod
  def setUpClass(cls):
    cls.safety = libsafety_py.ffi.dlopen(libsafety_py._build_libsafety(wrx_continuity=True))

  def launch(self):
    self.moving()
    for _ in range(3):
      self.assertFalse(any(self.cycle(True, extra=wheels(0, 0, True))))
    self.assertEqual(self.ci.restart, Restart.STOPPED)
    self.assertFalse(any(self.cycle(True, extra=wheels(4))))
    self.assertTrue(all(self.cycle(True, extra=wheels(12))))
    self.assertEqual(self.ci.restart, Restart.LAUNCH)
    for state in (self.lib.safety_a.state, self.lib.safety_b.state):
      self.assertEqual(state.wrx_restart, Restart.LAUNCH.value)

  def test_entry_hold_and_unqualified_reentry(self):
    self.start()
    below, above = wheels(282 * 0.057), wheels(283 * 0.057)
    for _ in range(3):
      self.assertFalse(any(self.cycle(False, extra=below)))
    self.assertFalse(any(self.cycle(True, pulse=True, extra=below)))
    self.assertFalse(any(self.cycle(True, extra=below)))
    self.assertEqual(self.ci.restart, Restart.WAIT)
    for _ in range(10):
      self.cycle(True, extra=above)
    self.assertTrue(all(self.cycle(True, extra=above)))
    self.assertTrue(all(self.cycle(True, extra=wheels(85 * 0.057), brake=True)))
    self.assertFalse(any(self.cycle(True, extra=wheels(84 * 0.057))))
    self.assertEqual(self.ci.restart, Restart.MOVING)
    self.assertFalse(any(self.cycle(True, extra=wheels(12))))
    # Raw speed has crossed entry but the filtered estimate is still below it.
    self.assertFalse(any(self.cycle(True, extra=wheels(18))))
    self.assertGreater(self.ci.CS.out.vEgoRaw, self.ci.ENTRY_SPEED)
    self.assertLess(self.ci.CS.out.vEgo, self.ci.ENTRY_SPEED)
    self.cycle(True, extra=wheels(18))
    self.assertTrue(all(self.cycle(True, extra=wheels(18))))

  def test_launch_and_repeated_creep(self):
    self.launch()
    for _ in range(2):
      self.assertFalse(any(self.cycle(True, extra=wheels(84 * 0.057))))
      self.assertEqual(self.ci.restart, Restart.CREEP)
      self.assertFalse(any(self.cycle(True, extra=wheels(85 * 0.057), brake=True)))
      self.assertEqual(self.ci.restart, Restart.LAUNCH)
      self.assertTrue(all(self.cycle(True, extra=wheels(9))))
    self.assertTrue(all(self.cycle(True, extra=wheels(18))))
    self.assertEqual(self.ci.restart, Restart.MOVING)
    self.assertFalse(any(self.cycle(True, extra=wheels(12, 0, True))))
    self.assertFalse(any(self.cycle(True, extra=wheels(12, 1))))

  def test_wheel_crossing_and_clutch_edge_order(self):
    for wheels_first in (False, True):
      with self.subTest(wheels_first=wheels_first):
        self.launch()
        wheel = self.pack("Wheel_Speeds", 1, wheels(34)["Wheel_Speeds"])
        down = self.pack("Cruise_Status", 1, wheels(34, 0, True)["Cruise_Status"])
        self.check_edge([wheel, down] if wheels_first else [down, wheel], wheels_first)

  def test_first_to_second_below_16_mph(self):
    # The WRX reported 14.4 and 15.9 mph at clutch-in and zero gear for
    # another 150 ms after release. Keep that wait separate from clutch-down.
    for speed, ticks in ((23.2, 42), (25.5, 39)):
      with self.subTest(kph=speed):
        self.moving()
        self.assertTrue(all(self.cycle(True, extra=wheels(speed, 1))))
        for i in range(ticks):
          self.assertTrue(all(self.cycle(True, extra=wheels(speed, 0, True, neutral=i == 6))))
          self.assertTrue(self.ci.CS.out.wrxStandbyShift)
          self.assertFalse(self.ci.CS.out.wrxStandbyDrive)
        for _ in range(3):
          self.assertFalse(any(self.cycle(True, extra=wheels(speed, 0))))
          self.assertTrue(self.mads_session.enabled)
        self.assertTrue(all(self.cycle(True, extra=wheels(speed, 2))))

  def test_clutch_speed_boundary_and_no_rearm(self):
    for entered in (False, True):
      with self.subTest(entered=entered):
        self.moving()
        self.assertTrue(all(self.cycle(True, extra=wheels(23, 1))))
        if entered:
          self.assertTrue(all(self.cycle(True, extra=wheels(283 * 0.057, 0, True))))
        for speed in (282 * 0.057, 23, 36):
          self.assertFalse(any(self.cycle(True, extra=wheels(speed, 0, True))))
          self.assertFalse(self.ci.CS.out.wrxStandbyShift)
        self.assertTrue(all(self.cycle(True, extra=wheels(36, 2))))

  def test_clutch_edge_while_accelerating_in_gear(self):
    # A rolling session can be active below 10 mph. A later wheel sample
    # in the same CAN batch must not qualify an earlier clutch press.
    for wheels_first in (False, True):
      with self.subTest(wheels_first=wheels_first):
        self.moving()
        self.assertTrue(all(self.cycle(True, extra=wheels(282 * 0.057, 1))))
        self.assertEqual(self.ci.restart, Restart.MOVING)
        wheel = self.pack("Wheel_Speeds", 1, wheels(34)["Wheel_Speeds"])
        down = self.pack("Cruise_Status", 1, wheels(34, 0, True)["Cruise_Status"])
        self.check_edge([wheel, down] if wheels_first else [down, wheel], wheels_first)

  def test_low_speed_shift_withdrawal(self):
    for reason in ('brake', 'override', 'eyesight', 'reverse', 'monitoring'):
      with self.subTest(reason=reason):
        self.moving()
        self.assertTrue(all(self.cycle(True, extra=wheels(23, 1))))
        down = wheels(23, 0, True)
        self.assertTrue(all(self.cycle(True, extra=down)))
        self.assertEqual(self.tick % 10, 0)
        veto = {'override': {'Steering_Torque': {'Steer_Torque_Sensor': 90}},
                'eyesight': {'ES_LKAS_ANGLE': {'LKAS_Request': 1}},
                'reverse': {'BodyInfo': {'WRX_Reverse': 1}}}
        self.fx.sm['driverMonitoringState'].lockout = reason == 'monitoring'
        self.assertFalse(any(self.cycle(True, extra={**down, **veto.get(reason, {})}, brake=reason == 'brake')))
        self.fx.sm['driverMonitoringState'].lockout = False
        self.assertFalse(any(self.cycle(True, extra=down)))
        self.assertFalse(self.ci.CS.out.wrxStandbyShift)

  def test_launch_is_not_a_rolling_shift(self):
    self.launch()
    self.assertFalse(any(self.cycle(True, extra=wheels(12, 0, True))))
    self.assertTrue(all(self.cycle(True, extra=wheels(12, 2))))
    self.assertTrue(all(self.cycle(True, extra=wheels(36, 2))))
    self.assertEqual(self.ci.restart, Restart.MOVING)
    self.assertTrue(all(self.cycle(True, extra=wheels(28, 2))))
    self.assertTrue(all(self.cycle(True, extra=wheels(28, 0, True))))
    self.assertFalse(any(self.cycle(True, extra=wheels(28, 0))))
    self.assertFalse(any(self.cycle(True, extra=wheels(14, 3))))
    self.assertTrue(all(self.cycle(True, extra=wheels(28, 3))))
    self.assertTrue(all(self.cycle(True, extra=wheels(36, 3))))


if __name__ == "__main__":
  unittest.main()
