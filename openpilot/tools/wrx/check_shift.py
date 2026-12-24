"""Replay through the WRX session, controlsd, angle controller and both C safety copies."""
import unittest

from opendbc.car import structs
from opendbc.car.subaru.values import CAR
from opendbc.car.subaru.wrx_mads import Restart, WrxContinuityInterface, WrxTouchInterface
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
        self.check_release(speed, 3)
        self.check_in_gear(speed)

  def check_release(self, speed, cycles):
    for _ in range(cycles):
      self.assertTrue(all(self.cycle(True, extra=wheels(speed, 0))))
      self.assertTrue(self.mads_session.enabled)
      cs = self.ci.CS.out
      self.assertTrue(cs.wrxStandbyShift)
      self.assertTrue(cs.wrxShiftRelease)
      self.assertFalse(cs.wrxShiftPause or cs.wrxStandbyDrive or cs.carNotReady)
      self.assertEqual(cs.gearShifter, 'unknown')

  def check_in_gear(self, speed):
    self.assertTrue(all(self.cycle(True, extra=wheels(speed, 2))))
    cs = self.ci.CS.out
    self.assertTrue(cs.wrxStandbyDrive)
    self.assertFalse(cs.wrxStandbyShift or cs.wrxShiftRelease or cs.wrxShiftPause)

  def check_down(self, neutral):
    self.assertTrue(all(self.cycle(True, extra=wheels(72, 0, True, neutral))))
    cs = self.ci.CS.out
    self.assertTrue(cs.wrxStandbyShift and cs.carNotReady)
    self.assertFalse(cs.wrxStandbyDrive or cs.wrxShiftRelease or cs.wrxShiftPause)

  def check_withdrawn(self, clutch=False, neutral=False, brake=False, gear=0):
    self.assertFalse(any(self.cycle(True, extra=wheels(72, gear, clutch, neutral), brake=brake)))
    cs = self.ci.CS.out
    self.assertFalse(cs.wrxStandbyShift or cs.wrxShiftRelease or cs.wrxShiftPause)

  def test_gear_indication_deadline(self):
    self.moving()
    for neutral in (False, True, False):
      self.check_down(neutral)
    self.check_release(72, 5)  # 0 through 240 ms following clutch release.
    self.assertEqual(self.tick % 2, 0)  # 250 ms is an actual steering send.
    self.check_withdrawn()
    self.check_withdrawn(clutch=True)
    self.check_in_gear(72)

  def test_release_without_neutral_witness(self):
    self.moving()
    self.check_down(False)
    self.check_withdrawn()
    self.check_withdrawn(clutch=True, neutral=True)
    self.check_withdrawn(clutch=True)
    self.check_withdrawn()
    self.check_in_gear(72)

  def test_brake_during_release_prevents_rearm(self):
    self.moving()
    for neutral in (False, True, False):
      self.check_down(neutral)
    self.check_release(72, 1)
    self.check_withdrawn(brake=True)
    self.check_withdrawn()
    self.check_withdrawn(clutch=True)
    self.check_in_gear(72)

  def check_neutral_pause(self, cycles):
    for _ in range(cycles):
      self.assertFalse(any(self.cycle(True, extra=wheels(72, 0, False, True))))
      self.assertTrue(self.mads_session.enabled)
      self.assertFalse(self.fx.sm['carControl'].latActive)
      cs = self.ci.CS.out
      self.assertTrue(cs.wrxShiftPause and cs.blockPcmEnable)
      self.assertEqual(cs.gearShifter, 'neutral')
      self.assertFalse(cs.carNotReady or cs.wrxStandbyDrive or cs.wrxStandbyShift or cs.wrxShiftRelease)

  def test_double_clutch_neutral_pause(self):
    for gap in (50, 100):
      with self.subTest(gap_ms=gap):
        self.moving()
        self.check_down(False)
        self.check_down(True)
        self.check_neutral_pause(gap // 50)
        # The source timestamp trails CAN by 1 ms. A send on the second
        # press itself must still be inactive until a newer publication.
        same_tick_send = self.tick % 2 == 0
        requests = self.cycle(True, extra=wheels(72, 0, True, True))
        self.assertEqual(requests, [False, True, True] if same_tick_send else [True, True])
        self.check_down(False)
        self.check_release(72, 3)
        self.check_in_gear(72)

  def test_double_clutch_invalid_pause_cannot_rearm(self):
    for reason in ('expired', 'gear_at_release', 'gear_at_press', 'neutral_cleared', 'brake'):
      with self.subTest(reason=reason):
        self.moving()
        self.check_down(False)
        self.check_down(True)
        if reason == 'gear_at_release':
          self.check_withdrawn(neutral=True, gear=2)
        elif reason == 'brake':
          self.check_withdrawn(neutral=True, brake=True)
        else:
          self.check_neutral_pause(3 if reason == 'expired' else 1)
          if reason == 'neutral_cleared':
            self.check_withdrawn()
        self.check_withdrawn(clutch=True, neutral=True, gear=2 if reason == 'gear_at_press' else 0)
        self.check_withdrawn(clutch=True)
        self.check_withdrawn()

  def test_double_clutch_requires_intervening_inactive_command(self):
    self.moving()
    self.check_down(False)
    self.check_down(True)
    # Two edges in the same drain cannot count as a completed withdrawal.
    release = self.pack("Cruise_Status", 1, wheels(72, 0)["Cruise_Status"])
    press = self.pack("Cruise_Status", 1, wheels(72, 0, True)["Cruise_Status"])
    self.check_edge([release, press], False)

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


class TestTouchShift(TestRestartShift):
  """Every shift and restart policy also holds for the interface that keeps brief touches."""
  mads_interface = WrxTouchInterface


class TestTouch(ShiftHarness):
  mads_interface = WrxTouchInterface

  @classmethod
  def setUpClass(cls):
    cls.safety = libsafety_py.ffi.dlopen(libsafety_py._build_libsafety(wrx_continuity=True))

  def touch(self, torque, extra=None, acc=False):
    return self.cycle(True, acc=acc, extra={"Steering_Torque": {"Steer_Torque_Sensor": torque}, **(extra or {})})

  def test_brief_touch_keeps_steering(self):
    # At 14:37:03 on route 2b, one light touch in a corner released the wheel.
    # cycle() is 50 ms and checks every frame against both Panda copies.
    for acc in (False, True):
      for torque in (86, -86, 150, -150):
        with self.subTest(acc=acc, torque=torque):
          self.engage()
          self.assertTrue(all(self.touch(0, acc=acc)))
          self.assertTrue(all(self.touch(torque, acc=acc)))
          self.assertFalse(self.ci.CS.out.steeringPressed)
          self.assertTrue(all(self.touch(0, acc=acc)))

  def test_sustained_touch_withdraws_before_the_panda_deadline(self):
    self.engage()
    for _ in range(2):  # the first 100 ms
      self.assertTrue(all(self.touch(86)))
    # cycle() fails on any rejected frame, so this is a clean withdrawal.
    for _ in range(20):
      self.assertFalse(any(self.touch(86)))
      self.assertTrue(self.ci.CS.out.steeringPressed)
    self.assertTrue(self.mads_session.active)

  def test_hard_push_releases_at_once(self):
    for first in (0, 86):
      for sign in (1, -1):
        with self.subTest(first=first, sign=sign):
          self.engage()
          self.assertTrue(all(self.touch(first * sign)))
          self.assertFalse(any(self.touch(151 * sign)))
          self.assertTrue(self.ci.CS.out.steeringPressed)

  def test_repeated_touches_release(self):
    self.engage()
    results = [self.touch(torque) for torque in (86, 0, 86)]
    self.assertTrue(all(results[0] + results[1]))
    self.assertFalse(all(results[2]))

  def test_touch_cannot_resume_after_release(self):
    self.engage()
    self.assertFalse(any(self.touch(151)))
    for torque in (86, 81, 86, 41, 80):
      self.assertFalse(any(self.touch(torque)))
    for _ in range(3):
      self.assertFalse(any(self.touch(0)))
    self.assertTrue(any(self.touch(0)))
    self.assertTrue(all(self.touch(0)))

  def test_touch_without_confirmed_gear_withdraws_under_acc(self):
    self.engage()
    self.assertTrue(all(self.touch(0, acc=True)))
    self.assertFalse(any(self.touch(86, {"Cruise_Status": {"WRX_Gear_Indicator": 0}}, acc=True)))

  def test_touch_with_clutch_withdraws(self):
    self.engage()
    self.assertTrue(all(self.touch(86)))
    clutch = {"Cruise_Status": {"WRX_Gear_Indicator": 4, "Clutch_Depressed": 1}}
    self.assertFalse(any(self.touch(86, clutch)))


class TestTouch2026(TestTouch):
  platform = CAR.SUBARU_WRX_2026


class TestTouchShift2026(TestTouchShift):
  platform = CAR.SUBARU_WRX_2026


if __name__ == "__main__":
  unittest.main()
