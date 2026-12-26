"""Replay shifts, braking and coasting through the WRX session, controlsd, angle controller and both C safety copies."""
from itertools import pairwise
import unittest

from opendbc.car import structs
from opendbc.car.subaru.values import CAR
from opendbc.car.subaru.wrx_mads import WrxDriveInterface
from opendbc.safety.tests.libsafety import libsafety_py
from openpilot.cereal import log
from openpilot.selfdrive.car.car_events import CarEvents
from openpilot.selfdrive.car.wrx_mads import update_permission
from openpilot.selfdrive.controls.tests import test_wrx_lateral
from openpilot.selfdrive.selfdrived.tests import test_wrx_mads
from openpilot.tools.wrx.check_mads import WrxMadsHarness
from openpilot.tools.wrx.check_restart import wheels

E = log.OnroadEvent.EventName
# Gear, clutch, neutral. A press, the lever in neutral, coasting with the
# clutch up, and the delay before the car reports the new gear.
COASTING = ((3, True, False), (0, True, False), (0, True, True), (0, False, True), (0, False, False))
KPH = 1.609344


class DriveHarness(WrxMadsHarness):
  mads_interface = WrxDriveInterface

  @classmethod
  def setUpClass(cls):
    cls.safety = libsafety_py.ffi.dlopen(libsafety_py._build_libsafety(wrx_continuity=True))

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
    if self.mads:
      # The unit fixture assumes Remain Active.
      self.mads_session.steering_mode_on_brake = self.ci.brake_mode
      self.mads_session.enabled_toggle = True
      self.fx.ps.alternativeExperience = self.fx.cp.alternativeExperience = self.ci.CP.alternativeExperience
      sm, self.fx.ctrl = self.fx.sm, self.fx.controls(self.ci.brake_mode)
      self.fx.ctrl.sm = sm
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

  def check(self, active, speed, state=(3, False, False), extra=None, **kwargs):
    # cycle() also fails if either safety copy rejects any frame.
    self.assertEqual(set(self.cycle(True, extra={**wheels(speed, *state), **(extra or {})}, **kwargs)), {active}, (speed, state))
    self.assertFalse(self.lib.get_controls_allowed())
    if active:
      cs = self.ci.CS.out
      self.assertTrue(cs.wrxStandbyDrive)
      self.assertEqual(cs.gearShifter, 'drive')
      self.assertFalse(cs.carNotReady or cs.blockPcmEnable)
      self.assertNotIn(E.wrongGear, self.sd.events.names)


class TestDrive(DriveHarness):
  def test_every_shift_position(self):
    for brake in (False, True):
      with self.subTest(brake=brake):
        self.moving()
        for state in (*COASTING, (4, False, False)):
          for _ in range(3):
            self.check(True, 72, state, brake=brake)

  def test_brake_and_clutch_in_either_order(self):
    for speed in (20, 40, 110):  # 12, 25 and 68 mph
      for first, second in (((3, False, False), True), ((0, True, False), False)):
        with self.subTest(speed=speed, brake_first=second):
          self.moving()
          self.check(True, speed)
          self.check(True, speed, first, brake=second)
          self.check(True, speed, (0, True, False), brake=True)
          self.check(True, speed, (0, False, True), brake=True)
          self.check(True, speed, (0, False, True))
          self.check(True, speed, (2, False, False))

  def test_recorded_slowdown_stop_and_launch(self):
    # Route 2b, 14:38:48. The clutch went in at 19 mph while braking, the
    # car coasted in neutral with the clutch up, stopped and pulled away.
    self.moving()
    for mph, state in ((19, (3, False, False)), (18, (0, True, False)), (15, (0, True, True)), (12, (0, True, True)),
                       (9, (0, False, True)), (7, (0, False, True)), (5.5, (0, False, True)), (4.5, (0, False, True)), (4, (0, False, True)),
                       (2.5, (0, False, True)), (1.5, (0, False, True)), (1, (0, False, True))):
      for _ in range(6):
        self.check(True, mph * KPH, state, brake=True)
    for mph in (0.6, 0.3, 0):
      for _ in range(3):
        self.check(False, mph * KPH, (0, False, True), brake=True)
        self.assertTrue(self.mads_session.enabled)
    for _ in range(80):
      self.check(False, 0, (0, False, True), brake=True)
    self.assertTrue(self.mads_session.enabled)
    for state in ((0, True, True), (0, True, False)):
      self.check(False, 0, state)
    self.check(False, 0.6 * KPH, (0, True, False))
    # Steering returns while the clutch is still slipping.
    for _ in range(6):
      self.cycle(True, extra=wheels(2 * KPH, 0, True))
    self.check(True, 2 * KPH, (0, True, False))
    self.check(True, 5 * KPH, (0, True, False))
    self.check(True, 7 * KPH, (0, False, False))
    self.check(True, 10 * KPH, (1, False, False))

  def test_long_coast(self):
    self.moving()
    for i in range(200):  # 10 s
      self.check(True, 72, COASTING[i % 5], brake=i % 40 < 20)

  def test_start_with_the_clutch_in(self):
    self.start()
    down = wheels(72, 0, True)
    for _ in range(4):
      self.cycle(False, extra=down)
    self.assertFalse(any(self.cycle(True, pulse=True, extra=down)))
    self.cycle(True, extra=down)
    self.check(True, 72, (0, True, False))

  def test_speed_floors(self):
    self.moving()
    for state in COASTING:
      with self.subTest(state=state):
        self.check(True, 22 * 0.057, state, brake=True)
        self.check(False, 18 * 0.057, state)
        for _ in range(8):
          self.cycle(True, extra=wheels(22 * 0.057, *state))
        self.check(True, 22 * 0.057, state)
        self.check(True, 283 * 0.057, state)

  def test_first_start_from_a_stop(self):
    # Main on at rest. The session has never steered and never saw 10 mph.
    self.start()
    parked = wheels(0, 0, True)
    for _ in range(4):
      self.cycle(False, extra=parked)
    self.assertFalse(any(self.cycle(True, pulse=True, extra=parked)))
    for _ in range(3):
      self.check(False, 0, (0, True, False))
    self.assertTrue(self.mads_session.enabled)
    self.check(False, 0.6 * KPH, (0, True, False))
    for _ in range(6):
      self.cycle(True, extra=wheels(2 * KPH, 1))
    self.check(True, 2 * KPH, (1, False, False))

  def test_startup_dropout_keeps_the_session(self):
    # One wheel reports nothing for a single report on the first roll. The
    # second dropout has no exception and ends the session.
    for gear in ((1, False, False), (0, True, False)):
      with self.subTest(gear=gear):
        self.moving()
        for mph in (8, 5, 3, 2.5):
          for _ in range(8):
            self.cycle(True, extra=wheels(mph * KPH, *gear))
        self.check(True, 2.5 * KPH, gear)
        blank = {**wheels(2.5 * KPH, *gear), 'WRX_Direction': {'State_1': 0, 'State_2': 1, 'State_3': 1, 'State_4': 1}}
        self.assertFalse(all(self.cycle(True, extra=blank)))
        self.assertTrue(self.mads_session.enabled)
        for _ in range(4):
          self.cycle(True, extra=wheels(2.5 * KPH, *gear))
        self.check(True, 2.5 * KPH, gear)
        self.assertFalse(all(self.cycle(True, extra=blank)))
        for _ in range(6):
          self.cycle(True, extra=wheels(2.5 * KPH, *gear))
        self.check(False, 2.5 * KPH, gear)

  def test_rollback_from_a_stop_never_steers(self):
    # Neither the first movement nor a backward report can steer.
    self.moving()
    for _ in range(3):
      self.check(False, 0, (0, True, False))
    for mph in (0.3, 0.6):
      self.check(False, mph * KPH, (0, True, False))
    for mph in (0.8, 1.2, 3):
      self.check(False, mph * KPH, (0, True, False), extra={'WRX_Direction': {f'State_{i}': 3 for i in range(1, 5)}})

  def test_steering_returns_after_an_interruption(self):
    self.moving()
    for _ in range(12):
      self.cycle(True, extra=wheels(8 * KPH, 1))
    self.check(True, 8 * KPH, (1, False, False))
    self.cycle(True, extra={**wheels(8 * KPH, 1), 'Steering_Torque': {'Steer_Torque_Sensor': 200}})
    for _ in range(15):
      self.cycle(True, extra=wheels(8 * KPH, 1))
    self.check(True, 8 * KPH, (1, False, False))

  def test_launch_and_repeated_creep(self):
    self.moving()
    for _ in range(3):
      self.check(False, 0, (0, True, False))
    self.check(False, 18 * 0.057)
    self.check(True, 12)
    for _ in range(2):
      self.check(False, 18 * 0.057)
      # Braking cannot start steering, in gear or not.
      self.check(False, 85 * 0.057, (0, True, False), brake=True)
      self.check(True, 9, (0, True, False))
    self.check(True, 18)

  def test_vetoes_while_coasting(self):
    fields = {'driver': {'Steering_Torque': {'Steer_Torque_Sensor': 151}},
              'eyesight': {'ES_LKAS_ANGLE': {'LKAS_Request': 1}},
              'reverse': {'BodyInfo': {'WRX_Reverse': 1}},
              'rollback': {'WRX_Direction': {f'State_{i}': 3 for i in range(1, 5)}},
              'one wheel': {'WRX_Direction': {'State_1': 1, 'State_2': 1, 'State_3': 3, 'State_4': 1}},
              'unknown gear': {'Cruise_Status': {'WRX_Gear_Indicator': 7, 'Clutch_Depressed': 1}}}
    ends = ('eyesight', 'reverse', 'rollback', 'one wheel', 'unknown gear', 'main')
    for speed in (23, 72):
      for reason in (*fields, 'cancel', 'monitoring', 'main'):
        with self.subTest(speed=speed, reason=reason):
          self.moving()
          for _ in range(2):
            self.check(True, speed, (0, True, False), brake=True)
          while self.tick % 10:  # BodyInfo is sent at 10 Hz.
            self.check(True, speed, (0, True, False), brake=True)
          self.fx.sm['driverMonitoringState'].lockout = reason == 'monitoring'
          extra = {**wheels(speed, 0, True), **fields.get(reason, {})}
          self.assertFalse(any(self.cycle(reason != 'main', extra=extra, brake=True, cancel=reason == 'cancel')))
          self.fx.sm['driverMonitoringState'].lockout = False
          # Nothing resumes under braking, and a lost session needs the switch.
          for _ in range(6):
            self.check(False, speed, (0, True, False), brake=True)
          for _ in range(6):
            self.cycle(True, extra=wheels(speed, 0, True))
          self.assertEqual(any(self.cycle(True, extra=wheels(speed, 0, True))), reason not in ends)

  def test_rejected_angle_while_coasting(self):
    self.moving()
    self.check(True, 72, (0, True, False))
    self.check(False, 72, (0, True, False), feedback=[(0x124, self.angle[1], 0xC0)])
    self.check(True, 72, (0, True, False), feedback=[(0x124, self.angle[1], 0x80)])

  def test_acc_keeps_its_shift_rules_then_hands_over(self):
    self.moving()
    self.assertTrue(all(self.cycle(True, acc=True, extra=wheels(72, 3))))
    # EyeSight cruise continues a shift, but not with the clutch up in neutral.
    self.assertTrue(all(self.cycle(True, acc=True, extra=wheels(72, 0, True, True))))
    self.assertTrue(self.ci.CS.out.carNotReady)
    self.assertEqual(self.ci.CS.out.gearShifter, 'neutral')
    self.assertFalse(any(self.cycle(True, acc=True, extra=wheels(72, 0, False, True))))
    # MADS takes over when EyeSight cruise ends, whatever the driveline reads.
    self.cycle(True, extra=wheels(72, 0, False, True))
    self.check(True, 72, (0, False, True))


class TestNativeSession(WrxMadsHarness):
  """The same slowdown with sunnypilot's own MADS session deciding when to steer."""
  mads_interface = WrxDriveInterface
  safety_library = DriveHarness.safety_library
  setUpClass = DriveHarness.__dict__['setUpClass']

  def test_slowdown_stop_and_launch(self):
    self.engage()
    for _ in range(2):
      for speed, state in ((40, (0, True, False)), (30, (0, True, True)), (20, (0, False, True)), (8, (0, False, True))):
        for _ in range(4):
          self.assertTrue(all(self.cycle(True, brake=True, extra=wheels(speed, *state))))
      for _ in range(80):
        self.assertFalse(any(self.cycle(True, brake=True, extra=wheels(0, 0, False, True))))
      self.assertTrue(self.intent["mads_enabled"])
      self.assertFalse(any(self.cycle(True, extra=wheels(0, 0, True))))
      self.cycle(True, extra=wheels(12, 0, True))
      self.assertTrue(all(self.cycle(True, extra=wheels(12, 0, True))))
      self.assertTrue(all(self.cycle(True, extra=wheels(40, 2))))

  def test_other_brake_modes(self):
    down = wheels(72, 0, True)
    for mode in (1, 2):
      with self.subTest(mode=mode):
        self.engage(mode)
        self.assertTrue(all(self.cycle(True, extra=down)))
        for _ in range(3):
          self.assertFalse(any(self.cycle(True, extra=down, brake=True)))
        self.cycle(True, extra=down)
        self.assertEqual(set(self.cycle(True, extra=down)), {mode == 1})


class TestLkasButton(DriveHarness):
  """The car's LKAS button through the car interface, MADS session, controlsd and Panda."""
  def lkas(self, setting, count=2, **kwargs):
    # Two cycles cover one 10 Hz camera report.
    extra = {**wheels(72, 3), "ES_LKAS_State": {"LKAS_Dash_State": setting}, **kwargs.pop("extra", {})}
    return [r for _ in range(count) for r in self.cycle(True, extra=extra, **kwargs)]

  def settled(self, setting, active, **kwargs):
    self.lkas(setting, **kwargs)
    self.assertEqual(set(self.lkas(setting, 4, **kwargs)), {active}, setting)
    self.assertEqual(self.mads_session.enabled, active)
    self.assertEqual(self.lib.safety_controls_allowed_mads(), active)
    self.assertNotIn(E.invalidLkasSetting, self.sd.events.names)
    self.assertNotIn(E.stockLkas, self.sd.events.names)

  def waiting(self, mode=0):
    self.start(mode)
    for _ in range(6):
      self.assertFalse(any(self.lkas(0)))
    self.assertFalse(self.mads_session.enabled)

  def test_presses(self):
    self.waiting()
    for setting in (1, 0, 1, 0, 1):
      self.settled(setting, bool(setting))

  def test_press_after_cruise_main(self):
    self.moving()
    # Switching on never interrupts the session that main started.
    self.assertTrue(all(self.lkas(1, 6)))
    self.settled(0, False)
    self.settled(1, True)

  def test_panda_status_can_arrive_before_the_press(self):
    # Recorded order on routes 07, 08 and 1d: main had started the session.
    self.moving()
    update = self.ci.update

    def status_first(packets):
      self.ci.lateral_allowed = self.lib.safety_controls_allowed_mads()
      return update(packets)
    self.ci.update = status_first
    self.assertTrue(all(self.lkas(1)))
    for setting, active in ((1, True), (0, False), (1, True), (0, False), (1, True)):
      self.settled(setting, active)

  def test_press_after_panda_lost_the_session(self):
    for wait in (12, 50):  # before and after the permission mismatch limit
      with self.subTest(wait=wait):
        self.moving()
        self.lkas(0, extra={"Steering_Torque": {"Steer_Warning": 1}})
        self.assertFalse(any(self.lkas(0, wait)))
        self.assertFalse(self.lib.safety_controls_allowed_mads())
        self.settled(1, True)

  def test_camera_steering_never_stops_ours(self):
    self.waiting()
    self.settled(1, True)
    camera = {"ES_LKAS_ANGLE": {"LKAS_Request": 1}}
    self.assertTrue(all(self.lkas(2, 30, acc=True, extra=camera)))
    self.assertTrue(self.lib.get_controls_allowed())
    # Off during ACC ends MADS and openpilot. The camera may finish its own request.
    self.lkas(0, 2, acc=True, extra=camera)
    self.assertFalse(any(self.lkas(0, 6, acc=True, extra=camera)))
    self.assertFalse(self.mads_session.enabled)
    self.assertFalse(any(self.lkas(0, 4)))
    # On during ACC continues as MADS once ACC ends.
    self.lkas(0, 4, acc=True)
    self.lkas(2, 6, acc=True, extra=camera)
    self.assertTrue(self.mads_session.enabled)
    self.settled(1, True)

  def test_camera_request_with_the_setting_off(self):
    self.moving()
    self.assertFalse(any(self.lkas(0, extra={"ES_LKAS_ANGLE": {"LKAS_Request": 1}})[1:]))
    self.assertTrue(self.ci.CS.out.stockLkas)

  def test_press_at_a_stop(self):
    self.start()
    stop = {**wheels(0, 0, True), "Brake_Status": {"Brake": 1}}
    for _ in range(4):
      self.assertFalse(any(self.lkas(0, extra=stop, brake=True)))
    for _ in range(60):  # longer than the permission mismatch limit
      self.assertFalse(any(self.lkas(1, extra=stop, brake=True)))
    self.assertTrue(self.mads_session.enabled)
    self.assertFalse(any(self.lkas(1, extra=wheels(0, 1, True))))
    self.lkas(1, extra=wheels(3, 1, True))
    self.assertTrue(all(self.lkas(1, extra=wheels(5, 1))))

  def test_other_brake_modes(self):
    self.waiting(1)
    self.assertFalse(any(self.lkas(1, 60, brake=True)))
    self.assertFalse(self.lib.safety_controls_allowed_mads())
    self.settled(1, True)
    # Two presses while braking cancel out.
    self.waiting(1)
    self.lkas(1, 4, brake=True)
    self.lkas(0, 4, brake=True)
    self.settled(0, False)
    self.settled(1, True)
    # A press during the pause ends it.
    self.lkas(1, 4, brake=True)
    self.lkas(0, 4, brake=True)
    self.settled(0, False)
    self.waiting(2)
    self.lkas(1, 4, brake=True)
    self.settled(1, False)

  def test_press_while_holding_the_wheel(self):
    self.waiting()
    held = {"Steering_Torque": {"Steer_Torque_Sensor": 200}}
    self.assertFalse(any(self.lkas(1, 4, extra=held)))
    self.assertTrue(self.mads_session.enabled)
    self.lkas(1)  # the usual wait after the driver lets go
    self.settled(1, True)

  def acc(self, setting, count=4):
    return self.lkas(setting, count, acc=True)

  def test_lkas_off_leaves_plain_cruise(self):
    self.moving()
    self.assertTrue(all(self.acc(0)))  # off since the ignition
    self.acc(2)
    self.assertTrue(all(self.acc(2)))
    for _ in range(2):
      self.acc(0, 2)
      self.assertFalse(any(self.acc(0, 60)))
      self.assertFalse(self.sd.enabled or self.mads_session.enabled)
      self.assertTrue(self.ci.CS.out.cruiseState.enabled)
      self.assertNotIn(E.steerUnavailable, self.sd.events.names)
      # Setting cruise again keeps the driver's choice.
      self.lkas(0)
      self.assertFalse(any(self.acc(0)))
      self.assertFalse(self.sd.enabled)
      self.acc(1)
      self.assertTrue(all(self.acc(2)))
      self.assertTrue(self.sd.enabled and self.lib.get_controls_allowed())

  def test_lkas_on_needs_the_usual_engagement_checks(self):
    for blocked in (wheels(18 * 1.609, 3), wheels(72, 0, True, True)):  # below 20 mph, clutch in
      with self.subTest(blocked=blocked):
        self.moving()
        self.acc(1)
        self.acc(0)
        self.assertFalse(any(self.lkas(1, 4, acc=True, extra={**blocked, "ES_LKAS_State": {"LKAS_Dash_State": 1}})))
        self.assertFalse(self.sd.enabled)

  def test_lkas_on_does_not_undo_another_disengagement(self):
    self.moving()
    self.acc(1)
    self.assertTrue(self.sd.enabled)
    self.sd.enabled = self.sd.active = False
    self.sd.state_machine = type(self.sd.state_machine)()
    self.assertFalse(any(self.acc(2)))
    self.assertFalse(self.sd.enabled)

  def test_setting_follows_the_main_switch(self):
    # Recorded on route 38: with LKAS left on, cruise main takes the dash state with it.
    self.moving()
    self.assertTrue(all(self.lkas(1, 4)))
    off, on = ({**wheels(72, 3), "ES_LKAS_State": {"LKAS_Dash_State": s}} for s in (0, 1))
    for _ in range(2):
      self.cycle(False, pulse=True, extra=off)
      for _ in range(4):
        self.assertFalse(any(self.cycle(False, extra=off)))
      self.assertFalse(self.mads_session.enabled)
      for _ in range(3):
        self.cycle(True, pulse=True, extra=on)
      self.lkas(1, 2)
      self.assertTrue(all(self.lkas(1, 12)))
      self.assertTrue(self.mads_session.enabled)

  def test_main_off_ends_it(self):
    self.waiting()
    self.settled(1, True)
    for _ in range(4):
      self.assertFalse(any(self.cycle(False, extra={**wheels(72, 3), "ES_LKAS_State": {"LKAS_Dash_State": 1}})))
    self.assertFalse(self.mads_session.enabled)
    self.assertFalse(any(self.lkas(1, 6)))
    self.lkas(0)
    self.settled(1, True)


class TestTouch(DriveHarness):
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

  def test_touch_while_coasting(self):
    for state in COASTING:
      with self.subTest(state=state):
        self.engage()
        self.assertTrue(all(self.touch(0, wheels(72, *state))))
        self.assertTrue(all(self.touch(86, wheels(72, *state))))
        self.assertTrue(all(self.touch(0, wheels(72, *state))))
        self.assertFalse(any(self.touch(151, wheels(72, *state))))

  def test_touch_during_an_acc_shift_withdraws(self):
    self.engage()
    self.assertTrue(all(self.touch(0, acc=True)))
    self.assertFalse(any(self.touch(86, {"Cruise_Status": {"WRX_Gear_Indicator": 0}}, acc=True)))


class TestCameraTiming(DriveHarness):
  """The two clocks drift. Panda takes one command per camera frame."""
  def run_slots(self, cycles, **kwargs):
    start = len(self.slots.log)
    for _ in range(cycles):
      self.cycle(True, **kwargs)
    return self.slots.log[start:]

  def test_sender_moves_before_a_collision(self):
    # Real drift is far slower. Each case crosses the full 20 ms interval.
    for period in (20_100, 19_900):
      for phase in (2_000, 9_000, 16_000):
        with self.subTest(period=period, phase=phase):
          self.engage()
          self.use_slots(phase, period)
          log = self.run_slots(100)
          self.assertEqual([entry for entry in log if not (entry[1] and entry[2])], [])
          gaps = [b[0] - a[0] for a, b in pairwise(log)]
          self.assertEqual(set(gaps), {20_000, 30_000})
          # A full interval needs about one move for each 10 ms of drift.
          self.assertLessEqual(gaps.count(30_000), 4)

  def test_steady_clocks_do_not_keep_moving_the_sender(self):
    for phase in range(500, 20_000, 1_500):
      with self.subTest(phase=phase):
        self.engage()
        self.use_slots(phase, 20_000)
        log = self.run_slots(40)
        self.assertEqual([entry for entry in log if not entry[2]], [])
        self.assertLessEqual([b[0] - a[0] for a, b in pairwise(log)].count(30_000), 1)

  def test_timing_change_never_delays_a_withdrawal(self):
    for phase in range(500, 20_000, 1_500):
      with self.subTest(phase=phase):
        self.engage()
        self.use_slots(phase, 20_000)
        self.run_slots(1)
        log = self.run_slots(2, cancel=True)
        self.assertFalse(any(active for _, active, _ in log[1:]))
        self.assertLessEqual(log[1][0] - log[0][0], 20_000)

  def test_one_missed_slot_continues(self):
    for speed, brake in ((45, False), (8, False), (8, True), (4, True)):
      with self.subTest(speed=speed, brake=brake):
        self.engage()
        self.use_slots(5_000, 20_000)
        road = wheels(speed * KPH, 1)
        self.run_slots(2, extra=road, brake=brake)
        self.slots.hold = 1
        sent = len(self.sent)
        log = self.run_slots(4, extra=road, brake=brake)
        sent += [ok for _, _, ok in log].index(False)
        self.assertEqual([ok for _, _, ok in log].count(False), 1)
        self.assertTrue(all(active for _, active, _ in log))
        # The lost command never reached the car. The next one starts from
        # the last angle that did, so it cannot take two steps at once.
        angles = [angle for _, angle in self.sent[sent - 1:]]
        self.assertLessEqual(abs(angles[2] - angles[0]), abs(angles[1] - angles[0]) + 0.05 + 1e-6)

  def test_second_missed_slot_withdraws(self):
    self.engage()
    self.use_slots(5_000, 20_000)
    self.run_slots(2)
    self.slots.hold = 2
    log = self.run_slots(3)
    first = next(i for i, (_, _, ok) in enumerate(log) if not ok)
    self.assertEqual([(active, ok) for _, active, ok in log[first:first + 3]], [(True, False), (True, False), (False, True)])

  def test_policy_rejection_still_withdraws(self):
    # Panda had a free slot, so timing cannot explain this refusal.
    self.engage()
    self.use_slots(5_000, 20_000)
    self.run_slots(2)
    submit = self.slots.submit
    self.slots.submit = lambda now, frame, _: submit(now, frame, lambda _: False)
    log = self.run_slots(1)
    self.assertEqual([active for _, active, _ in log], [True] + [False] * (len(log) - 1))

  def test_steering_is_not_shown_while_cruise_steering_is_refused(self):
    # Recorded on route 41: Panda refused the withdrawals too, for up to 75 seconds.
    # Without ACC, refusals are routine while parking with the wheel turned far.
    for acc in (True, False):
      with self.subTest(acc=acc):
        self.engage()
        self.use_slots(5_000, 20_000)
        self.run_slots(6, acc=acc)
        self.assertEqual(self.ci.CS.out.cruiseState.enabled, acc)
        submit = self.slots.submit
        self.slots.submit = lambda now, frame, _, submit=submit: submit(now, frame, lambda _: False)
        self.run_slots(6, acc=acc)
        self.assertFalse(self.ci.CS.out.steerFaultTemporary)
        self.run_slots(24, acc=acc)
        self.assertEqual(self.ci.CS.out.steerFaultTemporary, acc)
        self.slots.submit = submit
        self.run_slots(3, acc=acc)
        self.assertFalse(self.ci.CS.out.steerFaultTemporary)

  def test_missed_slot_cannot_hide_an_override(self):
    self.engage()
    self.use_slots(5_000, 20_000)
    self.run_slots(2)
    self.slots.hold = 1
    self.assertEqual([ok for _, _, ok in self.run_slots(1)].count(False), 1)
    log = self.run_slots(2, extra={"Steering_Torque": {"Steer_Torque_Sensor": 200}})
    self.assertFalse(any(active for _, active, _ in log[1:]))


class TestCameraTiming2026(TestCameraTiming):
  platform = CAR.SUBARU_WRX_2026


class TestDrive2026(TestDrive):
  platform = CAR.SUBARU_WRX_2026


class TestTouch2026(TestTouch):
  platform = CAR.SUBARU_WRX_2026


class TestLkasButton2026(TestLkasButton):
  platform = CAR.SUBARU_WRX_2026


if __name__ == "__main__":
  unittest.main()
