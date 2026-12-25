"""Exercise the experimental stop/restart policy without accessing a vehicle."""
import unittest
from unittest.mock import patch

from opendbc.can import CANPacker
from opendbc.car import Bus
from opendbc.car.subaru.wrx_mads import Restart, WrxMadsInterface
from opendbc.car.subaru.values import DBC
from opendbc.safety.tests.libsafety import libsafety_py
from openpilot.selfdrive.car.wrx_mads import update_permission
from openpilot.selfdrive.controls.tests import test_wrx_lateral
from openpilot.tools.wrx.check_mads import WrxMadsHarness, packet
from openpilot.tools.wrx.restart_replay import WrxRestartInterface

BELOW = 141 * 0.057  # Last WRX wheel-speed code below 5 mph, in km/h
ABOVE = 142 * 0.057


def wheels(speed, gear=1, clutch=False, neutral=False, direction=1):
  return {"Wheel_Speeds": dict.fromkeys(("FL", "FR", "RL", "RR"), speed),
          "Cruise_Status": {"WRX_Gear_Indicator": gear, "Clutch_Depressed": int(clutch)},
          "Throttle": {"Neutral": int(neutral)}, "WRX_Direction": {f"State_{i}": direction for i in range(1, 5)}}


class TestDeviceRestart(WrxMadsHarness):
  """Exercise card's actual interface with both copies of device safety."""

  @classmethod
  def setUpClass(cls):
    cls.safety = libsafety_py.ffi.dlopen(libsafety_py._build_libsafety(wrx_restart_replay=False))

  def safety_library(self):
    return self.safety

  def assert_history(self, expected):
    self.assertEqual(self.ci.restart, expected)
    for state in (self.lib.safety_a.state, self.lib.safety_b.state):
      self.assertEqual(state.wrx_restart, expected.value)

  def test_launch_history_is_separate_from_authority(self):
    self.engage()
    self.assertIs(type(self.ci), WrxMadsInterface)
    self.assertTrue(all(self.cycle(True)))
    self.assert_history(Restart.MOVING)
    for speed, gear, clutch, expected in ((0, 0, True, Restart.STOPPED), (BELOW, 1, False, Restart.CREEP),
                                          (ABOVE, 1, False, Restart.LAUNCH), (12, 1, False, Restart.LAUNCH),
                                          (0, 1, False, Restart.MOVING), (12, 1, False, Restart.MOVING),
                                          (0, 0, True, Restart.STOPPED), (12, 1, False, Restart.LAUNCH)):
      with self.subTest(speed=speed, gear=gear):
        self.assertFalse(any(self.cycle(True, extra=wheels(speed, gear, clutch))))
        self.assert_history(expected)
    self.assertTrue(self.lib.safety_controls_allowed_mads())
    self.assertFalse(self.ci.CC.standby)
    self.assertFalse(any(self.cycle(False, extra=wheels(12))))
    self.assert_history(Restart.WAIT)

  def test_missing_decoded_sample(self):
    self.engage()
    self.assertTrue(all(self.cycle(True)))
    self.assert_history(Restart.MOVING)
    alt = self.ci.can_parsers[Bus.alt]
    update = alt.update

    for missing in (("FL",), ("FL", "FR", "RL", "RR")):
      with self.subTest(missing=missing):
        def drop_sample(*args, missing=missing, **kwargs):
          parsed = update(*args, **kwargs)
          for wheel in missing:
            alt.vl_all["Wheel_Speeds"][wheel].clear()
          return parsed

        frame = self.pack("Wheel_Speeds", 1, wheels(72)["Wheel_Speeds"])
        self.assertTrue(self.lib.safety_rx_hook(packet(frame)))
        with patch.object(alt, "update", side_effect=drop_sample):
          self.ci.update([(self.now + 5_000_000, [frame])])
        self.assertEqual(self.ci.restart, Restart.WAIT)
        self.assertTrue(all(self.cycle(True)))
        self.assert_history(Restart.MOVING)


class TestRestart(WrxMadsHarness):
  mads_interface = WrxRestartInterface

  @classmethod
  def setUpClass(cls):
    cls.safety = libsafety_py.ffi.dlopen(libsafety_py._build_libsafety(wrx_restart_replay=True))

  def safety_library(self):
    return self.safety

  def probe_angle(self, active):
    # Keep the TX probe counter separate from the incoming camera.
    pack = CANPacker(DBC[self.ci.CP.carFingerprint][Bus.pt])
    frame = pack.make_can_msg("ES_LKAS_ANGLE", 0, {"LKAS_Request": int(active), "SET_3": 3})
    return self.lib.safety_tx_hook(packet(frame))

  def stopped(self):
    self.engage()
    self.assertTrue(all(self.cycle(True)))
    for _ in range(3):
      self.assertFalse(any(self.cycle(True, brake=True, extra=wheels(0, 0, True, True))))
    for _ in range(5):
      self.assertFalse(any(self.cycle(True, brake=True, extra=wheels(0, 0, False, True, 3))))
    self.assertTrue(self.lib.safety_controls_allowed_mads())
    self.assertEqual(self.ci.restart, Restart.STOPPED)
    self.assertFalse(any(self.cycle(True, extra=wheels(0, 0, True, True, 3))))
    self.assertFalse(any(self.cycle(True, extra=wheels(0, 0, True))))

  def launch(self):
    for speed in (1, 2, 4, 6, 8, BELOW):
      self.assertFalse(any(self.cycle(True, extra=wheels(speed))))
    # The stock speed filter overshoots, then briefly dips below 5 mph
    # with this ramp. Require withdrawal on that dip even with raw speed up.
    self.assertTrue(any(self.cycle(True, extra=wheels(ABOVE))))
    for _ in range(5):
      self.cycle(True, extra=wheels(ABOVE))
    self.assertLess(self.ci.CS.out.vEgo, 5 * 0.44704)
    self.assertFalse(any(self.cycle(True, extra=wheels(ABOVE))))
    for _ in range(5):
      self.cycle(True, extra=wheels(ABOVE))
    self.assertTrue(all(self.cycle(True, extra=wheels(ABOVE))))
    self.assertTrue(any(self.angle[1][5:7]))
    self.assertFalse(self.lib.get_controls_allowed())

  def test_boundary_and_dip(self):
    self.stopped()
    self.launch()
    request = self.angle
    self.assertFalse(any(self.cycle(True, extra=wheels(BELOW))))
    self.assertFalse(self.lib.safety_tx_hook(packet(request)))

  def test_no_rolling_shift_or_creep(self):
    self.engage()
    for _ in range(5):
      self.assertFalse(any(self.cycle(True, extra=wheels(0.057, 0, True))))
    self.assertEqual(self.ci.restart, Restart.MOVING)
    for _ in range(5):
      self.assertFalse(any(self.cycle(True, extra=wheels(12))))

  def test_motion_without_prior_steering(self):
    self.start()
    for _ in range(3):
      self.assertFalse(any(self.cycle(False, extra=wheels(0, 0, True))))
    self.assertFalse(any(self.cycle(True, pulse=True, extra=wheels(0, 0, True))))
    self.assertFalse(any(self.cycle(True, extra=wheels(0, 0, True))))
    self.assertFalse(any(self.cycle(True, extra=wheels(0.057, 0, True))))
    self.assertFalse(any(self.cycle(True, extra=wheels(0, 0, True))))
    self.assertTrue(self.lib.safety_controls_allowed_mads())
    self.assertEqual(self.ci.restart, Restart.WAIT)
    for _ in range(5):
      self.assertFalse(any(self.cycle(True, extra=wheels(12))))
    # Independently challenge Panda with an in-range, zero-angle request.
    self.assertFalse(self.probe_angle(True))

  def test_lost_heartbeat(self):
    self.stopped()
    self.lib.safety_heartbeat_mads(False)
    self.assertFalse(self.lib.safety_controls_allowed_mads())
    self.lib.safety_heartbeat_mads(True)
    self.ci.lateral_allowed = False
    self.assertFalse(any(self.cycle(True, extra=wheels(0, 0, True))))
    self.assertEqual(self.ci.restart, Restart.WAIT)
    for _ in range(5):
      self.assertFalse(any(self.cycle(True, extra=wheels(12))))
    self.assertFalse(self.probe_angle(True))

  def test_heartbeat_gap_before_wheel(self):
    self.engage()
    self.assertTrue(all(self.cycle(True)))
    request = self.angle
    # The two heartbeats can arrive without an intervening RX or TX.
    # The old, accepted steering request must not qualify a later stop.
    self.lib.safety_heartbeat_mads(False)
    self.ci.lateral_allowed = self.lib.safety_controls_allowed_mads()
    self.assertFalse(self.ci.lateral_allowed)
    self.lib.safety_heartbeat_mads(True)
    self.assertFalse(any(self.cycle(True, extra=wheels(12))))
    for _ in range(2):
      self.assertFalse(any(self.cycle(True, extra=wheels(0, 0, True))))
    self.assertFalse(any(self.cycle(True, extra=wheels(12))))
    self.assertEqual(self.ci.restart, Restart.WAIT)
    self.assertFalse(self.lib.safety_tx_hook(packet(request)))
    self.assertTrue(self.lib.safety_controls_allowed_mads())
    self.assertTrue(all(self.cycle(True)))

  def test_withdrawal_before_moving_sample(self):
    self.engage()
    self.assertEqual(self.tick % 2, 1)  # permission returns between steering frames
    self.lib.safety_heartbeat_mads(False)
    self.ci.lateral_allowed = False
    self.lib.safety_heartbeat_mads(True)
    # No moving wheel sample occurred between the accepted command and
    # withdrawal. A subsequent roll cannot qualify that withdrawn request.
    # Hold the previous commanded angle to respect the highway rate limit.
    self.assertTrue(self.lib.safety_tx_hook(packet(self.angle)))
    self.assertTrue(self.probe_angle(False))
    self.assertFalse(any(self.cycle(True, extra=wheels(12))))
    self.assertFalse(any(self.cycle(True, extra=wheels(0, 0, True))))
    self.assertFalse(any(self.cycle(True, extra=wheels(12))))
    self.assertFalse(self.probe_angle(True))

  def test_disconnected_driveline_at_stop(self):
    for clutch, neutral in ((False, False), (True, False), (False, True)):
      with self.subTest(clutch=clutch, neutral=neutral):
        self.engage()
        self.assertTrue(all(self.cycle(True)))
        for _ in range(3):
          self.assertFalse(any(self.cycle(True, extra=wheels(0, 0, clutch, neutral))))
        allowed = clutch or neutral
        self.assertEqual(self.ci.restart == Restart.STOPPED, allowed)
        self.assertEqual(set(self.cycle(True, extra=wheels(12))), {allowed})
        self.assertEqual(self.probe_angle(True), allowed)

  def test_second_stop_requires_its_own_confirmation(self):
    for speed in (1, 12):
      for clutch in (False, True):
        with self.subTest(speed=speed, clutch=clutch):
          self.stopped()
          self.assertEqual(any(self.cycle(True, extra=wheels(speed))), speed == 12)
          for _ in range(3):
            self.assertFalse(any(self.cycle(True, extra=wheels(0, 0, clutch))))
          self.assertTrue(self.lib.safety_controls_allowed_mads())
          self.assertEqual(self.ci.restart == Restart.STOPPED, clutch)
          self.assertEqual(any(self.cycle(True, extra=wheels(12))), clutch)
          self.assertEqual(self.probe_angle(True), clutch)

  def moving(self, disconnected, neutral=False):
    self.engage()
    self.assertTrue(all(self.cycle(True)))
    extra = wheels(12, 0 if disconnected or neutral else 1, disconnected, neutral)
    self.assertFalse(any(self.cycle(True, extra=extra)))
    self.assertEqual(self.ci.restart, Restart.MOVING)

  def check_batch(self, frames, expected):
    # Panda sees each frame immediately. The host drains them together
    # between two regular control ticks, with no command in between.
    stamp = self.now + 5_000_000
    self.lib.set_timer(stamp // 1000)
    for frame in frames:
      self.assertTrue(self.lib.safety_rx_hook(packet(frame)))
    self.assertTrue(self.ci.update([(stamp, frames)]).canValid)
    self.assertTrue(self.lib.safety_controls_allowed_mads())
    self.assertEqual(self.ci.restart, expected)

    # Resume forward drive without another zero-speed sample.
    qualified = expected in (Restart.STOPPED, Restart.LAUNCH)
    self.assertEqual(set(self.cycle(True, extra=wheels(12))), {qualified})
    self.assertEqual(self.probe_angle(True), qualified)

  def test_clutch_change_and_zero_wheels(self):
    for disconnected in (False, True):
      for gear_first in (False, True):
        with self.subTest(initially_disconnected=disconnected, gear_first=gear_first):
          self.moving(disconnected)
          change = self.pack("Cruise_Status", 1, wheels(0, int(disconnected), not disconnected)["Cruise_Status"])
          zero = self.pack("Wheel_Speeds", 1, wheels(0)["Wheel_Speeds"])
          disconnected_at_zero = not disconnected if gear_first else disconnected
          self.check_batch([change, zero] if gear_first else [zero, change], Restart.STOPPED if disconnected_at_zero else Restart.MOVING)

  def test_neutral_release_and_zero_wheels(self):
    for neutral_first in (False, True):
      with self.subTest(neutral_first=neutral_first):
        self.moving(False, neutral=True)
        release = self.pack("Throttle", 0, {"Engine_RPM": 1200, "Neutral": 0})
        zero = self.pack("Wheel_Speeds", 1, wheels(0)["Wheel_Speeds"])
        self.check_batch([release, zero] if neutral_first else [zero, release], Restart.MOVING if neutral_first else Restart.STOPPED)

  def test_two_wheel_samples_in_one_batch(self):
    for speeds, expected in (((0, 12), Restart.LAUNCH), ((12, 0), Restart.STOPPED)):
      with self.subTest(speeds=speeds):
        self.moving(disconnected=True)
        frames = [self.pack("Wheel_Speeds", 1, wheels(kph)["Wheel_Speeds"]) for kph in speeds]
        self.check_batch(frames, expected)

  def test_brake_disengage_discards_restart(self):
    self.engage(mode=2)
    self.assertTrue(all(self.cycle(True)))
    request = self.angle
    self.assertFalse(any(self.cycle(True, brake=True, extra=wheels(0, 0, True))))
    self.assertFalse(self.lib.safety_controls_allowed_mads())
    self.assertFalse(any(self.cycle(True, extra=wheels(12))))
    self.assertFalse(self.lib.safety_tx_hook(packet(request)))

  def test_acc_permission_between_reports(self):
    self.stopped()
    # Ordinary controls permission arriving before ES_Status must also
    # clear Panda's restart history, independently of host feedback.
    self.lib.set_controls_allowed(True)
    self.assertFalse(any(self.cycle(True, extra=wheels(0, 0, True))))
    self.lib.set_controls_allowed(False)
    self.ci.lateral_allowed = False
    self.assertFalse(any(self.cycle(True, extra=wheels(12))))
    self.assertFalse(self.probe_angle(True))

  def test_stale_inputs(self):
    self.stopped()
    self.launch()
    self.lib.set_timer(self.now // 1000 + 150_001)
    self.assertFalse(self.lib.safety_tx_hook(packet(self.angle)))
    self.assertFalse(self.lib.safety_controls_allowed_mads())
    self.ci.update([])
    self.assertEqual(self.ci.restart, Restart.WAIT)

  def test_low_speed_restart_cannot_start_cruise_steering(self):
    self.stopped()
    self.launch()
    self.assertFalse(any(self.cycle(True, acc=True, extra=wheels(12))))
    self.assertTrue(self.lib.get_controls_allowed())
    self.assertTrue(self.ci.CS.out.blockPcmEnable)
    self.assertEqual(self.ci.restart, Restart.WAIT)
    self.assertFalse(any(self.cycle(True, pulse=True, extra=wheels(12))))
    self.assertFalse(any(self.cycle(True, extra=wheels(12))))

  def test_return_to_ordinary_threshold(self):
    self.stopped()
    self.launch()
    self.assertTrue(all(self.cycle(True)))
    self.assertEqual(self.ci.restart, Restart.MOVING)
    self.assertTrue(all(self.cycle(True, extra=wheels(28))))
    self.assertFalse(any(self.cycle(True, extra=wheels(24))))
    self.assertFalse(any(self.cycle(True, extra=wheels(28))))

  def test_main_off_clears_stop(self):
    self.stopped()
    self.assertFalse(any(self.cycle(False, extra=wheels(0, 0, True))))
    self.assertEqual(self.ci.restart, Restart.WAIT)
    self.assertFalse(any(self.cycle(True, pulse=True, extra=wheels(0, 0, True))))
    self.assertFalse(any(self.cycle(True, extra=wheels(0, 0, True))))
    for _ in range(5):
      self.assertFalse(any(self.cycle(True, extra=wheels(12))))

  def test_brake_and_clutch(self):
    self.stopped()
    for _ in range(3):
      self.assertFalse(any(self.cycle(True, extra=wheels(12, 0, True))))
      self.assertFalse(any(self.cycle(True, brake=True, extra=wheels(12))))
    self.assertTrue(all(self.cycle(True, extra=wheels(12))))

  def test_ambiguous_rollback(self):
    self.stopped()
    self.assertFalse(any(self.cycle(True, extra=wheels(1, 0, True, direction=3))))
    self.assertFalse(any(self.cycle(True, extra=wheels(12, direction=3))))
    self.assertFalse(self.lib.safety_controls_allowed_mads())
    self.assertFalse(any(self.cycle(True, extra=wheels(12))))

  def test_eyesight(self):
    self.stopped()
    self.launch()
    request = self.angle
    self.assertFalse(any(self.cycle(True, extra={**wheels(12), "ES_LKAS_ANGLE": {"LKAS_Request": 1}})))
    self.assertFalse(self.lib.safety_tx_hook(packet(request)))
    self.assertEqual(self.ci.restart, Restart.WAIT)
    self.assertFalse(any(self.cycle(True, extra=wheels(12))))

  def test_controlsd(self):
    self.controls_fixture = test_wrx_lateral.TestWrxLateral()
    self.controls_fixture.setUp()
    self.stopped()
    self.launch()
    self.assertTrue(self.controls_fixture.sm["carControl"].wrxMadsMonoTime)
    self.assertFalse(any(self.cycle(True, extra={**wheels(12), "Steering_Torque": {"Steer_Torque_Sensor": 90}})))
    for _ in range(3):
      self.assertFalse(any(self.cycle(True, extra=wheels(12))))
    self.assertTrue(all(self.cycle(True, extra=wheels(12))))

  def control(self, cs):
    if not hasattr(self, "controls_fixture"):
      return super().control(cs)
    fx = self.controls_fixture
    sm = fx.sm
    sm["carState"] = cs
    sm["selfdriveState"].wrxMadsEngaged = fx.mads.enabled = self.intent["mads_enabled"]
    fx.mads.active = self.intent["mads_active"]
    fx.mads.state = "overriding" if self.intent["overriding"] else "enabled" if fx.mads.enabled else "disabled"
    fx.ps.controlsAllowedLateral = self.lib.get_controls_allowed_lateral()
    fx.ps.controlsAllowedMads = self.lib.safety_controls_allowed_mads()
    sm.logMonoTime = dict.fromkeys(sm, self.now)
    cc = fx.control(self.now)
    update_permission(self.ci, sm, self.now)
    return cc


if __name__ == "__main__":
  unittest.main()
