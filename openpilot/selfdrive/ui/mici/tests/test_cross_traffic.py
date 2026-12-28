import unittest
from types import SimpleNamespace

from opendbc.car.structs import car
from openpilot.selfdrive.ui.mici.onroad.blind_spot_indicators import CROSS_TRAFFIC_BLINK, blink_lit, cross_traffic

Gear = car.CarState.GearShifter


def state(gear, left=False, right=False):
  return SimpleNamespace(gearShifter=gear, leftBlindspot=left, rightBlindspot=right)


class TestCrossTraffic(unittest.TestCase):
  def test_reverse_and_either_side(self):
    for left, right in ((True, False), (False, True), (True, True)):
      self.assertTrue(cross_traffic(state(Gear.reverse, left, right), True))
    self.assertFalse(cross_traffic(state(Gear.reverse), True))

  def test_not_when_off_or_driving_forward(self):
    self.assertFalse(cross_traffic(state(Gear.reverse, True, True), False))
    for gear in (Gear.drive, Gear.neutral, Gear.park, Gear.unknown):
      self.assertFalse(cross_traffic(state(gear, True, True), True))

  def test_blink_is_even(self):
    lit = [blink_lit(i * CROSS_TRAFFIC_BLINK / 5 + 1e-6) for i in range(20)]
    self.assertEqual(lit, ([True] * 5 + [False] * 5) * 2)


if __name__ == "__main__":
  unittest.main()
