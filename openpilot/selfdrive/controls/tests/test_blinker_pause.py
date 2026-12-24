import unittest
from types import SimpleNamespace

from openpilot.common.constants import CV
from openpilot.selfdrive.controls.lib.blinker_pause import BlinkerPause


def settings(enabled=True, mph=20):
  return SimpleNamespace(get_bool=lambda k: enabled, get=lambda k, **kw: mph)


class TestBlinkerPause(unittest.TestCase):
  def setUp(self):
    self.pause = BlinkerPause()
    self.pause.read_params(settings())

  def update(self, mph, left=False, right=False, changing=False):
    return self.pause.update(SimpleNamespace(vEgo=mph * CV.MPH_TO_MS, leftBlinker=left, rightBlinker=right), changing)

  def test_one_signal_below_the_speed(self):
    for left in (True, False):
      self.assertTrue(self.update(19, left, not left))
      self.assertFalse(self.update(19))
    self.assertFalse(self.update(19, True, True))  # hazards
    self.assertFalse(self.update(20.1, True))

  def test_hysteresis(self):
    self.assertTrue(self.update(19, True))
    self.assertTrue(self.update(22, True))
    self.assertFalse(self.update(23.1, True))
    self.assertFalse(self.update(22, True))

  def test_never_starts_during_a_lane_change(self):
    self.assertFalse(self.update(18, True, changing=True))
    self.assertTrue(self.update(18, True))
    self.assertTrue(self.update(18, True, changing=True))

  def test_off_and_limits(self):
    self.assertTrue(self.update(15, True))
    self.pause.read_params(settings(False))
    self.assertFalse(self.update(15, True))
    self.pause.read_params(settings(mph=60))
    self.assertFalse(self.update(21, True))
    self.pause.read_params(settings(mph=None))
    self.assertFalse(self.update(1, True))


if __name__ == "__main__":
  unittest.main()
