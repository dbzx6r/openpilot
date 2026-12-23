import tempfile
import unittest

from openpilot.common.params import ParamKeyFlag, Params
from openpilot.selfdrive.ui.mici.layouts.settings.hazard_patterns import BOTH, FACTORY, LEFT, OFF, PATTERNS, RIGHT, lamps_at
from openpilot.tools.wrx.lighting_log import preview_counts


class TestLighting(unittest.TestCase):
  def test_default_and_unknown(self):
    self.assertEqual(lamps_at("unknown", 329), BOTH)
    self.assertEqual(lamps_at("unknown", 330), OFF)
    self.assertEqual(lamps_at(FACTORY, -1), OFF)
    self.assertEqual(lamps_at(FACTORY, 659), OFF)
    self.assertEqual(lamps_at(FACTORY, 660), BOTH)

  def test_timing(self):
    expected = {
      FACTORY: (660, [BOTH]),
      "Double Flash": (990, [BOTH, BOTH]),
      "Triple Flash": (1250, [BOTH, BOTH, BOTH]),
      "Strobe": (350, [BOTH]),
      "Wig-Wag": (760, [LEFT, RIGHT]),
      "Alternating Double Flash": (1060, [LEFT, LEFT, RIGHT, RIGHT]),
    }
    self.assertEqual(PATTERNS.keys(), expected.keys())
    for name, (period, sequence) in expected.items():
      with self.subTest(name=name):
        samples = [lamps_at(name, t) for t in range(period)]
        self.assertEqual(samples[-1], OFF)
        self.assertEqual([value for i, value in enumerate(samples) if value != OFF and samples[i-1] == OFF], sequence)
        self.assertEqual(samples, [lamps_at(name, t + 1000 * period) for t in range(period)])

  def test_short_window_and_factory_counts(self):
    self.assertEqual(preview_counts(FACTORY, 0), [0, 0])
    self.assertEqual(preview_counts(FACTORY, 14180), [22, 22])
    self.assertEqual(preview_counts(FACTORY, 6930), [11, 11])
    self.assertEqual(preview_counts("Alternating Double Flash", 530), [2, 0])
    self.assertEqual(preview_counts("Alternating Double Flash", 531), [2, 1])

  def test_persistence(self):
    with tempfile.TemporaryDirectory() as path:
      params = Params(path)
      key = "WrxHazardPreview"
      self.assertEqual(params.get(key, return_default=True), FACTORY)
      params.put_bool("WrxMads", True, block=True)
      for name in PATTERNS:
        params.put(key, name, block=True)
        for flag in (ParamKeyFlag.CLEAR_ON_OFFROAD_TRANSITION, ParamKeyFlag.CLEAR_ON_MANAGER_START,
                     ParamKeyFlag.CLEAR_ON_IGNITION_ON, ParamKeyFlag.CLEAR_ON_ONROAD_TRANSITION):
          params.clear_all(flag)
        self.assertEqual(Params(path).get(key), name)
        self.assertTrue(params.get_bool("WrxMads"))
