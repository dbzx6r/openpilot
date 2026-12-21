import unittest
from dataclasses import replace

from openpilot.selfdrive.car.tests.wrx_timing import Receipt, Sample, classify, plan


class TestWrxTiming(unittest.TestCase):
  def setUp(self):
    self.k = 70_000_000_000
    self.sample = Sample(5, 42, self.k, self.k + 11_000_000)
    self.r = Receipt(self.sample, self.k + 12_000_000, self.k + 12_200_000, 17_000, True)
    self.ready = self.k + 14_000_000

  def test_delayed_batch_does_not_move_camera_or_decision(self):
    self.assertIsNone(plan(self.sample, self.r, ppm=1000, ready_ns=self.ready, batch_clock=True))
    w = plan(self.sample, self.r, ppm=1000, ready_ns=self.ready)
    assert w is not None
    self.assertEqual(w.first_ns, self.k + 14_202_000)
    self.assertEqual(w.age_lower_us, 19_000)
    self.assertEqual(w.last_ns, self.k + 14_996_001)
    self.assertEqual(self.sample.decision_us, 11_000)
    self.assertEqual(classify(self.sample, w, 20_000, w.last_ns - w.first_ns), 'inside')
    self.assertEqual(classify(self.sample, w, 20_000, w.last_ns - w.first_ns + 1), 'late_delivery')
    self.assertEqual(classify(self.sample, w, 20_001, 0), 'late_camera')
    self.assertEqual(classify(self.sample, w, 0, 0), 'unknown')
    edge = w.upper_at_delivery(0)
    self.assertEqual(classify(self.sample, w, edge, 0), 'camera_race')
    self.assertEqual(classify(self.sample, w, edge + 1, 0), 'inside')

  def test_late_control_and_ack(self):
    w = plan(self.sample, self.r, ppm=0, ready_ns=self.k + 14_500_000)
    assert w is not None
    self.assertEqual(w.first_ns, self.k + 14_500_000)
    for ready in (0, self.sample.decision_ns, self.k + 15_000_000):
      self.assertIsNone(plan(self.sample, self.r, ppm=0, ready_ns=ready))
    for mutation in ({"age_us": 19_999}, {"age_us": 20_000}, {"age_us": 10_999}, {"fresh": False},
                     {"start_ns": self.sample.decision_ns - 1}, {"end_ns": self.r.start_ns},
                     {"end_ns": self.r.start_ns + 1_000_000}):
      self.assertIsNone(plan(self.sample, replace(self.r, **mutation), ppm=0, ready_ns=self.ready))

  def test_unpaired_sample(self):
    for field in ('session', 'serial', 'camera_ns', 'decision_ns'):
      other = replace(self.sample, **{field: getattr(self.sample, field) + 1})
      self.assertIsNone(plan(other, self.r, ppm=100, ready_ns=self.ready))
      self.assertEqual(classify(other, plan(self.sample, self.r, ppm=100, ready_ns=self.ready), 20_000, 0), 'no_window')
    for ppm in (-1, 1_000_000):
      with self.assertRaises(ValueError):
        plan(self.sample, self.r, ppm=ppm, ready_ns=self.ready)
    with self.assertRaises(ValueError):
      classify(self.sample, None, 20_000, -1)

  def test_tick_phase_and_variable_rate_extremes(self):
    for ppm in (0, 87, 100, 1000, 30_000):
      for age in (12_100, 15_201, 16_999, 18_000, 19_001):
        w = plan(self.sample, replace(self.r, age_us=age), ppm=ppm, ready_ns=self.r.end_ns)
        assert w is not None
        for at in (w.first_ns, w.last_ns):
          for q in (self.r.start_ns, self.r.end_ns):
            for width in (1_000_000 - ppm, 1_000_000 + ppm):
              for phase in (0, width - 1):
                ticks = age + ((at - q) * 1000 + phase) // width
                self.assertLessEqual(19_000, w.age_lower_us)
                self.assertLessEqual(w.age_lower_us, ticks)
                self.assertLessEqual(ticks, w.upper_at_delivery(at - w.first_ns))
                self.assertLess(ticks, 20_000)

  def test_no_backdating_last_millisecond_decision(self):
    sample = replace(self.sample, decision_ns=self.k + 19_100_500)
    receipt = Receipt(sample, self.k + 19_101_000, self.k + 19_170_000, 19_100, True)
    w = plan(sample, receipt, ppm=0, ready_ns=sample.decision_ns + 1)
    assert w is not None
    self.assertEqual(w.age_lower_us, sample.decision_us + 1)
    self.assertGreater(w.first_ns, receipt.end_ns)
    self.assertLess(w.last_ns, self.k + 20_000_000)
