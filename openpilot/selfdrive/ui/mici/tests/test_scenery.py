import calendar
import json
import unittest

from openpilot.selfdrive.ui.mici.scenery import sky
from openpilot.selfdrive.ui.mici.scenery.drive import DriveRecorder, smoothness


def unix(*utc) -> int:
  return calendar.timegm((*utc, 0))


class TestSky(unittest.TestCase):
  # Greenwich Observatory, a public landmark
  PLACE = (51.4779, 0.0)

  def test_sun(self):
    noon, _ = sky.sun(unix(2026, 6, 21, 12, 0), *self.PLACE)
    self.assertAlmostEqual(noon, 90 - 51.48 + 23.44, delta=.2)
    midnight, _ = sky.sun(unix(2026, 6, 21, 0, 0), *self.PLACE)
    self.assertAlmostEqual(midnight, -(90 - 51.48 - 23.44), delta=.2)
    self.assertTrue(sky.sun(unix(2026, 6, 21, 8, 0), *self.PLACE)[1])
    self.assertFalse(sky.sun(unix(2026, 6, 21, 16, 0), *self.PLACE)[1])

  def test_equinox_sunrise(self):
    altitude, rising = sky.sun(unix(2026, 3, 20, 6, 7), *self.PLACE)  # the sun runs about 7 minutes late that day
    self.assertAlmostEqual(altitude, 0, delta=.7)
    self.assertTrue(rising)

  def test_moon_phase(self):
    # total lunar eclipse on 2026-03-03 11:34 UTC, total solar eclipse on 2026-08-12 17:46 UTC
    self.assertAlmostEqual(sky.moon_phase(unix(2026, 3, 3, 11, 34)), .5, delta=.03)
    self.assertLess(abs((sky.moon_phase(unix(2026, 8, 12, 17, 46)) + .5) % 1 - .5), .03)

  def test_moon_meets_the_sun_in_an_eclipse(self):
    # greatest eclipse near 65.2 N, 25.2 W
    when = unix(2026, 8, 12, 17, 46)
    self.assertAlmostEqual(sky.moon(when, 65.2, -25.2)[0], sky.sun(when, 65.2, -25.2)[0], delta=2)

  def test_palette_blends(self):
    self.assertEqual(sky.palette(-40), sky.PALETTES[-18.])
    self.assertEqual(sky.palette(80), sky.PALETTES[25.])
    self.assertAlmostEqual(sky.palette(-13.5).stars, (1 + .55) / 2)


class TestDrive(unittest.TestCase):
  def drive(self, seconds=600, speed=20., events=(), curvature=0.):
    """events: (start, end, accel)"""
    r = DriveRecorder()
    for i in range(seconds * 10):
      t = i / 10
      r.update(1000 + t, speed, next((a for s, e, a in events if s <= t < e), 0.), curvature)
      r.update_position(-90 + t * 1e-4, 35 + t * 5e-5, 2.)
    return r

  def test_smooth(self):
    d = self.drive().finish(90)
    self.assertEqual((d["score"], d["best"], d["previous"]), (100, 100, 90))
    self.assertAlmostEqual(d["meters"], 12000, delta=10)
    self.assertAlmostEqual(d["seconds"], 600, delta=1)

  def test_hard_brakes(self):
    # two parts of one stop count once, and a later one counts again
    d = self.drive(events=((100, 101, -3.4), (103, 104, -3.4), (300, 301, -4.))).finish(95)
    self.assertEqual(len(d["brakes"]), 2)
    self.assertAlmostEqual(d["brakes"][1], .5, delta=.01)
    self.assertEqual(d["score"], 89)  # 2 x 5, and 3 firm seconds
    self.assertEqual(d["best"], 95)

  def test_corner_and_gas(self):
    self.assertEqual(len(self.drive(curvature=.01).finish(0)["corners"]), 1)  # 4 m/s^2 all the way
    self.assertEqual(len(self.drive(events=((50, 52, 3.5),)).finish(0)["gas"]), 1)

  def test_score_floor(self):
    self.assertEqual(smoothness(50, 0, 0, 0.), 0)

  def test_short_drives_are_skipped(self):
    r = self.drive(seconds=60)
    self.assertIsNone(r.finish(0))
    self.assertEqual(r.seconds, 0)
    self.assertIsNone(self.drive(speed=.5).finish(0))  # idling in the driveway
    self.assertIsNone(DriveRecorder().finish(0))

  def test_missing_data_is_not_counted(self):
    r = self.drive(seconds=300)
    r.update(5000., 20., 0., 0.)
    self.assertAlmostEqual(r.seconds, 300, delta=1)

  def test_long_drive_stays_small(self):
    r = self.drive(seconds=7200)
    d = r.finish(0)
    self.assertLess(len(d["speeds"]), 240)
    self.assertLessEqual(len(d["path"]), 300)
    self.assertLess(len(json.dumps(d)), 12000)

  def test_no_location_is_saved(self):
    d = self.drive().finish(0)
    self.assertTrue(d["path"])
    self.assertTrue(all(abs(v) <= .5 for point in d["path"] for v in point))
    for coordinate in ("35.", "-90", "-89"):
      self.assertNotIn(coordinate, json.dumps(d["path"]))

  def test_bad_gps_is_ignored(self):
    r = DriveRecorder()
    r.update_position(-90., 35., 80.)
    r.update_position(-90., 35., float("nan"))
    self.assertFalse(r._path)


if __name__ == "__main__":
  unittest.main()
