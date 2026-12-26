import datetime
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from openpilot.selfdrive.navigation import navd
from openpilot.selfdrive.ui.mici.onroad import navigation_bubble
from openpilot.selfdrive.ui.mici.onroad.navigation_bubble import ARROWS, NavigationBubble, format_arrival, format_duration, maneuver_arrow, turn_is_near


def instruction(distance, modifier="right", kind="turn"):
  return SimpleNamespace(maneuverDistance=distance, maneuverModifier=modifier, maneuverType=kind)


class TestNavigationBubble(unittest.TestCase):
  def test_turn_grows_with_speed(self):
    self.assertTrue(turn_is_near(instruction(190), 0))
    self.assertFalse(turn_is_near(instruction(210), 0))
    self.assertTrue(turn_is_near(instruction(850), 29))
    self.assertFalse(turn_is_near(instruction(900), 29))
    self.assertFalse(turn_is_near(instruction(1700), 80))

  def test_straight_is_not_a_turn(self):
    for modifier in ("", "straight"):
      self.assertFalse(turn_is_near(instruction(50, modifier), 10))
      self.assertTrue(turn_is_near(instruction(50, modifier, "arrive"), 10))

  def test_roundabout_straight_through_is_still_shown(self):
    for modifier in ("", "straight", "right"):
      self.assertTrue(turn_is_near(instruction(50, modifier, "roundabout"), 10))
      self.assertFalse(turn_is_near(instruction(5000, modifier, "roundabout"), 10))
    self.assertEqual(set(navigation_bubble.ROUNDABOUT_EXITS), set(navd.EXITS))
    self.assertEqual(navigation_bubble.ROUNDABOUTS, navd.ROUNDABOUTS)

  def test_arrival_clock(self):
    noon_utc = datetime.datetime(2026, 12, 23, 12, tzinfo=datetime.UTC)
    self.assertEqual(format_arrival(18 * 60, "America/Los_Angeles", False, noon_utc), "4:18")
    self.assertEqual(format_arrival(9 * 3600, "America/Los_Angeles", False, noon_utc), "1:00")
    self.assertEqual(format_arrival(9 * 3600, "America/Los_Angeles", True, noon_utc), "13:00")
    self.assertEqual(format_arrival(0, "", False, noon_utc), "")
    self.assertEqual(format_arrival(0, "Not/AZone", False, noon_utc), "")

  def test_duration(self):
    self.assertEqual([format_duration(s) for s in (0, 90 * 60, 18 * 60, 3600)], ["1 min", "1h 30m", "18 min", "1h 00m"])

  def test_every_mapbox_modifier_has_an_arrow(self):
    for modifier in ("uturn", "sharp right", "right", "slight right", "straight", "slight left", "left", "sharp left", ""):
      points = maneuver_arrow(modifier)
      self.assertGreaterEqual(len(points), 2)
      if "left" in modifier:
        self.assertEqual(points, [(-x, y) for x, y in ARROWS[modifier.replace("left", "right")]])

  def test_bubble_only_takes_touches_during_a_trip(self):
    bubble = SimpleNamespace(_rect=navigation_bubble.rl.Rectangle(200, 12, 198, 54), _resume=SimpleNamespace(offer=None), _routing=False)
    bubble._wanted_content = lambda: NavigationBubble._wanted_content(bubble)
    for destination, offer, width in ((False, None, 0), (True, None, 226), (False, {"name": "x"}, 226)):
      bubble._resume.offer = offer
      with patch.object(navigation_bubble, "ui_state", SimpleNamespace(nav_destination_set=destination, nav_eta_only=False)):
        self.assertEqual(NavigationBubble._hit_rect.fget(bubble).width, width)


if __name__ == "__main__":
  unittest.main()
