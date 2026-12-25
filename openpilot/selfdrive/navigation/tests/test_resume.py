import unittest

from openpilot.selfdrive.navigation.resume import LAST_TRIP, OFFER_SECONDS, ResumeTrip, clear_destination, set_destination

PLACE = {"name": "Griffith Observatory", "latitude": 34.1184, "longitude": -118.3004}
COORDINATES = {k: PLACE[k] for k in ("latitude", "longitude")}
FAR, NEAR = (-118.2437, 34.0522), (-118.3010, 34.1190)


class FakeParams(dict):
  def put(self, key, value, block=False):
    self[key] = value

  def remove(self, key):
    self.pop(key, None)


class TestResumeTrip(unittest.TestCase):
  def setUp(self):
    self.params = FakeParams()
    self.trip = ResumeTrip(self.params)

  def tick(self, now, start=1, visible=True, destination=None, remaining=None, position=None):
    self.trip.update(start, now, visible, destination, remaining, position)
    return self.trip.offer

  def drive(self, start=1, now=0.):
    set_destination(self.params, PLACE)
    self.tick(now, start, destination=self.params["NavDestination"], remaining=9000.)
    self.params.remove("NavDestination")  # the car was turned off

  def test_offered_at_next_start_and_never_by_itself(self):
    self.drive()
    self.assertEqual(self.tick(100., start=2)["name"], PLACE["name"])
    self.assertNotIn("NavDestination", self.params)
    self.assertIsNotNone(self.tick(100. + OFFER_SECONDS - .1, start=2))
    self.assertIsNone(self.tick(100. + OFFER_SECONDS, start=2))
    self.assertEqual(self.params, {})  # not offered again later
    self.assertIsNone(self.tick(200., start=3))

  def test_tap_resumes(self):
    self.drive()
    self.tick(100., start=2)
    self.trip.accept()
    self.assertEqual(self.params["NavDestination"], COORDINATES)
    self.assertIsNone(self.tick(101., start=2, destination=self.params["NavDestination"]))
    self.assertEqual(self.params[LAST_TRIP]["name"], PLACE["name"])

  def test_countdown_waits_until_visible(self):
    self.drive()
    self.tick(100., start=2, visible=False)
    self.tick(150., start=2, visible=False)
    self.assertEqual(self.trip.seconds_left, OFFER_SECONDS)
    self.tick(160., start=2)
    self.tick(170., start=2, visible=False)  # an alert doesn't stop it
    self.assertEqual(self.trip.seconds_left, OFFER_SECONDS - 10)

  def test_kept_when_the_car_turns_off_during_the_offer(self):
    self.drive()
    self.tick(100., start=2)
    self.assertIsNotNone(self.tick(300., start=3))
    self.assertEqual(self.trip.seconds_left, OFFER_SECONDS)

  def test_not_offered_after_arriving_or_ending(self):
    self.drive()
    self.tick(100., start=2, destination=COORDINATES, remaining=9000.)
    self.tick(200., start=2, destination=COORDINATES, remaining=100.)
    self.assertIsNone(self.tick(300., start=3))
    set_destination(self.params, PLACE)
    clear_destination(self.params)
    self.assertIsNone(self.tick(400., start=4))

  def test_old_route_does_not_end_a_new_trip(self):
    self.drive()
    self.tick(100., start=2, destination=COORDINATES, remaining=20.)
    self.tick(105., start=2, destination=COORDINATES, remaining=20.)
    self.assertIn(LAST_TRIP, self.params)

  def test_not_offered_when_parked_at_the_destination(self):
    self.drive()
    self.assertIsNotNone(self.tick(100., start=2, position=FAR))
    self.assertIsNone(self.tick(101., start=2, position=NEAR))
    self.assertNotIn(LAST_TRIP, self.params)

  def test_other_destination_replaces_the_offer(self):
    self.drive()
    self.tick(100., start=2)
    connect = {"latitude": 34.0522, "longitude": -118.2437}
    self.assertIsNone(self.tick(101., start=2, destination=connect))
    self.assertEqual(self.params[LAST_TRIP], connect)

  def test_broken_value_is_ignored(self):
    for value in (None, {}, {"latitude": "x", "longitude": 1}, []):
      self.params[LAST_TRIP] = value
      self.assertIsNone(ResumeTrip(self.params).offer)
      self.trip = ResumeTrip(self.params)
      self.assertIsNone(self.tick(1.))


if __name__ == "__main__":
  unittest.main()
