import unittest
from unittest.mock import MagicMock, patch

import requests

from openpilot.selfdrive.navigation import address_search


def result(name="", lat="34.1", lon="-118.3", **address):
  return {"name": name, "lat": lat, "lon": lon, "display_name": "A, B", "address": address}


class TestAddressSearch(unittest.TestCase):
  def setUp(self):
    address_search._search.cache_clear()
    self.clock = 100.0
    self.sleep = patch.object(address_search.time, "sleep").start()
    patch.object(address_search.time, "monotonic", side_effect=lambda: self.clock).start()
    self.get = patch.object(address_search.requests, "get").start()
    self.addCleanup(patch.stopall)
    address_search._last_request = 0.0

  def respond(self, *results):
    self.get.return_value = MagicMock(json=lambda: list(results))

  def test_names(self):
    self.respond(result("Main Street", house_number="12", road="Main Street", town="Reno", state="Nevada"),
                 result("Griffith Observatory", house_number="2800", road="Observatory Road", city="Los Angeles", state="California"),
                 result(city="Reno", state="Nevada"), result())
    self.assertEqual([(p["name"], p["detail"]) for p in address_search.search_address("x")],
                     [("12 Main Street", "Reno, Nevada"), ("Griffith Observatory", "2800 Observatory Road, Los Angeles, California"),
                      ("Reno", "Nevada"), ("A", "")])

  def test_duplicates_are_merged(self):
    self.respond(result("Cafe", city="Reno"), result("Cafe", lat="34.2", city="Reno"))
    places = address_search.search_address("cafe")
    self.assertEqual(len(places), 1)
    self.assertEqual((places[0]["latitude"], places[0]["longitude"]), (34.1, -118.3))

  def test_exact_position_is_not_sent(self):
    self.respond()
    address_search.search_address("cafe", (34.05372, -118.24271))
    params = self.get.call_args.kwargs["params"]
    self.assertEqual(params["viewbox"], "-119,35,-117,33")
    self.assertNotIn("34.05", str(self.get.call_args))

  def test_one_request_a_second_and_repeats_are_cached(self):
    self.respond()
    address_search.search_address("one")
    self.clock = 100.4
    address_search.search_address(" one ")
    self.assertEqual(self.get.call_count, 1)
    address_search.search_address("two")
    self.assertAlmostEqual(self.sleep.call_args.args[0], 0.6)

  def test_failures_raise_and_are_not_cached(self):
    self.get.side_effect = requests.ConnectionError
    with self.assertRaises(requests.ConnectionError):
      address_search.search_address("one")
    self.get.side_effect = None
    self.respond(result("Cafe"))
    self.assertEqual(len(address_search.search_address("one")), 1)


if __name__ == "__main__":
  unittest.main()
