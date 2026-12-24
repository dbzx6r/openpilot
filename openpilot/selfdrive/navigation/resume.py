"""Remembers an unfinished trip and offers it once at the next start. Nothing resumes without a tap."""
import numpy as np

from openpilot.selfdrive.navigation.route import local_meters

LAST_TRIP = "NavLastTrip"
OFFER_SECONDS = 30
ARRIVED_ROUTE = 150.  # m left on the route
ARRIVED_RADIUS = 400.  # m, parked near the destination
NEW_ROUTE_SECONDS = 15  # navd may still report the previous route this long


def set_destination(params, place: dict):
  """Start a trip. It is remembered first, so the place keeps its name."""
  coordinates = {k: place[k] for k in ("latitude", "longitude")}
  params.put(LAST_TRIP, coordinates | {"name": place.get("name", "")}, block=True)
  params.put("NavDestination", coordinates, block=True)


def clear_destination(params):
  """The user ended the trip, so don't offer it again."""
  params.remove(LAST_TRIP)
  params.remove("NavDestination")


def lon_lat(place) -> tuple[float, float] | None:
  try:
    return float(place["longitude"]), float(place["latitude"])
  except (KeyError, TypeError, ValueError):
    return None


class ResumeTrip:
  def __init__(self, params):
    self._params = params
    self._start = None
    self._destination: tuple[float, float] | None = None
    self._destination_time = 0.
    self._arrived = False
    self._deadline: float | None = None
    self.offer: dict | None = None
    self.seconds_left = 0.

  def update(self, start, now: float, visible: bool, destination: dict | None, remaining: float | None, position: tuple[float, float] | None):
    """start changes with every drive. remaining is the distance left on the route and position is (lon, lat), when known."""
    if start != self._start:
      self._start, self._destination, self._deadline = start, None, None
      trip = self._params.get(LAST_TRIP)
      self.offer = trip if lon_lat(trip) is not None else None

    target = lon_lat(destination)
    if target is not None:
      self.offer = None
      if target != self._destination:
        self._destination, self._destination_time, self._arrived = target, now, False
        if lon_lat(self._params.get(LAST_TRIP)) != target:  # set from comma connect
          self._params.put(LAST_TRIP, dict(destination))
      elif not self._arrived and remaining is not None and remaining < ARRIVED_ROUTE and now - self._destination_time > NEW_ROUTE_SECONDS:
        self._arrived = True
        self._params.remove(LAST_TRIP)
      return

    if self.offer is None:
      return
    if position is not None and np.linalg.norm(local_meters(position, lon_lat(self.offer))) < ARRIVED_RADIUS:
      self.dismiss()
      return
    # The countdown starts when the driver can first see it
    if self._deadline is None and visible:
      self._deadline = now + OFFER_SECONDS
    self.seconds_left = OFFER_SECONDS if self._deadline is None else self._deadline - now
    if self.seconds_left <= 0:
      self.dismiss()

  def dismiss(self):
    self.offer = None
    self._params.remove(LAST_TRIP)

  def accept(self) -> dict:
    trip, self.offer = self.offer, None
    set_destination(self._params, trip)
    return trip
