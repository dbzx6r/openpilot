"""Address search with OpenStreetMap's public Nominatim service.

Usage policy: https://operations.osmfoundation.org/policies/nominatim/
Search only when the user asks, never while they type, and at most once a second.
"""
import functools
import threading
import time

import requests

SEARCH_URL = "https://nominatim.openstreetmap.org/search"
HEADERS = {"User-Agent": "wrxPilot/1.0"}
ATTRIBUTION = "© OpenStreetMap"
MIN_INTERVAL = 1.0  # seconds
MAX_RESULTS = 6

_lock = threading.Lock()
_last_request = 0.0


def format_place(result: dict) -> dict:
  address = result.get("address", {})
  street = " ".join(filter(None, (address.get("house_number"), address.get("road"))))
  town = next((address[k] for k in ("city", "town", "village", "hamlet", "county") if address.get(k)), "")
  name = result.get("name") or street or town or result["display_name"].split(",")[0]
  if name == address.get("road"):
    name = street  # Nominatim names an address after its road
  detail = ", ".join(p for p in (street, town, address.get("state")) if p and p != name)
  return {"name": name, "detail": detail, "latitude": float(result["lat"]), "longitude": float(result["lon"])}


@functools.lru_cache(maxsize=32)
def _search(query: str, area: tuple[int, int] | None) -> tuple[dict, ...]:
  global _last_request
  params: dict[str, str | int] = {"q": query, "format": "jsonv2", "addressdetails": 1, "limit": MAX_RESULTS}
  if area is not None:
    # Prefer nearby results. Whole degrees keep the car's position out of the request.
    lat, lon = area
    params["viewbox"] = f"{lon - 1},{lat + 1},{lon + 1},{lat - 1}"
  with _lock:
    time.sleep(max(0.0, _last_request + MIN_INTERVAL - time.monotonic()))
    try:
      response = requests.get(SEARCH_URL, params=params, headers=HEADERS, timeout=10)
    finally:
      _last_request = time.monotonic()
  response.raise_for_status()

  places: list[dict] = []
  for result in response.json():
    place = format_place(result)
    if not any((p["name"], p["detail"]) == (place["name"], place["detail"]) for p in places):
      places.append(place)
  return tuple(places)


def search_address(query: str, position: tuple[float, float] | None = None) -> tuple[dict, ...]:
  """Places matching a query, nearest region first. Raises when the service can't answer."""
  area = None if position is None else (round(position[0]), round(position[1]))
  return _search(" ".join(query.split()), area)
