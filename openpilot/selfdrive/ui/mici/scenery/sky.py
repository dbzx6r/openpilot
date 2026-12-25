"""Where the sun and moon are, and what color that makes the sky."""
import math
from dataclasses import dataclass, fields

import numpy as np

from openpilot.selfdrive.ui.mici.scenery.layer import mix

DAY = 86400.
SYNODIC_MONTH = 29.530588853
NEW_MOON = 947182440.  # 2000-01-06 18:14 UTC


def _days(unix: float) -> float:
  return unix / DAY - 10957.5  # since noon UTC on 2000-01-01


def _altitude(lon_ecliptic: float, lat_ecliptic: float, days: float, latitude: float, longitude: float) -> tuple[float, bool]:
  """(degrees above the horizon, whether it is rising) for ecliptic coordinates in radians"""
  tilt = math.radians(23.439 - 4e-7 * days)
  ra = math.atan2(math.sin(lon_ecliptic) * math.cos(tilt) - math.tan(lat_ecliptic) * math.sin(tilt), math.cos(lon_ecliptic))
  dec = math.asin(math.sin(lat_ecliptic) * math.cos(tilt) + math.cos(lat_ecliptic) * math.sin(tilt) * math.sin(lon_ecliptic))
  hour = math.radians((280.46061837 + 360.98564736629 * days + longitude) % 360) - ra
  lat = math.radians(latitude)
  altitude = math.asin(math.sin(lat) * math.sin(dec) + math.cos(lat) * math.cos(dec) * math.cos(hour))
  return math.degrees(altitude), math.sin(hour) < 0


def sun(unix: float, latitude: float, longitude: float) -> tuple[float, bool]:
  d = _days(unix)
  g = math.radians((357.529 + .98560028 * d) % 360)
  lon = math.radians((280.459 + .98564736 * d + 1.915 * math.sin(g) + .020 * math.sin(2 * g)) % 360)
  return _altitude(lon, 0., d, latitude, longitude)


def moon(unix: float, latitude: float, longitude: float) -> tuple[float, bool]:
  """Good to about a degree, which is plenty for a drawing"""
  d = _days(unix)
  m = math.radians((134.963 + 13.064993 * d) % 360)
  lon = math.radians((218.316 + 13.176396 * d + 6.289 * math.sin(m)) % 360)
  lat = math.radians(5.128 * math.sin(math.radians((93.272 + 13.229350 * d) % 360)))
  return _altitude(lon, lat, d, latitude, longitude)


def moon_phase(unix: float) -> float:
  """0 is new, 0.5 is full, and it grows until then"""
  return ((unix - NEW_MOON) / DAY / SYNODIC_MONTH) % 1.


@dataclass(frozen=True)
class Palette:
  top: tuple
  middle: tuple
  horizon: tuple
  hills: tuple
  near_hills: tuple
  ground: tuple
  road: tuple
  line: tuple
  cloud: tuple
  car: tuple  # tint on the paint
  stars: float
  lamps: float  # how much the headlights and taillights show


# by degrees of the sun above the horizon
PALETTES = {
  -18.: Palette((4, 5, 16), (11, 12, 34), (32, 27, 62), (17, 16, 40), (9, 9, 24), (6, 6, 15), (15, 15, 25), (206, 208, 236), (64, 62, 104),
                (150, 156, 190), 1., 1.),
  -9.: Palette((9, 14, 46), (40, 38, 98), (142, 88, 128), (38, 33, 74), (21, 20, 48), (13, 13, 30), (22, 22, 38), (214, 212, 238), (128, 98, 148),
               (172, 174, 206), .55, 1.),
  -2.: Palette((22, 40, 98), (112, 88, 146), (255, 152, 104), (74, 60, 104), (42, 38, 70), (26, 26, 44), (36, 35, 52), (244, 226, 216), (240, 158, 150),
               (214, 206, 222), .08, .85),
  6.: Palette((42, 86, 164), (136, 146, 190), (255, 206, 152), (98, 106, 144), (58, 76, 88), (44, 58, 56), (58, 60, 72), (255, 246, 226), (255, 226, 204),
              (246, 238, 232), 0., .4),
  25.: Palette((24, 88, 178), (82, 148, 214), (178, 214, 236), (104, 138, 166), (66, 104, 100), (56, 88, 72), (74, 78, 88), (250, 250, 246), (255, 255, 255),
               (255, 255, 255), 0., .12),
}


def palette(sun_altitude: float) -> Palette:
  keys = list(PALETTES)
  i = int(np.clip(np.searchsorted(keys, sun_altitude) - 1, 0, len(keys) - 2))
  t = float(np.clip((sun_altitude - keys[i]) / (keys[i + 1] - keys[i]), 0, 1))
  a, b = PALETTES[keys[i]], PALETTES[keys[i + 1]]
  values = ((getattr(a, f.name), getattr(b, f.name)) for f in fields(Palette))
  return Palette(*(mix(x, y, t) if isinstance(x, tuple) else x + (y - x) * t for x, y in values))
