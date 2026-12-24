"""Watches a drive and sums it up after parking: how smooth it was, and its shape."""
import math

import numpy as np

from openpilot.selfdrive.navigation.route import local_meters

# How the score works is our own choice. It is about comfort, not safety.
HARD_BRAKE, HARD_GAS = 3.0, 3.0  # m/s^2, about 0.3 g
HARD_CORNER = 3.5  # m/s^2 sideways
FIRM, FIRM_CORNER = 2.0, 2.5  # m/s^2, costs a little for every second
EVENT_GAP = 5.0  # s, one long stop is one event
COST_BRAKE, COST_GAS, COST_CORNER, COST_FIRM, MAX_FIRM = 5., 3., 3., .25, 15.

MIN_DISTANCE, MIN_TIME = 800., 120.  # m and s, shorter drives get no card
MAX_STEP = .5  # s, longer gaps are missing data
SPEED_POINTS, PATH_POINTS = 240, 600
PATH_SPACING = 8.  # m
MAX_ACCURACY = 25.  # m


def smoothness(brakes: int, gas: int, corners: int, firm: float) -> int:
  return max(0, round(100 - COST_BRAKE * brakes - COST_GAS * gas - COST_CORNER * corners - min(MAX_FIRM, COST_FIRM * firm)))


def path_shape(points: np.ndarray) -> list[list[float]]:
  """The path in a box one unit wide, turned so its long side lies flat and it starts at the left.
  This has no coordinates in it, and no longer shows which way was north"""
  if len(points) < 8:
    return []
  points = points - points.mean(axis=0)
  along = np.linalg.eigh(points.T @ points)[1][:, 1]
  if (points[-1] - points[0]) @ along < 0:
    along = -along
  points = points @ np.array([along, (-along[1], along[0])]).T
  low, high = points.min(axis=0), points.max(axis=0)
  size = float((high - low).max())
  if size < 100:
    return []
  shape = (points - (low + high) / 2) / size
  return [[round(float(x), 4), round(float(y), 4)] for x, y in shape[::math.ceil(len(shape) / 300)]]


class DriveRecorder:
  def __init__(self):
    self.reset()

  def reset(self):
    self._last: float | None = None
    self.seconds = self.meters = self._firm = 0.
    self._speeds: list[float] = []
    self._speed_step, self._speed_sum, self._speed_time = 1., 0., 0.
    self._events: dict[str, list[float]] = {"brakes": [], "gas": [], "corners": []}
    self._last_event = dict.fromkeys(self._events, -math.inf)
    self._origin: tuple[float, float] | None = None
    self._path: list[np.ndarray] = []
    self._spacing = PATH_SPACING

  def update(self, now: float, speed: float, accel: float, curvature: float):
    """now in seconds, speed in m/s, accel in m/s^2 and curvature in 1/m"""
    dt = 0. if self._last is None else now - self._last
    self._last = now
    if not 0 < dt <= MAX_STEP:
      return
    self.seconds += dt
    self.meters += speed * dt
    sideways = speed ** 2 * abs(curvature)
    if abs(accel) > FIRM or sideways > FIRM_CORNER:
      self._firm += dt
    for kind, hard in (("brakes", accel <= -HARD_BRAKE), ("gas", accel >= HARD_GAS), ("corners", sideways >= HARD_CORNER)):
      if hard:
        if self.seconds - self._last_event[kind] > EVENT_GAP:
          self._events[kind].append(self.seconds)
        self._last_event[kind] = self.seconds

    self._speed_sum += speed * dt
    self._speed_time += dt
    if self._speed_time >= self._speed_step:
      self._speeds.append(self._speed_sum / self._speed_time)
      self._speed_sum = self._speed_time = 0.
      if len(self._speeds) >= SPEED_POINTS:
        self._speeds = [(a + b) / 2 for a, b in zip(self._speeds[::2], self._speeds[1::2], strict=True)]
        self._speed_step *= 2

  def update_position(self, longitude: float, latitude: float, accuracy: float):
    if not accuracy < MAX_ACCURACY:
      return
    if self._origin is None:
      self._origin = (longitude, latitude)
    point = local_meters([(longitude, latitude)], self._origin)[0]
    if not self._path or np.hypot(*(point - self._path[-1])) >= self._spacing:
      self._path.append(point)
      if len(self._path) >= PATH_POINTS:
        self._path = self._path[::2]
        self._spacing *= 2

  def finish(self, best: int) -> dict | None:
    """The drive's summary, or None when it was too short. Starts over either way"""
    summary = None
    if self.meters >= MIN_DISTANCE and self.seconds >= MIN_TIME:
      events = self._events
      score = smoothness(len(events["brakes"]), len(events["gas"]), len(events["corners"]), self._firm)
      summary = {
        "score": score,
        "best": max(best, score),
        "previous": best,
        "seconds": round(self.seconds),
        "meters": round(self.meters),
        "speeds": [round(v, 1) for v in self._speeds],
        # where in the drive each one was, from 0 to 1
        **{kind: [round(t / self.seconds, 4) for t in times] for kind, times in events.items()},
        "path": path_shape(np.array(self._path)) if self._path else [],
      }
    self.reset()
    return summary
