"""A drawn road under the real sky, with a VB WRX on it. Painted once, then animated cheaply on top."""
import math

import numpy as np

from openpilot.selfdrive.ui.mici.scenery import sky
from openpilot.selfdrive.ui.mici.scenery.layer import Layer, draw_onto, enlarge, mix, triangles
from openpilot.selfdrive.ui.mici.scenery.wrx import BakedCar, car

WIDTH, HEIGHT = 536, 240
HORIZON = 128

# the road, in meters: right of the camera, and ahead of it
FOCAL, CAMERA_HEIGHT, CENTER = 500., 1.195, 300.
CURVATURE = 1 / 4500
LEFT_EDGE, CENTER_LINE, LANE, RIGHT_EDGE = -4.14, -.44, 1.41, 3.26
NEAR, FAR = 4.9, 230.
DASH, DASH_SPACING = 3., 12.
POST_SPACING = 26.
CRUISE = 13.  # m/s
FRAME_RATE = 30  # the movement is slow enough
EFFECTS = frozenset(("road", "stars", "clouds", "car"))  # what can be turned off in the settings

CAR_WIDTH, CAR_GROUND = 150., 226.
CAR_X = CENTER + LANE * (CAR_GROUND - HORIZON) / CAMERA_HEIGHT

MOON_X = 462
SUN_X = {True: 350, False: 470}  # rising, setting
SKY_STEP = .5  # degrees of sun between repaints
CLOUD_SPEED = 5.  # pixels per second
SHOOTING_STAR_EVERY, SHOOTING_STAR_TIME = 17., .9
TWINKLING = 44


def project(right, ahead):
  return CENTER + FOCAL * (right / ahead + CURVATURE * (ahead - NEAR) / 2), HORIZON + FOCAL * CAMERA_HEIGHT / ahead


def _strip(left: float, right: float, near: float = NEAR, far: float = FAR, n: int = 24) -> np.ndarray:
  ahead = np.geomspace(near, far, n)
  return np.array([project(left, a) for a in ahead] + [project(right, a) for a in ahead[::-1]])


def _hills(seed: int, height: float, base: float) -> np.ndarray:
  rng = np.random.default_rng(seed)
  x = np.linspace(0, WIDTH, 90)
  y = sum(a * np.sin(x / WIDTH * 2 * np.pi * f + p) for a, f, p in zip((.5, .3, .13, .05), (1.3, 2.7, 5.1, 11.), rng.uniform(0, 6.3, 4), strict=True))
  return np.concatenate([np.stack([x, base - height * (.55 + .45 * y)], axis=1), [(WIDTH, base + 20), (0, base + 20)]])


def _glow_disc(size: int, falloff: float) -> np.ndarray:
  y, x = np.mgrid[:size, :size] - (size - 1) / 2
  r = np.hypot(x, y) / (size / 2)
  return np.exp(-(r / falloff) ** 2) * np.clip((1 - r) * 4, 0, 1)


class Scene:
  def __init__(self):
    rng = np.random.default_rng(22)
    # stars: a still field in the background, and a few that twinkle
    self._stars = np.stack([rng.uniform(0, WIDTH, 170), HORIZON * rng.uniform(0, 1, 170) ** 1.25, rng.uniform(.08, .75, 170) ** 1.6], axis=1)
    self._twinkle = self._twinkle_corners(rng)
    self._twinkle_rate, self._twinkle_start = rng.uniform(.8, 2.6, TWINKLING), rng.uniform(0, 2 * np.pi, TWINKLING)
    self._cloud_shape = self._cloud_alpha(rng)
    self._clouds: list[Layer] = []
    yy, xx = np.mgrid[:HEIGHT, :WIDTH].astype(np.float32)
    self._beam = self._headlights(xx, yy)[..., None]
    self._noise = rng.uniform(-.9, .9, (HEIGHT, WIDTH, 1)).astype(np.float32)
    self._post = Layer.glow(_glow_disc(15, .42), (255, 190, 110))
    self._background: Layer | None = None
    self._key: tuple | None = None
    self._frame = Layer(np.zeros((HEIGHT, WIDTH, 4), dtype=np.uint8))
    self._frame_key: tuple | None = None
    self._car: BakedCar | None = None
    self._car_key: tuple | None = None
    self.palette = sky.palette(-18.)

  @staticmethod
  def _twinkle_corners(rng) -> np.ndarray:
    """Each star is a small cross on whole pixels: two bars, as two triangles each"""
    x, y = np.floor(rng.uniform(3, WIDTH - 3, TWINKLING)), np.floor(rng.uniform(3, HORIZON - 34, TWINKLING))
    bars = np.array([[(-1, 0), (2, 0), (2, 1), (-1, 1)], [(0, -1), (1, -1), (1, 2), (0, 2)]])
    corners = bars[:, [0, 3, 1, 1, 3, 2]].reshape(-1, 2)
    return (np.stack([x, y], axis=1)[:, None] + corners).astype(np.float32)

  @staticmethod
  def _cloud_alpha(rng) -> np.ndarray:
    """Clouds twice as wide as the screen. They are soft, so half the size is enough detail"""
    h, w = 42, WIDTH
    alpha = np.zeros((h, w), dtype=np.float32)
    y, x = np.arange(h, dtype=np.float32) * 2, np.arange(w, dtype=np.float32) * 2
    for _ in range(9):
      cx, cy, size = rng.uniform(0, 2 * WIDTH), rng.uniform(22, 62), rng.uniform(50, 120)
      for _ in range(9):
        px, py = cx + rng.normal(0, size * .5), cy + rng.normal(0, 4)
        rx, ry = rng.uniform(.25, .5) * size, rng.uniform(3, 8)
        dx = (x - px + WIDTH) % (2 * WIDTH) - WIDTH  # wraps around, so the ends meet
        alpha += .30 * np.outer(np.exp(-((y - py) / ry) ** 2), np.exp(-(dx / rx) ** 2))
    fade = np.clip(np.minimum(y, y[::-1]) / 14, 0, 1)
    alpha = (1 - np.exp(-alpha)) * fade[:, None]
    return enlarge(np.concatenate([alpha, alpha[:, :1]], axis=1), 2 * h, 2 * w + 1)[:, :-1]

  def _paint_clouds(self) -> list[Layer]:
    """In the color of the sky, and again half a pixel along. Drawing on whole pixels is several times faster"""
    alpha = self._cloud_shape * (.34 + .3 * (1 - self.palette.stars))
    return [Layer.glow(a, self.palette.cloud) for a in (alpha, (alpha + np.roll(alpha, -1, axis=1)) / 2)]

  @staticmethod
  def _headlights(xx, yy) -> np.ndarray:
    """Their light on the road ahead, 0 to 1"""
    ground = yy - HORIZON
    ahead = FOCAL * CAMERA_HEIGHT / np.maximum(ground, .8)
    middle = CENTER + FOCAL * (LANE / ahead + CURVATURE * (ahead - NEAR) / 2)
    spread = 2.1 * FOCAL / ahead + 5
    return .44 * np.exp(-((xx - middle) / spread) ** 2) * np.exp(-(np.log(ahead / 17) / .75) ** 2) * (ground > 0)

  def set_sky(self, sun_altitude: float, rising: bool = False, moon_altitude: float = -90., moon_phase: float = .5, stars: bool = True):
    step = float(np.clip(round(sun_altitude / SKY_STEP) * SKY_STEP, -18, 60))
    key = (step, rising, moon_altitude > 0 and round(moon_altitude / 3), round(moon_phase * 30), stars)
    if key != self._key:
      self._key = key
      self.palette = sky.palette(step)
      self._background = self._paint(step, rising, moon_altitude, moon_phase, stars)
      self._clouds = self._paint_clouds()

  def _paint(self, sun_altitude: float, rising: bool, moon_altitude: float, moon_phase: float, stars: bool) -> Layer:
    p = self.palette
    image = np.zeros((HEIGHT, WIDTH, 3), dtype=np.float32)
    rows = np.arange(HEIGHT)
    for c in range(3):
      image[..., c] = np.interp(rows, [0, .55 * HORIZON, HORIZON - 2], [p.top[c], p.middle[c], p.horizon[c]])[:, None]
    yy, xx = np.mgrid[:HORIZON + 30, :WIDTH].astype(np.float32)  # the hills cover the rest
    above = image[:len(yy)]

    for x, y, brightness in self._stars if stars else ():
      image[int(y), int(x)] += 235 * brightness * p.stars * (1 - y / HORIZON * .6)

    if sun_altitude > -8:
      # clear of the greeting once it is high
      x, y = np.interp(sun_altitude, [6, 22], [SUN_X[rising], 500]), HORIZON - 8 - min(sun_altitude * 1.7, 88)
      low = float(np.clip(1 - sun_altitude / 25, 0, 1))
      r = np.hypot(xx - x, yy - y)
      color = np.array(mix((255, 252, 240), (255, 214, 160), low), dtype=np.float32)
      for strength, size in ((.55, 26), (.38, 80), (.20 * low, 210)):
        above += (color - above) * (strength * np.exp(-(r / size) ** 1.5))[..., None]
      disc = np.clip(15 + 9 * low - r, 0, 1)[..., None]
      above += (np.array(mix((255, 255, 250), (255, 240, 214), low), dtype=np.float32) - above) * disc
    if moon_altitude > 0 and p.stars > .05:
      x, y, radius = MOON_X, HORIZON - 26 - min(moon_altitude, 60) * 1.1, 12.
      dx, dy = xx - x, yy - y
      r = np.hypot(dx, dy)
      lit = .5 - .5 * math.cos(2 * math.pi * moon_phase)  # 0 new, 1 full
      # the edge of the shadow is half an ellipse. The lit side is the right while the moon grows
      side = 1 if moon_phase < .5 else -1
      edge = (1 - 2 * lit) * np.sqrt(np.clip(radius ** 2 - dy ** 2, 0, None))
      shine = np.clip(side * dx - edge + .5, 0, 1) * np.clip(radius - r + .5, 0, 1)
      for strength, size in ((.42, 24), (.20, 62)):
        above += (np.array((210, 218, 255), dtype=np.float32) - above) * (strength * (.25 + .75 * lit) * p.stars * np.exp(-(r / size) ** 1.4))[..., None]
      craters = 1 - .09 * sum(np.exp(-((dx - cx) ** 2 + (dy - cy) ** 2) / size) for cx, cy, size in ((-3, -3, 12), (4, 2, 7), (-1, 6, 5)))
      above += (np.array((250, 250, 255), dtype=np.float32) * craters[..., None] - above) * (shine * p.stars ** .5)[..., None]

    haze = mix(p.hills, p.horizon, .45)
    land = Layer.paint(WIDTH, HEIGHT, [
      (_hills(5, 34, HORIZON - 2), p.hills, haze),
      (_hills(11, 17, HORIZON + 1), p.near_hills, mix(p.near_hills, p.ground, .6)),
      ([(0, HORIZON), (WIDTH, HORIZON), (WIDTH, HEIGHT), (0, HEIGHT)], mix(p.near_hills, p.ground, .5), p.ground),
      (_strip(LEFT_EDGE - .7, RIGHT_EDGE + .7), mix(p.road, p.horizon, .18), p.road),
      (_strip(LEFT_EDGE - .07, LEFT_EDGE + .07), (*p.line, .42)),
      (_strip(RIGHT_EDGE - .07, RIGHT_EDGE + .07), (*p.line, .42)),
    ]).pixels[HORIZON - 60:].astype(np.float32)
    image[HORIZON - 60:] = image[HORIZON - 60:] * (1 - land[..., 3:] / 255) + land[..., :3]

    image += (np.array((255, 238, 206), dtype=np.float32) - image) * (p.lamps ** 2 * self._beam)
    image += self._noise  # hides the steps between similar colors
    return Layer(np.concatenate([image, np.full((HEIGHT, WIDTH, 1), 255, dtype=np.float32)], axis=2))

  def draw(self, x: float, y: float, t: float, paint: str, arrive: float = 1.0, effects: frozenset[str] = EFFECTS):
    """Everything. The finished picture is kept, so it is only painted again when something in it moved"""
    if "car" not in effects:
      arrive = 1.
    frame = int(t * (FRAME_RATE if arrive == 1 else 60)) if effects else 0
    key = (frame, arrive, self.palette, self._key, paint, effects)
    if key != self._frame_key:
      self._frame_key = key
      with draw_onto(self._frame):
        self.draw_sky(0, 0, t, effects)
        self.draw_road(0, 0, t if "road" in effects else 0.)
        self.draw_car(0, 0, t if "car" in effects else 0., paint, arrive)
    self._frame.draw(x, y)

  def draw_sky(self, x: float, y: float, t: float, effects: frozenset[str] = EFFECTS):
    """The background and everything that moves in it"""
    p = self.palette
    assert self._background is not None
    self._background.draw(x, y)

    offset = (t * CLOUD_SPEED) % (2 * WIDTH)
    clouds = self._clouds[int(offset * 2) % 2]
    for start in (-int(offset), 2 * WIDTH - int(offset)):
      if start < WIDTH and "clouds" in effects:
        clouds.draw(x + start, y + 16)

    if p.stars > .02 and "stars" in effects:
      shine = p.stars * (.15 + .85 * (.5 + .5 * np.sin(self._twinkle_start + t * self._twinkle_rate)) ** 2)
      color = np.empty((*self._twinkle.shape[:2], 4), dtype=np.uint8)
      color[..., :3] = (236, 240, 255)
      color[..., 3] = (.62 * 255 * shine)[:, None]
      triangles(self._twinkle + np.array((x, y), dtype=np.float32), color)
      since = t % SHOOTING_STAR_EVERY - 5.
      if 0 < since < SHOOTING_STAR_TIME and p.stars > .5:
        self._shooting_star(x, y, since / SHOOTING_STAR_TIME, int(t // SHOOTING_STAR_EVERY))

  @staticmethod
  def _shooting_star(x: float, y: float, progress: float, number: int):
    start = np.array([120 + (number * 173) % 260, 10 + (number * 37) % 30])
    head = start + np.array([190, 46]) * progress
    fade = math.sin(math.pi * progress)
    i = np.arange(40)
    at = (head - np.array([190, 46]) * .006 * i[:, None] + (x, y))[:, None]
    corners = np.array([(0, 0), (0, 1), (1, 0), (1, 0), (0, 1), (1, 1)]) * (2.2 * (1 - i / 48))[:, None, None]
    color = np.full((40, 6, 4), 255, dtype=np.uint8)
    color[..., 3] = (255 * fade * (1 - i / 40) ** 1.8)[:, None]
    triangles(at + corners, color)

  def draw_road(self, x: float, y: float, t: float):
    """Center dashes and roadside reflectors sliding past"""
    p = self.palette
    travelled = t * CRUISE
    start = NEAR - travelled % DASH_SPACING + DASH_SPACING * np.arange(9)
    ends = np.stack([np.maximum(start, NEAR), start + DASH])
    ends = ends[:, ends[1] > ends[0]]
    middle, row = project(CENTER_LINE, ends)
    half = .075 * FOCAL / ends
    # four columns across each dash, clear at the outer two, so the edges are smooth
    offsets = np.stack([-half - .6, -half + .3 * (half > .4), half - .3 * (half > .4), half + .6])
    points = np.stack([middle + offsets, np.broadcast_to(row, offsets.shape)], axis=-1) + (x, y)  # column, end, dash
    alpha = .85 * np.minimum(1, 26 / ends) * np.array([0, 1, 1, 0])[:, None, None]
    color = np.empty((*alpha.shape, 4), dtype=np.uint8)
    color[..., :3] = np.rint(p.line)
    color[..., 3] = 255 * alpha
    column, end = [0, 0, 1, 1, 0, 1], [0, 1, 0, 0, 1, 1]
    corners = np.array([(c + k, e) for k in range(3) for c, e in zip(column, end, strict=True)]).T
    points, color = (np.moveaxis(a[corners[0], corners[1]], 0, 1) for a in (points, color))  # dash, corner
    triangles(points, color)

    ahead = NEAR + POST_SPACING - travelled % POST_SPACING
    while ahead < 90 and p.lamps > .3:
      for side in (LEFT_EDGE - 1.1, RIGHT_EDGE + 1.1):
        px, py = project(side, ahead)
        size = float(np.clip(150 / ahead, 2.5, 15))
        self._post.draw(x + px - size / 2, y + py - .6 * FOCAL / ahead - size / 2, p.lamps * min(1., 30 / ahead + .25), size, size)
      ahead += POST_SPACING

  def draw_car(self, x: float, y: float, t: float, paint: str, arrive: float = 1.0, bright: float = 0.0):
    """arrive runs from 0 to 1 as the car pulls ahead to its place"""
    away = (1 - arrive) ** 3
    size = 1 + .55 * away
    # the drawing sways a little, as if the car were moving
    sway, bob = 1.1 * math.sin(t * .7) + .5 * math.sin(t * 1.9), .35 * math.sin(t * 5.3)
    glow = (.25 + .75 * self.palette.lamps) * (.93 + .07 * math.sin(t * 1.4)) + bright
    key = (paint, self.palette)
    if key != self._car_key:
      self._car_key, self._car = key, car(paint, CAR_WIDTH).bake(self.palette.car, self.palette.lamps ** 2)
    assert self._car is not None
    self._car.draw(x + CAR_X + sway + 40 * away, y + CAR_GROUND + bob + 105 * away, min(glow, 1.), size, min(1., arrive * 3))
