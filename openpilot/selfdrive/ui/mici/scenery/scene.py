"""A drawn road under the real sky, with a VB WRX on it. Painted once, then animated cheaply on top."""
import math

import numpy as np
import raylib_nb as rl

from openpilot.selfdrive.ui.mici.scenery import sky
from openpilot.selfdrive.ui.mici.scenery.layer import Layer, ellipse, mix, rgba
from openpilot.selfdrive.ui.mici.scenery.wrx import Car, car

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

CAR_WIDTH, CAR_GROUND = 150., 226.
CAR_X = CENTER + LANE * (CAR_GROUND - HORIZON) / CAMERA_HEIGHT

MOON_X = 462
SUN_X = {True: 350, False: 470}  # rising, setting
SKY_STEP = .5  # degrees of sun between repaints
TWINKLE_RATES = (.8, 1.3, 1.9, 2.6)  # radians per second, one group of stars each
SHOOTING_STAR_EVERY, SHOOTING_STAR_TIME = 17., .9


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
    self._twinkle = [self._paint_twinkle(rng) for _ in TWINKLE_RATES]
    self._clouds = self._paint_clouds(rng)
    self._post = Layer.glow(_glow_disc(15, .42), (255, 190, 110))
    self._background: Layer | None = None
    self._key: tuple | None = None
    self.palette = sky.palette(-18.)

  @staticmethod
  def _paint_twinkle(rng) -> Layer:
    stars = zip(rng.uniform(2, WIDTH - 2, 11), rng.uniform(2, HORIZON - 34, 11), rng.uniform(.6, 1.15, 11), strict=True)
    return Layer.paint(WIDTH, HORIZON - 30, [(ellipse(x, y, size, size, 12), (236, 240, 255)) for x, y, size in stars])

  @staticmethod
  def _paint_clouds(rng) -> Layer:
    alpha = np.zeros((84, 2 * WIDTH), dtype=np.float32)
    y, x = np.mgrid[:alpha.shape[0], :alpha.shape[1]]
    for _ in range(9):
      cx, cy, w = rng.uniform(0, 2 * WIDTH), rng.uniform(22, 62), rng.uniform(50, 120)
      for _ in range(9):
        px, py = cx + rng.normal(0, w * .5), cy + rng.normal(0, 4)
        rx, ry = rng.uniform(.25, .5) * w, rng.uniform(3, 8)
        dx = (x - px + WIDTH) % (2 * WIDTH) - WIDTH  # wraps around, so the ends meet
        alpha += .30 * np.exp(-(dx / rx) ** 2 - ((y - py) / ry) ** 2)
    fade = np.clip(np.minimum(y, y[::-1]) / 14, 0, 1)
    return Layer.glow((1 - np.exp(-alpha)) * fade, (255, 255, 255))

  def set_sky(self, sun_altitude: float, rising: bool = False, moon_altitude: float = -90., moon_phase: float = .5):
    step = float(np.clip(round(sun_altitude / SKY_STEP) * SKY_STEP, -18, 60))
    key = (step, rising, moon_altitude > 0 and round(moon_altitude / 3), round(moon_phase * 30))
    if key != self._key:
      self._key = key
      self.palette = sky.palette(step)
      self._background = self._paint(step, rising, moon_altitude, moon_phase)

  def _paint(self, sun_altitude: float, rising: bool, moon_altitude: float, moon_phase: float) -> Layer:
    p = self.palette
    image = np.zeros((HEIGHT, WIDTH, 3), dtype=np.float32)
    rows = np.arange(HEIGHT)
    for c in range(3):
      image[..., c] = np.interp(rows, [0, .55 * HORIZON, HORIZON - 2], [p.top[c], p.middle[c], p.horizon[c]])[:, None]
    yy, xx = np.mgrid[:HEIGHT, :WIDTH]

    for x, y, brightness in self._stars:
      image[int(y), int(x)] += 235 * brightness * p.stars * (1 - y / HORIZON * .6)

    if sun_altitude > -8:
      # clear of the greeting once it is high
      x, y = np.interp(sun_altitude, [6, 22], [SUN_X[rising], 500]), HORIZON - 8 - min(sun_altitude * 1.7, 88)
      low = float(np.clip(1 - sun_altitude / 25, 0, 1))
      r = np.hypot(xx - x, yy - y)
      color = np.array(mix((255, 252, 240), (255, 214, 160), low))
      for strength, size in ((.55, 26), (.38, 80), (.20 * low, 210)):
        image += (color - image) * (strength * np.exp(-(r / size) ** 1.5))[..., None]
      disc = np.clip(15 + 9 * low - r, 0, 1)[..., None]
      image += (np.array(mix((255, 255, 250), (255, 240, 214), low)) - image) * disc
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
        image += (np.array((210, 218, 255)) - image) * (strength * (.25 + .75 * lit) * p.stars * np.exp(-(r / size) ** 1.4))[..., None]
      craters = 1 - .09 * sum(np.exp(-((dx - cx) ** 2 + (dy - cy) ** 2) / size) for cx, cy, size in ((-3, -3, 12), (4, 2, 7), (-1, 6, 5)))
      image += (np.array((250, 250, 255)) * craters[..., None] - image) * (shine * p.stars ** .5)[..., None]

    haze = mix(p.hills, p.horizon, .45)
    Layer.paint(WIDTH, HEIGHT, [
      (_hills(5, 34, HORIZON - 2), p.hills, haze),
      (_hills(11, 17, HORIZON + 1), p.near_hills, mix(p.near_hills, p.ground, .6)),
      ([(0, HORIZON), (WIDTH, HORIZON), (WIDTH, HEIGHT), (0, HEIGHT)], mix(p.near_hills, p.ground, .5), p.ground),
      (_strip(LEFT_EDGE - .7, RIGHT_EDGE + .7), mix(p.road, p.horizon, .18), p.road),
      (_strip(LEFT_EDGE - .07, LEFT_EDGE + .07), (*p.line, .42)),
      (_strip(RIGHT_EDGE - .07, RIGHT_EDGE + .07), (*p.line, .42)),
    ]).over(image)

    # headlights on the road ahead
    ground = yy - HORIZON
    ahead = FOCAL * CAMERA_HEIGHT / np.maximum(ground, .8)
    middle = CENTER + FOCAL * (LANE / ahead + CURVATURE * (ahead - NEAR) / 2)
    spread = 2.1 * FOCAL / ahead + 5
    beam = np.exp(-((xx - middle) / spread) ** 2) * np.exp(-(np.log(ahead / 17) / .75) ** 2) * (ground > 0)
    image += (np.array((255, 238, 206)) - image) * (.44 * p.lamps ** 2 * beam)[..., None]

    # a little noise hides the steps between similar colors
    image += np.random.default_rng(1).uniform(-.9, .9, (HEIGHT, WIDTH, 1))
    return Layer(np.concatenate([image, np.full((HEIGHT, WIDTH, 1), 255, dtype=np.float32)], axis=2))

  def draw_sky(self, x: float, y: float, t: float):
    """The background and everything that moves in it"""
    p = self.palette
    assert self._background is not None
    self._background.draw(x, y)

    cloud_alpha = .34 + .3 * (1 - p.stars)
    offset = (t * 5.) % self._clouds.width
    for start in (-offset, self._clouds.width - offset):
      if start < WIDTH:
        self._clouds.draw(x + start, y + 16, cloud_alpha, tint=p.cloud)

    if p.stars > .02:
      for i, (stars, rate) in enumerate(zip(self._twinkle, TWINKLE_RATES, strict=True)):
        stars.draw(x, y, p.stars * (.15 + .85 * (.5 + .5 * math.sin(i * 1.7 + t * rate)) ** 2))
      since = t % SHOOTING_STAR_EVERY - 5.
      if 0 < since < SHOOTING_STAR_TIME and p.stars > .5:
        self._shooting_star(x, y, since / SHOOTING_STAR_TIME, int(t // SHOOTING_STAR_EVERY))

  @staticmethod
  def _shooting_star(x: float, y: float, progress: float, number: int):
    start = np.array([120 + (number * 173) % 260, 10 + (number * 37) % 30])
    head = start + np.array([190, 46]) * progress
    fade = math.sin(math.pi * progress)
    for i in range(40):
      at = head - np.array([190, 46]) * .006 * i
      size = 2.2 * (1 - i / 48)
      rl.draw_rectangle_rec(rl.Rectangle(x + at[0], y + at[1], size, size), rgba((255, 255, 255), fade * (1 - i / 40) ** 1.8))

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
    rl.cpu.target_raylib()
    rl.cpu.triangles(np.ascontiguousarray(points.reshape(-1, 2), dtype=np.float32),
                     np.ascontiguousarray(color).view(np.uint32).reshape(-1), rl.cpu.TRIANGLE_LIST)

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
    shape: Car = car(paint, CAR_WIDTH)
    shape.draw(x + CAR_X + sway + 40 * away, y + CAR_GROUND + bob + 105 * away, min(glow, 1.), size, min(1., arrive * 3),
               self.palette.car, self.palette.lamps ** 2)
