"""The 2022 and newer WRX (VB) from behind, drawn from scratch."""
import functools
from dataclasses import dataclass

import numpy as np

from openpilot.selfdrive.ui.mici.scenery.layer import Layer, ellipse, mix, smooth, soft_blur

# Subaru's paint names for these cars, as screen colors
PAINTS = {
  "ceramic white": (228, 231, 236),
  "world rally blue": (22, 74, 196),
  "crystal black": (34, 36, 42),
  "magnetite gray": (92, 97, 105),
  "ice silver": (170, 176, 184),
  "ignition red": (190, 22, 30),
  "solar orange": (226, 92, 22),
  "sapphire blue": (24, 42, 92),
}
DEFAULT_PAINT = "ceramic white"

# The drawing is 200 wide and 160 tall. x runs from -100 to 100 and 0 is the roof
WIDTH, HEIGHT = 224, 172
GLASS, TRIM, TIRE = (16, 20, 28), (27, 29, 34), (12, 12, 14)
LENS, LIT = (120, 10, 18), (255, 44, 40)
LIGHT_BAR = [(60, 67.5), (90, 65.5), (94, 68), (92, 80), (88, 83), (54, 87.5), (50, 87), (54, 79)]


def both(points) -> list[np.ndarray]:
  p = np.asarray(points, dtype=np.float64)
  return [p, p * (-1, 1)]


def symmetric(half) -> np.ndarray:
  """The right half from top to bottom, closed with its mirror image"""
  p = np.asarray(half, dtype=np.float64)
  return np.concatenate([p, p[::-1] * (-1, 1)])


def _stroke(a, b, width: float) -> np.ndarray:
  a, b = np.asarray(a, float), np.asarray(b, float)
  n = (b - a)[::-1] * (-1, 1)
  n *= width / 2 / np.linalg.norm(n)
  return np.array([a + n, b + n, b - n, a - n])


def _body_shapes(paint) -> list[tuple]:
  light, dark, deep = mix(paint, (255, 255, 255), .30), mix(paint, (0, 0, 0), .34), mix(paint, (0, 0, 0), .55)
  shapes: list[tuple] = []
  for side in both([(68, 118), (97, 118), (97, 152), (94, 160), (73, 160), (69, 156)]):
    shapes.append((side, TIRE))
  for side in both([(62, 47), (76, 42), (88, 38.5), (95, 41), (95.5, 47.5), (88, 50.5), (76, 49.5), (62, 51)]):  # mirrors
    shapes.append((smooth(side, 5), dark, deep))
  # body and roof
  hips = symmetric([(0, 47), (64, 47), (80, 56), (92, 63), (98, 74), (99.5, 92), (98.5, 112), (97, 128), (92, 133), (0, 133)])
  shapes.append((hips, paint, dark))
  roof = symmetric([(0, 3), (26, 3.6), (42, 6.5), (50, 12), (60, 31), (70, 49), (66, 54), (0, 54)])
  shapes.append((roof, light, paint))
  # shark fin
  shapes.append(([(-1.7, 4), (-.8, -1), (.8, -1), (1.7, 4)], dark))
  # rear window, with a sky reflection
  window = symmetric([(0, 10), (34, 11), (43, 14), (52, 32), (60, 46.5), (0, 48.5)])
  shapes.append((window, (44, 54, 70), GLASS))
  shapes.append(([(-40, 14), (-8, 11), (-30, 47.5), (-56, 46)], (255, 255, 255, .13), (255, 255, 255, .02)))
  for y, w in ((20, 42), (26, 46), (32, 49), (38, 53)):  # defroster
    shapes.append(([(-w, y), (w, y), (w, y + .5), (-w, y + .5)], (255, 255, 255, .05)))
  # trunk lid and lip spoiler
  shapes.append((symmetric([(0, 50), (61, 48.5), (74, 56), (0, 58)]), light, paint))
  shapes.append((symmetric([(0, 57.6), (62, 55.6), (69, 53.6), (70, 57), (62, 61.4), (0, 63)]), mix(paint, (0, 0, 0), .15), deep))
  shapes.append((symmetric([(0, 57.6), (62, 55.6), (69, 53.6), (69, 54.4), (62, 56.6), (0, 58.6)]), (255, 255, 255, .35)))
  # broad highlight across the hips
  for side in both([(72, 54), (91, 64), (97.5, 76), (97, 90), (93, 74), (84, 62)]):
    shapes.append((smooth(side, 4), (255, 255, 255, .30), (255, 255, 255, 0)))
  # gloss strip that joins the lights
  shapes.append((symmetric([(0, 65), (62, 66.5), (56, 74), (0, 75)]), (40, 43, 50), (12, 13, 16)))
  shapes.append((symmetric([(0, 65), (62, 66.5), (62, 67.3), (0, 66)]), (255, 255, 255, .30)))
  # taillight housings: dark, with a red C around the outside
  for side in both(LIGHT_BAR):
    shapes.append((side, (32, 6, 10), (18, 4, 8)))
  # trunk opening
  for side in both([(49, 88), (46.5, 102), (41, 105), (0, 106), (0, 105.2), (40.6, 104.2), (45.6, 101.4), (48, 88)]):
    shapes.append((side, (0, 0, 0, .45)))
  shapes.append((symmetric([(0, 98), (45, 97), (42, 103), (0, 104.5)]), (0, 0, 0, .0), (0, 0, 0, .22)))
  # plate
  shapes.append((symmetric([(0, 78), (21, 78), (21, 95), (0, 95)]), (0, 0, 0, .28)))
  shapes.append((symmetric([(0, 79), (19.5, 79), (19.5, 93.5), (0, 93.5)]), (236, 239, 243), (205, 210, 218)))
  letters = {-9.6: [((-4, -4), (-2, 4)), ((-2, 4), (0, -2)), ((0, -2), (2, 4)), ((2, 4), (4, -4))],
             .4: [((-2.6, -4), (-2.6, 4)), ((-2.6, -3.4), (2, -3.4)), ((2, -3.8), (2, .2)), ((-2.6, 0), (2, 0)), ((-.4, 0), (2.6, 4))],
             9.4: [((-3, -4), (3, 4)), ((3, -4), (-3, 4))]}
  for x, strokes in letters.items():
    for a, b in strokes:
      shapes.append((_stroke((a[0] + x, a[1] + 86.3), (b[0] + x, b[1] + 86.3), 1.7), (28, 46, 104)))
  # badge
  shapes.append((ellipse(0, 70, 8, 5), (196, 202, 212), (120, 126, 138)))
  shapes.append((ellipse(0, 70, 6.9, 4.1), (30, 62, 160), (14, 30, 92)))
  for x, y, r in ((-3.4, -.8, 1), (.2, -1.6, .55), (2, -.4, .55), (3.6, .9, .55), (.2, 1.4, .55), (-1.4, 1.2, .5)):
    shapes.append((ellipse(x, 70 + y, r, r, 8), (235, 240, 250)))
  # lower bumper: black, climbing at the corners
  bumper = symmetric([(0, 113), (55, 112.5), (68, 107), (88, 103), (97.5, 102), (99.5, 112), (98, 131), (92, 140), (74, 146), (0, 147)])
  shapes.append((bumper, (47, 50, 57), (17, 18, 21)))
  shapes.append((symmetric([(0, 113), (55, 112.5), (68, 107), (88, 103), (97.5, 102), (97.5, 103), (88, 104.2), (68, 108.4), (55, 114), (0, 114.5)]),
                 (255, 255, 255, .16)))
  for side in both([(66, 113.5), (90, 110), (92, 124), (74, 127)]):  # corner vents
    shapes.append((side, (10, 11, 13)))
  for y in (120, 123.4):
    for side in both([(71, y + 1.4), (91, y - .6), (91, y + .3), (71.6, y + 2.3)]):
      shapes.append((side, (62, 66, 74)))
  for side in both([(69.5, 114.6), (88, 111.8), (88.6, 116.2), (71, 118.4)]):  # reflectors
    shapes.append((side, (196, 24, 28), (120, 12, 18)))
  # diffuser
  shapes.append((symmetric([(0, 128), (33, 128), (40, 143), (0, 145)]), (9, 10, 12), (24, 26, 30)))
  for x in (0, 13, 26):
    for side in both([(x - .9, 129), (x + .9, 129), (x + 2, 144), (x - .4, 144)]):
      shapes.append((side, (58, 61, 69), (28, 30, 35)))
  # four round tips
  for x in (49.5, 62.5):
    for sign in (-1, 1):
      shapes.append((ellipse(sign * x, 140.5, 6.1, 5.3), (232, 236, 242), (112, 118, 128)))
      shapes.append((ellipse(sign * x, 140.9, 4.5, 3.8), (6, 6, 8), (34, 35, 40)))
  return shapes


def _light_shapes(color, core) -> list[tuple]:
  shapes: list[tuple] = []
  # the C: along the top, around the outside and back along the bottom
  for side in both([(61, 68.8), (89.6, 66.9), (92.4, 68.8), (90.8, 79.2), (87.4, 81.6), (54.4, 86), (53.4, 84.2),
                    (85.6, 78.6), (87.6, 77), (88.6, 71.4), (87.6, 70.2), (60, 72)]):
    shapes.append((side, color))
  for side in both([(63, 69.9), (88.6, 68.2), (90.6, 69.6), (89.2, 78.4), (86.6, 80.4), (57, 84.6), (56.8, 84),
                    (86, 79.6), (88.2, 78), (89.4, 70.2), (88.2, 69), (63, 70.6)]):
    shapes.append((side, core))
  return shapes


def _place(shapes, scale: float) -> list[tuple]:
  return [((np.asarray(points) + (WIDTH / 2, 8)) * scale, *colors) for points, *colors in shapes]


class Car:
  """The parts of one car at one size. width is the width of the body on screen"""

  def __init__(self, paint: str, width: float):
    self.scale = width / 200
    w, h = round(WIDTH * self.scale), round(HEIGHT * self.scale)
    color = PAINTS.get(paint, PAINTS[DEFAULT_PAINT])
    self.body = Layer.paint(w, h, _place(_body_shapes(color), self.scale))
    self.lights_off = Layer.paint(w, h, _place(_light_shapes(LENS, mix(LENS, (255, 255, 255), .12)), self.scale))
    self.lights = Layer.paint(w, h, _place(_light_shapes(LIT, (255, 214, 200)), self.scale))
    # light spilling past the lamps, and red on the road
    pad = round(46 * self.scale)
    self.pad = pad
    lamps = np.pad(self.lights.pixels[..., 3] / 255, pad)
    lamps = np.pad(lamps, [(0, n % 2) for n in lamps.shape])
    halo = soft_blur(lamps[..., None], (1.5, 5 * self.scale), (1.5, 16 * self.scale))[..., 0]
    self.halo = Layer.glow(np.clip(halo, 0, .85), (255, 38, 34))
    y, x = np.mgrid[:round(44 * self.scale), :w + 2 * pad]
    x, y = (x / x.max() - .5) * 2, y / y.max()
    pools = sum(np.exp(-((x - c) / .24) ** 2) for c in (-.52, .52))
    self.pool = Layer.glow(.34 * pools * np.exp(-((y - .22) / .34) ** 2), (255, 40, 34))
    self.shadow = Layer.glow(.72 * np.exp(-(np.abs(x) / .74) ** 6) * np.exp(-((y - .3) / .24) ** 2), (0, 0, 0))

  def bake(self, shade=(255, 255, 255), pool: float = 1.0) -> 'BakedCar':
    """Merge the parts. shade darkens the paint at night, pool is the red on the road. Safe in any thread"""
    p = self.pad
    ground = round(168 * self.scale)
    width, road = self.halo.width, ground + p - round(13 * self.scale)
    height = road + self.pool.height
    white = (255, 255, 255)
    solid = Layer.stack(width, height, [(self.shadow, 0, road, 1., white), (self.body, p, p, 1., shade), (self.lights_off, p, p, 1., white)])
    under = Layer.stack(width, height, [(self.pool, 0, road, pool, white)]).pixels
    body = Layer.stack(width, height, [(self.body, p, p, 1., white)]).pixels
    under = Layer(under * (1 - body[..., 3:] / 255.))  # the car hides the road behind it
    light = Layer.stack(width, height, [(under, 0, 0, 1., white), (self.lights, p, p, 1., white), (self.halo, 0, 0, 1., white)])
    return BakedCar(width, height, ground + p, solid.trimmed(), light.trimmed())


@dataclass(frozen=True)
class BakedCar:
  width: int
  height: int
  ground: int  # where the tires touch, in rows from the top
  solid: Layer
  light: Layer  # what the car gives off

  def draw(self, x: float, ground: float, glow: float = 1.0, size: float = 1.0, alpha: float = 1.0):
    """x is the middle of the car and ground is where the tires touch"""
    left, top = x - self.width / 2 * size, ground - self.ground * size
    if size == 1:
      left, top = round(left), round(top)  # whole pixels are sharper, and faster to draw
    for layer, strength in ((self.solid, alpha), (self.light, alpha * min(1., glow))):
      layer.draw(left, top, strength, layer.width * size, layer.height * size)


@functools.lru_cache(maxsize=2)
def car(paint: str, width: float) -> Car:
  return Car(paint, width)
