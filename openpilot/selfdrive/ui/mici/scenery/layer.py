"""Pictures painted once off screen, then drawn quickly every frame."""
import functools

import numpy as np
import raylib_nb as rl

Point = tuple[float, float]
Color = tuple[float, ...]  # red, green, blue 0 to 255, and optionally alpha 0 to 1


RAMP = np.linspace(0, 1, 256)[:, None]


def _pack(first, last=None) -> np.ndarray:
  """One color for rl.cpu, or 256 of them from first to last"""
  a, b = (np.array([*c[:3], 255 * (c[3] if len(c) > 3 else 1)]) for c in (first, last or first))
  colors = np.rint(a + (b - a) * RAMP if last else a[None]).astype(np.uint8)
  return np.ascontiguousarray(colors).view(np.uint32).reshape(-1)


def mix(a, b, t: float) -> tuple:
  return tuple(x + (y - x) * t for x, y in zip(a, b, strict=True))


def rgba(color, alpha: float = 1.0) -> rl.Color:
  r, g, b, *a = color
  return rl.Color(*(int(min(max(v, 0), 255)) for v in (r, g, b, 255 * alpha * (a[0] if a else 1))))


def blur(image: np.ndarray, sigma: float) -> np.ndarray:
  """Gaussian blur of the first two axes"""
  def kernel(n):
    d = np.subtract.outer(np.arange(n), np.arange(n))
    return (np.exp(-d ** 2 / (2 * sigma ** 2)) / (sigma * np.sqrt(2 * np.pi))).astype(np.float32)
  h, w = image.shape[:2]
  flat = kernel(h) @ image.reshape(h, -1).astype(np.float32)
  return (flat.reshape(h, w, -1).transpose(0, 2, 1) @ kernel(w)).transpose(0, 2, 1).reshape(image.shape)


def soft_blur(image: np.ndarray, *parts: tuple[float, float]) -> np.ndarray:
  """The sum of (strength, sigma) blurs of an even-sized image. Works at half size, which doesn't show once blurred"""
  h, w = image.shape[:2]
  small = image.reshape(h // 2, 2, w // 2, 2, -1).mean(axis=(1, 3))
  small = sum(strength * blur(small, sigma / 2) for strength, sigma in parts)
  out = np.pad(small.repeat(2, axis=0).repeat(2, axis=1), ((1, 1), (1, 1), (0, 0)), mode="edge")
  out = (out[:-2] + 2 * out[1:-1] + out[2:]) / 4
  return (out[:, :-2] + 2 * out[:, 1:-1] + out[:, 2:]) / 4


def smooth(points, steps: int = 8) -> np.ndarray:
  """A closed curve through the points. Repeat a point to keep its corner sharp"""
  p = np.asarray(points, dtype=np.float64)
  t = np.linspace(0, 1, steps, endpoint=False)[:, None]
  out = []
  for i in range(len(p)):
    a, b, c, d = p[i - 1], p[i], p[(i + 1) % len(p)], p[(i + 2) % len(p)]
    out.append(.5 * (2 * b + (c - a) * t + (2 * a - 5 * b + 4 * c - d) * t ** 2 + (3 * b - a - 3 * c + d) * t ** 3))
  return np.concatenate(out)


def ellipse(x: float, y: float, rx: float, ry: float, n: int = 40) -> np.ndarray:
  t = np.linspace(0, 2 * np.pi, n, endpoint=False)
  return np.stack([x + rx * np.cos(t), y + ry * np.sin(t)], axis=1)


class Layer:
  """A transparent picture in screen pixels, with colors already multiplied by alpha as rl.cpu.blit expects.
  Painting happens at 3 times the size, so edges come out smooth"""
  OVERSAMPLE = 3

  def __init__(self, pixels: np.ndarray):
    self.pixels = np.ascontiguousarray(np.clip(np.rint(pixels), 0, 255).astype(np.uint8))
    self.height, self.width = pixels.shape[:2]

  @classmethod
  def paint(cls, width: int, height: int, shapes) -> 'Layer':
    """shapes: (points, color), or (points, top color, bottom color) for a gradient down the shape"""
    k = cls.OVERSAMPLE
    w, h = width * k, height * k
    buffer = np.zeros((h, w), dtype=np.uint32)
    rl.cpu.target(buffer, w, h, w * 4)
    for points, *colors in shapes:
      pts = np.ascontiguousarray(np.asarray(points) * k, dtype=np.float32)
      if len(colors) == 1:
        rl.cpu.polygon(pts, _pack(colors[0]))
      else:
        top, bottom = float(pts[:, 1].min()), float(pts[:, 1].max())
        span = max(bottom - top, 1e-3)
        rl.cpu.polygon(pts, _pack(*colors), 0.0, 1 / span, -top / span)
    rl.cpu.target_raylib()
    full = buffer.view(np.uint8).reshape(height, k, width, k, 4).astype(np.float32).mean(axis=(1, 3))
    return cls(full)

  @classmethod
  def glow(cls, alpha: np.ndarray, color) -> 'Layer':
    """A single color, with alpha 0 to 1"""
    out = np.empty((*alpha.shape, 4), dtype=np.float32)
    out[..., :3] = np.multiply.outer(alpha, color)
    out[..., 3] = 255 * alpha
    return cls(out)

  @classmethod
  def stack(cls, width: int, height: int, parts) -> 'Layer':
    """Several (layer, x, y, alpha, tint) in one picture, first at the bottom"""
    out = np.zeros((height, width, 4), dtype=np.float32)
    for layer, x, y, alpha, tint in parts:
      mine = layer.pixels[max(0, -y):, max(0, -x):][:height - max(0, y), :width - max(0, x)] * alpha
      mine[..., :3] *= np.asarray(tint) / 255
      part = out[max(0, y):, max(0, x):][:mine.shape[0], :mine.shape[1]]
      part *= 1 - mine[..., 3:] / 255
      part += mine
    return cls(out)

  def over(self, image: np.ndarray, x: int = 0, y: int = 0) -> None:
    """Paint onto an opaque float image, in place"""
    part = image[y:y + self.height, x:x + self.width]
    mine = self.pixels[:part.shape[0], :part.shape[1]]
    part *= 1 - mine[..., 3:] / 255
    part += mine[..., :3]

  def draw(self, x: float, y: float, alpha: float = 1.0, width: float | None = None, height: float | None = None, tint=(255, 255, 255),
           reveal: float = 1.0):
    """reveal shows only that much of the left side"""
    if alpha <= 0 or reveal <= 0:
      return
    w, h = width or self.width, height or self.height
    exact = w == self.width and h == self.height and x == int(x) and y == int(y)  # much faster
    rl.cpu.target_raylib()
    rl.cpu.blit(self.pixels, self.width, self.height, self.width * 4, False, rl.Rectangle(0, 0, self.width * reveal, self.height),
                rl.Rectangle(x, y, w * reveal, h), rl.Vector2(0, 0), 0.0, rgba(tint, alpha), not exact)


@functools.cache
def _disc() -> Layer:
  return Layer.paint(24, 24, [(ellipse(12, 12, 11, 11), (255, 255, 255))])


def draw_dot(x: float, y: float, radius: float, color, alpha: float = 1.0) -> None:
  """A filled circle with a smooth edge, for small sizes"""
  size = 24 * radius / 11
  _disc().draw(x - size / 2, y - size / 2, alpha, size, size, color)
