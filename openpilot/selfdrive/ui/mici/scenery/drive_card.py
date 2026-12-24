"""Shown after parking: how smooth the drive was, and its route as a line of light."""
import math

import numpy as np
import raylib_nb as rl

from openpilot.common.constants import CV
from openpilot.selfdrive.ui.mici.onroad.hud_renderer import _draw_text
from openpilot.selfdrive.ui.mici.scenery.home import ease
from openpilot.selfdrive.ui.mici.scenery.layer import Layer, draw_dot, mix, soft_blur
from openpilot.selfdrive.ui.ui_state import device, ui_state
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.scroller import NavScroller

GREEN, ORANGE, GOLD = (84, 224, 132), (255, 142, 56), (255, 206, 92)
WHITE = (255, 255, 255)
ROUTE_COLORS = [(255, 150, 50), (255, 206, 84), (255, 112, 150), (186, 104, 255), (92, 150, 255)]

RING_SIZE, RING_RADIUS, RING_WIDTH = 140, 58., 11.
GRAPH = (210, 98, 306, 84)  # x, y, width, height
ROUTE_BOX = (44, 34, 448, 140)
SHOW_TIME = 60  # s, then the screen turns off
FILL_TIME, DRAW_TIME = 1.3, 2.6  # s


def ramp(colors, t: float) -> tuple:
  t = min(max(t, 0.), 1.) * (len(colors) - 1)
  i = min(int(t), len(colors) - 2)
  return mix(colors[i], colors[i + 1], t - i)


def title(score: int) -> str:
  return "Smooth drive" if score >= 90 else "Good drive" if score >= 75 else "Lively drive"


def events_text(drive: dict) -> str:
  for kind, name in (("brakes", "hard brake"), ("corners", "hard corner"), ("gas", "hard launch")):
    if n := len(drive[kind]):
      return f"{n} {name}{'s' if n > 1 else ''}"
  return "No hard braking"


def best_text(drive: dict) -> str:
  if drive["score"] > drive["previous"]:
    return "New best!" if drive["previous"] else "Your first score"
  behind = drive["best"] - drive["score"]
  return "Tied your best" if behind == 0 else f"{behind} point{'s' if behind > 1 else ''} from your best"


def totals_text(drive: dict, metric: bool) -> str:
  distance = drive["meters"] / 1000 * (1 if metric else CV.KPH_TO_MPH)
  minutes = round(drive["seconds"] / 60)
  time = f"{minutes} minute{'s' if minutes != 1 else ''}" if minutes < 60 else f"{minutes // 60} h {minutes % 60} min"
  return f"{distance:.1f} {'km' if metric else 'miles'}, {time}"


def _arc(start: float, end: float, radius: float, width: float) -> np.ndarray:
  """Part of a ring, in turns clockwise from the top"""
  a = 2 * np.pi * np.linspace(start, end, max(3, int(abs(end - start) * 90)))
  ring = np.stack([np.sin(a), -np.cos(a)], axis=1)
  return np.concatenate([ring * (radius + width / 2), ring[::-1] * (radius - width / 2)]) + RING_SIZE / 2


class Ring:
  def __init__(self, share: float, best: float):
    track: list[tuple] = [(_arc(half, half + .5, RING_RADIUS, RING_WIDTH), (255, 255, 255, .13)) for half in (0., .5)]
    if best > 0:
      track.append((_arc(best - .006, best + .006, RING_RADIUS, RING_WIDTH + 7), GOLD))
    self._track = Layer.paint(RING_SIZE, RING_SIZE, track)
    self._share = share
    steps = max(1, round(share * 40))  # overlap a little so no seams show
    self._full = Layer.paint(RING_SIZE, RING_SIZE, [
      (_arc(share * i / steps, min(share * (i + 1) / steps + .004, share), RING_RADIUS, RING_WIDTH), self._color(share * i / steps)) for i in range(steps)])
    y, x = np.mgrid[:RING_SIZE, :RING_SIZE] - (RING_SIZE - 1) / 2
    self._turn = (np.arctan2(x, -y) / (2 * np.pi)) % 1

  @staticmethod
  def _color(turn: float) -> tuple:
    return mix((52, 190, 150), GREEN, turn)

  def draw(self, x: float, y: float, fill: float):
    self._track.draw(x, y)
    if fill <= 0 or self._share <= 0:
      return
    if fill < 1:
      Layer(self._full.pixels * (self._turn < fill * self._share)[..., None]).draw(x, y)
    else:
      self._full.draw(x, y)
    for turn in (0., fill * self._share):  # round ends
      a = 2 * math.pi * turn
      draw_dot(x + RING_SIZE / 2 + RING_RADIUS * math.sin(a), y + RING_SIZE / 2 - RING_RADIUS * math.cos(a), RING_WIDTH / 2, self._color(turn))


def _ribbon(points: np.ndarray, width: float) -> np.ndarray:
  """The outline of a thick line, one quad per step"""
  d = np.diff(points, axis=0)
  d /= np.maximum(np.hypot(*d.T), 1e-6)[:, None]
  n = np.stack([-d[:, 1], d[:, 0]], axis=1) * width / 2
  e = d * width * .18
  return np.stack([points[:-1] + n - e, points[1:] + n + e, points[1:] - n + e, points[:-1] - n - e], axis=1)


def graph(speeds: list[float], brakes: list[float]) -> tuple[Layer, np.ndarray]:
  """The speed over the drive, and its points inside the picture"""
  _, _, w, h = GRAPH
  pad = 8
  v = np.array(speeds if len(speeds) > 1 else [0., 0.])
  v = np.interp(np.linspace(0, 1, 120), np.linspace(0, 1, len(v)), v)
  v = np.convolve(np.pad(v, 2, mode="edge"), np.ones(5) / 5, mode="valid")
  pts = np.stack([np.linspace(pad, w - pad, len(v)), h - 4 - v / max(v.max(), 1.) * (h - 16)], axis=1)
  shapes: list[tuple] = [([(0, h - 3), (w, h - 3), (w, h - 2), (0, h - 2)], (255, 255, 255, .16))]
  shapes.append((np.concatenate([pts, [(pts[-1][0], h - 3), (pts[0][0], h - 3)]]), (*GREEN, .42), (*GREEN, .03)))
  t = np.linspace(0, 1, len(pts) - 1)
  for quad, at in zip(_ribbon(pts, 3.2), t, strict=True):
    hot = any(abs(at - b) < .014 for b in brakes)
    shapes.append((quad, ORANGE if hot else GREEN))
  return Layer.paint(w, h, shapes), pts


class LightLine:
  """A route drawn as light. It has only the shape, scaled to fit the screen"""

  def __init__(self, path: list[list[float]]):
    p = np.array(path) * (1, -1)
    low, high = p.min(axis=0), p.max(axis=0)
    x, y, w, h = ROUTE_BOX
    scale = min(w / max(high[0] - low[0], 1e-6), h / max(high[1] - low[1], 1e-6))
    p = (p - (low + high) / 2) * scale + (x + w / 2, y + h / 2)
    along = np.concatenate([[0], np.cumsum(np.hypot(*np.diff(p, axis=0).T))])
    along, keep = np.unique(along, return_index=True)
    n = int(np.clip(along[-1] / 2.5, 60, 420))
    self._t = np.linspace(0, 1, n)
    points = np.stack([np.interp(self._t * along[-1], along, p[keep, i]) for i in range(2)], axis=1)
    for _ in range(3):  # round off the corners left by GPS
      points[1:-1] = (points[:-2] + 2 * points[1:-1] + points[2:]) / 4
    self._points = points

    height = 200
    quads = _ribbon(points, 3.4)
    core = Layer.paint(gui_app.width, height, [(q, mix(ramp(ROUTE_COLORS, t), WHITE, .42)) for q, t in zip(quads, self._t, strict=False)])
    wide = Layer.paint(gui_app.width, height, [(q, ramp(ROUTE_COLORS, t)) for q, t in zip(_ribbon(points, 5.), self._t, strict=False)])
    wide = wide.pixels.astype(np.float32)
    glow = np.clip(soft_blur(wide, (1.15, 3.), (1.9, 9.)), 0, 255)
    glow[..., :3] = np.minimum(glow[..., :3], glow[..., 3:])
    glow *= .8
    self._full = glow * (1 - core.pixels[..., 3:] / 255.) + core.pixels
    self.layer = Layer(self._full)

    # how far along the route each pixel is, for drawing it on
    order = Layer.paint(gui_app.width, height, [(q, (255 * t, 0, 0)) for q, t in zip(_ribbon(points, 9.), self._t, strict=False)]).pixels.astype(np.float32)
    near = soft_blur(order[..., [0, 3]], (1., 7.))
    self._order = near[..., 0] / np.maximum(near[..., 1], 1e-3)
    self._comet = Layer.glow(_disc(34), WHITE)

  def at(self, t: float) -> tuple[float, float]:
    return float(np.interp(t, self._t, self._points[:, 0])), float(np.interp(t, self._t, self._points[:, 1]))

  def draw(self, x: float, y: float, progress: float, t: float):
    if progress < 1:
      shown = np.clip((progress * 1.05 - self._order) / .05, 0, 1)[..., None]
      Layer(self._full * shown).draw(x, y)
      head, tail = progress, 0.
    else:
      self.layer.draw(x, y, .93 + .07 * math.sin(t * 1.7))
      head, tail = (t * .16) % 1.12, 1.
    # a light that runs along the route
    for i in range(9 if tail else 1):
      at = head - i * .009
      if 0 <= at <= 1:
        px, py = self.at(at)
        size = 34 * (1 - i / 12)
        edge = min(1., at * 20, (1 - at) * 20) if tail else 1.
        self._comet.draw(x + px - size / 2, y + py - size / 2, edge * (.9 if i == 0 else .32 * (1 - i / 9)), size, size)


def _disc(size: int) -> np.ndarray:
  y, x = np.mgrid[:size, :size] - (size - 1) / 2
  r = np.hypot(x, y) / (size / 2)
  return np.clip(np.exp(-(r / .2) ** 2) + .45 * np.exp(-(r / .5) ** 2), 0, 1) * np.clip((1 - r) * 3, 0, 1)


class Page(Widget):
  """Its animation starts the first time it is really on screen"""

  def __init__(self):
    super().__init__()
    self.set_rect(rl.Rectangle(0, 0, gui_app.width, gui_app.height))
    self._start: float | None = None

  def restart(self):
    self._start = None

  def _elapsed(self) -> float:
    if self._start is None:
      if abs(self._rect.x) > self._rect.width / 2:
        return 0.
      self._start = rl.get_time()
    return rl.get_time() - self._start

  def _text(self, text: str, x: float, y: float, size: int, alpha: float = 1., weight=FontWeight.SEMI_BOLD, right: bool = False, center: bool = False):
    font = gui_app.font(weight)
    width = measure_text_cached(font, text, size).x
    x -= width if right else width / 2 if center else 0
    _draw_text(font, text, rl.Vector2(self._rect.x + x, self._rect.y + y), size, alpha, rl.Rectangle(0, 0, gui_app.width, gui_app.height))


class ScorePage(Page):
  def __init__(self):
    super().__init__()
    self._drive: dict | None = None

  def set_drive(self, drive: dict):
    self._drive = drive
    self._graph, self._points = graph(drive["speeds"], drive["brakes"])
    self._ring = Ring(drive["score"] / 100, drive["best"] / 100)
    self._spark = Layer.glow(_disc(26), mix(GREEN, WHITE, .5))
    self._warn = Layer.glow(_disc(30), ORANGE)
    self.restart()

  def _render(self, _):
    drive = self._drive
    if drive is None:
      return
    t = self._elapsed()
    x, y = self._rect.x, self._rect.y
    fill = ease(t / FILL_TIME)
    score = round(drive["score"] * fill)

    self._text(title(drive["score"]), 18, 6, 46, ease(t * 2), FontWeight.DISPLAY)
    self._text("Subaru WRX", 518, 18, 24, .7 * ease(t * 2 - .3), FontWeight.MEDIUM, right=True)

    self._ring.draw(x + 32, y + 72, fill)
    self._text(str(score), 102, 98, 56, 1., FontWeight.BOLD, center=True)
    self._text("of 100", 102, 154, 20, .7, FontWeight.MEDIUM, center=True)

    gx, gy, w, _ = GRAPH
    drawn = ease((t - .35) / 1.6)
    self._graph.draw(x + gx, y + gy, 1., reveal=drawn)
    if 0 < drawn < 1:
      head = drawn * w
      height = float(np.interp(head, self._points[:, 0], self._points[:, 1]))
      self._spark.draw(x + gx + head - 13, y + gy + height - 13)
    for at in drive["brakes"]:
      i = at * (len(self._points) - 1)
      px, py = (float(np.interp(i, np.arange(len(self._points)), self._points[:, c])) for c in range(2))
      if px <= drawn * w:
        size = 30 * (1 + .16 * math.sin(t * 3))
        self._warn.draw(x + gx + px - size / 2, y + gy + py - size / 2, 1., size, size)
        draw_dot(x + gx + px, y + gy + py, 5, ORANGE)

    late = ease((t - 1.2) * 1.6)
    any_hard = any(drive[k] for k in ("brakes", "gas", "corners"))
    draw_dot(x + 220, y + 203, 6, ORANGE if any_hard else GREEN, late)
    self._text(events_text(drive), 234, 190, 24, late)
    self._text(f"Best {drive['best']}", 518, 190, 24, late, right=True)
    self._text(best_text(drive), 518, 214, 20, .7 * late, FontWeight.MEDIUM, right=True)


class RoutePage(Page):
  def __init__(self):
    super().__init__()
    self._drive: dict | None = None
    self._line: LightLine | None = None

  def set_drive(self, drive: dict):
    self._drive = drive
    self._line = LightLine(drive["path"]) if drive["path"] else None
    self.restart()

  def _render(self, _):
    if self._drive is None or self._line is None:
      return
    t = self._elapsed()
    # slow at both ends
    p = min(max((t - .3) / DRAW_TIME, 0.), 1.)
    if p > 0:
      self._line.draw(self._rect.x, self._rect.y, p * p * (3 - 2 * p), rl.get_time())
    self._text("Your drive", 18, 176, 34, ease(t * 1.6), FontWeight.DISPLAY)
    self._text(totals_text(self._drive, ui_state.is_metric), 518, 186, 26, .85 * ease(t * 1.6 - .4), FontWeight.MEDIUM, right=True)


class DriveCard(NavScroller):
  """Swipe sideways between the two pages, or down to close"""

  def __init__(self):
    super().__init__(snap_items=True, spacing=0, pad=0, scroll_indicator=False, edge_shadows=False)
    self._score_page, self._route_page = ScorePage(), RoutePage()
    self._shown_drive: dict | None = None
    self._route_page.set_visible(lambda: self._shown_drive is not None and bool(self._shown_drive["path"]))
    self._scroller.add_widgets([self._score_page, self._route_page])

  def show(self, drive: dict) -> bool:
    """False if the saved drive can't be shown"""
    try:
      self._score_page.set_drive(drive)
      self._route_page.set_drive(drive)
      best_text(drive), totals_text(drive, False)
    except (KeyError, TypeError, ValueError, IndexError):
      return False
    self._shown_drive = drive
    if not gui_app.widget_in_stack(self):
      gui_app.push_widget(self)
    return True

  def show_event(self):
    super().show_event()
    device.set_override_interactive_timeout(SHOW_TIME)

  def hide_event(self):
    super().hide_event()
    device.clear_override_interactive_timeout()
