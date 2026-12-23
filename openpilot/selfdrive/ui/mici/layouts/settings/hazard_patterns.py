"""Screen-only hazard patterns. Durations are in milliseconds, sides are (left, right)."""

OFF = (False, False)
LEFT = (True, False)
RIGHT = (False, True)
BOTH = (True, True)

# Only Factory uses observed WRX timing. The others are illustrative animations.
FACTORY = "Factory"
PATTERNS = {
  FACTORY: ((330, BOTH), (330, OFF)),
  "Double Flash": ((140, BOTH), (120, OFF), (140, BOTH), (590, OFF)),
  "Triple Flash": ((140, BOTH), (120, OFF), (140, BOTH), (120, OFF), (140, BOTH), (590, OFF)),
  "Strobe": ((70, BOTH), (280, OFF)),
  "Wig-Wag": ((300, LEFT), (80, OFF), (300, RIGHT), (80, OFF)),
  "Alternating Double Flash": tuple(phase for side in (LEFT, RIGHT)
                                    for phase in ((125, side), (110, OFF), (125, side), (170, OFF))),
}


def lamps_at(pattern: str, elapsed_ms: int) -> tuple[bool, bool]:
  """Sample by elapsed time so missed display frames never accumulate timing error."""
  if elapsed_ms < 0:
    return OFF
  phases = PATTERNS.get(pattern, PATTERNS[FACTORY])
  offset = elapsed_ms % sum(duration for duration, _ in phases)
  for duration, lamps in phases:
    if offset < duration:
      return lamps
    offset -= duration
  return OFF
