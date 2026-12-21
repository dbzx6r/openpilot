"""Offline WRX scheduling experiment. No IPC, vehicle interface, command or approval output.

The passive trace has the board age inside each CHECK. The v4 STAGE ACK
does not. Treating CHECK as a stage receipt is a counterfactual. Every
sample needs its own bracket, including any time spent waiting for SPI.
"""
from dataclasses import dataclass

NS_PER_US = 1_000
PERIOD_NS = 20_000_000
DECISION_NS = 10_000_000
RELEASE_US = 19_000


@dataclass(frozen=True)
class Sample:
  session: int
  serial: int
  camera_ns: int  # original CAN batch timestamp, never adjusted for lag
  decision_ns: int

  @property
  def decision_us(self) -> int:
    return (self.decision_ns - self.camera_ns) // NS_PER_US


@dataclass(frozen=True)
class Receipt:
  sample: Sample
  start_ns: int
  end_ns: int
  age_us: int  # integer H7 timer difference, sampled somewhere in [start, end]
  fresh: bool


@dataclass(frozen=True)
class Window:
  first_ns: int
  last_ns: int  # inclusive, before subtracting the modeled delivery time
  age_lower_us: int
  sample: Sample
  start_ns: int
  age_us: int
  fast: int  # minimum host ps per H7 tick

  def upper_at_delivery(self, delay_ns: int) -> int:
    if delay_ns < 0:
      raise ValueError("negative delay")
    elapsed = self.first_ns + delay_ns - self.start_ns
    return self.age_us + (elapsed * NS_PER_US + self.fast - 1) // self.fast


def plan(sample: Sample, receipt: Receipt, *, ppm: int, ready_ns: int, batch_clock: bool = False) -> Window | None:
  """First opportunity under an explicit clock-rate hypothesis, without looking ahead.

  ppm bounds the host time per H7 tick, independently at every instant.
  ready_ns models availability of a fresh, matched control after the decision.
  batch_clock retains the current K+19 ms floor and K-relative offset.
  This only tests necessary timing conditions. It has no knowledge of
  driver monitoring, grants, angle, queues, controller feedback or vetoes.
  """
  if not 0 <= ppm < 1_000_000:
    raise ValueError("clock rate must stay positive")
  k, g, d = sample.camera_ns, sample.decision_ns, sample.decision_us
  a, s, r = receipt.age_us, receipt.start_ns, receipt.end_ns
  if (sample != receipt.sample or not receipt.fresh or not 0 < sample.session < 2**64 or not 0 < sample.serial < 2**64 - 1 or
      not 0 < k < g <= s < r or not 10_000 <= d <= a < 20_000 or ready_ns <= g or r - s >= 1_000_000):
    return None

  # H7 counts whole ticks. Advance the low estimate from the latest
  # possible sample (slow clock), and the high estimate from the earliest
  # possible sample (fast clock). No constant boot-time offset is assumed.
  fast, slow = 1_000_000 - ppm, 1_000_000 + ppm
  target = max(RELEASE_US, d + 1)
  if batch_clock:
    first = max(ready_ns, r, k + target * NS_PER_US)
  else:
    first = max(ready_ns, r + (max(0, target - a) * slow + NS_PER_US - 1) // NS_PER_US)
  last = min(k + PERIOD_NS - 1, g + DECISION_NS - 1, s + (19_999 - a) * fast // NS_PER_US)
  low = a + (first - r) * NS_PER_US // slow
  if first > last or low < target or (batch_clock and (first - k) // NS_PER_US > low):
    return None
  return Window(first, last, low, sample, s, a, fast)


def classify(sample: Sample, window: Window | None, interval_us: int, delay_ns: int) -> str:
  """Score after the fact. No next-frame information is available to plan()."""
  if delay_ns < 0:
    raise ValueError("negative delay")
  if interval_us <= 0:
    return 'unknown'
  if interval_us > 20_000 or interval_us - sample.decision_us > 10_000:
    return 'late_camera'
  if window is None or window.sample != sample:
    return 'no_window'
  if window.first_ns + delay_ns > window.last_ns:
    return 'late_delivery'
  if window.upper_at_delivery(delay_ns) >= interval_us:
    return 'camera_race'
  return 'inside'
