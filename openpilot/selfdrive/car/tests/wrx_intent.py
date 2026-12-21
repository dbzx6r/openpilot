"""In-memory WRX comparison at camera RX. No transport, sendcan or vehicle output.

A model step freezes an intent. Only its matching control publication can
supply it. The caller must process events in order, including all vetoes.
A later camera consumes it even on failure. No board or host clock conversion.
"""
from dataclasses import dataclass
from math import isfinite

from opendbc.car.subaru.values import WRX_INPUT_TIMEOUT_NS
from opendbc.car.subaru.wrx_controller import CAMERA_NS, CONTROL_NS
from openpilot.selfdrive.car.tests.wrx_rx_witness import _valid_proposal

WITHDRAWAL_NS = 1_000_000


@dataclass(frozen=True)
class Intent:
  serial: int
  state_ns: int
  enabled: bool
  target: float
  data: bytes


class WrxIntent:
  def __init__(self):
    self.intent: Intent | None = None
    self.scheduled_ns = self.checked_ns = self.published_ns = self.monitor_ns = self.last_state_ns = 0

  def withdraw(self):
    self.intent = None
    self.scheduled_ns = self.checked_ns = self.published_ns = 0

  def monitor(self, now: int, valid: bool, dm):
    if (not valid or now <= self.monitor_ns or dm.lockout or dm.alwaysOnLockout or dm.noResponseForceDecel):
      self.withdraw()
      self.monitor_ns = 0
    else:
      self.monitor_ns = now

  def prepare(self, state_ns: int, serial: int, cc, data: bytes) -> bool:
    self.withdraw()
    if state_ns <= self.last_state_ns:
      return False
    self.last_state_ns = state_ns
    if (serial <= 0 or not _valid_proposal(data) or not self._active(cc) or
        not self.monitor_ns or not 0 <= state_ns - self.monitor_ns <= WRX_INPUT_TIMEOUT_NS):
      return False
    self.intent = Intent(serial, state_ns, cc.enabled, cc.actuators.steeringAngleDeg, data)
    return True

  @staticmethod
  def _active(cc) -> bool:
    return (cc.latActive and not cc.longActive and not cc.cruiseControl.cancel and not cc.driverMonitoringEscalation and
            isfinite(cc.actuators.steeringAngleDeg))

  def publish(self, now: int, source_ns: int, valid: bool, cc) -> bool:
    intent = self.intent
    if (intent is None or self.published_ns or not valid or not self._active(cc) or cc.enabled != intent.enabled or
        cc.actuators.steeringAngleDeg != intent.target or source_ns != intent.state_ns or
        not 0 < now - source_ns < CONTROL_NS or not self.monitor_ns or not 0 <= now - self.monitor_ns <= WRX_INPUT_TIMEOUT_NS):
      self.withdraw()
      return False
    self.published_ns = now
    return True

  def schedule_once(self, serial: int, start_ns: int, end_ns: int, age_us: int, *, lead_ns: int) -> int:
    """Replay only. Schedule one veto check from a completed inert receipt.

    The midpoint estimates the sample instant. It never establishes the
    receipt's freshness, adjusts an input timestamp or authorizes a send.
    A check delayed by scheduling must use its actual time in check().
    """
    intent = self.intent
    if (intent is None or intent.serial != serial or not self.published_ns or self.checked_ns or self.scheduled_ns or
        not intent.state_ns <= start_ns < end_ns or end_ns - start_ns >= WITHDRAWAL_NS or
        not CONTROL_NS <= age_us * 1000 < CAMERA_NS or not 0 < lead_ns <= WITHDRAWAL_NS):
      self.withdraw()
      return 0
    estimate = (start_ns + end_ns) // 2 + CAMERA_NS - age_us * 1000
    wake = max(self.published_ns, end_ns, estimate - lead_ns)
    if wake >= intent.state_ns + CONTROL_NS:
      self.withdraw()
      return 0
    self.scheduled_ns = wake
    return wake

  def check(self, now: int, cc) -> bool:
    # A veto check can only shorten the lifetime. Any missing host input,
    # superseding publication or intervening stop consumes this observation.
    intent = self.intent
    if (intent is None or not self.published_ns or now < self.published_ns or now <= self.checked_ns or not self._active(cc) or
        (self.scheduled_ns and (now < self.scheduled_ns or self.checked_ns)) or
        cc.enabled != intent.enabled or cc.actuators.steeringAngleDeg != intent.target or now - intent.state_ns > CONTROL_NS or
        not self.monitor_ns or not 0 <= now - self.monitor_ns <= WRX_INPUT_TIMEOUT_NS):
      self.withdraw()
      return False
    self.checked_ns = now
    return True

  def consume(self, now: int, serial: int, data: bytes, *, check_ns: int, healthy: bool) -> str:
    # check_ns must describe an actual last veto check in the same clock
    # domain. Never infer it from an idle poll or refresh it on a camera.
    intent, publication, checked = self.intent, self.published_ns, self.checked_ns
    self.withdraw()
    if not healthy or intent is None or intent.serial + 1 != serial:
      return "withdrawn"
    if len(data) != 8 or data[1] & 0x10 or (data[1] & 15) != (intent.data[1] & 15):
      return "factory"
    if not publication or not intent.state_ns < publication < now:
      return "no_control"
    if now - intent.state_ns > CONTROL_NS or not self.monitor_ns or not 0 <= now - self.monitor_ns <= WRX_INPUT_TIMEOUT_NS:
      return "expired_input"
    if checked != check_ns or not publication <= check_ns < now or now - check_ns > WITHDRAWAL_NS:
      return "no_recent_check"
    return "compare"
