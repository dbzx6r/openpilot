"""Final WRX vote while waiting for the next CAN batch."""
import math
import time

from opendbc.car.subaru.values import WRX_INPUT_TIMEOUT_NS
from opendbc.car.subaru.wrx_controller import CAMERA_NS, CONTROL_NS, WrxController
from openpilot.cereal import log, messaging


def reconcile_wrx_selection(controller: WrxController, camera: tuple[int, int] | None, packets: list[bytes]):
  # Only a single matching CAN publication can carry a previous angle
  # forward. The receipt identifies selection, not physical EPS delivery.
  if controller.expected_camera is None or camera is None:
    return
  if len(packets) == 1:
    with log.Event.from_bytes(packets[0]) as event:
      if (event.valid and event.which() == 'can' and event.logMonoTime == camera[0] > controller.last_camera > 0 and
          event.wrxSelectedCameraMonoTime == controller.last_camera and camera[1] == controller.expected_camera):
        return
  # A missed slot resets the board's angle baseline to measurement.
  # Let the normal next-camera entry checks and filter start there too.
  controller.active = False
  controller.expected_camera = None
  controller.pending = None


class WrxConfirmation:
  def __init__(self, can_sock):
    self.poller = messaging.Poller()
    self.poller.registerSocket(can_sock)
    # Independent non-conflating readers retain intervening vetoes and
    # leave the ordinary control cycle's subscriptions untouched.
    self.cc = messaging.sub_sock('carControl')
    self.dm = messaging.sub_sock('driverMonitoringState')
    self.state_ns = 0
    self.pending: bytes | None = None

  def begin(self, state_ns: int):
    # Bounded drain before publishing each state. Refuse a backlog.
    clear = True
    for sock in (self.cc, self.dm):
      if sock.receive(non_blocking=True) is not None and sock.receive(non_blocking=True) is not None:
        clear = False
    self.state_ns = state_ns if clear else 0

  def check(self, stage: bytes, after_ns: int, dm_ns: int, enabled: bool) -> bytes | None:
    state_ns, self.state_ns = self.state_ns, 0
    with log.Event.from_bytes(stage) as event:
      if not (state_ns and event.valid and event.which() == 'sendcan' and not event.sendcan and event._has('wrxCommand')):
        return None
      cmd = event.wrxCommand
      if (cmd.confirmMonoTime or len(cmd.data) != 8 or cmd.data[1] >> 4 != 1 or
          not (0 < cmd.cameraMonoTime <= cmd.decisionMonoTime - CONTROL_NS and cmd.decisionMonoTime <= event.logMonoTime)):
        return None
      cutoff = cmd.cameraMonoTime + CAMERA_NS
      # msgq takes whole milliseconds. Rounding up can consume nearly
      # the entire release window. Sleep only the fractional remainder
      # without spinning, then reject any CAN that queued meanwhile.
      start = time.clock_gettime_ns(time.CLOCK_BOOTTIME)
      wait = cutoff - 1_000_000 - start
      whole_ms = max(0, wait // 1_000_000)
      if start < event.logMonoTime or wait > CONTROL_NS or self.poller.poll(whole_ms):
        return None
      confirm = time.clock_gettime_ns(time.CLOCK_BOOTTIME)
      if confirm < start + whole_ms * 1_000_000:
        return None
      remaining = cutoff - 1_000_000 - confirm
      if 0 < remaining < 1_000_000:
        time.sleep(remaining * 1e-9)
        confirm = time.clock_gettime_ns(time.CLOCK_BOOTTIME)
      if not (cutoff - 1_000_000 <= confirm < cutoff and cmd.decisionMonoTime < confirm):
        return None

      control = messaging.recv_one_or_none(self.cc)
      dm = messaging.recv_one_or_none(self.dm)
      now = time.monotonic_ns()
      if (control is None or not control.valid or control.which() != 'carControl' or
          control.wrxControlStateMonoTime != state_ns or not state_ns <= after_ns < control.logMonoTime <= now or
          now - control.logMonoTime > WRX_INPUT_TIMEOUT_NS):
        return None
      cc = control.carControl
      if (not cc.latActive or cc.longActive or cc.enabled != enabled or cc.cruiseControl.cancel or
          cc.driverMonitoringEscalation or not math.isfinite(cc.actuators.steeringAngleDeg)):
        return None
      if dm is not None:
        if not dm.valid or dm.which() != 'driverMonitoringState' or dm.logMonoTime <= dm_ns:
          return None
        monitor = dm.driverMonitoringState
        if monitor.lockout or monitor.alwaysOnLockout or monitor.noResponseForceDecel:
          return None
        dm_ns = dm.logMonoTime
      if not (0 < dm_ns <= now and now - dm_ns <= WRX_INPUT_TIMEOUT_NS):
        return None

      # Keep the original angle, counter, camera and decision frozen.
      result = event.as_builder()
      result.wrxCommand.confirmMonoTime = confirm
      if self.cc.receive(non_blocking=True) is not None or self.dm.receive(non_blocking=True) is not None or self.poller.poll(0):
        return None
      published = time.clock_gettime_ns(time.CLOCK_BOOTTIME)
      if not confirm <= published < cutoff:
        return None
      result.logMonoTime = published
      return result.to_bytes()
