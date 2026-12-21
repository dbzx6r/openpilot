"""Two inert WRX exchanges followed by one application commit, all in the original camera slot."""
import math
import time
from collections.abc import Callable

from opendbc.car.subaru.subarucan import subaru_checksum
from opendbc.car.subaru.values import WRX_INPUT_TIMEOUT_NS
from opendbc.car.subaru.wrx_controller import CAMERA_NS, CONTROL_NS, WrxController
from openpilot.cereal import log, messaging


def _committed_angle(commit: bytes | None, origin: int, counter: int) -> float:
  if commit is not None:
    with log.Event.from_bytes(commit) as event:
      cmd = event.wrxCommand
      data = cmd.data
      if (event.valid and event.which() == 'sendcan' and not event.sendcan and cmd.cameraMonoTime == origin and
          cmd.commitMonoTime and not cmd.skipMonoTime and len(data) == 8 and data[1] == 0x10 | counter and
          data[0] == subaru_checksum(0x124, None, bytearray(data))):
        # ES_LKAS_ANGLE.LKAS_Output is signed 17-bit little endian with scale -0.01 degrees.
        raw = int.from_bytes(data[5:], "little")
        return ((raw & 0x10000) - (raw & 0xffff)) * 0.01
  return 0.


def reconcile_wrx_selection(controller: WrxController, camera: tuple[int, int] | None, packets: list[bytes],
                            commit: bytes | None = None) -> float:
  # Only a single matching CAN publication can carry a previous angle
  # forward. The receipt identifies selection, not physical EPS delivery.
  if controller.expected_camera is None or camera is None:
    return 0.
  if len(packets) == 1:
    with log.Event.from_bytes(packets[0]) as event:
      if (event.valid and event.which() == 'can' and event.logMonoTime == camera[0] > controller.last_camera > 0 and
          not event.wrxSkippedCameraMonoTime and event.wrxSelectedCameraMonoTime == controller.last_camera and camera[1] == controller.expected_camera):
        return _committed_angle(commit, controller.last_camera, camera[1])
  reset_wrx_reference(controller)
  return 0.


def reset_wrx_reference(controller: WrxController):
  # A missed slot resets the board's angle baseline to measurement.
  # Let the normal next-camera entry checks and filter start there too.
  controller.active = False
  controller.expected_camera = None
  controller.pending = None


def _interrupted_vote(cmd, now: int, packets: list[bytes]):
  """CAN won the race. Either acknowledge proven fallback or withdraw, never confirm."""
  if len(packets) != 1:
    return None
  with log.Event.from_bytes(packets[0]) as batch:
    stamp = batch.logMonoTime
    age = stamp - cmd.cameraMonoTime
    if (not batch.valid or batch.which() != 'can' or not batch.can or batch.wrxSelectedCameraMonoTime or
        not 18_000_000 <= age < CAMERA_NS or not cmd.decisionMonoTime < stamp <= now):
      return None
    cameras = [frame for frame in batch.can if frame.src == 2 and frame.address == 0x124]
    result = log.Event.new_message(valid=True)
    result.init('sendcan', 0)
    notice = result.init('wrxCommand')
    notice.cameraMonoTime = cmd.cameraMonoTime
    counter = cmd.data[1] & 15
    if len(cameras) == 1 and batch.wrxSkippedCameraMonoTime == cmd.cameraMonoTime:
      data = cameras[0].dat
      if (len(data) != 8 or data[1] & 31 != counter or data[0] != subaru_checksum(0x124, None, bytearray(data))):
        return None
      notice.decisionMonoTime = cmd.decisionMonoTime
      notice.skipMonoTime = stamp
    elif not cameras and not batch.wrxSkippedCameraMonoTime and age < 19_000_000:
      # An extra CAN poll arrived before the vote. The camera hasn't
      # advanced. Consume the original stage with a zero-body withdrawal.
      notice.decisionMonoTime = now
      data = bytearray(8)
      data[1] = counter
      data[0] = subaru_checksum(0x124, None, data)
      notice.data = bytes(data)
    else:
      return None
    return result


class WrxConfirmation:
  def __init__(self, can_sock):
    self.poller = messaging.Poller()
    self.poller.registerSocket(can_sock)
    # Independent non-conflating readers retain intervening vetoes and
    # leave the ordinary control cycle's subscriptions untouched.
    self.cc = messaging.sub_sock('carControl')
    self.dm = messaging.sub_sock('driverMonitoringState')
    self.receipts = messaging.sub_sock('wrxStageReceipt')
    self.receipt_poller = messaging.Poller()
    self.receipt_poller.registerSocket(self.receipts)
    self.state_ns = 0
    self.pending: bytes | None = None
    self.provisional: tuple[bytes, int, int, int] | None = None
    self.committed: bytes | None = None  # for carOutput only, never authorizes transmission

  def begin(self, state_ns: int):
    # Bounded drain before publishing each state. Refuse a backlog.
    # Initialize the non-conflating reader before sending any stage.
    # An orphaned receipt cannot be applied to a later proposal.
    clear = self.receipts.receive(non_blocking=True) is None and self.provisional is None
    self.provisional = None
    for sock in (self.cc, self.dm):
      if sock.receive(non_blocking=True) is not None and sock.receive(non_blocking=True) is not None:
        clear = False
    self.state_ns = state_ns if clear else 0

  def _receipt(self, cmd, sent_ns: int) -> tuple[int, int, int] | None:
    # One bounded wait. A timeout can never move a deadline. In both
    # phases the board still holds an inert proposal while we wait.
    ack = messaging.recv_one_or_none(self.receipts)
    if ack is None and self.receipt_poller.poll(1):
      ack = messaging.recv_one_or_none(self.receipts)
    if (ack is None or not ack.valid or ack.which() != 'wrxStageReceipt' or
        self.receipts.receive(non_blocking=True) is not None):
      return None
    r = ack.wrxStageReceipt
    age, start, end = r.ageUs, r.spiStartNs, r.spiEndNs
    if (r.cameraMonoTime != cmd.cameraMonoTime or r.decisionMonoTime != cmd.decisionMonoTime or
        r.confirmMonoTime != cmd.confirmMonoTime or not sent_ns <= start < end <= ack.logMonoTime or
        end - start >= 1_000_000 or not (cmd.decisionMonoTime - cmd.cameraMonoTime) // 1000 <= age < 20_000):
      return None
    return age, end, ack.logMonoTime

  def check(self, stage: bytes, after_ns: int, dm_ns: int, enabled: bool,
            read_can: Callable[[], list[bytes]] | None = None, *, staged_dm=None) -> bytes | None:
    state_ns, self.state_ns = self.state_ns, 0
    with log.Event.from_bytes(stage) as event:
      if not (state_ns and event.valid and event.which() == 'sendcan' and not event.sendcan and event._has('wrxCommand')):
        return None
      cmd = event.wrxCommand
      if (cmd.confirmMonoTime or cmd.commitMonoTime or cmd.receiptEndNs or cmd.skipMonoTime or len(cmd.data) != 8 or cmd.data[1] >> 4 != 1 or
          not (0 < cmd.cameraMonoTime <= cmd.decisionMonoTime - CONTROL_NS and cmd.decisionMonoTime <= event.logMonoTime)):
        return None
      cutoff = min(cmd.cameraMonoTime + CAMERA_NS, cmd.decisionMonoTime + CONTROL_NS)
      receipt = self._receipt(cmd, event.logMonoTime)
      if receipt is None:
        return None
      age, received, published = receipt
      # Schedule from the latest possible sampling instant. The two
      # clocks need not be synchronized. An estimate can only trigger
      # an inert probe. Panda must actually observe the final millisecond.
      target = received + max(0, 19_000 - age) * 1000
      # msgq takes whole milliseconds. Rounding up can consume nearly
      # the entire release window. Sleep only the fractional remainder
      # without spinning. Queued CAN always precludes a positive vote.
      start = time.clock_gettime_ns(time.CLOCK_BOOTTIME)
      wait = target - start
      whole_ms = max(0, wait // 1_000_000)
      if start < published or max(target, start) >= cutoff or wait > CONTROL_NS:
        return None
      interrupted = bool(self.poller.poll(whole_ms))
      if interrupted and read_can is None:
        return None
      confirm = time.clock_gettime_ns(time.CLOCK_BOOTTIME)
      if not interrupted:
        if confirm < start + whole_ms * 1_000_000:
          return None
        remaining = target - confirm
        if 0 < remaining < 1_000_000:
          time.sleep(remaining * 1e-9)
          confirm = time.clock_gettime_ns(time.CLOCK_BOOTTIME)
        if confirm < target:
          return None
      if not cmd.decisionMonoTime < confirm < cutoff or confirm < start:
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
        if not dm.valid or dm.which() != 'driverMonitoringState' or dm.logMonoTime < dm_ns:
          return None
        monitor = dm.driverMonitoringState
        # A publication between begin() and card's monitoring poll reaches
        # both readers. Match that one sample without advancing its age.
        if dm.logMonoTime == dm_ns and not (staged_dm is not None and state_ns < dm_ns <= after_ns and
                                            monitor.to_dict() == staged_dm.to_dict()):
          return None
        if monitor.lockout or monitor.alwaysOnLockout or monitor.noResponseForceDecel:
          return None
        dm_ns = dm.logMonoTime
      if not (0 < dm_ns <= now and now - dm_ns <= WRX_INPUT_TIMEOUT_NS):
        return None

      if self.cc.receive(non_blocking=True) is not None or self.dm.receive(non_blocking=True) is not None:
        return None
      # An empty msgq poll(0) can yield to the scheduler. Drain the
      # same CAN socket nonblocking instead. card keeps every raw packet
      # for the usual state update, including a late or invalid batch.
      packets = read_can() if read_can is not None else None
      if interrupted or (packets if packets is not None else self.poller.poll(0)):
        if not packets:
          return None
        result = _interrupted_vote(cmd, confirm, packets)
        if result is None:
          return None
      else:
        # Keep the original angle, counter, camera and decision frozen.
        result = event.as_builder()
        result.wrxCommand.confirmMonoTime = confirm
        result.wrxCommand.receiptEndNs = received
      # Log the exact carState behind this checked control for the rlog.
      # This ID stays outside the command and is never sent to Panda.
      result.wrxControlStateMonoTime = control.wrxControlStateMonoTime
      published = time.clock_gettime_ns(time.CLOCK_BOOTTIME)
      if not confirm <= published < cutoff:
        return None
      result.logMonoTime = published
      payload = result.to_bytes()
      if result.wrxCommand.confirmMonoTime:
        self.provisional = (payload, control.logMonoTime, dm_ns, age)
      return payload

  def commit(self, read_can: Callable[[], list[bytes]] | None = None) -> bytes | None:
    # Consume the provisional decision before touching IPC. Never retry.
    saved, self.provisional = self.provisional, None
    if saved is None:
      return None
    payload, control_ns, dm_ns, stage_age = saved
    with log.Event.from_bytes(payload) as event:
      cmd = event.wrxCommand
      cutoff = min(cmd.cameraMonoTime + CAMERA_NS, cmd.decisionMonoTime + CONTROL_NS, cmd.confirmMonoTime + 1_000_000)
      receipt = self._receipt(cmd, event.logMonoTime)
      if receipt is None:
        return None
      age, received, published = receipt
      if (not 19_000 <= age < 20_000 or age < stage_age or age <= (cmd.decisionMonoTime - cmd.cameraMonoTime) // 1000 or
          not cmd.receiptEndNs < received <= published < cutoff):
        return None
      # The original matched control and monitoring result must still
      # be current. Even a second nominal update needs a new decision.
      result = event.as_builder()
      result.wrxCommand.receiptEndNs = received
      now = time.monotonic_ns()
      # Panda already received CONFIRM. Reserve its full remaining 1 ms
      # lifetime plus one board timer tick so a sample cannot expire between
      # COMMIT and selection, even if the successor crosses the nominal period.
      input_budget = WRX_INPUT_TIMEOUT_NS - 1_001_000
      if (not 0 <= now - control_ns <= input_budget or not 0 <= now - dm_ns <= input_budget or
          self.cc.receive(non_blocking=True) is not None or self.dm.receive(non_blocking=True) is not None or
          (read_can() if read_can is not None else self.poller.poll(0))):
        return None
      stamp = time.clock_gettime_ns(time.CLOCK_BOOTTIME)
      if not published <= stamp < cutoff or stamp <= received:
        return None
      result.wrxCommand.commitMonoTime = stamp
      result.logMonoTime = stamp
      return result.to_bytes()
