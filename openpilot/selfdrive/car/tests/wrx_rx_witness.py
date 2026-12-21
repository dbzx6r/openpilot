"""Offline WRX replay evidence. No transport, publication or authorization.

Save the controller before its second update. Keep the exact state and the
original BOOTTIME decision timestamp for recomputation. The replay driver owns
receipt matching, stream ordering, withdrawals and superseding observations.
"""
from copy import copy
import math
import struct

import capnp
from opendbc.can import CANPacker
from opendbc.car.subaru.subarucan import subaru_checksum
from opendbc.car.subaru.values import WRX_INPUT_TIMEOUT_NS
from opendbc.car.subaru.wrx_controller import CAMERA_NS, CONTROL_NS, WrxController

WITNESS = struct.Struct("<QQQQQQII8s")
MAGIC = 0x31585257


def _timestamp(value) -> bool:
  return type(value) is int and 0 < value < 1 << 64


def _valid_control(control) -> bool:
  if not control.valid or control.which() != 'carControl':
    return False
  cc = control.carControl
  return (cc.latActive and not cc.longActive and not cc.cruiseControl.cancel and not cc.driverMonitoringEscalation and
          math.isfinite(cc.actuators.steeringAngleDeg))


def _valid_proposal(data: bytes) -> bool:
  if not isinstance(data, bytes) or len(data) != 8:
    return False
  # Signed 17-bit LKAS_Output, in hundredths of a degree.
  angle = int.from_bytes(data[5:7], 'little') - ((data[7] & 1) << 16)
  return (data[0] == subaru_checksum(0x124, None, bytearray(data)) and data[1] >> 4 == 1 and
          data[2:5] == bytes(3) and data[7] & 0xfe == 0x30 and abs(angle) <= 19000)


def snapshot_controller(controller: WrxController) -> WrxController:
  # CP and vehicle geometry remain read-only. Pending intent is a tuple.
  snapshot = copy(controller)
  snapshot.filter = copy(controller.filter)
  return snapshot


def recompute_proposal(*, snapshot: WrxController, packer: CANPacker, control, state, decision_ns: int) -> bytes | None:
  """Repeat the original second update on isolated controller and packer state."""
  try:
    if (not _timestamp(decision_ns) or snapshot.pending is None or snapshot.expected_camera is not None or
        state.wrx_camera is not None or state.wrx_camera_ambiguous or not _valid_control(control)):
      return None
    stamp, counter, first, _ = snapshot.pending
    if (not _timestamp(stamp) or stamp != snapshot.last_camera or not 0 <= first - stamp < CONTROL_NS or
        not CONTROL_NS <= decision_ns - stamp < CAMERA_NS or not 0 <= counter <= 15):
      return None
    trial = snapshot_controller(snapshot)
    trial_packer = copy(packer)
    trial_packer.counters = packer.counters.copy()
    _, sends = trial.update(trial_packer, control.carControl, state, decision_ns)
    if not trial.active or len(sends) != 1 or trial.expected_camera != (counter + 1) % 16:
      return None
    addr, data, bus = sends[0]
    if addr == 0x124 and bus == 0 and _valid_proposal(data) and data[1] & 15 == trial.expected_camera:
      return data
  except (AttributeError, TypeError, ValueError, ArithmeticError, capnp.KjException):
    return None
  return None


def pack_witness(*, state_ns: int, after_ns: int, ack_ns: int, control, checked_ns: int, monitor, enabled: bool,
                 stage_age_us: int, proposal: bytes, recomputed: bytes | None) -> bytes | None:
  """All host timestamps are MONOTONIC. Only stage_age_us comes from the matched board receipt."""
  try:
    if not _valid_control(control) or not monitor.valid or monitor.which() != 'driverMonitoringState':
      return None
    control_ns, dm_ns = control.logMonoTime, monitor.logMonoTime
    if (not all(_timestamp(t) for t in (state_ns, after_ns, ack_ns, control_ns, checked_ns, dm_ns)) or
        not state_ns <= after_ns <= ack_ns < control_ns <= checked_ns or control.wrxControlStateMonoTime != state_ns or
        checked_ns - state_ns > CONTROL_NS or checked_ns - control_ns > CONTROL_NS or
        not 0 <= checked_ns - dm_ns <= WRX_INPUT_TIMEOUT_NS):
      return None
    dm = monitor.driverMonitoringState
    if (type(enabled) is not bool or control.carControl.enabled != enabled or dm.lockout or dm.alwaysOnLockout or dm.noResponseForceDecel or
        type(stage_age_us) is not int or not 10000 <= stage_age_us < 20000 or
        not _valid_proposal(proposal) or not isinstance(recomputed, bytes) or proposal != recomputed):
      return None
    return WITNESS.pack(state_ns, after_ns, ack_ns, control_ns, checked_ns, dm_ns, stage_age_us, MAGIC, recomputed)
  except (AttributeError, TypeError, ValueError, ArithmeticError, capnp.KjException):
    return None
