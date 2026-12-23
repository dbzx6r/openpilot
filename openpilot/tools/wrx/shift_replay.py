"""Clutch-down continuation experiment. No device entry point or vehicle I/O."""
from types import SimpleNamespace

from opendbc.car import Bus
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.subaru.interface import CarInterface
from opendbc.car.subaru.values import CanBus, SubaruFlags
from opendbc.car.subaru.wrx_cruise import wrx_samples, wrx_standby_motion
from opendbc.car.subaru.wrx_mads import Gear, Restart, WrxMadsInterface


class WrxShiftInterface(WrxMadsInterface):
  def __init__(self, CP):
    super().__init__(CP)
    self._last_request = 0
    # The stock interface resets its own timer whenever ACC is off.
    self._shift = SimpleNamespace(wrx_shift_start=None, wrx_clutch_release=None)

  def _shift_fresh(self, prev, cs, now):
    return (self._shift.wrx_shift_start is not None and self._last_request > 0 and 0 <= now - self._last_request < 100_000_000 and
            CarInterface._wrx_shift_valid(self._shift, prev, cs, now))

  def _standby_shift(self, prev, cs, can_packets):
    if not cs.carNotReady:
      self._shift.wrx_shift_start = None
      return False

    # Only continue an independent request. A release, rejection or missing
    # request cannot be followed by another start with the clutch still down.
    if not (self._clear and self._holding and self.mads_active and self.lateral_allowed and self.CC.standby and
            self.CC.last_angle_request and
            self.restart == Restart.MOVING and not self._override_pending and not self._angle_rejected and
            not cs.steeringPressed and not cs.brakePressed and cs.cruiseState.wrxMainQualified and
            cs.gearShifter in (Gear.neutral, Gear.unknown)):
      return False

    pt, alt = (self.can_parsers[b] for b in (Bus.pt, Bus.alt))
    if not (wrx_standby_motion(cs, pt, alt, bool(self.CP.flags & SubaruFlags.HAS_BSM), can_packets) and
            all(wrx_samples(alt, "Cruise_Status", "Clutch_Depressed")) and
            all(0 <= g <= 6 for g in wrx_samples(alt, "Cruise_Status", "WRX_Gear_Indicator"))):
      return False
    wheels = (wrx_samples(alt, "Wheel_Speeds", wheel) for wheel in ("FL", "FR", "RL", "RR"))
    if any(sum(values) * CV.KPH_TO_MS / 4 < self._standby_minimum(cs) for values in zip(*wheels, strict=True)):
      return False

    if not prev.wrxStandbyShift:
      if not prev.wrxStandbyDrive or prev.gearShifter != Gear.drive or prev.brakePressed:
        return False
      # Honor packet order if neutral and the clutch edge share a CAN drain.
      self._shift.wrx_shift_start = None
      for stamp, frames in can_packets:
        for addr, data, bus in frames:
          if bus == pt.bus and addr == 0x40 and data[3] & 0x80:
            return False
          if bus == alt.bus and addr == 0x241:
            self._shift.wrx_shift_start = stamp
            break
        if self._shift.wrx_shift_start is not None:
          break
    return self._shift_fresh(prev, cs, self._now)

  def apply(self, c, now_nanos=None):
    now = self._now if now_nanos is None else now_nanos
    cs = self.CS.out
    # A delayed sender may cross the deadline after the last CAN update.
    if cs.wrxStandbyShift and not self._shift_fresh(cs, cs, now):
      self._clear = False
    result = super().apply(c, now)
    if not self._holding or not self.CC.standby or self.CS.out.brakePressed:
      self._last_request = 0
    elif any(addr == 0x124 and bus == CanBus.main and data[1] & 0x10 for addr, data, bus in result[1]):
      self._last_request = now
    return result
