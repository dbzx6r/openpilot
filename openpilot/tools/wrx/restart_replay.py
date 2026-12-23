"""Offline low-speed restart profile for the WRX controller and compiled safety tests."""
from enum import Enum, auto

from opendbc.car import Bus
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.subaru.wrx_mads import WrxMadsInterface


class Restart(Enum):
  WAIT = auto()
  REQUESTED = auto()
  MOVING = auto()
  STOPPED = auto()
  LAUNCH = auto()


class WrxRestartInterface(WrxMadsInterface):
  restart = Restart.WAIT

  def update(self, can_packets):
    # Panda evaluates gear and clutch when each wheel sample arrives. Start
    # with the previous values, then consume the stock parser's decoded
    # samples in wire order, including multiple updates in a single batch.
    pt, alt = (self.can_parsers[b] for b in (Bus.pt, Bus.alt))
    status = alt.vl["Cruise_Status"]
    self._gear = status["WRX_Gear_Indicator"]
    self._clutch = status["Clutch_Depressed"]
    self._neutral = pt.vl["Throttle"]["Neutral"]
    self._batch = can_packets
    return super().update(can_packets)

  def _restart_samples(self, pt, alt):
    status, speeds = alt.vl_all["Cruise_Status"], alt.vl_all["Wheel_Speeds"]
    gears = zip(status["WRX_Gear_Indicator"], status["Clutch_Depressed"], strict=True)
    neutral = iter(pt.vl_all["Throttle"]["Neutral"])
    wheels = zip(*(speeds[w] for w in ("FL", "FR", "RL", "RR")), strict=True)
    for _, frames in self._batch:
      for addr, _, bus in frames:
        if bus == pt.bus and addr == 0x40:
          self._neutral = next(neutral)
        elif bus == alt.bus and addr == 0x241:
          self._gear, self._clutch = next(gears)
        elif bus == alt.bus and addr == 0x13A:
          speed = sum(next(wheels)) * CV.KPH_TO_MS / 4
          if speed:
            if self.restart == Restart.REQUESTED and self._holding:
              self.restart = Restart.MOVING
            elif self.restart in (Restart.STOPPED, Restart.LAUNCH):
              self.restart = Restart.MOVING if speed >= 20 * CV.MPH_TO_MS else Restart.LAUNCH
          elif self.restart == Restart.REQUESTED:
            self.restart = Restart.WAIT
          elif self.restart in (Restart.MOVING, Restart.LAUNCH):
            disconnected = not self._gear and (self._clutch or self._neutral)
            self.restart = Restart.STOPPED if disconnected else Restart.MOVING

  def apply(self, c, now_nanos=None):
    actuators, sends = super().apply(c, now_nanos)
    # A 100 Hz host tick may carry the last request without emitting a
    # 50 Hz steering frame. Only a new independent frame counts here.
    if self.restart == Restart.WAIT and self.CC.standby and any(addr == 0x124 and data[1] & 0x10 for addr, data, _ in sends):
      self.restart = Restart.REQUESTED
    return actuators, sends

  def _standby_minimum(self, cs):
    pt, alt, cam = (self.can_parsers[b] for b in (Bus.pt, Bus.alt, Bus.cam))
    dash = cam.vl["ES_DashStatus"]
    if (not self._clear or cs.cruiseState.enabled or not self.lateral_allowed or not self.switch.main_available or
        not dash["Cruise_On"] or not dash["Display_Own_Car"]):
      self.restart = Restart.WAIT
    elif self.restart != Restart.WAIT:
      try:
        self._restart_samples(pt, alt)
      except StopIteration:
        # A frame dropped by the parser cannot provide launch evidence.
        self.restart = Restart.WAIT

    if self.restart == Restart.LAUNCH:
      return 5 * CV.MPH_TO_MS
    return super()._standby_minimum(cs)
