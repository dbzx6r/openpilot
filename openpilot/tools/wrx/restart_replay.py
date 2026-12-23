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


class WrxRestartInterface(WrxMadsInterface):
  restart = Restart.WAIT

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
    elif alt.vl_all["Wheel_Speeds"]["FL"]:
      status = alt.vl["Cruise_Status"]
      if any(alt.vl["Wheel_Speeds"][wheel] for wheel in ("FL", "FR", "RL", "RR")):
        if ((self.restart == Restart.REQUESTED and self._holding) or
            (self.restart == Restart.STOPPED and cs.vEgoRaw >= 20 * CV.MPH_TO_MS)):
          self.restart = Restart.MOVING
      elif self.restart == Restart.REQUESTED:
        self.restart = Restart.WAIT
      elif (self.restart == Restart.MOVING and not status["WRX_Gear_Indicator"] and
            (status["Clutch_Depressed"] or pt.vl["Throttle"]["Neutral"])):
        self.restart = Restart.STOPPED

    if self.restart == Restart.STOPPED:
      return 5 * CV.MPH_TO_MS
    return super()._standby_minimum(cs)
