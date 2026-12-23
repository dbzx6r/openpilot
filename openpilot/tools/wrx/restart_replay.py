"""Apply the offline speed policy to the same interface used by card."""
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.subaru.wrx_mads import Restart, WrxMadsInterface


class WrxRestartInterface(WrxMadsInterface):
  def _standby_minimum(self, cs):
    if self.restart == Restart.LAUNCH:
      return 5 * CV.MPH_TO_MS
    return super()._standby_minimum(cs)
