"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

Adapted from sunnypilot's blinker_pause_lateral.py.
See ../../selfdrived/mads/LICENSE.md for the license and attribution.
"""
from openpilot.common.constants import CV

# Lane changes need 20 mph, so a pause can never overlap the start of one.
MAX_PAUSE_MPH = 20
# Keep a pause from flickering while the speed hovers around the setting.
RESUME_MARGIN = 3 * CV.MPH_TO_MS


class BlinkerPause:
  """Release the wheel for a signaled low speed turn. This only ever withdraws steering."""

  def __init__(self):
    self.enabled = False
    self.speed = 0.
    self.paused = False

  def read_params(self, params):
    self.speed = min(params.get("BlinkerMinLateralControlSpeed", return_default=True) or 0, MAX_PAUSE_MPH) * CV.MPH_TO_MS
    self.enabled = params.get_bool("BlinkerPauseLateralControl")

  def update(self, CS, lane_changing):
    one_blinker = CS.leftBlinker != CS.rightBlinker  # hazards are not a turn
    limit = self.speed + (RESUME_MARGIN if self.paused else 0.)
    # Never let go in the middle of a lane change that slows down.
    self.paused = self.enabled and one_blinker and CS.vEgo < limit and (self.paused or not lane_changing)
    return self.paused
