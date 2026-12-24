"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

Adapted from sunnypilot's e2e_alerts_helper.py.
See mads/LICENSE.md for the license and attribution.
"""
from opendbc.car import structs
from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL

EventName = log.OnroadEvent.EventName
GearShifter = structs.CarState.GearShifter

GO_DISTANCE = 30.  # m, the model plans to drive at least this far
LEAD_CLOSE = 8.  # m
LEAD_MOVED = 1.  # m
SETTLE_FRAMES = round(2. / DT_MDL)
ARM_FRAMES = round(1. / DT_MDL)
TRIGGER_FRAMES = round(0.3 / DT_MDL)


class StopAlerts:
  """Chimes for a stopped driver. They never affect steering or speed. Each fires at most once per stop."""

  def __init__(self):
    self.green_light_enabled = False
    self.lead_enabled = False
    self.reset()

  def reset(self):
    self.stopped = 0
    self.green_arm = self.green_go = 0
    self.lead_arm = self.lead_go = 0
    self.lead_min = 0.
    self.green_done = self.lead_done = False

  def update(self, CS, engaged, model_x, lead):
    """Call once per model frame. Returns the events to show."""
    if (not CS.standstill or CS.gasPressed or engaged or CS.parkingBrake or CS.doorOpen or
        CS.gearShifter in (GearShifter.reverse, GearShifter.park)):
      self.reset()
      return []
    self.stopped += 1
    if self.stopped < SETTLE_FRAMES:
      return []

    events = []
    # Require a planned stop first. Parked in front of open road is not a red light.
    if lead.present or not len(model_x):
      self.green_arm = self.green_go = 0
    elif model_x[-1] <= GO_DISTANCE:
      self.green_arm, self.green_go = self.green_arm + 1, 0
    elif self.green_arm < ARM_FRAMES:
      self.green_arm = 0
    else:
      self.green_go += 1
      if self.green_go >= TRIGGER_FRAMES and not self.green_done:
        self.green_done = True
        if self.green_light_enabled:
          events.append(EventName.greenLight)

    if not lead.present:
      self.lead_arm = self.lead_go = 0
    elif self.lead_arm < ARM_FRAMES:
      self.lead_min = min(self.lead_min, lead.dRel) if self.lead_arm else lead.dRel
      self.lead_arm = self.lead_arm + 1 if lead.dRel < LEAD_CLOSE else 0
    else:
      self.lead_min = min(self.lead_min, lead.dRel)
      self.lead_go = self.lead_go + 1 if lead.dRel - self.lead_min > LEAD_MOVED else 0
      if self.lead_go >= TRIGGER_FRAMES and not self.lead_done:
        self.lead_done = True
        if self.lead_enabled:
          events.append(EventName.leadDeparted)
    return events
