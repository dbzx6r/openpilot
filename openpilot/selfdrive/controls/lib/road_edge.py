"""
Copyright (c) 2021-, rav4kumar, sunnypilot, and a number of other contributors.

Adapted from sunnypilot's relc.py, with the same thresholds.
See ../../selfdrived/mads/LICENSE.md for the license and attribution.
"""
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL

LANE_LINE_PROB = 0.2
EDGE_PROB = 0.35
REACTION_TIME = 1.0
CLEAR_TIME = 0.3
MIN_SPEED = 20 * CV.MPH_TO_MS
VEHICLE_EDGE_MARGIN = 1.08  # m
CLEARANCE = 3.7  # m, about one lane


class EdgeSide:
  def __init__(self):
    self.detected = False
    self._seen = self._clear = 0.0

  def update(self, edge: bool):
    if edge:
      self._seen = min(self._seen + DT_MDL, REACTION_TIME + CLEAR_TIME)
      self._clear = 0.0
      self.detected |= self._seen > REACTION_TIME
    else:
      self._clear += DT_MDL
      if self._clear > CLEAR_TIME:
        self._seen = 0.0
        self.detected = False


class RoadEdgeCheck:
  """Which sides have a road edge where the next lane would be. It can only block a lane change."""

  def __init__(self, params):
    self._params = params
    self._frame = 0
    self.enabled = False
    self._sides = (EdgeSide(), EdgeSide())

  def update(self, model, v_ego: float) -> tuple[bool, bool]:
    if self._frame % 50 == 0:
      self.enabled = self._params.get_bool("RoadEdgeLaneChangeEnabled")
    self._frame += 1

    if not self.enabled or v_ego < MIN_SPEED:
      self._sides = (EdgeSide(), EdgeSide())
      return False, False

    for side, edge, std, line_prob in zip(self._sides, model.roadEdges, model.roadEdgeStds, (model.laneLineProbs[0], model.laneLineProbs[3]), strict=True):
      side.update(1.0 - std > EDGE_PROB and line_prob < LANE_LINE_PROB and abs(edge.y[0]) - VEHICLE_EDGE_MARGIN < CLEARANCE)
    return self._sides[0].detected, self._sides[1].detected
