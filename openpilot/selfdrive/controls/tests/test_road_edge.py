import unittest
from types import SimpleNamespace

from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.selfdrive.controls.lib.road_edge import CLEAR_TIME, MIN_SPEED, REACTION_TIME, RoadEdgeCheck

State = log.LaneChangeState
FAST = MIN_SPEED + 2


def model(left=-9., right=9., stds=(0., 0.), lines=(0., .9, .9, 0.)):
  return SimpleNamespace(roadEdges=[SimpleNamespace(y=[left]), SimpleNamespace(y=[right])], roadEdgeStds=stds, laneLineProbs=lines)


class TestRoadEdge(unittest.TestCase):
  def check(self, seconds, m, v_ego=FAST, enabled=True, check=None):
    check = check or RoadEdgeCheck(SimpleNamespace(get_bool=lambda _: enabled))
    for _ in range(round(seconds / DT_MDL)):
      sides = check.update(m, v_ego)
    return sides, check

  def test_detects_only_the_close_side(self):
    self.assertEqual(self.check(REACTION_TIME + .2, model(right=3.))[0], (False, True))
    self.assertEqual(self.check(REACTION_TIME + .2, model(left=-3.))[0], (True, False))
    self.assertEqual(self.check(REACTION_TIME + .2, model())[0], (False, False))

  def test_needs_time_confidence_speed_and_no_lane_line(self):
    self.assertEqual(self.check(REACTION_TIME - .1, model(right=3.))[0], (False, False))
    self.assertEqual(self.check(2., model(right=3., stds=(0., .9)))[0], (False, False))
    self.assertEqual(self.check(2., model(right=3., lines=(0., .9, .9, .8)))[0], (False, False))
    self.assertEqual(self.check(2., model(right=3.), v_ego=MIN_SPEED - 1)[0], (False, False))
    self.assertEqual(self.check(2., model(right=3.), enabled=False)[0], (False, False))

  def test_ignores_a_flicker_then_clears(self):
    _, check = self.check(2., model(right=3.))
    self.assertEqual(self.check(CLEAR_TIME - .1, model(), check=check)[0], (False, True))
    self.assertEqual(self.check(CLEAR_TIME + .1, model(), check=check)[0], (False, False))

  def nudge(self, left, road_edges, wrx=False, blindspot=False):
    helper = DesireHelper()
    cs = car.CarState.new_message(vEgo=FAST, leftBlinker=left, rightBlinker=not left, leftBlindspot=blindspot and left, rightBlindspot=blindspot and not left)
    helper.update(cs, True, 0., road_edges=road_edges)
    cs.steeringPressed, cs.steeringTorque = True, 120 if left else -120
    helper.update(cs, not wrx, 0., wrx_override=wrx, road_edges=road_edges)
    return helper, cs

  def test_blocks_the_nudge_on_that_side(self):
    for left in (True, False):
      edge = (left, not left)
      for wrx in (False, True):
        with self.subTest(left=left, wrx=wrx):
          helper, _ = self.nudge(left, edge, wrx)
          self.assertEqual((helper.lane_change_state, helper.desire), (State.preLaneChange, log.Desire.none))
          self.assertTrue(helper.road_edge_blocked)
          self.assertFalse(helper.wrx_nudge)
          # the other side's edge doesn't matter
          helper, _ = self.nudge(left, edge[::-1], wrx)
          self.assertEqual(helper.lane_change_state, State.laneChangeStarting)
          self.assertFalse(helper.road_edge_blocked)

  def test_does_not_interrupt_a_started_change(self):
    helper, cs = self.nudge(True, (False, False))
    helper.update(cs, True, 1., road_edges=(True, True))
    self.assertEqual(helper.desire, log.Desire.laneChangeLeft)

  def test_blind_spot_keeps_its_own_alert(self):
    helper, _ = self.nudge(True, (True, False), blindspot=True)
    self.assertEqual(helper.lane_change_state, State.preLaneChange)
    self.assertFalse(helper.road_edge_blocked)


if __name__ == "__main__":
  unittest.main()
