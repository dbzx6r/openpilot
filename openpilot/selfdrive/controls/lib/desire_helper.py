from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection

LANE_CHANGE_SPEED_MIN = 20 * CV.MPH_TO_MS
LANE_CHANGE_TIME_MAX = 10.
LANE_CHANGE_START_TIME = 0.5

class DesireHelper:
  def __init__(self):
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.lane_change_timer = 0.0
    self.prev_one_blinker = False
    self.prev_steering_pressed = False
    self.steering_pressed = False
    self.wrx_nudge = False
    self.road_edge_blocked = False
    self.desire = log.Desire.none

  @staticmethod
  def get_lane_change_direction(CS):
    return LaneChangeDirection.left if CS.leftBlinker else LaneChangeDirection.right

  def wrx_change_valid(self, cs, planning):
    left = self.lane_change_direction == LaneChangeDirection.left
    return (planning and cs.leftBlinker != cs.rightBlinker and left == cs.leftBlinker and cs.vEgo >= LANE_CHANGE_SPEED_MIN and
            not (cs.leftBlindspot if left else cs.rightBlindspot) and
            (not cs.steeringPressed or (cs.steeringTorque > 80 if left else cs.steeringTorque < -80)))

  def update(self, carstate, lateral_active, lane_change_prob, *, wrx_override=False, road_edges=(False, False)):
    v_ego = carstate.vEgo
    one_blinker = carstate.leftBlinker != carstate.rightBlinker
    below_lane_change_speed = v_ego < LANE_CHANGE_SPEED_MIN

    # Independent WRX steering withdraws on the same nudge that confirms a
    # lane change. Only continue an already armed plan, once per signal.
    if self.wrx_nudge:
      lateral_active = (self.lane_change_state == LaneChangeState.laneChangeStarting and
                        self.wrx_change_valid(carstate, lateral_active or wrx_override))
      if not carstate.leftBlinker and not carstate.rightBlinker:
        self.wrx_nudge = False
    elif wrx_override:
      lateral_active = (self.lane_change_state == LaneChangeState.preLaneChange and one_blinker and
                        self.lane_change_direction == self.get_lane_change_direction(carstate))
      if lateral_active and carstate.steeringPressed:
        lateral_active = self.wrx_change_valid(carstate, True) and not self.prev_steering_pressed

    self.road_edge_blocked = False

    # only count steering presses that start after engaging
    self.steering_pressed = lateral_active and carstate.steeringPressed and (self.steering_pressed or not self.prev_steering_pressed)
    self.prev_steering_pressed = carstate.steeringPressed

    if not lateral_active or self.lane_change_timer > LANE_CHANGE_TIME_MAX:
      self.lane_change_state = LaneChangeState.off
      self.lane_change_direction = LaneChangeDirection.none
      self.lane_change_timer = 0.0
    else:
      if self.lane_change_state == LaneChangeState.off and one_blinker and not self.prev_one_blinker and not below_lane_change_speed:
        self.lane_change_state = LaneChangeState.preLaneChange
        self.lane_change_timer = 0.0
        # Initialize lane change direction to prevent UI alert flicker
        self.lane_change_direction = self.get_lane_change_direction(carstate)

      elif self.lane_change_state == LaneChangeState.preLaneChange:
        # Update lane change direction
        self.lane_change_direction = self.get_lane_change_direction(carstate)

        torque_applied = self.steering_pressed and \
                         ((carstate.steeringTorque > 0 and self.lane_change_direction == LaneChangeDirection.left) or
                          (carstate.steeringTorque < 0 and self.lane_change_direction == LaneChangeDirection.right))

        blindspot_detected = ((carstate.leftBlindspot and self.lane_change_direction == LaneChangeDirection.left) or
                              (carstate.rightBlindspot and self.lane_change_direction == LaneChangeDirection.right))

        # Like a blind spot, a road edge blocks the nudge. sunnypilot lets a nudge through, but here every lane change is a nudge.
        road_edge = road_edges[0 if self.lane_change_direction == LaneChangeDirection.left else 1]

        if not one_blinker or below_lane_change_speed:
          self.lane_change_state = LaneChangeState.off
          self.lane_change_direction = LaneChangeDirection.none
          self.lane_change_timer = 0.0
        elif road_edge and not blindspot_detected:
          self.road_edge_blocked = True
        elif torque_applied and not blindspot_detected:
          self.lane_change_state = LaneChangeState.laneChangeStarting
          self.lane_change_timer = 0.0
          self.wrx_nudge = wrx_override

      elif self.lane_change_state == LaneChangeState.laneChangeStarting:
        self.lane_change_timer += DT_MDL

        if lane_change_prob < 0.02 and self.lane_change_timer >= LANE_CHANGE_START_TIME:
          self.lane_change_timer = 0.0
          if one_blinker and not self.wrx_nudge:
            self.lane_change_state = LaneChangeState.preLaneChange
            self.lane_change_direction = self.get_lane_change_direction(carstate)
          else:
            self.lane_change_state = LaneChangeState.off
            self.lane_change_direction = LaneChangeDirection.none

    self.prev_one_blinker = one_blinker and lateral_active

    self.desire = log.Desire.none
    if self.lane_change_state == LaneChangeState.laneChangeStarting:
      if self.lane_change_direction == LaneChangeDirection.left:
        self.desire = log.Desire.laneChangeLeft
      elif self.lane_change_direction == LaneChangeDirection.right:
        self.desire = log.Desire.laneChangeRight
