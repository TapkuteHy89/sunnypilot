from openpilot.cereal import log, custom
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AutoLaneChangeController, AutoLaneChangeMode
from openpilot.sunnypilot.selfdrive.controls.lib.lane_turn_desire import LaneTurnController

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection
TurnDirection = custom.ModelDataV2SP.TurnDirection

LANE_CHANGE_SPEED_MIN = 20 * CV.MPH_TO_MS
LANE_CHANGE_TIME_MAX = 10.
LANE_CHANGE_START_TIME = 0.5

TURN_DESIRES = {
  TurnDirection.none: log.Desire.none,
  TurnDirection.turnLeft: log.Desire.turnLeft,
  TurnDirection.turnRight: log.Desire.turnRight,
}

NAV_TURN_TYPES = {
  "turn left": (TurnDirection.turnLeft, 1),
  "turn right": (TurnDirection.turnRight, 2),
}
NAV_TURN_CONFIRM_FRAMES = 3
NAV_TURN_MAX_DISTANCE = 100

class DesireHelper:
  def __init__(self, *, require_fresh_nudge=False):
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.lane_change_timer = 0.0
    self.prev_one_blinker = False
    self.require_fresh_nudge = require_fresh_nudge
    self.wait_for_nudge_release = False
    self.prev_steering_pressed = False
    self.steering_pressed = False
    self.desire = log.Desire.none
    self.alc = AutoLaneChangeController(self, nudge_only=require_fresh_nudge)
    self.lane_turn_controller = LaneTurnController(self)
    self.lane_turn_direction = TurnDirection.none
    self.nav_turn_candidate = TurnDirection.none
    self.nav_turn_candidate_frames = 0
    self.turn_frames = 0
    self.turn_repulse = 98

  def _get_navigation_turn_direction(self, carrot_man, carstate, lateral_active):
    """Convert a confirmed low-speed OSM turn into a model turn desire."""
    turn = NAV_TURN_TYPES.get(str(carrot_man.atcType)) if carrot_man is not None else None
    if turn is None:
      requested = TurnDirection.none
    else:
      requested, expected_turn_info = turn
    distance = int(carrot_man.xDistToTurn) if carrot_man is not None else 0
    route_valid = (carrot_man is not None and bool(carrot_man.navigationActive) and
                   distance > 0 and distance <= NAV_TURN_MAX_DISTANCE and
                   int(carrot_man.xTurnInfo) == expected_turn_info) if turn is not None else False
    if (not lateral_active or not route_valid or carstate.brakePressed or
        carstate.vEgo >= LANE_CHANGE_SPEED_MIN):
      self.nav_turn_candidate = TurnDirection.none
      self.nav_turn_candidate_frames = 0
      return TurnDirection.none

    physical_left = bool(carstate.leftBlinker)
    physical_right = bool(carstate.rightBlinker)
    if (physical_left and physical_right) or (requested == TurnDirection.turnLeft and physical_right) or \
       (requested == TurnDirection.turnRight and physical_left):
      self.nav_turn_candidate = TurnDirection.none
      self.nav_turn_candidate_frames = 0
      return TurnDirection.none

    if (requested == TurnDirection.turnLeft and (carstate.leftBlindspot or
                                                  (carstate.steeringPressed and carstate.steeringTorque < 0))) or \
       (requested == TurnDirection.turnRight and (carstate.rightBlindspot or
                                                   (carstate.steeringPressed and carstate.steeringTorque > 0))):
      self.nav_turn_candidate = TurnDirection.none
      self.nav_turn_candidate_frames = 0
      return TurnDirection.none

    if requested != self.nav_turn_candidate:
      self.nav_turn_candidate = requested
      self.nav_turn_candidate_frames = 1
    else:
      self.nav_turn_candidate_frames += 1
    return requested if self.nav_turn_candidate_frames >= NAV_TURN_CONFIRM_FRAMES else TurnDirection.none

  @staticmethod
  def get_lane_change_direction(left_blinker):
    return LaneChangeDirection.left if left_blinker else LaneChangeDirection.right

  def update(self, carstate, lateral_active, lane_change_prob, left_edge_detected=False, right_edge_detected=False,
             external_blinker=0, carrot_man=None):
    self.alc.update_params()
    self.lane_turn_controller.update_params()
    v_ego = carstate.vEgo
    # BAIC arms Nudge only from the vehicle's turn signals.
    if self.require_fresh_nudge:
      external_blinker = 0
    has_stock_blinker = carstate.leftBlinker or carstate.rightBlinker
    left_blinker = carstate.leftBlinker if has_stock_blinker else external_blinker == 1
    right_blinker = carstate.rightBlinker if has_stock_blinker else external_blinker == 2
    one_blinker = left_blinker != right_blinker
    below_lane_change_speed = v_ego < LANE_CHANGE_SPEED_MIN

    # only count steering presses that start after engaging
    self.steering_pressed = lateral_active and carstate.steeringPressed and (self.steering_pressed or not self.prev_steering_pressed)
    self.prev_steering_pressed = carstate.steeringPressed

    # Lane turn controller update
    self.lane_turn_controller.update_lane_turn(blindspot_left=carstate.leftBlindspot, blindspot_right=carstate.rightBlindspot,
                                               left_blinker=carstate.leftBlinker, right_blinker=carstate.rightBlinker, v_ego=v_ego)
    self.lane_turn_direction = self.lane_turn_controller.get_turn_direction()
    if not self.require_fresh_nudge:
      nav_turn_direction = self._get_navigation_turn_direction(carrot_man, carstate, lateral_active)
      if nav_turn_direction != TurnDirection.none:
        self.lane_turn_direction = nav_turn_direction

    if not lateral_active or self.lane_change_timer > LANE_CHANGE_TIME_MAX or self.alc.lane_change_set_timer == AutoLaneChangeMode.OFF:
      self.lane_change_state = LaneChangeState.off
      self.lane_change_direction = LaneChangeDirection.none
      self.lane_change_timer = 0.0
    else:
      if self.lane_change_state == LaneChangeState.off and one_blinker and not self.prev_one_blinker and not below_lane_change_speed:
        self.lane_change_state = LaneChangeState.preLaneChange
        self.lane_change_timer = 0.0
        # Initialize lane change direction to prevent UI alert flicker
        self.lane_change_direction = self.get_lane_change_direction(left_blinker)
        self.wait_for_nudge_release = self.require_fresh_nudge and carstate.steeringPressed

      elif self.lane_change_state == LaneChangeState.preLaneChange:
        # Update lane change direction
        direction = self.get_lane_change_direction(left_blinker)
        if direction != self.lane_change_direction:
          self.wait_for_nudge_release = self.require_fresh_nudge and carstate.steeringPressed
        self.lane_change_direction = direction

        # BAIC route 1ce: load present before the blinker was enough to start
        # a nudge lane change. Wait for an observed release before rearming.
        if not carstate.steeringPressed:
          self.wait_for_nudge_release = False
        torque_applied = not self.wait_for_nudge_release and self.steering_pressed and \
                         ((carstate.steeringTorque > 0 and self.lane_change_direction == LaneChangeDirection.left) or
                          (carstate.steeringTorque < 0 and self.lane_change_direction == LaneChangeDirection.right))

        blindspot_detected = ((carstate.leftBlindspot and self.lane_change_direction == LaneChangeDirection.left) or
                              (carstate.rightBlindspot and self.lane_change_direction == LaneChangeDirection.right))

        edge_detected = ((left_edge_detected and self.lane_change_direction == LaneChangeDirection.left) or
                         (right_edge_detected and self.lane_change_direction == LaneChangeDirection.right))

        self.alc.update_lane_change(blindspot_detected, edge_detected, carstate.brakePressed, torque_applied)

        if not one_blinker or below_lane_change_speed:
          self.lane_change_state = LaneChangeState.off
          self.lane_change_direction = LaneChangeDirection.none
          self.lane_change_timer = 0.0
        elif (torque_applied or self.alc.auto_lane_change_allowed) and not self.alc.lane_change_blocked:
          self.lane_change_state = LaneChangeState.laneChangeStarting
          self.lane_change_timer = 0.0

      elif self.lane_change_state == LaneChangeState.laneChangeStarting:
        self.lane_change_timer += DT_MDL

        if lane_change_prob < 0.02 and self.lane_change_timer >= LANE_CHANGE_START_TIME:
          self.lane_change_timer = 0.0
          if one_blinker:
            self.lane_change_state = LaneChangeState.preLaneChange
            self.lane_change_direction = self.get_lane_change_direction(left_blinker)
            self.wait_for_nudge_release = self.require_fresh_nudge and carstate.steeringPressed
          else:
            self.lane_change_state = LaneChangeState.off
            self.lane_change_direction = LaneChangeDirection.none

    self.prev_one_blinker = one_blinker and lateral_active

    if self.lane_turn_direction != TurnDirection.none:
      self.turn_frames += 1
      self.desire = TURN_DESIRES[self.lane_turn_direction] if self.turn_frames % self.turn_repulse else log.Desire.none
    else:
      self.turn_frames = 0
      self.desire = log.Desire.none
      if self.lane_change_state == LaneChangeState.laneChangeStarting:
        if self.lane_change_direction == LaneChangeDirection.left:
          self.desire = log.Desire.laneChangeLeft
        elif self.lane_change_direction == LaneChangeDirection.right:
          self.desire = log.Desire.laneChangeRight

    self.alc.update_state()
