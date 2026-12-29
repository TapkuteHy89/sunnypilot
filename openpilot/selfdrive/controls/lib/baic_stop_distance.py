import math
from collections import deque
from dataclasses import dataclass, field
from statistics import median

from opendbc.car.interfaces import ACCEL_MIN
from openpilot.selfdrive.controls.lib.baic_radar_follow import RADAR_TO_CAMERA_M, lateral_at
from openpilot.selfdrive.controls.lib.e2e_longitudinal import baic_follow_lead_in_path
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import (
  COMFORT_BRAKE, STOP_DISTANCE, get_safe_obstacle_distance,
  get_stopped_equivalence_factor, get_T_FOLLOW,
)


BAIC_STOP_GUARD_MAX_EGO_SPEED = 30.0 / 3.6
BAIC_STOP_GUARD_MAX_CORROBORATED_SPEED = 65.0 / 3.6
BAIC_STOP_GUARD_MAX_LEAD_SPEED = 18.0 / 3.6
BAIC_STOP_GUARD_MIN_MODEL_PROB = 0.9
BAIC_STOP_GUARD_MIN_CLOSING_SPEED = 0.1

VISION_FOLLOW_MAX_EGO_SPEED = 40.0 / 3.6
VISION_FOLLOW_MIN_PROB = 0.85
VISION_FOLLOW_CONFIRM_NS = 100_000_000
VISION_FOLLOW_MAX_GAP_NS = 150_000_000
VISION_FOLLOW_MAX_BRAKE = 1.0


@dataclass
class BaicSecondaryRadarFollow:
  """Qualify the secondary hypothesis across fresh observations of one radar track."""

  track_id: int = -1
  first_ns: int = 0
  last_ns: int = 0
  last_distance: float = 0.0

  def update(self, lead, model_ns: int, *, path_supported: bool = False) -> bool:
    if (lead is None or not lead.radar or lead.radarTrackId < 0 or model_ns <= 0 or
        not all(math.isfinite(value) for value in (lead.dRel, lead.vRel, lead.yRel, lead.modelProb)) or
        lead.dRel <= 0.0 or (not path_supported and (abs(lead.yRel) > 1.0 or lead.modelProb < BAIC_STOP_GUARD_MIN_MODEL_PROB))):
      self.track_id = -1
      self.first_ns = self.last_ns = 0
      return False

    elapsed_ns = model_ns - self.last_ns
    expected_distance = self.last_distance + lead.vRel * elapsed_ns * 1e-9
    if (not self.last_ns or self.track_id != lead.radarTrackId or not 0 <= elapsed_ns <= VISION_FOLLOW_MAX_GAP_NS or
        abs(lead.dRel - expected_distance) > 3.0):
      self.first_ns = model_ns
    self.track_id = lead.radarTrackId
    self.last_ns = model_ns
    self.last_distance = lead.dRel
    return model_ns - self.first_ns >= VISION_FOLLOW_CONFIRM_NS


@dataclass
class BaicVisionFollow:
  """Bound gap correction from consecutive in-path camera lead observations."""
  first_model_ns: int = 0
  last_model_ns: int = 0
  last_distance: float = 0.0

  def update(self, v_ego: float, lead, model_ns: int, personality) -> float | None:
    if (lead is None or lead.radar or model_ns <= 0 or
        not 0.3 < v_ego <= VISION_FOLLOW_MAX_EGO_SPEED or
        not all(math.isfinite(value) for value in (lead.dRel, lead.vRel, lead.yRel, lead.modelProb)) or
        lead.dRel <= 0.0 or lead.vRel >= -0.5 or abs(lead.yRel) > 1.0 or lead.modelProb < VISION_FOLLOW_MIN_PROB):
      self.first_model_ns = self.last_model_ns = 0
      return None

    elapsed_ns = model_ns - self.last_model_ns
    if elapsed_ns:
      # Do not join measurements across a lead change or a lost frame sequence.
      predicted_distance = self.last_distance + lead.vRel * elapsed_ns * 1e-9
      if (not self.last_model_ns or not 0 < elapsed_ns <= VISION_FOLLOW_MAX_GAP_NS or
          abs(lead.dRel - predicted_distance) > 3.0):
        self.first_model_ns = model_ns
      self.last_model_ns = model_ns
      self.last_distance = lead.dRel
    if model_ns - self.first_model_ns < VISION_FOLLOW_CONFIRM_NS:
      return None

    t_follow = get_T_FOLLOW(personality, baic=True)
    v_lead = max(0.0, v_ego + lead.vRel)
    desired_gap = get_safe_obstacle_distance(v_ego, t_follow) - get_stopped_equivalence_factor(v_lead)
    if lead.dRel >= desired_gap:
      return None

    # Close the deficit progressively through the MPC's normal following gap.
    # The MPC still owns larger deceleration and stop decisions.
    gap_brake = COMFORT_BRAKE * (desired_gap - lead.dRel) / desired_gap
    return -min(gap_brake, -lead.vRel / t_follow, VISION_FOLLOW_MAX_BRAKE)


VISION_APPROACH_MAX_SPEED = 80.0 / 3.6
VISION_APPROACH_MAX_BRAKE = 1.5
VISION_APPROACH_RELEASE_NS = 250_000_000
VISION_APPROACH_RELEASE_RATE = 2.0  # m/s³ while the same closing target remains in lane


@dataclass(frozen=True)
class VisionApproachObservation:
  distance: float
  lead_speed: float
  lateral: float
  range_std: float
  confident: bool


def vision_approach_observation(model, v_ego, *, early=False):
  min_lane_probability = 0.6 if early else 0.75
  min_lead_probability = 0.9 if early else 0.65
  if (model is None or str(model.meta.laneChangeState) != "off" or
      (not early and not model.action.desiredAcceleration <= -0.15) or len(model.leadsV3) < 2 or
      len(model.laneLines) != 4 or len(model.laneLineProbs) != 4 or not len(model.velocity.x) or
      not all(model.laneLineProbs[i] >= min_lane_probability for i in (1, 2))):
    return None

  measurements = []
  confident = True
  for lead in (model.leadsV3[0], model.leadsV3[1]):
    values = (lead.x, lead.y, lead.v, lead.xStd, lead.yStd, lead.vStd)
    if not lead.prob >= min_lead_probability or not all(len(field) and math.isfinite(field[0]) for field in values):
      return None
    x, y, speed, x_std, y_std, v_std = (field[0] for field in values)
    if not (10.0 <= x <= 75.0 and 0.0 < x_std <= 14.0 and 0.0 < y_std <= 1.8 and 0.0 < v_std <= 3.5):
      return None
    confident &= lead.prob >= VISION_FOLLOW_MIN_PROB and x_std <= 10.0 and y_std <= 1.5 and v_std <= 3.3
    measurements.append((x, y, speed, x_std))

  x, y, speed, x_std = measurements[0]
  x2, y2, speed2, _ = measurements[1]
  lead_speed = v_ego + speed - model.velocity.x[0]
  maximum_lead_speed = v_ego + 2.0 if early else v_ego - 1.5
  if not (abs(x - x2) <= 3.0 and abs(y - y2) <= 0.6 and abs(speed - speed2) <= 2.0 and
          2.0 <= lead_speed <= maximum_lead_speed) or (early and not confident):
    return None

  path_y = lateral_at(model.position, x)
  left, right = (lateral_at(model.laneLines[i], x) for i in (1, 2))
  if not (2.6 <= right - left <= 4.4 and left <= path_y <= right and
          left + 0.25 <= y <= right - 0.25 and abs(y - path_y) <= 1.3):
    return None

  confident &= lead_speed <= v_ego - 2.5
  return VisionApproachObservation(x - RADAR_TO_CAMERA_M, lead_speed, y - path_y, x_std, confident)


@dataclass
class BaicVisionApproach:
  """Add bounded braking for a sustained moving camera lead along the curved lane."""
  first_ns: int = 0
  last_ns: int = 0
  last: VisionApproachObservation | None = None
  last_confident_ns: int = 0
  last_brake: float = 0.0

  def update(self, v_ego, model, model_ns, personality, actuator_delay):
    observation = None
    if VISION_FOLLOW_MAX_EGO_SPEED < v_ego <= VISION_APPROACH_MAX_SPEED and model_ns > 0:
      observation = vision_approach_observation(model, v_ego)
    if observation is None:
      self.first_ns = self.last_ns = self.last_confident_ns = 0
      self.last = None
      self.last_brake = 0.0
      return None

    closing = v_ego - observation.lead_speed
    elapsed_ns = model_ns - self.last_ns
    if self.last is not None and elapsed_ns == 0:
      return None
    # Treat compatible range estimates as continuous when the lateral path
    # remains stable. The hard bound rejects jumps even at high uncertainty.
    continuous = (self.last is not None and 0 < elapsed_ns <= VISION_FOLLOW_MAX_GAP_NS and
                  abs(observation.lateral - self.last.lateral) <= 0.65 and
                  abs(observation.distance - self.last.distance + closing * elapsed_ns * 1e-9) <=
                  min(12.0, 2.0 * math.hypot(observation.range_std, self.last.range_std)))
    self.last_ns = model_ns
    self.last = observation
    if not continuous:
      self.first_ns = self.last_confident_ns = 0
      self.last_brake = 0.0

    if not observation.confident:
      self.first_ns = 0
      # Weak samples cannot start or strengthen braking. A coherent in-lane
      # sample can release an established request gradually for a bounded time.
      if model_ns - self.last_confident_ns <= VISION_APPROACH_RELEASE_NS and self.last_brake < 0.0:
        self.last_brake = min(0.0, self.last_brake + VISION_APPROACH_RELEASE_RATE * elapsed_ns * 1e-9)
        return self.last_brake
      self.last_brake = 0.0
      return None

    self.last_confident_ns = model_ns
    if self.first_ns == 0:
      self.first_ns = model_ns
    if self.last_brake == 0.0 and model_ns - self.first_ns < VISION_FOLLOW_CONFIRM_NS:
      return None

    t_follow = get_T_FOLLOW(personality, baic=True)
    gap = get_safe_obstacle_distance(v_ego, t_follow) - get_stopped_equivalence_factor(observation.lead_speed)
    available_distance = observation.distance - closing * max(actuator_delay, 0.0)
    margin = gap - available_distance
    gap_brake = COMFORT_BRAKE * max(margin, 0.0) / (STOP_DISTANCE + v_ego * t_follow)
    request = -min(gap_brake, closing / t_follow, VISION_APPROACH_MAX_BRAKE)
    release = self.last_brake + VISION_APPROACH_RELEASE_RATE * elapsed_ns * 1e-9
    self.last_brake = min(request, release)
    return self.last_brake if self.last_brake < 0.0 else None


HIGH_SPEED_APPROACH_MAX_SPEED = 100.0 / 3.6
HIGH_SPEED_APPROACH_WINDOW_NS = 750_000_000
HIGH_SPEED_APPROACH_CONFIRM_NS = 400_000_000
HIGH_SPEED_APPROACH_PREVIEW_S = 2.5
HIGH_SPEED_APPROACH_MAX_BRAKE = 0.35
HIGH_SPEED_APPROACH_JERK = 1.2  # m/s³


@dataclass(frozen=True)
class ApproachSample:
  time_ns: int
  distance: float
  closing: float
  lateral: float


def corroborated_high_speed_lead(lead, secondary, model):
  if (secondary is None or not secondary.radar or lead.radarTrackId != secondary.radarTrackId or
      not min(lead.modelProb, secondary.modelProb) >= 0.7 or not abs(lead.yRel - secondary.yRel) <= 0.35 or
      len(model.laneLines) != 4 or len(model.laneLineProbs) != 4 or
      not max(model.laneLineProbs[1], model.laneLineProbs[2]) >= 0.85):
    return False

  # Both hypotheses supply camera-derived lateral positions. Check them at
  # the fused range, including on bends with only one strongly marked edge.
  x = lead.dRel + RADAR_TO_CAMERA_M
  path = lateral_at(model.position, x)
  left, right = (lateral_at(model.laneLines[i], x) for i in (1, 2))
  return (2.4 <= right - left <= 4.5 and left <= path <= right and
          all(left + 0.25 <= y <= right - 0.25 and abs(y - path) <= 0.85 for y in (-lead.yRel, -secondary.yRel)))


@dataclass
class BaicHighSpeedApproach:
  """Preview the following gap using sustained in-lane range and relative speed."""
  samples: deque[ApproachSample] = field(default_factory=deque)
  track_id: int = -1
  brake: float = 0.0

  def reset(self):
    self.samples.clear()
    self.track_id = -1
    self.brake = 0.0

  def update(self, v_ego, lead, model, model_ns, radar_ns, personality, actuator_delay, *, secondary=None):
    if (lead is None or model is None or not VISION_APPROACH_MAX_SPEED < v_ego <= HIGH_SPEED_APPROACH_MAX_SPEED or
        model.meta.hardBrakePredicted):
      self.reset()
      return None

    lane_change = str(model.meta.laneChangeState)
    preparing_lane_change = lead.radar and lane_change == "preLaneChange"
    if lane_change != "off" and not preparing_lane_change:
      self.reset()
      return None

    t_follow = get_T_FOLLOW(personality, baic=True)
    preview = HIGH_SPEED_APPROACH_PREVIEW_S + actuator_delay
    v_ego_stop_distance = get_safe_obstacle_distance(v_ego, t_follow)
    coast = None
    if lead.radar:
      # Use the matched target only. BAIC's raw radar points have no measured yRel.
      corroborated = corroborated_high_speed_lead(lead, secondary, model)
      if (lead.radarTrackId < 0 or not 15.0 <= lead.dRel <= 120.0 or not math.isfinite(lead.vRel) or
          not (corroborated or (lead.modelProb >= 0.85 and baic_follow_lead_in_path(lead, model)))):
        self.reset()
        return None
      track_id = lead.radarTrackId
      sample = ApproachSample(radar_ns, lead.dRel, -lead.vRel, lead.yRel)
      max_range_jump = 2.0
      if corroborated and min(lead.modelProb, secondary.modelProb) >= 0.9 and 4.0 <= sample.closing < v_ego:
        desired_gap = v_ego_stop_distance - get_stopped_equivalence_factor(v_ego - sample.closing)
        if sample.distance - sample.closing * preview < desired_gap:
          coast = 0.0
      if preparing_lane_change:
        # While waiting for driver steering input, allow only throttle release
        # from the agreed radar target. Existing braking logic still runs.
        self.reset()
        return coast
    else:
      observation = vision_approach_observation(model, v_ego, early=True)
      if observation is None:
        self.reset()
        return None
      track_id = -1
      sample = ApproachSample(model_ns, observation.distance, v_ego - observation.lead_speed, observation.lateral)
      max_range_jump = 7.0

    if sample.time_ns <= 0:
      self.reset()
      return None
    previous = self.samples[-1] if self.samples else None
    elapsed_ns = sample.time_ns - previous.time_ns if previous is not None else 0
    dt = elapsed_ns * 1e-9
    if (previous is None or track_id != self.track_id or not 0 <= elapsed_ns <= VISION_FOLLOW_MAX_GAP_NS or
        abs(sample.distance - previous.distance + sample.closing * dt) > max_range_jump or
        abs(sample.lateral - previous.lateral) > 0.65):
      self.reset()
      self.track_id = track_id
      self.samples.append(sample)
      return coast
    if not elapsed_ns:
      return self.brake if self.brake < 0.0 else coast

    self.samples.append(sample)
    while sample.time_ns - self.samples[0].time_ns > HIGH_SPEED_APPROACH_WINDOW_NS:
      self.samples.popleft()
    if sample.time_ns - self.samples[0].time_ns < HIGH_SPEED_APPROACH_CONFIRM_NS or len(self.samples) < 6:
      return coast

    # Compare the oldest and newest groups, so a single range estimate cannot
    # start braking. Reported relative speed must support the closing trend.
    samples = list(self.samples)
    group_size = len(samples) // 3
    older, recent = samples[:group_size], samples[-group_size:]
    range_change = median(s.distance for s in older) - median(s.distance for s in recent)
    range_dt = (median(s.time_ns for s in recent) - median(s.time_ns for s in older)) * 1e-9
    closing = max(0.0, min(range_change / range_dt, median(s.closing for s in samples), v_ego))
    base_gap = STOP_DISTANCE + v_ego * t_follow
    desired_gap = v_ego_stop_distance - get_stopped_equivalence_factor(v_ego - closing)
    projected_range = median(s.distance for s in recent) - closing * preview
    gap_deficit = max(0.0, desired_gap - projected_range)
    target = -min(HIGH_SPEED_APPROACH_MAX_BRAKE, COMFORT_BRAKE * gap_deficit / base_gap) if closing >= 1.0 else 0.0
    step = HIGH_SPEED_APPROACH_JERK * dt
    self.brake = min(self.brake + step, max(self.brake - step, target))
    return self.brake if self.brake < 0.0 else coast


def slow_radar_lead_in_path(v_ego, lead, model):
  """Confirm a slow fused target against the lane at its radar distance."""
  if (not VISION_FOLLOW_MAX_EGO_SPEED < v_ego <= BAIC_STOP_GUARD_MAX_CORROBORATED_SPEED or
      not lead.radar or lead.radarTrackId < 0 or not 0.5 <= lead.modelProb <= 1.0 or
      not 8.0 <= lead.dRel <= 60.0 or not math.isfinite(lead.yRel) or
      not -0.5 <= lead.vLeadK <= BAIC_STOP_GUARD_MAX_LEAD_SPEED or not -0.75 <= lead.vLead <= 6.0 or
      not math.isfinite(lead.vRel) or lead.vRel > -4.0 or
      str(model.meta.laneChangeState) != "off" or not model.action.desiredAcceleration <= -0.25 or
      len(model.laneLines) != 4 or len(model.laneLineProbs) != 4):
    return False

  left_prob, right_prob = (model.laneLineProbs[i] for i in (1, 2))
  if not (left_prob >= 0.55 and right_prob >= 0.55 and max(left_prob, right_prob) >= 0.85):
    return False

  x = lead.dRel + RADAR_TO_CAMERA_M
  left, right = (lateral_at(model.laneLines[i], x) for i in (1, 2))
  path_y = lateral_at(model.position, x)
  y = -lead.yRel
  return (2.6 <= right - left <= 4.4 and left <= path_y <= right and
          left + 0.25 <= y <= right - 0.25 and abs(y - path_y) <= 1.25)


def get_baic_stop_distance_accel(v_ego: float, v_lead: float, d_rel: float, personality,
                                 actuator_delay: float, confirmed_lead: bool, *, corroborated_approach=False) -> float | None:
  """Return a braking-only correction for a confirmed low-speed stopping lead.

  This uses the same comfort brake, time-gap and six-metre stop distance as the
  upstream longitudinal MPC. It never requests acceleration and is deliberately
  limited to low-speed BAIC stop approaches where both radar and vision agree.
  """
  values = (v_ego, v_lead, d_rel, actuator_delay)
  if not confirmed_lead or not all(math.isfinite(value) for value in values):
    return None

  v_ego = max(v_ego, 0.0)
  v_lead = max(v_lead, 0.0)
  # Extend early comfort braking when both hypotheses match one sustained
  # in-path radar track. The MPC and lower-speed guard retain full deceleration.
  max_ego = BAIC_STOP_GUARD_MAX_CORROBORATED_SPEED if corroborated_approach else BAIC_STOP_GUARD_MAX_EGO_SPEED
  accel_min = -COMFORT_BRAKE if v_ego > VISION_FOLLOW_MAX_EGO_SPEED else ACCEL_MIN
  if (v_ego <= 0.3 or v_ego > max_ego or
      v_lead > BAIC_STOP_GUARD_MAX_LEAD_SPEED or
      v_ego - v_lead < BAIC_STOP_GUARD_MIN_CLOSING_SPEED or d_rel <= 0.0):
    return None

  t_follow = get_T_FOLLOW(personality, baic=True)
  desired_distance = (get_safe_obstacle_distance(v_ego, t_follow) -
                      get_stopped_equivalence_factor(v_lead))
  if d_rel >= desired_distance:
    return None

  # Reserve the upstream stop distance and the distance travelled through the
  # measured BAIC actuator delay, then solve v^2 = u^2 + 2*a*s.
  available_distance = d_rel - STOP_DISTANCE - max(actuator_delay, 0.0) * v_ego
  if available_distance <= 0.0:
    return float(accel_min)

  relative_stopping_energy = max(v_ego ** 2 - v_lead ** 2, 0.0)
  required_accel = -relative_stopping_energy / (2.0 * available_distance)
  return float(max(accel_min, min(required_accel, 0.0)))
