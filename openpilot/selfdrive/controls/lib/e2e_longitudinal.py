from math import isfinite

from openpilot.selfdrive.controls.lib.baic_radar_follow import RADAR_TO_CAMERA_M, lateral_at


def e2e_authority_enabled(direct_longitudinal: bool, model_valid: bool) -> bool:
  return direct_longitudinal and model_valid


def select_e2e_longitudinal_candidate(mpc_accel: float, mpc_source: str, mpc_should_stop: bool,
                                      e2e_accel: float, e2e_should_stop: bool, use_e2e: bool,
                                      e2e_source='e2e'):
  candidates = [(mpc_accel, mpc_source, mpc_should_stop)]
  if use_e2e:
    candidates.append((e2e_accel, e2e_source, e2e_should_stop))

  output_accel, output_source, _ = min(candidates, key=lambda candidate: candidate[0])
  output_should_stop = any(should_stop for _, _, should_stop in candidates)
  return output_accel, output_source, output_should_stop


# Bounded assistance for BAIC speed tracking on a confirmed clear path.
BAIC_CRUISE_RECOVERY_MAX_ACCEL = 0.75
BAIC_CRUISE_RECOVERY_JERK = 0.8
BAIC_CRUISE_RECOVERY_CONFIRM_S = 1.0
BAIC_CRUISE_CLEAR_COAST_CONFIRM_S = 0.4
BAIC_CRUISE_CLEAR_ACCEL_CONFIRM_S = 0.25
BAIC_LIMITED_RECOVERY_MIN_MODEL_ACCEL = 0.04
BAIC_CRUISE_RECOVERY_COAST_TOLERANCE = 0.10  # m/sÃƒâ€šÃ‚Â², for confirmation only.
BAIC_SHALLOW_COAST_MIN_ACCEL = -0.14
BAIC_SHALLOW_COAST_MAX_MODEL_ACCEL = 0.03
BAIC_SHALLOW_COAST_MAX_RECOVERY = 0.25
BAIC_SHALLOW_COAST_FADE_START = -0.08
BAIC_SHALLOW_COAST_MAX_PAUSE_S = 0.2
BAIC_CRUISE_NEUTRAL_COAST = -0.02
BAIC_ESTABLISHED_COAST_BLEND_START = BAIC_CRUISE_NEUTRAL_COAST
BAIC_ESTABLISHED_COAST_BLEND_END = -0.08
BAIC_CRUISE_RECOVERY_SPEED_GAIN = 1.0  # Match the ramped cruise candidate's speed-error gain.
BAIC_CRUISE_RECOVERY_MODEL_SAMPLES = 21  # First 3.9 seconds on the model time grid.
BAIC_CRUISE_RECOVERY_NEAR_SAMPLES = 13  # First 1.4 seconds.
BAIC_CRUISE_RECOVERY_NEAR_DROP = 0.3
BAIC_CRUISE_RECOVERY_FAR_DROP = 0.65
BAIC_CRUISE_RECOVERY_FAR_DROP_ACTIVE = 0.9
BAIC_COAST_PAUSE_NEAR_DROP = 0.35
BAIC_COAST_PAUSE_FAR_DROP = 1.2


def baic_cruise_path_supports_acceleration(model, *, recovering=False, pause=False, transient_curve=False):
  throttle = model.meta.disengagePredictions.gasPressProbs
  # preLaneChange is the blinker-only waiting state; an active lane change still blocks recovery.
  if (model.meta.hardBrakePredicted or str(model.meta.laneChangeState) not in ("off", "preLaneChange") or
      len(throttle) < 2 or not throttle[1] > 0.4 or any(not lead.prob < 0.35 for lead in model.leadsV3)):
    return False

  count = BAIC_CRUISE_RECOVERY_MODEL_SAMPLES
  speeds = list(model.velocity.x)[:count]
  yaw_rates = list(model.orientationRate.z)[:count]
  if len(speeds) != count or len(yaw_rates) != count or not all(map(isfinite, speeds + yaw_rates)):
    return False

  # Use a separate limit for distant speed fluctuations so that they do not
  # repeatedly discard clear-path confirmation while the near forecast is steady.
  near_min = min(speeds[:BAIC_CRUISE_RECOVERY_NEAR_SAMPLES])
  far_min = min(speeds)
  # A small distant speed dip may be forecast noise once the near path has
  # remained clear. Keep the stricter requirement when acquiring recovery.
  near_drop = BAIC_COAST_PAUSE_NEAR_DROP if pause else BAIC_CRUISE_RECOVERY_NEAR_DROP
  far_drop = BAIC_COAST_PAUSE_FAR_DROP if pause else (BAIC_CRUISE_RECOVERY_FAR_DROP_ACTIVE if recovering else BAIC_CRUISE_RECOVERY_FAR_DROP)
  lat_accels = [abs(speed * yaw) for speed, yaw in zip(speeds, yaw_rates, strict=True)]
  far_lat_limit = 0.8
  if transient_curve:
    if (max(lat_accels[:BAIC_CRUISE_RECOVERY_NEAR_SAMPLES]) >= 0.5 or
        any(not lead.prob < 0.2 for lead in model.leadsV3)):
      return False
    far_lat_limit = 0.95
  return (far_min > 0 and near_min >= speeds[0] - near_drop and
          far_min >= speeds[0] - far_drop and
          max(lat_accels) < far_lat_limit)


def baic_limited_recovery_path_is_clear(model, car_state, speed_error):
  # The planner already qualified the speed and curvature forecast. Road
  # edges can corroborate the path when painted markings are weak.
  if (not 30.0 / 3.6 <= car_state.vEgo < 70.0 / 3.6 or speed_error < 8.0 / 3.6 or
      car_state.steeringPressed or car_state.leftBlindspot or car_state.rightBlindspot or
      not all(lead.prob < 0.20 for lead in model.leadsV3) or
      len(model.roadEdges) != 2 or len(model.roadEdgeStds) != 2 or
      not all(0.0 < std < 0.9 for std in model.roadEdgeStds)):
    return False

  if len(model.position.x) < 17:
    return False
  for index in (5, 10, 13, 16):
    distance = model.position.x[index]
    left, right = (lateral_at(edge, distance) for edge in model.roadEdges)
    center = lateral_at(model.position, distance)
    if not (2.8 <= right - left <= 12.0 and left + 1.35 < center < right - 1.35):
      return False
  return True


def baic_shallow_coast_is_clear(model, v_ego, speed_error):
  """Qualify small coast predictions on a straight, well-marked road at a speed deficit."""
  if (v_ego < 30.0 / 3.6 or speed_error < 5.0 / 3.6 or
      len(model.laneLineProbs) != 4 or not all(model.laneLineProbs[i] >= 0.65 for i in (1, 2)) or
      not any(model.laneLineProbs[i] >= 0.9 for i in (1, 2)) or
      not all(lead.prob < 0.2 for lead in model.leadsV3)):
    return False
  return baic_near_path_is_straight(model)


def baic_established_cruise_coast_is_clear(model, v_ego, speed_error):
  """Qualify tiny coast signals while already recovering on a straight, clear road."""
  return (30.0 / 3.6 <= v_ego < 70.0 / 3.6 and speed_error >= 5.0 / 3.6 and
          all(lead.prob < 0.2 for lead in model.leadsV3) and baic_near_path_is_straight(model))


def baic_near_path_is_straight(model):
  speeds = list(model.velocity.x)[:BAIC_CRUISE_RECOVERY_NEAR_SAMPLES]
  yaw_rates = list(model.orientationRate.z)[:BAIC_CRUISE_RECOVERY_NEAR_SAMPLES]
  return (len(speeds) == len(yaw_rates) == BAIC_CRUISE_RECOVERY_NEAR_SAMPLES and
          max(abs(speed * yaw) for speed, yaw in zip(speeds, yaw_rates, strict=True)) < 0.25)


class BaicCruiseRecovery:
  def __init__(self):
    self.confirmed_s = 0.0
    self.clear_accel_s = 0.0
    self.floor = 0.0
    self.forecast_pause_s = 0.0

  def update(self, accel, *, model_accel, eligible, speed_error, dt, shallow_coast=False, established_coast=False,
             brief_forecast_dip=False, transient_curve=False, neutral_coast=False, coast_confirmation=False,
             limited_recovery=False, closing_radar=False):
    # Keep assistance modest before a closing echo can trigger a full coast.
    # This limits the recovery floor, leaving other accel and brake demands intact.
    recovery_cap = BAIC_SHALLOW_COAST_MAX_RECOVERY if closing_radar else BAIC_CRUISE_RECOVERY_MAX_ACCEL
    self.floor = min(self.floor, recovery_cap)
    coast = min(accel, model_accel)
    positive_confirmation = coast_confirmation or (limited_recovery and coast >= BAIC_LIMITED_RECOVERY_MIN_MODEL_ACCEL)
    if eligible and positive_confirmation and coast > 0 and speed_error > 0:
      self.clear_accel_s = min(self.clear_accel_s + dt, BAIC_CRUISE_CLEAR_ACCEL_CONFIRM_S)
    else:
      self.clear_accel_s = 0.0
    shallow_recovery = shallow_coast and BAIC_SHALLOW_COAST_MIN_ACCEL < coast <= BAIC_SHALLOW_COAST_MAX_MODEL_ACCEL
    if not eligible and transient_curve and coast >= 0 and speed_error > 0 and self.floor > 0:
      self.forecast_pause_s += dt
      if self.forecast_pause_s <= BAIC_SHALLOW_COAST_MAX_PAUSE_S:
        # A short fluctuation in the distant turn prediction cannot start recovery.
        # Ease off the existing request while the near path remains clear.
        self.floor = min(speed_error, max(0.0, self.floor - BAIC_CRUISE_RECOVERY_JERK * dt))
        return max(accel, self.floor)
    elif not eligible and shallow_recovery and brief_forecast_dip and speed_error > 0:
      self.forecast_pause_s += dt
      if self.forecast_pause_s <= BAIC_SHALLOW_COAST_MAX_PAUSE_S:
        # Keep the confirmation already earned, but let the current request
        # through and restart the acceleration ramp when the forecast clears.
        self.floor = 0.0
        return accel
    else:
      self.forecast_pause_s = 0.0
    if (not eligible or not speed_error > 0 or
        not (model_accel >= -BAIC_CRUISE_RECOVERY_COAST_TOLERANCE or shallow_recovery)):
      self.confirmed_s = 0.0
      self.floor = 0.0
      return accel

    self.confirmed_s = min(self.confirmed_s + dt, BAIC_CRUISE_RECOVERY_CONFIRM_S)
    if self.confirmed_s < BAIC_CRUISE_RECOVERY_CONFIRM_S:
      # Once the camera resumes acceleration on a clear path, ramp from its
      # request rather than spending the first steps catching up from zero.
      if self.clear_accel_s >= BAIC_CRUISE_CLEAR_ACCEL_CONFIRM_S:
        return self.ramp_limited_accel(accel, speed_error, dt)
      if not (coast_confirmation and self.confirmed_s >= BAIC_CRUISE_CLEAR_COAST_CONFIRM_S and
              (shallow_recovery or coast >= 0)):
        self.floor = 0.0
        return accel
      if not shallow_recovery:
        self.floor = min(BAIC_SHALLOW_COAST_MAX_RECOVERY, speed_error, self.floor + BAIC_CRUISE_RECOVERY_JERK * dt)
        return max(accel, self.floor)

    # Preserve negative requests. Decay the recovery ramp through a light
    # coast prediction so the next nonnegative sample can resume tracking.
    if shallow_recovery:
      # Limit assistance while the camera still requests coasting. A stronger
      # deceleration, loss of scene support, or a lead takes effect immediately.
      blend = min(1.0, (coast - BAIC_SHALLOW_COAST_MIN_ACCEL) /
                  (BAIC_SHALLOW_COAST_FADE_START - BAIC_SHALLOW_COAST_MIN_ACCEL))
      target = min(BAIC_SHALLOW_COAST_MAX_RECOVERY * blend, BAIC_CRUISE_RECOVERY_SPEED_GAIN * speed_error)
      self.floor = min(target, max(self.floor, 0.0) + BAIC_CRUISE_RECOVERY_JERK * dt)
      return max(accel, self.floor)
    if model_accel < 0 or not accel >= 0:
      self.floor = max(0.0, self.floor - BAIC_CRUISE_RECOVERY_JERK * dt)
      # A near-zero sign change is not a new braking demand on a clear path.
      if neutral_coast and coast >= BAIC_CRUISE_NEUTRAL_COAST and self.floor > 0:
        return max(accel, self.floor)
      if established_coast and self.floor > 0 and coast > BAIC_ESTABLISHED_COAST_BLEND_END:
        # Coast toward zero over time and taper faster as camera braking grows.
        blend = (coast - BAIC_ESTABLISHED_COAST_BLEND_END) / (
          BAIC_ESTABLISHED_COAST_BLEND_START - BAIC_ESTABLISHED_COAST_BLEND_END)
        self.floor = min(self.floor, max(accel, 0.0) + BAIC_CRUISE_RECOVERY_MAX_ACCEL * blend)
        return max(accel, self.floor)
      return accel

    # Taper to the existing E2E result as the effective cruise target approaches.
    target = min(recovery_cap, BAIC_CRUISE_RECOVERY_SPEED_GAIN * speed_error)
    self.floor = min(target, max(self.floor, accel) + BAIC_CRUISE_RECOVERY_JERK * dt)
    return max(accel, self.floor)

  def ramp_limited_accel(self, accel, speed_error, dt):
    target = min(BAIC_SHALLOW_COAST_MAX_RECOVERY, speed_error)
    self.floor = min(target, max(self.floor, accel) + BAIC_CRUISE_RECOVERY_JERK * dt)
    return max(accel, self.floor)


BAIC_FOLLOW_STRAIGHT_PATH_MAX_OFFSET = 0.5


def baic_follow_lead_in_path(lead, model, *, require_lane=False):
  if model is None:
    return False

  x = lead.dRel + RADAR_TO_CAMERA_M
  path_y = lateral_at(model.position, x)
  lead_y = -lead.yRel
  if not abs(lead_y - path_y) <= 1.0:
    return False

  if len(model.laneLines) == 4 and len(model.laneLineProbs) == 4:
    left_prob, right_prob = (model.laneLineProbs[i] for i in (1, 2))
    if left_prob >= 0.55 and right_prob >= 0.55 and max(left_prob, right_prob) >= 0.65:
      left, right = (lateral_at(model.laneLines[i], x) for i in (1, 2))
      # Check the lane at the target's range even when it is near the car axis.
      return (2.6 <= right - left <= 4.4 and left <= path_y <= right and
              left + 0.25 <= lead_y <= right - 0.25)

  # Keep ordinary gap recovery on a nearly straight predicted path when lane
  # lines are weak. In a bend, positive assistance needs both lane boundaries.
  return not require_lane and abs(path_y) <= BAIC_FOLLOW_STRAIGHT_PATH_MAX_OFFSET


class BaicFollowingRecovery:
  """Shape positive demand using the range trend of a confirmed lead."""

  CONFIRM_NS = 350_000_000
  MAX_PATH_GAP_NS = 250_000_000

  def __init__(self):
    self.reset()

  def reset(self):
    self.track_id = -1
    self.range_rate = 0.0
    self.closing_blend = 0.0
    self.first_ns = self.last_ns = 0
    self.last_in_path_ns = 0
    self.last_distance = 0.0
    self.floor = 0.0

  def update(self, accel, *, lead, radar_ns, following_gap, speed_error, max_age_ns, v_ego, model=None):
    if (lead is None or radar_ns <= 0 or not accel >= 0. or not speed_error > 0. or
        not lead.radar or lead.radarTrackId < 0 or not lead.modelProb >= 0.85 or
        not all(isfinite(v) for v in (lead.dRel, lead.yRel, lead.vRel, lead.aLeadK, following_gap)) or
        not 0. < lead.dRel <= 85.):
      self.reset()
      return accel

    elapsed_ns = radar_ns - self.last_ns
    dt = elapsed_ns * 1e-9
    delta = lead.dRel - self.last_distance
    if (self.track_id != lead.radarTrackId or not 0 <= elapsed_ns <= max_age_ns or
        (self.last_in_path_ns and radar_ns - self.last_in_path_ns > self.MAX_PATH_GAP_NS) or
        abs(delta - lead.vRel * dt) > 1.2):
      self.reset()
      self.track_id = lead.radarTrackId
      self.first_ns = radar_ns
      dt = 0.0
    elif dt > 0.0:
      self.range_rate += (delta - self.range_rate * dt) / (0.30 + dt)
    self.last_ns = radar_ns
    self.last_distance = lead.dRel

    if not baic_follow_lead_in_path(lead, model):
      # Keep only range history across brief losses of lane geometry. The
      # current observation must support the lead before shaping the request.
      if not self.last_in_path_ns:
        self.reset()
      self.floor = self.closing_blend = 0.0
      return accel
    self.last_in_path_ns = radar_ns

    track_age_ns = radar_ns - self.first_ns
    if track_age_ns < self.CONFIRM_NS:
      return accel

    gap_error = lead.dRel - following_gap
    lead_slowdown = min(lead.aLeadK, 0.) * 0.55
    # Require measured range growth as well as positive radar relative speed.
    opening_speed = max(0., min(lead.vRel, self.range_rate) + lead_slowdown - 0.12)
    near_gap_error = gap_error + 1.2 * min(0., lead.vRel + lead_slowdown)
    ceiling = min(0.65, 0.20 * max(0., near_gap_error), speed_error)
    target = min(ceiling, 0.48 * opening_speed)

    # In the OEM mid-speed capture, small positive demand persisted with a
    # steady gap. Apply it only after tracking settles and with spare distance.
    if track_age_ns >= 750_000_000:
      speed_kph = v_ego * 3.6
      speed_weight = max(0., min(1., (speed_kph - 37.) / 13., (79. - speed_kph) / 9.))
      approach = max(0., -min(lead.vRel, self.range_rate) - lead_slowdown)
      steady_weight = max(0., 1. - approach / 0.30)
      steady_demand = min(0.14, 0.055 * max(0., near_gap_error - 0.5))
      target = min(ceiling, max(target, speed_weight * steady_weight * steady_demand))
    # After acquisition, rise toward the lead-based target at a fixed rate.
    # Transient increases in the normal request must not raise the ramp state.
    if track_age_ns - elapsed_ns < self.CONFIRM_NS:
      self.floor = min(accel, target)
    self.floor = min(ceiling, self.floor + 0.60 * dt, max(self.floor - 0.90 * dt, target))
    positive_demand = max(accel, self.floor)

    # Start releasing throttle as a nearly matched lead slows. Use both range
    # and relative speed to avoid reacting to a noisy closing-speed sample.
    closing_speed = 0.
    if lead.vRel < 0.35 and self.range_rate < 0.25:
      closing_speed = max(0., -max(lead.vRel, self.range_rate) - lead_slowdown - 0.12)
    blend_target = min(1., closing_speed / 0.40)
    self.closing_blend = min(self.closing_blend + dt / 0.45, max(self.closing_blend - dt / 0.55, blend_target))
    positive_limit = max(0., min(0.35 - 0.16 * closing_speed, 0.20 * (gap_error - 3.5 * closing_speed)))
    return positive_demand - self.closing_blend * max(0., positive_demand - positive_limit)
