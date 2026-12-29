from collections import deque
from math import copysign, isfinite

import numpy as np
from opendbc.car import DT_CTRL
from opendbc.car.baic.values import CarControllerParams


# The Mi 8 X7 recordings estimate 0.285–0.287 s once delay learning converges.
BAIC_FALLBACK_DELAY = 0.28
BAIC_STRAIGHT_FEEDBACK_SCALE = 0.40
BAIC_LOW_SPEED_FEEDBACK_END = 7.0
BAIC_TORQUE_BUILD_TIME = .06
BAIC_TORQUE_BUILD_MAX_REDUCTION = .10
BAIC_ENGAGEMENT_RAMP_TIME = 1.6
BAIC_ENGAGEMENT_ASSIST_LIMIT = .44
BAIC_ENGAGEMENT_LIMIT_HOLD_TIME = 2.5
BAIC_ENGAGEMENT_LIMIT_END_TIME = 3.8
BAIC_DRIVER_RECOVERY_RAMP_TIME = 1.2
BAIC_DRIVER_REVERSAL_RAMP_TIME = 2.5
BAIC_DRIVER_PATH_BLEND_TIME = .8
BAIC_DRIVER_PATH_BLEND_MAX_ADVANCE = .10  # m/s² of lateral acceleration
BAIC_DRIVER_ASSIST_LIMIT = .28
BAIC_TRANSITION_TORQUE_RATE = .65
BAIC_REVERSAL_TARGET_MIN = .32
BAIC_REVERSAL_MAX_NEUTRAL_TIME = .65
BAIC_CITY_REVERSAL_TARGET_MIN = .21
BAIC_HANDOFF_PATH_SEED_MIN = .18
BAIC_CITY_REVERSAL_MAX_NEUTRAL_TIME = 1.0
BAIC_REVERSAL_LIMIT_TIME = 1.85
BAIC_CITY_REVERSAL_LIMIT_EXTENSION = .5
BAIC_REVERSAL_ASSIST_LIMIT = .56
BAIC_DRIVER_RELEASE_LIMIT_TIME = 3.
BAIC_CITY_RELEASE_LIMIT_EXTENSION = .6
BAIC_MATCHED_CURVE_ASSIST_LIMIT = .70
BAIC_LOW_SPEED_RELEASE_ASSIST_LIMIT = .44
BAIC_LOW_SPEED_RELEASE_LIMIT_TIME = 4.2
BAIC_TRACKED_CITY_ASSIST_LIMIT = .65


def engagement_speed_weight(speed):
  return np.interp(speed * 3.6, [12., 25.], [0., 1.])


class BaicTorqueFeedback:
  """Align steering feedback to an earlier demand while leaving feedforward current."""

  def __init__(self, dt):
    self.dt = dt
    self.targets = deque(maxlen=max(2, round(1. / dt) + 1))
    self.engagement_ramp_frames = max(1, round(BAIC_ENGAGEMENT_RAMP_TIME / dt))
    self.driver_recovery_ramp_frames = max(1, round(BAIC_DRIVER_RECOVERY_RAMP_TIME / dt))
    driver_path_blend_frames = max(1, round(BAIC_DRIVER_PATH_BLEND_TIME / dt))
    self.driver_path_scale = (self.driver_recovery_ramp_frames / driver_path_blend_frames) ** 2
    # The CAN cooperation guard counts fresh 50 Hz camera frames.
    self.driver_quiet_frames_required = max(1, round(CarControllerParams.STEER_COOPERATION_QUIET_FRAMES * 2 * DT_CTRL / dt))
    self.reset()

  def reset(self):
    self.targets.clear()
    self.last_torque = None
    self.engagement_frames = 0
    self.session_age = 0.
    self.engagement_path_weight = None
    self.driver_was_pressed = False
    self.driver_quiet_frames = self.driver_quiet_frames_required
    self.recovering_from_driver = False
    self.transition_limited = False
    self.road_torque_limited = False
    self.low_speed_release_limited = False
    self.tracked_curve_limited = False
    self.driver_release_time = BAIC_LOW_SPEED_RELEASE_LIMIT_TIME
    self.last_path_sign = 0.
    self.path_neutral_time = 0.
    self.path_reversal_time = BAIC_REVERSAL_LIMIT_TIME + BAIC_CITY_REVERSAL_LIMIT_EXTENSION

  def engagement_scale(self, reversal=False):
    """Start each lateral session at zero authority and build up at control rate."""
    ramp_frames = self.engagement_ramp_frames
    if self.recovering_from_driver:
      recovery_time = BAIC_DRIVER_REVERSAL_RAMP_TIME if reversal else BAIC_DRIVER_RECOVERY_RAMP_TIME
      ramp_frames = max(1, round(recovery_time / self.dt))
    progress = min(self.engagement_frames / ramp_frames, 1.)
    self.engagement_frames = min(self.engagement_frames + 1, ramp_frames)
    # Keep the first corrections small while the delayed rack starts responding.
    return progress * progress

  def driver_cooperation(self, steering_pressed, steering_torque, steering_rate):
    """Track driver load using the same allowance and quiet interval as the CAN port."""
    if steering_pressed or abs(steering_torque) > CarControllerParams.STEER_DRIVER_ALLOWANCE:
      self.driver_quiet_frames = 0
    elif self.driver_quiet_frames < self.driver_quiet_frames_required:
      if abs(steering_rate) <= CarControllerParams.STEER_COOPERATION_RATE_DEG_S:
        self.driver_quiet_frames += 1
      else:
        self.driver_quiet_frames = 0
    return self.driver_quiet_frames < self.driver_quiet_frames_required

  def transition_target(self, desired, measured, steering_pressed):
    """Reacquire the path from the measured wheel state after a handoff."""
    if steering_pressed != self.driver_was_pressed:
      self.targets.clear()
    self.driver_was_pressed = steering_pressed
    if steering_pressed:
      self.engagement_frames = 0
      self.recovering_from_driver = True
      return measured, 0.
    reversal = self.recovering_from_driver and desired * measured < 0.
    scale = self.engagement_scale(reversal=reversal)
    path_error = desired - measured
    correction = scale * path_error
    if self.recovering_from_driver:
      # Advance small path corrections while the original authority ramp still
      # governs feedforward and the torque ceiling.
      advance = (min(scale * self.driver_path_scale, 1.) - scale) * path_error
      correction += np.clip(advance, -BAIC_DRIVER_PATH_BLEND_MAX_ADVANCE, BAIC_DRIVER_PATH_BLEND_MAX_ADVANCE)
    return measured + correction, scale

  def driver_assist_scale(self, scale):
    return BAIC_DRIVER_ASSIST_LIMIT + (1. - BAIC_DRIVER_ASSIST_LIMIT) * scale if self.recovering_from_driver else 1.

  def engagement_compensation_scale(self):
    """Blend in roll feedforward during the first lateral handoff."""
    progress = min(self.session_age / BAIC_ENGAGEMENT_LIMIT_HOLD_TIME, 1.)
    return progress * progress * (3. - 2. * progress)

  def engagement_feedforward(self, desired, path_target, measured, compensation, scale, speed, driver_active):
    """Build path feedforward from zero while feedback starts at the measured wheel state."""
    if self.engagement_path_weight is None:
      # A wheel already tracking a bend needs its established feedforward.
      aligned_accel = min(abs(path_target), abs(measured)) if path_target * measured > 0. else 0.
      self.engagement_path_weight = np.interp(aligned_accel, [.25, .50], [1., 0.])
    compensation_scale = self.engagement_compensation_scale()
    if driver_active or self.session_age >= BAIC_ENGAGEMENT_LIMIT_END_TIME:
      return desired, compensation_scale

    path_feedforward = scale * path_target
    blend = np.interp(self.session_age, [BAIC_ENGAGEMENT_LIMIT_HOLD_TIME, BAIC_ENGAGEMENT_LIMIT_END_TIME], [1., 0.])
    blend *= engagement_speed_weight(speed) * self.engagement_path_weight
    # During takeover, roll and learned offset alone can otherwise reverse a
    # small path request. Restore full compensation as the startup limit lifts.
    if abs(compensation) * compensation_scale > abs(path_feedforward):
      bounded = abs(path_feedforward) / abs(compensation)
      compensation_scale += blend * (bounded - compensation_scale)
    return desired + blend * (path_feedforward - desired), compensation_scale

  def limit_transition_torque(self, torque, scale):
    """Give back authority gradually without holding a released command."""
    ceiling = self.driver_assist_scale(scale) if self.recovering_from_driver else scale
    request = min(abs(torque), ceiling)
    sign = copysign(1., torque)
    prior_in_direction = max(0., sign * (self.last_torque or 0.))
    request = min(request, prior_in_direction + BAIC_TRANSITION_TORQUE_RATE * self.dt)
    self.transition_limited = request < abs(torque)
    if self.recovering_from_driver and scale == 1. and not self.transition_limited:
      self.recovering_from_driver = False
      self.engagement_frames = self.engagement_ramp_frames
    return copysign(request, torque)

  def limit_road_torque(self, torque, path_target, measured, speed, steering_pressed, *, acquiring_path=False):
    """Bound buildup after a path reversal or a handoff onto a tracked curve."""
    if steering_pressed:
      self.driver_release_time = 0.
      self.last_path_sign = 0.
      self.path_reversal_time = BAIC_REVERSAL_LIMIT_TIME + BAIC_CITY_REVERSAL_LIMIT_EXTENSION
      self.road_torque_limited = False
      self.low_speed_release_limited = False
      return torque

    self.driver_release_time = min(self.driver_release_time + self.dt, BAIC_LOW_SPEED_RELEASE_LIMIT_TIME)
    self.path_reversal_time = min(self.path_reversal_time + self.dt, BAIC_REVERSAL_LIMIT_TIME + BAIC_CITY_REVERSAL_LIMIT_EXTENSION)
    speed_kph = speed * 3.6
    city_weight = np.interp(speed_kph, [22., 29., 38., 46.], [0., 1., 1., 0.])
    target_threshold = BAIC_REVERSAL_TARGET_MIN + city_weight * (BAIC_CITY_REVERSAL_TARGET_MIN - BAIC_REVERSAL_TARGET_MIN)
    if acquiring_path and path_target * self.last_path_sign >= 0.:
      # Remember the initial direction at handoff. It can already turn the
      # wheel before the target reaches the ordinary reversal threshold.
      target_threshold = BAIC_HANDOFF_PATH_SEED_MIN
    neutral_limit = BAIC_REVERSAL_MAX_NEUTRAL_TIME + city_weight * (BAIC_CITY_REVERSAL_MAX_NEUTRAL_TIME - BAIC_REVERSAL_MAX_NEUTRAL_TIME)
    if abs(path_target) >= target_threshold:
      sign = copysign(1., path_target)
      # At handoff, the rack can still be following the old path after the
      # command has spent longer than the ordinary interval near zero.
      wheel_on_old_path = acquiring_path and self.last_path_sign * measured >= BAIC_HANDOFF_PATH_SEED_MIN
      if self.last_path_sign * sign < 0. and (self.path_neutral_time <= neutral_limit or wheel_on_old_path):
        self.path_reversal_time = 0.
      self.last_path_sign = sign
      self.path_neutral_time = 0.
    else:
      self.path_neutral_time = min(self.path_neutral_time + self.dt, BAIC_CITY_REVERSAL_MAX_NEUTRAL_TIME + self.dt)

    # A valid correction can point either way after the driver lets go.
    # Limit its growth during the low-speed handoff, including as it crosses
    # zero, before the path-specific limits select a direction.
    ceiling = 1.
    release_ceiling = 1.
    if self.driver_release_time < BAIC_LOW_SPEED_RELEASE_LIMIT_TIME:
      release_speed_weight = np.interp(speed_kph, [5., 12., 30., 38.], [0., 1., 1., 0.])
      low_speed_ceiling = np.interp(self.driver_release_time, [0., 1., 2.2, BAIC_LOW_SPEED_RELEASE_LIMIT_TIME],
                                    [BAIC_DRIVER_ASSIST_LIMIT, BAIC_LOW_SPEED_RELEASE_ASSIST_LIMIT,
                                     BAIC_LOW_SPEED_RELEASE_ASSIST_LIMIT, 1.])
      release_ceiling -= (1. - low_speed_ceiling) * release_speed_weight

    if torque * path_target <= 0.:
      # A path-specific cap must not carry over to normal countersteering.
      self.road_torque_limited = False
      return self.apply_road_ceiling(torque, ceiling, release_ceiling)
    reversal_limit = BAIC_REVERSAL_LIMIT_TIME + BAIC_CITY_REVERSAL_LIMIT_EXTENSION * city_weight
    if self.path_reversal_time < reversal_limit:
      speed_weight = np.interp(speed_kph, [24., 33., 70., 85.], [0., 1., 1., 0.])
      reversal_weight = np.interp(self.path_reversal_time, [1.05 + .25 * city_weight, reversal_limit], [1., 0.])
      ceiling = min(ceiling, 1. - (1. - BAIC_REVERSAL_ASSIST_LIMIT) * speed_weight * reversal_weight)

    release_limit = BAIC_DRIVER_RELEASE_LIMIT_TIME + BAIC_CITY_RELEASE_LIMIT_EXTENSION * city_weight
    if self.driver_release_time < release_limit and measured * path_target > 0.:
      # Keep torque available when a tight curve still needs to be captured.
      # Apply this ceiling when the wheel is already close to that curve.
      # An absolute error alone releases the limit too early in tighter
      # curves. Also account for how much of the target curvature is reached.
      match_extension = city_weight * np.clip(.48 * (abs(path_target) - 1.), 0., .36)
      match_weight = np.interp(abs(path_target - measured), [.18 + match_extension, .46 + match_extension], [1., 0.])
      curvature_weight = np.interp(abs(measured), [.35, .65], [0., 1.])
      release_weight = np.interp(self.driver_release_time, [2.2 + .55 * city_weight, release_limit], [1., 0.])
      ceiling = min(ceiling, 1. - (1. - BAIC_MATCHED_CURVE_ASSIST_LIMIT) * match_weight * curvature_weight * release_weight)

    return self.apply_road_ceiling(torque, ceiling, release_ceiling)

  def apply_road_ceiling(self, torque, ceiling, release_ceiling):
    magnitude = abs(torque)
    request = magnitude
    sign = copysign(1., torque)
    buildup_limit = max(0., sign * (self.last_torque or 0.)) + BAIC_TRANSITION_TORQUE_RATE * self.dt
    if release_ceiling < 1. or self.low_speed_release_limited:
      request = min(request, release_ceiling, buildup_limit)
    self.low_speed_release_limited = request < magnitude
    if ceiling < 1. or self.road_torque_limited:
      request = min(request, ceiling, buildup_limit)
    self.road_torque_limited = request < abs(torque)
    return sign * request

  def shape_torque(self, torque, scale, target, expected, measured, speed, steering_pressed, *, path_target):
    torque = self.limit_road_torque(torque, path_target, measured, speed, steering_pressed,
                                  acquiring_path=scale < 1. or self.recovering_from_driver)
    bounded_torque = torque if steering_pressed else limit_tracked_city_torque(torque, path_target, measured, speed)
    self.tracked_curve_limited = bounded_torque != torque
    torque = bounded_torque
    # The first correction can peak after the path ramp has ended. Bound
    # that buildup separately while retaining the live request on release.
    startup_ceiling = 1.
    startup_scaled = False
    if self.session_age < BAIC_ENGAGEMENT_LIMIT_END_TIME:
      moving_weight = engagement_speed_weight(speed)
      if not steering_pressed and self.engagement_path_weight is not None:
        # Fade corrections in either direction, including the first reversal.
        authority = 1. - moving_weight * self.engagement_path_weight * (1. - self.engagement_compensation_scale())
        startup_scaled = authority < 1.
        torque *= authority
      time_weight = np.interp(self.session_age, [BAIC_ENGAGEMENT_LIMIT_HOLD_TIME, BAIC_ENGAGEMENT_LIMIT_END_TIME], [1., 0.])
      startup_ceiling -= (1. - BAIC_ENGAGEMENT_ASSIST_LIMIT) * moving_weight * time_weight
      self.session_age += self.dt
    if scale < 1. or self.transition_limited or self.recovering_from_driver or startup_scaled or abs(torque) > startup_ceiling:
      # During the handoff the explicit rate owns the buildup. Applying the
      # steady-state low-pass as well slows sustained curve reacquisition.
      requested = self.limit_transition_torque(torque, scale)
      self.transition_limited |= startup_scaled or abs(requested) > startup_ceiling
      self.last_torque = copysign(min(abs(requested), startup_ceiling), requested)
      return self.last_torque
    if self.road_torque_limited:
      self.last_torque = torque
      return torque
    return self.smooth_torque_build(torque, target, expected, measured, speed, steering_pressed)

  def update(self, target, measured, lat_delay, speed, *, engagement_scale=1.):
    delay = lat_delay if isfinite(lat_delay) and lat_delay > 0. else BAIC_FALLBACK_DELAY
    if not self.targets:
      # The wheel is already at its measured angle when assistance takes over.
      self.targets.extend([measured] * self.targets.maxlen)
    self.targets.append(target)
    delay = min(delay, (len(self.targets) - 1) * self.dt)
    # Calculate a continuous target for small corrections at highway speeds.
    sample = delay / self.dt
    recent = min(int(sample), len(self.targets) - 1)
    older = min(recent + 1, len(self.targets) - 1)
    recent_target = self.targets[-recent - 1]
    fractional_target = recent_target + (sample - recent) * (self.targets[-older - 1] - recent_target)
    rounded_target = self.targets[-round(sample) - 1]
    demand = max(abs(target), abs(rounded_target), abs(fractional_target))
    # Preserve the existing curve response where the BAIC CAN reversal guard
    # already shapes the torque. Use fractional timing for small highway corrections.
    straight_blend = np.interp(demand, [0.25, 0.50], [1., 0.])
    speed_blend = np.interp(speed, [12.5, 55. / 3.6], [0., 1.])
    delayed_target = rounded_target + speed_blend * straight_blend * (fractional_target - rounded_target)
    # Keep immediate feedback through low-speed maneuvers where steering-angle
    # corrections matter most. Blend in delay compensation above 25.2 km/h.
    delay_weight = np.interp(speed, [BAIC_LOW_SPEED_FEEDBACK_END, 10.], [0., 1.])
    if self.recovering_from_driver:
      # Bring the delayed objective back with steering authority. History
      # from before or during driver input must not dominate reacquisition.
      delay_weight *= engagement_scale
    expected = target + delay_weight * (delayed_target - target)

    # A wheel overshoot must not increase the gain on a near-straight target.
    # Preserve low-speed feedback and feedforward into the next curve.
    demand = max(abs(target), abs(expected))
    straight_weight = np.interp(demand, [0.25, 0.75], [1., 0.])
    speed_weight = np.interp(speed, [BAIC_LOW_SPEED_FEEDBACK_END, 12.], [0., 1.])
    scale = 1. - (1. - BAIC_STRAIGHT_FEEDBACK_SCALE) * speed_weight * straight_weight
    return expected, float(scale), delay

  def smooth_torque_build(self, torque, target, expected, measured, speed, steering_pressed):
    """Attenuate rapid buildup of small corrections without holding old torque."""
    previous = self.last_torque
    if previous is None or steering_pressed:
      self.last_torque = torque
      return torque

    magnitude = abs(torque)
    previous_magnitude = abs(previous) if previous * torque > 0. else 0.
    build = max(0., magnitude - previous_magnitude)
    if build > 0. and magnitude < 1.:
      demand = max(abs(target), abs(expected), abs(measured))
      demand_weight = float(np.interp(demand, [.5, 1.], [1., 0.]))
      speed_weight = float(np.interp(speed * 3.6, [32., 43.], [0., 1.]))
      decay = BAIC_TORQUE_BUILD_TIME / (self.dt + BAIC_TORQUE_BUILD_TIME)
      reduction = min(BAIC_TORQUE_BUILD_MAX_REDUCTION, 1. - magnitude, build * decay * demand_weight * speed_weight)
      torque -= copysign(reduction, torque)
    self.last_torque = torque
    return torque

def limit_tracked_city_torque(torque, path_target, measured, speed):
  """Limit additional same-direction assist when the X7 is already tracking a city curve."""
  if torque * path_target <= 0. or measured * path_target <= 0.:
    return torque
  speed_weight = np.interp(speed * 3.6, [14., 20., 38., 46.], [0., 1., 1., 0.])
  demand_weight = np.interp(abs(path_target), [.20, .35, 1.1, 1.7], [0., 1., 1., 0.])
  tracking_weight = np.interp(measured / path_target, [.4, .75], [0., 1.])
  ceiling = 1. - (1. - BAIC_TRACKED_CITY_ASSIST_LIMIT) * speed_weight * demand_weight * tracking_weight
  return copysign(min(abs(torque), ceiling), torque)


def release_curve_exit_torque(torque, target, expected, measured, speed):
  """Ease residual assist in the turn direction while the path straightens."""
  direction = 1. if measured >= 0. else -1.
  demand = target * direction
  old_torque = torque * direction
  if demand <= 0. or old_torque <= 0. or speed <= 27. / 3.6 or speed >= 65. / 3.6:
    return torque

  # Both the car and the delayed reference must still be deeper into the
  # turn than the current target. Preserve authority at the steering limit.
  overshoot = max(0., abs(measured) - demand)
  remaining_old_demand = max(0., expected * direction - demand)
  release = min(.08, .25 * overshoot, .25 * remaining_old_demand,
                .25 * demand, .40 * old_torque, max(0., .98 - old_torque))
  # Apply this adjustment in the speed band evidenced by the two routes.
  speed_weight = np.interp(speed * 3.6, [27., 36., 55., 65.], [0., 1., 1., 0.])
  return torque - direction * release * float(speed_weight)
