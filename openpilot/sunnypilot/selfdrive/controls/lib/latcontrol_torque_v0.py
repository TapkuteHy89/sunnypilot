import math
import numpy as np
from collections import deque

from openpilot.cereal import log
from opendbc.car.lateral import get_friction
from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.selfdrive.controls.lib.latcontrol import LatControl
from openpilot.common.pid import PIDController

from openpilot.sunnypilot.selfdrive.controls.lib.baic_torque_feedback import BaicTorqueFeedback, release_curve_exit_torque
from openpilot.sunnypilot.selfdrive.controls.lib.latcontrol_torque_ext import LatControlTorqueExt

# At higher speeds (25+mph) we can assume:
# Lateral acceleration achieved by a specific car correlates to
# torque applied to the steering rack. It does not correlate to
# wheel slip, or to speed.

# This controller applies torque to achieve desired lateral
# accelerations. To compensate for the low speed effects the
# proportional gain is increased at low speeds by the PID controller.
# Additionally, there is friction in the steering wheel that needs
# to be overcome to move it at all, this is compensated for too.

KP = 1.0
KI = 0.3
KD = 0.0
INTERP_SPEEDS = [1, 1.5, 2.0, 3.0, 5, 7.5, 10, 15, 30]
KP_INTERP = [250, 120, 65, 30, 11.5, 5.5, 3.5, 2.0, KP]

LP_FILTER_CUTOFF_HZ = 1.2
LAT_ACCEL_REQUEST_BUFFER_SECONDS = 1.0
FRICTION_THRESHOLD = 0.3
VERSION = 0


class LatControlTorque(LatControl):
  def __init__(self, CP, CP_SP, CI, dt):
    super().__init__(CP, CP_SP, CI, dt)
    self.torque_params = CP.lateralTuning.torque.as_builder()
    self.torque_from_lateral_accel = CI.torque_from_lateral_accel()
    self.lateral_accel_from_torque = CI.lateral_accel_from_torque()
    self.pid = PIDController([INTERP_SPEEDS, KP_INTERP], KI, KD, rate=1/self.dt)
    self.update_limits()
    self.steering_angle_deadzone_deg = self.torque_params.steeringAngleDeadzoneDeg
    self.lat_accel_request_buffer_len = int(LAT_ACCEL_REQUEST_BUFFER_SECONDS / self.dt)
    self.lat_accel_request_buffer = deque([0.] * self.lat_accel_request_buffer_len , maxlen=self.lat_accel_request_buffer_len)
    self.baic_feedback = BaicTorqueFeedback(dt) if CP.carFingerprint == 'BEIJING_X7_2022' else None
    self.previous_measurement = 0.0
    self.measurement_rate_filter = FirstOrderFilter(0.0, 1 / (2 * np.pi * LP_FILTER_CUTOFF_HZ), self.dt)

    self.extension = LatControlTorqueExt(self, CP, CP_SP, CI)

  def update_torque_parameters(self, latAccelFactor, latAccelOffset, friction):
    self.torque_params.latAccelFactor = latAccelFactor
    self.torque_params.latAccelOffset = latAccelOffset
    self.torque_params.friction = friction
    self.update_limits()

  def update_limits(self):
    self.pid.set_limits(self.lateral_accel_from_torque(self.steer_max, self.torque_params),
                        self.lateral_accel_from_torque(-self.steer_max, self.torque_params))

  def update(self, active, CS, VM, params, steer_limited_by_safety, desired_curvature, calibrated_pose, curvature_limited, lat_delay):
    # Override torque params from extension
    if self.extension.update_override_torque_params(self.torque_params):
      self.update_limits()

    pid_log = log.ControlsState.LateralTorqueState.new_message()
    pid_log.version = VERSION
    if not active:
      if self.baic_feedback is not None:
        self.baic_feedback.reset()
        self.pid.reset()
      output_torque = 0.0
      pid_log.active = False
    else:
      measured_curvature = -VM.calc_curvature(math.radians(CS.steeringAngleDeg - params.angleOffsetDeg), CS.vEgo, params.roll)
      roll_compensation = params.roll * ACCELERATION_DUE_TO_GRAVITY
      curvature_deadzone = abs(VM.calc_curvature(math.radians(self.steering_angle_deadzone_deg), CS.vEgo, 0.0))
      lateral_accel_deadzone = curvature_deadzone * CS.vEgo ** 2

      path_lateral_accel = desired_curvature * CS.vEgo ** 2
      future_desired_lateral_accel = path_lateral_accel
      measurement = measured_curvature * CS.vEgo ** 2
      measurement_rate = self.measurement_rate_filter.update((measurement - self.previous_measurement) / self.dt)
      self.previous_measurement = measurement

      feedback_scale = 1.0
      engagement_scale = 1.0
      driver_active = CS.steeringPressed
      driver_assist = 1.
      if self.baic_feedback is None:
        delay_frames = int(np.clip(lat_delay / self.dt, 1, self.lat_accel_request_buffer_len))
        expected_lateral_accel = self.lat_accel_request_buffer[-delay_frames]
        self.lat_accel_request_buffer.append(future_desired_lateral_accel)
      else:
        driver_active = self.baic_feedback.driver_cooperation(driver_active, CS.steeringTorque, CS.steeringRateDeg)
        future_desired_lateral_accel, engagement_scale = self.baic_feedback.transition_target(
          future_desired_lateral_accel, measurement, driver_active,
        )
        expected_lateral_accel, feedback_scale, lat_delay = self.baic_feedback.update(
          future_desired_lateral_accel, measurement, lat_delay, CS.vEgo, engagement_scale=engagement_scale,
        )
        driver_assist = self.baic_feedback.driver_assist_scale(engagement_scale)
      feedforward_target = future_desired_lateral_accel
      compensation_scale = 1.
      if self.baic_feedback is not None:
        feedforward_target, compensation_scale = self.baic_feedback.engagement_feedforward(
          future_desired_lateral_accel, path_lateral_accel, measurement, roll_compensation + self.torque_params.latAccelOffset,
          engagement_scale, CS.vEgo, driver_active,
        )
      roll_compensation *= compensation_scale * driver_assist
      gravity_adjusted_future_lateral_accel = feedforward_target * driver_assist - roll_compensation

      desired_lateral_jerk = (future_desired_lateral_accel - expected_lateral_accel) / max(lat_delay, self.dt)
      # Match the target to the measurement time for the delayed BAIC actuator.
      setpoint = (lat_delay * desired_lateral_jerk + expected_lateral_accel
                  if self.baic_feedback is None else expected_lateral_accel)
      error = setpoint - measurement
      feedback_error = error * feedback_scale

      # do error correction in lateral acceleration space, convert at end to handle non-linear torque responses correctly
      pid_log.error = float(error)
      ff = gravity_adjusted_future_lateral_accel
      # latAccelOffset corrects roll compensation bias from device roll misalignment relative to car roll
      ff -= compensation_scale * driver_assist * self.torque_params.latAccelOffset
      # TODO jerk is weighted by lat_delay for legacy reasons, but should be made independent of it
      ff += driver_assist * get_friction(feedback_error, lateral_accel_deadzone, FRICTION_THRESHOLD, self.torque_params)

      torque_limited = steer_limited_by_safety or (
        self.baic_feedback is not None and
        (engagement_scale < 1. or self.baic_feedback.transition_limited or self.baic_feedback.road_torque_limited or
         self.baic_feedback.tracked_curve_limited)
      )
      freeze_integrator = torque_limited or driver_active or CS.vEgo < 5
      # Fade the learned correction with feedforward during handoff. Keep
      # the frozen integral so steady steering does not have to learn it again.
      stored_integral = self.pid.i
      self.pid.i *= driver_assist
      output_lataccel = self.pid.update(feedback_error,
                                       -measurement_rate,
                                        feedforward=ff,
                                        speed=CS.vEgo,
                                        freeze_integrator=freeze_integrator)
      output_torque = self.torque_from_lateral_accel(output_lataccel, self.torque_params)

      # Lateral acceleration torque controller extension updates
      # Overrides pid_log.error and output_torque
      pid_log, output_torque = self.extension.update(CS, VM, self.pid, params, ff, pid_log, setpoint, measurement, calibrated_pose, roll_compensation,
                                                     future_desired_lateral_accel, measurement, lateral_accel_deadzone, gravity_adjusted_future_lateral_accel,
                                                     desired_curvature, measured_curvature, torque_limited, output_torque)

      if self.baic_feedback is not None:
        if not driver_active:
          output_torque = release_curve_exit_torque(output_torque, future_desired_lateral_accel, setpoint, measurement, CS.vEgo)
        output_torque = self.baic_feedback.shape_torque(output_torque, engagement_scale, future_desired_lateral_accel, setpoint,
                                                       measurement, CS.vEgo, driver_active, path_target=path_lateral_accel)

      pid_log.active = True
      pid_log.p = float(self.pid.p)
      pid_log.i = float(self.pid.i)
      if driver_assist < 1.:
        self.pid.i = stored_integral
      pid_log.d = float(self.pid.d)
      pid_log.f = float(self.pid.f)
      pid_log.output = float(-output_torque) # TODO: log lat accel?
      pid_log.actualLateralAccel = float(measurement)
      pid_log.desiredLateralAccel = float(setpoint)
      pid_log.desiredLateralJerk = float(desired_lateral_jerk)
      pid_log.saturated = bool(self._check_saturation(self.steer_max - abs(output_torque) < 1e-3, CS, steer_limited_by_safety, curvature_limited))

    # TODO left is positive in this convention
    return -output_torque, 0.0, pid_log
