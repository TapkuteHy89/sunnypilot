#!/usr/bin/env python3
import numpy as np

import openpilot.cereal.messaging as messaging
from openpilot.cereal import custom
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost
from openpilot.selfdrive.controls.lib.baic_accel_boost import BaicAccelBoost
from openpilot.selfdrive.controls.lib.baic_radar_follow import (
  BaicLeadTransition, BaicRadarHandoff, MAX_RADAR_AGE_NS, baic_closing_radar_overlaps_path, baic_uncertain_radar_approach,
  closing_echo_during_transition,
)
from openpilot.selfdrive.controls.lib.baic_stop_distance import (
  BAIC_STOP_GUARD_MIN_MODEL_PROB, VISION_FOLLOW_MAX_GAP_NS, BaicHighSpeedApproach,
  BaicSecondaryRadarFollow, BaicVisionApproach, BaicVisionFollow, get_baic_stop_distance_accel, slow_radar_lead_in_path,
)
from openpilot.sunnypilot.selfdrive.controls.lib.stop_hold import StopHold
from openpilot.selfdrive.controls.lib.baic_standstill_release import BaicCameraStop, BaicStandstillRelease, baic_launch_target
from openpilot.selfdrive.controls.lib.e2e_longitudinal import (
  BAIC_LIMITED_RECOVERY_MIN_MODEL_ACCEL, BAIC_SHALLOW_COAST_MAX_MODEL_ACCEL, BAIC_SHALLOW_COAST_MIN_ACCEL,
  BaicCruiseRecovery, BaicFollowingRecovery, baic_cruise_path_supports_acceleration, baic_established_cruise_coast_is_clear,
  baic_limited_recovery_path_is_clear, baic_shallow_coast_is_clear,
  e2e_authority_enabled, select_e2e_longitudinal_candidate,
)
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc, LongitudinalPlanSource
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import T_IDXS as T_IDXS_MPC
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import STOP_DISTANCE, get_T_FOLLOW
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan, should_stop
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.common.swaglog import cloudlog

from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerSP

SCCPlanSource = custom.LongitudinalPlanSP.LongitudinalPlanSource

J_CRUISE_VALS = [1.6, 1.2, 0.8, 0.6]
J_CRUISE_BP = [0., 10.0, 25., 40.]
A_CRUISE_MIN = -0.5
A_FORCE_DECEL_MIN = -1.2  # unresponsive driver, soft disable
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]


BAIC_CURVE_PREVIEW_LAT_ACCEL = 1.10
BAIC_CURVE_PREVIEW_MAX_DECEL = 0.85
BAIC_CURVE_PREVIEW_CONFIRM_S = 0.25
BAIC_CURVE_PREVIEW_JERK = 0.85


def baic_curve_preview_accel(model, speed):
  if speed < 30. / 3.6 or str(model.meta.laneChangeState) != "off" or len(model.laneLineProbs) != 4:
    return 0.
  left, right = model.laneLineProbs[1], model.laneLineProbs[2]
  if max(left, right) < .75 and min(left, right) < .55:
    return 0.

  distance = np.asarray(model.position.x, dtype=float)
  velocity = np.asarray(model.velocity.x, dtype=float)
  yaw_rate = np.asarray(model.orientationRate.z, dtype=float)
  if distance.size < 3 or distance.shape != velocity.shape or distance.shape != yaw_rate.shape:
    return 0.
  usable = np.isfinite(distance) & np.isfinite(velocity) & np.isfinite(yaw_rate) & (velocity >= 3.)
  curvature = np.divide(yaw_rate, velocity, out=np.zeros_like(yaw_rate), where=usable)
  first, middle, last = curvature[:-2], curvature[1:-1], curvature[2:]
  # A bend needs three consecutive points turning the same way.
  d = distance[1:-1]
  consistent = ((first * middle > 0.) & (middle * last > 0.) &
                (distance[:-2] < d) & (d < distance[2:]))
  ahead = consistent & (d >= max(8., .55 * speed)) & (d <= 4. * speed)
  if not ahead.any():
    return 0.
  sustained_curvature = np.minimum(np.minimum(abs(first[ahead]), abs(middle[ahead])), abs(last[ahead]))
  bend_speed_sq = np.maximum((20. / 3.6)**2, BAIC_CURVE_PREVIEW_LAT_ACCEL / sustained_curvature)
  usable_distance = np.maximum(d[ahead] - .5 * speed, .8 * speed)
  required_accel = (bend_speed_sq - speed**2) / (2. * usable_distance)
  return float(np.clip(required_accel.min(), -BAIC_CURVE_PREVIEW_MAX_DECEL, 0.))


def baic_curve_steering_shortfall(control, speed, predicted_lat_acc):
  target = control.actuators.curvature * speed**2
  measured = control.currentCurvature * speed**2
  return (speed >= 30. / 3.6 and abs(control.actuators.torque) >= .9 and predicted_lat_acc >= 1.6 and
          target * measured > 0. and abs(measured) >= .7 and abs(target) - abs(measured) >= .25)


def get_cruise_accel(v_cruise, v_ego, a_cruise_prev, a_target_prev, dt, a_min=A_CRUISE_MIN, *, reset_baic=False):
  target_accel = np.clip(v_cruise - v_ego, a_min, ACCEL_MAX)
  if reset_baic:
    # The speed controller may inherit coasting deceleration while disengaged.
    # Seed it only as negative as its own speed target requires. The MPC keeps aEgo.
    a_cruise_prev = max(a_cruise_prev, min(0., target_accel))
    a_target_prev = a_cruise_prev
  j_cruise = np.interp(v_ego, J_CRUISE_BP, J_CRUISE_VALS)
  target_accel = float(np.clip(target_accel, min(a_cruise_prev, a_target_prev) - j_cruise * dt, a_cruise_prev + j_cruise * dt))

  return target_accel


class LongitudinalPlanner(LongitudinalPlannerSP):
  def __init__(self, CP, CP_SP, init_v=0.0, init_a=0.0, dt=DT_MDL):
    self.CP = CP
    self.is_baic = CP.brand == "baic"
    self.mpc = LongitudinalMpc(dt=dt, baic=self.is_baic)
    LongitudinalPlannerSP.__init__(self, self.CP, CP_SP, self.mpc)
    self.fcw = False
    self.dt = dt
    self.accel_boost = BaicAccelBoost() if self.is_baic else AccelBoost()
    self.baic_cruise_recovery = BaicCruiseRecovery()
    self.baic_following_recovery = BaicFollowingRecovery()
    self.baic_lead_transition = BaicLeadTransition()
    self.baic_radar_handoff = BaicRadarHandoff()
    self.unconstrained_target = None
    self.baic_vision_approach = BaicVisionApproach()
    self.baic_high_speed_approach = BaicHighSpeedApproach()
    self.baic_stop_distance_active = False
    self.baic_vision_follow = (BaicVisionFollow(), BaicVisionFollow())
    self.baic_secondary_radar_follow = BaicSecondaryRadarFollow()
    self.baic_slow_radar_follow = BaicSecondaryRadarFollow()
    self.baic_standstill_release = BaicStandstillRelease()
    self.stop_hold = StopHold()
    self.baic_camera_stop = BaicCameraStop()
    self.baic_projection_hold_until_ns = 0
    self.baic_curve_preview_time = 0.
    self.baic_curve_preview_request = 0.
    self.curve_speed = CurveSpeed(dt)

    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, self.dt)
    self.a_cruise = init_a
    self.output_a_target = init_a
    self.output_should_stop = False

    self.v_desired_trajectory = np.zeros(CONTROL_N)
    self.a_desired_trajectory = np.zeros(CONTROL_N)
    self.j_desired_trajectory = np.zeros(CONTROL_N)

  def debounce_stop(self, should_stop: bool) -> bool:
    return self.stop_hold.update(should_stop)

  def update(self, sm):
    # A transient veto limits the command sent to LongControl. Feeding it
    # back into the cruise and MPC state can weaken subsequent deceleration.
    if self.unconstrained_target is not None:
      self.output_a_target = self.unconstrained_target
      self.unconstrained_target = None
    LongitudinalPlannerSP.update(self, sm)

    v_ego = sm['carState'].vEgo
    personality = sm['selfdriveState'].personality
    v_cruise_kph = min(sm['carState'].vCruise, V_CRUISE_MAX)
    v_cruise = v_cruise_kph * CV.KPH_TO_MS
    a_cruise_min = A_CRUISE_MIN
    if sm['controlsState'].forceDecel:
      v_cruise = 0.0
      if not self.is_baic:
        a_cruise_min = A_FORCE_DECEL_MIN

    long_control_off = sm['controlsState'].longControlState == LongCtrlState.off

    # Reset current state when not engaged, or user is controlling the speed
    reset_state = long_control_off if self.CP.openpilotLongitudinalControl else not sm['selfdriveState'].enabled
    # PCM cruise speed may be updated a few cycles later, check if initialized
    v_cruise_initialized = sm['carState'].vCruise != V_CRUISE_UNSET
    reset_state = reset_state or not v_cruise_initialized

    if reset_state:
      self.v_desired_filter.x = v_ego
      self.output_a_target = np.clip(sm['carState'].aEgo, ACCEL_MIN, ACCEL_MAX)
      self.a_cruise = self.output_a_target
      if not self.is_baic:
        self.accel_boost.reset()
      self.curve_speed.reset()

    # Prevent divergence, smooth in current v_ego
    self.v_desired_filter.x = max(0.0, self.v_desired_filter.update(v_ego))

    # No change cost when user is controlling the speed, or when standstill
    prev_accel_constraint = not (reset_state or sm['carState'].standstill)

    # Get new v_cruise and a_target from Smart Cruise Control and Speed Limit Assist
    prev_output_a_target = self.output_a_target  # the cruise law's lower bound, before update_targets reseeds it
    v_cruise, self.output_a_target = LongitudinalPlannerSP.update_targets(self, sm, self.v_desired_filter.x, self.output_a_target, v_cruise)

    self.mpc.set_weights(prev_accel_constraint, personality=personality)
    if self.CP.openpilotLongitudinalControl:
      self.mpc.set_cur_state(self.v_desired_filter.x, self.output_a_target)
      mpc_model = sm['modelV2'] if not self.is_baic and sm.valid['modelV2'] and sm.alive['modelV2'] else None
      self.mpc.update(mpc_model, sm['radarState'], personality=personality)
    else:
      self.mpc.set_cur_state(v_ego, sm['carState'].aEgo)
      self.mpc.update(None, sm['radarState'], personality=personality)

    self.v_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.v_solution)
    self.a_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.a_solution)
    self.j_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC[:-1], self.mpc.j_solution)

    # TODO counter is only needed because radar is glitchy, remove once radar is gone
    self.fcw = self.mpc.crash_cnt > 2 and not sm['carState'].standstill
    if self.fcw:
      cloudlog.info("FCW triggered")

    # Save starting point for next iteration
    a_prev = self.output_a_target

    action_t =  self.CP.longitudinalActuatorDelay + DT_MDL
    output_a_target_mpc = get_accel_from_plan(self.v_desired_trajectory, self.a_desired_trajectory, CONTROL_N_T_IDX,
                                              action_t=action_t)
    output_should_stop_mpc = should_stop(v_ego, output_a_target_mpc)
    curve_offset = self.curve_speed.update(sm['modelV2'], sm['vehicleParameters'].roll if 'vehicleParameters' in sm.services else 0.0)
    output_a_target_e2e = sm['modelV2'].action.desiredAcceleration + curve_offset
    output_should_stop_e2e = sm['modelV2'].action.shouldStop

    cruise_ego = v_ego if self.is_baic else self.v_desired_filter.x
    cruise_anchor = self.a_cruise if self.is_baic else prev_output_a_target
    self.a_cruise = get_cruise_accel(v_cruise, cruise_ego, self.a_cruise, cruise_anchor, self.dt, a_cruise_min,
                                     reset_baic=self.is_baic and long_control_off and self.CP.openpilotLongitudinalControl)
    cruise_should_stop = should_stop(v_ego, self.a_cruise)

    baseline_candidates = [(output_a_target_mpc, self.mpc.source, output_should_stop_mpc),
                           (self.a_cruise, LongitudinalPlanSource.cruise, cruise_should_stop)]
    baseline_accel, baseline_source, _ = min(baseline_candidates, key=lambda candidate: candidate[0])
    baseline_should_stop = any(should_stop for _, _, should_stop in baseline_candidates)

    model_action_valid = sm.valid['modelV2'] and sm.alive['modelV2']
    use_e2e = e2e_authority_enabled(self.CP.openpilotLongitudinalControl, model_action_valid)
    if use_e2e:
      if self.is_baic:
        output_a_target_e2e = self.accel_boost.update(sm, output_a_target_e2e, output_a_target_mpc, self.a_cruise)
      else:
        output_a_target_e2e = self.accel_boost.update(sm, output_a_target_e2e, curve_offset)

    if self.CP.brand == "baic":
      car_state = sm['carState']
      radar_state = sm['radarState']
      model = sm['modelV2']
      model_age_ns = sm.logMonoTime['modelV2'] - radar_state.mdMonoTime
      baic_long_active = (self.CP.openpilotLongitudinalControl and not reset_state and sm['carControl'].longActive and
                          car_state.canValid and not car_state.gasPressed and not car_state.brakePressed)
      lead_fresh = (model_action_valid and sm.valid['radarState'] and sm.alive['radarState'] and
                    0 <= model_age_ns <= VISION_FOLLOW_MAX_GAP_NS)
      errors = radar_state.radarErrors
      radar_healthy = not (errors.canError or errors.radarFault or errors.wrongConfig or errors.radarUnavailableTemporary)
      tracks_fresh = (sm.valid.get('radarTracks', False) and sm.alive.get('radarTracks', False) and
                      abs(sm.logMonoTime['modelV2'] - sm.logMonoTime['radarTracks']) <= MAX_RADAR_AGE_NS)
      has_lead = radar_state.leadOne.present or radar_state.leadTwo.present
      handoff_valid = baic_long_active and lead_fresh and tracks_fresh and radar_healthy
      self.baic_radar_handoff.update(
        radar_state.mdMonoTime, radar_state.leadOne if handoff_valid else None, radar_state.leadTwo,
        sm['radarTracks'].points, model, v_ego, scan_stamp=sm.logMonoTime['radarTracks'],
      )
      transition_hold = self.baic_lead_transition.update(
        active=baic_long_active, stamp=sm.logMonoTime['modelV2'], lead_fresh=lead_fresh,
        has_lead=has_lead, tracks_fresh=tracks_fresh and radar_healthy,
        closing_echo=tracks_fresh and closing_echo_during_transition(model, sm['radarTracks'].points),
      )
      # Coast when an unassociated closing radar echo could be in our lane.
      # Confirmed leads and existing camera/MPC braking keep their authority.
      uncertain_approach = (baic_long_active and lead_fresh and radar_healthy and not radar_state.leadOne.present and
                            not radar_state.leadTwo.present and sm.valid.get('radarTracks', False) and
                            abs(sm.logMonoTime['modelV2'] - sm.logMonoTime['radarTracks']) <= MAX_RADAR_AGE_NS and
                            baic_uncertain_radar_approach(model, sm['radarTracks'].points, v_ego))
      if uncertain_approach or transition_hold:
        output_a_target_e2e = min(output_a_target_e2e, 0.0)
      speed_ceiling = v_cruise
      if self.resolver.speed_limit_valid and self.resolver.speed_limit_final > 0:
        speed_ceiling = min(speed_ceiling, self.resolver.speed_limit_final)
      speed_error = speed_ceiling - v_ego
      shallow_coast = (BAIC_SHALLOW_COAST_MIN_ACCEL < model.action.desiredAcceleration <= BAIC_SHALLOW_COAST_MAX_MODEL_ACCEL and
                       baic_shallow_coast_is_clear(model, v_ego, speed_error))
      recovery_available = (use_e2e and baic_long_active and lead_fresh and radar_healthy and not uncertain_approach and not transition_hold and
                            self.mpc.solution_status == 0 and
                            not self.fcw and not car_state.standstill and str(car_state.gearShifter) == "drive" and
                            not sm['controlsState'].forceDecel and
                            not baseline_should_stop and not output_should_stop_e2e and
                            not radar_state.leadOne.present and not radar_state.leadTwo.present and
                            sm['controlsState'].longControlState == LongCtrlState.pid and not should_stop(v_ego, 0.0) and
                            baseline_accel > 0 and model.action.desiredAcceleration <= output_a_target_e2e)
      recover = recovery_available and baic_cruise_path_supports_acceleration(
        model, recovering=shallow_coast or self.baic_cruise_recovery.floor > 0)
      limited_recovery = (recover and tracks_fresh and not sm['radarTracks'].points and
                          speed_ceiling >= v_cruise_kph * CV.KPH_TO_MS - 0.1 and
                          model.action.desiredAcceleration >= BAIC_LIMITED_RECOVERY_MIN_MODEL_ACCEL and
                          baic_limited_recovery_path_is_clear(model, car_state, speed_error))
      brief_forecast_dip = (recovery_available and shallow_coast and not recover and
                            baic_cruise_path_supports_acceleration(model, pause=True))
      output_a_target_e2e = self.baic_cruise_recovery.update(
        output_a_target_e2e, model_accel=model.action.desiredAcceleration,
        eligible=recover, speed_error=speed_error, dt=self.dt,
        shallow_coast=shallow_coast, limited_recovery=limited_recovery,
        coast_confirmation=(recover and tracks_fresh and
                            model.action.desiredAcceleration > BAIC_SHALLOW_COAST_MIN_ACCEL and
                            baic_shallow_coast_is_clear(model, v_ego, speed_error)),
        brief_forecast_dip=brief_forecast_dip,
        transient_curve=(recovery_available and not recover and self.baic_cruise_recovery.floor > 0 and
                         model.action.desiredAcceleration >= 0 and
                         baic_cruise_path_supports_acceleration(model, recovering=True, transient_curve=True)),
        neutral_coast=recover and all(lead.prob < 0.2 for lead in model.leadsV3),
        closing_radar=recovery_available and tracks_fresh and
        baic_closing_radar_overlaps_path(model, sm['radarTracks'].points, v_ego),
        established_coast=recover and self.baic_cruise_recovery.floor > 0 and
        baic_established_cruise_coast_is_clear(model, v_ego, speed_error),
      )

      follow_lead = radar_state.leadOne
      other_lead = radar_state.leadTwo
      throttle_probs = model.meta.disengagePredictions.gasPressProbs
      follow_recovery = (use_e2e and baic_long_active and lead_fresh and radar_healthy and not transition_hold and self.mpc.solution_status == 0 and
                         not self.fcw and not car_state.standstill and str(car_state.gearShifter) == "drive" and
                         sm['controlsState'].longControlState == LongCtrlState.pid and not sm['controlsState'].forceDecel and
                         not baseline_should_stop and not output_should_stop_e2e and not model.meta.hardBrakePredicted and
                         str(model.meta.laneChangeState) == "off" and len(throttle_probs) >= 2 and throttle_probs[1] > 0.4 and
                         baseline_accel > 0. and model.action.desiredAcceleration >= 0. and
                         15.0 / 3.6 <= v_ego <= 100.0 / 3.6 and follow_lead.present and
                         (not other_lead.present or other_lead.dRel >= follow_lead.dRel - 2.0))
      if follow_recovery:
        following_gap = STOP_DISTANCE + v_ego * get_T_FOLLOW(sm['selfdriveState'].personality, baic=True)
        output_a_target_e2e = self.baic_following_recovery.update(
          output_a_target_e2e, lead=follow_lead, radar_ns=radar_state.mdMonoTime,
          following_gap=following_gap, speed_error=speed_error, max_age_ns=VISION_FOLLOW_MAX_GAP_NS, v_ego=v_ego, model=model,
        )
      else:
        self.baic_following_recovery.reset()
      rolling = (use_e2e and baic_long_active and lead_fresh and radar_healthy and not self.fcw and self.mpc.solution_status == 0
                 and not car_state.standstill and 0.0 < v_ego <= 0.3 and str(car_state.gearShifter) == "drive"
                 and sm['controlsState'].longControlState == LongCtrlState.pid and not sm['controlsState'].forceDecel
                 and not model.meta.hardBrakePredicted and not baseline_should_stop and baseline_accel > 0
                 and model.action.desiredAcceleration > 0.1 and output_a_target_e2e > 0.1)
      if self.baic_camera_stop.coast_on_isolated_stop(
        rolling=rolling, stop=output_should_stop_e2e, model_ns=sm.logMonoTime['modelV2'], speeds=model.velocity.x,
        leads=(lead for lead in (radar_state.leadOne, radar_state.leadTwo) if lead.present),
      ):
        output_should_stop_e2e = False
        output_a_target_e2e = 0.0
      output_should_stop_e2e |= self.baic_camera_stop.update(
        active=(use_e2e and baic_long_active and lead_fresh and radar_healthy and str(car_state.gearShifter) == "drive" and
                not radar_state.leadOne.present and not radar_state.leadTwo.present),
        v_ego=v_ego, model_accel=model.action.desiredAcceleration,
        speeds=model.velocity.x, model_ns=sm.logMonoTime['modelV2'],
      )



    curve_accel = None
    if (self.CP.brand == "baic" and self.source == SCCPlanSource.sccVision and
        self.scc.vision.is_active and self.scc.vision.output_a_target <= 0.0):
      # The curve controller is a longitudinal candidate. Keep its braking
      # request in the same minimum-acceleration selection as MPC and e2e.
      # Without this candidate, e2e can overwrite an active curve slowdown.
      curve_accel = self.scc.vision.output_a_target

    output_a_target, self.mpc.source, self.output_should_stop = select_e2e_longitudinal_candidate(
      baseline_accel, baseline_source, baseline_should_stop,
      output_a_target_e2e, output_should_stop_e2e, use_e2e,
      e2e_source=LongitudinalPlanSource.e2e,
    )
    if curve_accel is not None and curve_accel < output_a_target:
      output_a_target = curve_accel

    if self.CP.brand == "baic":
      if (baic_long_active and model_action_valid and sm['carControl'].latActive and self.scc.vision.enabled and
          not car_state.leftBlinker and not car_state.rightBlinker and str(model.meta.laneChangeState) == "off"):
        preview = baic_curve_preview_accel(model, v_ego)
        vision_curve = self.scc.vision
        if (vision_curve.is_active and
            baic_curve_steering_shortfall(sm['carControl'], v_ego, vision_curve.max_pred_lat_acc)):
          preview = min(preview, -BAIC_CURVE_PREVIEW_MAX_DECEL)
        self.baic_curve_preview_time = (min(self.baic_curve_preview_time + self.dt, BAIC_CURVE_PREVIEW_CONFIRM_S)
                                        if preview < -.12 else 0.)
        target = preview if self.baic_curve_preview_time >= BAIC_CURVE_PREVIEW_CONFIRM_S else 0.
        delta = BAIC_CURVE_PREVIEW_JERK * self.dt
        self.baic_curve_preview_request += float(np.clip(target - self.baic_curve_preview_request, -delta, delta))
      else:
        self.baic_curve_preview_time = 0.
        self.baic_curve_preview_request = 0.

    lead = sm['radarState'].leadOne
    confirmed_lead = (not long_control_off and sm.valid['radarState'] and sm.alive['radarState'] and
                      lead.present and lead.radar and lead.modelProb >= BAIC_STOP_GUARD_MIN_MODEL_PROB)
    guard_accel = None
    guard_lead_index = 0
    if self.CP.brand == "baic":
      allow_camera_follow = baic_long_active and lead_fresh
      secondary = radar_state.leadTwo
      secondary_confirmed = self.baic_secondary_radar_follow.update(
        secondary if allow_camera_follow and radar_healthy and secondary.present else None, radar_state.mdMonoTime,
      )
      guard_accel = get_baic_stop_distance_accel(
        v_ego, lead.vLeadK, lead.dRel, sm['selfdriveState'].personality,
        self.CP.longitudinalActuatorDelay, confirmed_lead,
        corroborated_approach=(secondary_confirmed and confirmed_lead and abs(lead.yRel) <= 1.0
                               and lead.radarTrackId == secondary.radarTrackId),
      )
      driver_control_fresh = (sm.valid['carControl'] and
                              abs(sm.logMonoTime['modelV2'] - sm.logMonoTime['carControl']) <= VISION_FOLLOW_MAX_GAP_NS)
      moving_follow = allow_camera_follow and driver_control_fresh and str(car_state.gearShifter) == "drive"
      camera_primary = moving_follow and lead.present and not lead.radar
      camera_approach = self.baic_vision_approach.update(
        v_ego, model if camera_primary else None, sm.logMonoTime['modelV2'], sm['selfdriveState'].personality,
        self.CP.longitudinalActuatorDelay,
      )
      if camera_approach is not None and (guard_accel is None or camera_approach < guard_accel):
        guard_accel = camera_approach
      early_follow = (moving_follow and radar_healthy and not self.output_should_stop and not self.fcw and
                      self.mpc.solution_status == 0 and not sm['controlsState'].forceDecel and
                      sm['controlsState'].longControlState == LongCtrlState.pid and lead.present and
                      (not secondary.present or secondary.dRel >= lead.dRel - 2.0))
      approach_accel = self.baic_high_speed_approach.update(
        v_ego, lead if early_follow else None, model, sm.logMonoTime['modelV2'], radar_state.mdMonoTime,
        sm['selfdriveState'].personality, self.CP.longitudinalActuatorDelay, secondary=secondary if secondary.present else None,
      )
      if approach_accel is not None and (guard_accel is None or approach_accel < guard_accel):
        guard_accel = approach_accel
      for index, vision_lead in enumerate((lead, radar_state.leadTwo)):
        vision_accel = self.baic_vision_follow[index].update(
          v_ego, vision_lead if allow_camera_follow and vision_lead.present else None,
          radar_state.mdMonoTime, sm['selfdriveState'].personality,
        )
        follow_accel = vision_accel
        if index == 1 and secondary_confirmed:
          follow_accel = get_baic_stop_distance_accel(
            v_ego, vision_lead.vLeadK, vision_lead.dRel, sm['selfdriveState'].personality,
            self.CP.longitudinalActuatorDelay, True,
          )
        if follow_accel is not None and (guard_accel is None or follow_accel < guard_accel):
          guard_accel = follow_accel
          guard_lead_index = index
      early_leads = []
      if moving_follow and radar_healthy:
        early_leads = [(i, target) for i, target in enumerate((lead, secondary))
                       if target.present and slow_radar_lead_in_path(v_ego, target, model)]
      early_index, early_lead = min(early_leads, key=lambda item: item[1].dRel, default=(0, None))
      if self.baic_slow_radar_follow.update(early_lead, radar_state.mdMonoTime, path_supported=True):
        early_accel = get_baic_stop_distance_accel(
          v_ego, early_lead.vLeadK, early_lead.dRel, sm['selfdriveState'].personality,
          self.CP.longitudinalActuatorDelay, True, corroborated_approach=True,
        )
        if early_accel is not None and (guard_accel is None or early_accel < guard_accel):
          guard_accel = early_accel
          guard_lead_index = early_index
    guard_active = guard_accel is not None and guard_accel < output_a_target - 1e-3
    if guard_active:
      output_a_target = guard_accel
      self.mpc.source = (LongitudinalPlanSource.lead0, LongitudinalPlanSource.lead1)[guard_lead_index]
    if guard_active != self.baic_stop_distance_active:
      guard_lead = sm['radarState'].leadTwo if guard_lead_index else lead
      cloudlog.event("baic_stop_distance_guard", active=guard_active, v_ego=v_ego,
                     d_rel=guard_lead.dRel, v_lead=guard_lead.vLeadK, radar=guard_lead.radar,
                     requested_accel=output_a_target)
    self.baic_stop_distance_active = guard_active
    self.output_should_stop = self.debounce_stop(self.output_should_stop)
    if self.CP.brand == "baic":
      # Filter only the release from a stop, after all braking candidates are resolved.
      has_lead, launch_lead = baic_launch_target(
        lead if lead_fresh and lead.present else None,
        secondary if lead_fresh and secondary.present else None,
      )
      observation_ns = radar_state.mdMonoTime if has_lead else sm.logMonoTime['modelV2']
      hold = self.baic_standstill_release.update(
        active=baic_long_active, standstill=car_state.standstill, should_stop=self.output_should_stop,
        accel=output_a_target, model_ns=observation_ns if lead_fresh else 0,
        has_lead=has_lead, lead=launch_lead,
      )
      if hold and not self.output_should_stop:
        self.output_should_stop = True
        output_a_target = min(output_a_target, 0.0)
      model_ns = sm.logMonoTime['modelV2']
      if not baic_long_active:
        self.baic_projection_hold_until_ns = 0
      elif lead_fresh and any(target.present and target.baicProjectionLimited for target in (lead, secondary)):
        self.baic_projection_hold_until_ns = model_ns + 500_000_000
      if transition_hold:
        output_a_target = min(output_a_target, 0.0)
      if model_ns < self.baic_projection_hold_until_ns:
        # Retain light braking during validation. Any stronger request from
        # another lead, stopping, or curve control still takes priority.
        output_a_target = min(output_a_target, -0.35)
    self.output_a_target = np.clip(output_a_target, ACCEL_MIN, ACCEL_MAX)

    self.v_desired_filter.x = self.v_desired_filter.x + self.dt * (self.output_a_target + a_prev) / 2.0
    if self.CP.brand == "baic":
      limited = self.baic_radar_handoff.limit_accel(self.output_a_target, self.dt, active=handoff_valid)
      # Apply the curve cap at the command boundary. The next planner cycle
      # and radar transition keep the same state they would have without it.
      if self.baic_curve_preview_request < -.01:
        limited = min(limited, self.baic_curve_preview_request)
      if limited < self.output_a_target:
        self.unconstrained_target = self.output_a_target
        self.output_a_target = limited

  def publish(self, sm, pm):
    plan_send = messaging.new_message('longitudinalPlan')

    plan_send.valid = sm.all_checks()

    longitudinalPlan = plan_send.longitudinalPlan
    longitudinalPlan.modelMonoTime = sm.logMonoTime['modelV2']
    longitudinalPlan.processingDelay = (plan_send.logMonoTime - sm.logMonoTime['modelV2']) / 1e9
    longitudinalPlan.solverExecutionTime = self.mpc.solve_time

    longitudinalPlan.speeds = self.v_desired_trajectory.tolist()
    longitudinalPlan.accels = self.a_desired_trajectory.tolist()
    longitudinalPlan.jerks = self.j_desired_trajectory.tolist()

    longitudinalPlan.hasLead = sm['radarState'].leadOne.present or sm['radarState'].leadTwo.present
    longitudinalPlan.longitudinalPlanSource = self.mpc.source
    longitudinalPlan.fcw = self.fcw

    longitudinalPlan.aTarget = float(self.output_a_target)
    if self.is_baic:
      longitudinalPlan.deprecated.accelBoost = float(self.accel_boost.total_boost)
    longitudinalPlan.shouldStop = bool(self.output_should_stop)
    longitudinalPlan.allowBrake = True

    pm.send('longitudinalPlan', plan_send)

    self.publish_longitudinal_plan_sp(sm, pm)
