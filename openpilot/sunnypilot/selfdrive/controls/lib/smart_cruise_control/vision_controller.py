"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import numpy as np

import openpilot.cereal.messaging as messaging
from openpilot.cereal import custom
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.car.cruise import V_CRUISE_UNSET
from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control import MIN_V

VisionState = custom.LongitudinalPlanSP.SmartCruiseControl.VisionState

ACTIVE_STATES = (VisionState.entering, VisionState.turning, VisionState.leaving)
ENABLED_STATES = (VisionState.enabled, VisionState.overriding, *ACTIVE_STATES)

_ENTERING_PRED_LAT_ACC_TH = 1.3  # Predicted Lat Acc threshold to trigger entering turn state.
_ABORT_ENTERING_PRED_LAT_ACC_TH = 1.1  # Predicted Lat Acc threshold to abort entering state if speed drops.

# Route c2 never crossed sunnypilot's common 1.3 m/s^2 entry threshold despite
# later requesting full BAIC steering authority in several bends. Use a narrow
# BAIC-only profile: 1.1 rejects small bends while detecting those missed
# events, and 0.9 provides hysteresis so noisy predictions do not pulse braking.
_BAIC_ENTERING_PRED_LAT_ACC_TH = 1.1
_BAIC_ABORT_ENTERING_PRED_LAT_ACC_TH = 0.75
_BAIC_ENTERING_MIN_HOLD_S = 1.5
_BAIC_ENTERING_LOW_PRED_HOLD_S = 0.75
_BAIC_TARGET_LAT_ACC = 1.4  # m/s², X7 curve comfort target.
_BAIC_CURVE_TARGET_RELEASE_RATE = 0.25  # m/s per second, while entering or turning.

_TURNING_LAT_ACC_TH = 1.6  # Lat Acc threshold to trigger turning state.

_LEAVING_LAT_ACC_TH = 1.3  # Lat Acc threshold to trigger leaving turn state.
_FINISH_LAT_ACC_TH = 1.1  # Lat Acc threshold to trigger the end of the turn cycle.

_A_LAT_REG_MAX = 2.  # Maximum lateral acceleration

_NO_OVERSHOOT_TIME_HORIZON = 4.  # s. Time to use for velocity desired based on a_target when not overshooting.

# Lookup table for the minimum smooth deceleration during the ENTERING state
# depending on the actual maximum absolute lateral acceleration predicted on the turn ahead.
_ENTERING_SMOOTH_DECEL_V = [-0.2, -1.]  # min decel value allowed on ENTERING state
_ENTERING_SMOOTH_DECEL_BP = [1.3, 3.]  # absolute value of lat acc ahead

# Lookup table for the acceleration for the TURNING state
# depending on the current lateral acceleration of the vehicle.
_TURNING_ACC_V = [0.5, 0., -0.4]  # acc value
_TURNING_ACC_BP = [1.5, 2.3, 3.]  # absolute value of current lat acc

_LEAVING_ACC = 0.5  # Conformable acceleration to regain speed while leaving a turn.

class SmartCruiseControlVision:
  v_target: float = 0
  a_target: float = 0.
  v_ego: float = 0.
  a_ego: float = 0.
  output_v_target: float = V_CRUISE_UNSET
  output_a_target: float = 0.

  def __init__(self, vehicle_brand: str = ""):
    is_baic = vehicle_brand == "baic"
    self.is_baic = is_baic
    self.baic_curve_v_target = None
    self.params = Params()
    self.frame = -1
    self.long_enabled = False
    self.long_override = False
    self.is_enabled = False
    self.is_active = False
    self.enabled = self.params.get_bool("SmartCruiseControlVision")
    self.v_cruise_setpoint = 0.

    self.state = VisionState.disabled
    self.current_lat_acc = 0.
    self.max_pred_lat_acc = 0.
    self.entering_time = 0.
    self.entering_low_pred_time = 0.

    self.entering_pred_lat_acc_th = _BAIC_ENTERING_PRED_LAT_ACC_TH if is_baic else _ENTERING_PRED_LAT_ACC_TH
    self.abort_entering_pred_lat_acc_th = _BAIC_ABORT_ENTERING_PRED_LAT_ACC_TH if is_baic else _ABORT_ENTERING_PRED_LAT_ACC_TH
    self.turning_lat_acc_th = _TURNING_LAT_ACC_TH
    self.leaving_lat_acc_th = _LEAVING_LAT_ACC_TH
    self.finish_lat_acc_th = _FINISH_LAT_ACC_TH
    self.target_lat_acc = _BAIC_TARGET_LAT_ACC if is_baic else _A_LAT_REG_MAX
    self.entering_decel_bp = _ENTERING_SMOOTH_DECEL_BP
    self.entering_decel_v = _ENTERING_SMOOTH_DECEL_V
    self.turning_acc_bp = _TURNING_ACC_BP
    self.turning_acc_v = _TURNING_ACC_V
    self.min_activation_v = MIN_V

  def get_a_target_from_control(self) -> float:
    return self.a_target

  def get_v_target_from_control(self) -> float:
    if self.is_active:
      return max(self.v_target, MIN_V) + self.a_target * _NO_OVERSHOOT_TIME_HORIZON

    return V_CRUISE_UNSET

  def _update_params(self) -> None:
    if self.frame % int(PARAMS_UPDATE_PERIOD / DT_MDL) == 0:
      self.enabled = self.params.get_bool("SmartCruiseControlVision")

  def _update_calculations(self, sm: messaging.SubMaster) -> None:
    if not self.long_enabled:
      return
    else:
      rate_plan = np.array(np.abs(sm['modelV2'].orientationRate.z))
      vel_plan = np.array(sm['modelV2'].velocity.x)

      self.current_lat_acc = self.v_ego ** 2 * abs(sm['controlsState'].curvature)

      # get the maximum lat accel from the model
      predicted_lat_accels = rate_plan * vel_plan
      finite_lat_accels = predicted_lat_accels[np.isfinite(predicted_lat_accels)]
      self.max_pred_lat_acc = float(np.percentile(finite_lat_accels, 97)) if finite_lat_accels.size else 0.0

      # get the maximum curve based on the current velocity
      v_ego = max(self.v_ego, 0.1)  # ensure a value greater than 0 for calculations
      max_curve = self.max_pred_lat_acc / (v_ego**2)

      # Get the target velocity for the maximum curve
      self.v_target = (self.target_lat_acc / max_curve) ** 0.5 if max_curve > 1e-6 else V_CRUISE_UNSET

  def _update_state_machine(self) -> tuple[bool, bool]:
    # ENABLED, ENTERING, TURNING, LEAVING, OVERRIDING
    if self.state != VisionState.disabled:
      # longitudinal and feature disable always have priority in a non-disabled state
      if not self.long_enabled or not self.enabled:
        self.state = VisionState.disabled
      elif self.long_override:
        self.state = VisionState.overriding

      else:
        # ENABLED
        if self.state == VisionState.enabled:
          # Do not enter a turn control cycle if the speed is low.
          if self.v_ego <= self.min_activation_v:
            pass
          # If significant lateral acceleration is predicted ahead, then move to Entering turn state.
          elif self.max_pred_lat_acc >= self.entering_pred_lat_acc_th:
            self.state = VisionState.entering

        # OVERRIDING
        elif self.state == VisionState.overriding:
          if not self.long_override:
            self.state = VisionState.enabled

        # ENTERING
        elif self.state == VisionState.entering:
          self.entering_time += DT_MDL
          if self.max_pred_lat_acc < self.abort_entering_pred_lat_acc_th:
            self.entering_low_pred_time += DT_MDL
          else:
            self.entering_low_pred_time = 0.
          # Transition to Turning if current lateral acceleration is over the threshold.
          if self.current_lat_acc >= self.turning_lat_acc_th:
            self.state = VisionState.turning
          # Abort if the predicted lateral acceleration drops
          elif (self.entering_time >= _BAIC_ENTERING_MIN_HOLD_S and
                self.entering_low_pred_time >= _BAIC_ENTERING_LOW_PRED_HOLD_S):
            self.state = VisionState.enabled

        # TURNING
        elif self.state == VisionState.turning:
          # Transition to Leaving if current lateral acceleration drops below a threshold.
          if self.current_lat_acc <= self.leaving_lat_acc_th:
            self.state = VisionState.leaving

        # LEAVING
        elif self.state == VisionState.leaving:
          # Transition back to Turning if current lateral acceleration goes back over the threshold.
          if self.current_lat_acc >= self.turning_lat_acc_th:
            self.state = VisionState.turning
          # Finish if current lateral acceleration goes below a threshold.
          elif self.current_lat_acc < self.finish_lat_acc_th:
            self.state = VisionState.enabled

    # DISABLED
    elif self.state == VisionState.disabled:
      if self.long_enabled and self.enabled:
        if self.long_override:
          self.state = VisionState.overriding
        else:
          self.state = VisionState.enabled

    enabled = self.state in ENABLED_STATES
    active = self.state in ACTIVE_STATES

    if self.state != VisionState.entering:
      self.entering_time = 0.
      self.entering_low_pred_time = 0.

    return enabled, active

  def _update_solution(self) -> float:
    # DISABLED, ENABLED, OVERRIDING
    if self.state not in ACTIVE_STATES:
      # when not overshooting, calculate v_turn as the speed at the prediction horizon when following
      # the smooth deceleration.
      a_target = self.a_ego
    # ENTERING
    elif self.state == VisionState.entering:
      # when not overshooting, target a smooth deceleration in preparation for a sharp turn to come.
      a_target = np.interp(self.max_pred_lat_acc, self.entering_decel_bp, self.entering_decel_v)
    # TURNING
    elif self.state == VisionState.turning:
      # When turning, we provide a target acceleration that is comfortable for the lateral acceleration felt.
      a_target = np.interp(self.current_lat_acc, self.turning_acc_bp, self.turning_acc_v)
    # LEAVING
    elif self.state == VisionState.leaving:
      # When leaving, we provide a comfortable acceleration to regain speed.
      a_target = _LEAVING_ACC
    else:
      raise NotImplementedError(f"SCC-V state not supported: {self.state}")

    return a_target

  def update(self, sm: messaging.SubMaster, long_enabled: bool, long_override: bool, v_ego: float, a_ego: float,
             v_cruise_setpoint: float) -> None:
    self.long_enabled = long_enabled
    self.long_override = long_override
    self.v_ego = v_ego
    self.a_ego = a_ego
    self.v_cruise_setpoint = v_cruise_setpoint

    self._update_params()
    self._update_calculations(sm)

    self.is_enabled, self.is_active = self._update_state_machine()
    self.a_target = self._update_solution()

    baic_in_curve = self.is_baic and self.state in (VisionState.entering, VisionState.turning)
    if baic_in_curve:
      # The normal turning profile can request positive acceleration while
      # the prediction still calls for a lower speed. Keep that cap in force
      # instead of raising it by four seconds of positive acceleration.
      self.a_target = min(self.a_target, 0.)
    self.output_v_target = self.get_v_target_from_control()
    if baic_in_curve:
      self.output_v_target = max(self.output_v_target, MIN_V)
      if self.baic_curve_v_target is not None:
        self.output_v_target = min(self.output_v_target,
                                   self.baic_curve_v_target + _BAIC_CURVE_TARGET_RELEASE_RATE * DT_MDL)
      self.baic_curve_v_target = self.output_v_target
    else:
      self.baic_curve_v_target = None
    self.output_a_target = self.get_a_target_from_control()

    self.frame += 1
