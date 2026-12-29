import math
import numpy as np

from opendbc.car.structs import car
from openpilot.common.constants import CV
from openpilot.sunnypilot.selfdrive.car.cruise_ext import VCruiseHelperSP


# WARNING: this value was determined based on the model's training distribution,
#          model predictions above this speed can be unpredictable
# V_CRUISE's are in kph
V_CRUISE_MIN = 8
V_CRUISE_MAX = 145
V_CRUISE_UNSET = 255
V_CRUISE_INITIAL = 40
BAIC_CRUISE_MIN = 10
IMPERIAL_INCREMENT = round(CV.MPH_TO_KPH, 1)  # round here to avoid rounding errors incrementing set speed

ButtonEvent = car.CarState.ButtonEvent
ButtonType = car.CarState.ButtonEvent.Type
CRUISE_LONG_PRESS = 50
CRUISE_NEAREST_FUNC = {
  ButtonType.accelCruise: math.ceil,
  ButtonType.decelCruise: math.floor,
}
CRUISE_INTERVAL_SIGN = {
  ButtonType.accelCruise: +1,
  ButtonType.decelCruise: -1,
}


class VCruiseHelper(VCruiseHelperSP):
  def __init__(self, CP, CP_SP):
    VCruiseHelperSP.__init__(self, CP, CP_SP)
    self.CP = CP
    self.v_cruise_kph = V_CRUISE_UNSET
    self.v_cruise_cluster_kph = V_CRUISE_UNSET
    self.v_cruise_kph_last = 0
    self.button_timers = {ButtonType.decelCruise: 0, ButtonType.accelCruise: 0}
    self.button_change_states = {btn: {"standstill": False, "enabled": False} for btn in self.button_timers}
    # BAIC's physical SET rocker and OEM cluster use one 5 km/h set-speed
    # contract. Direct longitudinal control must keep that contract instead of
    # combining sunnypilot's generic 1/5 km/h non-PCM helper with the MRR's
    # separate 5 km/h state machine.
    self.baic_oem_cruise_steps = CP.brand == "baic" and CP.openpilotLongitudinalControl
    self.baic_brake_resume: tuple[float, float] | None = None
    self.baic_resume_held = False
    self.baic_resume_released = False

  @property
  def v_cruise_initialized(self):
    return self.v_cruise_kph != V_CRUISE_UNSET

  def update_v_cruise(self, CS, enabled, is_metric, *, long_active=False):
    self.v_cruise_kph_last = self.v_cruise_kph

    self.get_minimum_set_speed(is_metric)
    if self.baic_oem_cruise_steps:
      self.v_cruise_min = BAIC_CRUISE_MIN
      self._update_baic_brake_resume(CS, enabled, long_active)

    _enabled = self.update_enabled_state(CS, enabled)

    if CS.cruiseState.available:
      if not self.CP.pcmCruise or (not self.CP_SP.pcmCruiseSpeed and _enabled):
        # if stock cruise is completely disabled, then we can use our own set speed logic
        self._update_v_cruise_non_pcm(CS, _enabled, is_metric)
        self.update_speed_limit_assist_v_cruise_non_pcm()
        self.v_cruise_cluster_kph = self.v_cruise_kph
      else:
        self.v_cruise_kph = CS.cruiseState.speed * CV.MS_TO_KPH
        self.v_cruise_cluster_kph = CS.cruiseState.speedCluster * CV.MS_TO_KPH
        if CS.cruiseState.speed == 0:
          self.v_cruise_kph = V_CRUISE_UNSET
          self.v_cruise_cluster_kph = V_CRUISE_UNSET
        elif CS.cruiseState.speed == -1:
          self.v_cruise_kph = -1
          self.v_cruise_cluster_kph = -1
    else:
      self.v_cruise_kph = V_CRUISE_UNSET
      self.v_cruise_cluster_kph = V_CRUISE_UNSET

    if not self.CP.pcmCruise or not self.CP_SP.pcmCruiseSpeed:
      self.update_button_timers(CS, enabled)

  def _update_baic_brake_resume(self, CS, enabled: bool, long_active: bool) -> None:
    oem_speed_kph = CS.cruiseState.speed * CV.MS_TO_KPH
    cancelled = any(b.pressed and b.type in (ButtonType.cancel, ButtonType.cancelFull) for b in CS.buttonEvents)
    if (not CS.canValid or str(CS.gearShifter) != "drive" or not CS.cruiseState.available or CS.accFaulted or cancelled or
        not V_CRUISE_MIN <= oem_speed_kph <= V_CRUISE_MAX):
      self.baic_brake_resume = None
      self.baic_resume_held = self.baic_resume_released = False
      return

    # X7 can update its OEM set speed on RES/+ press, before the release that
    # enables Sunnypilot. Keep the saved target through this one gesture.
    resume_held = not CS.brakePressed and self.baic_resume_held
    resume_pressed = (self.baic_brake_resume is not None and not enabled and not CS.brakePressed and
                      any(b.type == ButtonType.accelCruise and b.pressed for b in CS.buttonEvents))
    resume_released = resume_held and any(b.type == ButtonType.accelCruise and not b.pressed for b in CS.buttonEvents)
    resume_enabling = enabled and not CS.brakePressed and self.baic_resume_released
    self.baic_resume_held = (resume_held or resume_pressed) and not resume_released
    self.baic_resume_released = resume_released or resume_enabling
    if enabled and long_active and CS.brakePressed and BAIC_CRUISE_MIN <= self.v_cruise_kph <= V_CRUISE_MAX:
      self.baic_brake_resume = self.v_cruise_kph, oem_speed_kph
    elif (self.baic_brake_resume is not None and abs(oem_speed_kph - self.baic_brake_resume[1]) >= 0.5 and
          not (resume_pressed or resume_held or resume_enabling)):
      self.baic_brake_resume = None

  def _update_v_cruise_non_pcm(self, CS, enabled, is_metric):
    # handle button presses. TODO: this should be in state_control, but a decelCruise press
    # would have the effect of both enabling and changing speed is checked after the state transition
    if not enabled:
      return

    long_press = False
    button_type = None

    v_cruise_delta = 5. if self.baic_oem_cruise_steps else (1. if is_metric else IMPERIAL_INCREMENT)

    for b in CS.buttonEvents:
      if b.type.raw in self.button_timers and not b.pressed:
        if self.button_timers[b.type.raw] > CRUISE_LONG_PRESS:
          return  # end long press
        button_type = b.type.raw
        break
    else:
      for k, timer in self.button_timers.items():
        if timer and timer % CRUISE_LONG_PRESS == 0:
          button_type = k
          long_press = True
          break

    if button_type is None:
      return

    # Don't adjust speed when pressing resume to exit standstill
    cruise_standstill = self.button_change_states[button_type]["standstill"] or CS.cruiseState.standstill
    if button_type == ButtonType.accelCruise and cruise_standstill:
      return

    # Don't adjust speed if we've enabled since the button was depressed (some ports enable on rising edge)
    if not self.button_change_states[button_type]["enabled"]:
      return

    # Speed Limit Assist for Non PCM long cars.
    # True: Disallow set speed changes when user confirmed the target set speed during preActive state
    # False: Allow set speed changes as SLA is not requesting user confirmation
    if self.update_speed_limit_assist_pre_active_confirmed(button_type):
      return

    # A held BAIC rocker repeats the same OEM 5 km/h step; it must not apply
    # sunnypilot's generic long-press multiplier on top of that step.
    if not self.baic_oem_cruise_steps:
      long_press, v_cruise_delta = VCruiseHelperSP.update_v_cruise_delta(self, long_press, v_cruise_delta)
    if long_press and self.v_cruise_kph % v_cruise_delta != 0:  # partial interval
      self.v_cruise_kph = CRUISE_NEAREST_FUNC[button_type](self.v_cruise_kph / v_cruise_delta) * v_cruise_delta
    else:
      self.v_cruise_kph += v_cruise_delta * CRUISE_INTERVAL_SIGN[button_type]

    # If set is pressed while overriding, clip cruise speed to minimum of vEgo
    if CS.gasPressed and button_type in (ButtonType.decelCruise, ButtonType.setCruise):
      self.v_cruise_kph = max(self.v_cruise_kph, CS.vEgo * CV.MS_TO_KPH)

    self.v_cruise_kph = np.clip(round(self.v_cruise_kph, 1), self.v_cruise_min, V_CRUISE_MAX)

  def update_button_timers(self, CS, enabled):
    # increment timer for buttons still pressed
    for k in self.button_timers:
      if self.button_timers[k] > 0:
        self.button_timers[k] += 1

    for b in CS.buttonEvents:
      if b.type.raw in self.button_timers:
        # Start/end timer and store current state on change of button pressed
        self.button_timers[b.type.raw] = 1 if b.pressed else 0
        self.button_change_states[b.type.raw] = {"standstill": CS.cruiseState.standstill, "enabled": enabled}

  def initialize_v_cruise(self, CS, initial_speed: int) -> None:
    # initializing is handled by the PCM
    if self.CP.pcmCruise:
      return

    if self.baic_oem_cruise_steps:
      # A deliberate MAIN or RES/+ release can resume a healthy brake-paused
      # session. A new session still starts from the OEM target or fallback.
      oem_speed_kph = CS.cruiseState.speed * CV.MS_TO_KPH
      paused = self.baic_brake_resume
      resume_released = self.baic_resume_released and any(b.type == ButtonType.accelCruise and not b.pressed for b in CS.buttonEvents)
      self.baic_brake_resume = None
      self.baic_resume_held = self.baic_resume_released = False
      if (paused is not None and CS.canValid and CS.cruiseState.available and not CS.brakePressed and
          not CS.accFaulted and str(CS.gearShifter) == "drive" and
          (resume_released or (abs(oem_speed_kph - paused[1]) < 0.5 and
                               any(b.type == ButtonType.mainCruise and not b.pressed for b in CS.buttonEvents)))):
        seed_kph = paused[0]
      else:
        seed_kph = (oem_speed_kph if V_CRUISE_MIN <= oem_speed_kph <= V_CRUISE_MAX else
                    max(CS.vEgo * CV.MS_TO_KPH, initial_speed))
      self.v_cruise_kph = float(np.clip(round(seed_kph / 5.0) * 5.0, BAIC_CRUISE_MIN, V_CRUISE_MAX))
      self.v_cruise_cluster_kph = self.v_cruise_kph
      return

    if any(b.type in (ButtonType.accelCruise, ButtonType.resumeCruise) for b in CS.buttonEvents) and self.v_cruise_initialized:
      self.v_cruise_kph = self.v_cruise_kph_last
    else:
      self.v_cruise_kph = int(round(np.clip(max(CS.vEgo * CV.MS_TO_KPH, initial_speed), V_CRUISE_INITIAL, V_CRUISE_MAX)))

    self.v_cruise_cluster_kph = self.v_cruise_kph
