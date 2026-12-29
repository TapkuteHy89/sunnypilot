import math

from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import STOP_DISTANCE


RELEASE_CONFIRM_NS = 300_000_000
RELEASE_MAX_FRAME_GAP_NS = 150_000_000
CAMERA_STOP_CONFIRM_NS = 150_000_000
CAMERA_STOP_MAX_EGO_SPEED = 1.0  # m/s, the BAIC low-speed stopping transition.
CAMERA_STOP_FORECAST = slice(10, 17)  # Approximately 1.0 to 2.5 s on the model time grid.


class BaicCameraStop:
  """Confirm the end of a stop approach using the E2E velocity trajectory."""

  def __init__(self):
    self.first_ns = 0
    self.last_ns = 0
    self.last_rolling_go_ns = 0

  def coast_on_isolated_stop(self, *, rolling, stop, model_ns, speeds, leads):
    # The Mi 8 publishes a raw stop decision alongside a smoothed acceleration.
    # Coast for one model sample only if the near trajectory still grows.
    last_go_ns = self.last_rolling_go_ns
    self.last_rolling_go_ns = model_ns if rolling and not stop else 0
    if not (rolling and stop and last_go_ns and 0 < model_ns - last_go_ns <= RELEASE_MAX_FRAME_GAP_NS // 2):
      return False
    if any(not (lead.dRel > 2 * STOP_DISTANCE and lead.vRel >= 0.0) for lead in leads):
      return False
    forecast = list(speeds)[CAMERA_STOP_FORECAST]
    return (len(forecast) == 7 and all(math.isfinite(v) and v > 0.3 for v in forecast)
            and all(a <= b for a, b in zip(forecast, forecast[1:], strict=False))
            and forecast[-1] > forecast[0])

  def update(self, *, active, v_ego, model_accel, speeds, model_ns):
    forecast = list(speeds)[CAMERA_STOP_FORECAST] if active and 0.3 <= v_ego <= CAMERA_STOP_MAX_EGO_SPEED and model_accel < -0.1 else []
    if model_ns <= 0 or len(forecast) != 7 or not all(abs(speed) <= 0.3 for speed in forecast):
      self.first_ns = self.last_ns = 0
      return False

    if not self.last_ns or not 0 <= model_ns - self.last_ns <= RELEASE_MAX_FRAME_GAP_NS:
      self.first_ns = model_ns
    self.last_ns = model_ns
    return model_ns - self.first_ns >= CAMERA_STOP_CONFIRM_NS


class BaicStandstillRelease:
  """Confirm a launch across fresh model frames while BAIC is holding a stop."""

  def __init__(self):
    self.reset()

  def reset(self):
    self.holding = False
    self.following = False
    self.last_model_ns = 0
    self._clear_confirmation()

  def _clear_confirmation(self):
    self.release_confirmed = False
    self.first_release_ns = 0
    self.first_distance = 0.0
    self.last_distance = 0.0
    self.lead_key = None

  def update(self, *, active, standstill, should_stop, accel, model_ns, has_lead, lead):
    if not active or (not standstill and not should_stop):
      self.reset()
      return should_stop

    if should_stop:
      self.holding = True
      self.following |= has_lead
      self._clear_confirmation()
      return True

    if not self.holding:
      return False

    if not model_ns or model_ns < self.last_model_ns or not math.isfinite(accel) or accel < 0.1:
      self._clear_confirmation()
      return True

    self.following |= has_lead
    if self.following and (lead is None or lead.vLeadK <= 0.3):
      self._clear_confirmation()
      return True

    # Once launch is confirmed, a range-source change alone should not cycle
    # the brakes while a fresh observation still shows a clear, opening gap.
    if self.release_confirmed and self.following:
      if (lead is not None and lead.dRel >= STOP_DISTANCE and lead.vRel > 0.3
          and 0 <= model_ns - self.last_model_ns <= RELEASE_MAX_FRAME_GAP_NS):
        self.last_model_ns = model_ns
        return False
      self._clear_confirmation()

    if model_ns == self.last_model_ns:
      return not self.release_confirmed

    lead_key = (lead.radar, lead.radarTrackId) if lead is not None else None
    distance = lead.dRel if lead is not None else 0.0
    elapsed_ns = model_ns - self.last_model_ns
    if (elapsed_ns > RELEASE_MAX_FRAME_GAP_NS or lead_key != self.lead_key or
        (lead is not None and abs(distance - self.last_distance - lead.vRel * elapsed_ns * 1e-9) > 1.0)):
      self._clear_confirmation()
    if not self.first_release_ns:
      self.first_release_ns = model_ns
      self.first_distance = distance
    self.last_model_ns = model_ns
    self.last_distance = distance
    self.lead_key = lead_key
    self.release_confirmed = self._release_confirmed(model_ns)
    return not self.release_confirmed

  def _release_confirmed(self, model_ns):
    return (self.first_release_ns > 0 and model_ns - self.first_release_ns >= RELEASE_CONFIRM_NS and
            (not self.following or self.last_distance - self.first_distance > 0.1))


def baic_launch_lead(lead):
  # BAIC only has an in-path lateral estimate after association with vision.
  if (all(math.isfinite(value) for value in (lead.dRel, lead.yRel, lead.vRel, lead.vLeadK, lead.modelProb)) and
      lead.modelProb >= 0.85 and lead.dRel > 0.0 and abs(lead.yRel) <= 1.0):
    return lead
  return None


def baic_launch_target(primary, secondary):
  """Use the qualified secondary only when the primary is missing."""
  candidate = primary if primary is not None else secondary
  lead = baic_launch_lead(candidate) if candidate is not None else None
  return primary is not None or lead is not None, lead
