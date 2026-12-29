"""Mi 8 cabin-camera scheduling and low-light policy."""

import math


MI8_DMS_INPUT_HZ = 20
MI8_DMS_MODEL_HZ = 5
MI8_DMS_OUTPUT_HZ = 20


def should_run_mi8_dms_frame(frame_id: int) -> bool:
  """Run inference on every fourth cabin frame: 5 of every 20 frames."""
  return frame_id % 4 == 0


def should_publish_mi8_dms_frame(frame_id: int) -> bool:
  """Keep the upstream 20 Hz policy cadence, reusing the latest 5 Hz result."""
  return True


def should_pre_publish_mi8_dms_frame(frame_id: int, has_cached_output: bool) -> bool:
  """Publish the cached result before a synchronous inference can block output."""
  return has_cached_output and should_run_mi8_dms_frame(frame_id)


def update_mi8_luma_gain(current_gain: float, exposure_percent: float,
                         measured_grey: float, target_grey: float) -> float:
  """Track a bounded low-light gain without feeding enhanced pixels into AE."""
  if not math.isfinite(current_gain):
    current_gain = 1.0
  desired_gain = 1.0
  values = (current_gain, exposure_percent, measured_grey, target_grey)
  if all(math.isfinite(value) for value in values) and exposure_percent >= 99.0 and 0.01 < measured_grey < target_grey:
    desired_gain = min(max(target_grey / measured_grey, 1.0), 2.0)

  # Ramp up gently to avoid flicker and remove gain faster when light returns.
  alpha = 0.08 if desired_gain > current_gain else 0.25
  gain = current_gain + alpha * (desired_gain - current_gain)
  return 1.0 if abs(gain - 1.0) < 0.005 else min(max(gain, 1.0), 2.0)
