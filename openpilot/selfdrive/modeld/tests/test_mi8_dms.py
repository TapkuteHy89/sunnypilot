import math

from openpilot.selfdrive.modeld.mi8_dms import (
  should_pre_publish_mi8_dms_frame,
  should_publish_mi8_dms_frame,
  should_run_mi8_dms_frame,
  update_mi8_luma_gain,
)


def test_mi8_scheduler_runs_exactly_5_of_20_frames() -> None:
  selected = [frame_id for frame_id in range(20) if should_run_mi8_dms_frame(frame_id)]
  assert len(selected) == 5
  assert all(frame_id % 4 == 0 for frame_id in selected)


def test_mi8_scheduler_publishes_20_hz_without_extra_inference() -> None:
  inference_frames = {frame_id for frame_id in range(20) if should_run_mi8_dms_frame(frame_id)}
  publish_frames = {frame_id for frame_id in range(20) if should_publish_mi8_dms_frame(frame_id)}
  assert len(publish_frames) == 20
  assert inference_frames <= publish_frames
  assert len(publish_frames - inference_frames) == 15


def test_mi8_scheduler_pre_publishes_cached_result_before_later_inferences() -> None:
  has_cached_output = False
  pre_published = []
  for frame_id in range(20):
    if should_pre_publish_mi8_dms_frame(frame_id, has_cached_output):
      pre_published.append(frame_id)
    if should_run_mi8_dms_frame(frame_id):
      has_cached_output = True
  assert pre_published == [4, 8, 12, 16]


def test_low_light_gain_is_bounded_and_converges() -> None:
  gain = 1.0
  for _ in range(100):
    gain = update_mi8_luma_gain(gain, 100.0, 0.1171875, 0.2557)
  assert 1.99 < gain <= 2.0


def test_gain_returns_quickly_when_light_recovers() -> None:
  gain = update_mi8_luma_gain(2.0, 80.0, 0.2, 0.25)
  assert gain == 1.75
  for _ in range(30):
    gain = update_mi8_luma_gain(gain, 80.0, 0.2, 0.25)
  assert gain == 1.0


def test_invalid_measurements_never_produce_invalid_gain() -> None:
  gain = update_mi8_luma_gain(math.nan, math.nan, math.nan, math.nan)
  assert gain == 1.0
