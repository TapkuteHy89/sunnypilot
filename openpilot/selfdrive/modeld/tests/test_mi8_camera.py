import numpy as np
import pytest

import openpilot.cereal.messaging as messaging
from openpilot.cereal.visionipc import VisionStreamType
from openpilot.selfdrive.modeld.fill_model_msg import fill_pose_msg as fill_pose_msg_current
from openpilot.selfdrive.modeld.mi8_camera import get_live_wide_camera_extrinsics, road_pair_is_fresh, select_road_streams
from openpilot.sunnypilot.modeld_v2.fill_model_msg import fill_pose_msg as fill_pose_msg_v2


class Calibration:
  def __init__(self, wide_from_device_euler):
    self.wideFromDeviceEuler = wide_from_device_euler


def test_mi8_narrow_and_wide_pair():
  streams = [VisionStreamType.VISION_STREAM_NARROW_ROAD, VisionStreamType.VISION_STREAM_WIDE_ROAD]
  main, use_extra, main_wide, mi8_dual = select_road_streams(streams, mi8_hardware=True)
  assert main == VisionStreamType.VISION_STREAM_NARROW_ROAD
  assert use_extra and not main_wide and mi8_dual


def test_current_narrow_and_wide_pair_is_unchanged():
  streams = [VisionStreamType.VISION_STREAM_NARROW_ROAD, VisionStreamType.VISION_STREAM_WIDE_ROAD]
  main, use_extra, main_wide, mi8_dual = select_road_streams(streams, mi8_hardware=False)
  assert main == VisionStreamType.VISION_STREAM_NARROW_ROAD
  assert use_extra and not main_wide and not mi8_dual


def test_wide_only_fallback_is_unchanged():
  main, use_extra, main_wide, mi8_dual = select_road_streams([VisionStreamType.VISION_STREAM_WIDE_ROAD], mi8_hardware=True)
  assert main == VisionStreamType.VISION_STREAM_WIDE_ROAD
  assert not use_extra and main_wide and not mi8_dual


def test_recent_queued_pair_from_route_1e8_can_reach_inference():
  main_sof = 745_020_000_000 - 25_000_000
  wide_sof = 745_010_000_000 - 15_000_000
  assert road_pair_is_fresh(main_sof, wide_sof, 745_071_000_000)
  assert not road_pair_is_fresh(main_sof, wide_sof, main_sof + 100_000_001)


def test_queued_frame_30258_from_route_1ff():
  # Next inference began around 1557.976 s, after both 30258 and 30259 arrived.
  main_sof = 1_557_884_599_493
  wide_sof = 1_557_884_700_583
  assert road_pair_is_fresh(main_sof, wide_sof, 1_557_976_100_000)
  assert not road_pair_is_fresh(main_sof, wide_sof, main_sof + 100_000_001)


def test_road_pair_rejects_missing_and_future_timestamps():
  assert not road_pair_is_fresh(0, 950_000_000, 1_000_000_000)
  assert not road_pair_is_fresh(1_000_000_001, 950_000_000, 1_000_000_000)


def test_live_wide_camera_extrinsics_validation():
  values = [0.01, -0.02, 0.03]
  np.testing.assert_allclose(get_live_wide_camera_extrinsics(Calibration(values)), values)
  assert get_live_wide_camera_extrinsics(Calibration([])) is None
  assert get_live_wide_camera_extrinsics(Calibration([0.0, 0.0, np.nan])) is None
  assert get_live_wide_camera_extrinsics(Calibration([0.0, 0.0, np.radians(5.1)])) is None


@pytest.mark.parametrize("fill_pose_msg", [fill_pose_msg_current, fill_pose_msg_v2])
def test_camera_odometry_publishes_model_wide_calibration(fill_pose_msg):
  model_calibration = np.radians([-0.1, 0.2, 0.15])
  outputs = {
    'pose': np.zeros((1, 6)),
    'pose_stds': np.ones((1, 6)),
    'wide_from_device_euler': model_calibration.reshape(1, 3),
    'wide_from_device_euler_stds': np.ones((1, 3)),
    'road_transform': np.zeros((1, 6)),
    'road_transform_stds': np.ones((1, 6)),
  }

  msg = messaging.new_message('cameraOdometry')
  fill_pose_msg(msg, outputs, 1, 0, 2, True)
  np.testing.assert_allclose(msg.cameraOdometry.wideFromDeviceEuler, model_calibration)
