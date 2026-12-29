from openpilot.selfdrive.locationd.input_validity import CameraInputValidityTracker


def test_upstream_behavior_without_grace():
  tracker = CameraInputValidityTracker(0)
  assert not tracker.update(camera_chain_valid=False, other_inputs_valid=True)
  assert tracker.update(camera_chain_valid=True, other_inputs_valid=True)


def test_mi8_transient_camera_chain_dropout_is_tolerated():
  tracker = CameraInputValidityTracker(6)
  assert all(tracker.update(camera_chain_valid=False, other_inputs_valid=True) for _ in range(6))
  assert tracker.invalid_frames == 6
  assert not tracker.update(camera_chain_valid=False, other_inputs_valid=True)


def test_camera_chain_recovery_resets_grace():
  tracker = CameraInputValidityTracker(6)
  for _ in range(6):
    assert tracker.update(camera_chain_valid=False, other_inputs_valid=True)
  assert tracker.update(camera_chain_valid=True, other_inputs_valid=True)
  assert tracker.invalid_frames == 0
  assert tracker.update(camera_chain_valid=False, other_inputs_valid=True)


def test_non_camera_failure_is_never_masked():
  tracker = CameraInputValidityTracker(6)
  assert tracker.update(camera_chain_valid=False, other_inputs_valid=True)
  assert not tracker.update(camera_chain_valid=False, other_inputs_valid=False)
  assert tracker.invalid_frames == 0
