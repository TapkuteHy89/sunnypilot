class CameraInputValidityTracker:
  """Keep pose validity through a short camera-chain dropout without consuming invalid data."""

  def __init__(self, grace_frames: int):
    self.grace_frames = grace_frames
    self.invalid_frames = 0

  def update(self, camera_chain_valid: bool, other_inputs_valid: bool) -> bool:
    if not other_inputs_valid:
      self.invalid_frames = 0
      return False
    if camera_chain_valid:
      self.invalid_frames = 0
      return True

    self.invalid_frames += 1
    return self.invalid_frames <= self.grace_frames
