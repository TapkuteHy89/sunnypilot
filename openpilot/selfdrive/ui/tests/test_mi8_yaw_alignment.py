import math

import numpy as np

from openpilot.selfdrive.ui.mi8_yaw_alignment import estimate_yaw_from_luma


WIDTH = 1052
HEIGHT = 780
FOCAL_LENGTH = 1300.0


def make_lane_image(vanishing_x: float, include_right: bool = True) -> np.ndarray:
  image = np.full((HEIGHT, WIDTH), 45, dtype=np.uint8)
  vanishing_y = 460.0
  line_y = np.arange(470, 730)
  bottom_y = 700.0

  for bottom_x in ([220.0, 850.0] if include_right else [220.0]):
    line_x = np.rint(vanishing_x + (bottom_x - vanishing_x) *
                     (line_y - vanishing_y) / (bottom_y - vanishing_y)).astype(np.int32)
    for thickness in range(-4, 5):
      image[line_y, np.clip(line_x + thickness, 0, WIDTH - 1)] = 220

  noise = np.random.default_rng(2).integers(-12, 13, image.shape)
  return np.clip(image.astype(np.int16) + noise, 0, 255).astype(np.uint8)


def test_yaw_direction_and_magnitude():
  for offset in (-45.0, 45.0):
    estimate = estimate_yaw_from_luma(make_lane_image(WIDTH / 2 + offset),
                                      focal_length=FOCAL_LENGTH, downsample=2)
    assert estimate is not None
    expected = math.degrees(math.atan2(offset, FOCAL_LENGTH))
    assert math.copysign(1.0, estimate.yaw_deg) == math.copysign(1.0, expected)
    assert abs(estimate.yaw_deg - expected) < 0.35
    assert estimate.confidence >= 0.45


def test_requires_two_road_boundaries():
  estimate = estimate_yaw_from_luma(make_lane_image(WIDTH / 2, include_right=False),
                                    focal_length=FOCAL_LENGTH, downsample=2)
  assert estimate is None
