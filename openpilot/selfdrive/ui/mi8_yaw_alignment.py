from dataclasses import dataclass
import math

import numpy as np


MIN_GEOMETRY_CONFIDENCE = 0.63


@dataclass(frozen=True)
class YawAlignmentEstimate:
  yaw_deg: float
  confidence: float
  vanishing_point: tuple[float, float]
  left_line: tuple[float, float]
  right_line: tuple[float, float]


def _strong_edges(image: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
  image_i16 = image.astype(np.int16, copy=False)
  gx = np.zeros_like(image_i16)
  gy = np.zeros_like(image_i16)
  gx[:, 1:-1] = image_i16[:, 2:] - image_i16[:, :-2]
  gy[1:-1, :] = image_i16[2:, :] - image_i16[:-2, :]
  magnitude = np.abs(gx) + np.abs(gy)

  height, width = image.shape
  y_min = int(height * 0.50)
  y_max = int(height * 0.93)
  roi = magnitude[y_min:y_max]
  if roi.size == 0:
    return (np.array([]),) * 4

  threshold = max(28.0, float(np.percentile(roi, 91.5)))
  ys, xs = np.nonzero((magnitude >= threshold) &
                      (np.indices(magnitude.shape)[0] >= y_min) &
                      (np.indices(magnitude.shape)[0] < y_max))
  if len(xs) == 0:
    return (np.array([]),) * 4

  strengths = magnitude[ys, xs].astype(np.float32)
  # Bound the Hough work on high-detail scenes while retaining the strongest edges.
  if len(xs) > 14000:
    keep = np.argpartition(strengths, -14000)[-14000:]
    xs, ys, strengths = xs[keep], ys[keep], strengths[keep]
  return xs.astype(np.float32), ys.astype(np.float32), strengths, np.stack((gx[ys, xs], gy[ys, xs])).astype(np.float32)


def _find_line(xs: np.ndarray, ys: np.ndarray, strengths: np.ndarray, gradients: np.ndarray,
               width: int, height: int, side: str) -> tuple[tuple[float, float], float] | None:
  center_x = width / 2.0
  y_bottom = height * 0.90
  y_horizon = height * 0.57
  slopes = np.linspace(-2.8, -0.22, 105) if side == "left" else np.linspace(0.22, 2.8, 105)

  best_score = 0.0
  best_line: tuple[float, float] | None = None
  bin_offset = int(width * 4)
  bin_count = int(width * 8 + 1)

  gx, gy = gradients
  gradient_norm = np.hypot(gx, gy) + 1e-3
  for slope in slopes:
    x_bottom = xs - slope * ys + slope * y_bottom
    x_horizon = xs - slope * ys + slope * y_horizon
    if side == "left":
      position_ok = ((x_bottom > -0.05 * width) & (x_bottom < center_x - 0.07 * width) &
                     (x_horizon > 0.15 * width) & (x_horizon < 0.85 * width))
    else:
      position_ok = ((x_bottom > center_x + 0.07 * width) & (x_bottom < 1.05 * width) &
                     (x_horizon > 0.15 * width) & (x_horizon < 0.85 * width))

    # The image gradient of a line x=a*y+b follows its normal (1, -a).
    orientation = np.abs(gx - slope * gy) / (gradient_norm * math.sqrt(1.0 + slope * slope))
    use = position_ok & (orientation > 0.55)
    if np.count_nonzero(use) < 30:
      continue

    intercept_bins = np.rint(xs[use] - slope * ys[use]).astype(np.int32) + bin_offset
    valid = (intercept_bins >= 0) & (intercept_bins < bin_count)
    if not np.any(valid):
      continue
    weights = strengths[use][valid] * orientation[use][valid]
    histogram = np.bincount(intercept_bins[valid], weights=weights, minlength=bin_count)
    peak = int(np.argmax(histogram))
    score = float(histogram[peak])
    if score > best_score:
      best_score = score
      best_line = (float(slope), float(peak - bin_offset))

  if best_line is None:
    return None

  slope, intercept = best_line
  near = np.abs(xs - (slope * ys + intercept)) <= 2.5
  if np.count_nonzero(near) < 35:
    return None

  line_ys = ys[near]
  line_xs = xs[near]
  line_weights = strengths[near]
  vertical_span = float(np.ptp(line_ys))
  occupied_rows = len(np.unique((line_ys / 4).astype(np.int32)))
  if vertical_span < height * 0.22 or occupied_rows < 18:
    return None

  design = np.column_stack((line_ys, np.ones_like(line_ys)))
  root_weight = np.sqrt(line_weights / max(float(np.max(line_weights)), 1.0))
  refined, *_ = np.linalg.lstsq(design * root_weight[:, None], line_xs * root_weight, rcond=None)
  coverage = min(1.0, vertical_span / (height * 0.38))
  strength_score = min(1.0, best_score / 9000.0)
  return (float(refined[0]), float(refined[1])), 0.55 * coverage + 0.45 * strength_score


def estimate_yaw_from_luma(luma: np.ndarray, focal_length: float = 2600.0,
                           downsample: int = 4) -> YawAlignmentEstimate | None:
  """Estimate stationary camera yaw from two straight, converging road boundaries.

  Negative yaw means the road vanishing point is left of the optical center and
  the camera must be rotated left. Positive yaw means rotate the camera right.
  The caller must only present the result when the vehicle is aligned with a
  straight lane and both boundary fits pass the geometry checks below.
  """
  if luma.ndim != 2 or min(luma.shape) < 200 or downsample < 1:
    return None

  reduced = luma[::downsample, ::downsample]
  height, width = reduced.shape
  xs, ys, strengths, gradients = _strong_edges(reduced)
  if len(xs) < 100:
    return None

  left = _find_line(xs, ys, strengths, gradients, width, height, "left")
  right = _find_line(xs, ys, strengths, gradients, width, height, "right")
  if left is None or right is None:
    return None

  (left_slope, left_intercept), left_confidence = left
  (right_slope, right_intercept), right_confidence = right
  slope_delta = left_slope - right_slope
  if abs(slope_delta) < 0.35:
    return None

  vp_y = (right_intercept - left_intercept) / slope_delta
  vp_x = left_slope * vp_y + left_intercept
  y_bottom = height * 0.90
  left_bottom = left_slope * y_bottom + left_intercept
  right_bottom = right_slope * y_bottom + right_intercept
  lane_width = right_bottom - left_bottom

  if not (0.43 * height <= vp_y <= 0.72 * height):
    return None
  if not (0.12 * width <= vp_x <= 0.88 * width):
    return None
  if not (0.24 * width <= lane_width <= 0.95 * width):
    return None

  optical_center = width / 2.0
  focal_reduced = focal_length / downsample
  yaw_deg = math.degrees(math.atan2(vp_x - optical_center, focal_reduced))
  confidence = min(left_confidence, right_confidence)
  if confidence < MIN_GEOMETRY_CONFIDENCE:
    return None
  return YawAlignmentEstimate(
    yaw_deg=yaw_deg,
    confidence=confidence,
    vanishing_point=(vp_x * downsample, vp_y * downsample),
    left_line=(left_slope, left_intercept * downsample),
    right_line=(right_slope, right_intercept * downsample),
  )
