#pragma once

#include <algorithm>
#include <cstdint>
#include <optional>

struct Mi8RoadHighlights {
  float left = 0;
  float right = 0;
};

inline Mi8RoadHighlights measure_mi8_road_highlights(const uint8_t *luma, int width, int height, int stride) {
  // The wide IMX363 frame includes the hood and sky. Meter around the driving
  // horizon, in both halves of the image, using the actual NV12 row stride.
  int bright[2]{};
  int total[2]{};
  for (int y = height * 32 / 100; y < height * 65 / 100; y += 8) {
    for (int x = width / 4; x < width * 3 / 4; x += 8) {
      const int side = x >= width / 2;
      bright[side] += luma[y * stride + x] >= 229;
      ++total[side];
    }
  }
  return {total[0] ? float(bright[0]) / total[0] : 0.f,
          total[1] ? float(bright[1]) / total[1] : 0.f};
}

class Mi8WideExposureRecovery {
public:
  enum class Phase { normal, highlight, saturated };

  float update(uint32_t frame_id, Mi8RoadHighlights highlights, float grey, float target,
               float previous_ev, float unfiltered_ev, float regular_ev) {
    if (!last_frame || frame_id != *last_frame + 1) {
      bright_frames = 0;
      clear_frames = 0;
      highlight_active = false;
    }
    last_frame = frame_id;

    const float shared_highlight = std::min(highlights.left, highlights.right);
    const bool can_dim = grey >= target * .75f && grey < .60f;
    const bool can_prepare = previous_ev >= 4'500.f && can_dim;
    bright_frames = can_prepare && shared_highlight >= .25f ? std::min(bright_frames + 1, 2) : 0;
    clear_frames = shared_highlight < .15f ? std::min(clear_frames + 1, 3) : 0;
    if (bright_frames == 2) highlight_active = true;
    if (clear_frames == 3 || previous_ev < 3'500.f) highlight_active = false;

    phase = Phase::normal;
    float result = regular_ev;
    if (highlight_active && can_dim) {
      phase = Phase::highlight;
      // Lower the brightness target while the horizon remains clipped.
      // Recompute from the median feedback to avoid compounding a fixed cut.
      result = std::min(result, std::max(unfiltered_ev * .82f, previous_ev * .75f));
    }
    // Once the broad ROI itself clips, avoid the three-frame command average
    // delaying the reduction. Bound each step and keep the normal AE floor.
    if (grey >= std::max(.65f, target * 1.65f)) {
      phase = Phase::saturated;
      result = std::min(result, std::max(unfiltered_ev, previous_ev * .65f));
    }
    return result;
  }

  Phase phase = Phase::normal;

private:
  std::optional<uint32_t> last_frame;
  int bright_frames = 0;
  int clear_frames = 0;
  bool highlight_active = false;
};
