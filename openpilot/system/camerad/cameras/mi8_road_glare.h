#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <optional>

struct Mi8RoadGlareStats {
  float clipped_fraction;
  int shadow_luma;
};

inline Mi8RoadGlareStats measure_mi8_road_glare(const uint8_t *luma, int width, int height, int stride) {
  // Exclude the sky and hood. Meter left/right separately so a broad flare
  // from one oncoming vehicle is visible to AE even when the median is usable.
  // Measure shadow headroom in the lower centre of the same scan.
  std::array<int, 2> clipped{}, count{};
  std::array<int, 32> shadows{};
  int shadow_count = 0;
  for (int y = height * 54 / 100; y < height * 80 / 100; y += 8) {
    for (int x = width / 4; x < width * 3 / 4; x += 8) {
      const uint8_t value = luma[y * stride + x];
      const int side = x >= width / 2;
      clipped[side] += value >= 229;
      ++count[side];
      if (y >= height * 62 / 100 && x >= width / 3 && x < width * 2 / 3 && value < 229) {
        ++shadows[value / 8];
        ++shadow_count;
      }
    }
  }
  const float left = count[0] ? float(clipped[0]) / count[0] : 0.f;
  const float right = count[1] ? float(clipped[1]) / count[1] : 0.f;
  if (shadow_count == 0) return {std::max(left, right), 0};
  int cumulative = 0;
  for (int i = 0; i < static_cast<int>(shadows.size()); ++i) {
    cumulative += shadows[i];
    if (cumulative * 4 >= shadow_count) return {std::max(left, right), i * 8};
  }
  return {std::max(left, right), 0};
}

class Mi8RoadGlareExposure {
public:
  float update(uint32_t frame_id, Mi8RoadGlareStats road, float previous_ev, float feedback_ev, float regular_ev) {
    if (!last_frame || frame_id != *last_frame + 1) {
      bright_frames = 0;
      clear_frames = 0;
      active = false;
    }
    last_frame = frame_id;

    constexpr int shadow_floor = 48;
    if (road.shadow_luma <= shadow_floor) {
      bright_frames = 0;
      clear_frames = 0;
      active = false;
      return regular_ev;
    }
    bright_frames = road.clipped_fraction >= .18f ? std::min(bright_frames + 1, 3) : 0;
    clear_frames = road.clipped_fraction < .10f ? std::min(clear_frames + 1, 4) : 0;
    if (bright_frames == 3) active = true;
    if (clear_frames == 4) active = false;
    if (!active) return regular_ev;

    // NV12 has a nonzero black level. Use shadow headroom to taper the
    // correction down to zero, with a conservative cap for both sensors.
    // This is a lower AE target, with no ratcheting fixed reduction per frame.
    constexpr float black_level = 16.f;
    const float factor = std::max(.82f, (shadow_floor - black_level) / (road.shadow_luma - black_level));
    return std::min(regular_ev, std::max(feedback_ev * factor, previous_ev * factor));
  }

  bool active = false;

private:
  std::optional<uint32_t> last_frame;
  int bright_frames = 0;
  int clear_frames = 0;
};
