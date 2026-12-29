#include <algorithm>
#include <cassert>
#include <cmath>

#include "system/camerad/sensors/sensor.h"

namespace {

// Xiaomi's S5K3T1 factory module declares a 16x analog ceiling and unity
// digital gain. Samsung's gain code is linear: register = real gain * 32.
constexpr float s5k3t1_analog_gains[] = {
  1.00f, 1.25f, 1.50f, 2.00f, 2.50f, 3.00f, 4.00f,
  5.00f, 6.00f, 8.00f, 10.00f, 12.00f, 14.00f, 16.00f,
};

constexpr uint16_t s5k3t1_analog_gain_codes[] = {
  0x0020, 0x0028, 0x0030, 0x0040, 0x0050, 0x0060, 0x0080,
  0x00A0, 0x00C0, 0x0100, 0x0140, 0x0180, 0x01C0, 0x0200,
};

}  // namespace

S5K3T1::S5K3T1() {
  image_sensor = cereal::FrameData::ImageSensor::UNKNOWN;
  bayer_pattern = CAM_ISP_PATTERN_BAYER_GRGRGR;
  pixel_size_mm = 0.0018f;  // 0.9 um native pixels, 2x2 factory binning
  data_word = true;

  frame_width = 2592;
  frame_height = 1940;
  // The sensor sends 3240 packed bytes per RAW10 row. The Mi 8 downstream
  // VFE-lite cannot frame-write that MIPI format, so CSID unpacks it to one
  // 16-bit word per pixel before IFE/BPS.
  frame_stride = frame_width * 2;
  // Keep BPS on its firmware-supported FULL output. The S5K3T1 RDI path
  // already supplies the full 2592x1940 Bayer frame, and this firmware's BPS
  // topology asserts when acquisition advertises a synthetic REG1-only size.
  // dmonitoringmodeld applies the equivalent 2x warp on the GPU.
  out_scale = 1;
  extra_height = 0;
  frame_offset = 0;

  init_reg_array.assign(std::begin(s5k3t1_global_init), std::end(s5k3t1_global_init));
  init_reg_array.insert(init_reg_array.end(),
                        std::begin(s5k3t1_mode1_2592x1940_30fps),
                        std::end(s5k3t1_mode1_2592x1940_30fps));
  // Preserve Xiaomi's vendor mode table verbatim, then extend its 2040-line
  // frame length by 1.5x. The pixel/readout clocks stay unchanged while the
  // independent cabin stream drops from 30 Hz to 20 Hz.
  init_reg_array.push_back({0x0340, 0x0BF4});
  start_reg_array.assign(std::begin(start_reg_array_s5k3t1), std::end(start_reg_array_s5k3t1));

  probe_reg_addr = 0x0000;
  probe_expected_data = 0x3141;
  bits_per_pixel = 10;
  mipi_format = CAM_FORMAT_MIPI_RAW_10;
  ife_raw_output_format = CAM_FORMAT_PLAIN16_10;
  frame_data_type = 0x2B;
  mclk_frequency = 24000000;
  // 1940 active rows in the factory 30 Hz mode.
  readout_time_ns = 31700000;

  exposure_time_min = 2;
  exposure_time_max = 3040;  // Mi 8 20 Hz FLL 3060 minus the declared 20-line margin
  ev_scale = 1.0f;
  dc_gain_factor = 1.0f;
  dc_gain_min_weight = 1;
  dc_gain_max_weight = 1;
  dc_gain_on_grey = 0.9f;
  dc_gain_off_grey = 1.0f;
  analog_gain_min_idx = 0;
  analog_gain_rec_idx = 0;
  analog_gain_max_idx = std::size(s5k3t1_analog_gains) - 1;
  analog_gain_cost_delta = -1;
  analog_gain_cost_low = 0.4f;
  analog_gain_cost_high = 6.4f;
  for (int i = 0; i <= analog_gain_max_idx; ++i) {
    sensor_analog_gains[i] = s5k3t1_analog_gains[i];
  }
  min_ev = exposure_time_min * sensor_analog_gains[analog_gain_min_idx];
  max_ev = exposure_time_max * sensor_analog_gains[analog_gain_max_idx];
  target_grey_factor = 0.002f;

  black_level = 64;
#include "s5k3t1_ife.inc"
}

std::vector<i2c_random_wr_payload> S5K3T1::getExposureRegisters(int exposure_time, int new_exp_g, bool dc_gain_enabled) const {
  (void)dc_gain_enabled;
  const int gain_idx = std::clamp(new_exp_g, analog_gain_min_idx, analog_gain_max_idx);
  const uint16_t coarse = static_cast<uint16_t>(std::clamp(exposure_time, exposure_time_min, exposure_time_max));
  const uint16_t gain = s5k3t1_analog_gain_codes[gain_idx];
  return {
    {0x0104, 0x0100},
    {0x0202, coarse},
    {0x0204, gain},
    {0x020E, 0x0100}, {0x0210, 0x0100},
    {0x0212, 0x0100}, {0x0214, 0x0100},
    {0x0104, 0x0000},
  };
}

int S5K3T1::getSlaveAddress(int port) const {
  assert(port == 2);
  return 0x5A;
}

float S5K3T1::getExposureScore(float desired_ev, int exp_t, int exp_g_idx, float exp_gain, int gain_idx) const {
  float score = std::abs(desired_ev - (exp_t * exp_gain));
  const float gain_cost = exp_g_idx > analog_gain_rec_idx ? analog_gain_cost_high : analog_gain_cost_low;
  score += std::abs(exp_g_idx - analog_gain_rec_idx) * gain_cost;
  score += ((1 - analog_gain_cost_delta) +
            analog_gain_cost_delta * (exp_g_idx - analog_gain_min_idx) /
              static_cast<float>(analog_gain_max_idx - analog_gain_min_idx)) *
           std::abs(exp_g_idx - gain_idx) * 3.0f;
  return score;
}
