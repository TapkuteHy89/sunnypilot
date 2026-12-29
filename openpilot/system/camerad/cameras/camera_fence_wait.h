#pragma once

#include <cstdint>

struct CameraFenceWait {
  uint64_t token;
  int32_t ife;
  int32_t bps;
  uint64_t deadline;
  bool failed = false;

  static constexpr uint64_t ife_timeout_ns = 100'000'000;
  static constexpr uint64_t bps_timeout_ns = 50'000'000;

  bool acknowledge(uint64_t event_token, int32_t fence, bool success, uint64_t now) {
    if (event_token != token || fence == 0 || (fence != ife && fence != bps)) return false;
    if (fence == ife) {
      ife = 0;
      if (bps != 0) deadline = now + bps_timeout_ns;
    } else {
      bps = 0;
    }
    failed |= !success;
    return true;
  }

  bool complete() const { return failed || (ife == 0 && bps == 0); }
};
