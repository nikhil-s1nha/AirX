// One small, timed tracking measurement for an already-running restrained stand.
#pragma once
#include <cmath>
#include <cstdint>

namespace airx {
struct StandLeanCheck {
  bool active = false;
  uint32_t startMs = 0;
  float initialDeg = 0, peakDeg = 0, pastUprightDeg = 0, finalErrorSum = 0, targetDeg = 2.0f;
  int axis = 0;          // 0: lean along body x (V1/V3), 1: along body y (V2/V4)
  float sign = 1.0f;     // +1 toward V1/V2, -1 toward V3/V4
  unsigned finalCount = 0, limitedCount = 0, count = 0;

  // leanDeg is the current lean measured toward the test direction (positive = toward the target).
  void start(uint32_t now, float leanDeg, float lean = 2.0f, int axisIn = 0, float signIn = 1.0f) {
    *this = StandLeanCheck();
    active = true;
    startMs = now;
    initialDeg = leanDeg;
    peakDeg = -180.0f;
    targetDeg = lean;
    axis = axisIn;
    sign = signIn;
  }
  // The loop's cached `now` can be a few ms older than the millis() that started the test.
  // Clamp that to 0 instead of letting the unsigned subtraction wrap and end the test at once.
  uint32_t elapsedMs(uint32_t now) const {
    const int32_t d = (int32_t)(now - startMs);
    return d < 0 ? 0 : (uint32_t)d;
  }
  float target(uint32_t now) const {
    const uint32_t elapsed = elapsedMs(now);
    return active && elapsed >= 1000 && elapsed < 3000 ? targetDeg : 0.0f;
  }
  // Only count successful controller samples. Completion belongs to the MKR clock.
  bool record(uint32_t now, float leanDeg, float allocation) {
    if (!active) return false;
    const uint32_t elapsed = elapsedMs(now);
    if (elapsed >= 1000 && elapsed < 3000 && leanDeg > peakDeg) peakDeg = leanDeg;
    if (elapsed >= 3000 && -leanDeg > pastUprightDeg) pastUprightDeg = -leanDeg;
    if (elapsed >= 6000) {
      finalErrorSum += std::fabs(leanDeg);
      ++finalCount;
    }
    if (allocation < 0.999f) ++limitedCount;
    ++count;
    if (elapsed < 7000) return false;
    active = false;
    return true;
  }
};
}
