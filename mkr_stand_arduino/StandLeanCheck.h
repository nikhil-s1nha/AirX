// One small, timed tracking measurement for an already-running restrained stand.
#pragma once
#include <cmath>
#include <cstdint>

namespace airx {
struct StandLeanCheck {
  bool active = false;
  uint32_t startMs = 0;
  float initialDeg = 0, peakDeg = 0, pastUprightDeg = 0, finalErrorSum = 0;
  unsigned finalCount = 0, limitedCount = 0, count = 0;

  void start(uint32_t now, float leanDeg) {
    *this = StandLeanCheck();
    active = true;
    startMs = now;
    initialDeg = leanDeg;
    peakDeg = -180.0f;
  }
  float target(uint32_t now) const {
    const uint32_t elapsed = now - startMs;
    return active && elapsed >= 1000 && elapsed < 3000 ? 2.0f : 0.0f;
  }
  // Only count successful controller samples. Completion belongs to the MKR clock.
  bool record(uint32_t now, float leanDeg, float allocation) {
    if (!active) return false;
    const uint32_t elapsed = now - startMs;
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
