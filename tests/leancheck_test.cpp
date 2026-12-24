#include "StandLeanCheck.h"
#include <cassert>
#include <cmath>
#include <iostream>

int main() {
  airx::StandLeanCheck test;
  assert(!test.record(500, 99, 0));
  const uint32_t start = UINT32_MAX - 2000u;
  test.start(start, 0.3f);
  assert(test.target(start + 999u) == 0);
  assert(test.target(start + 1000u) == 2);
  assert(test.target(start + 2999u) == 2);
  assert(test.target(start + 3000u) == 0);
  for (uint32_t ms = 0; ms <= 7000; ms += 10) {
    const float angle = ms < 1000 ? .3f : ms < 3000 ? 2.3f : ms < 6000 ? -.6f : .1f;
    const bool done = test.record(start + ms, angle, ms == 1200 ? .8f : 1.0f);
    assert(done == (ms == 7000));
  }
  assert(!test.active && test.target(start + 1100u) == 0);
  assert(test.count == 701 && test.finalCount == 101 && test.limitedCount == 1);
  assert(test.initialDeg == .3f && test.peakDeg == 2.3f && test.pastUprightDeg == .6f);
  assert(std::fabs(test.finalErrorSum / test.finalCount - .1f) < .0001f);
  test.start(9000, 0);
  assert(test.finalCount == 0 && test.limitedCount == 0 && test.pastUprightDeg == 0);
  test.active = false;
  assert(test.target(10500) == 0 && !test.record(10500, 2, 1));
  test.start(20000, 0, 8.0f, 1, -1.0f);   // toward V4: body-y axis, negative sign
  assert(test.axis == 1 && test.sign == -1.0f && test.targetDeg == 8.0f && test.target(21500) == 8.0f);
  test.start(30000, 0);                  // defaults stay V1 / 2 deg
  assert(test.axis == 0 && test.sign == 1.0f && test.targetDeg == 2.0f);
  std::cout << "PASS: timing across clock wrap, measured peak, return error, limiter, cancellation and restart\n";
}
