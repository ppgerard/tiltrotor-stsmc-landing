// Offline checks for the touchdown evidence (landing/contact_detector.h).
//
//   ./contact_detector_test
//
// Returns non-zero if any check fails, so it can be a build test.

#include "tiltrotor_stsmc_landing/landing/contact_detector.h"

#include <cmath>
#include <cstdio>
#include <string>

namespace {

int g_failures = 0;

void check(bool condition, const std::string &name, const std::string &detail = "") {
  std::printf("%-6s %-60s %s\n", condition ? "ok" : "FAIL", name.c_str(), detail.c_str());
  if (!condition) {
    ++g_failures;
  }
}

constexpr double kDt = 0.01;

// Vehicle resting on the pad at 0.105 m, reference sinking 0.3 m below it.
int cyclesToContact(landing::ContactDetector &d, bool airborne, int max_cycles = 500) {
  for (int k = 1; k <= max_cycles; ++k) {
    d.observeVerticalSpeed(0.0);
    if (d.update(airborne, 0.105, -0.2, 0.105, kDt)) {
      return k;
    }
  }
  return -1;
}

}  // namespace

int main() {
  std::printf("\n=== contact detector ===\n\n");

  {
    landing::ContactDetector d;
    check(cyclesToContact(d, false) < 0, "never declares contact before the vehicle has flown");
  }
  {
    landing::ContactDetector d;
    const int k = cyclesToContact(d, true);
    check(k == static_cast<int>(std::round(landing::ContactDetector::kHoldTime / kDt)),
          "declares contact after exactly the hold time", std::to_string(k) + " cycles");
    check(d.notFollowing() && d.descentStopped() && d.nearPad(), "all three conditions reported");
  }
  {
    // Each condition alone is not enough.
    landing::ContactDetector d;
    bool any = false;
    for (int k = 0; k < 300; ++k) {
      d.observeVerticalSpeed(0.0);
      any |= d.update(true, 0.105, 0.0, 0.105, kDt);   // reference not below the vehicle
      any |= d.update(true, 0.105, -0.2, 0.5, kDt);    // estimate far above the pad
    }
    check(!any, "no contact while the reference follows or the estimate is high");
  }
  {
    // Still descending: the filtered vertical speed stays above the stall band.
    landing::ContactDetector d;
    bool any = false;
    for (int k = 0; k < 300; ++k) {
      d.observeVerticalSpeed(-0.4);
      any |= d.update(true, 0.105, -0.2, 0.105, kDt);
    }
    check(!any && !d.descentStopped(), "no contact while still descending at 0.4 m/s");
  }
  {
    // Isolated outliers do not restart the evidence: it integrates up and down.
    landing::ContactDetector d;
    int k = 0;
    bool held = false;
    for (; k < 500 && !held; ++k) {
      const bool outlier = (k % 10) == 0;
      d.observeVerticalSpeed(0.0);
      held = d.update(true, 0.105, outlier ? 0.2 : -0.2, 0.105, kDt);
    }
    check(held, "tolerates isolated outliers (one in ten)", std::to_string(k) + " cycles");
  }
  {
    // reset() clears the accumulated evidence.
    landing::ContactDetector d;
    for (int k = 0; k < 60; ++k) {
      d.observeVerticalSpeed(0.0);
      d.update(true, 0.105, -0.2, 0.105, kDt);
    }
    d.reset();
    const int k = cyclesToContact(d, true);
    check(k == 70, "reset() restarts the hold time", std::to_string(k) + " cycles");
  }

  std::printf("\n%d failure(s)\n\n", g_failures);
  return g_failures == 0 ? 0 : 1;
}
