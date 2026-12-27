// OdometryWatchdog (odometry_watchdog.h).
#include <cstdio>

#include "tiltrotor_stsmc_landing/common/odometry_watchdog.h"

static int failures = 0;
static void check(bool ok, const char *what) {
  std::printf("%s  %s\n", ok ? "ok  " : "FAIL", what);
  failures += !ok;
}

int main() {
  px4_offboard::OdometryWatchdog off, w(0.25);
  off.received(0.0);
  check(!off.lost(100.0) && !off.requestPosition(100.0), "off by default");
  check(!w.lost(100.0), "never lost before the first odometry");
  w.received(1.0);
  check(!w.lost(1.24) && w.lost(1.26), "lost after the timeout");
  int n = 0;
  for (int i = 0; i < 300; ++i) { n += w.requestPosition(1.26 + 0.01 * i); }
  check(n == 3, "Position asked three times in 3 s, no more");
  w.received(5.0);
  check(!w.lost(5.1) && !w.requestPosition(5.1), "a new odometry ends the loss");
  check(w.requestPosition(5.3), "the next loss asks again");
  return failures;
}
