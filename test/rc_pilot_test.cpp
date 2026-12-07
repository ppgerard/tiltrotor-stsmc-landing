// Offline checks for the RC pilot mode's stick-to-reference mapping (rc_pilot.h).
//
// What a pilot relies on, each checked here at a desk:
//   - centred sticks (inside the deadzone) hold: no drift of the reference;
//   - deadzone and expo follow PX4's expo_deadzone formula;
//   - forward stick moves along the reference heading, right stick to its right;
//   - the yaw stick turns clockwise for +, at the configured rate;
//   - every limit holds (speed, up/down, acceleration, yaw rate);
//   - stale or invalid sticks are centred, and the reference stops within the limits;
//   - the reference never leaves the cylinder and the altitude band;
//   - engagement is a no-op (the reference starts on the vehicle).
//
//   ./rc_pilot_test        runs everything, prints a table; non-zero on failure.

#include "tiltrotor_stsmc_landing/trajectories/rc_pilot.h"

#include <cmath>
#include <cstdio>
#include <string>

namespace {

using rc_pilot::Config;
using rc_pilot::RcPilot;
using rc_pilot::Sticks;

int g_failures = 0;
constexpr double kDt = 0.01;  // the project's single 100 Hz control period

void check(bool condition, const std::string &name, const std::string &detail) {
  std::printf("%-6s %-58s %s\n", condition ? "ok" : "FAIL", name.c_str(), detail.c_str());
  if (!condition) {
    ++g_failures;
  }
}

std::string fmt(const char *f, double a, double b = 0.0, double c = 0.0) {
  char buf[160];
  std::snprintf(buf, sizeof(buf), f, a, b, c);
  return buf;
}

Sticks live(double roll, double pitch, double yaw, double throttle) {
  Sticks s;
  s.roll = roll;
  s.pitch = pitch;
  s.yaw = yaw;
  s.throttle = throttle;
  s.valid = true;
  s.age_seconds = 0.02;
  return s;
}

// Runs n steps and returns the largest speed, acceleration and yaw rate seen.
struct Peaks {
  double vxy = 0.0, vup = 0.0, vdown = 0.0, axy = 0.0, az = 0.0, yaw_rate = 0.0;
};
Peaks run(RcPilot &p, const Sticks &s, int n) {
  Peaks k;
  for (int i = 0; i < n; ++i) {
    p.step(s, kDt);
    k.vxy = std::max(k.vxy, p.velocity().head<2>().norm());
    k.vup = std::max(k.vup, p.velocity()(2));
    k.vdown = std::max(k.vdown, -p.velocity()(2));
    k.axy = std::max(k.axy, p.acceleration().head<2>().norm());
    k.az = std::max(k.az, std::abs(p.acceleration()(2)));
    k.yaw_rate = std::max(k.yaw_rate, std::abs(p.yawRate()));
  }
  return k;
}

void testExpoDeadzone() {
  using rc_pilot::expoDeadzone;
  check(expoDeadzone(0.09, 0.1, 0.6) == 0.0, "inside the deadzone is zero", "");
  check(std::abs(expoDeadzone(1.0, 0.1, 0.6) - 1.0) < 1e-12, "full stick is one", "");
  check(std::abs(expoDeadzone(-1.0, 0.1, 0.6) + 1.0) < 1e-12, "full negative stick is minus one", "");
  // PX4: d = (0.55 - 0.1) / 0.9 = 0.5; expo = 0.4 * 0.5 + 0.6 * 0.125 = 0.275
  const double v = expoDeadzone(0.55, 0.1, 0.6);
  check(std::abs(v - 0.275) < 1e-12, "PX4 formula at half travel", fmt("%.4f (PX4 0.2750)", v));
  check(expoDeadzone(1.7, 0.1, 0.6) == 1.0, "out-of-range input clamped", "");
}

void testEngageIsNoOp() {
  RcPilot p{Config{}};
  const Eigen::Vector3d p0(3.0, -2.0, 2.5);
  p.engage(p0, Eigen::Vector3d::Zero(), 0.7);
  p.step(live(0.0, 0.0, 0.0, 0.0), kDt);
  check((p.position() - p0).norm() < 1e-12 && std::abs(p.yaw() - 0.7) < 1e-12,
        "engagement latches the vehicle (no step)", "");
}

void testCentredHolds() {
  RcPilot p{Config{}};
  const Eigen::Vector3d p0(0.0, 0.0, 2.0);
  p.engage(p0, Eigen::Vector3d::Zero(), 0.3);
  run(p, live(0.05, -0.08, 0.09, 0.07), 6000);  // 60 s of sticks resting inside the deadzone
  check((p.position() - p0).norm() < 1e-12 && std::abs(p.yaw() - 0.3) < 1e-12,
        "sticks inside the deadzone hold for 60 s", fmt("drift %.2e m", (p.position() - p0).norm()));
}

void testFrames() {
  // Heading 90 deg ENU = nose North: forward stick goes +y, right stick goes +x (East).
  RcPilot p{Config{}};
  p.engage(Eigen::Vector3d(0, 0, 2), Eigen::Vector3d::Zero(), M_PI / 2.0);
  run(p, live(0.0, 1.0, 0.0, 0.0), 300);
  const Eigen::Vector3d v = p.velocity();
  check(v(1) > 1.9 && std::abs(v(0)) < 1e-6, "forward stick at heading 90 deg goes North (+y)",
        fmt("v = (%.3f, %.3f)", v(0), v(1)));
  RcPilot q{Config{}};
  q.engage(Eigen::Vector3d(0, 0, 2), Eigen::Vector3d::Zero(), M_PI / 2.0);
  run(q, live(1.0, 0.0, 0.0, 0.0), 300);
  check(q.velocity()(0) > 1.9 && std::abs(q.velocity()(1)) < 1e-6,
        "right stick at heading 90 deg goes East (+x)", fmt("v = (%.3f, %.3f)", q.velocity()(0), q.velocity()(1)));
  // Full clockwise for 2 s, then centred: the rate ramps at 30 deg/s^2 to 45 deg/s and back, -90 deg in all.
  RcPilot y{Config{}};
  y.engage(Eigen::Vector3d(0, 0, 2), Eigen::Vector3d::Zero(), 0.0);
  double rate_prev = 0.0, yaw_acc = 0.0, rate_min = 0.0;
  for (int i = 0; i < 400; ++i) {
    y.step(live(0.0, 0.0, i < 200 ? 1.0 : 0.0, 0.0), kDt);
    yaw_acc = std::max(yaw_acc, std::abs(y.yawRate() - rate_prev) / kDt);
    rate_min = std::min(rate_min, y.yawRate());
    rate_prev = y.yawRate();
  }
  check(std::abs(y.yaw() + M_PI / 2.0) < 1e-6, "full clockwise 2 s then centred turns -90 deg (ENU)",
        fmt("%.2f deg", y.yaw() * 180.0 / M_PI));
  check(std::abs(rate_min + 45.0 * M_PI / 180.0) < 1e-9 && yaw_acc <= 30.0 * M_PI / 180.0 + 1e-9,
        "yaw rate reaches 45 deg/s, ramping at <= 30 deg/s^2",
        fmt("%.1f deg/s, %.1f deg/s^2", rate_min * 180.0 / M_PI, yaw_acc * 180.0 / M_PI));
}

void testLimits() {
  const Config c;
  RcPilot p{c};
  p.engage(Eigen::Vector3d(0, 0, 5), Eigen::Vector3d::Zero(), 0.0);
  Peaks k = run(p, live(1.0, 1.0, 1.0, 1.0), 400);  // full diagonal, climb, yaw
  Peaks d = run(p, live(-1.0, -1.0, -1.0, -1.0), 400);  // full reverse and descent
  const double tol = 1e-9;
  check(std::max(k.vxy, d.vxy) <= c.max_velocity_xy + tol, "horizontal speed <= 2.0 m/s (diagonal)",
        fmt("%.3f", std::max(k.vxy, d.vxy)));
  check(k.vup <= c.max_velocity_up + tol && k.vup > 0.95 * c.max_velocity_up, "climb rate reaches and stays <= 1.0 m/s",
        fmt("%.3f", k.vup));
  check(d.vdown <= c.max_velocity_down + tol && d.vdown > 0.95 * c.max_velocity_down,
        "descent rate reaches and stays <= 0.7 m/s", fmt("%.3f", d.vdown));
  check(std::max(k.axy, d.axy) <= c.max_acceleration_xy + tol, "horizontal acceleration <= 2.0 m/s^2",
        fmt("%.3f", std::max(k.axy, d.axy)));
  check(std::max(k.az, d.az) <= c.max_acceleration_z + tol, "vertical acceleration <= 1.5 m/s^2",
        fmt("%.3f", std::max(k.az, d.az)));
  check(std::max(k.yaw_rate, d.yaw_rate) <= c.max_yaw_rate + tol, "yaw rate <= 45 deg/s",
        fmt("%.2f deg/s", std::max(k.yaw_rate, d.yaw_rate) * 180.0 / M_PI));
}

void testStaleStops() {
  const Config c;
  for (int variant = 0; variant < 3; ++variant) {
    RcPilot p{c};
    p.engage(Eigen::Vector3d(0, 0, 3), Eigen::Vector3d::Zero(), 0.0);
    run(p, live(0.0, 1.0, 0.0, 0.0), 300);  // cruising forward at 2 m/s
    Sticks s = live(0.0, 1.0, 0.0, 0.0);    // the last message said full forward...
    if (variant == 0) s.age_seconds = 0.5;  // ...but it is old,
    if (variant == 1) s.valid = false;      // ...or flagged invalid,
    if (variant == 2) s.pitch = NAN;        // ...or garbage.
    const Peaks k = run(p, s, 300);
    const char *name[] = {"stale sticks (0.5 s) stop the reference", "invalid sticks stop the reference",
                          "NaN sticks stop the reference"};
    check(p.stale() && p.velocity().norm() < 1e-3 && k.axy <= c.max_acceleration_xy + 1e-9, name[variant],
          fmt("v after 3 s %.4f m/s", p.velocity().norm()));
  }
}

void testBounds() {
  const Config c;
  RcPilot p{c};
  p.engage(Eigen::Vector3d(0, 0, 3), Eigen::Vector3d::Zero(), 0.0);
  double r_max = 0.0;
  for (int i = 0; i < 3000; ++i) {  // 30 s full forward: would be 60 m
    p.step(live(0.0, 1.0, 0.0, 0.0), kDt);
    r_max = std::max(r_max, p.position().head<2>().norm());
  }
  check(r_max <= c.max_radius + 1e-9, "never beyond the 15 m radius", fmt("max %.3f m", r_max));
  check(p.velocity().norm() < 0.05, "stopped at the radius", fmt("v %.3f m/s", p.velocity().norm()));
  double z_min = 1e9, z_max = -1e9;
  RcPilot q{c};
  q.engage(Eigen::Vector3d(0, 0, 3), Eigen::Vector3d::Zero(), 0.0);
  for (int i = 0; i < 2000; ++i) {  // 20 s full descent
    q.step(live(0.0, 0.0, 0.0, -1.0), kDt);
    z_min = std::min(z_min, q.position()(2));
  }
  for (int i = 0; i < 3000; ++i) {  // 30 s full climb
    q.step(live(0.0, 0.0, 0.0, 1.0), kDt);
    z_max = std::max(z_max, q.position()(2));
  }
  check(z_min >= c.min_altitude - 1e-9, "never below the 0.8 m floor", fmt("min %.3f m", z_min));
  check(z_max <= c.max_altitude + 1e-9, "never above the 10 m ceiling", fmt("max %.3f m", z_max));
  // Engaged below the floor: the band widens to include it; no upward step.
  RcPilot e{c};
  e.engage(Eigen::Vector3d(0, 0, 0.5), Eigen::Vector3d::Zero(), 0.0);
  e.step(live(0.0, 0.0, 0.0, 0.0), kDt);
  check(std::abs(e.position()(2) - 0.5) < 1e-12, "engaged below the floor: no step", "");
}

void testEngageWhileMoving() {
  const Config c;
  RcPilot p{c};
  p.engage(Eigen::Vector3d(0, 0, 3), Eigen::Vector3d(4.0, 0.0, -2.0), 0.0);  // faster than the limits
  check(std::abs(p.velocity()(0) - c.max_velocity_xy) < 1e-12 && std::abs(p.velocity()(2) + c.max_velocity_down) < 1e-12,
        "engaging while moving seeds the clamped velocity", fmt("v = (%.2f, %.2f)", p.velocity()(0), p.velocity()(2)));
  const Peaks k = run(p, live(0.0, 0.0, 0.0, 0.0), 400);
  check(p.velocity().norm() < 1e-3 && k.axy <= c.max_acceleration_xy + 1e-9,
        "then decelerates within the limits to a hold", fmt("v after 4 s %.4f m/s", p.velocity().norm()));
}

}  // namespace

int main() {
  testExpoDeadzone();
  testEngageIsNoOp();
  testCentredHolds();
  testFrames();
  testLimits();
  testStaleStops();
  testBounds();
  testEngageWhileMoving();
  std::printf("\n%s: %d failure(s)\n", g_failures ? "FAILED" : "PASSED", g_failures);
  return g_failures ? 1 : 0;
}
