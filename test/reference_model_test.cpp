// Offline checks for the third-order reference generator (roadmap item 11).
//
// The headline check is testAccelerationDoesNotJump(). The defect this class
// exists to remove is not "the reference is a bit noisy" -- it is that the old
// chain made the acceleration PROPORTIONAL to the raw command, so a step in the
// steering estimate arrived in the force feedforward multiplied by 49.7 N per
// metre. The tag updates discretely, so those steps are not noise; they are how
// the measurement arrives. A generator that fixes this must show a bounded
// response to a step where the old one showed an unbounded one, and that is a
// property provable at a desk rather than in a 4-minute flight.
//
//   ./reference_model_test        runs everything, prints a table
//
// Returns non-zero if any check fails, so it can be a build test.

#include "tiltrotor_stsmc_landing/landing/reference_model.h"

#include <cmath>
#include <cstdio>
#include <string>

namespace {

using landing::ReferenceModel;
using landing::ReferenceModelLimits;

int g_failures = 0;

void check(bool condition, const std::string &name, const std::string &detail) {
  std::printf("%-6s %-50s %s\n", condition ? "ok" : "FAIL", name.c_str(), detail.c_str());
  if (!condition) {
    ++g_failures;
  }
}

constexpr double kDt = 0.01;          // the project's single 100 Hz control period
constexpr double kMass = 2.486;
constexpr double kKp = 1.0;           // outer-loop position gain
constexpr double kLpfAlpha = 0.2;     // the reference filter the model replaces

// Phase 1's limits, as configured in landing_trajectory_base.h.
ReferenceModelLimits phase1Limits() {
  ReferenceModelLimits l;
  l.max_velocity_xy = 1.0;
  l.max_velocity_z = 2.0;
  l.max_acceleration_xy = 2.5;
  l.max_acceleration_z = 1.0;
  l.max_jerk_xy = 8.0;
  l.max_jerk_z = 4.0;
  return l;
}

ReferenceModel makeModel(double omega = 8.0, double zeta = 1.0) {
  ReferenceModel m;
  m.configure(omega, zeta);
  m.reset();
  return m;
}

// The chain being replaced, so the comparison is arithmetic rather than asserted.
struct LegacyChain {
  Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
  Eigen::Vector3d acceleration = Eigen::Vector3d::Zero();
  void update(const Eigen::Vector3d &command) {
    const Eigen::Vector3d previous = velocity;
    velocity = kLpfAlpha * command + (1.0 - kLpfAlpha) * velocity;
    acceleration = (velocity - previous) / kDt;
  }
};

void testDisabledIsNoOp() {
  ReferenceModel m;
  m.configure(0.0);
  m.reset();
  for (int i = 0; i < 50; ++i) {
    m.update(Eigen::Vector3d(1.0, 0.0, 0.0), phase1Limits(), kDt);
  }
  check(!m.enabled() && m.velocity().norm() == 0.0 && m.acceleration().norm() == 0.0,
        "omega = 0 leaves the model disabled and inert",
        "|v| = " + std::to_string(m.velocity().norm()));
}

void testAccelerationDoesNotJump() {
  // A 2.2 cm step in the steering estimate -- the size measured in flight.
  const double jump = 0.022;
  const Eigen::Vector3d command(kKp * jump, 0.0, 0.0);

  LegacyChain legacy;
  legacy.update(command);
  const double legacy_force = kMass * legacy.acceleration(0);

  ReferenceModel model = makeModel();
  model.update(command, phase1Limits(), kDt);
  const double model_force = kMass * model.acceleration()(0);

  // The bound is structural, not a tuned threshold: with the acceleration a state,
  // one step can move it by at most j_max*dt, whatever the jump was. The old path
  // had no such bound -- its response was m*K_p*(alpha/dt)*delta, linear in delta
  // and unbounded.
  const double step_bound = kMass * phase1Limits().max_jerk_xy * kDt;
  check(std::abs(model_force) <= step_bound + 1e-9 && model_force < legacy_force / 20.0,
        "a 2.2 cm estimate jump does not reach the feedforward",
        "old chain " + std::to_string(legacy_force) + " N in one step, model " +
            std::to_string(model_force) + " N (bound m*j_max*dt = " +
            std::to_string(step_bound) + ")");
}

void testStepResponseIsBounded() {
  // Across the whole transient, not just the first step: the model may not simply
  // defer the spike.
  const Eigen::Vector3d command(kKp * 0.022, 0.0, 0.0);
  ReferenceModel model = makeModel();
  double peak = 0.0;
  for (int i = 0; i < 400; ++i) {
    model.update(command, phase1Limits(), kDt);
    peak = std::max(peak, kMass * std::abs(model.acceleration()(0)));
  }
  // And it does not merely defer the spike: the legacy peak is its FIRST sample,
  // so this compares like with like over the same input.
  LegacyChain legacy;
  double legacy_peak = 0.0;
  for (int i = 0; i < 400; ++i) {
    legacy.update(command);
    legacy_peak = std::max(legacy_peak, kMass * std::abs(legacy.acceleration(0)));
  }
  check(peak < legacy_peak / 5.0, "and the peak over the whole transient stays lower",
        "model peak " + std::to_string(peak) + " N against the old chain's " +
            std::to_string(legacy_peak) + " N on the same input");
}

void testConvergesWithoutOvershoot() {
  const Eigen::Vector3d command(0.8, 0.0, -0.3);
  ReferenceModel model = makeModel();
  double peak_x = 0.0;
  for (int i = 0; i < 600; ++i) {
    model.update(command, phase1Limits(), kDt);
    peak_x = std::max(peak_x, model.velocity()(0));
  }
  const double error = (model.velocity() - command).norm();
  check(error < 1e-3 && peak_x <= command(0) + 1e-6,
        "tracks the command with no steady error and no overshoot",
        "error " + std::to_string(error) + " m/s, peak " + std::to_string(peak_x) +
            " against a commanded " + std::to_string(command(0)));
}

void testSelfConsistency() {
  // The point of a reference MODEL: p, v, a are one trajectory, not three signals.
  // a must be the derivative of v to integration accuracy.
  ReferenceModel model = makeModel();
  const Eigen::Vector3d command(0.7, -0.4, 0.0);
  double worst = 0.0;
  Eigen::Vector3d previous = model.velocity();
  for (int i = 0; i < 300; ++i) {
    model.update(command, phase1Limits(), kDt);
    const Eigen::Vector3d numerical = (model.velocity() - previous) / kDt;
    worst = std::max(worst, (numerical - model.acceleration()).norm());
    previous = model.velocity();
  }
  check(worst < 1e-9, "the acceleration IS the derivative of the velocity",
        "worst mismatch " + std::to_string(worst) + " m/s^2");
}

void testLimitsRespected() {
  ReferenceModel model = makeModel();
  const ReferenceModelLimits limits = phase1Limits();
  // Command far beyond every limit, from rest.
  const Eigen::Vector3d command(50.0, 0.0, -50.0);
  double worst_v = 0.0, worst_a = 0.0, worst_j = 0.0;
  for (int i = 0; i < 800; ++i) {
    model.update(command, limits, kDt);
    worst_v = std::max(worst_v, std::hypot(model.velocity()(0), model.velocity()(1)));
    worst_a = std::max(worst_a, std::hypot(model.acceleration()(0), model.acceleration()(1)));
    worst_j = std::max(worst_j, std::hypot(model.jerk()(0), model.jerk()(1)));
  }
  check(worst_v <= limits.max_velocity_xy + 1e-9 &&
            worst_a <= limits.max_acceleration_xy + 1e-9 &&
            worst_j <= limits.max_jerk_xy + 1e-9,
        "velocity, acceleration and jerk limits all hold",
        "peak v " + std::to_string(worst_v) + ", a " + std::to_string(worst_a) +
            ", j " + std::to_string(worst_j));
}

void testAntiWindupRecovery() {
  // Saturate hard, then command a stop. Without the outward-drive cancellation the
  // states have to unwind an excess that was accumulated behind the clamp.
  ReferenceModel model = makeModel();
  for (int i = 0; i < 500; ++i) {
    model.update(Eigen::Vector3d(50.0, 0.0, 0.0), phase1Limits(), kDt);
  }
  int steps_to_stop = 0;
  for (int i = 0; i < 2000; ++i) {
    model.update(Eigen::Vector3d::Zero(), phase1Limits(), kDt);
    ++steps_to_stop;
    if (model.velocity().norm() < 0.01) {
      break;
    }
  }
  check(steps_to_stop < 200, "comes off the clamp promptly when the command stops",
        std::to_string(steps_to_stop * kDt) + " s to reach 0.01 m/s from saturation");
}

void testJerkIsAvailable() {
  // The other half of what the third state buys: omega_ref's derivative no longer
  // needs a second numerical differentiation in order to exist.
  ReferenceModel model = makeModel();
  model.update(Eigen::Vector3d(0.5, 0.0, 0.0), phase1Limits(), kDt);
  const double j = model.jerk()(0);
  check(std::isfinite(j) && std::abs(j) > 0.0, "jerk is produced in closed form",
        "j_x = " + std::to_string(j) + " m/s^3 on the first step");
}

void testBandwidthIndependenceOfTheJump() {
  // The argument for the THIRD state rather than a second-order model: with two
  // states the acceleration jumps by omega^2 * delta, so the fix would only hold
  // while omega stayed small. Here it must hold at any bandwidth.
  const Eigen::Vector3d command(kKp * 0.022, 0.0, 0.0);
  double worst = 0.0;
  for (double omega : {2.0, 8.0, 20.0, 50.0}) {
    ReferenceModel model = makeModel(omega);
    model.update(command, phase1Limits(), kDt);
    worst = std::max(worst, kMass * std::abs(model.acceleration()(0)));
  }
  // The invariant is not that the response is identical across bandwidths -- it is
  // that j_max caps it for ALL of them. A second-order model has no such cap: its
  // acceleration jumps by omega^2*delta, so the same sweep would grow 625-fold.
  const double step_bound = kMass * phase1Limits().max_jerk_xy * kDt;
  check(worst <= step_bound + 1e-9, "the jerk limit caps the response at every bandwidth",
        "worst over omega in {2, 8, 20, 50} rad/s: " + std::to_string(worst) +
            " N against the bound " + std::to_string(step_bound) + " N");
}

}  // namespace

int main() {
  std::printf("\nreference_model -- offline checks\n\n");
  testDisabledIsNoOp();
  testAccelerationDoesNotJump();
  testStepResponseIsBounded();
  testBandwidthIndependenceOfTheJump();
  testConvergesWithoutOvershoot();
  testSelfConsistency();
  testLimitsRespected();
  testAntiWindupRecovery();
  testJerkIsAvailable();
  std::printf("\n%s (%d failure%s)\n\n", g_failures == 0 ? "PASS" : "FAIL", g_failures,
              g_failures == 1 ? "" : "s");
  return g_failures == 0 ? 0 : 1;
}
