// Offline checks for the momentum-based external-force observer (roadmap item 8,
// review §05). No ROS, no simulator: the observer is plain arithmetic on the
// velocity, the attitude and the thrust the law itself commanded, so what it
// does can be established against a known disturbance in milliseconds rather
// than by reading a lean angle out of a SITL flight.
//
// The headline check is the third one. The obvious way to estimate an external
// force is from measured acceleration, and PX4's velocity in this stack carries
// a BIAS -- 0.20 m/s of reported climb against 0.013 m/s of real motion has been
// measured in flight, and +0.135 m/s is reported with the aircraft sitting on
// the pad. The momentum form was chosen because a constant bias cancels in
// (m*v - m*v_0). That is the property worth a test, because nothing in a SITL
// run would isolate it.
//
//   ./external_force_observer_test    runs everything, prints a table
//
// Returns non-zero if any check fails, so it can be a build test.

#include "../include/px4_offboard_lowlevel/controller_base.h"

#include <cmath>
#include <cstdio>
#include <string>

namespace {

int g_failures = 0;

void check(bool condition, const std::string &name, const std::string &detail) {
  std::printf("%-6s %-52s %s\n", condition ? "ok" : "FAIL", name.c_str(), detail.c_str());
  if (!condition) {
    ++g_failures;
  }
}

constexpr double kMass = 2.486;
constexpr double kGravity = 9.81;

// The observer lives in ControllerBase, which is abstract. This exposes the two
// protected entry points and the state the node would otherwise set.
class ObserverProbe : public ControllerBase {
 public:
  ObserverProbe() {
    setUavMass(kMass);
    setGravity(kGravity);
  }
  void calculateControllerOutput(Eigen::VectorXd *, Eigen::Quaterniond *) override {}

  using ControllerBase::noteAppliedThrust;
  using ControllerBase::updateExternalForceEstimate;

  void setMeasuredVelocity(const Eigen::Vector3d &v) { velocity_W_ = v; }
  void setAttitude(const Eigen::Matrix3d &R) { R_B_W_ = R; }
  double period() const { return dt_; }
};

// One closed cycle: the law reads the state, updates the observer, commands a
// thrust, and the plant advances under that thrust plus the true disturbance.
// Ordered exactly as the control laws call it, so the test exercises the same
// one-cycle delay on the applied thrust that the flight code has.
struct Rig {
  ObserverProbe probe;
  Eigen::Vector3d velocity_true = Eigen::Vector3d::Zero();
  Eigen::Vector3d velocity_bias = Eigen::Vector3d::Zero();
  Eigen::Matrix3d attitude = Eigen::Matrix3d::Identity();

  void step(const Eigen::Vector3d &f_true, double thrust) {
    probe.setAttitude(attitude);
    probe.setMeasuredVelocity(velocity_true + velocity_bias);
    probe.updateExternalForceEstimate();
    probe.noteAppliedThrust(thrust);

    const Eigen::Vector3d applied =
        attitude.col(2) * thrust - kMass * kGravity * Eigen::Vector3d::UnitZ() + f_true;
    velocity_true += applied / kMass * probe.period();
  }

  // Level hover thrust holds altitude exactly, so any motion is the disturbance.
  void run(const Eigen::Vector3d &f_true, double seconds) {
    const int steps = static_cast<int>(seconds / probe.period());
    for (int i = 0; i < steps; ++i) {
      step(f_true, kMass * kGravity);
    }
  }
};

void testDisabled() {
  Rig rig;
  rig.probe.setExternalForceGain(0.0);
  rig.run(Eigen::Vector3d(1.5, 0.0, 0.0), 5.0);
  const Eigen::Vector3d f = rig.probe.externalForceEstimate();
  check(f.norm() == 0.0, "gain 0 disables the observer entirely",
        "|f_hat| = " + std::to_string(f.norm()) + " N");
}

void testConvergesToConstantForce() {
  Rig rig;
  rig.probe.setExternalForceGain(1.0);
  const Eigen::Vector3d f_true(0.9, -0.4, 0.0);   // ~5 m/s edge-on, per §05
  rig.run(f_true, 10.0);
  const Eigen::Vector3d f = rig.probe.externalForceEstimate();
  const double error = (f - f_true).norm();
  check(error < 0.01, "converges to a constant disturbance",
        "f_hat = [" + std::to_string(f(0)) + ", " + std::to_string(f(1)) +
            "], truth [0.9, -0.4], error " + std::to_string(error) + " N");
}

void testFirstOrderTimeConstant() {
  Rig rig;
  const double gain = 1.0;
  rig.probe.setExternalForceGain(gain);
  const Eigen::Vector3d f_true(1.0, 0.0, 0.0);
  rig.run(f_true, 1.0 / gain);                    // exactly one time constant
  const double fraction = rig.probe.externalForceEstimate()(0) / f_true(0);
  // f_hat_dot = K*(f_ext - f_hat), so one time constant is 1 - 1/e = 63.2%.
  check(std::abs(fraction - 0.632) < 0.02, "rise matches the first-order lag it claims to be",
        std::to_string(fraction * 100.0) + "% of the step after 1/K_o s, expected 63.2%");
}

void testConstantVelocityBiasCancels() {
  const Eigen::Vector3d f_true(0.9, 0.3, 0.0);
  Rig clean;
  clean.probe.setExternalForceGain(1.0);
  clean.run(f_true, 8.0);

  Rig biased;
  biased.probe.setExternalForceGain(1.0);
  // The bias PX4 has actually been measured reporting, on every axis at once.
  biased.velocity_bias = Eigen::Vector3d(0.20, -0.15, 0.135);
  biased.run(f_true, 8.0);

  const double difference =
      (clean.probe.externalForceEstimate() - biased.probe.externalForceEstimate()).norm();
  check(difference < 1e-9, "a CONSTANT velocity bias cancels exactly",
        "estimates differ by " + std::to_string(difference) +
            " N under a [0.20, -0.15, 0.135] m/s bias");
}

void testBounded() {
  Rig rig;
  rig.probe.setExternalForceGain(1.0);
  // Far beyond anything real: this is the thrust-model-error case, where the
  // observer would otherwise feed a large fiction straight back as lean.
  rig.run(Eigen::Vector3d(40.0, 0.0, 0.0), 20.0);
  const double limit = px4_offboard::kFextMaxHoverFraction * kMass * kGravity;
  const double f = rig.probe.externalForceEstimate()(0);
  check(f <= limit + 1e-9 && f > 0.9 * limit, "estimate is bounded at the hover fraction",
        "f_hat_x = " + std::to_string(f) + " N against a limit of " + std::to_string(limit));
}

void testTiltedThrustIsNotMistakenForDisturbance() {
  Rig rig;
  rig.probe.setExternalForceGain(1.0);
  // 10 deg of bank with the thrust raised to hold altitude: the horizontal
  // component is real force, and it is the law's own, not the wind's. If the
  // observer used thrust MAGNITUDE rather than the body-z direction it would
  // report this as ~4 N of disturbance.
  const double bank = 10.0 * M_PI / 180.0;
  rig.attitude = Eigen::AngleAxisd(bank, Eigen::Vector3d::UnitY()).toRotationMatrix();
  const double thrust = kMass * kGravity / std::cos(bank);
  const int steps = static_cast<int>(6.0 / rig.probe.period());
  for (int i = 0; i < steps; ++i) {
    rig.step(Eigen::Vector3d::Zero(), thrust);
  }
  const Eigen::Vector3d f = rig.probe.externalForceEstimate();
  check(f.norm() < 0.01, "the law's own tilted thrust is not read as disturbance",
        "|f_hat| = " + std::to_string(f.norm()) + " N at 10 deg of bank");
}

void testRecoversFromTheClamp() {
  // A disturbance far past the bound, then nothing. The estimate must come back
  // promptly: if the internal residual is allowed to grow behind the held
  // output, it has to unwind all of that excess first, and the observer is
  // effectively stuck at the bound long after the disturbance has gone.
  Rig rig;
  rig.probe.setExternalForceGain(1.0);
  rig.run(Eigen::Vector3d(40.0, 0.0, 0.0), 20.0);      // pinned at the clamp
  rig.run(Eigen::Vector3d::Zero(), 4.0);               // four time constants
  const double after = rig.probe.externalForceEstimate()(0);
  const double limit = px4_offboard::kFextMaxHoverFraction * kMass * kGravity;
  check(after < 0.05 * limit, "recovers promptly once a clamping disturbance ends",
        "f_hat_x = " + std::to_string(after) + " N, 4 s after 20 s pinned at " +
            std::to_string(limit) + " N");
}

void testResetClears() {
  Rig rig;
  rig.probe.setExternalForceGain(1.0);
  rig.run(Eigen::Vector3d(2.0, 0.0, 0.0), 6.0);
  const double before = rig.probe.externalForceEstimate().norm();
  rig.probe.reset();
  const double after = rig.probe.externalForceEstimate().norm();
  // And it must re-anchor rather than resume: the vehicle is moving at reset.
  rig.step(Eigen::Vector3d(2.0, 0.0, 0.0), kMass * kGravity);
  const double first_step = rig.probe.externalForceEstimate().norm();
  check(before > 1.9 && after == 0.0 && first_step == 0.0,
        "reset() clears the estimate and re-anchors the momentum",
        "before " + std::to_string(before) + " N, after " + std::to_string(after) +
            " N, first step " + std::to_string(first_step) + " N");
}

void testTracksAGust() {
  // The apriltag world's gust: a 40% sinusoid on an 8 s period about a constant
  // mean. What the feedforward has to get right is the MEAN -- that is the part
  // the switching term cannot hold -- so this checks the average, and reports
  // the lag on the oscillation rather than asserting on it.
  Rig rig;
  rig.probe.setExternalForceGain(1.0);
  const double mean = 0.9;
  const double period = 8.0;
  const int steps = static_cast<int>(40.0 / rig.probe.period());
  double error_sum = 0.0;
  int counted = 0;
  for (int i = 0; i < steps; ++i) {
    const double t = i * rig.probe.period();
    const double f = mean * (1.0 + 0.4 * std::sin(2.0 * M_PI * t / period));
    rig.step(Eigen::Vector3d(f, 0.0, 0.0), kMass * kGravity);
    if (t > 10.0) {                       // past the initial transient
      error_sum += rig.probe.externalForceEstimate()(0) - f;
      ++counted;
    }
  }
  const double mean_error = error_sum / counted;
  check(std::abs(mean_error) < 0.05, "tracks a gusting disturbance without mean offset",
        "mean error " + std::to_string(mean_error) + " N over 30 s of 8 s-period gusts");
}

}  // namespace

int main() {
  std::printf("\nexternal_force_observer -- offline checks\n\n");
  testDisabled();
  testConvergesToConstantForce();
  testFirstOrderTimeConstant();
  testConstantVelocityBiasCancels();
  testBounded();
  testRecoversFromTheClamp();
  testTiltedThrustIsNotMistakenForDisturbance();
  testResetClears();
  testTracksAGust();
  std::printf("\n%s (%d failure%s)\n\n", g_failures == 0 ? "PASS" : "FAIL", g_failures,
              g_failures == 1 ? "" : "s");
  return g_failures == 0 ? 0 : 1;
}
