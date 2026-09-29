// Offline checks for the reference-rate filter on omega_ref.
//
// WHY THIS EXISTS. The desired attitude is the DIRECTION of I_a_d, and omega_ref
// is that attitude differenced at 100 Hz. I_a_d carries every feedback term the
// law computes -- including the translational super-twisting output, whose time
// derivative is unbounded as s -> 0 (its slope is K1/(2*sqrt(|s|)), and w
// integrates a sign()). So the one signal a super-twisting law deliberately keeps
// CONTINUOUS BUT NOT SMOOTH was being fed straight into a differentiator, and the
// result re-entered tau with gain I*Lambda_R.
//
// Measured in a still-air hover, stsmc: omega_ref_y carried 8.4x the
// high-frequency energy of the ACTUAL body rate, peaking at 11.7 Hz.
//
// The attenuation this filter must deliver at that frequency is the thing worth
// pinning in a test, because it is the number the fix was chosen on, and because
// a filter that is silently a no-op looks exactly like a filter that works when
// the only evidence is a quiet flight.
//
//   ./reference_rate_filter_test    runs everything, prints a table
//
// Returns non-zero if any check fails, so it can be a build test.

#include "../include/px4_offboard_lowlevel/controller_base.h"

#include <cmath>
#include <cstdio>
#include <string>

namespace {

int g_failures = 0;

void check(bool condition, const std::string &name, const std::string &detail) {
  std::printf("%-6s %-54s %s\n", condition ? "ok" : "FAIL", name.c_str(), detail.c_str());
  if (!condition) {
    ++g_failures;
  }
}

// ControllerBase is abstract; the filter is a protected member function on it.
class FilterProbe : public ControllerBase {
 public:
  void calculateControllerOutput(Eigen::VectorXd *, Eigen::Quaterniond *) override {}
  using ControllerBase::filterReferenceRate;
  double period() const { return dt_; }
};

// Drive the filter with a sinusoid and return the amplitude ratio it passes,
// measured after the transient has died.
double gainAt(double filter_hz, double signal_hz, double seconds = 6.0) {
  FilterProbe probe;
  probe.setReferenceRateFilterHz(filter_hz);
  const double dt = probe.period();
  const int steps = static_cast<int>(seconds / dt);
  const int settle = steps / 2;
  double peak = 0.0;
  for (int k = 0; k < steps; ++k) {
    const double t = k * dt;
    const Eigen::Vector3d in(0.0, std::sin(2.0 * M_PI * signal_hz * t), 0.0);
    const Eigen::Vector3d out = probe.filterReferenceRate(in);
    if (k > settle) {
      peak = std::max(peak, std::abs(out(1)));
    }
  }
  return peak;
}

// Zero must be EXACTLY a pass-through, not approximately one: that is what lets
// the fix be A/B'd against a single binary, and an "almost" pass-through would
// make the two sides of every comparison in this project's record incomparable.
void testDisabledIsExactPassThrough() {
  FilterProbe probe;
  probe.setReferenceRateFilterHz(0.0);
  double worst = 0.0;
  for (int k = 0; k < 500; ++k) {
    const Eigen::Vector3d in(0.31 * k, -1.7 * std::sin(0.3 * k), 12.0);
    worst = std::max(worst, (probe.filterReferenceRate(in) - in).cwiseAbs().maxCoeff());
  }
  check(worst == 0.0, "0 Hz is a bit-exact pass-through",
        "worst deviation " + std::to_string(worst));
}

// A negative bandwidth is clamped to zero rather than producing a filter that
// runs backwards.
void testNegativeBandwidthDisables() {
  FilterProbe probe;
  probe.setReferenceRateFilterHz(-3.0);
  const Eigen::Vector3d in(1.0, 2.0, 3.0);
  const Eigen::Vector3d out = probe.filterReferenceRate(in);
  check((out - in).norm() == 0.0, "a negative bandwidth disables rather than inverts",
        "out " + std::to_string(out(0)));
}

// DC must survive untouched. omega_ref is a feedforward: a filter that attenuated
// a genuine steady turn rate would trade chattering for tracking error.
void testDcPassesUnattenuated() {
  FilterProbe probe;
  probe.setReferenceRateFilterHz(2.0);
  const Eigen::Vector3d in(0.0, 0.5, 0.0);
  Eigen::Vector3d out = Eigen::Vector3d::Zero();
  for (int k = 0; k < 2000; ++k) {
    out = probe.filterReferenceRate(in);
  }
  check(std::abs(out(1) - 0.5) < 1e-6, "a steady reference rate passes unattenuated",
        "settled at " + std::to_string(out(1)) + " rad/s for an input of 0.5");
}

// The corner is where it says it is: -3 dB at the configured bandwidth.
void testMinusThreeDbAtTheCorner() {
  const double g = gainAt(2.0, 2.0);
  check(std::abs(g - 1.0 / std::sqrt(2.0)) < 0.03, "-3 dB at the configured corner",
        "gain " + std::to_string(g) + " against 0.707");
}

// THE headline check: what the filter does to the measured limit cycle. A
// first-order low-pass at 2 Hz should pass 1/sqrt(1 + (11.7/2)^2) = 0.168 of an
// 11.7 Hz input, i.e. remove about 83% of it.
void testAttenuatesTheMeasuredLimitCycle() {
  const double measured_limit_cycle_hz = 11.7;
  const double g = gainAt(2.0, measured_limit_cycle_hz);
  const double predicted = 1.0 / std::sqrt(1.0 + std::pow(measured_limit_cycle_hz / 2.0, 2.0));
  check(std::abs(g - predicted) < 0.03,
        "11.7 Hz (the measured limit cycle) cut to ~17%",
        "gain " + std::to_string(g) + " against a predicted " + std::to_string(predicted));
  check(g < 0.25, "and that is a large enough cut to be the fix",
        "passes " + std::to_string(g * 100.0) + "% of the limit cycle");
}

// Higher corner, less attenuation -- monotone, which is what makes the corner a
// usable tuning knob rather than a magic number.
void testMonotoneInBandwidth() {
  const double g2 = gainAt(2.0, 11.7);
  const double g5 = gainAt(5.0, 11.7);
  const double g10 = gainAt(10.0, 11.7);
  check(g2 < g5 && g5 < g10, "attenuation at 11.7 Hz is monotone in the corner",
        "2 Hz " + std::to_string(g2) + " < 5 Hz " + std::to_string(g5) +
            " < 10 Hz " + std::to_string(g10));
}

// reset() runs on every offboard entry. A filter still holding the state it wound
// up to on the pad would inject that as the initial reference rate at engagement.
void testResetClears() {
  FilterProbe probe;
  probe.setReferenceRateFilterHz(2.0);
  const Eigen::Vector3d big(0.0, 5.0, 0.0);
  for (int k = 0; k < 500; ++k) {
    probe.filterReferenceRate(big);
  }
  probe.reset();
  const Eigen::Vector3d out = probe.filterReferenceRate(Eigen::Vector3d::Zero());
  check(out.norm() < 1e-9, "reset clears the filter state",
        "first output after reset " + std::to_string(out(1)) + " rad/s");
}

}  // namespace

int main() {
  std::printf("\nreference_rate_filter -- offline checks\n\n");
  testDisabledIsExactPassThrough();
  testNegativeBandwidthDisables();
  testDcPassesUnattenuated();
  testMinusThreeDbAtTheCorner();
  testAttenuatesTheMeasuredLimitCycle();
  testMonotoneInBandwidth();
  testResetClears();
  std::printf("\n%s (%d failure%s)\n\n", g_failures == 0 ? "PASS" : "FAIL", g_failures,
              g_failures == 1 ? "" : "s");
  return g_failures == 0 ? 0 : 1;
}
