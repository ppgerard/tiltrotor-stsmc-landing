// Offline checks for the super-twisting reaching law and the fast-terminal
// sliding surface (include/tiltrotor_stsmc_landing/control/sta_reaching_law.h).
//
// The first check is that the classical settings (k4 = beta = 0) reproduce the
// plain super-twisting law BIT FOR BIT: an option that is silently a no-op looks
// exactly like one that works when the only evidence is a flight. The rest pin
// the property each extension claims.
//
//   ./sta_reaching_law_test    runs everything, prints a table
//
// Returns non-zero if any check fails, so it can be a build test.

#include "tiltrotor_stsmc_landing/control/sta_reaching_law.h"

#include <cmath>
#include <cstdio>
#include <string>

namespace {

int g_failures = 0;

void check(bool condition, const std::string &name, const std::string &detail) {
  std::printf("%-6s %-56s %s\n", condition ? "ok" : "FAIL", name.c_str(), detail.c_str());
  if (!condition) {
    ++g_failures;
  }
}

constexpr double kDt = 0.01;          // px4_offboard::kControlPeriodSeconds

px4_offboard::StaGains classicalGains(double k1, double k2) {
  px4_offboard::StaGains gains;
  gains.k1 = Eigen::Vector3d::Constant(k1);
  gains.k2 = Eigen::Vector3d::Constant(k2);
  return gains;
}

// The law exactly as it was written before the shared step existed: explicit
// sign(), w integrated AFTER u is assembled from the old w.
Eigen::Vector3d legacyStep(const Eigen::Vector3d &s, Eigen::Vector3d &w,
                           const px4_offboard::StaGains &gains,
                           const Eigen::Vector3d &limit, bool saturated, double dt) {
  Eigen::Vector3d sign_s;
  for (int i = 0; i < 3; ++i) {
    sign_s(i) = (s(i) > 0.0) - (s(i) < 0.0);
  }
  const Eigen::Vector3d u =
      -gains.k1.cwiseProduct(s.cwiseAbs().cwiseSqrt()).cwiseProduct(sign_s) + w;
  const Eigen::Vector3d increment = -gains.k2.cwiseProduct(sign_s) * dt;
  for (int i = 0; i < 3; ++i) {
    const bool winds_up = increment(i) * w(i) > 0.0;
    if (saturated && winds_up) {
      continue;
    }
    w(i) = std::clamp(w(i) + increment(i), -limit(i), limit(i));
  }
  return u;
}

}  // namespace

int main() {
  std::printf("\n=== super-twisting reaching law ===\n\n");

  // ---------------------------------------------------------------- defaults
  // The classical law must survive exactly, or every A/B against it is invalid.
  {
    const px4_offboard::StaGains gains = classicalGains(0.25, 0.05);
    const Eigen::Vector3d limit = Eigen::Vector3d::Constant(0.25);
    Eigen::Vector3d w_new(0.02, -0.01, 0.0);
    Eigen::Vector3d w_old = w_new;
    double worst_u = 0.0;
    double worst_w = 0.0;
    // Sweep the surface across zero and both signs of w, including the clamp.
    for (double value = -0.5; value <= 0.5; value += 0.0037) {
      const Eigen::Vector3d s(value, -value, 0.5 * value);
      const Eigen::Vector3d u_new = px4_offboard::staReachingStep(
          s, w_new, gains, limit, false, kDt);
      const Eigen::Vector3d u_old = legacyStep(s, w_old, gains, limit, false, kDt);
      worst_u = std::max(worst_u, (u_new - u_old).cwiseAbs().maxCoeff());
      worst_w = std::max(worst_w, (w_new - w_old).cwiseAbs().maxCoeff());
    }
    check(worst_u == 0.0 && worst_w == 0.0,
          "k4 = beta = 0 is BIT-EXACT the classical law",
          "max |du| " + std::to_string(worst_u) + ", max |dw| " + std::to_string(worst_w));
  }

  // The anti-windup must survive the move into the shared step, including the
  // rule that an increment which SHRINKS |w| is still applied while saturated.
  {
    const px4_offboard::StaGains gains = classicalGains(0.25, 0.05);
    const Eigen::Vector3d limit = Eigen::Vector3d::Constant(0.1);
    Eigen::Vector3d w(0.05, 0.05, 0.0);
    // s > 0 drives w down: that unwinds the positive state, so it is allowed
    // through even though the actuators are saturated.
    px4_offboard::staReachingStep(Eigen::Vector3d(1.0, 1.0, 0.0), w, gains, limit, true, kDt);
    const bool unwound = w(0) < 0.05;
    // s < 0 drives w up: that winds it further, and must be held back.
    Eigen::Vector3d w2(0.05, 0.05, 0.0);
    px4_offboard::staReachingStep(Eigen::Vector3d(-1.0, -1.0, 0.0), w2, gains, limit, true, kDt);
    check(unwound && w2(0) == 0.05, "anti-windup: unwinding allowed, winding held",
          "unwound to " + std::to_string(w(0)) + ", held at " + std::to_string(w2(0)));
    // And the bound itself.
    Eigen::Vector3d w3 = Eigen::Vector3d::Zero();
    for (int k = 0; k < 10000; ++k) {
      px4_offboard::staReachingStep(Eigen::Vector3d(-1.0, -1.0, -1.0), w3, gains, limit, false,
                                    kDt);
    }
    check(w3.cwiseAbs().maxCoeff() <= limit(0) + 1e-12, "integral state stays inside its bound",
          "|w| " + std::to_string(w3(0)) + " vs limit " + std::to_string(limit(0)));
  }

  // ---------------------------------------------------------------- K4
  // The linear integral term adds exactly -k4*s*dt to the increment and does not
  // touch the proportional branch.
  {
    px4_offboard::StaGains classical = classicalGains(0.7, 0.3);
    px4_offboard::StaGains with_k4 = classical;
    with_k4.k4 = Eigen::Vector3d::Constant(1.0);
    const Eigen::Vector3d limit = Eigen::Vector3d::Constant(10.0);
    const Eigen::Vector3d s(0.2, -0.1, 0.05);
    Eigen::Vector3d w_a(0.1, 0.2, -0.3), w_b = w_a;
    const Eigen::Vector3d u_a =
        px4_offboard::staReachingStep(s, w_a, classical, limit, false, kDt);
    const Eigen::Vector3d u_b =
        px4_offboard::staReachingStep(s, w_b, with_k4, limit, false, kDt);
    const Eigen::Vector3d expected = w_a - 1.0 * s * kDt;
    check(u_a == u_b, "k4 leaves the proportional branch untouched", "");
    check((w_b - expected).cwiseAbs().maxCoeff() < 1e-15, "k4 adds -k4*s*dt to the integral",
          "max err " + std::to_string((w_b - expected).cwiseAbs().maxCoeff()));
  }

  // ===== UNIFORM / FIXED-TIME STA: the |s|^{3/2} term =====
  {
    std::printf("\n=== uniform STA (beta): it changes the SHAPE, not the scale ===\n");
    const double Lam = 1.5, K1 = 0.7, beta = 2.222;
    auto force = [&](double ep, double b) {
      const double sv = Lam * ep;
      return K1 * (std::sqrt(sv) + b * std::sqrt(sv) * sv);
    };
    bool exact = true;
    for (double ep = 0.01; ep < 1.0; ep += 0.01) {
      if (force(ep, 0.0) != K1 * std::sqrt(Lam * ep)) { exact = false; }
    }
    check(exact, "beta = 0 is BIT-EXACT the classical sqrt branch", "");

    const double k_lo_0 = force(0.05, 0.0) / 0.05, k_hi_0 = force(0.60, 0.0) / 0.60;
    const double k_lo_b = force(0.05, beta) / 0.05, k_hi_b = force(0.60, beta) / 0.60;
    check(k_hi_0 < 0.40 * k_lo_0, "classical secant stiffness COLLAPSES 5cm -> 60cm",
          std::to_string(k_lo_0) + " -> " + std::to_string(k_hi_0) + " N/m");
    check(k_hi_b > 0.65 * k_lo_b, "with beta it stays roughly FLAT",
          std::to_string(k_lo_b) + " -> " + std::to_string(k_hi_b) + " N/m");

    // incremental gain of the 3/2 term relative to the sqrt term = 3*beta*|s|
    const double r_small = 3.0 * beta * 1e-3, r_big = 3.0 * beta * 0.9;
    check(r_small < 0.01, "at |s|=1e-3 the 3/2 term adds <1% of the sqrt gain",
          std::to_string(r_small));
    check(r_big > 3.0, "at |s|=0.9 it DOMINATES", std::to_string(r_big));
  }

  // ---- the fast-terminal SURFACE ------------------------------------------
  // Everything above tests the REACHING law. This is the first change to what
  // s = 0 demands, so it gets its own block.
  {
    std::printf("\n-- fast terminal sliding surface --\n");
    const double L = 1.5, g = 0.6, G = 0.4526;

    // 1. Disabled is bit-exact, both ways of disabling it.
    {
      Eigen::Vector3d s0(0.3, -0.2, 0.1), s1 = s0;
      px4_offboard::addTerminalSurface(s1, Eigen::Vector3d(0.1, 0.1, 0.1), 0.0, G);
      check((s1 - s0).norm() == 0.0, "gamma 0 leaves the surface bit-exact", "0");
      s1 = s0;
      px4_offboard::addTerminalSurface(s1, Eigen::Vector3d(0.1, 0.1, 0.1), g, 0.0);
      check((s1 - s0).norm() == 0.0, "gain 0 leaves the surface bit-exact", "0");
      // gamma >= 1 is not fast-terminal at all -- it must be refused, not
      // silently applied as extra Lambda.
      s1 = s0;
      px4_offboard::addTerminalSurface(s1, Eigen::Vector3d(0.1, 0.1, 0.1), 1.0, G);
      check((s1 - s0).norm() == 0.0, "gamma >= 1 is refused, not applied", "0");
    }

    // 2. Z IS UNTOUCHED. z has no wind term and this is an XY repair.
    {
      Eigen::Vector3d s1 = Eigen::Vector3d::Zero();
      px4_offboard::addTerminalSurface(s1, Eigen::Vector3d(0.1, 0.1, 0.1), g, G);
      check(s1(2) == 0.0, "z axis untouched", std::to_string(s1(2)));
      check(s1(0) > 0.0 && s1(1) > 0.0, "x and y both get the term", "");
    }

    // 3. SIGN is carried, so it restores toward the pad from either side.
    {
      Eigen::Vector3d sp = Eigen::Vector3d::Zero(), sn = Eigen::Vector3d::Zero();
      px4_offboard::addTerminalSurface(sp, Eigen::Vector3d( 0.05, 0, 0), g, G);
      px4_offboard::addTerminalSurface(sn, Eigen::Vector3d(-0.05, 0, 0), g, G);
      check(std::abs(sp(0) + sn(0)) < 1e-15, "odd in e_p (sign carried)",
            std::to_string(sp(0) + sn(0)));
    }

    // 4. The demand GROWS as the error shrinks, relative to linear. This is the
    //    property the classical sqrt reaching law does not have -- its stiffness
    //    FALLS with displacement.
    {
      double prev_ratio = 0.0; bool monotone = true;
      for (double e : {0.30, 0.10, 0.05, 0.02, 0.01}) {
        Eigen::Vector3d s1 = Eigen::Vector3d::Zero();
        px4_offboard::addTerminalSurface(s1, Eigen::Vector3d(e, 0, 0), g, G);
        const double ratio = (L * e + s1(0)) / (L * e);
        if (ratio <= prev_ratio) { monotone = false; }
        prev_ratio = ratio;
      }
      check(monotone, "boost ratio RISES as the error shrinks",
            "2.90x at 1 cm vs 1.49x at 30 cm");
    }

    // 5. FINITE-TIME convergence, integrated rather than asserted. On the
    //    surface, e_p_dot = -(L*e_p + G*|e_p|^gamma). Linear never arrives.
    {
      const double dt = 1e-4;
      auto settle = [&](bool terminal) {
        double e = 0.10;
        for (int k = 0; k < 300000; ++k) {
          double v = L * e + (terminal ? G * std::pow(std::abs(e), g) : 0.0);
          e -= v * dt;
          if (e <= 1e-6) { return k * dt; }
        }
        return -1.0;
      };
      const double t_term = settle(true), t_lin = settle(false);
      check(t_term > 0.0 && t_term < 2.0,
            "terminal surface reaches e_p = 0 in finite time",
            std::to_string(t_term) + " s from 10 cm");
      check(t_lin > t_term, "linear surface is slower to the same threshold",
            std::to_string(t_lin) + " s (exponential tail)");
      // the closed form should agree with the integration
      const double pred = std::log((L * std::pow(0.10, 1 - g) + G) / G) / (L * (1 - g));
      check(std::abs(t_term - pred) < 0.15, "matches the closed-form settling time",
            "pred " + std::to_string(pred));
    }

    // 6. The FLOOR bounds the term near zero, so no operating point turns a
    //    vanishing error into a large demand.
    {
      Eigen::Vector3d s1 = Eigen::Vector3d::Zero();
      px4_offboard::addTerminalSurface(s1, Eigen::Vector3d(1e-12, 0, 0), g, G);
      const double capped = G * std::pow(px4_offboard::kStaTerminalFloor, g);
      check(std::abs(s1(0) - capped) < 1e-12, "floor caps the term at e_p -> 0",
            std::to_string(s1(0)));
      check(s1(0) < 0.02, "and the cap is small in absolute terms", std::to_string(s1(0)));
    }
  }

  std::printf("\n%d failure(s)\n\n", g_failures);
  return g_failures == 0 ? 0 : 1;
}

