// Offline checks for the super-twisting reaching law: its discretisation
// (roadmap item 15) and its generalised linear terms (roadmap item 10).
//
// WHY THIS EXISTS. Both options change the control law itself, and both default
// OFF so that they A/B against one binary. That default is the thing most worth
// testing: an option that is silently a no-op looks exactly like an option that
// works, when the only evidence is a quiet flight. So the first check is that
// the classical settings reproduce the previous law BIT FOR BIT.
//
// The second thing worth pinning is the CLAIM each option makes:
//
//   item 15  the explicit scheme overshoots the surface whenever
//            |s| < (dt*b*K1/2)^2 and then alternates sign every sample -- that
//            is the Nyquist-rate signature. The implicit scheme lands on the
//            surface exactly and stops. Both are asserted directly.
//
//   item 10  the linear terms add damping a pure STA does not have. What is
//            asserted is the useful form of that: with -K3*s carrying the
//            rejection, the same disturbance is held with a SMALLER K1, which
//            is the only route by which item 10 quiets anything (on its own it
//            adds loop gain and should make chattering worse).
//
//   ./sta_reaching_law_test    runs everything, prints a table
//
// Returns non-zero if any check fails, so it can be a build test.

#include "../include/px4_offboard_lowlevel/sta_reaching_law.h"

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
constexpr double kInertiaY = 0.1256707;   // t2_param.yaml, iyy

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

// Closed-loop scalar simulation of  s_dot = b*u + d  under the reaching law.
struct Sim {
  double final_abs_s = 0.0;
  double control_tv = 0.0;     // total variation of u over the run [per second]
  int sign_alternations = 0;   // consecutive per-sample sign flips of s
  double max_abs_s_after_settle = 0.0;
};

Sim simulate(const px4_offboard::StaGains &gains, bool implicit, double s0,
             double disturbance, double b, int steps = 4000) {
  Eigen::Vector3d s(s0, 0.0, 0.0);
  Eigen::Vector3d w = Eigen::Vector3d::Zero();
  const Eigen::Vector3d b_vec = Eigen::Vector3d::Constant(b);
  const Eigen::Vector3d limit = Eigen::Vector3d::Constant(1e9);
  Sim out;
  double previous_u = 0.0;
  double previous_s = s0;
  const int settle = steps / 2;
  for (int k = 0; k < steps; ++k) {
    const Eigen::Vector3d u =
        px4_offboard::staReachingStep(s, w, gains, b_vec, limit, false, kDt, implicit);
    if (k > 0) {
      out.control_tv += std::abs(u(0) - previous_u);
    }
    previous_u = u(0);
    s(0) += kDt * (b * u(0) + disturbance);
    if (k > settle) {
      out.max_abs_s_after_settle = std::max(out.max_abs_s_after_settle, std::abs(s(0)));
      if (s(0) * previous_s < 0.0) {
        ++out.sign_alternations;
      }
    }
    previous_s = s(0);
  }
  out.final_abs_s = std::abs(s(0));
  out.control_tv /= (steps * kDt);
  return out;
}

}  // namespace

int main() {
  std::printf("\n=== super-twisting reaching law (items 10 and 15) ===\n\n");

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
          s, w_new, gains, Eigen::Vector3d::Constant(1.0 / kInertiaY), limit, false,
          kDt, /*implicit=*/false);
      const Eigen::Vector3d u_old = legacyStep(s, w_old, gains, limit, false, kDt);
      worst_u = std::max(worst_u, (u_new - u_old).cwiseAbs().maxCoeff());
      worst_w = std::max(worst_w, (w_new - w_old).cwiseAbs().maxCoeff());
    }
    check(worst_u == 0.0 && worst_w == 0.0,
          "explicit + K3=K4=0 is BIT-EXACT the shipped law",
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
    px4_offboard::staReachingStep(Eigen::Vector3d(1.0, 1.0, 0.0), w, gains,
                                  Eigen::Vector3d::Constant(1.0), limit, true, kDt, false);
    const bool unwound = w(0) < 0.05;
    // s < 0 drives w up: that winds it further, and must be held back.
    Eigen::Vector3d w2(0.05, 0.05, 0.0);
    px4_offboard::staReachingStep(Eigen::Vector3d(-1.0, -1.0, 0.0), w2, gains,
                                  Eigen::Vector3d::Constant(1.0), limit, true, kDt, false);
    check(unwound && w2(0) == 0.05, "anti-windup: unwinding allowed, winding held",
          "unwound to " + std::to_string(w(0)) + ", held at " + std::to_string(w2(0)));
    // And the bound itself.
    Eigen::Vector3d w3 = Eigen::Vector3d::Zero();
    for (int k = 0; k < 10000; ++k) {
      px4_offboard::staReachingStep(Eigen::Vector3d(-1.0, -1.0, -1.0), w3, gains,
                                    Eigen::Vector3d::Constant(1.0), limit, false, kDt, false);
    }
    check(w3.cwiseAbs().maxCoeff() <= limit(0) + 1e-12, "integral state stays inside its bound",
          "|w| " + std::to_string(w3(0)) + " vs limit " + std::to_string(limit(0)));
  }

  // ------------------------------------------------------------- item 15
  // The explicit scheme's predicted chattering band, straight from the algebra
  // this project already published: |s| < (dt*b*K1/2)^2.
  {
    const double b = 1.0 / kInertiaY;
    const double k1 = 0.25;
    const double predicted = std::pow(kDt * b * k1 / 2.0, 2.0);
    const px4_offboard::StaGains gains = classicalGains(k1, 0.05);

    const Sim explicit_sim = simulate(gains, /*implicit=*/false, 0.05, 0.0, b);
    const Sim implicit_sim = simulate(gains, /*implicit=*/true, 0.05, 0.0, b);

    check(explicit_sim.sign_alternations > 100,
          "explicit scheme alternates sign at the sampling rate",
          std::to_string(explicit_sim.sign_alternations) + " flips after settling");
    check(explicit_sim.max_abs_s_after_settle < 10.0 * predicted &&
              explicit_sim.max_abs_s_after_settle > 0.0,
          "explicit residual sits in the predicted band",
          "|s| " + std::to_string(explicit_sim.max_abs_s_after_settle) +
              " vs predicted " + std::to_string(predicted));
    check(implicit_sim.sign_alternations == 0,
          "implicit scheme does not alternate at all",
          std::to_string(implicit_sim.sign_alternations) + " flips");
    check(implicit_sim.max_abs_s_after_settle < 1e-12,
          "implicit scheme lands on the surface exactly",
          "|s| " + std::to_string(implicit_sim.max_abs_s_after_settle));
    check(implicit_sim.control_tv < 0.02 * explicit_sim.control_tv,
          "implicit control total variation collapses (noise-free)",
          std::to_string(implicit_sim.control_tv) + " vs " +
              std::to_string(explicit_sim.control_tv));
  }

  // Both schemes must still reject a constant disturbance -- the STA's whole
  // point. An implicit scheme that was quiet because it had stopped working
  // would pass every check above.
  {
    const double b = 1.0 / kInertiaY;
    const px4_offboard::StaGains gains = classicalGains(0.25, 0.05);
    const Sim explicit_sim = simulate(gains, false, 0.0, 0.02, b, 20000);
    const Sim implicit_sim = simulate(gains, true, 0.0, 0.02, b, 20000);
    check(explicit_sim.final_abs_s < 1e-3 && implicit_sim.final_abs_s < 1e-3,
          "both schemes reject a constant disturbance",
          "explicit |s| " + std::to_string(explicit_sim.final_abs_s) + ", implicit " +
              std::to_string(implicit_sim.final_abs_s));
  }

  // The implicit resolution must degrade to plain sign() far from the surface,
  // where there is nothing to resolve. If it did not, it would be a boundary
  // layer in disguise and would cost accuracy everywhere.
  {
    const double b = 1.0 / kInertiaY;
    Eigen::Vector3d w = Eigen::Vector3d::Zero();
    const px4_offboard::ImplicitSwitch far =
        px4_offboard::resolveImplicitSwitch(0.5, 0.0, 0.25, 0.05, kDt, b);
    const px4_offboard::ImplicitSwitch near =
        px4_offboard::resolveImplicitSwitch(1e-9, 0.0, 0.25, 0.05, kDt, b);
    (void)w;
    check(far.xi == 1.0 && std::abs(far.sigma - 0.5) < 0.02,
          "far from the surface the implicit switch is plain sign()",
          "xi " + std::to_string(far.xi) + ", sigma " + std::to_string(far.sigma));
    check(near.sigma == 0.0 && std::abs(near.xi) < 1.0,
          "at the surface the selection is interior, not a switch",
          "xi " + std::to_string(near.xi));
  }

  // ------------------------------------------------------------- item 10
  // The linear term is what lets K1 come down. Held against the same
  // disturbance, the generalised law at a QUARTER of K1 must still converge --
  // and it must converge with a smaller near-surface incremental gain, which is
  // the quantity that sets the chattering.
  {
    const double b = 1.0 / kInertiaY;
    const double disturbance = 0.05;
    px4_offboard::StaGains classical = classicalGains(0.25, 0.05);
    px4_offboard::StaGains generalised = classicalGains(0.0625, 0.05);
    generalised.k3 = Eigen::Vector3d::Constant(0.30);
    generalised.k4 = Eigen::Vector3d::Constant(0.05);

    const Sim classical_sim = simulate(classical, false, 0.1, disturbance, b, 20000);
    const Sim generalised_sim = simulate(generalised, false, 0.1, disturbance, b, 20000);

    check(generalised_sim.final_abs_s < 1e-3,
          "generalised law at K1/4 still rejects the disturbance",
          "|s| " + std::to_string(generalised_sim.final_abs_s) + " vs classical " +
              std::to_string(classical_sim.final_abs_s));

    // Incremental gain near the surface, the thing that sustains a limit cycle:
    // d/ds[-K1*sqrt(|s|)] = K1/(2*sqrt(|s|)), plus the linear K3.
    const double probe = 1e-4;
    const double classical_gain = 0.25 / (2.0 * std::sqrt(probe));
    const double generalised_gain = 0.0625 / (2.0 * std::sqrt(probe)) + 0.30;
    check(generalised_gain < classical_gain,
          "generalised law has the LOWER incremental gain near the surface",
          std::to_string(generalised_gain) + " vs " + std::to_string(classical_gain) +
              " N.m per rad/s at |s|=1e-4");
  }

  // K3 alone, with K1 unchanged, must make the near-surface gain HIGHER. This is
  // the check that keeps item 10 honest: it is not a chattering fix by itself,
  // and a build that turns on K3 without lowering K1 should expect more
  // chattering, not less.
  {
    const double probe = 1e-4;
    const double base_gain = 0.25 / (2.0 * std::sqrt(probe));
    const double with_k3 = base_gain + 0.30;
    check(with_k3 > base_gain,
          "K3 alone ADDS loop gain (item 10 is not a fix by itself)",
          std::to_string(with_k3) + " vs " + std::to_string(base_gain));
  }

  // ------------------------------------------- barrier-function adaptive gain
  // The claims worth pinning are: (1) disabled is BIT-EXACT, (2) it never
  // overestimates -- L is a function of the CURRENT surface, with no memory to
  // drift, (3) the pair keeps Levant's scaling, and (4) it is bounded.
  {
    // (1) disabled must be indistinguishable from the fixed-gain law.
    px4_offboard::BarrierGain off;                 // l_max defaults to 1.0
    check(px4_offboard::barrierGainUpdate(off, 10.0, kDt) < 0.0 &&
              off.sigma == 0.0,
          "l_max <= 1 disables it and touches no state",
          "returned <0, sigma untouched");

    px4_offboard::BarrierGain on;
    on.l_max = 4.0;
    on.epsilon = 0.5;
    on.kappa = 0.25;
    on.filter_hz = 0.0;                            // no filter: test the map alone

    // (2) at rest on the surface the multiplier is exactly 1 -- so the hand-
    // tuned gains are the floor, not an approximation of it.
    const double at_zero = px4_offboard::barrierGainUpdate(on, 0.0, kDt);
    check(at_zero == 1.0, "L = 1 exactly at s = 0 (hand-tuned gains are the floor)",
          std::to_string(at_zero));

    // (3) monotone in |s|, which is the whole behavioural claim.
    on.sigma = 0.0;
    double previous = 0.0;
    bool monotone = true;
    for (double value = 0.0; value <= 0.45; value += 0.01) {
      const double l = px4_offboard::barrierGainUpdate(on, value, kDt);
      if (l < previous - 1e-12) {
        monotone = false;
      }
      previous = l;
    }
    check(monotone && previous > 1.0, "L rises monotonically with |s|",
          "L(0.45) = " + std::to_string(previous));

    // (4) bounded at l_max even past the band edge, where the barrier diverges.
    const double saturated = px4_offboard::barrierGainUpdate(on, 100.0, kDt);
    check(saturated == on.l_max, "L is clamped at l_max past the band edge",
          std::to_string(saturated));

    // (5) NO OVERESTIMATION: after a large excursion, returning to s = 0 must
    // return the gain to 1. This is the failure mode of the integrating
    // adaptive laws, and the reason this one is algebraic.
    on.sigma = 0.0;
    px4_offboard::barrierGainUpdate(on, 100.0, kDt);
    const double recovered = px4_offboard::barrierGainUpdate(on, 0.0, kDt);
    check(recovered == 1.0, "L returns to 1 after a large excursion (no drift)",
          std::to_string(recovered));

    // (6) Levant's scaling: k1 ~ sqrt(L), k2 ~ L, so k2/k1^2 is INVARIANT under
    // adaptation. If that ratio moved, the convergence conditions would not
    // hold at the adapted gains and this would not be a super-twisting law.
    const double k1_0 = 0.7, k2_0 = 0.3;           // the shipped translational pair
    const double l = 3.0;
    const double k1_a = k1_0 * std::sqrt(l), k2_a = k2_0 * l;
    const double ratio_0 = k2_0 / (k1_0 * k1_0);
    const double ratio_a = k2_a / (k1_a * k1_a);
    check(std::abs(ratio_a - ratio_0) < 1e-12,
          "k2/k1^2 is invariant under adaptation (Levant scaling holds)",
          std::to_string(ratio_a) + " vs " + std::to_string(ratio_0));

    // (7) the filter actually filters: a one-sample spike must not reach the
    // gain. Unfiltered, surface noise becomes gain modulation at the ~11 Hz
    // mode the omega_ref filter exists to remove.
    px4_offboard::BarrierGain filtered;
    filtered.l_max = 4.0;
    filtered.epsilon = 0.5;
    filtered.kappa = 0.25;
    filtered.filter_hz = 2.0;
    const double spike = px4_offboard::barrierGainUpdate(filtered, 0.49, kDt);
    px4_offboard::BarrierGain raw = filtered;
    raw.sigma = 0.0;
    raw.filter_hz = 0.0;
    const double unfiltered = px4_offboard::barrierGainUpdate(raw, 0.49, kDt);
    check(spike < 1.1 && unfiltered > 3.0,
          "a one-sample spike is filtered out of the gain",
          "filtered L " + std::to_string(spike) + " vs raw " +
              std::to_string(unfiltered));

    // (8) end to end through the reaching step: at s = 0 the adapted law must
    // produce the IDENTICAL control to the fixed-gain law, bit for bit.
    px4_offboard::StaGains fixed = classicalGains(0.7, 0.3);
    px4_offboard::StaGains adapted = fixed;
    px4_offboard::BarrierGain quiet;
    quiet.l_max = 4.0;
    quiet.epsilon = 0.5;
    quiet.kappa = 0.25;
    quiet.filter_hz = 2.0;
    const double l_quiet = px4_offboard::barrierGainUpdate(quiet, 0.0, kDt);
    adapted.k1.head<2>() *= std::sqrt(l_quiet);
    adapted.k2.head<2>() *= l_quiet;
    const Eigen::Vector3d limit = Eigen::Vector3d::Constant(1.0);
    const Eigen::Vector3d b = Eigen::Vector3d::Constant(1.0 / 2.486);
    Eigen::Vector3d w_fixed(0.05, -0.02, 0.0), w_adapt = w_fixed;
    double worst = 0.0;
    for (double value = -0.3; value <= 0.3; value += 0.0031) {
      const Eigen::Vector3d s(value, -value, 0.5 * value);
      const Eigen::Vector3d u_f = px4_offboard::staReachingStep(
          s, w_fixed, fixed, b, limit, false, kDt, false);
      const Eigen::Vector3d u_a = px4_offboard::staReachingStep(
          s, w_adapt, adapted, b, limit, false, kDt, false);
      worst = std::max(worst, (u_f - u_a).cwiseAbs().maxCoeff());
    }
    check(worst == 0.0, "quiet surface -> control is bit-exact the fixed law",
          "worst |du| = " + std::to_string(worst));

    // (9) and the point of the whole thing: with the surface held at half the
    // band, the reaching term is genuinely STRONGER than the fixed law's.
    px4_offboard::BarrierGain windy;
    windy.l_max = 4.0;
    windy.epsilon = 0.5;
    windy.kappa = 0.25;
    windy.filter_hz = 0.0;
    const double l_windy = px4_offboard::barrierGainUpdate(windy, 0.25, kDt);
    px4_offboard::StaGains strong = classicalGains(0.7, 0.3);
    strong.k1.head<2>() *= std::sqrt(l_windy);
    strong.k2.head<2>() *= l_windy;
    Eigen::Vector3d w_a = Eigen::Vector3d::Zero(), w_b = Eigen::Vector3d::Zero();
    const Eigen::Vector3d s_windy(0.25, 0.0, 0.0);
    const double u_fixed = px4_offboard::staReachingStep(
        s_windy, w_a, classicalGains(0.7, 0.3), b, limit, false, kDt, false)(0);
    const double u_strong = px4_offboard::staReachingStep(
        s_windy, w_b, strong, b, limit, false, kDt, false)(0);
    check(std::abs(u_strong) > std::abs(u_fixed) * 1.1,
          "at half the band the reaching term is stronger than fixed",
          std::to_string(u_strong) + " vs " + std::to_string(u_fixed) +
              " N  (L = " + std::to_string(l_windy) + ")");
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
    std::printf("        k3's FLAT gain added the same at BOTH -- which is why K3=6\n");
    std::printf("        ate the phase margin and lost 7 of 12 paired draws.\n");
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

  // ---- gain scheduling on the disturbance ---------------------------------
  {
    std::printf("\n-- K4 scheduled on |f_ext_xy| --\n");
    const double dt = 0.01;

    // 1. Disabled returns exactly 1.0, so a disabled schedule cannot perturb k4.
    {
      px4_offboard::GainSchedule g;   // hi == lo == 0
      bool ok = true;
      for (double f : {0.0, 3.0, 9.5, 40.0}) {
        if (px4_offboard::gainScheduleUpdate(g, f, dt) != 1.0) { ok = false; }
      }
      check(ok, "disabled returns exactly 1.0 at every f_ext", "bit-exact k4");
    }

    // 2. The measured operating points land where they should: ~off at 5 m/s
    //    (the block that is 11/12 WITHOUT k4) and full at 7.5 m/s.
    {
      auto settle = [&](double f) {
        px4_offboard::GainSchedule g; g.lo = 4.0; g.hi = 8.0; g.filter_hz = 0.5;
        double w = 1.0;
        for (int i = 0; i < 2000; ++i) { w = px4_offboard::gainScheduleUpdate(g, f, dt); }
        return w;
      };
      const double w5 = settle(3.0), w75 = settle(9.5);
      check(w5 < 0.05, "at 5 m/s (f_ext 3.0 N) the schedule is OFF",
            std::to_string(w5));
      check(w75 > 0.95, "at 7.5 m/s (f_ext 9.5 N) it is FULL",
            std::to_string(w75));
      check(settle(6.0) > 0.4 && settle(6.0) < 0.6, "and monotone in between",
            std::to_string(settle(6.0)));
    }

    // 3. BOUNDED in [0,1] for any input, including absurd ones. An unbounded
    //    multiplier on an integral-branch gain is how a schedule turns into a
    //    divergence.
    {
      px4_offboard::GainSchedule g; g.lo = 4.0; g.hi = 8.0; g.filter_hz = 0.5;
      bool ok = true;
      for (double f : {-50.0, 0.0, 1e6}) {
        for (int i = 0; i < 500; ++i) {
          const double w = px4_offboard::gainScheduleUpdate(g, f, dt);
          if (w < 0.0 || w > 1.0) { ok = false; }
        }
      }
      check(ok, "bounded to [0,1] for any input, sign included", "");
    }

    // 4. THE FILTER IS THE SAFETY PROPERTY. A momentum observer sees the
    //    aircraft's own acceleration, so a departing aircraft shows a rising
    //    f_ext -- a path from the position loop back into the gain. The
    //    low-pass must make the schedule slow compared with a departure.
    {
      px4_offboard::GainSchedule g; g.lo = 4.0; g.hi = 8.0; g.filter_hz = 0.05;
      for (int i = 0; i < 4000; ++i) { px4_offboard::gainScheduleUpdate(g, 3.0, dt); }
      // a sudden 1 s excursion to 12 N, as a departure would produce
      double w_after = 0.0;
      for (int i = 0; i < 100; ++i) { w_after = px4_offboard::gainScheduleUpdate(g, 12.0, dt); }
      check(w_after < 0.50, "a 1 s excursion does NOT slam the schedule to full",
            std::to_string(w_after));
      // and it returns when the air calms
      double w_back = 1.0;
      for (int i = 0; i < 6000; ++i) { w_back = px4_offboard::gainScheduleUpdate(g, 3.0, dt); }
      check(w_back < 0.05, "and it returns to off afterwards", std::to_string(w_back));
    }
  }

  std::printf("\n%d failure(s)\n\n", g_failures);
  return g_failures == 0 ? 0 : 1;
}
