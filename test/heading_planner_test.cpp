// Offline checks for the landing heading planner (landing/heading_planner.h).
//
//   ./heading_planner_test
//
// The wind cases close the loop through a synthetic plant: the vehicle's yaw
// follows the reference through a lag, the wind force comes from quadratic body
// drag that is 7x larger broadside than nose-on (plant v3: Cd*A 0.178 / 0.025
// m^2) plus isotropic rotor drag, and the planner sees it through a first-order
// observer with gusts and noise. Returns non-zero if any check fails.

#include "tiltrotor_stsmc_landing/landing/heading_planner.h"

#include <cmath>
#include <cstdio>
#include <random>
#include <string>

namespace {

int g_failures = 0;

void check(bool condition, const std::string &name, const std::string &detail = "") {
  std::printf("%-6s %-62s %s\n", condition ? "ok" : "FAIL", name.c_str(), detail.c_str());
  if (!condition) ++g_failures;
}

constexpr double kDt = 0.01;
constexpr double kDeg = M_PI / 180.0;

struct Plant {
  double cda_x = 0.025, cda_y = 0.178;  // body drag areas [m^2]
  double rotor_drag = 0.167;            // [N per m/s], isotropic
  double yaw_tau = 0.4;                 // vehicle heading lag behind the reference [s]
  double yaw_rate_max = 30.0 * kDeg;
  double observer_tau = 1.0;            // force observer bandwidth 1 rad/s
  double noise = 0.2;                   // [N] white, per axis
  double gust = 0.3;                    // relative speed gust (OU, 2 s)
  double dir_gust = 10.0 * kDeg;        // source-direction wander (OU, 2 s)
};

// Wind from `source` (the direction the air comes FROM, world ENU) at `speed`.
Eigen::Vector2d windForce(const Plant &p, double source, double speed, double yaw) {
  const double beta = source - yaw;  // source relative to the nose
  const Eigen::Vector2d v_air(-speed * std::cos(beta), -speed * std::sin(beta));  // body
  const double q = 0.5 * 1.225 * v_air.norm();
  Eigen::Vector2d f_b(q * p.cda_x * v_air.x(), q * p.cda_y * v_air.y());
  f_b += p.rotor_drag * v_air;
  const double c = std::cos(yaw), s = std::sin(yaw);
  return Eigen::Vector2d(c * f_b.x() - s * f_b.y(), s * f_b.x() + c * f_b.y());
}

struct Run {
  double final_error = 0.0;  // mean |yaw - source| over the last 10 s [rad]
  double wander = 0.0;       // RMS of yaw - source over the last 10 s [rad]
  double overshoot = 0.0;    // largest excursion past the source, opposite side to the start [rad]
  double t_settle = -1.0;    // first time settled() held 2 s [s]
  double max_rate = 0.0;     // of the reference [rad/s]
};

Run fly(landing::HeadingPlanner planner, const Plant &p, double source, double speed,
        double yaw0, double duration, unsigned seed = 1) {
  std::mt19937 rng(seed);
  std::normal_distribution<double> n01(0.0, 1.0);
  double yaw = yaw0, gust = 0.0, dgust = 0.0;
  Eigen::Vector2d f_obs = Eigen::Vector2d::Zero();
  Run r;
  const double side0 = landing::wrapAngle(yaw0 - source);
  double settled_for = 0.0, ss = 0.0, sa = 0.0;
  int n = 0;
  double prev_ref = yaw0;
  for (double t = 0.0; t < duration; t += kDt) {
    gust += -gust / 2.0 * kDt + p.gust * std::sqrt(2.0 * kDt / 2.0) * n01(rng);
    dgust += -dgust / 2.0 * kDt + p.dir_gust * std::sqrt(2.0 * kDt / 2.0) * n01(rng);
    const Eigen::Vector2d f = windForce(p, source + dgust, speed * (1.0 + gust), yaw);
    f_obs += kDt / p.observer_tau * (f - f_obs);
    const Eigen::Vector2d meas = f_obs + p.noise * Eigen::Vector2d(n01(rng), n01(rng));
    planner.update(meas, true, yaw, true, false, kDt);
    if (t > 0.05) r.max_rate = std::max(r.max_rate, std::abs(landing::wrapAngle(planner.reference() - prev_ref)) / kDt);
    prev_ref = planner.reference();
    const double rate = std::clamp(landing::wrapAngle(planner.reference() - yaw) / p.yaw_tau,
                                   -p.yaw_rate_max, p.yaw_rate_max);
    yaw = landing::wrapAngle(yaw + rate * kDt);
    const double e = landing::wrapAngle(yaw - source);
    if (side0 != 0.0 && e * side0 < 0.0) r.overshoot = std::max(r.overshoot, std::abs(e));
    settled_for = planner.settled(yaw) ? settled_for + kDt : 0.0;
    if (r.t_settle < 0.0 && settled_for >= 2.0) r.t_settle = t - 2.0;
    if (t > duration - 10.0) {
      sa += std::abs(e);
      ss += e * e;
      ++n;
    }
  }
  r.final_error = sa / n;
  r.wander = std::sqrt(ss / n);
  return r;
}

landing::HeadingPlannerConfig windConfig() {
  landing::HeadingPlannerConfig c;
  c.mode = landing::HeadingMode::kWind;
  return c;
}

}  // namespace

int main() {
  std::printf("\n=== heading planner ===\n\n");
  const Plant plant;
  const Eigen::Vector2d f(3.0, -2.0);

  {  // platform: exactly 0, always
    landing::HeadingPlanner h;
    bool zero = true;
    for (int k = 0; k < 500; ++k) {
      h.update(f, true, 1.3, k > 100, false, kDt);
      zero = zero && h.reference() == 0.0 && h.target() == 0.0;
    }
    check(zero && !h.enabled() && h.settled(2.0), "platform mode: reference exactly 0, always settled");
  }

  {  // nothing turns on the pad
    landing::HeadingPlanner h(windConfig());
    for (int k = 0; k < 500; ++k) h.update(f, true, 0.7, false, false, kDt);
    check(std::abs(h.reference() - 0.7) < 1e-12 && !h.started(),
          "before airborne: reference = measured heading, no turn");
  }

  {  // free: follows the measured heading, holds when frozen
    landing::HeadingPlannerConfig c;
    c.mode = landing::HeadingMode::kFree;
    landing::HeadingPlanner h(c);
    bool follows = true;
    for (int k = 0; k < 300; ++k) {
      const double yaw = landing::wrapAngle(0.01 * k);
      h.update(f, true, yaw, true, false, kDt);
      follows = follows && std::abs(h.reference() - yaw) < 1e-12;
    }
    const double held = h.reference();
    for (int k = 0; k < 300; ++k) h.update(f, true, -2.0, true, true, kDt);
    check(follows && h.reference() == held && h.settled(-1.0),
          "free mode: reference = measured heading; frozen it holds");
  }

  {  // fixed: reaches the target at the bounded rate, across +-180
    landing::HeadingPlannerConfig c;
    c.mode = landing::HeadingMode::kFixed;
    c.fixed_heading = -170.0 * kDeg;
    landing::HeadingPlanner h(c);
    double max_step = 0.0, prev = 170.0 * kDeg;
    bool settled_early = false;
    for (int k = 0; k < 3000; ++k) {
      h.update(f, true, h.started() ? h.reference() : 170.0 * kDeg, true, false, kDt);
      if (k == 50) settled_early = h.settled(h.reference());
      max_step = std::max(max_step, std::abs(landing::wrapAngle(h.reference() - prev)));
      prev = h.reference();
    }
    check(std::abs(landing::wrapAngle(h.reference() + 170.0 * kDeg)) < 0.5 * kDeg &&
              max_step < 1.0 * kDeg,
          "fixed mode: reaches the target the SHORT way across +-180");
    check(max_step <= c.rate_max * kDt + 1e-12, "fixed mode: reference rate <= rate_max",
          std::to_string(max_step / kDt / kDeg) + " deg/s");
    check(!settled_early && h.settled(h.reference()), "settled() false mid-turn, true after");
  }

  {  // the wind mode does not open the descent gate before it has watched the force
    landing::HeadingPlanner h(windConfig());
    bool early = false;
    for (int k = 0; k < 400; ++k) {  // 4 s, a steady 0.1 N: "no wind" yet
      h.update(Eigen::Vector2d(0.1, 0.0), true, 0.0, true, false, kDt);
      early = early || h.settled(0.0);
    }
    for (int k = 0; k < 200; ++k) h.update(Eigen::Vector2d(0.1, 0.0), true, 0.0, true, false, kDt);
    check(!early && h.settled(0.0), "wind mode: gate shut for min_observe, then open in calm air");
  }

  {  // frozen: the reference holds even with a target elsewhere
    landing::HeadingPlannerConfig c;
    c.mode = landing::HeadingMode::kFixed;
    c.fixed_heading = 1.0;
    landing::HeadingPlanner h(c);
    for (int k = 0; k < 100; ++k) h.update(f, true, 0.0, true, false, kDt);
    const double held = h.reference();
    for (int k = 0; k < 1000; ++k) h.update(f, true, 0.0, true, true, kDt);
    check(h.reference() == held && held > 0.0 && held < 1.0, "frozen: reference holds mid-turn");
  }

  {  // light wind: below the gate nothing moves
    landing::HeadingPlanner h(windConfig());
    const Run r = fly(h, plant, 90.0 * kDeg, 1.0, 0.0, 40.0);
    // fly() reports the error to the source; here the vehicle must STAY at 0.
    landing::HeadingPlanner h2(windConfig());
    double yaw = 0.0;
    for (int k = 0; k < 4000; ++k) {
      h2.update(windForce(plant, 90.0 * kDeg, 1.0, yaw), true, yaw, true, false, kDt);
      yaw = h2.reference();
    }
    check(!h2.following() && std::abs(yaw) < 1e-12, "1 m/s side wind (below the gate): heading held",
          "force " + std::to_string(windForce(plant, 90.0 * kDeg, 1.0, 0.0).norm()) + " N");
    (void)r;
  }

  {  // a force that dies away: the target holds, no spin
    landing::HeadingPlanner h(windConfig());
    double yaw = 0.0;
    for (int k = 0; k < 3000; ++k) {
      h.update(windForce(plant, 90.0 * kDeg, 6.0, yaw), true, yaw, true, false, kDt);
      yaw = h.reference();
    }
    const double before = h.reference();
    for (int k = 0; k < 3000; ++k) h.update(Eigen::Vector2d::Zero(), true, yaw, true, false, kDt);
    check(!h.following() && std::abs(h.reference() - before) < 2.0 * kDeg,
          "wind dies: gate opens, heading holds where it was");
  }

  // Closed loop. Source = where the air comes FROM; start heading 0.
  // (a) Clean: observer lag only -- convergence, overshoot, time to align.
  Plant clean = plant;
  clean.noise = clean.gust = clean.dir_gust = 0.0;
  std::printf("\n  clean: k = %.1f broadside/nose-on, observer 1 rad/s\n", plant.cda_y / plant.cda_x);
  std::printf("  %6s %6s | %8s %8s %8s %9s\n", "speed", "source", "settle", "final", "overshoot", "max rate");
  bool c_conv = true, c_over = true, c_time = true;
  for (double speed : {3.0, 6.0, 9.0}) {
    for (double src_deg : {45.0, 90.0, 135.0, 179.0, -100.0}) {
      const Run r = fly(landing::HeadingPlanner(windConfig()), clean, src_deg * kDeg, speed, 0.0, 60.0);
      std::printf("  %6.1f %6.0f | %7.1fs %7.2f\u00b0 %7.1f\u00b0 %7.1f\u00b0/s\n", speed, src_deg,
                  r.t_settle, r.final_error / kDeg, r.overshoot / kDeg, r.max_rate / kDeg);
      // A 3 m/s tailwind stays below the 0.8 N gate (0.6 N nose-on): the heading
      // is held, which is fine -- tail-on is already the low-drag axis.
      const bool below_gate = speed < 4.0 && std::abs(src_deg) > 170.0;
      c_conv = c_conv && (below_gate ? r.final_error > 170.0 * kDeg : r.final_error < 2.0 * kDeg);
      c_over = c_over && r.overshoot < 20.0 * kDeg && r.max_rate <= 25.0 * kDeg + 1e-6;
      c_time = c_time && r.t_settle >= 0.0 && r.t_settle < 20.0;
    }
  }
  check(c_conv, "clean, 3-9 m/s, 5 directions: final error < 2 deg (3 m/s tailwind held)");
  check(c_over, "... overshoot < 20 deg, reference rate <= 25 deg/s");
  check(c_time, "... settled (descent gate open) within 20 s");

  // (b) Gusty: 30 % speed gusts, 10 deg direction wander, 0.2 N noise. Judged per
  // wind speed: the side force a heading error costs grows as V^2, while at 3 m/s
  // the force (0.6-1.5 N) is barely above the noise and the heading wanders more.
  bool g_settle = true, g_rms = true;
  double worst_settle = 0.0;
  for (double speed : {3.0, 6.0, 9.0}) {
    double worst_rms = 0.0;
    for (double src_deg : {45.0, 90.0, 135.0, 179.0, -100.0}) {
      for (unsigned seed : {1u, 2u, 3u}) {
        const Run r = fly(landing::HeadingPlanner(windConfig()), plant, src_deg * kDeg, speed, 0.0,
                          60.0, seed);
        worst_rms = std::max(worst_rms, r.wander);
        worst_settle = std::max(worst_settle, r.t_settle);
        g_settle = g_settle && r.t_settle >= 0.0 && r.t_settle < 30.0;
      }
    }
    const double limit = speed < 4.0 ? 20.0 : 12.0;
    g_rms = g_rms && worst_rms < limit * kDeg;
    std::printf("  gusty %.0f m/s: worst RMS heading error about the mean wind %.1f deg (limit %.0f)\n",
                speed, worst_rms / kDeg, limit);
  }
  check(g_rms, "gusty, 15 cases per speed: RMS heading wander within limit",
        "(the wind itself wanders 10 deg)");
  check(g_settle, "... descent gate opens within 30 s", std::to_string(worst_settle) + " s worst");

  {  // the ratio is what limits damping: a 4x airframe (plant v1) also converges
    Plant p1 = plant;
    p1.cda_x = 0.045;
    p1.noise = p1.gust = p1.dir_gust = 0.0;
    const Run r = fly(landing::HeadingPlanner(windConfig()), p1, 120.0 * kDeg, 9.0, 0.0, 60.0);
    check(r.final_error < 2.0 * kDeg && r.overshoot < 20.0 * kDeg,
          "k = 4 airframe (plant v1 drag), clean: converges",
          std::to_string(r.final_error / kDeg) + " deg, overshoot " +
              std::to_string(r.overshoot / kDeg) + " deg");
  }

  {  // LeanWindObserver: the lean corrected for the vehicle's own acceleration.
    // A vehicle in a steady 3 N wind (+x) oscillating +-1 m at 0.3 Hz (the PX4 limit
    // cycle's scale): the lean swings with the manoeuvre, the observer does not.
    const double m = 2.4864, wind = 3.0, w = 2.0 * M_PI * 0.3, amp = 1.0;
    landing::LeanWindObserver obs(1.0);
    double lean_err = 0.0, obs_err = 0.0, lean_ang = 0.0, obs_ang = 0.0;
    const Eigen::Vector2d bias(0.2, -0.15);  // constant velocity bias
    for (int k = 0; k < 6000; ++k) {
      const double t = k * kDt;
      const Eigen::Vector2d v(amp * w * std::cos(w * t), 0.5 * amp * w * std::sin(w * t));
      const Eigen::Vector2d a(-amp * w * w * std::sin(w * t), 0.5 * amp * w * w * std::cos(w * t));
      const Eigen::Vector2d thrust = m * a - Eigen::Vector2d(wind, 0.0);  // m a = T + F_wind
      const Eigen::Vector2d f = obs.update(thrust, v + bias, m, kDt);
      if (t > 10.0) {
        const Eigen::Vector2d lean = -thrust;
        lean_err = std::max(lean_err, (lean - Eigen::Vector2d(wind, 0.0)).norm());
        obs_err = std::max(obs_err, (f - Eigen::Vector2d(wind, 0.0)).norm());
        lean_ang = std::max(lean_ang, std::abs(std::atan2(lean.y(), lean.x())));
        obs_ang = std::max(obs_ang, std::abs(std::atan2(f.y(), f.x())));
      }
    }
    check(obs_err < 0.05 && obs_ang < 1.0 * kDeg,
          "lean observer: manoeuvring vehicle, wind direction held",
          "lean swings " + std::to_string(lean_ang / kDeg) + " deg (" + std::to_string(lean_err) +
              " N), observer " + std::to_string(obs_ang / kDeg) + " deg (" +
              std::to_string(obs_err) + " N)");
    // Step in the wind: first order at the gain, 63% after 1 s.
    landing::LeanWindObserver o2(1.0);
    double f1 = 0.0;
    for (int k = 0; k <= 400; ++k) {
      const double fw = k * kDt < 1.0 ? 0.0 : 4.0;
      const Eigen::Vector2d f = o2.update(Eigen::Vector2d(-fw, 0.0), Eigen::Vector2d::Zero(), m, kDt);
      if (k == 200) f1 = f.x();
    }
    check(std::abs(f1 - 4.0 * (1.0 - std::exp(-1.0))) < 0.1, "lean observer: 1 rad/s step response",
          std::to_string(f1) + " N after 1 s (expect 2.53)");
  }

  std::printf("\n%s: %d failure(s)\n", g_failures == 0 ? "PASS" : "FAIL", g_failures);
  return g_failures == 0 ? 0 : 1;
}
