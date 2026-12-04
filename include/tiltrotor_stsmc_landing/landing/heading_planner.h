#ifndef LANDING_HEADING_PLANNER_H
#define LANDING_HEADING_PLANNER_H

// The heading the landing guidance asks for. ROS-free, tested offline
// (test/heading_planner_test.cpp).
//
//   platform  heading 0, the platform heading: every result before 1 Dec 2026
//   fixed     a given heading (the oracle arm: nose into the true wind)
//   wind      nose into the wind, its direction taken from the horizontal
//             external force the controller estimates (or from the lean)
//   free      no heading stiffness: the reference follows the measured heading,
//             so the airframe settles wherever its own yaw moments balance
//
// All modes start from the measured heading when the vehicle becomes airborne
// (no yaw on the pad), turn at a bounded rate, and hold once frozen (the commit
// descent and after).
//
// Why the wind mode turns SLOWLY on a FAST force direction. The T2 has about
// four to seven times more drag broadside than nose-on, so the force points
// further from the nose than the air does: near alignment the measured
// direction exaggerates the heading error by that ratio k. Following it at rate
// g gives e' = -g k e, which converges; a second slow lag in the loop (a long
// low-pass on the direction) caps the damping at 1/sqrt(k) and makes the
// heading swing. So the direction is filtered lightly and the heading itself is
// the slow element.

#include <algorithm>
#include <cmath>

#include <eigen3/Eigen/Eigen>

namespace landing {

enum class HeadingMode { kPlatform, kFixed, kWind, kFree };

struct HeadingPlannerConfig {
  HeadingMode mode = HeadingMode::kPlatform;
  double fixed_heading = 0.0;    // [rad] world ENU, mode kFixed
  double direction_tau = 0.3;    // [s] low-pass on the force VECTOR (its direction)
  double magnitude_tau = 2.0;    // [s] low-pass on the force vector used for the gate
  double force_on = 0.8;         // [N] follow the wind above this
  double force_off = 0.5;        // [N] hold the target below this (hysteresis)
  double gain = 0.3;             // [1/s] heading approach rate
  double rate_max = 25.0 * M_PI / 180.0;   // [rad/s]
  // Offline sweep (test/heading_planner_test.cpp plant, k = 7): gain 0.15/0.3/0.5
  // align in 12/7/5 s mean with 2/6.5/10 deg overshoot; a 1 s direction filter
  // instead of 0.3 s adds 3-4 deg of overshoot and of gust wander at every gain.
  // The wind mode may not open the descent gate before it has watched the
  // force this long: until the slow filter has risen, "not following" means
  // "not seen yet", not "no wind".
  double min_observe = 5.0;      // [s]
  // The descent gate compares against the SLOW target (the direction of the
  // magnitude_tau-filtered force), so gusts in the wind direction do not chatter it.
  double settle_tolerance = 15.0 * M_PI / 180.0;  // [rad]
};

inline double wrapAngle(double a) {
  a = std::fmod(a + M_PI, 2.0 * M_PI);
  if (a < 0.0) a += 2.0 * M_PI;
  return a - M_PI;
}

inline double yawOfRotation(const Eigen::Matrix3d &R) { return std::atan2(R(1, 0), R(0, 0)); }

class HeadingPlanner {
 public:
  explicit HeadingPlanner(const HeadingPlannerConfig &config = HeadingPlannerConfig())
      : config_(config) {}

  const HeadingPlannerConfig &config() const { return config_; }
  bool enabled() const { return config_.mode != HeadingMode::kPlatform; }

  // One cycle.
  //   force_W        horizontal external force on the vehicle [N], world ENU
  //                  (it points DOWNWIND); force_valid false = none available
  //   measured_yaw   [rad] world ENU
  //   airborne       until true the planner holds the measured heading
  //   freeze         hold the current reference (commit descent and after)
  void update(const Eigen::Vector2d &force_W, bool force_valid, double measured_yaw,
              bool airborne, bool freeze, double dt) {
    if (config_.mode == HeadingMode::kPlatform) {
      reference_ = target_ = target_slow_ = 0.0;
      return;
    }
    if (!started_) {
      // Track the measured heading until airborne, so the turn starts from where
      // the vehicle actually is and nothing yaws on the pad.
      reference_ = target_ = target_slow_ = wrapAngle(measured_yaw);
      if (!airborne) {
        return;
      }
      started_ = true;
      observed_ = 0.0;
    }
    if (freeze) {
      return;
    }
    observed_ += dt;
    if (force_valid && dt > 0.0) {
      const double a_dir = std::min(1.0, dt / std::max(config_.direction_tau, dt));
      const double a_mag = std::min(1.0, dt / std::max(config_.magnitude_tau, dt));
      if (!force_init_) {
        force_dir_ = force_mag_ = force_W;
        force_init_ = true;
      } else {
        force_dir_ += a_dir * (force_W - force_dir_);
        force_mag_ += a_mag * (force_W - force_mag_);
      }
    }
    switch (config_.mode) {
      case HeadingMode::kFree:
        reference_ = target_ = wrapAngle(measured_yaw);
        return;
      case HeadingMode::kFixed:
        target_ = target_slow_ = wrapAngle(config_.fixed_heading);
        break;
      case HeadingMode::kWind: {
        const double magnitude = force_mag_.norm();
        if (!following_ && magnitude > config_.force_on) following_ = true;
        if (following_ && magnitude < config_.force_off) following_ = false;
        if (following_ && force_dir_.norm() > 1e-6) {
          target_ = std::atan2(-force_dir_.y(), -force_dir_.x());  // nose toward the source
          target_slow_ = std::atan2(-force_mag_.y(), -force_mag_.x());
        }
        break;
      }
      case HeadingMode::kPlatform:
        break;
    }
    const double error = wrapAngle(target_ - reference_);
    const double rate = std::clamp(config_.gain * error, -config_.rate_max, config_.rate_max);
    // Never step past the target in one cycle.
    const double step = std::abs(rate * dt) > std::abs(error) ? error : rate * dt;
    reference_ = wrapAngle(reference_ + step);
  }

  double reference() const { return reference_; }
  double target() const { return target_; }
  double targetSlow() const { return target_slow_; }
  bool following() const { return following_; }
  bool started() const { return started_; }

  // Aligned enough to start the descent: the reference is at its target and the
  // vehicle at its reference. Always true for platform and free.
  bool settled(double measured_yaw) const {
    if (config_.mode == HeadingMode::kPlatform || config_.mode == HeadingMode::kFree) {
      return true;
    }
    if (config_.mode == HeadingMode::kWind && observed_ < config_.min_observe) {
      return false;
    }
    return started_ &&
           std::abs(wrapAngle(target_slow_ - reference_)) < config_.settle_tolerance &&
           std::abs(wrapAngle(measured_yaw - reference_)) < config_.settle_tolerance;
  }

  // A new landing attempt (offboard re-engaged): start over from the measured heading.
  void restart() {
    started_ = false;
    following_ = false;
    force_init_ = false;
  }

 private:
  HeadingPlannerConfig config_;
  double reference_ = 0.0;
  double target_ = 0.0;
  double target_slow_ = 0.0;
  bool started_ = false;
  bool following_ = false;
  bool force_init_ = false;
  double observed_ = 0.0;
  Eigen::Vector2d force_dir_ = Eigen::Vector2d::Zero();
  Eigen::Vector2d force_mag_ = Eigen::Vector2d::Zero();
};

// The horizontal wind force on a controller that publishes no estimate (PX4),
// from the thrust it applies. m a = F_thrust + F_wind, so the lean alone
// (-F_thrust) equals the wind only when the aircraft does not accelerate; while
// it manoeuvres the lean reads its own manoeuvre as wind, and a heading that
// follows it yaws with the manoeuvre (on PX4: a yaw/position limit cycle).
// The momentum form, as in the controllers' own observers:
//   f_hat = K ( m (v - v0) - integral of (F_thrust + f_hat) dt )
//   =>  f_hat_dot = K (F_wind - f_hat)
// needs no acceleration, and a constant velocity bias cancels in v - v0.
class LeanWindObserver {
 public:
  explicit LeanWindObserver(double gain = 1.0) : gain_(gain) {}

  //   thrust_xy  horizontal force the vehicle applies [N], world ENU
  //   velocity   horizontal velocity [m/s], world ENU
  //   mass       [kg]
  const Eigen::Vector2d &update(const Eigen::Vector2d &thrust_xy, const Eigen::Vector2d &velocity,
                                double mass, double dt) {
    if (!init_) {
      v0_ = velocity;
      integral_.setZero();
      estimate_ = -thrust_xy;  // start from the steady-state answer
      // Consistent with that start: f_hat = K (0 - integral) => integral = -f_hat / K.
      integral_ = -estimate_ / std::max(gain_, 1e-6);
      init_ = true;
      return estimate_;
    }
    integral_ += (thrust_xy + estimate_) * dt;
    estimate_ = gain_ * (mass * (velocity - v0_) - integral_);
    return estimate_;
  }

  void reset() { init_ = false; }
  bool initialised() const { return init_; }
  const Eigen::Vector2d &estimate() const { return estimate_; }

 private:
  double gain_;
  bool init_ = false;
  Eigen::Vector2d v0_ = Eigen::Vector2d::Zero();
  Eigen::Vector2d integral_ = Eigen::Vector2d::Zero();
  Eigen::Vector2d estimate_ = Eigen::Vector2d::Zero();
};

}  // namespace landing

#endif  // LANDING_HEADING_PLANNER_H
