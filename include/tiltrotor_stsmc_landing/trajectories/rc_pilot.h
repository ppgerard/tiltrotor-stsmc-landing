#ifndef TILTROTOR_STSMC_LANDING_RC_PILOT_H
#define TILTROTOR_STSMC_LANDING_RC_PILOT_H

// RC pilot mode: the reference a pilot flies with the sticks, as PX4 Position mode
// does (design: docs/knowledge/rc-pilot-mode.md in the workspace, reviewed 6 Dec 2026).
//
//   sticks -> deadzone and expo (PX4's formulas) -> forward/right/up speed and yaw
//   rate -> ENU velocity command in the frame of the REFERENCE heading -> the
//   guidance's jerk-limited ReferenceModel -> reference velocity and acceleration;
//   the position reference is their integral. Centred sticks command zero
//   velocity: the reference decelerates and holds where it stops.
//
// Stale or invalid sticks are treated as centred. The reference stays inside a
// cylinder around the engagement point and an altitude band: the velocity command
// toward a bound is limited to what the acceleration limit can stop before it, and
// the position is clamped as a last guard.
//
// ROS-free (px4_frame_conversions.h is used for its Eigen functions only), so the
// mapping is checked offline: test/rc_pilot_test.cpp.

#include <algorithm>
#include <cmath>

#include <eigen3/Eigen/Eigen>

#include "tiltrotor_stsmc_landing/common/px4_frame_conversions.h"
#include "tiltrotor_stsmc_landing/landing/reference_model.h"

namespace rc_pilot {

struct Config {
  double deadzone = 0.1;          // stick fraction, every stick (PX4 MPC_HOLD_DZ on the T2)
  double expo_xy = 0.6;           // PX4 MPC_XY_MAN_EXPO
  double expo_z = 0.6;            // PX4 MPC_Z_MAN_EXPO
  double expo_yaw = 0.6;          // PX4 MPC_YAW_EXPO
  double max_velocity_xy = 2.0;   // [m/s]
  double max_velocity_up = 1.0;   // [m/s]
  double max_velocity_down = 0.7; // [m/s]
  double max_yaw_rate = 45.0 * M_PI / 180.0;  // [rad/s]
  // The yaw rate ramps instead of stepping: tilt yaw is the T2's weakest axis, and a 45 deg/s rate step made the
  // geometric STSMC overshoot 85 deg in SITL (6 Dec). The landing guidance turns at <= 25 deg/s, smoothly.
  double max_yaw_acceleration = 30.0 * M_PI / 180.0;  // [rad/s^2]
  double max_acceleration_xy = 2.0;  // [m/s^2]
  double max_acceleration_z = 1.5;   // [m/s^2]
  double max_jerk_xy = 4.0;          // [m/s^3]
  double max_jerk_z = 4.0;           // [m/s^3]
  double reference_bandwidth = 8.0;  // [rad/s] ReferenceModel omega (the guidance's value)
  double max_radius = 15.0;          // [m] around the engagement point
  double min_altitude = 0.8;         // [m] local z (ENU, EKF origin = ground at power-up)
  double max_altitude = 10.0;        // [m]
  double stale_seconds = 0.3;        // sticks older than this are centred
};

struct Sticks {
  double roll = 0.0;      // + right
  double pitch = 0.0;     // + forward
  double yaw = 0.0;       // + clockwise from above
  double throttle = 0.0;  // + up, 0 = centre
  bool valid = false;
  double age_seconds = 1e9;
};

// PX4's mathlib::expo_deadzone: deadzone removed and rescaled, then the cubic expo.
inline double expoDeadzone(double value, double deadzone, double expo) {
  const double x = std::clamp(value, -1.0, 1.0);
  const double dz = std::clamp(deadzone, 0.0, 0.99);
  const double e = std::clamp(expo, 0.0, 1.0);
  const double d = std::abs(x) > dz ? (x - std::copysign(dz, x)) / (1.0 - dz) : 0.0;
  return (1.0 - e) * d + e * d * d * d;
}

class RcPilot {
 public:
  explicit RcPilot(const Config &config) : config_(config) {
    model_.configure(config_.reference_bandwidth, 1.0);
    limits_.max_velocity_xy = config_.max_velocity_xy;
    limits_.max_velocity_z = std::max(config_.max_velocity_up, config_.max_velocity_down);
    limits_.max_acceleration_xy = config_.max_acceleration_xy;
    limits_.max_acceleration_z = config_.max_acceleration_z;
    limits_.max_jerk_xy = config_.max_jerk_xy;
    limits_.max_jerk_z = config_.max_jerk_z;
  }

  // Latch the reference on the vehicle at engagement, so the handover is a no-op.
  // The vehicle's velocity seeds the reference (clamped to the limits): engaging
  // while moving decelerates smoothly instead of commanding a stop.
  void engage(const Eigen::Vector3d &position_W, const Eigen::Vector3d &velocity_W, double yaw_W) {
    position_ = position_W;
    centre_ = position_W.head<2>();
    yaw_ = yaw_W;
    yaw_rate_ = 0.0;
    // A band that excludes the engagement point would step the reference: widen it to include it.
    floor_ = std::min(config_.min_altitude, position_W(2));
    ceiling_ = std::max(config_.max_altitude, position_W(2));
    Eigen::Vector3d v = velocity_W;
    const double vxy = v.head<2>().norm();
    if (vxy > config_.max_velocity_xy) {
      v.head<2>() *= config_.max_velocity_xy / vxy;
    }
    v(2) = std::clamp(v(2), -config_.max_velocity_down, config_.max_velocity_up);
    model_.reset(v, Eigen::Vector3d::Zero());
    engaged_ = true;
  }

  void step(const Sticks &in, double dt) {
    if (!engaged_ || dt <= 0.0) {
      return;
    }
    Sticks s = in;
    stale_ = !s.valid || !(s.age_seconds <= config_.stale_seconds) || !std::isfinite(s.roll) ||
             !std::isfinite(s.pitch) || !std::isfinite(s.yaw) || !std::isfinite(s.throttle);
    if (stale_) {
      s.roll = s.pitch = s.yaw = s.throttle = 0.0;
    }

    double forward = expoDeadzone(s.pitch, config_.deadzone, config_.expo_xy) * config_.max_velocity_xy;
    double right = expoDeadzone(s.roll, config_.deadzone, config_.expo_xy) * config_.max_velocity_xy;
    const double planar = std::hypot(forward, right);
    if (planar > config_.max_velocity_xy) {  // diagonal stick: limit the norm, as PX4
      forward *= config_.max_velocity_xy / planar;
      right *= config_.max_velocity_xy / planar;
    }
    const double t = expoDeadzone(s.throttle, config_.deadzone, config_.expo_z);
    const double up = t >= 0.0 ? t * config_.max_velocity_up : t * config_.max_velocity_down;

    const double yaw_rate_command = px4_frames::stickYawRateToENU(
        expoDeadzone(s.yaw, config_.deadzone, config_.expo_yaw) * config_.max_yaw_rate);
    const double step_max = config_.max_yaw_acceleration * dt;
    yaw_rate_ += std::clamp(yaw_rate_command - yaw_rate_, -step_max, step_max);
    yaw_ = std::remainder(yaw_ + yaw_rate_ * dt, 2.0 * M_PI);

    Eigen::Vector3d command = px4_frames::stickVelocityToENU(forward, right, up, yaw_);
    limitTowardBounds(command);
    model_.update(command, limits_, dt);
    position_ += model_.velocity() * dt;
    clampToBounds();
  }

  bool engaged() const { return engaged_; }
  void disengage() { engaged_ = false; }
  bool stale() const { return stale_; }
  const Eigen::Vector3d &position() const { return position_; }
  const Eigen::Vector3d &velocity() const { return model_.velocity(); }
  const Eigen::Vector3d &acceleration() const { return model_.acceleration(); }
  double yaw() const { return yaw_; }
  double yawRate() const { return yaw_rate_; }
  const Eigen::Vector2d &centre() const { return centre_; }

 private:
  // Toward a bound, the speed is limited to what the acceleration limit stops in
  // the distance left: v <= sqrt(2 a d). Away from it, nothing changes.
  void limitTowardBounds(Eigen::Vector3d &command) const {
    const Eigen::Vector2d offset = position_.head<2>() - centre_;
    const double r = offset.norm();
    if (r > 1e-6) {
      const Eigen::Vector2d u = offset / r;
      const double outward = command.head<2>().dot(u);
      const double allowed = std::sqrt(2.0 * config_.max_acceleration_xy * std::max(0.0, config_.max_radius - r));
      if (outward > allowed) {
        command.head<2>() -= (outward - allowed) * u;
      }
    }
    const double up_allowed = std::sqrt(2.0 * config_.max_acceleration_z * std::max(0.0, ceiling_ - position_(2)));
    const double down_allowed = std::sqrt(2.0 * config_.max_acceleration_z * std::max(0.0, position_(2) - floor_));
    command(2) = std::clamp(command(2), -down_allowed, up_allowed);
  }

  // Last guard: the reference never leaves the cylinder and the band. The model's
  // lag can carry it a few centimetres past the braking curve; here the outward
  // part of the reference velocity is removed so it does not keep pushing.
  void clampToBounds() {
    bool clamped = false;
    Eigen::Vector3d v = model_.velocity();
    const Eigen::Vector2d offset = position_.head<2>() - centre_;
    const double r = offset.norm();
    if (r > config_.max_radius) {
      const Eigen::Vector2d u = offset / r;
      position_.head<2>() = centre_ + u * config_.max_radius;
      const double outward = v.head<2>().dot(u);
      if (outward > 0.0) {
        v.head<2>() -= outward * u;
      }
      clamped = true;
    }
    if (position_(2) > ceiling_ || position_(2) < floor_) {
      const bool above = position_(2) > ceiling_;
      position_(2) = std::clamp(position_(2), floor_, ceiling_);
      if ((above && v(2) > 0.0) || (!above && v(2) < 0.0)) {
        v(2) = 0.0;
      }
      clamped = true;
    }
    if (clamped) {
      model_.reset(v, Eigen::Vector3d::Zero());
    }
  }

  Config config_;
  landing::ReferenceModel model_;
  landing::ReferenceModelLimits limits_;
  Eigen::Vector3d position_ = Eigen::Vector3d::Zero();
  Eigen::Vector2d centre_ = Eigen::Vector2d::Zero();
  double yaw_ = 0.0;
  double yaw_rate_ = 0.0;
  double floor_ = 0.8;
  double ceiling_ = 10.0;
  bool engaged_ = false;
  bool stale_ = true;
};

}  // namespace rc_pilot

#endif  // TILTROTOR_STSMC_LANDING_RC_PILOT_H
