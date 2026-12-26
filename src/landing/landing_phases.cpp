// The landing guidance: the four phases, their transitions, touchdown and
// disarm. ROS plumbing and the control cycle are in landing_trajectory_base.cpp.

#include <algorithm>
#include <cmath>

#include "tiltrotor_stsmc_landing/landing/landing_trajectory_base.h"

using TagHealth = landing::TagLossTier;

namespace {

void saturateXY(Eigen::Vector3d &vector, double max_norm) {
  const double xy_norm = std::sqrt(vector(0) * vector(0) + vector(1) * vector(1));
  if (xy_norm > max_norm) {
    const double scale = max_norm / xy_norm;
    vector(0) *= scale;
    vector(1) *= scale;
  }
}

void saturateZ(Eigen::Vector3d &vector, double max_value) {
  if (vector(2) > max_value) {
    vector(2) = max_value;
  } else if (vector(2) < -max_value) {
    vector(2) = -max_value;
  }
}

Eigen::Vector3d lowPass(const Eigen::Vector3d &new_value, const Eigen::Vector3d &old_value,
                        double alpha) {
  return alpha * new_value + (1.0 - alpha) * old_value;
}

}  // namespace

// The phase's own velocity and acceleration bounds, so enabling the reference
// model cannot fly a profile the phase never authorised; only jerk is new.
landing::ReferenceModelLimits LandingTrajectoryNodeBase::referenceLimits(double v_xy, double v_z,
                                                                         double a_xy,
                                                                         double a_z) const {
  landing::ReferenceModelLimits limits;
  limits.max_velocity_xy = v_xy;
  limits.max_velocity_z = v_z;
  limits.max_acceleration_xy = a_xy;
  limits.max_acceleration_z = a_z;
  limits.max_jerk_xy = params_.reference_model_max_jerk_xy;
  limits.max_jerk_z = params_.reference_model_max_jerk_z;
  return limits;
}

// ============================ Phase 1: approach ============================

void LandingTrajectoryNodeBase::updatePhase1() {
  updateTagPose();

  // With a fresh tag, fly the hold point above the TAG. Without one, fly the
  // odometry hold point: a bounded, deterministic search (freezing XY instead
  // parks the camera on empty ground and it can never acquire). The descent
  // gate still demands a fresh tag, so a stale approach can loiter but never
  // descend.
  Eigen::Vector3d position_error;
  const bool tag_fresh = tagIsFresh(kPhase1TagMaxAge);
  if (tag_fresh) {
    position_error = phase_1_target_ - landingEstimate();
  } else {
    position_error = params_.phase1_search_target - drone_position_W_;
    // Three situations, three different fixes.
    const char *reason = "Tag lost";
    if (!measurementEverReceived()) {
      reason = relative_state_.detectionsReceived() > 0
                   ? "Detections ARE arriving but none has ever been usable -- check that "
                     "landing_parameters.tag_ids/tag_families match the detector, and look "
                     "for a gating warning above"
                   : "No tag has EVER been received -- is the detector (or the synthetic tag) "
                     "running?";
    }
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                         "%s (age %.1f s); flying the odometry hold point [%.1f %.1f %.1f] to "
                         "search for it. The descent stays locked until the tag is seen.",
                         reason, tagAge(), params_.phase1_search_target(0),
                         params_.phase1_search_target(1), params_.phase1_search_target(2));
  }

  RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                       "Phase 1: tag-relative est [%.2f %.2f %.2f], tag age %.2f s, "
                       "XY error to %s point %.2f m",
                       landingEstimate()(0), landingEstimate()(1), landingEstimate()(2), tagAge(),
                       tag_fresh ? "hold" : "search",
                       tag_fresh ? (phase_1_target_ - landingEstimate()).head<2>().norm()
                                 : (params_.phase1_search_target - drone_position_W_).head<2>().norm());

  Eigen::Vector3d desired_velocity = kPositionGain * position_error;
  saturateXY(desired_velocity, params_.max_velocity_xy);
  saturateZ(desired_velocity, kMaxVelocityZ);

  if (reference_model_.enabled()) {
    // The acceleration is a STATE of the model, so a step in the steering
    // estimate (how a tag measurement arrives) moves the jerk, not m*r_a.
    reference_model_.update(desired_velocity,
                            referenceLimits(params_.max_velocity_xy, kMaxVelocityZ,
                                            kMaxAccelerationXY, kMaxAccelerationZ),
                            dt_);
    r_velocity_W_ = reference_model_.velocity();
    r_acceleration_W_ = reference_model_.acceleration();
  } else {
    // Legacy path: low-pass the velocity command and difference it.
    const Eigen::Vector3d r_velocity_W_prev = r_velocity_W_;
    r_velocity_W_ = lowPass(desired_velocity, r_velocity_W_, kReferenceVelocityAlpha);
    r_acceleration_W_ = (r_velocity_W_ - r_velocity_W_prev) / dt_;
    saturateXY(r_acceleration_W_, kMaxAccelerationXY);
    saturateZ(r_acceleration_W_, kMaxAccelerationZ);
  }

  // Re-anchored to the vehicle every cycle, so the reference cannot run away
  // while PX4 (or the pilot) is flying.
  r_position_W_ = drone_position_W_ + r_velocity_W_ * dt_;
}

void LandingTrajectoryNodeBase::checkPhase1To2Transition() {
  // Centred over the pad, in the frame Phase 1 flies in.
  const Eigen::Vector3d error = phase_1_target_ - landingEstimate();
  const double xy_error = error.head<2>().norm();
  const double z_error = std::abs(error(2));
  const double climb_rate = drone_velocity_W_(2);

  // A measurement recent enough to steer on (a TF in the buffer is not one).
  const bool tag_visible = tagIsFresh(kConeTagMaxAge);
  // Settled, not merely centred: a hold entered mid-climb hands Phase 2 metres
  // of upward reference travel.
  const bool settled = xy_error < params_.xy_error_threshold && z_error < kHoldAltitudeError &&
                       std::abs(climb_rate) < kSettledVelocityZ;

  // Facing where it was asked to (always true at the platform heading), or
  // given up waiting: the heading must never be able to block a landing.
  bool heading_ok = heading_.settled(measuredYaw());
  if (!heading_ok && heading_.started() &&
      (this->now() - heading_start_time_).seconds() > params_.heading_settle_timeout) {
    heading_ok = true;
    if (!heading_timeout_logged_) {
      heading_timeout_logged_ = true;
      RCLCPP_WARN(this->get_logger(),
                  "Heading not settled after %.0f s (reference %.1f, target %.1f, measured %.1f "
                  "deg); the descent may start anyway.", params_.heading_settle_timeout,
                  heading_.reference() * 180.0 / M_PI, heading_.targetSlow() * 180.0 / M_PI,
                  measuredYaw() * 180.0 / M_PI);
    }
  }

  // Descend only once airborne and once this stack is the one flying: Phase 2
  // integrates its reference open-loop and assumes the vehicle follows it.
  if (settled && tag_visible && airborne_ && offboard_active_ && heading_ok) {
    if (!phase2_transition_flag_) {
      phase2_transition_start_time_ = std::chrono::high_resolution_clock::now();
      phase2_transition_flag_ = true;
    }
    const auto held = std::chrono::high_resolution_clock::now() - phase2_transition_start_time_;
    if (std::chrono::duration<double>(held).count() >= kSettledHoldTime) {
      RCLCPP_INFO(this->get_logger(),
                  "Transitioning to Phase 2 (XY error=%.3f m, altitude error=%.3f m, vz=%.2f m/s)",
                  xy_error, z_error, climb_rate);
      if (heading_.enabled()) {
        RCLCPP_INFO(this->get_logger(),
                    "Heading at Phase 2: reference %.1f, target %.1f, measured %.1f deg%s",
                    heading_.reference() * 180.0 / M_PI, heading_.targetSlow() * 180.0 / M_PI,
                    measuredYaw() * 180.0 / M_PI, heading_.following() ? " (following the wind)" : "");
      }
      phase_ = Phase::PHASE_2;
      phase2_transition_flag_ = false;
    }
  } else {
    phase2_transition_flag_ = false;
  }
}

// ============================ Phase 2: vision descent ============================

// Descent rate the alignment currently earns: full rate on the cone's axis,
// nothing at its edge, nothing past Coast on the tag-loss ladder. The cone
// narrows with height, which bounds the touchdown error by construction.
double LandingTrajectoryNodeBase::coneDescentLimit() {
  const double height = std::max(landingEstimate()(2), 0.0);
  const double xy_error = landingEstimate().head<2>().norm();
  const double cone_radius = coneRadius(height);
  const double alignment = std::clamp(1.0 - xy_error / cone_radius, 0.0, 1.0);

  if (tag_loss_.tier() != TagHealth::kCoast) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                         "Descent paused (%s): tag age %.1f s, estimate sigma %.3f m against a "
                         "%.2f m cone at %.2f m altitude, XY %.2f m by the last estimate.",
                         landing::TagLossSupervisor::name(tag_loss_.tier()), tag_loss_.age(),
                         tag_loss_.sigmaXY(), cone_radius, height, xy_error);
    return 0.0;
  }
  if (alignment <= 0.0) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                         "Descent paused: %.2f m off centre, outside the %.2f m cone at "
                         "%.2f m altitude.", xy_error, cone_radius, height);
  }
  return params_.phase2_max_velocity_z * alignment;
}

void LandingTrajectoryNodeBase::updatePhase2() {
  updateTagPose();

  const Eigen::Vector3d position_error = phase_2_target_ - landingEstimate();
  Eigen::Vector3d desired_velocity = kPositionGain * position_error;
  saturateXY(desired_velocity, params_.phase2_max_velocity_xy);
  saturateZ(desired_velocity, params_.phase2_max_velocity_z);

  // Descend on a cone, not on a clock.
  desired_velocity(2) = std::max(desired_velocity(2), -coneDescentLimit());
  // Stop descending at the commit altitude: the commit phase takes over, and
  // only once the aircraft is centred.
  if (landingEstimate()(2) < params_.commit_altitude) {
    desired_velocity(2) = std::max(desired_velocity(2), 0.0);
  }

  // Reacquire: climb to widen the camera footprint, up to the Phase 1 hold
  // altitude, while keeping station on the last estimate. Unreachable below the
  // commit altitude (the ladder caps the tier at Hold there).
  if (tag_loss_.tier() == TagHealth::kReacquire) {
    const double climb = landingEstimate()(2) < phase_1_target_(2) ? kReacquireClimbRate : 0.0;
    desired_velocity(2) = climb;
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                         "REACQUIRE (attempt %d of %d): tag lost %.1f s, climbing at %.1f m/s "
                         "from %.2f m towards %.1f m to widen the footprint (%.2f m radius "
                         "here, estimate %.2f m off centre).",
                         tag_loss_.attempts(), tag_loss_.thresholds().max_attempts, tag_loss_.age(),
                         climb, landingEstimate()(2), phase_1_target_(2),
                         cameraFootprintRadius(std::max(landingEstimate()(2), 0.0)),
                         landingEstimate().head<2>().norm());
  }

  if (reference_model_.enabled()) {
    reference_model_.update(desired_velocity,
                            referenceLimits(params_.phase2_max_velocity_xy,
                                            params_.phase2_max_velocity_z,
                                            params_.phase2_max_acceleration_xy,
                                            params_.phase2_max_acceleration_z),
                            dt_);
    r_velocity_W_ = reference_model_.velocity();
    r_acceleration_W_ = reference_model_.acceleration();
  } else {
    // Legacy path: rate-limit, low-pass and difference.
    const Eigen::Vector3d r_velocity_W_prev = r_velocity_W_;
    Eigen::Vector3d velocity_change = desired_velocity - r_velocity_W_prev;
    saturateXY(velocity_change, kMaxAccelerationXY * dt_);
    saturateZ(velocity_change, kMaxAccelerationZ * dt_);
    r_velocity_W_ += velocity_change;
    r_velocity_W_ = lowPass(r_velocity_W_, r_velocity_W_prev, kReferenceVelocityAlpha);
    r_acceleration_W_ = (r_velocity_W_ - r_velocity_W_prev) / dt_;
    saturateXY(r_acceleration_W_, params_.phase2_max_acceleration_xy);
    saturateZ(r_acceleration_W_, params_.phase2_max_acceleration_z);
  }

  // Integrated OPEN LOOP: the outer loop's integral action against steady wind.
  r_position_W_ = r_position_W_ + r_velocity_W_ * dt_;
}

void LandingTrajectoryNodeBase::checkPhase2To3Transition() {
  // An unexpected contact short-circuits the descent.
  if (contactHeld()) {
    RCLCPP_WARN(this->get_logger(), "Contact detected in Phase 2 at altitude=%.3f m; disarming.",
                landingEstimate()(2));
    enterTouchdownPhase();
    return;
  }

  // Altitude is the trigger; alignment and a fresh tag are the guards. Phase 2
  // holds at the commit altitude until they are met.
  if (landingEstimate()(2) >= params_.commit_altitude) {
    commit_wait_flag_ = false;
    return;
  }
  if (!commit_wait_flag_) {
    commit_wait_start_time_ = this->now();
    commit_wait_flag_ = true;
  }

  const double xy_error = landingEstimate().head<2>().norm();
  const double xy_speed = drone_velocity_W_.head<2>().norm();
  const bool aligned = xy_error < kCommitXYErrorMax;
  const bool tag_fresh = tagIsFresh(kCommitTagMaxAge);
  const bool waited_long_enough =
      (this->now() - commit_wait_start_time_).seconds() >= kCommitWaitTimeout;

  if (!(aligned && tag_fresh)) {
    if (!waited_long_enough) {
      return;  // hold at the commit altitude and keep trying to centre
    }
    if (params_.commit_fallback_xy_max > 0.0 && xy_error > params_.commit_fallback_xy_max) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                           "Commit fallback REFUSED: XY error=%.3f m exceeds %.2f m", xy_error,
                           params_.commit_fallback_xy_max);
      return;
    }
    RCLCPP_WARN(this->get_logger(),
                "Committing after %.1f s wait: XY error=%.3f m, speed=%.3f m/s, tag %s",
                kCommitWaitTimeout, xy_error, xy_speed, tag_fresh ? "fresh" : "stale");
  }
  enterCommitPhase(xy_error);
}

// ============================ Phase 3: commit ============================

void LandingTrajectoryNodeBase::enterCommitPhase(double xy_error) {
  // Freeze the XY reference at its last good value: the offset the outer loop
  // has built up against the wind is what should be kept.
  commit_position_xy_ = r_position_W_.head<2>();

  // Re-anchor the altitude reference to the vehicle. Phase 2 integrates it
  // open-loop, and a gap here would both delay the descent and offset the
  // touchdown check, which reads that gap as its evidence of contact.
  const double reference_drift = r_position_W_(2) - drone_position_W_(2);
  r_position_W_(2) = drone_position_W_(2);

  commit_start_time_ = this->now();
  contact_.reset();
  phase_ = Phase::PHASE_3_COMMIT;
  RCLCPP_INFO(this->get_logger(),
              "Transitioning to Phase 3 (Commit) - altitude=%.3f m, XY error=%.3f m, descending at %.2f m/s "
              "(altitude reference re-anchored, drift was %+.3f m)",
              landingEstimate()(2), xy_error, params_.commit_descent_rate, reference_drift);
  if (heading_.enabled()) {
    RCLCPP_INFO(this->get_logger(), "Heading frozen for the commit: reference %.1f, measured %.1f deg",
                heading_.reference() * 180.0 / M_PI, measuredYaw() * 180.0 / M_PI);
  }
}

// The commit-descent ramp: its own cap, or the Phase 2 one when unset. The two
// want opposite things (Phase 2 needs time to correct, the commit does not).
double LandingTrajectoryNodeBase::commitAccel() const {
  return (params_.commit_max_acceleration_z > 0.0) ? params_.commit_max_acceleration_z
                                                   : params_.phase2_max_acceleration_z;
}

// How far the wind will carry the aircraft over the blind descent, as a vector
// in the pad frame: 0.5 * (f_ext/m) * t^2, with t the ramp-limited descent time
// from the current altitude. It vanishes with the altitude, so it biases the
// approach to the resting position and not the resting position itself.
Eigen::Vector2d LandingTrajectoryNodeBase::predictedDrift() const {
  if (!f_ext_received_) {
    return Eigen::Vector2d::Zero();
  }
  const double dh = std::max(0.0, landingEstimate()(2) - kLandedBodyHeight);
  const double a = std::max(0.05, commitAccel());
  const double v = std::min(std::max(0.05, params_.commit_descent_rate), std::sqrt(2.0 * a * dh));
  const double t1 = v / a;
  const double t = t1 + std::max(0.0, dh - 0.5 * a * t1 * t1) / std::max(0.05, v);
  return 0.5 * (f_ext_vec_ / std::max(0.1, kMassForDriftPrediction)) * t * t;
}

void LandingTrajectoryNodeBase::updatePhase3Commit() {
  updateTagPose();

  // Ramp into the descent rate so the acceleration feedforward stays bounded.
  // The commit timeout ends the phase instead of braking it: braking removes
  // the reference gap that contact detection reads.
  const double target_velocity_z = -params_.commit_descent_rate;
  const double max_velocity_step = commitAccel() * dt_;
  const double velocity_step =
      std::clamp(target_velocity_z - r_velocity_W_(2), -max_velocity_step, max_velocity_step);
  r_velocity_W_(2) += velocity_step;
  r_acceleration_W_.setZero();

  // XY: keep steering at the pad while the tag is genuinely fresh (optionally
  // aiming upwind by the predicted drift), else hold the frozen commit point.
  if (params_.commit_steer_xy && tagIsFresh(kConeTagMaxAge)) {
    const Eigen::Vector2d aim = phase_2_target_.head<2>() - params_.commit_wind_lead * predictedDrift();
    const Eigen::Vector2d error_xy = aim - landingEstimate().head<2>();
    Eigen::Vector2d velocity_xy = kPositionGain * error_xy;
    const double speed = velocity_xy.norm();
    if (speed > params_.phase2_max_velocity_xy) {
      velocity_xy *= params_.phase2_max_velocity_xy / speed;
    }
    r_velocity_W_.head<2>() = velocity_xy;
    r_position_W_.head<2>() += velocity_xy * dt_;
    commit_position_xy_ = r_position_W_.head<2>();  // so the fallback is current
  } else {
    r_velocity_W_(0) = 0.0;
    r_velocity_W_(1) = 0.0;
    r_position_W_(0) = commit_position_xy_(0);
    r_position_W_(1) = commit_position_xy_(1);
  }
  r_position_W_(2) += r_velocity_W_(2) * dt_;
}

bool LandingTrajectoryNodeBase::commitTimedOut() const {
  return phase_ == Phase::PHASE_3_COMMIT &&
         (this->now() - commit_start_time_).seconds() > kCommitTimeout;
}

void LandingTrajectoryNodeBase::checkPhase3To4Transition() {
  if (!contactHeld()) {
    // A vehicle this far into the commit descent is on the ground whatever the
    // estimate says; disarming is the bounded, safe reading.
    if (commitTimedOut()) {
      RCLCPP_ERROR(this->get_logger(),
                   "No touchdown %.1f s after commit (altitude estimate %.3f m); disarming. "
                   "Contact evidence still missing: %s%s%s",
                   kCommitTimeout, landingEstimate()(2),
                   contact_.notFollowing() ? "" : "reference gap too small ",
                   contact_.descentStopped() ? "" : "still descending ",
                   contact_.nearPad() ? "" : "altitude above the pad threshold ");
      enterTouchdownPhase();
    }
    return;
  }
  const landing::RelativeStateFilter &filter = relative_state_.filter();
  if (filter.config().estimate_camera_bias) {
    const Eigen::Vector3d bias = filter.cameraBias();
    RCLCPP_INFO(this->get_logger(),
                "Camera mounting bias at touchdown: [%.3f %.3f %+.3f] m (sigma %.3f m on the "
                "boresight). Only z is observable here; if it has settled away from zero, that "
                "is a correction to landing_parameters.camera_offset_body.z.",
                bias(0), bias(1), bias(2), filter.cameraBiasStdDev()(2));
  }
  RCLCPP_INFO(this->get_logger(),
              "Touchdown after %.2f s of commit: estimated XY error=%.3f m, altitude=%.3f m "
              "(PX4 land detector: landed=%d ground_contact=%d)",
              (this->now() - commit_start_time_).seconds(), landingEstimate().head<2>().norm(),
              landingEstimate()(2), land_detected_landed_, land_detected_ground_contact_);
  enterTouchdownPhase();
}

// ============================ Phase 4: touchdown ============================

bool LandingTrajectoryNodeBase::contactHeld() {
  return contact_.update(airborne_, drone_position_W_(2), r_position_W_(2), landingEstimate()(2), dt_);
}

void LandingTrajectoryNodeBase::enterTouchdownPhase() {
  phase_ = Phase::PHASE_4_TOUCHDOWN;
  r_velocity_W_.setZero();
  r_acceleration_W_.setZero();
  disarm_attempts_ = 0;
  disarm_confirmed_ = false;
}

// Hold the touchdown reference and keep asking for a disarm until the vehicle
// reports disarmed: giving up would leave it armed on the pad.
void LandingTrajectoryNodeBase::updatePhase4Touchdown() {
  r_velocity_W_.setZero();
  r_acceleration_W_.setZero();

  if (disarm_confirmed_) {
    return;
  }
  if (vehicle_status_received_ && !vehicle_armed_) {
    disarm_confirmed_ = true;
    RCLCPP_INFO(this->get_logger(), "Disarmed after %d request(s). Landing complete.", disarm_attempts_);
    return;
  }
  if (disarm_attempts_ > 0 && disarm_attempts_ % 10 == 0) {
    RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                          "Vehicle still armed after %d disarm requests.", disarm_attempts_);
  }
  if (disarm_attempts_ > 0 &&
      (this->now() - last_disarm_request_time_).seconds() < kDisarmRetryPeriod) {
    return;
  }
  sendDisarmCommand();
}

// Commander denies a plain disarm unless its own land detector reports landed,
// which it cannot do in offboard direct-actuator mode. Where it has not, force
// the disarm (param2 21196 skips the checks) -- only reached once our own
// contact check has held.
void LandingTrajectoryNodeBase::sendDisarmCommand() {
  if (!flyingTheVehicle()) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                         "Touchdown, but PX4 does not confirm offboard: no disarm from this node.");
    return;
  }
  const bool px4_confirms_landed = land_detected_landed_ || land_detected_maybe_landed_;

  px4_msgs::msg::VehicleCommand cmd{};
  cmd.command = px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM;
  cmd.param1 = 0.0;  // 0 = disarm
  cmd.param2 = px4_confirms_landed ? 0.0 : 21196.0;
  cmd.target_system = 1;
  cmd.target_component = 1;
  cmd.source_system = 1;
  cmd.source_component = 1;
  cmd.from_external = true;
  cmd.timestamp = this->get_clock()->now().nanoseconds() / 1000;

  vehicle_command_pub_->publish(cmd);
  last_disarm_request_time_ = this->now();
  disarm_attempts_++;
  RCLCPP_INFO(this->get_logger(), "%s disarm command published (attempt %d)",
              px4_confirms_landed ? "Plain" : "Forced", disarm_attempts_);
}

// ============================ Tag-loss abort ============================

// The top of the ladder; returns true once, when the abort latches. Scoped to
// Phase 2 by the caller: Phase 1 searches (and cannot descend without a fresh
// tag), and below the commit altitude the ladder is capped at Hold because both
// markers leave the frame in the last ~25 cm of every landing.
bool LandingTrajectoryNodeBase::abortIfTagLost() {
  if (tag_loss_.tier() != TagHealth::kAbort) {
    return false;
  }
  // An aircraft already down is disarmed, not handed to a PX4 failsafe that
  // would try to fly it.
  if (contactHeld()) {
    RCLCPP_WARN(this->get_logger(),
                "Tag lost %.1f s, but the vehicle is already down (contact held at %.2f m); "
                "disarming rather than aborting to PX4.",
                tag_loss_.age(), landingEstimate()(2));
    enterTouchdownPhase();
    return false;
  }

  tag_loss_.latchAbort();
  RCLCPP_ERROR(this->get_logger(),
               "ABORT: no usable tag for %.1f s after %d reacquire attempt(s) of %d "
               "(altitude %.2f m, XY %.2f m, sigma %.3f m, %.0f%% gated out). Offboard "
               "setpoints STOP now -- PX4 takes the aircraft on its own offboard-loss "
               "failsafe. Nothing this node publishes from here on will fly it.",
               tag_loss_.age(), tag_loss_.attempts(), tag_loss_.thresholds().max_attempts,
               landingEstimate()(2), landingEstimate().head<2>().norm(), tag_loss_.sigmaXY(),
               relative_state_.filter().rejectFraction() * 100.0);
  return true;
}
