// ROS plumbing and the control cycle of the landing guidance. The guidance
// itself (the four phases) is in landing_phases.cpp.

#include "tiltrotor_stsmc_landing/landing/landing_trajectory_base.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "tiltrotor_stsmc_landing/common/px4_frame_conversions.h"

LandingTrajectoryNodeBase::LandingTrajectoryNodeBase(const std::string &node_name)
    : Node(node_name) {
  params_ = landing::loadLandingParameters(*this);

  reference_model_.configure(params_.reference_model_bandwidth, params_.reference_model_damping);
  RCLCPP_INFO(this->get_logger(),
              "Reference generator (item 11): %s, bandwidth %.1f rad/s, damping %.2f",
              reference_model_.enabled() ? "3rd-order model" : "legacy LPF + difference",
              reference_model_.omega(), reference_model_.zeta());

  heading_ = landing::HeadingPlanner(params_.heading);
  lean_observer_ = landing::LeanWindObserver(params_.heading_lean_observer_gain);
  wind_ff_observer_ = landing::LeanWindObserver(params_.px4_wind_feedforward_gain);

  const rclcpp::Time now = this->now();
  heading_start_time_ = now;
  tag_pose_.configure(params_.camera_frame_id, params_.platform_frame_id, params_.R_body_camera,
                      params_.r_camera_body, now);
  relative_state_.configure(params_, now);

  // The ladder reasons about the same cone the guidance flies, and never
  // escalates past Hold below the commit altitude (both markers leave the frame
  // in the last ~25 cm of every landing).
  landing::TagLossThresholds thresholds;
  thresholds.cone_slope = params_.cone_slope;
  thresholds.cone_radius_min = kConeRadiusMin;
  thresholds.no_escalation_below = params_.commit_altitude;
  thresholds.footprint_slope = params_.camera_footprint_slope;
  tag_loss_.configure(thresholds);

  commit_wait_start_time_ = now;
  commit_start_time_ = now;
  last_disarm_request_time_ = now;
  last_odometry_arrival_ = now;

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  // PX4 topics are best-effort.
  rmw_qos_profile_t qos_profile = rmw_qos_profile_sensor_data;
  auto qos = rclcpp::QoS(rclcpp::QoSInitialization(qos_profile.history, 5), qos_profile);
  using std::placeholders::_1;

  odometry_sub_ = this->create_subscription<px4_msgs::msg::VehicleOdometry>(
      "fmu/out/vehicle_odometry", qos,
      std::bind(&LandingTrajectoryNodeBase::odometryCallback, this, _1));
  groundtruth_sub_ = this->create_subscription<px4_msgs::msg::VehicleLocalPosition>(
      "/fmu/out/vehicle_local_position_groundtruth_v1", qos,
      std::bind(&LandingTrajectoryNodeBase::groundtruthCallback, this, _1));
  // The controller's own external-force estimate. If it never arrives the drift
  // prediction is zero, i.e. commit_wind_lead has no effect.
  f_ext_sub_ = this->create_subscription<geometry_msgs::msg::WrenchStamped>(
      "/landing/f_ext", 10, [this](const geometry_msgs::msg::WrenchStamped::SharedPtr msg) {
        f_ext_vec_.x() = msg->wrench.force.x;
        f_ext_vec_.y() = msg->wrench.force.y;
        f_ext_received_ = true;
      });
  if (params_.heading_from_lean || params_.px4_wind_feedforward) {
    actuator_motors_sub_ = this->create_subscription<px4_msgs::msg::ActuatorMotors>(
        "/fmu/out/actuator_motors", qos, [this](const px4_msgs::msg::ActuatorMotors::SharedPtr msg) {
          for (int i = 0; i < 3; ++i) motor_cmd_[i] = msg->control[i];
        });
    actuator_servos_sub_ = this->create_subscription<px4_msgs::msg::ActuatorServos>(
        "/fmu/out/actuator_servos", qos, [this](const px4_msgs::msg::ActuatorServos::SharedPtr msg) {
          const int a = params_.heading_tilt_servo_a, b = params_.heading_tilt_servo_b;
          if (a < 0 || a >= 8 || b < 0 || b >= 8) return;
          tilt_cmd_[0] = msg->control[a];
          tilt_cmd_[1] = msg->control[b];
          actuators_received_ = true;
        });
  }
  land_detected_sub_ = this->create_subscription<px4_msgs::msg::VehicleLandDetected>(
      "/fmu/out/vehicle_land_detected", qos,
      std::bind(&LandingTrajectoryNodeBase::landDetectedCallback, this, _1));
  vehicle_status_sub_ = this->create_subscription<px4_msgs::msg::VehicleStatus>(
      params_.status_topic, qos,
      std::bind(&LandingTrajectoryNodeBase::vehicleStatusCallback, this, _1));
  local_position_sub_ = this->create_subscription<px4_msgs::msg::VehicleLocalPosition>(
      params_.local_position_topic, qos,
      std::bind(&LandingTrajectoryNodeBase::localPositionCallback, this, _1));
  distance_sensor_sub_ = this->create_subscription<px4_msgs::msg::DistanceSensor>(
      "/fmu/out/distance_sensor", qos,
      std::bind(&LandingTrajectoryNodeBase::distanceSensorCallback, this, _1));
  detections_sub_ = this->create_subscription<apriltag_msgs::msg::AprilTagDetectionArray>(
      params_.detections_topic, rclcpp::SensorDataQoS(),
      std::bind(&LandingTrajectoryNodeBase::detectionsCallback, this, _1));
  camera_info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
      params_.camera_info_topic, rclcpp::SensorDataQoS(),
      std::bind(&LandingTrajectoryNodeBase::cameraInfoCallback, this, _1));

  trajectory_publisher_ =
      this->create_publisher<trajectory_msgs::msg::MultiDOFJointTrajectoryPoint>("command/trajectory", 10);
  platform_position_pub_ =
      this->create_publisher<geometry_msgs::msg::Vector3>("landing/platform_position", 10);
  heading_pub_ = this->create_publisher<geometry_msgs::msg::Vector3>("landing/heading", 10);
  vehicle_command_pub_ =
      this->create_publisher<px4_msgs::msg::VehicleCommand>("/fmu/in/vehicle_command", 10);
  diagnostics_ = std::make_unique<DiagnosticsPublisher>(this);

  timer_ = this->create_wall_timer(std::chrono::duration<double>(px4_offboard::kControlPeriodSeconds),
                                   std::bind(&LandingTrajectoryNodeBase::controlCycle, this));

  RCLCPP_INFO(this->get_logger(), "Landing trajectory node initialized");
  RCLCPP_INFO(this->get_logger(), "Looking for transform from '%s' to '%s'",
              params_.platform_frame_id.c_str(), params_.camera_frame_id.c_str());
}

// ============================ Control cycle ============================

void LandingTrajectoryNodeBase::controlCycle() {
  if (!trajectory_initialized_) {
    return;
  }

  // Propagate the EKF to now before anything reads it, so every gate and every
  // diagnostic in this cycle sees one consistent snapshot of the estimate.
  relative_state_.predict(nodeSeconds());

  // The tag-loss tier, in every phase and state, so it is always published.
  updateTagHealth();
  tag_loss_.reportTransition(this->get_logger(), landingEstimate()(2),
                             landingEstimate().head<2>().norm(),
                             relative_state_.filter().rejectFraction(),
                             relative_state_.filter().lastNIS() /
                                 std::max(relative_state_.filter().lastNISDof(), 1));

  if (handleInitializationDelay()) {
    publishDiagnostics();
    return;
  }

  warnIfNotFlying();

  // Arm the contact check once the vehicle has climbed clear of the pad.
  if (landingEstimate()(2) > kAirborneAltitude) {
    airborne_ = true;
  }

  // ABORT: hand the aircraft back to PX4 by stopping the setpoint stream (PX4
  // drops out of offboard on its own loss timeout). Only reachable from Phase 2
  // while this node is flying; see abortIfTagLost(). Diagnostics keep flowing.
  if (tag_loss_.aborted() ||
      (phase_ == Phase::PHASE_2 && offboard_active_ && abortIfTagLost())) {
    publishPlatformPosition();
    publishDiagnostics();
    return;
  }

  switch (phase_) {
    case Phase::PHASE_1:
      updatePhase1();
      checkPhase1To2Transition();
      break;
    case Phase::PHASE_2:
      updatePhase2();
      checkPhase2To3Transition();
      break;
    case Phase::PHASE_3_COMMIT:
      updatePhase3Commit();
      checkPhase3To4Transition();
      break;
    case Phase::PHASE_4_TOUCHDOWN:
      updatePhase4Touchdown();
      break;
  }

  // The setpoint stream runs through touchdown: it keeps the vehicle in
  // offboard while the disarm is acknowledged.
  updateHeading();
  updateWindFeedforward();
  publishTrajectoryPoint();
  onSetpointPublished();
  publishPlatformPosition();
  publishDiagnostics();
}

// For the first seconds after the first odometry message, publish the vehicle's
// own position so offboard can be engaged without the vehicle moving.
bool LandingTrajectoryNodeBase::handleInitializationDelay() {
  const auto elapsed = std::chrono::high_resolution_clock::now() - initialization_time_;
  if (std::chrono::duration<double>(elapsed).count() >= kInitializationDelay) {
    return false;
  }
  r_position_W_ = drone_position_W_;
  r_velocity_W_.setZero();
  r_acceleration_W_.setZero();
  reference_model_.reset();
  updateHeading();
  publishTrajectoryPoint();
  onSetpointPublished();
  return true;
}

// Say so when nobody is listening to the setpoints: a disarmed vehicle ignores
// this node, which otherwise reads exactly like a guidance bug.
void LandingTrajectoryNodeBase::warnIfNotFlying() {
  if (vehicle_status_received_ && !vehicle_armed_ && airborne_ &&
      phase_ != Phase::PHASE_4_TOUCHDOWN) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                         "Vehicle DISARMED in flight (phase %d, altitude %.2f m); setpoints "
                         "are still being published but nothing is flying them. PX4's land "
                         "detector does this in offboard direct-actuator mode -- set "
                         "COM_DISARM_LAND 0.",
                         static_cast<int>(phase_), landingEstimate()(2));
  } else if (vehicle_status_received_ && !offboard_active_ && phase_ != Phase::PHASE_1) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                         "Not in offboard (nav_state); PX4 is flying, not this node.");
  }
}

// Every offboard engagement starts a fresh landing attempt from Phase 1, which
// re-anchors its reference to the vehicle every cycle and whose gate must be
// satisfied again before anything descends. This supports the hardware
// workflow: take off in Position, fly over the pad, switch to Offboard, and if
// the approach goes badly switch back, reposition, and switch in again.
void LandingTrajectoryNodeBase::restartLanding(const char *reason) {
  const bool had_run = tag_loss_.aborted() || phase_ != Phase::PHASE_1 || tag_loss_.attempts() > 0;
  if (!had_run) {
    return;
  }
  RCLCPP_WARN(this->get_logger(),
              "%s: restarting the landing from Phase 1 (was phase %d%s, %d "
              "reacquire attempt(s) spent). The descent gate must be satisfied again.",
              reason, static_cast<int>(phase_) + 1, tag_loss_.aborted() ? ", ABORTED" : "",
              tag_loss_.attempts());
  tag_loss_.restart();
  heading_.restart();
  lean_observer_.reset();
  heading_timeout_logged_ = false;
  phase_ = Phase::PHASE_1;
  phase2_transition_flag_ = false;
  commit_wait_flag_ = false;
  // Do not leave a stale reference visible for even a cycle: the touchdown
  // check reads the reference gap.
  r_position_W_ = drone_position_W_;
  r_velocity_W_.setZero();
  r_acceleration_W_.setZero();
}

// PX4 says so, recently: after a lost link the last status is not evidence.
bool LandingTrajectoryNodeBase::flyingTheVehicle() const {
  return vehicle_status_received_ && offboard_active_ &&
         (this->now() - last_status_time_).seconds() < kStatusMaxAge;
}

// ============================ Estimates ============================

const Eigen::Vector3d &LandingTrajectoryNodeBase::landingEstimate() const {
  return usingFilter() ? relative_state_.position() : tag_pose_.estimate();
}

double LandingTrajectoryNodeBase::tagAge() const {
  if (usingFilter()) {
    if (!relative_state_.measurementReceived()) {
      return std::numeric_limits<double>::infinity();
    }
    return (this->now() - relative_state_.lastUpdateTime()).seconds();
  }
  if (!tag_pose_.measurementReceived()) {
    return std::numeric_limits<double>::infinity();
  }
  return (this->now() - tag_pose_.lastUpdateTime()).seconds();
}

bool LandingTrajectoryNodeBase::measurementEverReceived() const {
  return usingFilter() ? relative_state_.measurementReceived() : tag_pose_.measurementReceived();
}

void LandingTrajectoryNodeBase::updateTagPose() {
  const landing::TagPoseEstimator::PoseMeasurement pose =
      tag_pose_.update(*tf_buffer_, attitudes_, *this);
  if (pose.fresh && params_.estimator == landing::EstimatorMode::kFilterPose) {
    relative_state_.addPose(pose.time_seconds, pose.position, this->now());
  }
}

void LandingTrajectoryNodeBase::updateTagHealth() {
  tag_loss_.update(tagAge(), relative_state_.sigmaXY(), landingEstimate()(2),
                   landingEstimate().head<2>().norm(), measurementEverReceived(), offboard_active_,
                   this->get_clock()->now().seconds(), this->get_logger());
}

// ============================ Callbacks ============================

void LandingTrajectoryNodeBase::odometryCallback(const px4_msgs::msg::VehicleOdometry::SharedPtr msg) {
  Eigen::Vector3d position;
  Eigen::Vector3d velocity;
  Eigen::Quaterniond orientation;
  Eigen::Vector3d angular_velocity;
  px4_frames::eigenOdometryFromPX4Msg(msg, position, orientation, velocity, angular_velocity);

  const Eigen::Vector3d delta_position = position - drone_position_W_;
  if (trajectory_initialized_) {
    tag_pose_.propagate(delta_position);
  }

  // The EKF and the contact check both take the DERIVATIVE OF THE REPORTED
  // POSITION, not the velocity field: PX4's velocity has been measured
  // disagreeing with its own position (0.20 m/s of climb against 0.013 m/s of
  // motion; +0.135 m/s on the pad).
  const rclcpp::Time arrival = this->now();
  if (last_odometry_arrival_valid_) {
    const double interval = (arrival - last_odometry_arrival_).seconds();
    // Too short is quantisation noise, too long spans a manoeuvre: skip both.
    if (interval > 0.005 && interval < 0.2) {
      const Eigen::Vector3d velocity_from_position = delta_position / interval;
      relative_state_.addVelocity(nodeSeconds(), velocity_from_position);
      contact_.observeVerticalSpeed(velocity_from_position(2));
    }
  }
  last_odometry_arrival_ = arrival;
  last_odometry_arrival_valid_ = true;

  drone_position_W_ = position;
  drone_velocity_W_ = velocity;
  drone_orientation_W_ = orientation;
  drone_angular_velocity_W_ = angular_velocity;
  last_odometry_timestamp_ = msg->timestamp;
  attitudes_.push(arrival, orientation);

  if (!trajectory_initialized_) {
    r_position_W_ = position;
    r_velocity_W_.setZero();
    r_acceleration_W_.setZero();
    reference_model_.reset();
    // Seed both estimators from the same place, so any later difference
    // between them is the estimator rather than the seed.
    tag_pose_.initialize(position);
    relative_state_.initialize(nodeSeconds(), position, velocity);
    initialization_time_ = std::chrono::high_resolution_clock::now();
    trajectory_initialized_ = true;
    RCLCPP_INFO(this->get_logger(), "Landing trajectory initialized at position [%.2f, %.2f, %.2f]",
                r_position_W_(0), r_position_W_(1), r_position_W_(2));
    RCLCPP_INFO(this->get_logger(), "Fused position estimate initialized from odometry");
    RCLCPP_INFO(this->get_logger(), "Waiting %.1f seconds before starting Phase 1 trajectory...",
                kInitializationDelay);
  }
}

void LandingTrajectoryNodeBase::localPositionCallback(
    const px4_msgs::msg::VehicleLocalPosition::SharedPtr msg) {
  tag_pose_.onLocalPosition(*msg, trajectory_initialized_);
}

void LandingTrajectoryNodeBase::distanceSensorCallback(const px4_msgs::msg::DistanceSensor::SharedPtr msg) {
  relative_state_.onDistanceSensor(*msg, drone_orientation_W_.toRotationMatrix(), airborne_,
                                   nodeSeconds(), *this);
}

void LandingTrajectoryNodeBase::detectionsCallback(
    const apriltag_msgs::msg::AprilTagDetectionArray::SharedPtr msg) {
  relative_state_.onDetections(*msg, attitudes_, *this);
}

void LandingTrajectoryNodeBase::cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg) {
  relative_state_.onCameraInfo(*msg, this->get_logger());
}

void LandingTrajectoryNodeBase::vehicleStatusCallback(const px4_msgs::msg::VehicleStatus::SharedPtr msg) {
  vehicle_status_received_ = true;
  last_status_time_ = this->now();
  vehicle_armed_ = (msg->arming_state == px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED);
  const bool was_offboard = offboard_active_;
  offboard_active_ = (msg->nav_state == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD);
  // On the rising edge, here rather than in the timer, so the control loop is
  // never handed a cycle of a reference that integrated while PX4 flew.
  if (offboard_active_ && !was_offboard) {
    restartLanding("Offboard engaged");
  }
  // Offboard lost below the commit altitude (pilot or failsafe): the commit is
  // over. Left running, its timeout would disarm an aircraft someone else flies.
  // Phase 2 keeps its state: an abort there must keep the setpoints stopped.
  if (!offboard_active_ && was_offboard && vehicle_armed_ &&
      (phase_ == Phase::PHASE_3_COMMIT || phase_ == Phase::PHASE_4_TOUCHDOWN)) {
    restartLanding("Offboard lost");
  }
}

void LandingTrajectoryNodeBase::landDetectedCallback(
    const px4_msgs::msg::VehicleLandDetected::SharedPtr msg) {
  land_detected_landed_ = msg->landed;
  land_detected_maybe_landed_ = msg->maybe_landed;
  land_detected_ground_contact_ = msg->ground_contact;
}

void LandingTrajectoryNodeBase::groundtruthCallback(
    const px4_msgs::msg::VehicleLocalPosition::SharedPtr msg) {
  groundtruth_position_W_ = px4_frames::rotateVectorFromToENU_NED(Eigen::Vector3d(msg->x, msg->y, msg->z));
  groundtruth_velocity_W_ =
      px4_frames::rotateVectorFromToENU_NED(Eigen::Vector3d(msg->vx, msg->vy, msg->vz));
  groundtruth_received_ = true;
}

// ============================ Publishing ============================

void LandingTrajectoryNodeBase::publishTrajectoryPoint() {
  trajectory_msgs::msg::MultiDOFJointTrajectoryPoint point;
  point.transforms.resize(1);
  point.velocities.resize(1);
  point.accelerations.resize(1);
  point.transforms[0].translation.x = r_position_W_(0);
  point.transforms[0].translation.y = r_position_W_(1);
  point.transforms[0].translation.z = r_position_W_(2);
  if (heading_.enabled()) {
    const double psi = heading_.reference();
    point.transforms[0].rotation.w = std::cos(0.5 * psi);
    point.transforms[0].rotation.z = std::sin(0.5 * psi);
  } else {
    point.transforms[0].rotation.w = 1.0;  // yaw 0: the platform heading
  }
  point.velocities[0].linear.x = r_velocity_W_(0);
  point.velocities[0].linear.y = r_velocity_W_(1);
  point.velocities[0].linear.z = r_velocity_W_(2);
  point.accelerations[0].linear.x = r_acceleration_W_(0);
  point.accelerations[0].linear.y = r_acceleration_W_(1);
  point.accelerations[0].linear.z = r_acceleration_W_(2);
  trajectory_publisher_->publish(point);
}

// The heading planner. The wind force comes from the controller's estimate, or
// from the lean that holds station against it: thrust T*b3 balances gravity and
// the wind, so F_xy = -m g b3_xy / b3_z (steady hold; a tilted nacelle's force
// is not in it, which is why the observer is preferred where one exists).
// Turning starts once airborne and stops at the commit.
void LandingTrajectoryNodeBase::updateHeading() {
  if (!heading_.enabled()) {
    return;
  }
  const bool was_started = heading_.started();
  Eigen::Vector2d force = f_ext_vec_;
  bool force_valid = f_ext_received_;
  if (params_.heading_from_lean) {
    force_valid = leanWindForce(force);
    if (params_.heading_lean_momentum) {
      // The lean is -F_thrust; the observer removes the vehicle's own acceleration.
      if (!airborne_ || !force_valid) {
        lean_observer_.reset();
      } else {
        force = lean_observer_.update(-force, drone_velocity_W_.head<2>(), kMassForDriftPrediction,
                                      px4_offboard::kControlPeriodSeconds);
      }
    }
  }
  const bool freeze = phase_ == Phase::PHASE_3_COMMIT || phase_ == Phase::PHASE_4_TOUCHDOWN ||
                      (params_.heading_freeze_at_descent && phase_ == Phase::PHASE_2);
  heading_.update(force, force_valid, measuredYaw(), airborne_, freeze,
                  px4_offboard::kControlPeriodSeconds);
  if (heading_.started() && !was_started) {
    heading_start_time_ = this->now();
    RCLCPP_INFO(this->get_logger(), "Heading planner started at %.1f deg (airborne)",
                heading_.reference() * 180.0 / M_PI);
  }
  if (params_.heading.mode == landing::HeadingMode::kWind && !params_.heading_from_lean &&
      !f_ext_received_ && airborne_) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                         "Heading mode wind: nothing on /landing/f_ext, so the heading is held. "
                         "Use heading_force_source: lean for a controller without an estimate.");
  }
}

// The disturbance-observer feedforward for the PX4 arm. Runs only while this
// stack flies the vehicle airborne and before touchdown; anywhere else the
// estimate is reset and nothing is fed forward (on the pad the ground holds the
// aircraft, and the observer would read that as wind).
void LandingTrajectoryNodeBase::updateWindFeedforward() {
  if (!params_.px4_wind_feedforward) {
    return;
  }
  Eigen::Vector2d lean = Eigen::Vector2d::Zero();
  const bool valid = leanWindForce(lean);
  if (!airborne_ || !offboard_active_ || !valid || phase_ == Phase::PHASE_4_TOUCHDOWN) {
    wind_ff_observer_.reset();
    wind_ff_force_W_.setZero();
    return;
  }
  // The lean is -F_thrust (scaled so the vertical part carries the weight).
  Eigen::Vector2d f = wind_ff_observer_.update(-lean, drone_velocity_W_.head<2>(),
                                               kMassForDriftPrediction,
                                               px4_offboard::kControlPeriodSeconds);
  const double bound = params_.px4_wind_feedforward_max_fraction * kMassForDriftPrediction * 9.81;
  if (f.norm() > bound) {
    f *= bound / f.norm();
  }
  wind_ff_force_W_ = f;
  RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                       "Wind feedforward: f_hat (%.2f, %.2f) N, |a_ff| %.2f m/s^2",
                       f.x(), f.y(), f.norm() / kMassForDriftPrediction);
}

bool LandingTrajectoryNodeBase::leanWindForce(Eigen::Vector2d &force) const {
  Eigen::Vector3d thrust_B = Eigen::Vector3d::UnitZ();  // the plain lean
  const auto finite = [](float v) { return std::isfinite(v); };
  if (actuators_received_ && finite(tilt_cmd_[0]) && finite(tilt_cmd_[1]) &&
      finite(motor_cmd_[0]) && finite(motor_cmd_[1]) && finite(motor_cmd_[2])) {
    const double lo = params_.heading_tilt_min_deg * M_PI / 180.0;
    const double hi = params_.heading_tilt_max_deg * M_PI / 180.0;
    thrust_B.setZero();
    for (int i = 0; i < 2; ++i) {
      const double tilt = lo + 0.5 * (static_cast<double>(tilt_cmd_[i]) + 1.0) * (hi - lo);
      const double t = static_cast<double>(motor_cmd_[i]) * motor_cmd_[i];
      thrust_B += t * Eigen::Vector3d(std::sin(tilt), 0.0, std::cos(tilt));  // body FLU
    }
    thrust_B.z() += static_cast<double>(motor_cmd_[2]) * motor_cmd_[2];
  }
  const Eigen::Vector3d thrust_W = drone_orientation_W_.toRotationMatrix() * thrust_B;
  if (thrust_W.z() < 0.5 * thrust_W.norm() || thrust_W.z() <= 0.0) {
    force.setZero();
    return false;
  }
  // Scale so the vertical part carries the weight; what is left horizontally is
  // holding the aircraft against the wind, which pushes the opposite way.
  force = -kMassForDriftPrediction * 9.81 * thrust_W.head<2>() / thrust_W.z();
  return true;
}

// The steering estimate, as telemetry in every phase (nothing subscribes).
void LandingTrajectoryNodeBase::publishPlatformPosition() {
  geometry_msgs::msg::Vector3 msg;
  msg.x = landingEstimate()(0);
  msg.y = landingEstimate()(1);
  msg.z = landingEstimate()(2);
  platform_position_pub_->publish(msg);
}

// These diagnostics score an estimate against groundtruth, which exists only in
// SITL. On hardware they carry the estimate itself: SITL -> error (0 is
// perfect), hardware -> the estimate in world ENU.
Eigen::Vector3d LandingTrajectoryNodeBase::truthError(const Eigen::Vector3d &estimate) const {
  return groundtruth_received_ ? Eigen::Vector3d(groundtruth_position_W_ - estimate) : estimate;
}

void LandingTrajectoryNodeBase::publishDiagnostics() {
  const uint64_t stamp = last_odometry_timestamp_;
  diagnostics_->publishOdometry(truthError(drone_position_W_), drone_velocity_W_,
                                drone_orientation_W_, drone_angular_velocity_W_, stamp);
  // No hardware fallback for groundtruth itself: silent rather than zeros.
  if (groundtruth_received_) {
    diagnostics_->publishGroundtruth(groundtruth_position_W_, groundtruth_velocity_W_, stamp);
  }
  diagnostics_->publishPhase(static_cast<int>(phase_), stamp);
  {
    geometry_msgs::msg::Vector3 h;
    h.x = heading_.reference();
    h.y = heading_.target();
    h.z = measuredYaw();
    heading_pub_->publish(h);
  }
  diagnostics_->publishEstimatedPosition(truthError(tag_pose_.estimate()), stamp);
  diagnostics_->publishPositionRaw(truthError(tag_pose_.rawPosition()), stamp);
  diagnostics_->publishPlatformYaw(tag_pose_.platformYawFiltered(), tag_pose_.platformYawRaw(),
                                   relative_state_.platformYaw(), stamp);
  diagnostics_->publishTagHealth(static_cast<int>(tag_loss_.tier()), tag_loss_.age(),
                                 tag_loss_.sigmaXY(), stamp);

  // The EKF's error, claimed uncertainty and innovation statistics, once it has
  // been fed something (before that it would be scoring the odometry).
  if (relative_state_.measurementReceived()) {
    const landing::RelativeStateFilter &filter = relative_state_.filter();
    diagnostics_->publishFilterPosition(truthError(relative_state_.position()), stamp);
    diagnostics_->publishFilterSigma(relative_state_.sigma(), relative_state_.platformYawSigma(), stamp);
    const int dof = std::max(filter.lastNISDof(), 1);
    diagnostics_->publishFilterNIS(filter.lastNIS() / dof, dof, filter.rejectFraction(), stamp);
    diagnostics_->publishFilterResidual(filter.lastResidualRms(), filter.lastResidualPredictedRms(),
                                        dof / 2, stamp);
    diagnostics_->publishCameraBias(filter.cameraBias(), filter.cameraBiasStdDev()(2), stamp);
  }
}
