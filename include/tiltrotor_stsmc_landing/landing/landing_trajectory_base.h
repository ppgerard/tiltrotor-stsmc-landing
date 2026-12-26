#ifndef LANDING_TRAJECTORY_BASE_H
#define LANDING_TRAJECTORY_BASE_H

// AprilTag landing guidance, shared by the two landing nodes. It runs a 100 Hz
// four-phase state machine and publishes the reference on command/trajectory:
//
//   Phase 1  approach   fly to the hold point above the tag (or search at the
//                       odometry hold point while no tag is fresh)
//   Phase 2  descent    descend on the tag inside a cone that narrows with height
//   Phase 3  commit     below the commit altitude: fixed-rate descent, XY frozen
//                       or steered while the tag is fresh
//   Phase 4  touchdown  contact detected: disarm
//
// PX4's NAV_LAND is never used, and PX4's land detector plays no part (it is
// meaningless in offboard direct-actuator mode).
//
// Components (each in its own file):
//   LandingParameters        every landing_parameters.* key
//   AttitudeHistory          attitude at a measurement's own stamp
//   TagPoseEstimator         complementary filter on the detector's TF pose
//   RelativeStateEstimator   EKF on the corner pixels (the default steering estimate)
//   TagLossSupervisor        the Coast/Hold/Reacquire/Abort failsafe
//   ContactDetector          touchdown evidence
//   ReferenceModel           jerk-limited reference generator
//   DiagnosticsPublisher     /landing/* telemetry
//
// This file declares the node; landing_trajectory_base.cpp holds the ROS
// plumbing and the control cycle, landing_phases.cpp the guidance itself.
// Concrete nodes differ only in where the setpoint goes: through the SMC
// controller (landing_trajectory_node.cpp) or straight to PX4
// (px4_offboard_landing_node.cpp, via onSetpointPublished()).

#include <chrono>
#include <memory>
#include <string>

#include <eigen3/Eigen/Eigen>
#include <geometry_msgs/msg/vector3.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <px4_msgs/msg/actuator_motors.hpp>
#include <px4_msgs/msg/actuator_servos.hpp>
#include <px4_msgs/msg/distance_sensor.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <apriltag_msgs/msg/april_tag_detection_array.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <trajectory_msgs/msg/multi_dof_joint_trajectory_point.hpp>

#include "rclcpp/rclcpp.hpp"

#include "tiltrotor_stsmc_landing/common/control_config.h"
#include "tiltrotor_stsmc_landing/landing/attitude_history.h"
#include "tiltrotor_stsmc_landing/landing/contact_detector.h"
#include "tiltrotor_stsmc_landing/landing/diagnostics_publisher.h"
#include "tiltrotor_stsmc_landing/landing/landing_parameters.h"
#include "tiltrotor_stsmc_landing/landing/reference_model.h"
#include "tiltrotor_stsmc_landing/landing/relative_state_estimator.h"
#include "tiltrotor_stsmc_landing/landing/tag_loss_supervisor.h"
#include "tiltrotor_stsmc_landing/landing/tag_pose_estimator.h"

class LandingTrajectoryNodeBase : public rclcpp::Node {
public:
  explicit LandingTrajectoryNodeBase(const std::string &node_name);
  ~LandingTrajectoryNodeBase() override = default;

protected:
  // Called after every published setpoint, for nodes that also forward it
  // somewhere else (e.g. straight to PX4). No-op by default.
  virtual void onSetpointPublished() {}

  // The heading published with the reference [rad, world ENU], and how it is chosen.
  double headingReference() const { return heading_.reference(); }
  landing::HeadingMode headingMode() const { return params_.heading.mode; }
  // The disturbance-observer feedforward acceleration, world ENU XY [m/s^2]
  // (-f_hat/m); zero unless px4_wind_feedforward.
  Eigen::Vector2d windFeedforwardAcceleration() const {
    return -wind_ff_force_W_ / kMassForDriftPrediction;
  }

  // The reference published every cycle, world ENU.
  Eigen::Vector3d r_position_W_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d r_velocity_W_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d r_acceleration_W_ = Eigen::Vector3d::Zero();

private:
  enum class Phase { PHASE_1, PHASE_2, PHASE_3_COMMIT, PHASE_4_TOUCHDOWN };

  // ==== landing_trajectory_base.cpp: plumbing and the control cycle ====
  void controlCycle();
  bool handleInitializationDelay();
  void warnIfNotFlying();
  void restartLanding(const char *reason);
  bool flyingTheVehicle() const;

  void odometryCallback(const px4_msgs::msg::VehicleOdometry::SharedPtr msg);
  void localPositionCallback(const px4_msgs::msg::VehicleLocalPosition::SharedPtr msg);
  void distanceSensorCallback(const px4_msgs::msg::DistanceSensor::SharedPtr msg);
  void detectionsCallback(const apriltag_msgs::msg::AprilTagDetectionArray::SharedPtr msg);
  void cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg);
  void vehicleStatusCallback(const px4_msgs::msg::VehicleStatus::SharedPtr msg);
  void landDetectedCallback(const px4_msgs::msg::VehicleLandDetected::SharedPtr msg);
  void groundtruthCallback(const px4_msgs::msg::VehicleLocalPosition::SharedPtr msg);

  // The steering estimate: the vehicle relative to the pad, world axes.
  const Eigen::Vector3d &landingEstimate() const;
  bool usingFilter() const { return params_.estimator != landing::EstimatorMode::kComplementary; }
  // Age of the newest measurement the steering estimator ACCEPTED [s]; infinite
  // before the first one.
  double tagAge() const;
  bool tagIsFresh(double max_age) const { return tagAge() < max_age; }
  bool measurementEverReceived() const;
  // Feed the TF pose to both estimators (ekf_pose mode for the EKF).
  void updateTagPose();
  void updateTagHealth();
  double nodeSeconds() const { return this->now().seconds(); }

  void publishTrajectoryPoint();
  // One cycle of the heading planner (before every published setpoint).
  void updateHeading();
  // The horizontal force holding station against the wind, from PX4's thrust
  // vector (rotor commands and nacelle tilts) and the attitude; the plain lean
  // when no actuator output has arrived. false when it cannot be formed.
  bool leanWindForce(Eigen::Vector2d &force) const;
  // PX4 arm: the disturbance-observer feedforward (px4_wind_feedforward).
  void updateWindFeedforward();
  double measuredYaw() const { return landing::yawOfRotation(drone_orientation_W_.toRotationMatrix()); }
  void publishPlatformPosition();
  void publishDiagnostics();
  // SITL: groundtruth minus estimate. Hardware (no groundtruth): the estimate.
  Eigen::Vector3d truthError(const Eigen::Vector3d &estimate) const;

  // ==== landing_phases.cpp: the guidance ====
  void updatePhase1();
  void checkPhase1To2Transition();
  void updatePhase2();
  double coneDescentLimit();
  void checkPhase2To3Transition();
  void enterCommitPhase(double xy_error);
  void updatePhase3Commit();
  void checkPhase3To4Transition();
  bool commitTimedOut() const;
  double commitAccel() const;
  Eigen::Vector2d predictedDrift() const;
  void enterTouchdownPhase();
  void updatePhase4Touchdown();
  void sendDisarmCommand();
  bool contactHeld();
  bool abortIfTagLost();
  landing::ReferenceModelLimits referenceLimits(double v_xy, double v_z, double a_xy,
                                                double a_z) const;
  double coneRadius(double height) const { return params_.cone_slope * height + kConeRadiusMin; }
  double cameraFootprintRadius(double height) const {
    return params_.camera_footprint_slope * height;
  }

  // ---- Fixed guidance constants ------------------------------------------------------
  const double dt_ = px4_offboard::kControlPeriodSeconds;
  static constexpr double kPositionGain = 1.0;            // outer-loop P gain [1/s]
  static constexpr double kReferenceVelocityAlpha = 0.2;  // legacy reference filter
  static constexpr double kInitializationDelay = 5.0;     // hold position before Phase 1 [s]
  // Phase 1.
  const Eigen::Vector3d phase_1_target_{0.0, 0.0, 3.0};  // hold point above the tag
  static constexpr double kMaxVelocityZ = 2.0;           // [m/s]
  static constexpr double kMaxAccelerationXY = 2.5;      // [m/s^2]
  static constexpr double kMaxAccelerationZ = 1.0;       // [m/s^2]
  static constexpr double kHoldAltitudeError = 0.3;      // altitude error that counts as "at the hold" [m]
  static constexpr double kSettledVelocityZ = 0.2;       // vertical speed that counts as settled [m/s]
  static constexpr double kSettledHoldTime = 0.5;        // all held this long before descending [s]
  static constexpr double kAirborneAltitude = 1.0;       // above this the vehicle has flown [m]
  // Aim at the tag only while it is this fresh; longer than the descent gate.
  static constexpr double kPhase1TagMaxAge = 1.0;        // [s]
  // Phase 2.
  const Eigen::Vector3d phase_2_target_{0.0, 0.0, 0.0};  // the tag itself
  static constexpr double kConeRadiusMin = 0.05;         // cone radius at the pad [m]
  // A fresh tag to BEGIN or keep steering a descent; stricter than the ladder.
  static constexpr double kConeTagMaxAge = 0.3;          // [s]
  static constexpr double kReacquireClimbRate = 0.3;     // [m/s]
  // Phase 3.
  static constexpr double kCommitXYErrorMax = 0.10;      // alignment required to commit [m]
  static constexpr double kCommitTagMaxAge = 0.5;        // [s]
  static constexpr double kCommitWaitTimeout = 5.0;      // commit regardless after this [s]
  static constexpr double kCommitTimeout = 8.0;          // no touchdown by then: disarm [s]
  static constexpr double kLandedBodyHeight = 0.105;     // body origin at rest on the pad [m]
  // Mass used by the drift prediction (the landing node does not load uav_parameters).
  static constexpr double kMassForDriftPrediction = 2.4864;  // [kg]
  // Phase 4.
  static constexpr double kDisarmRetryPeriod = 0.5;      // [s]
  static constexpr double kStatusMaxAge = 1.5;          // PX4 sends its status at 2 Hz: older = link lost [s]

  // ---- Components ------------------------------------------------------------------
  landing::LandingParameters params_;
  landing::AttitudeHistory attitudes_{1.0};
  landing::TagPoseEstimator tag_pose_;
  landing::RelativeStateEstimator relative_state_;
  landing::TagLossSupervisor tag_loss_;
  landing::ContactDetector contact_;
  landing::ReferenceModel reference_model_;
  landing::HeadingPlanner heading_;
  landing::LeanWindObserver lean_observer_;
  landing::LeanWindObserver wind_ff_observer_;
  // External-force estimate fed forward to PX4, world XY [N]; zero when off.
  Eigen::Vector2d wind_ff_force_W_ = Eigen::Vector2d::Zero();
  rclcpp::Time heading_start_time_;
  bool heading_timeout_logged_ = false;
  std::unique_ptr<DiagnosticsPublisher> diagnostics_;

  // ---- Guidance state --------------------------------------------------------------
  Phase phase_ = Phase::PHASE_1;
  bool trajectory_initialized_ = false;
  std::chrono::high_resolution_clock::time_point initialization_time_;
  std::chrono::high_resolution_clock::time_point phase2_transition_start_time_;
  bool phase2_transition_flag_ = false;
  Eigen::Vector2d commit_position_xy_ = Eigen::Vector2d::Zero();  // frozen XY reference
  rclcpp::Time commit_wait_start_time_;
  bool commit_wait_flag_ = false;
  rclcpp::Time commit_start_time_;
  rclcpp::Time last_disarm_request_time_;
  int disarm_attempts_ = 0;
  bool disarm_confirmed_ = false;

  // ---- Vehicle state ---------------------------------------------------------------
  Eigen::Vector3d drone_position_W_ = Eigen::Vector3d::Zero();   // odometry
  Eigen::Vector3d drone_velocity_W_ = Eigen::Vector3d::Zero();   // PX4's reported velocity
  Eigen::Quaterniond drone_orientation_W_ = Eigen::Quaterniond::Identity();
  Eigen::Vector3d drone_angular_velocity_W_ = Eigen::Vector3d::Zero();
  uint64_t last_odometry_timestamp_ = 0;
  rclcpp::Time last_odometry_arrival_;
  bool last_odometry_arrival_valid_ = false;
  bool airborne_ = false;                 // has left the ground at least once
  bool vehicle_status_received_ = false;
  bool vehicle_armed_ = false;
  rclcpp::Time last_status_time_{0, 0, RCL_ROS_TIME};
  bool offboard_active_ = false;          // this stack is flying the vehicle, not PX4
  bool land_detected_landed_ = false;
  bool land_detected_maybe_landed_ = false;
  bool land_detected_ground_contact_ = false;
  // The controller's external-force estimate, world XY [N], for the drift
  // prediction of the commit descent.
  Eigen::Vector2d f_ext_vec_ = Eigen::Vector2d::Zero();
  bool f_ext_received_ = false;
  // PX4's actuator outputs, for the lean heading source only.
  float motor_cmd_[3] = {0.0f, 0.0f, 0.0f};
  float tilt_cmd_[2] = {0.0f, 0.0f};
  bool actuators_received_ = false;
  rclcpp::Subscription<px4_msgs::msg::ActuatorMotors>::SharedPtr actuator_motors_sub_;
  rclcpp::Subscription<px4_msgs::msg::ActuatorServos>::SharedPtr actuator_servos_sub_;
  // Groundtruth exists only in the simulator (see truthError()).
  Eigen::Vector3d groundtruth_position_W_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d groundtruth_velocity_W_ = Eigen::Vector3d::Zero();
  bool groundtruth_received_ = false;

  // ---- ROS interfaces --------------------------------------------------------------
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<trajectory_msgs::msg::MultiDOFJointTrajectoryPoint>::SharedPtr trajectory_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr platform_position_pub_;
  // /landing/heading: x reference, y target, z measured [rad, world ENU].
  rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr heading_pub_;
  rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr vehicle_command_pub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleOdometry>::SharedPtr odometry_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr groundtruth_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr local_position_sub_;
  rclcpp::Subscription<px4_msgs::msg::DistanceSensor>::SharedPtr distance_sensor_sub_;
  rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr f_ext_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleLandDetected>::SharedPtr land_detected_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr vehicle_status_sub_;
  rclcpp::Subscription<apriltag_msgs::msg::AprilTagDetectionArray>::SharedPtr detections_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

#endif  // LANDING_TRAJECTORY_BASE_H
