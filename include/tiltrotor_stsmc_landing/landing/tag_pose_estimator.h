#ifndef LANDING_TAG_POSE_ESTIMATOR_H
#define LANDING_TAG_POSE_ESTIMATOR_H

// The complementary (fixed-gain) estimator of the vehicle relative to the pad,
// fed by the detector's platform TF pose. Steers only with estimator:=complementary,
// but always runs, so the EKF has something to be scored against in every flight.
//
//   XY : odometry deltas at 100 Hz, corrected towards each new tag measurement
//        at a fixed gain.
//   Z  : EKF2's terrain-relative altitude (dist_bottom), taken as-is. The tag
//        never corrects Z: a monocular tag at 3 m is worth 10-20 cm of altitude,
//        the rangefinder-aided EKF about 1 cm.
//
// The tag translation is resolved into world axes with the EKF ATTITUDE at the
// measurement's own stamp, not with the PnP rotation, whose out-of-plane tilt is
// the least reliable output of a two-concentric-marker solve. The PnP rotation
// is kept only for the in-plane platform yaw.

#include <string>

#include <eigen3/Eigen/Eigen>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <tf2/time.h>
#include <tf2_ros/buffer.h>

#include "rclcpp/rclcpp.hpp"

#include "tiltrotor_stsmc_landing/landing/attitude_history.h"

namespace landing {

class TagPoseEstimator {
public:
  // A new tag measurement, for forwarding to the EKF in ekf_pose mode.
  struct PoseMeasurement {
    bool fresh = false;
    Eigen::Vector3d position = Eigen::Vector3d::Zero();  // vehicle relative to the pad, world axes
    double time_seconds = 0.0;                           // measurement time, node clock
  };

  void configure(const std::string &camera_frame_id, const std::string &platform_frame_id,
                 const Eigen::Matrix3d &R_body_camera, const Eigen::Vector3d &r_camera_body,
                 const rclcpp::Time &now);

  // Seed the estimate from odometry, and propagate it by odometry deltas.
  void initialize(const Eigen::Vector3d &position) { estimate_ = position; }
  void propagate(const Eigen::Vector3d &delta_position) { estimate_ += delta_position; }

  // Altitude from EKF2's rangefinder-aided terrain estimate.
  void onLocalPosition(const px4_msgs::msg::VehicleLocalPosition &msg, bool initialized);

  // Look up the newest platform TF and, if it is a new measurement, correct the
  // estimate with it.
  PoseMeasurement update(const tf2_ros::Buffer &tf_buffer, const AttitudeHistory &attitudes,
                         rclcpp::Node &node);

  const Eigen::Vector3d &estimate() const { return estimate_; }
  const Eigen::Vector3d &rawPosition() const { return position_raw_; }
  double platformYawRaw() const { return platform_yaw_raw_; }
  double platformYawFiltered() const { return platform_yaw_filtered_; }
  bool measurementReceived() const { return measurement_received_; }
  const rclcpp::Time &lastUpdateTime() const { return last_update_time_; }

private:
  void updatePlatformYaw(const Eigen::Matrix3d &R_W_B, const Eigen::Matrix3d &R_plat_cam);

  static constexpr double kFusionAlpha = 0.1;            // XY correction gain
  static constexpr double kPlatformYawAlpha = 0.02;      // per tag measurement (~15 Hz)
  static constexpr double kMinTrustedRangeAltitude = 0.25;  // [m], blind zone below
  // An "age" beyond this is not a late measurement, it is a different clock.
  static constexpr double kImplausibleMeasurementAge = 3600.0;  // [s]

  std::string camera_frame_id_;
  std::string platform_frame_id_;
  Eigen::Matrix3d R_body_camera_ = Eigen::Matrix3d::Identity();
  Eigen::Vector3d r_camera_body_ = Eigen::Vector3d::Zero();

  Eigen::Vector3d estimate_ = Eigen::Vector3d::Zero();      // fused, vehicle relative to the pad
  Eigen::Vector3d position_raw_ = Eigen::Vector3d::Zero();  // last raw tag measurement
  tf2::TimePoint last_measurement_stamp_;
  rclcpp::Time last_update_time_;
  bool measurement_received_ = false;

  double platform_yaw_raw_ = 0.0;       // [rad], world frame
  double platform_yaw_filtered_ = 0.0;  // [rad], world frame
  bool platform_yaw_initialized_ = false;
};

}  // namespace landing

#endif  // LANDING_TAG_POSE_ESTIMATOR_H
