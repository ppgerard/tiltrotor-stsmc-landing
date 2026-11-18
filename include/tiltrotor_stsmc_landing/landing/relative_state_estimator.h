#ifndef LANDING_RELATIVE_STATE_ESTIMATOR_H
#define LANDING_RELATIVE_STATE_ESTIMATOR_H

// ROS front-end of the relative-state EKF (relative_state_filter.h). Turns the
// detector's corner pixels, the camera intrinsics, the raw rangefinder and the
// odometry into filter updates, and caches the outputs the guidance reads.
//
// The cached outputs are refreshed at the same points every cycle -- after the
// predict at the start of the control cycle, after a detection message, after a
// pose measurement -- so every gate in one cycle sees one consistent snapshot.

#include <map>

#include <apriltag_msgs/msg/april_tag_detection_array.hpp>
#include <eigen3/Eigen/Eigen>
#include <px4_msgs/msg/distance_sensor.hpp>
#include <sensor_msgs/msg/camera_info.hpp>

#include "rclcpp/rclcpp.hpp"

#include "tiltrotor_stsmc_landing/landing/attitude_history.h"
#include "tiltrotor_stsmc_landing/landing/landing_parameters.h"
#include "tiltrotor_stsmc_landing/landing/range_geometry.h"
#include "tiltrotor_stsmc_landing/landing/relative_state_filter.h"

namespace landing {

class RelativeStateEstimator {
public:
  void configure(const LandingParameters &params, const rclcpp::Time &now);

  // Seed from the first odometry message, so both estimators start level.
  void initialize(double time, const Eigen::Vector3d &position, const Eigen::Vector3d &velocity);
  bool initialized() const { return initialized_; }

  // Propagate to `time` and refresh the cached outputs (start of each cycle).
  void predict(double time);
  // The derivative of the reported position, as a measurement of v_rel.
  void addVelocity(double time, const Eigen::Vector3d &velocity);
  // The TF pose as a measurement (ekf_pose mode only).
  void addPose(double time, const Eigen::Vector3d &position, const rclcpp::Time &now);

  void onCameraInfo(const sensor_msgs::msg::CameraInfo &msg, const rclcpp::Logger &logger);
  void onDetections(const apriltag_msgs::msg::AprilTagDetectionArray &msg,
                    const AttitudeHistory &attitudes, rclcpp::Node &node);
  void onDistanceSensor(const px4_msgs::msg::DistanceSensor &msg,
                        const Eigen::Matrix3d &R_world_body, bool airborne, double time,
                        rclcpp::Node &node);

  // Cached outputs.
  const Eigen::Vector3d &position() const { return position_; }
  const Eigen::Vector3d &sigma() const { return sigma_; }
  double platformYaw() const { return platform_yaw_; }
  double platformYawSigma() const { return platform_yaw_sigma_; }
  // XY standard deviation, or 0 while the filter has nothing to say yet.
  double sigmaXY() const {
    if (!initialized_ || !measurement_received_) {
      return 0.0;
    }
    return sigma_.head<2>().norm();
  }

  // Whether a measurement has ever been ACCEPTED, and when the last one was.
  bool measurementReceived() const { return measurement_received_; }
  const rclcpp::Time &lastUpdateTime() const { return last_update_time_; }
  // Detection messages that carried at least one tag.
  long detectionsReceived() const { return detections_received_; }

  const RelativeStateFilter &filter() const { return filter_; }

private:
  void refresh();
  rclcpp::Time measurementTime(const rclcpp::Time &stamp, const rclcpp::Time &arrival,
                               const rclcpp::Logger &logger);

  // What the pipeline delay is worth when the stamps are on another clock.
  static constexpr double kLatencySigmaUnsynced = 0.08;  // [s]
  static constexpr double kImplausibleMeasurementAge = 3600.0;  // [s]
  static constexpr double kBlindZoneFloor = 0.0;  // the vehicle is not below the pad [m]

  RelativeStateFilter filter_;
  bool initialized_ = false;
  bool measurement_received_ = false;
  rclcpp::Time last_update_time_;
  long detections_received_ = 0;
  bool pixel_measurements_ = true;   // false in ekf_pose mode

  Eigen::Vector3d position_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d sigma_ = Eigen::Vector3d::Zero();
  double platform_yaw_ = 0.0;
  double platform_yaw_sigma_ = 0.0;

  // Camera.
  Eigen::Matrix3d R_body_camera_ = Eigen::Matrix3d::Identity();
  Eigen::Vector3d r_camera_body_ = Eigen::Vector3d::Zero();
  CameraIntrinsics camera_intrinsics_;
  bool camera_info_received_ = false;
  std::string camera_info_topic_;
  std::map<int, TagLayout> tag_layout_;
  bool detection_clock_differs_ = false;

  // Rangefinder and the blind zone below its minimum range.
  RangeGeometry range_geometry_;
  double beam_ceiling_ = 0.245;  // [m] derived per message from the beam's own minimum
  bool blind_zone_active_ = false;
  int beam_tilt_rejections_ = 0;
};

}  // namespace landing

#endif  // LANDING_RELATIVE_STATE_ESTIMATOR_H
