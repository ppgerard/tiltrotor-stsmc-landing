#include "tiltrotor_stsmc_landing/landing/tag_pose_estimator.h"

#include <cmath>

#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace landing {

namespace {

double wrapToPi(double angle) { return std::remainder(angle, 2.0 * M_PI); }

}  // namespace

void TagPoseEstimator::configure(const std::string &camera_frame_id,
                                 const std::string &platform_frame_id,
                                 const Eigen::Matrix3d &R_body_camera,
                                 const Eigen::Vector3d &r_camera_body, const rclcpp::Time &now) {
  camera_frame_id_ = camera_frame_id;
  platform_frame_id_ = platform_frame_id;
  R_body_camera_ = R_body_camera;
  r_camera_body_ = r_camera_body;
  last_update_time_ = now;
}

// dist_bottom is already EKF2's terrain estimate (lever-arm and tilt corrected),
// so it is assigned, not blended. Below kMinTrustedRangeAltitude the beam is
// inside its blind zone and EKF2 coasts while dist_bottom_valid stays TRUE, so
// the reading's own magnitude is the test; past it the odometry deltas carry
// the last measured value forward.
void TagPoseEstimator::onLocalPosition(const px4_msgs::msg::VehicleLocalPosition &msg,
                                       bool initialized) {
  const bool range_fresh = msg.dist_bottom_valid && std::isfinite(msg.dist_bottom) &&
                           msg.dist_bottom > kMinTrustedRangeAltitude;
  if (range_fresh && initialized) {
    estimate_(2) = msg.dist_bottom;
  }
}

TagPoseEstimator::PoseMeasurement TagPoseEstimator::update(const tf2_ros::Buffer &tf_buffer,
                                                           const AttitudeHistory &attitudes,
                                                           rclcpp::Node &node) {
  PoseMeasurement out;
  geometry_msgs::msg::TransformStamped transform;
  try {
    transform = tf_buffer.lookupTransform(camera_frame_id_, platform_frame_id_, tf2::TimePointZero);
  } catch (const tf2::TransformException &ex) {
    RCLCPP_DEBUG(node.get_logger(), "Transform lookup failed from '%s' to '%s': %s",
                 platform_frame_id_.c_str(), camera_frame_id_.c_str(), ex.what());
    return out;
  }

  const Eigen::Vector3d r_plat_cam_cam(transform.transform.translation.x,
                                       transform.transform.translation.y,
                                       transform.transform.translation.z);
  const Eigen::Matrix3d R_plat_cam =
      Eigen::Quaterniond(transform.transform.rotation.w, transform.transform.rotation.x,
                         transform.transform.rotation.y, transform.transform.rotation.z)
          .toRotationMatrix();

  // Pair the measurement with the vehicle attitude at its own timestamp.
  const rclcpp::Time measurement_stamp(transform.header.stamp, node.get_clock()->get_clock_type());
  Eigen::Quaterniond orientation_at_measurement;
  const bool stamp_usable = attitudes.at(measurement_stamp, orientation_at_measurement);
  if (!stamp_usable) {
    // Pair with the newest attitude instead: that loses the latency
    // compensation and nothing else.
    if (attitudes.empty()) {
      RCLCPP_WARN_THROTTLE(node.get_logger(), *node.get_clock(), 2000,
                           "Tag transform available but no vehicle attitude yet; "
                           "skipping the update.");
      return out;
    }
    orientation_at_measurement = attitudes.latest();

    const double measurement_age = (node.now() - measurement_stamp).seconds();
    if (std::abs(measurement_age) > kImplausibleMeasurementAge) {
      // A clock-domain mismatch is a fixed property of how the stack was
      // launched, so it is reported once.
      RCLCPP_WARN_ONCE(node.get_logger(),
                       "Tag stamp is not on this node's clock (apparent age %.0f s): the "
                       "transform is stamped on the simulator clock while this node uses "
                       "wall time. Pairing with the latest attitude for the rest of this "
                       "run, which costs only the latency compensation. To restore it, "
                       "bridge /clock and run this node with use_sim_time -- neither alone "
                       "is enough. If tf2 is also logging TF_OLD_DATA for the platform "
                       "frame, something else is publishing it on a second clock (usually "
                       "a leftover fake_tag_tf.py); run tools/tf_clock_check.py.",
                       measurement_age);
    } else {
      RCLCPP_WARN_THROTTLE(node.get_logger(), *node.get_clock(), 5000,
                           "Tag measurement is %.2f s old, beyond the %.1f s attitude "
                           "history; pairing with the latest attitude.",
                           measurement_age, attitudes.lengthSeconds());
    }
  }
  const Eigen::Matrix3d R_W_B = orientation_at_measurement.toRotationMatrix();

  //   p_rel = -R_W_B * (R_B_C * r_plat_cam_cam + r_cam_b_b)
  const Eigen::Vector3d r_plat_b_b = R_body_camera_ * r_plat_cam_cam + r_camera_body_;
  position_raw_ = -(R_W_B * r_plat_b_b);

  // Correct only on a NEW measurement (~15 Hz), not on every 100 Hz lookup.
  const tf2::TimePoint measurement_time = tf2_ros::fromMsg(transform.header.stamp);
  if (measurement_time > last_measurement_stamp_) {
    last_measurement_stamp_ = measurement_time;
    last_update_time_ = node.now();
    measurement_received_ = true;
    estimate_.head<2>() += kFusionAlpha * (position_raw_.head<2>() - estimate_.head<2>());
    updatePlatformYaw(R_W_B, R_plat_cam);

    out.fresh = true;
    out.position = position_raw_;
    out.time_seconds = stamp_usable ? measurement_stamp.seconds() : node.now().seconds();
  }
  return out;
}

// In-plane platform yaw: the one rotation two concentric tags observe well.
// Filtered hard, since the platform is static; nothing steers on it.
void TagPoseEstimator::updatePlatformYaw(const Eigen::Matrix3d &R_W_B,
                                         const Eigen::Matrix3d &R_plat_cam) {
  const Eigen::Matrix3d R_W_plat = R_W_B * R_body_camera_ * R_plat_cam;
  platform_yaw_raw_ = std::atan2(R_W_plat(1, 0), R_W_plat(0, 0));
  if (!platform_yaw_initialized_) {
    platform_yaw_filtered_ = platform_yaw_raw_;
    platform_yaw_initialized_ = true;
    return;
  }
  // Filter the wrapped difference so the estimate does not take the long way
  // round when the raw yaw crosses +/-pi.
  platform_yaw_filtered_ = wrapToPi(
      platform_yaw_filtered_ + kPlatformYawAlpha * wrapToPi(platform_yaw_raw_ - platform_yaw_filtered_));
}

}  // namespace landing
