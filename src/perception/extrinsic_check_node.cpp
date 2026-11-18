// Ground check of the camera extrinsic, before anything is armed.
//
// Publishes the tag's position in BODY FLU, r_plat_b_b = R_b_cam * r_plat_cam +
// r_cam_b, on /landing/tag_in_body. It uses camera geometry and nothing else: no
// attitude, no heading, no flight controller. That is what makes it the right
// signal for validating R_b_cam -- a heading error and a camera-rotation error
// look identical in any world-frame quantity, and a synthetic tag shares the
// constant with the code it feeds, so only a real camera can catch it.
//
// Park the aircraft over the tag and read the topic, then move the AIRCRAFT (not
// the tag) in a known BODY direction:
//   directly above the tag  ->  [ 0,  0, -h ]
//   moved 0.5 m FORWARD     ->  x goes to -0.5  (the tag is now behind you)
//   moved 0.5 m LEFT        ->  y goes to -0.5  (the tag is now to your right)
// Wrong signs on BOTH lateral axes is a 180 deg boresight error; one axis wrong
// is a 90 deg error. Fix with landing_parameters.camera_rotation_z_deg / _x_deg.
//
// The camera parameters are the landing node's own (landing_parameters.*) and
// R_b_cam comes from the same helper, so the check validates exactly what the
// landing node will use.

#include <memory>
#include <string>

#include <eigen3/Eigen/Eigen>

#include <geometry_msgs/msg/vector3.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "tiltrotor_stsmc_landing/common/camera_extrinsics.h"

class ExtrinsicCheckNode : public rclcpp::Node {
 public:
  ExtrinsicCheckNode() : Node("extrinsic_check") {
    camera_frame_id_ = this->declare_parameter<std::string>(
        "landing_parameters.camera_frame_id", "t2_cruza_vtol_0/camera_link/imager");
    platform_frame_id_ = this->declare_parameter<std::string>(
        "landing_parameters.platform_frame_id", "platform");
    r_cam_b_b_ << this->declare_parameter<double>("landing_parameters.camera_offset_body.x", 0.0),
                  this->declare_parameter<double>("landing_parameters.camera_offset_body.y", 0.0),
                  this->declare_parameter<double>("landing_parameters.camera_offset_body.z", -0.10);
    R_b_cam_ = px4_offboard::bodyFromCameraOptical(
        this->declare_parameter<double>("landing_parameters.camera_rotation_z_deg", 90.0),
        this->declare_parameter<double>("landing_parameters.camera_rotation_x_deg", 180.0));

    tag_body_pub_ = this->create_publisher<geometry_msgs::msg::Vector3>("/landing/tag_in_body", 10);
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    timer_ = this->create_wall_timer(std::chrono::milliseconds(50),
                                     std::bind(&ExtrinsicCheckNode::update, this));

    RCLCPP_INFO(this->get_logger(),
                "Extrinsic check: '%s' in '%s', camera offset [%.3f %.3f %.3f] m. "
                "Publishing /landing/tag_in_body (body FLU).",
                platform_frame_id_.c_str(), camera_frame_id_.c_str(),
                r_cam_b_b_(0), r_cam_b_b_(1), r_cam_b_b_(2));
  }

 private:
  void update() {
    geometry_msgs::msg::TransformStamped transform;
    try {
      transform = tf_buffer_->lookupTransform(camera_frame_id_, platform_frame_id_,
                                              tf2::TimePointZero);
    } catch (const tf2::TransformException &ex) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                           "No transform '%s' -> '%s' yet: %s", platform_frame_id_.c_str(),
                           camera_frame_id_.c_str(), ex.what());
      return;
    }
    // A cached transform is not a detection: the buffer keeps the last one and
    // the detector publishes empty TF messages when it sees nothing. Publish
    // only when the stamp advances.
    const rclcpp::Time stamp(transform.header.stamp, this->get_clock()->get_clock_type());
    if (have_last_stamp_ && stamp <= last_stamp_) {
      return;
    }
    have_last_stamp_ = true;
    last_stamp_ = stamp;

    const Eigen::Vector3d r_plat_cam_cam(transform.transform.translation.x,
                                         transform.transform.translation.y,
                                         transform.transform.translation.z);
    const Eigen::Vector3d r_plat_b_b = R_b_cam_ * r_plat_cam_cam + r_cam_b_b_;
    geometry_msgs::msg::Vector3 msg;
    msg.x = r_plat_b_b(0);
    msg.y = r_plat_b_b(1);
    msg.z = r_plat_b_b(2);
    tag_body_pub_->publish(msg);
    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                         "tag in body FLU: [%+.3f %+.3f %+.3f] m", msg.x, msg.y, msg.z);
  }

  std::string camera_frame_id_;
  std::string platform_frame_id_;
  Eigen::Vector3d r_cam_b_b_ = Eigen::Vector3d::Zero();
  Eigen::Matrix3d R_b_cam_ = Eigen::Matrix3d::Identity();
  rclcpp::Time last_stamp_;
  bool have_last_stamp_ = false;

  rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr tag_body_pub_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ExtrinsicCheckNode>());
  rclcpp::shutdown();
  return 0;
}
