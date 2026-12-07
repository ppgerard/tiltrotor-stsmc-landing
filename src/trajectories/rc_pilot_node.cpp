// RC pilot mode: your controllers flown in offboard with the RC sticks, as PX4
// Position mode (trajectory:=rc). Design: docs/knowledge/rc-pilot-mode.md (workspace).
//
// In:  /fmu/out/manual_control_setpoint (25 Hz), /fmu/out/vehicle_odometry,
//      the vehicle status (offboard entry and exit).
// Out: command/trajectory, the reference every controller already tracks
//      (offboard_controller_node for STSMC / INDI, unified_controller_node).
//
// Engagement: you fly up in PX4 Position, then switch to offboard. Until then the
// node publishes the vehicle's own position and heading (PX4 needs a setpoint
// stream to accept offboard, and the handover is a no-op). On entry it latches
// position, velocity and heading; the sticks then move the reference
// (rc_pilot.h). Leaving offboard stops it; the next entry latches again.
//
// Nothing here can keep you out of control: the PX4 mode switch and kill switch
// act inside PX4, and COM_RC_OVERRIDE bit 1 (override in offboard) must stay 0 so
// stick motion does not drop offboard (docs/howto/hardware-readiness.md).

#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include <eigen3/Eigen/Eigen>

#include <rclcpp/rclcpp.hpp>
#include <trajectory_msgs/msg/multi_dof_joint_trajectory_point.hpp>
#include <px4_msgs/msg/manual_control_setpoint.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>

#include "tiltrotor_stsmc_landing/common/control_config.h"
#include "tiltrotor_stsmc_landing/common/px4_frame_conversions.h"
#include "tiltrotor_stsmc_landing/trajectories/rc_pilot.h"

class RcPilotNode : public rclcpp::Node {
 public:
  RcPilotNode() : Node("rc_pilot"), pilot_(readConfig()) {
    const std::string status_topic = this->declare_parameter<std::string>(
        "topics_names.status_topic", "/fmu/out/vehicle_status_v1");
    const std::string sticks_topic = this->declare_parameter<std::string>(
        "topics_names.manual_control_topic", "/fmu/out/manual_control_setpoint");

    rmw_qos_profile_t qos_profile = rmw_qos_profile_sensor_data;
    auto qos = rclcpp::QoS(rclcpp::QoSInitialization(qos_profile.history, 5), qos_profile);
    odometry_sub_ = this->create_subscription<px4_msgs::msg::VehicleOdometry>(
        "/fmu/out/vehicle_odometry", qos, [this](px4_msgs::msg::VehicleOdometry::SharedPtr msg) {
          Eigen::Vector3d angular_velocity;
          px4_frames::eigenOdometryFromPX4Msg(msg, position_, orientation_, velocity_, angular_velocity);
          odometry_received_ = true;
        });
    status_sub_ = this->create_subscription<px4_msgs::msg::VehicleStatus>(
        status_topic, qos, std::bind(&RcPilotNode::statusCallback, this, std::placeholders::_1));
    sticks_sub_ = this->create_subscription<px4_msgs::msg::ManualControlSetpoint>(
        sticks_topic, qos, [this](px4_msgs::msg::ManualControlSetpoint::SharedPtr msg) {
          sticks_.roll = msg->roll;
          sticks_.pitch = msg->pitch;
          sticks_.yaw = msg->yaw;
          sticks_.throttle = msg->throttle;
          sticks_.valid = msg->valid;
          last_sticks_ = this->now();  // age on this node's clock: PX4's timestamp is another clock
          sticks_received_ = true;
        });
    publisher_ = this->create_publisher<trajectory_msgs::msg::MultiDOFJointTrajectoryPoint>(
        "command/trajectory", 10);
    timer_ = this->create_wall_timer(std::chrono::duration<double>(px4_offboard::kControlPeriodSeconds),
                                     std::bind(&RcPilotNode::update, this));
    RCLCPP_INFO(this->get_logger(),
                "RC pilot mode: %.1f m/s horizontal, %.1f up / %.1f down m/s, %.0f deg/s yaw, "
                "%.1f / %.1f m/s^2, radius %.0f m, altitude %.1f-%.1f m, sticks stale after %.2f s. "
                "Sticks on %s.",
                config_.max_velocity_xy, config_.max_velocity_up, config_.max_velocity_down,
                config_.max_yaw_rate * 180.0 / M_PI, config_.max_acceleration_xy, config_.max_acceleration_z,
                config_.max_radius, config_.min_altitude, config_.max_altitude, config_.stale_seconds,
                sticks_topic.c_str());
  }

 private:
  // Every value's default is rc_pilot::Config's (one source); a launch may override.
  rc_pilot::Config readConfig() {
    rc_pilot::Config c;
    auto p = [this](const std::string &name, double value) {
      return this->declare_parameter<double>("rc_pilot." + name, value);
    };
    c.deadzone = p("deadzone", c.deadzone);
    c.expo_xy = p("expo_xy", c.expo_xy);
    c.expo_z = p("expo_z", c.expo_z);
    c.expo_yaw = p("expo_yaw", c.expo_yaw);
    c.max_velocity_xy = p("max_velocity_xy", c.max_velocity_xy);
    c.max_velocity_up = p("max_velocity_up", c.max_velocity_up);
    c.max_velocity_down = p("max_velocity_down", c.max_velocity_down);
    c.max_yaw_rate = p("max_yaw_rate_deg", c.max_yaw_rate * 180.0 / M_PI) * M_PI / 180.0;
    c.max_yaw_acceleration = p("max_yaw_acceleration_deg", c.max_yaw_acceleration * 180.0 / M_PI) * M_PI / 180.0;
    c.max_acceleration_xy = p("max_acceleration_xy", c.max_acceleration_xy);
    c.max_acceleration_z = p("max_acceleration_z", c.max_acceleration_z);
    c.max_jerk_xy = p("max_jerk_xy", c.max_jerk_xy);
    c.max_jerk_z = p("max_jerk_z", c.max_jerk_z);
    c.reference_bandwidth = p("reference_bandwidth", c.reference_bandwidth);
    c.max_radius = p("max_radius", c.max_radius);
    c.min_altitude = p("min_altitude", c.min_altitude);
    c.max_altitude = p("max_altitude", c.max_altitude);
    c.stale_seconds = p("stale_seconds", c.stale_seconds);
    config_ = c;
    return c;
  }

  static double yawOf(const Eigen::Quaterniond &q) {
    const Eigen::Matrix3d R = q.toRotationMatrix();
    return std::atan2(R(1, 0), R(0, 0));
  }

  void statusCallback(const px4_msgs::msg::VehicleStatus::SharedPtr msg) {
    const bool offboard = msg->nav_state == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD;
    if (offboard && !offboard_active_ && odometry_received_) {
      pilot_.engage(position_, velocity_, yawOf(orientation_));
      RCLCPP_INFO(this->get_logger(),
                  "Offboard engaged: reference latched at [%.2f %.2f %.2f], heading %.1f deg (ENU). "
                  "Sticks fly the reference; centred sticks hold.",
                  position_(0), position_(1), position_(2), yawOf(orientation_) * 180.0 / M_PI);
    }
    if (!offboard && offboard_active_) {
      pilot_.disengage();
      RCLCPP_WARN(this->get_logger(), "Left offboard: PX4 flies. The next offboard entry latches again.");
    }
    offboard_active_ = offboard;
  }

  void update() {
    if (!odometry_received_) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                           "Waiting for odometry before publishing setpoints.");
      return;
    }
    if (!pilot_.engaged()) {
      // The vehicle's own pose: makes offboard enterable and the handover a no-op.
      publish(position_, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), yawOf(orientation_), 0.0);
      return;
    }
    rc_pilot::Sticks s = sticks_;
    s.age_seconds = sticks_received_ ? (this->now() - last_sticks_).seconds() : 1e9;
    pilot_.step(s, px4_offboard::kControlPeriodSeconds);
    if (pilot_.stale()) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                           "Sticks stale or invalid (age %.2f s, valid %d): holding. PX4's RC-loss "
                           "failsafe acts after COM_RC_LOSS_T.", s.age_seconds, s.valid ? 1 : 0);
    }
    publish(pilot_.position(), pilot_.velocity(), pilot_.acceleration(), pilot_.yaw(), pilot_.yawRate());
  }

  void publish(const Eigen::Vector3d &position, const Eigen::Vector3d &velocity,
               const Eigen::Vector3d &acceleration, double yaw, double yaw_rate) {
    trajectory_msgs::msg::MultiDOFJointTrajectoryPoint point;
    point.transforms.resize(1);
    point.velocities.resize(1);
    point.accelerations.resize(1);
    point.transforms[0].translation.x = position(0);
    point.transforms[0].translation.y = position(1);
    point.transforms[0].translation.z = position(2);
    const Eigen::Quaterniond q(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()));
    point.transforms[0].rotation.x = q.x();
    point.transforms[0].rotation.y = q.y();
    point.transforms[0].rotation.z = q.z();
    point.transforms[0].rotation.w = q.w();
    point.velocities[0].linear.x = velocity(0);
    point.velocities[0].linear.y = velocity(1);
    point.velocities[0].linear.z = velocity(2);
    point.velocities[0].angular.z = yaw_rate;
    // The acceleration is a state of the jerk-limited reference model, so it is
    // smooth and safe to feed forward (unlike a differenced velocity).
    point.accelerations[0].linear.x = acceleration(0);
    point.accelerations[0].linear.y = acceleration(1);
    point.accelerations[0].linear.z = acceleration(2);
    publisher_->publish(point);
  }

  rc_pilot::Config config_;
  rc_pilot::RcPilot pilot_;
  rc_pilot::Sticks sticks_;
  rclcpp::Time last_sticks_{0, 0, RCL_ROS_TIME};
  bool sticks_received_ = false;
  bool odometry_received_ = false;
  bool offboard_active_ = false;
  Eigen::Vector3d position_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d velocity_ = Eigen::Vector3d::Zero();
  Eigen::Quaterniond orientation_ = Eigen::Quaterniond::Identity();

  rclcpp::Subscription<px4_msgs::msg::VehicleOdometry>::SharedPtr odometry_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr status_sub_;
  rclcpp::Subscription<px4_msgs::msg::ManualControlSetpoint>::SharedPtr sticks_sub_;
  rclcpp::Publisher<trajectory_msgs::msg::MultiDOFJointTrajectoryPoint>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RcPilotNode>());
  rclcpp::shutdown();
  return 0;
}
