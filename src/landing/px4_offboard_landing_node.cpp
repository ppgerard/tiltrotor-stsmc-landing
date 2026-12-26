// px4_offboard_landing_node: the same landing guidance, but the setpoints go
// straight to PX4's own position controller (OffboardControlMode position +
// TrajectorySetpoint) instead of through offboard_controller_node. The PX4
// baseline arm of every comparison.

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include "tiltrotor_stsmc_landing/common/offboard_mode_period.h"
#include "tiltrotor_stsmc_landing/common/px4_frame_conversions.h"
#include "tiltrotor_stsmc_landing/landing/landing_trajectory_base.h"


class Px4OffboardLandingNode : public LandingTrajectoryNodeBase {
public:
  Px4OffboardLandingNode() : LandingTrajectoryNodeBase("px4_offboard_trajectory_publisher") {
    offboard_control_mode_publisher_ = this->create_publisher<px4_msgs::msg::OffboardControlMode>
        ("/fmu/in/offboard_control_mode", 10);
    trajectory_setpoint_publisher_ = this->create_publisher<px4_msgs::msg::TrajectorySetpoint>
        ("/fmu/in/trajectory_setpoint", 10);

    offboard_timer_ = this->create_wall_timer(px4_offboard::offboardModePeriod(*this),
                                              std::bind(&Px4OffboardLandingNode::publishOffboardControlModeMsg, this));
  }

protected:
  void onSetpointPublished() override {
    publishTrajectorySetpoint();
  }

private:
  void publishOffboardControlModeMsg() {
    px4_msgs::msg::OffboardControlMode offboard_msg{};
    offboard_msg.position = true;
    offboard_msg.velocity = true;
    offboard_msg.acceleration = true;
    offboard_msg.body_rate = false;
    offboard_msg.attitude = false;
    offboard_msg.thrust_and_torque = false;
    offboard_msg.direct_actuator = false;
    offboard_msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
    offboard_control_mode_publisher_->publish(offboard_msg);
    RCLCPP_INFO_ONCE(get_logger(), "Offboard enabled");
  }

  void publishTrajectorySetpoint() {
    // Publish the current trajectory setpoint (position, velocity, acceleration) to PX4 in NED frame
    px4_msgs::msg::TrajectorySetpoint setpoint{};

    Eigen::Vector3d position_NED = px4_frames::rotateVectorFromToENU_NED(r_position_W_);
    Eigen::Vector3d velocity_NED = px4_frames::rotateVectorFromToENU_NED(r_velocity_W_);
    // The disturbance-observer feedforward (zero unless px4_wind_feedforward):
    // cancel the estimated external force, a_ff = -f_hat / m.
    Eigen::Vector3d acceleration_W = r_acceleration_W_;
    acceleration_W.head<2>() += windFeedforwardAcceleration();
    Eigen::Vector3d acceleration_NED = px4_frames::rotateVectorFromToENU_NED(acceleration_W);

    setpoint.position[0] = position_NED(0);
    setpoint.position[1] = position_NED(1);
    setpoint.position[2] = position_NED(2);

    setpoint.velocity[0] = velocity_NED(0);
    setpoint.velocity[1] = velocity_NED(1);
    setpoint.velocity[2] = velocity_NED(2);

    setpoint.acceleration[0] = acceleration_NED(0);
    setpoint.acceleration[1] = acceleration_NED(1);
    setpoint.acceleration[2] = acceleration_NED(2);

    // Yaw. NaN by default -- PX4 then holds no heading at all and the airframe
    // weathervanes passively: measured settling 26 deg off the wind at 7.5 m/s
    // side-on, against the STSMC arm which is PINNED to the platform heading at
    // 90 deg to the same wind. That is a 2.2x difference in aerodynamic force
    // (effective Cd*A 0.0715 against 0.178) and it made the baseline unfair.
    // PX4_YAW_SP_DEG (NED degrees) pins PX4 to the same heading the STSMC holds.
    // Unset -> NaN -> bit-exact the previous behaviour.
    // A heading mode other than platform takes over: the guidance's heading,
    // converted to NED (psi_NED = pi/2 - psi_ENU); free -> NaN, PX4 holds none.
    if (headingMode() != landing::HeadingMode::kPlatform) {
      if (headingMode() == landing::HeadingMode::kFree) {
        setpoint.yaw = std::numeric_limits<float>::quiet_NaN();
      } else {
        setpoint.yaw = static_cast<float>(landing::wrapAngle(M_PI / 2.0 - headingReference()));
      }
      setpoint.yawspeed = std::numeric_limits<float>::quiet_NaN();
    } else {
      static const char *yaw_env = std::getenv("PX4_YAW_SP_DEG");
      if (yaw_env != nullptr && yaw_env[0] != '\0') {
        setpoint.yaw = static_cast<float>(std::atof(yaw_env) * M_PI / 180.0);
        setpoint.yawspeed = 0.0f;
      } else {
        setpoint.yaw = std::numeric_limits<float>::quiet_NaN();
        setpoint.yawspeed = std::numeric_limits<float>::quiet_NaN();
      }
    }

    setpoint.timestamp = this->get_clock()->now().nanoseconds() / 1000;

    trajectory_setpoint_publisher_->publish(setpoint);
  }

  rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr offboard_control_mode_publisher_;
  rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr trajectory_setpoint_publisher_;
  rclcpp::TimerBase::SharedPtr offboard_timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<Px4OffboardLandingNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
