/****************************************************************************
 *
 *   Copyright (c) 2023, SMART Research Group, Saxion University of
 *   Applied Sciences.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

#ifndef CONTROLLER_CONTROLLER_NODE_H
#define CONTROLLER_CONTROLLER_NODE_H

// offboard_controller_node: tracks the setpoints on command/trajectory with the
// selected control law (controller_type: smc | stsmc | indi) and commands PX4 in
// offboard DIRECT-ACTUATOR mode (actuator_motors + actuator_servos).
//
//   odometry + reference -> control law -> wrench -> ActuatorAllocator -> PX4
//
// Actuator commands are published only while PX4 is in offboard; the law runs
// from node start and is reset on every offboard entry.

#include <memory>
#include <string>

#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <px4_msgs/msg/actuator_motors.hpp>
#include <px4_msgs/msg/actuator_servos.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/sensor_combined.hpp>
#include <px4_msgs/msg/vehicle_angular_velocity.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <trajectory_msgs/msg/multi_dof_joint_trajectory_point.hpp>

#include "rclcpp/rclcpp.hpp"

#include "tiltrotor_stsmc_landing/common/odometry_watchdog.h"
#include "tiltrotor_stsmc_landing/control/actuator_allocator.h"
#include "tiltrotor_stsmc_landing/control/controller_base.h"

class IndiController;

class ControllerNode : public rclcpp::Node {
public:
    ControllerNode();

private:
    // Parameters (controller_node_params.cpp).
    void loadParams();
    void loadVehicleParams();
    void loadSharedGains();
    void loadStSmcGains();
    void loadSmcGains();
    void loadIndiGains();

    // Callbacks.
    void commandTrajectoryCallback(const trajectory_msgs::msg::MultiDOFJointTrajectoryPoint &msg);
    void vehicleOdometryCallback(const px4_msgs::msg::VehicleOdometry::SharedPtr odom_msg);
    void vehicleStatusCallback(const px4_msgs::msg::VehicleStatus::SharedPtr status_msg);
    void servosStatusCallback(const px4_msgs::msg::ActuatorServos::SharedPtr servos_msg);
    // INDI's optional measurements (see loadIndiGains()).
    void angularVelocityCallback(const px4_msgs::msg::VehicleAngularVelocity::SharedPtr msg);
    void sensorCombinedCallback(const px4_msgs::msg::SensorCombined::SharedPtr msg);

    // Control cycle.
    void updateControllerOutput();
    // Odometry lost (odometry_timeout_ms): nothing is commanded, PX4 is asked for Position mode. True while lost.
    bool handleOdometryLoss();
    double steadySeconds() { return steady_clock_.now().seconds(); }
    void updateIndiMeasurements();

    // Publishing.
    void publishOffboardControlModeMsg();
    void publishActuatorMotorsMsg(const Eigen::VectorXd &throttles);
    void publishActuatorServosMsg(double tilt_1_rad, double tilt_2_rad);
    void publishDiagnostics(const Eigen::VectorXd &wrench, uint64_t timestamp);

    std::unique_ptr<ControllerBase> controller_;
    std::string controller_type_;
    px4_offboard::ActuatorAllocator allocator_;
    px4_offboard::AllocatorConfig allocation_;

    // Vehicle and output configuration.
    bool in_sitl_mode_ = true;
    int tilt_1_servo_index_ = 4;
    int tilt_2_servo_index_ = 5;

    // INDI (set only when controller_type is indi; non-owning).
    IndiController *indi_ = nullptr;
    bool indi_use_px4_omega_dot_ = false;
    bool indi_use_px4_accel_ = false;
    // PX4 timestamps of the last measurement of each kind, for freshness.
    uint64_t last_omega_dot_us_ = 0;
    uint64_t last_spf_us_ = 0;
    double measured_tilt_1_rad_ = 0.0;
    double measured_tilt_2_rad_ = 0.0;

    // State.
    rclcpp::Clock steady_clock_{RCL_STEADY_TIME};
    px4_msgs::msg::VehicleStatus current_status_;
    uint64_t last_odometry_timestamp_ = 0;
    bool odometry_received_ = false;
    bool engaged_at_loss_ = false;   // offboard when the odometry was lost: only then PX4 is asked for Position
    px4_offboard::OdometryWatchdog watchdog_;   // on this node's steady clock

    // Topic names.
    std::string command_traj_topic_;
    std::string odometry_topic_;
    std::string status_topic_;
    std::string servos_status_topic_;
    std::string offboard_control_topic_;
    std::string actuator_control_topic_;
    std::string servos_control_topic_;

    // Timers.
    rclcpp::TimerBase::SharedPtr controller_timer_;
    rclcpp::TimerBase::SharedPtr offboard_timer_;

    // Subscribers.
    rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr vehicle_status_sub_;
    rclcpp::Subscription<px4_msgs::msg::VehicleOdometry>::SharedPtr vehicle_odometry_sub_;
    rclcpp::Subscription<trajectory_msgs::msg::MultiDOFJointTrajectoryPoint>::SharedPtr command_trajectory_sub_;
    rclcpp::Subscription<px4_msgs::msg::ActuatorServos>::SharedPtr servos_status_sub_;
    rclcpp::Subscription<px4_msgs::msg::VehicleAngularVelocity>::SharedPtr angular_velocity_sub_;
    rclcpp::Subscription<px4_msgs::msg::SensorCombined>::SharedPtr sensor_combined_sub_;

    // Publishers.
    rclcpp::Publisher<px4_msgs::msg::ActuatorMotors>::SharedPtr actuator_motors_publisher_;
    rclcpp::Publisher<px4_msgs::msg::ActuatorServos>::SharedPtr actuator_servos_publisher_;
    rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr offboard_control_mode_publisher_;
    rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr vehicle_command_publisher_;
    // Diagnostics, all stamped with the odometry timestamp of the cycle:
    //   /landing/wrench               [tau_x tau_y tau_z] and thrust, before allocation
    //   /landing/f_ext                the external-force estimate, world frame [N]
    //   /landing/attitude_reference   omega_ref (torque field) and I_a_d (force field)
    //   /landing/sliding_surface      s_R (torque field) and s (force field)
    rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_publisher_;
    rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr f_ext_publisher_;
    rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr attitude_reference_publisher_;
    rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr sliding_surface_publisher_;
};

#endif  // CONTROLLER_CONTROLLER_NODE_H
