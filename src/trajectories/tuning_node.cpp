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

// steps_publisher_node (trajectory:=tuning): a CONSTANT setpoint at
// [1.5, 0, 3.0] m with zero velocity, for gain tuning and chattering
// measurements in a settled hover.
//
// It deliberately publishes NO accelerations field, so the controller's
// reference acceleration is identically zero: that is what makes this rig the
// reference-chain-free control for the landing rig.
//
// Inspired by https://github.com/Jaeyoung-Lim/mavros_controllers

#include <chrono>
#include <memory>

#include "tiltrotor_stsmc_landing/common/control_config.h"
#include "rclcpp/rclcpp.hpp"
#include "trajectory_msgs/msg/multi_dof_joint_trajectory_point.hpp"

class StepsPublisherNode : public rclcpp::Node {
public:
  StepsPublisherNode() : Node("steps_publisher") {
    publisher_ = this->create_publisher<trajectory_msgs::msg::MultiDOFJointTrajectoryPoint>("command/trajectory", 10);
    timer_ = this->create_wall_timer(std::chrono::duration<double>(px4_offboard::kControlPeriodSeconds),
                                     std::bind(&StepsPublisherNode::publishSetpoint, this));
  }

private:
  void publishSetpoint() {
    trajectory_msgs::msg::MultiDOFJointTrajectoryPoint point;
    point.transforms.resize(1);
    point.velocities.resize(1);
    point.transforms[0].translation.x = kSetpoint[0];
    point.transforms[0].translation.y = kSetpoint[1];
    point.transforms[0].translation.z = kSetpoint[2];
    point.transforms[0].rotation.w = 1.0;  // yaw 0
    publisher_->publish(point);
  }

  static constexpr double kSetpoint[3] = {1.5, 0.0, 3.0};  // [m], world ENU

  rclcpp::Publisher<trajectory_msgs::msg::MultiDOFJointTrajectoryPoint>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<StepsPublisherNode>());
  rclcpp::shutdown();
  return 0;
}
