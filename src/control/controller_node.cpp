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

#include "tiltrotor_stsmc_landing/common/offboard_mode_period.h"
#include "tiltrotor_stsmc_landing/control/controller_node.h"

#include <algorithm>
#include <chrono>
#include <cmath>

#include "tiltrotor_stsmc_landing/common/control_config.h"
#include "tiltrotor_stsmc_landing/common/px4_frame_conversions.h"
#include "tiltrotor_stsmc_landing/control/indi_controller.h"
#include "tiltrotor_stsmc_landing/control/smc_controller.h"
#include "tiltrotor_stsmc_landing/control/st_smc_controller.h"

using std::placeholders::_1;

namespace {

// Unpacks a trajectory point. Returns false and writes nothing when the message
// carries no transform: such a point carries no setpoint.
bool eigenTrajectoryPointFromMsg(const trajectory_msgs::msg::MultiDOFJointTrajectoryPoint &msg,
                                 Eigen::Vector3d &position_W, Eigen::Quaterniond &orientation_W_B,
                                 Eigen::Vector3d &velocity_W, Eigen::Vector3d &angular_velocity_W,
                                 Eigen::Vector3d &acceleration_W) {
    if (msg.transforms.empty()) {
        return false;
    }
    position_W << msg.transforms[0].translation.x, msg.transforms[0].translation.y,
        msg.transforms[0].translation.z;
    orientation_W_B = Eigen::Quaterniond(msg.transforms[0].rotation.w, msg.transforms[0].rotation.x,
                                         msg.transforms[0].rotation.y, msg.transforms[0].rotation.z);
    if (!msg.velocities.empty()) {
        velocity_W << msg.velocities[0].linear.x, msg.velocities[0].linear.y,
            msg.velocities[0].linear.z;
        angular_velocity_W << msg.velocities[0].angular.x, msg.velocities[0].angular.y,
            msg.velocities[0].angular.z;
    } else {
        velocity_W.setZero();
        angular_velocity_W.setZero();
    }
    if (!msg.accelerations.empty()) {
        acceleration_W << msg.accelerations[0].linear.x, msg.accelerations[0].linear.y,
            msg.accelerations[0].linear.z;
    } else {
        acceleration_W.setZero();
    }
    return true;
}

}  // namespace

ControllerNode::ControllerNode() : Node("controller_node") {
    this->declare_parameter<std::string>("controller_type", "smc");
    controller_type_ = this->get_parameter("controller_type").as_string();
    if (controller_type_ == "stsmc") {
        controller_ = std::make_unique<StSmcController>();
    } else if (controller_type_ == "indi") {
        auto indi = std::make_unique<IndiController>();
        indi_ = indi.get();
        controller_ = std::move(indi);
    } else {
        if (controller_type_ != "smc") {
            RCLCPP_WARN(this->get_logger(), "Unknown controller_type '%s', falling back to 'smc'.",
                        controller_type_.c_str());
            controller_type_ = "smc";
        }
        controller_ = std::make_unique<SmcController>();
    }

    loadParams();

    // PX4 topics are best-effort.
    rmw_qos_profile_t qos_profile = rmw_qos_profile_sensor_data;
    auto qos = rclcpp::QoS(rclcpp::QoSInitialization(qos_profile.history, 5), qos_profile);

    vehicle_odometry_sub_ = this->create_subscription<px4_msgs::msg::VehicleOdometry>(
        odometry_topic_, qos, std::bind(&ControllerNode::vehicleOdometryCallback, this, _1));
    vehicle_status_sub_ = this->create_subscription<px4_msgs::msg::VehicleStatus>(
        status_topic_, qos, std::bind(&ControllerNode::vehicleStatusCallback, this, _1));
    command_trajectory_sub_ =
        this->create_subscription<trajectory_msgs::msg::MultiDOFJointTrajectoryPoint>(
            command_traj_topic_, 10, std::bind(&ControllerNode::commandTrajectoryCallback, this, _1));
    servos_status_sub_ = this->create_subscription<px4_msgs::msg::ActuatorServos>(
        servos_status_topic_, qos, std::bind(&ControllerNode::servosStatusCallback, this, _1));
    // INDI's optional measurements, subscribed only when asked for so every other
    // law subscribes to exactly the topics above.
    if (indi_ != nullptr && indi_use_px4_omega_dot_) {
        angular_velocity_sub_ = this->create_subscription<px4_msgs::msg::VehicleAngularVelocity>(
            "/fmu/out/vehicle_angular_velocity", qos,
            std::bind(&ControllerNode::angularVelocityCallback, this, _1));
    }
    if (indi_ != nullptr && indi_use_px4_accel_) {
        sensor_combined_sub_ = this->create_subscription<px4_msgs::msg::SensorCombined>(
            "/fmu/out/sensor_combined", qos,
            std::bind(&ControllerNode::sensorCombinedCallback, this, _1));
    }

    actuator_motors_publisher_ =
        this->create_publisher<px4_msgs::msg::ActuatorMotors>(actuator_control_topic_, 10);
    actuator_servos_publisher_ =
        this->create_publisher<px4_msgs::msg::ActuatorServos>(servos_control_topic_, 10);
    offboard_control_mode_publisher_ =
        this->create_publisher<px4_msgs::msg::OffboardControlMode>(offboard_control_topic_, 10);
    wrench_publisher_ = this->create_publisher<geometry_msgs::msg::WrenchStamped>("/landing/wrench", 10);
    f_ext_publisher_ = this->create_publisher<geometry_msgs::msg::WrenchStamped>("/landing/f_ext", 10);
    attitude_reference_publisher_ =
        this->create_publisher<geometry_msgs::msg::WrenchStamped>("/landing/attitude_reference", 10);
    sliding_surface_publisher_ =
        this->create_publisher<geometry_msgs::msg::WrenchStamped>("/landing/sliding_surface", 10);

    // 0 (the default): no check, as before. The vehicle sets it (exp_params.yaml).
    const double odometry_timeout = 1e-3 * this->declare_parameter<double>("odometry_timeout_ms", 0.0);
    watchdog_ = px4_offboard::OdometryWatchdog(odometry_timeout);
    if (odometry_timeout > 0.0) {
        vehicle_command_publisher_ =
            this->create_publisher<px4_msgs::msg::VehicleCommand>("/fmu/in/vehicle_command", 10);
    }

    offboard_timer_ = this->create_wall_timer(px4_offboard::offboardModePeriod(*this),
                                              [this]() { publishOffboardControlModeMsg(); });
    controller_timer_ = this->create_wall_timer(
        std::chrono::duration<double>(px4_offboard::kControlPeriodSeconds),
        [this]() { updateControllerOutput(); });
}

// ---- Callbacks ---------------------------------------------------------------

void ControllerNode::commandTrajectoryCallback(
    const trajectory_msgs::msg::MultiDOFJointTrajectoryPoint &msg) {
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
    Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
    Eigen::Vector3d angular_velocity = Eigen::Vector3d::Zero();
    Eigen::Vector3d acceleration = Eigen::Vector3d::Zero();

    // A point with no transform carries no setpoint: hold the previous one.
    if (!eigenTrajectoryPointFromMsg(msg, position, orientation, velocity, angular_velocity,
                                     acceleration)) {
        RCLCPP_WARN_THROTTLE(get_logger(), *this->get_clock(), 5000,
                             "Ignoring trajectory point with no transform.");
        return;
    }
    controller_->setTrajectoryPoint(position, velocity, acceleration, orientation, angular_velocity);
    RCLCPP_INFO_ONCE(get_logger(), "Controller got first command message.");
}

void ControllerNode::vehicleOdometryCallback(const px4_msgs::msg::VehicleOdometry::SharedPtr odom_msg) {
    RCLCPP_INFO_ONCE(get_logger(), "Controller got first odometry message.");
    last_odometry_timestamp_ = odom_msg->timestamp;

    Eigen::Vector3d position;
    Eigen::Vector3d velocity;
    Eigen::Quaterniond orientation;
    Eigen::Vector3d angular_velocity;
    px4_frames::eigenOdometryFromPX4Msg(odom_msg, position, orientation, velocity, angular_velocity);

    controller_->setOdometry(position, orientation, velocity, angular_velocity);
    odometry_received_ = true;
    watchdog_.received(steadySeconds());
    engaged_at_loss_ = false;
}

// The tilt feedback. Which servo channels carry the tilts is airframe-dependent:
// PX4 assigns servo functions control surfaces first, then tilts, so the index
// is CA_SV_CS_COUNT (4 in the gz airframe, 3 on the real T2).
void ControllerNode::servosStatusCallback(const px4_msgs::msg::ActuatorServos::SharedPtr servos_msg) {
    if (allocation_.num_of_arms != 3) {
        return;
    }
    const double measured_tilt_1_norm =
        std::clamp(static_cast<double>(servos_msg->control[tilt_1_servo_index_]), -1.0, 1.0);
    const double measured_tilt_2_norm =
        std::clamp(static_cast<double>(servos_msg->control[tilt_2_servo_index_]), -1.0, 1.0);
    measured_tilt_1_rad_ = allocator_.servoNormToTiltRad(measured_tilt_1_norm);
    measured_tilt_2_rad_ = allocator_.servoNormToTiltRad(measured_tilt_2_norm);
    allocator_.setMeasuredTilts(measured_tilt_1_rad_, measured_tilt_2_rad_);
}

// INDI's angular acceleration: PX4 differentiates the gyro at the IMU rate and
// low-passes it (its rate controller's D-term signal). FRD -> FLU.
void ControllerNode::angularVelocityCallback(
    const px4_msgs::msg::VehicleAngularVelocity::SharedPtr msg) {
    const Eigen::Vector3d omega_dot_B = px4_frames::rotateVectorFromToFRD_FLU(
        Eigen::Vector3d(msg->xyz_derivative[0], msg->xyz_derivative[1], msg->xyz_derivative[2]));
    last_omega_dot_us_ = msg->timestamp;
    indi_->setMeasuredAngularAcceleration(omega_dot_B, true);
    RCLCPP_INFO_ONCE(get_logger(), "INDI: first angular-acceleration measurement received.");
}

// INDI's specific force (the accelerometer: excludes gravity, includes the
// aerodynamic force). FRD -> FLU.
void ControllerNode::sensorCombinedCallback(const px4_msgs::msg::SensorCombined::SharedPtr msg) {
    const Eigen::Vector3d a_spf_B = px4_frames::rotateVectorFromToFRD_FLU(Eigen::Vector3d(
        msg->accelerometer_m_s2[0], msg->accelerometer_m_s2[1], msg->accelerometer_m_s2[2]));
    last_spf_us_ = msg->timestamp;
    indi_->setMeasuredSpecificForce(a_spf_B, true);
    RCLCPP_INFO_ONCE(get_logger(), "INDI: first specific-force measurement received.");
}

void ControllerNode::vehicleStatusCallback(const px4_msgs::msg::VehicleStatus::SharedPtr status_msg) {
    const bool was_offboard =
        current_status_.nav_state == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD;
    current_status_ = *status_msg;
    const bool is_offboard =
        current_status_.nav_state == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD;

    // The law runs from node start but only publishes in offboard, so without
    // a reset it would engage with whatever its integrals wound up to on the pad.
    if (is_offboard && !was_offboard) {
        controller_->reset();
        RCLCPP_INFO(this->get_logger(), "Offboard engaged: controller state reset.");
    }
}

// ---- Control cycle -------------------------------------------------------------

void ControllerNode::updateControllerOutput() {
    // Nothing to track until the vehicle state is known.
    if (!odometry_received_) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                             "Waiting for the first odometry message on '%s' before running the "
                             "controller.",
                             odometry_topic_.c_str());
        return;
    }

    if (handleOdometryLoss()) {
        return;
    }

    if (indi_ != nullptr) {
        updateIndiMeasurements();
    }

    Eigen::VectorXd controller_output;
    Eigen::Quaterniond desired_quaternion;
    controller_->calculateControllerOutput(&controller_output, &desired_quaternion);
    publishDiagnostics(controller_output, last_odometry_timestamp_);

    const Eigen::VectorXd throttles = allocator_.throttles(controller_output, in_sitl_mode_);
    if (throttles.size() == 0) {
        RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                              "Unsupported uav_parameters.num_of_arms = %d (supported: 3, 4). Not "
                              "commanding actuators.",
                              allocation_.num_of_arms);
        return;
    }
    // Anti-windup: where the wrench did not survive allocation the loop is open
    // at the actuators, so the integral states must not grow. Takes effect next
    // cycle.
    const bool throttle_saturated = !throttles.allFinite() ||
                                    (throttles.array() < 0.0).any() ||
                                    (throttles.array() > 1.0).any();
    controller_->setActuatorsSaturated(allocator_.saturated() || throttle_saturated);

    if (current_status_.nav_state == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD) {
        publishActuatorMotorsMsg(throttles);
        if (allocation_.num_of_arms == 3) {
            publishActuatorServosMsg(allocator_.tilt1(), allocator_.tilt2());
        }
    }
}

bool ControllerNode::handleOdometryLoss() {
    const double t = steadySeconds();
    if (!watchdog_.lost(t)) {
        return false;
    }
    if (current_status_.nav_state == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD) {
        RCLCPP_ERROR(this->get_logger(), "Odometry lost: commands stopped, PX4 is asked for Position mode.");
        engaged_at_loss_ = true;
    }
    // The next status that says offboard is a new engagement: the law restarts from a reset.
    current_status_.nav_state = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_MAX;
    if (engaged_at_loss_ && watchdog_.requestPosition(t)) {
        px4_msgs::msg::VehicleCommand cmd{};
        cmd.command = px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE;
        cmd.param1 = 1.0f;  // custom mode
        cmd.param2 = 3.0f;  // PX4_CUSTOM_MAIN_MODE_POSCTL
        cmd.target_system = cmd.target_component = cmd.source_system = cmd.source_component = 1;
        cmd.from_external = true;
        cmd.timestamp = this->get_clock()->now().nanoseconds() / 1000;
        vehicle_command_publisher_->publish(cmd);
    }
    return true;
}

// INDI's measurements go stale, and a received-once latch cannot tell: age each
// one against the odometry (both PX4 timestamps) and fall back when it lapses.
// The age is ABSOLUTE because the IMU-rate topics arrive ahead of the EKF's
// odometry. Which source is in use is reported, since a degraded INDI looks like
// a working one from outside.
void ControllerNode::updateIndiMeasurements() {
    constexpr uint64_t kMaxAgeUs = 100000;   // 10 control cycles
    const uint64_t now = last_odometry_timestamp_;
    auto age_us = [](uint64_t a, uint64_t b) { return (a > b) ? (a - b) : (b - a); };

    if (indi_use_px4_omega_dot_) {
        const bool fresh = last_omega_dot_us_ != 0 && age_us(now, last_omega_dot_us_) < kMaxAgeUs;
        if (!fresh) {
            indi_->setMeasuredAngularAcceleration(Eigen::Vector3d::Zero(), false);
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                "INDI: angular-acceleration measurement stale; differentiating the gyro here.");
        }
    }
    if (indi_use_px4_accel_) {
        const bool fresh = last_spf_us_ != 0 && age_us(now, last_spf_us_) < kMaxAgeUs;
        if (!fresh) {
            indi_->setMeasuredSpecificForce(Eigen::Vector3d::Zero(), false);
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                "INDI: specific-force measurement stale; differentiating the velocity here.");
        }
    }
    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 10000,
        "INDI measurement sources in use: omega_dot=%s accel=%s",
        indi_->usingExternalOmegaDot() ? "PX4" : "internal",
        indi_->usingExternalAccel() ? "PX4" : "internal");
}

// ---- Publishing ------------------------------------------------------------------

void ControllerNode::publishOffboardControlModeMsg() {
    if (watchdog_.lost(steadySeconds())) {
        return;  // PX4's own offboard timeout must run
    }
    px4_msgs::msg::OffboardControlMode offboard_msg{};
    offboard_msg.position = false;
    offboard_msg.velocity = false;
    offboard_msg.acceleration = false;
    offboard_msg.body_rate = false;
    offboard_msg.attitude = false;
    offboard_msg.thrust_and_torque = false;
    offboard_msg.direct_actuator = true;
    offboard_msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
    offboard_control_mode_publisher_->publish(offboard_msg);
    RCLCPP_INFO_ONCE(get_logger(), "Offboard enabled");
}

void ControllerNode::publishActuatorMotorsMsg(const Eigen::VectorXd &throttles) {
    px4_msgs::msg::ActuatorMotors actuator_motors_msg;
    auto safe_throttle = [](double v) {
        if (!std::isfinite(v)) return 0.0f;
        return static_cast<float>(std::clamp(v, 0.0, 1.0));
    };
    const float nan = std::nanf("1");
    if (throttles.size() == 3) {
        actuator_motors_msg.control = {safe_throttle(throttles[0]), safe_throttle(throttles[1]),
                                       safe_throttle(throttles[2]), nan, nan, nan, nan, nan,
                                       nan, nan, nan, nan};
    } else {
        actuator_motors_msg.control = {safe_throttle(throttles[0]), safe_throttle(throttles[1]),
                                       safe_throttle(throttles[2]), safe_throttle(throttles[3]),
                                       nan, nan, nan, nan, nan, nan, nan, nan};
    }
    actuator_motors_msg.reversible_flags = 0;
    actuator_motors_msg.timestamp = this->now().nanoseconds() / 1000;
    actuator_motors_msg.timestamp_sample = actuator_motors_msg.timestamp;
    actuator_motors_publisher_->publish(actuator_motors_msg);
}

void ControllerNode::publishActuatorServosMsg(double tilt_1_rad, double tilt_2_rad) {
    px4_msgs::msg::ActuatorServos actuator_servos_msg;
    auto safe_servo = [](double v) {
        if (!std::isfinite(v)) return 0.0f;
        return static_cast<float>(std::clamp(v, -1.0, 1.0));
    };
    // Non-tilt channels (control surfaces) are held centred, the two unused
    // tail channels at NaN; only the tilt channels are configurable.
    const float nan = std::nanf("1");
    actuator_servos_msg.control = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, nan, nan};
    actuator_servos_msg.control[tilt_1_servo_index_] = safe_servo(allocator_.tiltRadToServoNorm(tilt_1_rad));
    actuator_servos_msg.control[tilt_2_servo_index_] = safe_servo(allocator_.tiltRadToServoNorm(tilt_2_rad));
    actuator_servos_msg.timestamp = this->now().nanoseconds() / 1000;
    actuator_servos_publisher_->publish(actuator_servos_msg);
}

void ControllerNode::publishDiagnostics(const Eigen::VectorXd &wrench, uint64_t timestamp) {
    if (wrench.size() < 4) {
        return;
    }
    geometry_msgs::msg::WrenchStamped msg;
    msg.header.stamp = rclcpp::Time(timestamp * 1000);
    msg.header.frame_id = "world";
    msg.wrench.torque.x = wrench(0);
    msg.wrench.torque.y = wrench(1);
    msg.wrench.torque.z = wrench(2);
    msg.wrench.force.x = 0.0;
    msg.wrench.force.y = 0.0;
    msg.wrench.force.z = wrench(3);
    wrench_publisher_->publish(msg);

    geometry_msgs::msg::WrenchStamped f_ext_msg;
    f_ext_msg.header = msg.header;
    const Eigen::Vector3d f_ext = controller_->externalForceEstimate();
    f_ext_msg.wrench.force.x = f_ext(0);
    f_ext_msg.wrench.force.y = f_ext(1);
    f_ext_msg.wrench.force.z = f_ext(2);
    f_ext_publisher_->publish(f_ext_msg);

    geometry_msgs::msg::WrenchStamped att_msg;
    att_msg.header = msg.header;
    const Eigen::Vector3d omega_ref = controller_->referenceAngularVelocity();
    const Eigen::Vector3d i_a_d = controller_->desiredAcceleration();
    att_msg.wrench.torque.x = omega_ref(0);
    att_msg.wrench.torque.y = omega_ref(1);
    att_msg.wrench.torque.z = omega_ref(2);
    att_msg.wrench.force.x = i_a_d(0);
    att_msg.wrench.force.y = i_a_d(1);
    att_msg.wrench.force.z = i_a_d(2);
    attitude_reference_publisher_->publish(att_msg);

    geometry_msgs::msg::WrenchStamped s_msg;
    s_msg.header = msg.header;
    const Eigen::Vector3d s_trans = controller_->slidingSurface();
    const Eigen::Vector3d s_rot = controller_->rotationalSlidingSurface();
    s_msg.wrench.torque.x = s_rot(0);
    s_msg.wrench.torque.y = s_rot(1);
    s_msg.wrench.torque.z = s_rot(2);
    s_msg.wrench.force.x = s_trans(0);
    s_msg.wrench.force.y = s_trans(1);
    s_msg.wrench.force.z = s_trans(2);
    sliding_surface_publisher_->publish(s_msg);
}

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ControllerNode>());
    rclcpp::shutdown();
    return 0;
}
