#ifndef TILTROTOR_STSMC_LANDING_ACTUATOR_ALLOCATOR_H
#define TILTROTOR_STSMC_LANDING_ACTUATOR_ALLOCATOR_H

// Control allocation: body wrench [tau_x, tau_y, tau_z, thrust] -> rotor speeds
// and tilt angles -> normalised PX4 actuator commands.
//
// Supported airframes:
//   - tricopter tiltrotor (T2, num_of_arms 3): a 3x3 pseudo-inverse over
//     [tau_x, tau_y, thrust], with tau_z produced by differential tilt;
//   - quadrotor X (x500, num_of_arms 4): a 4x4 pseudo-inverse.
//
// ROS-free. The node owns the ROS I/O and logs what this class reports.

#include <eigen3/Eigen/Eigen>

namespace px4_offboard {

struct AllocatorConfig {
    int num_of_arms = 4;
    double arm_length = 0.0;        // [m] quadrotor only
    double thrust_constant = 0.0;   // [N s^2/rad^2]
    double moment_constant = 0.0;   // [m]

    // Tilt servo travel [deg]. Must agree with the servo's PHYSICAL angle at
    // PWM min/max (offboard direct-actuator mode bypasses PX4's allocator).
    double tilt_min_deg = -7.0;
    double tilt_max_deg = 90.0;
    // Sign of the differential-tilt -> yaw-torque relationship: +1 in the
    // simulator, measured -1 on the real T2 (see t2_hw_param.yaml).
    double tilt_yaw_sign = 1.0;
    // Per-rotor yaw-torque sign in body FLU, i.e. the spin directions.
    double rotor_yaw_sign[3] = {-1.0, 1.0, -1.0};

    // Output mapping.
    Eigen::Vector3d omega_to_pwm = Eigen::Vector3d::Zero();  // pwm = x2 w^2 + x1 w + x0
    int pwm_min = 0;
    int pwm_max = 0;
    int sim_ec_min = 0;   // [rad/s] SIM_GZ_EC_MIN
    int sim_ec_max = 0;   // [rad/s] SIM_GZ_EC_MAX
};

class ActuatorAllocator {
public:
    void configure(const AllocatorConfig &config);
    bool supported() const { return config_.num_of_arms == 3 || config_.num_of_arms == 4; }

    // Rebuild the 3x3 allocation matrix at the measured tilt angles [rad].
    void setMeasuredTilts(double tilt_1_rad, double tilt_2_rad);

    // Wrench -> rotor speeds [rad/s] (and, for the tricopter, the tilts).
    // Returns false when the airframe is not supported.
    bool rotorVelocities(const Eigen::VectorXd &wrench, Eigen::VectorXd *omega);

    // Wrench -> normalised motor commands, through the identified rotor curve
    // (hardware) or the simulator's engine-control range (SITL). Empty when the
    // airframe is not supported.
    Eigen::VectorXd throttles(const Eigen::VectorXd &wrench, bool sitl);

    // Whether the last allocation had to clamp something: a negative rotor
    // speed, or a tilt on its stop or its rate limit.
    bool saturated() const { return saturated_; }
    // Commanded tilts from the last allocation [rad].
    double tilt1() const { return tilt_1_rad_; }
    double tilt2() const { return tilt_2_rad_; }

    // Servo normalisation over the configured travel.
    double servoNormToTiltRad(double norm) const;
    double tiltRadToServoNorm(double tilt_rad) const;

private:
    void computeAllocationMatrix(double tilt_1_rad, double tilt_2_rad);

    AllocatorConfig config_;
    Eigen::MatrixXd torques_and_thrust_to_rotor_velocities_;
    double tilt_1_rad_ = 0.0;
    double tilt_2_rad_ = 0.0;
    double tilt_1_prev_ = 0.0;   // for the tilt rate limiter
    bool saturated_ = false;
};

}  // namespace px4_offboard

#endif  // TILTROTOR_STSMC_LANDING_ACTUATOR_ALLOCATOR_H
