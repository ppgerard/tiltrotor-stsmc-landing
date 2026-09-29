#include "px4_offboard_lowlevel/control/actuator_allocator.h"

#include <algorithm>
#include <cmath>

#include "px4_offboard_lowlevel/common/control_config.h"

namespace px4_offboard {

namespace {

constexpr double kDegToRad = M_PI / 180.0;
constexpr double kRadToDeg = 180.0 / M_PI;
// Software slew limit on the commanded tilt (3x3 path): 90 deg/s.
constexpr double kTiltRateLimitRadPerStep = 90.0 * kDegToRad * kControlPeriodSeconds;

// Tricopter (T2) rotor positions [m], measured from the centre of mass. The
// resultant thrust passes through whatever point the allocation believes the CG
// to be, so these must agree with the model (model.sdf places the composite CG
// on the model origin) and with PX4's CA_ROTOR*_PX, or hovering costs a
// constant pitch moment.
constexpr double kTricopterArm1X = 0.20;
constexpr double kTricopterArm1Y = 0.215;
constexpr double kTricopterArm2X = 0.20;
constexpr double kTricopterArm2Y = 0.215;
constexpr double kTricopterArm3X = 0.40;
// The rotor hangs this far BELOW its tilt axis (model.sdf: motor_N at z = 0.045,
// rotor_N at z = 0.0), so tilting moves the point the thrust is applied at.
constexpr double kTiltAxisToRotorZ = 0.045;
constexpr double kTricopterArm1Z = 0.0;
constexpr double kTricopterArm2Z = 0.0;

}  // namespace

void ActuatorAllocator::configure(const AllocatorConfig &config) {
    config_ = config;
    computeAllocationMatrix(0.0, 0.0);
}

void ActuatorAllocator::setMeasuredTilts(double tilt_1_rad, double tilt_2_rad) {
    computeAllocationMatrix(tilt_1_rad, tilt_2_rad);
}

void ActuatorAllocator::computeAllocationMatrix(double tilt_1_rad, double tilt_2_rad) {
    const double ct = config_.thrust_constant;
    const double km = config_.moment_constant;
    Eigen::MatrixXd rotor_velocities_to_torques_and_thrust;

    if (config_.num_of_arms == 3) {
        // [tau_x, tau_y, thrust] from the three squared rotor speeds; tau_z is
        // produced by differential tilt in rotorVelocities().
        const double c_1 = std::cos(tilt_1_rad);
        const double c_2 = std::cos(tilt_2_rad);
        const double s_1 = std::sin(tilt_1_rad);
        const double s_2 = std::sin(tilt_2_rad);

        const double l_1_y = kTricopterArm1Y;
        const double l_2_y = kTricopterArm2Y;
        const double l_3_x = kTricopterArm3X;
        // Tilt-dependent lever arms: l_x(t) = l_x0 - d sin(t), l_z(t) = d (1 - cos(t)).
        const double l_1_x = kTricopterArm1X - kTiltAxisToRotorZ * s_1;
        const double l_2_x = kTricopterArm2X - kTiltAxisToRotorZ * s_2;
        const double l_1_z = kTricopterArm1Z + kTiltAxisToRotorZ * (1.0 - c_1);
        const double l_2_z = kTricopterArm2Z + kTiltAxisToRotorZ * (1.0 - c_2);

        rotor_velocities_to_torques_and_thrust.resize(3, 3);
        rotor_velocities_to_torques_and_thrust <<
            -c_1 * ct * l_1_y - km * ct * s_1,  c_2 * ct * l_2_y + km * ct * s_2, 0.0,
            -c_1 * ct * l_1_x + s_1 * ct * l_1_z, -c_2 * ct * l_2_x + s_2 * ct * l_2_z, ct * l_3_x,
            c_1 * ct, c_2 * ct, ct;

        torques_and_thrust_to_rotor_velocities_ =
            rotor_velocities_to_torques_and_thrust.completeOrthogonalDecomposition().pseudoInverse();
        return;
    }

    if (config_.num_of_arms == 4) {
        const double kS = std::sin(45 * kDegToRad);
        rotor_velocities_to_torques_and_thrust.resize(4, 4);
        rotor_velocities_to_torques_and_thrust << -kS, kS, kS, -kS,
                                                   -kS, kS, -kS, kS,
                                                   -1, -1, 1, 1,
                                                    1, 1, 1, 1;
        Eigen::Vector4d k;
        k << ct * config_.arm_length, ct * config_.arm_length, km * ct, ct;
        rotor_velocities_to_torques_and_thrust = k.asDiagonal() * rotor_velocities_to_torques_and_thrust;
        torques_and_thrust_to_rotor_velocities_ =
            rotor_velocities_to_torques_and_thrust.completeOrthogonalDecomposition().pseudoInverse();
    }
}

bool ActuatorAllocator::rotorVelocities(const Eigen::VectorXd &wrench, double body_x_demand,
                                        Eigen::VectorXd *omega) {
    // Every clamp below means the airframe was asked for more than it has; the
    // control law holds its integral states while this is true.
    saturated_ = false;

    if (config_.num_of_arms == 3 && config_.qp_allocation) {
        return qpRotorVelocities(wrench, body_x_demand, omega);
    }

    if (config_.num_of_arms == 3) {
        Eigen::Vector3d reduced_wrench;
        reduced_wrench << wrench(0), wrench(1), wrench(3);
        Eigen::Vector3d omega_sq = torques_and_thrust_to_rotor_velocities_ * reduced_wrench;
        for (int i = 0; i < omega_sq.size(); i++) {
            if (omega_sq[i] <= 0) {
                saturated_ = saturated_ || omega_sq[i] < 0.0;
                omega_sq[i] = 0.0;
            }
        }

        // tau_z from differential tilt:
        //   tau_z_0 = km ct (s0 w0^2 + s1 w1^2 + s2 w2^2)      rotor drag torque
        //   tilt    = sign * (tau_z_desired - tau_z_0) / (ct (l1y w0^2 + l2y w1^2))
        // The rotor spin signs and the tilt->yaw sign are properties of the
        // aircraft (the real T2's tail rotor spins the other way and its tilt
        // sign is -1); getting either wrong makes the yaw loop positive
        // feedback. See rotor_yaw_signs / tilt_yaw_sign in the configs.
        const double ct = config_.thrust_constant;
        const double tau_z_desired = wrench(2);
        const double tau_z_0 = config_.moment_constant * ct *
            (config_.rotor_yaw_sign[0] * omega_sq[0] + config_.rotor_yaw_sign[1] * omega_sq[1] +
             config_.rotor_yaw_sign[2] * omega_sq[2]);
        const double denom = ct * (kTricopterArm1Y * omega_sq[0] + kTricopterArm2Y * omega_sq[1]);
        double computed_tilt_rad = 0.0;
        if (std::abs(denom) > 1e-9) {
            computed_tilt_rad = config_.tilt_yaw_sign * (tau_z_desired - tau_z_0) / denom;
        }

        // Symmetric +-|tilt_min| clamp, then the 90 deg/s rate limit.
        const double tilt_1_desired = std::clamp(computed_tilt_rad, config_.tilt_min_deg * kDegToRad,
                                                 -config_.tilt_min_deg * kDegToRad);
        saturated_ = saturated_ || tilt_1_desired != computed_tilt_rad;
        const double delta_desired = tilt_1_desired - tilt_1_prev_;
        const double delta = std::clamp(delta_desired, -kTiltRateLimitRadPerStep, kTiltRateLimitRadPerStep);
        saturated_ = saturated_ || delta != delta_desired;
        tilt_1_rad_ = tilt_1_prev_ + delta;
        tilt_1_prev_ = tilt_1_rad_;
        tilt_2_rad_ = -tilt_1_rad_;

        *omega = omega_sq.cwiseSqrt();
        return true;
    }

    if (config_.num_of_arms == 4) {
        Eigen::VectorXd omega_sq = torques_and_thrust_to_rotor_velocities_ * wrench;
        for (int i = 0; i < omega_sq.size(); i++) {
            if (omega_sq[i] <= 0) {
                saturated_ = saturated_ || omega_sq[i] < 0.0;
                omega_sq[i] = 0.0;
            }
        }
        *omega = omega_sq.cwiseSqrt();
        return true;
    }

    omega->resize(0);
    return false;
}

// Five actuators (3 rotor speeds + 2 tilts) for five demands (tau_xyz, F_x,
// F_z), with the limits as constraints rather than post-hoc clamps.
bool ActuatorAllocator::qpRotorVelocities(const Eigen::VectorXd &wrench, double body_x_demand,
                                          Eigen::VectorXd *omega) {
    TricopterGeometry g;
    g.ct = config_.thrust_constant;
    g.km = config_.moment_constant;
    g.r0 = Eigen::Vector3d( kTricopterArm1X, -kTricopterArm1Y, 0.0);
    g.r1 = Eigen::Vector3d( kTricopterArm2X,  kTricopterArm2Y, 0.0);
    g.r2 = Eigen::Vector3d(-kTricopterArm3X,  0.0,             0.0);
    g.tilt_axis_to_rotor_z = kTiltAxisToRotorZ;
    g.spin = Eigen::Vector3d(config_.rotor_yaw_sign[0], config_.rotor_yaw_sign[1],
                             config_.rotor_yaw_sign[2]);
    g.rotor_spin_rate = config_.qp_rotor_spin_rate;

    AllocLimits lim;
    // Rotor ceiling from EC_MAX, the same number the SITL mapping divides by.
    const double w_ceiling = static_cast<double>(config_.sim_ec_max);
    lim.w_max = w_ceiling * w_ceiling;
    // A SYMMETRIC control bound, not the servo's mechanical range: handing the
    // allocator 90 deg of positive tilt collapses F_z and altitude with it.
    const double tilt_lim = config_.qp_tilt_limit_deg * kDegToRad;
    lim.tilt_max = tilt_lim;
    // Under the closed-form split the backward bound is the servo's own stop.
    lim.tilt_min = (config_.qp_tilt_split_deg > 0.0) ? config_.tilt_min_deg * kDegToRad : -tilt_lim;
    lim.dtilt_max = config_.qp_tilt_rate_dps * kDegToRad * kControlPeriodSeconds;

    AllocWeights wt;
    wt.w_out(2) = config_.qp_yaw_weight;   // yaw is what to give up first
    wt.w_out(3) = config_.qp_fx_weight;
    wt.w_out(4) = config_.qp_fz_weight;

    Eigen::Matrix<double, 5, 1> want;
    want << wrench(0), wrench(1), wrench(2), body_x_demand, wrench(3);

    const auto res = allocate(g, lim, wt, qp_state_, want, 3, kControlPeriodSeconds);
    qp_state_ = res.x;
    tilt_1_rad_ = res.x.t0;
    tilt_1_prev_ = res.x.t0;
    tilt_2_rad_ = res.x.t1;
    achieved_body_x_ = res.achieved(3);
    // Rotor saturation only: a tilt at its limit is the yaw axis and says
    // nothing about the translational wrench.
    saturated_ = res.at_limit[0] || res.at_limit[1] || res.at_limit[2];
    Eigen::Vector3d w = res.x.w.cwiseMax(0.0);
    *omega = w.cwiseSqrt();
    return true;
}

Eigen::VectorXd ActuatorAllocator::throttles(const Eigen::VectorXd &wrench, double body_x_demand,
                                             bool sitl) {
    Eigen::VectorXd omega;
    if (!rotorVelocities(wrench, body_x_demand, &omega)) {
        return Eigen::VectorXd();
    }
    const Eigen::VectorXd ones_temp = Eigen::VectorXd::Ones(omega.size());
    Eigen::VectorXd out;
    if (sitl) {
        // Gazebo takes the rotor speed normalised over the engine-control range.
        out = (omega - (config_.sim_ec_min * ones_temp));
        out /= (config_.sim_ec_max - config_.sim_ec_min);
    } else {
        // Rotor speed -> PWM with the identified rotor curve, then normalised
        // over the motor outputs' PWM range (PX4 maps it back linearly).
        const Eigen::VectorXd pwm = (config_.omega_to_pwm(0) * omega.cwiseProduct(omega)) +
                                    (config_.omega_to_pwm(1) * omega) +
                                    (config_.omega_to_pwm(2) * ones_temp);
        out = (pwm - (config_.pwm_min * ones_temp));
        out /= (config_.pwm_max - config_.pwm_min);
    }
    return out;
}

double ActuatorAllocator::servoNormToTiltRad(double norm) const {
    const double clamped_norm = std::clamp(norm, -1.0, 1.0);
    const double tilt_deg = config_.tilt_min_deg +
        0.5 * (clamped_norm + 1.0) * (config_.tilt_max_deg - config_.tilt_min_deg);
    return tilt_deg * kDegToRad;
}

double ActuatorAllocator::tiltRadToServoNorm(double tilt_rad) const {
    const double tilt_deg = std::clamp(tilt_rad * kRadToDeg, config_.tilt_min_deg, config_.tilt_max_deg);
    const double norm = 2.0 * (tilt_deg - config_.tilt_min_deg) /
                        (config_.tilt_max_deg - config_.tilt_min_deg) - 1.0;
    return std::clamp(norm, -1.0, 1.0);
}

}  // namespace px4_offboard
