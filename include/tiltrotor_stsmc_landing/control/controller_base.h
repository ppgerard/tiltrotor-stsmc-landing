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

#ifndef CONTROLLER_CONTROLLER_BASE_H
#define CONTROLLER_CONTROLLER_BASE_H

#include <algorithm>
#include <cmath>

#include <eigen3/Eigen/Eigen>

#include "tiltrotor_stsmc_landing/common/control_config.h"

namespace px4_offboard {

// Floor on the commanded thrust, as a fraction of hover thrust. The projection
// in projectedThrust() falls to zero as the body z-axis turns away from the
// desired force; following it there would cut the rotors, and with them the
// attitude authority needed to recover. Only reachable beyond ~84 deg of lag.
inline constexpr double kMinThrustHoverFraction = 0.10;

// Default bound on the translational super-twisting integral state, as a
// fraction of hover thrust (control_gains.STA_w_limit_fraction overrides it).
inline constexpr double kStaThrustHoverFraction = 0.40;

// Bound on the rotational integral states (super-twisting w_R and the geometric
// PID integral), expressed as the angular acceleration they may command. A
// torque limit would be airframe-specific; an acceleration limit is not.
inline constexpr double kStaMaxAngularAcceleration = 2.0;  // [rad/s^2]

// Default bound on the estimated external force, as a fraction of hover thrust.
// The observer attributes EVERY unmodelled force to the disturbance, including
// the pad pushing back on the ground, so it needs a bound.
inline constexpr double kFextMaxHoverFraction = 0.30;

}  // namespace px4_offboard

// Common base of the position/attitude control laws (SMC, STSMC, INDI).
//
// It owns what every law shares: the vehicle parameters, the current state and
// reference, the momentum-based external-force observer, the attitude pipeline
// (force -> desired attitude -> reference rate -> attitude errors). A law only has to turn
// tracking errors into a desired force I_a_d and attitude errors into a torque.
class ControllerBase {
public:
    virtual ~ControllerBase() = default;

    // Writes [tau_x, tau_y, tau_z, thrust] (body FLU, N.m and N) and the
    // desired attitude.
    virtual void calculateControllerOutput(Eigen::VectorXd *controller_torque_thrust,
                                           Eigen::Quaterniond *desired_quaternion) = 0;

    // Clears everything carried between control cycles. Called on every
    // offboard entry: the law runs from node start and only its OUTPUT is gated
    // on offboard, so without this the state wound up on the pad would become
    // the initial condition at engagement. Laws with their own state extend it.
    virtual void reset() {
        R_d_prev_ = Eigen::Matrix3d::Identity();
        first_iteration_ = true;
        actuators_saturated_ = false;
        f_ext_hat_.setZero();
        momentum_integral_.setZero();
        last_applied_thrust_ = 0.0;
        f_ext_initialised_ = false;
        omega_ref_filtered_.setZero();
        omega_ref_last_.setZero();
        i_a_d_last_.setZero();
    }

    // ---- Vehicle parameters -------------------------------------------------
    void setUavMass(double uavMass) { _uav_mass = uavMass; }
    void setInertiaMatrix(const Eigen::Matrix3d &inertiaMatrix) { _inertia_matrix = inertiaMatrix; }
    void setGravity(double gravity) { _gravity = gravity; }
    // Fixed pitch trim applied to the desired attitude (positive = nose up), to
    // compensate a vehicle's natural mounting tilt. 0 for airframes without one.
    void setPitchTrim(double pitchTrimRad) { _pitch_trim_rad = pitchTrimRad; }

    // ---- State and reference ------------------------------------------------
    // velocity_W is in world axes (px4_frame_conversions.h resolves the
    // message's velocity_frame); angular_velocity_B is body FLU.
    void setOdometry(const Eigen::Vector3d &position_W, const Eigen::Quaterniond &orientation_B_W,
                     const Eigen::Vector3d &velocity_W, const Eigen::Vector3d &angular_velocity_B) {
        R_B_W_ = orientation_B_W.toRotationMatrix();
        position_W_ = position_W;
        velocity_W_ = velocity_W;
        angular_velocity_B_ = angular_velocity_B;
    }

    void setTrajectoryPoint(const Eigen::Vector3d &position_W, const Eigen::Vector3d &velocity_W,
                            const Eigen::Vector3d &acceleration_W,
                            const Eigen::Quaterniond &orientation_W,
                            const Eigen::Vector3d &angular_velocity_B) {
        r_position_W_ = position_W;
        r_velocity_W_ = velocity_W;
        r_acceleration_W_ = acceleration_W;
        r_R_B_W_ = orientation_W.toRotationMatrix();
        // atan2, not eulerAngles(0, 1, 2): Eigen returns that decomposition with
        // its first angle in [0, pi], so the yaw can come back 180 deg off once a
        // numerical zero in the roll lands negative. Same value at yaw 0.
        r_yaw = std::atan2(r_R_B_W_(1, 0), r_R_B_W_(0, 0));
        r_yaw_rate = angular_velocity_B(2);
    }

    // Whether the previous commanded wrench survived allocation. While it did
    // not, the loop is open at the actuators and the integral states must not
    // grow (see integrateStaState()).
    void setActuatorsSaturated(bool saturated) { actuators_saturated_ = saturated; }

    // ---- External-force observer --------------------------------------------
    // Bandwidth [rad/s]; 0 disables it (the estimate is then held at zero).
    void setExternalForceGain(double gain) { f_ext_observer_gain_ = std::max(0.0, gain); }
    // Bound on the estimate, as a fraction of hover thrust.
    void setFextMaxFraction(double f) {
        if (f > 0.0) { fext_max_fraction_ = f; }
    }
    // Separate HORIZONTAL bound; 0 means "same as the vertical one". The bound
    // exists for the vertical ground reaction, so the horizontal one can be
    // released on its own to let the estimate reach a strong wind.
    void setFextMaxFractionXy(double f) {
        if (f > 0.0) { fext_max_fraction_xy_ = f; }
    }
    // The estimated external force, world frame [N].
    const Eigen::Vector3d &externalForceEstimate() const { return f_ext_hat_; }

    // ---- Reference-rate filter ----------------------------------------------
    // Low-pass on omega_ref [Hz]; 0 disables it. omega_ref is a 100 Hz
    // derivative of an attitude built from the FULL force command, so without
    // this every feedback term's high-frequency content reaches the torque
    // (measured as the dominant source of STSMC chattering).
    void setReferenceRateFilterHz(double hz) { omega_ref_filter_hz_ = std::max(0.0, hz); }

    Eigen::Vector3d filterReferenceRate(const Eigen::Vector3d &omega_ref) {
        if (omega_ref_filter_hz_ <= 0.0) {
            omega_ref_filtered_ = omega_ref;
            return omega_ref;
        }
        const double time_constant = 1.0 / (2.0 * M_PI * omega_ref_filter_hz_);
        const double alpha = dt_ / (time_constant + dt_);
        omega_ref_filtered_ += alpha * (omega_ref - omega_ref_filtered_);
        return omega_ref_filtered_;
    }

    // ---- Diagnostics (read by the node, take part in no computation) --------
    const Eigen::Vector3d &referenceAngularVelocity() const { return omega_ref_last_; }
    const Eigen::Vector3d &desiredAcceleration() const { return i_a_d_last_; }
    // The sliding surfaces the law last evaluated: s [m/s] and s_R [rad/s].
    const Eigen::Vector3d &slidingSurface() const { return s_last_; }
    const Eigen::Vector3d &rotationalSlidingSurface() const { return s_R_last_; }

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

protected:
    // Output of commandAttitude().
    struct AttitudeCommand {
        double thrust = 0.0;
        Eigen::Matrix3d R_d = Eigen::Matrix3d::Identity();  // desired attitude, body -> world
        Eigen::Vector3d omega_ref = Eigen::Vector3d::Zero();  // reference rate, desired frame
    };

    // Lee et al. (2010) attitude errors on SO(3).
    struct AttitudeErrors {
        Eigen::Vector3d e_R;
        Eigen::Vector3d e_omega;
        Eigen::Vector3d e_R_dot;
        Eigen::Vector3d omega_ref_B;  // R^T R_d omega_ref, the reference rate in body axes
    };

    // Desired force -> thrust, desired attitude and filtered reference rate.
    //
    // Thrust is the projection of I_a_d on the CURRENT body z-axis: commanding
    // the norm would over-thrust whenever the attitude lags the desired force
    // direction. The desired attitude has body z along I_a_d and the reference
    // yaw, then the pitch trim. omega_ref is the finite difference of R_d, or of
    // `rate_attitude` when given (INDI differences the reference's attitude).
    AttitudeCommand commandAttitude(const Eigen::Vector3d &I_a_d,
                                    Eigen::Quaterniond *desired_quaternion,
                                    const Eigen::Matrix3d *rate_attitude = nullptr) {
        AttitudeCommand cmd;
        cmd.thrust = projectedThrust(I_a_d);
        noteAppliedThrust(cmd.thrust);

        Eigen::Vector3d B_z_d = I_a_d;
        B_z_d.normalize();
        const Eigen::Vector3d B_x_d(std::cos(r_yaw), std::sin(r_yaw), 0.0);
        Eigen::Vector3d B_y_d = B_z_d.cross(B_x_d);
        B_y_d.normalize();
        cmd.R_d.col(0) = B_y_d.cross(B_z_d);
        cmd.R_d.col(1) = B_y_d;
        cmd.R_d.col(2) = B_z_d;

        if (_pitch_trim_rad != 0.0) {
            const Eigen::Matrix3d R_pitch =
                Eigen::AngleAxisd(_pitch_trim_rad, Eigen::Vector3d::UnitY()).toRotationMatrix();
            cmd.R_d = cmd.R_d * R_pitch;
        }

        const Eigen::Matrix3d &R_rate = rate_attitude ? *rate_attitude : cmd.R_d;
        Eigen::Vector3d omega_ref = Eigen::Vector3d::Zero();
        if (!first_iteration_) {
            Eigen::Matrix3d R_d_dot = (R_rate - R_d_prev_) / dt_;
            Eigen::Matrix3d omega_hat =
                0.5 * (R_rate.transpose() * R_d_dot - R_d_dot.transpose() * R_rate);
            omega_ref << omega_hat(2, 1), omega_hat(0, 2), omega_hat(1, 0);
        } else {
            first_iteration_ = false;
        }
        R_d_prev_ = R_rate;

        cmd.omega_ref = filterReferenceRate(omega_ref);
        omega_ref_last_ = cmd.omega_ref;
        i_a_d_last_ = I_a_d;

        Eigen::Quaterniond q_temp(cmd.R_d);
        *desired_quaternion = q_temp;
        return cmd;
    }

    AttitudeErrors attitudeErrors(const AttitudeCommand &cmd) const {
        AttitudeErrors err;
        const Eigen::Matrix3d e_R_matrix =
            0.5 * (cmd.R_d.transpose() * R_B_W_ - R_B_W_.transpose() * cmd.R_d);
        err.e_R << e_R_matrix(2, 1), e_R_matrix(0, 2), e_R_matrix(1, 0);
        err.omega_ref_B = R_B_W_.transpose() * cmd.R_d * cmd.omega_ref;
        err.e_omega = angular_velocity_B_ - err.omega_ref_B;
        const Eigen::Matrix3d Q = R_B_W_.transpose() * cmd.R_d;
        const Eigen::Matrix3d E = 0.5 * (Q.trace() * Eigen::Matrix3d::Identity() - Q);
        err.e_R_dot = E * err.e_omega;
        return err;
    }

    // Gyroscopic and reference-rate feedforward shared by every attitude law:
    //     omega x J omega  -  J (omega x omega_ref_B)
    Eigen::Vector3d attitudeFeedforward(const AttitudeErrors &err) const {
        return angular_velocity_B_.cross(_inertia_matrix * angular_velocity_B_)
               - _inertia_matrix * angular_velocity_B_.cross(err.omega_ref_B);
    }

    double projectedThrust(const Eigen::Vector3d &I_a_d) const {
        return std::max(I_a_d.dot(R_B_W_.col(2)),
                        px4_offboard::kMinThrustHoverFraction * _uav_mass * _gravity);
    }

    // Momentum-based external-force observer. Call once per cycle before the
    // law builds I_a_d; commandAttitude() records the applied thrust for the
    // next update.
    //
    // The plant is  m*v_dot = R*e3*T - m*g*e3 + f_ext,  so with
    //
    //     I = integral of (F_applied + f_hat) dt,
    //     f_hat = K_o * ( m*v - m*v_0 - I ),
    //
    // f_hat_dot = K_o * (f_ext - f_hat): a first-order lag of the true
    // disturbance using no acceleration measurement. A constant bias on PX4's
    // velocity cancels exactly in the momentum difference.
    //
    // It is deliberately NOT frozen while the actuators saturate: it is a
    // filter, not an integrator, and freezing it would hold a stale wind vector
    // through exactly the gust that saturated the allocation. The per-axis bound
    // is applied with back-calculation so it cannot become a one-way door.
    void updateExternalForceEstimate() {
        if (f_ext_observer_gain_ <= 0.0) {
            f_ext_hat_.setZero();
            return;
        }
        const Eigen::Vector3d momentum = _uav_mass * velocity_W_;
        if (!f_ext_initialised_) {
            // Anchor on the momentum at engagement so the estimate starts at zero.
            momentum_reference_ = momentum;
            momentum_integral_.setZero();
            f_ext_hat_.setZero();
            f_ext_initialised_ = true;
            return;
        }

        f_ext_hat_ = f_ext_observer_gain_ * (momentum - momentum_reference_ - momentum_integral_);
        const double limit_z = fext_max_fraction_ * _uav_mass * _gravity;
        const double limit_xy = (fext_max_fraction_xy_ > 0.0)
            ? fext_max_fraction_xy_ * _uav_mass * _gravity : limit_z;
        for (int i = 0; i < 3; ++i) {
            const double limit = (i < 2) ? limit_xy : limit_z;
            const double unclamped = f_ext_hat_(i);
            f_ext_hat_(i) = std::clamp(unclamped, -limit, limit);
            if (f_ext_hat_(i) != unclamped) {
                momentum_integral_(i) =
                    momentum(i) - momentum_reference_(i) - f_ext_hat_(i) / f_ext_observer_gain_;
            }
        }

        // Advance the integral with the force actually applied over the cycle
        // just gone: the commanded thrust along the attitude held, plus weight.
        const Eigen::Vector3d applied_force =
            R_B_W_.col(2) * last_applied_thrust_
            - _uav_mass * _gravity * Eigen::Vector3d::UnitZ();
        momentum_integral_ += (applied_force + f_ext_hat_) * dt_;
    }

    void noteAppliedThrust(double thrust) { last_applied_thrust_ = thrust; }

    // Control loop period, used for every numerical derivative and integral.
    double dt_ = px4_offboard::kControlPeriodSeconds;

    // External-force observer. f_ext_hat_ is in the WORLD frame [N].
    Eigen::Vector3d f_ext_hat_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d momentum_integral_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d momentum_reference_ = Eigen::Vector3d::Zero();
    double f_ext_observer_gain_ = 0.0;
    double fext_max_fraction_ = px4_offboard::kFextMaxHoverFraction;
    double fext_max_fraction_xy_ = 0.0;   // 0 = use fext_max_fraction_
    double last_applied_thrust_ = 0.0;
    bool f_ext_initialised_ = false;

    bool actuators_saturated_ = false;

    // Previous desired attitude and first-call guard, for omega_ref.
    Eigen::Matrix3d R_d_prev_ = Eigen::Matrix3d::Identity();
    bool first_iteration_ = true;

    // Reference-rate filter: bandwidth [Hz], 0 disables, plus its state.
    double omega_ref_filter_hz_ = 0.0;
    Eigen::Vector3d omega_ref_filtered_ = Eigen::Vector3d::Zero();

    // Diagnostic copies, written by the laws.
    Eigen::Vector3d omega_ref_last_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d i_a_d_last_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d s_last_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d s_R_last_ = Eigen::Vector3d::Zero();

    // Vehicle parameters.
    double _uav_mass = 0.0;
    Eigen::Matrix3d _inertia_matrix = Eigen::Matrix3d::Zero();
    double _gravity = 0.0;
    double _pitch_trim_rad = 0.0;

    // Current state, initialised so a law evaluated before the first odometry
    // message operates on a defined state.
    Eigen::Vector3d position_W_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d velocity_W_ = Eigen::Vector3d::Zero();
    Eigen::Matrix3d R_B_W_ = Eigen::Matrix3d::Identity();
    Eigen::Vector3d angular_velocity_B_ = Eigen::Vector3d::Zero();

    // Reference.
    Eigen::Vector3d r_position_W_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d r_velocity_W_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d r_acceleration_W_ = Eigen::Vector3d::Zero();
    Eigen::Matrix3d r_R_B_W_ = Eigen::Matrix3d::Identity();
    double r_yaw = 0.0;
    double r_yaw_rate = 0.0;
};

#endif  // CONTROLLER_CONTROLLER_BASE_H
