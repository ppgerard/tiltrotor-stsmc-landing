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

#include "px4_offboard_lowlevel/control/st_smc_controller.h"

#include <algorithm>
#include <cassert>
#include <cmath>

void StSmcController::calculateControllerOutput(Eigen::VectorXd *controller_torque_thrust,
                                                Eigen::Quaterniond *desired_quaternion) {
    assert(controller_torque_thrust);
    controller_torque_thrust->resize(4);

    // ---- Translational loop --------------------------------------------------
    const Eigen::Vector3d e_p = position_W_ - r_position_W_;
    const Eigen::Vector3d e_v = velocity_W_ - r_velocity_W_;

    Eigen::Vector3d s = e_v + Lambda.cwiseProduct(e_p);
    px4_offboard::addTerminalSurface(s, e_p, sta_term_gamma_, sta_term_gain_);

    // Composite control: the observer cancels the slow, large part of the
    // disturbance, so the reaching law only has to bound the estimation error.
    updateExternalForceEstimate();

    s_last_ = s;

    px4_offboard::StaGains gains;
    gains.k1 = K1;
    gains.k2 = K2;
    gains.k4 = K4;
    gains.beta = Beta;
    const Eigen::Vector3d w_limit =
        Eigen::Vector3d::Constant(sta_w_limit_fraction_ * _uav_mass * _gravity);
    const Eigen::Vector3d u_sta =
        px4_offboard::staReachingStep(s, w_, gains, w_limit, actuators_saturated_, dt_);

    Eigen::Vector3d I_a_d =
                + _uav_mass * _gravity * Eigen::Vector3d::UnitZ()
                + _uav_mass * r_acceleration_W_
                - _uav_mass * Lambda.cwiseProduct(e_v)
                + u_sta
                - f_ext_hat_;
    I_a_d = shareForceWithTilt(I_a_d);

    const AttitudeCommand cmd = commandAttitude(I_a_d, desired_quaternion);

    // ---- Rotational loop -----------------------------------------------------
    const AttitudeErrors err = attitudeErrors(cmd);
    const Eigen::Vector3d s_R = err.e_omega + Lambda_R.cwiseProduct(err.e_R);
    s_R_last_ = s_R;

    // Both rotational integrals share one bound, expressed as the angular
    // acceleration they may command, and one anti-windup rule, so neither law
    // gets freer integral action than the other.
    const Eigen::Vector3d rotational_limit =
        _inertia_matrix.diagonal() * px4_offboard::kStaMaxAngularAcceleration;

    Eigen::Vector3d tau;
    if (geometric_rot_) {
        if (!actuators_saturated_) {
            e_R_int_ += err.e_R * dt_;
        }
        for (int i = 0; i < 3; ++i) {
            const double lim = (K_I_geo_(i) > 1e-9) ? rotational_limit(i) / K_I_geo_(i) : 0.0;
            e_R_int_(i) = std::clamp(e_R_int_(i), -lim, lim);
        }
        tau = attitudeFeedforward(err)
              - K_R_geo_.cwiseProduct(err.e_R)
              - K_W_geo_.cwiseProduct(err.e_omega)
              - K_I_geo_.cwiseProduct(e_R_int_);
    } else {
        px4_offboard::StaGains gains_R;
        gains_R.k1 = K1_R;
        gains_R.k2 = K2_R;
        const Eigen::Vector3d u_sta_R = px4_offboard::staReachingStep(
            s_R, w_R_, gains_R, rotational_limit, actuators_saturated_, dt_);
        tau = attitudeFeedforward(err)
              - _inertia_matrix * Lambda_R.cwiseProduct(err.e_R_dot)
              + u_sta_R;
    }

    // Read by the lean/tilt split next cycle to price the yaw differential.
    last_tau_z_ = tau(2);
    *controller_torque_thrust << tau, cmd.thrust;
}
