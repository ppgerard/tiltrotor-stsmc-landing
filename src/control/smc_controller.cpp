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

#include "px4_offboard_lowlevel/control/smc_controller.h"

#include <cassert>
#include <cmath>

void SmcController::calculateControllerOutput(Eigen::VectorXd *controller_torque_thrust,
                                              Eigen::Quaterniond *desired_quaternion) {
    assert(controller_torque_thrust);
    controller_torque_thrust->resize(4);

    // Composite control: the observer cancels the slow, large part of the
    // disturbance and the switching term handles the fast residual. Without it
    // the only steady horizontal force this law can make is -K_s*sat(), capped
    // at K_s.
    updateExternalForceEstimate();

    // ---- Translational loop --------------------------------------------------
    const Eigen::Vector3d e_p = position_W_ - r_position_W_;
    const Eigen::Vector3d e_v = velocity_W_ - r_velocity_W_;
    const Eigen::Vector3d s = e_v + Lambda.cwiseProduct(e_p);
    s_last_ = s;
    Eigen::Vector3d sat_vec = s.cwiseQuotient(phi);
    sat_vec = sat_vec.cwiseMax(-1.0).cwiseMin(1.0);

    Eigen::Vector3d I_a_d =
                + _uav_mass * _gravity * Eigen::Vector3d::UnitZ()
                + _uav_mass * r_acceleration_W_
                - _uav_mass * Lambda.cwiseProduct(e_v)
                - K_s.cwiseProduct(sat_vec)
                - f_ext_hat_;
    I_a_d = shareForceWithTilt(I_a_d);

    const AttitudeCommand cmd = commandAttitude(I_a_d, desired_quaternion);

    // ---- Rotational loop -----------------------------------------------------
    const AttitudeErrors err = attitudeErrors(cmd);
    const Eigen::Vector3d s_R = err.e_omega + Lambda_R.cwiseProduct(err.e_R);
    s_R_last_ = s_R;
    Eigen::Vector3d sat_vec_R = s_R.cwiseQuotient(phi_R);
    sat_vec_R = sat_vec_R.cwiseMax(-1.0).cwiseMin(1.0);

    const Eigen::Vector3d tau =
        attitudeFeedforward(err)
        - _inertia_matrix * Lambda_R.cwiseProduct(err.e_R_dot)
        - K_s_R.cwiseProduct(sat_vec_R);

    // Read by the lean/tilt split next cycle to price the yaw differential.
    last_tau_z_ = tau(2);
    *controller_torque_thrust << tau, cmd.thrust;
}
