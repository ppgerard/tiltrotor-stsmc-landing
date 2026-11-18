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

#ifndef CONTROLLER_SMC_CONTROLLER_H
#define CONTROLLER_SMC_CONTROLLER_H

#include "tiltrotor_stsmc_landing/control/controller_base.h"

// Boundary-layer sliding-mode controller on the Lee (2010) geometric errors.
// The comparison baseline for StSmcController: same surfaces, same feedforward,
// with sat(s/Phi) as the reaching law.
//
//   s   = e_v + Lambda .* e_p
//   I_a_d = m g e3 + m a_ref - m Lambda .* e_v - K_s .* sat(s/Phi) - f_ext_hat
//   s_R = e_omega + Lambda_R .* e_R
//   tau = ff - J Lambda_R .* e_R_dot - K_s_R .* sat(s_R/Phi_R)
class SmcController : public ControllerBase {
public:
    void calculateControllerOutput(Eigen::VectorXd *controller_torque_thrust,
                                   Eigen::Quaterniond *desired_quaternion) override;

    void setLambda(const Eigen::Vector3d &lambda) { Lambda = lambda; }
    void setKs(const Eigen::Vector3d &ks) { K_s = ks; }
    void setPhi(const Eigen::Vector3d &phi_val) { phi = phi_val; }
    void setLambdaR(const Eigen::Vector3d &lambda_r) { Lambda_R = lambda_r; }
    void setKsR(const Eigen::Vector3d &ks_r) { K_s_R = ks_r; }
    void setPhiR(const Eigen::Vector3d &phi_r) { phi_R = phi_r; }

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

private:
    Eigen::Vector3d Lambda = Eigen::Vector3d::Zero();
    Eigen::Vector3d K_s = Eigen::Vector3d::Zero();
    Eigen::Vector3d phi = Eigen::Vector3d::Ones();
    Eigen::Vector3d Lambda_R = Eigen::Vector3d::Zero();
    Eigen::Vector3d K_s_R = Eigen::Vector3d::Zero();
    Eigen::Vector3d phi_R = Eigen::Vector3d::Ones();
};

#endif  // CONTROLLER_SMC_CONTROLLER_H
