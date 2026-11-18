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

#ifndef CONTROLLER_ST_SMC_CONTROLLER_H
#define CONTROLLER_ST_SMC_CONTROLLER_H

#include "tiltrotor_stsmc_landing/control/controller_base.h"
#include "tiltrotor_stsmc_landing/control/sta_reaching_law.h"

// Super-twisting sliding-mode controller on the Lee (2010) geometric errors.
//
// Translational surface (optionally fast-terminal in XY):
//   s = e_v + Lambda .* e_p [+ Gamma |e_p|^gamma sign(e_p)]
//   I_a_d = m g e3 + m a_ref - m Lambda .* e_v + u_sta(s) - f_ext_hat
//
// Rotational loop, one of two laws on the same errors and feedforward:
//   super-twisting   s_R = e_omega + Lambda_R .* e_R
//                    tau = ff - J Lambda_R .* e_R_dot + u_sta(s_R)
//   geometric PID    tau = ff - K_R .* e_R - K_W .* e_omega - K_I .* int(e_R)
//
// u_sta is the reaching law in sta_reaching_law.h. Both integral states are
// bounded and stop growing while the actuators are saturated.
class StSmcController : public ControllerBase {
public:
    void calculateControllerOutput(Eigen::VectorXd *controller_torque_thrust,
                                   Eigen::Quaterniond *desired_quaternion) override;

    // The integral states are this law's whole memory: carrying them across an
    // offboard entry would engage with an integral wound against a disturbance
    // the aircraft was never flying.
    void reset() override {
        ControllerBase::reset();
        w_.setZero();
        w_R_.setZero();
        e_R_int_.setZero();
    }

    // ---- Translational -------------------------------------------------------
    void setLambda(const Eigen::Vector3d &lambda) { Lambda = lambda; }
    void setK1(const Eigen::Vector3d &k1) { K1 = k1; }
    void setK2(const Eigen::Vector3d &k2) { K2 = k2; }
    // Linear term on the integral branch; 0 = classical.
    void setK4(const Eigen::Vector3d &k4) { K4 = k4; }
    // Uniform-STA |s|^3/2 coefficient; 0 = classical.
    void setBeta(const Eigen::Vector3d &b) { Beta = b; }
    // Fast-terminal surface exponent and gain, XY only; 0 = linear surface.
    void setStaTerminal(double gamma, double gain) {
        sta_term_gamma_ = (gamma > 0.0 && gamma < 1.0) ? gamma : 0.0;
        sta_term_gain_ = std::max(0.0, gain);
    }
    // Bound on the translational integral state, as a fraction of hover thrust.
    void setStaWLimitFraction(double f) {
        if (f > 0.0) { sta_w_limit_fraction_ = f; }
    }

    // ---- Rotational ----------------------------------------------------------
    void setLambdaR(const Eigen::Vector3d &lambda_r) { Lambda_R = lambda_r; }
    void setK1R(const Eigen::Vector3d &k1_r) { K1_R = k1_r; }
    void setK2R(const Eigen::Vector3d &k2_r) { K2_R = k2_r; }
    // Geometric PID instead of super-twisting for the attitude loop.
    void setGeometricRot(bool on) { geometric_rot_ = on; }
    void setGeometricGains(const Eigen::Vector3d &kr, const Eigen::Vector3d &kw,
                           const Eigen::Vector3d &ki) {
        K_R_geo_ = kr;
        K_W_geo_ = kw;
        K_I_geo_ = ki;
    }
    bool geometricRot() const { return geometric_rot_; }

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

private:
    // Translational gains.
    Eigen::Vector3d Lambda = Eigen::Vector3d::Zero();
    Eigen::Vector3d K1 = Eigen::Vector3d::Zero();
    Eigen::Vector3d K2 = Eigen::Vector3d::Zero();
    Eigen::Vector3d K4 = Eigen::Vector3d::Zero();
    Eigen::Vector3d Beta = Eigen::Vector3d::Zero();
    double sta_term_gamma_ = 0.0;
    double sta_term_gain_ = 0.0;
    double sta_w_limit_fraction_ = px4_offboard::kStaThrustHoverFraction;

    // Rotational gains.
    Eigen::Vector3d Lambda_R = Eigen::Vector3d::Zero();
    Eigen::Vector3d K1_R = Eigen::Vector3d::Zero();
    Eigen::Vector3d K2_R = Eigen::Vector3d::Zero();
    bool geometric_rot_ = false;
    Eigen::Vector3d K_R_geo_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d K_W_geo_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d K_I_geo_ = Eigen::Vector3d::Zero();

    // Integral states.
    Eigen::Vector3d w_ = Eigen::Vector3d::Zero();        // translational STA
    Eigen::Vector3d w_R_ = Eigen::Vector3d::Zero();      // rotational STA
    Eigen::Vector3d e_R_int_ = Eigen::Vector3d::Zero();  // geometric PID
};

#endif  // CONTROLLER_ST_SMC_CONTROLLER_H
