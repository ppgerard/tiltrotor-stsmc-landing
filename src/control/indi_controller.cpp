#include "tiltrotor_stsmc_landing/control/indi_controller.h"

#include <algorithm>
#include <cassert>
#include <cmath>

namespace {

// Component-wise symmetric clamp.
Eigen::Vector3d clampVector(const Eigen::Vector3d &v, const Eigen::Vector3d &bound) {
    Eigen::Vector3d out = v;
    for (int i = 0; i < 3; ++i) {
        out(i) = std::clamp(out(i), -bound(i), bound(i));
    }
    return out;
}

}  // namespace

IndiController::IndiController() {
    configureFilters();
}

void IndiController::calculateControllerOutput(Eigen::VectorXd *controller_torque_thrust,
                                               Eigen::Quaterniond *desired_quaternion) {
    assert(controller_torque_thrust);
    controller_torque_thrust->resize(4);

    const Eigen::Vector3d e_p = position_W_ - r_position_W_;
    const Eigen::Vector3d e_v = velocity_W_ - r_velocity_W_;

    // ---- Measurements ----------------------------------------------------------
    // Differentiated odometry by default; PX4's IMU-rate angular acceleration and
    // specific force when asked for and fresh. Either goes through the same
    // synchronisation filter below.
    if (first_measurement_) {
        omega_prev_ = angular_velocity_B_;
        velocity_prev_indi_ = velocity_W_;
        first_measurement_ = false;
    }
    omega_dot_internal_ = (angular_velocity_B_ - omega_prev_) / dt_;
    accel_internal_ = (velocity_W_ - velocity_prev_indi_) / dt_;
    omega_prev_ = angular_velocity_B_;
    velocity_prev_indi_ = velocity_W_;

    used_external_omega_dot_ = want_external_omega_dot_ && external_omega_dot_fresh_;
    used_external_accel_ = want_external_accel_ && external_spf_fresh_;

    const Eigen::Vector3d omega_dot_meas =
        used_external_omega_dot_ ? external_omega_dot_B_ : omega_dot_internal_;
    // The accelerometer senses specific force (no gravity): a = R*a_spf - g*e3.
    const Eigen::Vector3d accel_meas =
        used_external_accel_
            ? (R_B_W_ * external_spf_B_ - _gravity * Eigen::Vector3d::UnitZ())
            : accel_internal_;

    // The observer runs in every mode, so /landing/f_ext means the same thing on
    // every arm; it reaches the control only through use_fext_feedforward_ (and
    // inside the kSta expression).
    updateExternalForceEstimate();

    // ---- Translational loop ------------------------------------------------------
    // Outer law in acceleration units, then the demand is bounded.
    Eigen::Vector3d a_des = r_acceleration_W_ - K_p_.cwiseProduct(e_p) - K_d_.cwiseProduct(e_v);
    if (accel_max_xy_ > 0.0) {
        const double h = a_des.head<2>().norm();
        if (h > accel_max_xy_ && h > 1e-9) {
            a_des.head<2>() *= accel_max_xy_ / h;
        }
    }
    if (accel_max_z_ > 0.0) {
        a_des(2) = std::clamp(a_des(2), -accel_max_z_, accel_max_z_);
    }

    // Is the plant answering at all? (see setPinnedDetector)
    const bool demanding = a_des.norm() > pinned_demand_;
    const bool not_moving = velocity_W_.norm() < pinned_speed_;
    const bool not_accelerating = accel_meas.norm() < pinned_accel_;
    if (demanding && not_moving && not_accelerating) {
        pinned_seconds_ += dt_;
    } else {
        pinned_seconds_ = 0.0;
    }
    const bool pinned = pinned_seconds_ > pinned_hold_seconds_;

    Eigen::Vector3d I_a_d;
    if (trans_law_ == TransLaw::kIndi && pinned) {
        // The model while the plant is not answering. The filters keep running
        // with the nominal on the command path, so there is no step when the
        // increment resumes.
        I_a_d = _uav_mass * (a_des + _gravity * Eigen::Vector3d::UnitZ());
        U_cmd_W_ = I_a_d;
        force_sync_filter_.apply(force_lag_.apply(U_cmd_W_));
        accel_filter_.apply(accel_meas);
        f_learned_.setZero();
        s_last_ = a_des - accel_meas;
    } else if (trans_law_ == TransLaw::kIndi) {
        // m*a = U - m*g*e3 + f_aero  =>  U_cmd = U_0 + m*(a_des - a_0). Gravity,
        // the thrust model and the wind are inside a_0, hence no m*g*e3 term.
        const Eigen::Vector3d U_0 = force_sync_filter_.apply(force_lag_.apply(U_cmd_W_));
        const Eigen::Vector3d a_0 = accel_filter_.apply(accel_meas);
        U_cmd_W_ = U_0 + _uav_mass * (a_des - a_0);

        // Bounds with write-back (the anti-windup, see the header). z is floored
        // above zero because the direction of U becomes the desired attitude; the
        // magnitude is bounded on the NORM, since the thrust is U projected on
        // body z and a per-component bound would allow sqrt(2) times it.
        const double hover = _uav_mass * _gravity;
        const double norm_max = thrust_max_fraction_ * hover;
        U_cmd_W_(2) = std::max(U_cmd_W_(2), thrust_min_fraction_ * hover);
        const double norm = U_cmd_W_.norm();
        if (norm > norm_max && norm > 1e-9) {
            U_cmd_W_ *= norm_max / norm;
            if (U_cmd_W_(2) < thrust_min_fraction_ * hover) {
                U_cmd_W_(2) = thrust_min_fraction_ * hover;
                const double h = U_cmd_W_.head<2>().norm();
                const double h_max = std::sqrt(std::max(
                    0.0, norm_max * norm_max - U_cmd_W_(2) * U_cmd_W_(2)));
                if (h > h_max && h > 1e-9) {
                    U_cmd_W_.head<2>() *= h_max / h;
                }
            }
        }
        // A recursion must not keep a NaN for the rest of the flight.
        if (!U_cmd_W_.allFinite()) {
            U_cmd_W_ = hover * Eigen::Vector3d::UnitZ();
        }
        // Lean the recursion may store (see setMaxLeanDeg).
        if (indi_max_lean_rad_ > 0.0) {
            const double vertical = std::max(U_cmd_W_(2), thrust_min_fraction_ * hover);
            const double h_max = vertical * std::tan(indi_max_lean_rad_);
            const double h = U_cmd_W_.head<2>().norm();
            if (h > h_max && h > 1e-9) {
                U_cmd_W_.head<2>() *= h_max / h;
            }
        }
        // Disturbance the increment may claim (see setClaimBounds), written back.
        const Eigen::Vector3d nominal = _uav_mass * (a_des + _gravity * Eigen::Vector3d::UnitZ());
        f_learned_ = nominal - U_cmd_W_;
        const double claim_xy = f_learned_.head<2>().norm();
        const double claim_xy_max = claim_max_xy_ * hover;
        if (claim_xy > claim_xy_max && claim_xy > 1e-9) {
            f_learned_.head<2>() *= claim_xy_max / claim_xy;
        }
        f_learned_(2) = std::clamp(f_learned_(2), -claim_max_z_ * hover, claim_max_z_ * hover);
        U_cmd_W_ = nominal - f_learned_;
        I_a_d = U_cmd_W_;
        s_last_ = a_des - a_0;   // the increment's driving error, for diagnostics
    } else if (trans_law_ == TransLaw::kSta) {
        // StSmcController's translational law, expression for expression.
        Eigen::Vector3d s = e_v + Lambda_.cwiseProduct(e_p);
        px4_offboard::addTerminalSurface(s, e_p, sta_term_gamma_, sta_term_gain_);
        s_last_ = s;

        px4_offboard::StaGains gains;
        gains.k1 = K1_;
        gains.k2 = K2_;
        gains.k4 = K4_;
        gains.beta = Beta_;
        const Eigen::Vector3d w_limit =
            Eigen::Vector3d::Constant(sta_w_limit_fraction_ * _uav_mass * _gravity);
        const Eigen::Vector3d u_sta =
            px4_offboard::staReachingStep(s, w_, gains, w_limit, actuators_saturated_, dt_);
        I_a_d = _uav_mass * _gravity * Eigen::Vector3d::UnitZ()
              + _uav_mass * r_acceleration_W_
              - _uav_mass * Lambda_.cwiseProduct(e_v)
              + u_sta
              - f_ext_hat_;
        U_cmd_W_ = I_a_d;
        f_learned_.setZero();
    } else {
        // Classical: the model's gravity feedforward on the PD demand.
        I_a_d = _uav_mass * (a_des + _gravity * Eigen::Vector3d::UnitZ());
        U_cmd_W_ = I_a_d;
        f_learned_.setZero();
        s_last_ = a_des - accel_meas;
    }
    // kSta already subtracts the estimate.
    if (use_fext_feedforward_ && trans_law_ != TransLaw::kSta) {
        I_a_d -= f_ext_hat_;
        U_cmd_W_ = I_a_d;
    }

    // omega_ref from the reference (see setReferenceOmega): the attitude implied
    // by a_ref + g*e3 and the reference yaw, with the same pitch trim.
    Eigen::Matrix3d R_reference;
    const Eigen::Matrix3d *rate_attitude = nullptr;
    if (indi_reference_omega_) {
        Eigen::Vector3d f_r = _uav_mass * (r_acceleration_W_ + _gravity * Eigen::Vector3d::UnitZ());
        if (f_r.z() < 0.1 * _uav_mass * _gravity) {
            f_r.z() = 0.1 * _uav_mass * _gravity;
        }
        const Eigen::Vector3d b3_r = f_r.normalized();
        const Eigen::Vector3d b1_c(std::cos(r_yaw), std::sin(r_yaw), 0.0);
        Eigen::Vector3d b2_r = b3_r.cross(b1_c);
        if (b2_r.norm() >= 1e-6) {   // otherwise degenerate: difference R_d
            b2_r.normalize();
            R_reference.col(0) = b2_r.cross(b3_r);
            R_reference.col(1) = b2_r;
            R_reference.col(2) = b3_r;
            if (_pitch_trim_rad != 0.0) {
                R_reference = R_reference * Eigen::AngleAxisd(
                    _pitch_trim_rad, Eigen::Vector3d::UnitY()).toRotationMatrix();
            }
            rate_attitude = &R_reference;
        }
    }
    const AttitudeCommand cmd = commandAttitude(I_a_d, desired_quaternion, rate_attitude);

    // ---- Rotational loop ---------------------------------------------------------
    const AttitudeErrors err = attitudeErrors(cmd);

    // Desired angular acceleration. The cross product is kinematic (it is in the
    // error's own derivative), so it survives the increment; every plant term does
    // not. omega_ref_dot would need a second derivative of R_d and is left out, as
    // in the other laws.
    Eigen::Vector3d nu = -K_R_.cwiseProduct(err.e_R) - K_omega_.cwiseProduct(err.e_omega)
                         - angular_velocity_B_.cross(err.omega_ref_B);
    if (rot_law_ == RotLaw::kSta) {
        const Eigen::Vector3d s_R = err.e_omega + Lambda_R_.cwiseProduct(err.e_R);
        px4_offboard::StaGains gains_R;
        gains_R.k1 = K1_R_;
        gains_R.k2 = K2_R_;
        const double w_lim = (sta_rot_w_limit_ > 0.0)
            ? sta_rot_w_limit_ : px4_offboard::kStaMaxAngularAcceleration;
        const Eigen::Vector3d w_R_limit = Eigen::Vector3d::Constant(w_lim);
        nu += px4_offboard::staReachingStep(s_R, w_R_, gains_R, w_R_limit, actuators_saturated_, dt_);
        s_R_last_ = s_R;
    }
    nu = clampVector(nu, alpha_max_);

    Eigen::Vector3d tau;
    if (rotational_indi_) {
        // tau_cmd = tau_0 + J*(nu - omega_dot_0), both sides through one filter.
        const Eigen::Vector3d omega_dot_0 = omega_dot_filter_.apply(omega_dot_meas);
        // tau_0: the previous command through the modelled actuator lag.
        const Eigen::Vector3d tau_0 = tau_sync_filter_.apply(tau_lag_.apply(tau_cmd_));
        tau_cmd_ = tau_0 + _inertia_matrix * (nu - omega_dot_0);
        // Bound with write-back, not a freeze (see the header).
        tau_cmd_ = clampVector(tau_cmd_, _inertia_matrix * alpha_max_);
        if (!tau_cmd_.allFinite()) {
            tau_cmd_.setZero();
        }
        tau = tau_cmd_;
        if (rot_law_ != RotLaw::kSta) {
            s_R_last_ = nu - omega_dot_0;
        }
    } else {
        // Full model inversion (NDI), same nu and gains.
        tau = _inertia_matrix * nu
              + angular_velocity_B_.cross(_inertia_matrix * angular_velocity_B_);
        tau_cmd_ = tau;
        if (rot_law_ != RotLaw::kSta) {
            s_R_last_ = nu - omega_dot_meas;
        }
    }

    *controller_torque_thrust << tau, cmd.thrust;
}
