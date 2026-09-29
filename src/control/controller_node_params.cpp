// Parameter loading for offboard_controller_node.
//
//   uav_parameters.*   vehicle model, output mapping and allocation
//                      (config/uav_parameters/t2_param.yaml, config/exp/t2_hw_param.yaml)
//   topics_names.*     PX4 topic names (config/sitl/sitl_params.yaml, config/exp/exp_params.yaml)
//   control_gains.*    gains of the selected law (config/controller/initial_gains_t2.yaml)

#include <cmath>
#include <string>

#include "tiltrotor_stsmc_landing/control/controller_node.h"
#include "tiltrotor_stsmc_landing/control/indi_controller.h"
#include "tiltrotor_stsmc_landing/control/smc_controller.h"
#include "tiltrotor_stsmc_landing/control/st_smc_controller.h"

namespace {

Eigen::Vector3d vector3Param(rclcpp::Node &node, const std::string &prefix) {
    return Eigen::Vector3d(node.get_parameter(prefix + "_x").as_double(),
                           node.get_parameter(prefix + "_y").as_double(),
                           node.get_parameter(prefix + "_z").as_double());
}

void declareVector3(rclcpp::Node &node, const std::string &prefix, double default_value) {
    node.declare_parameter(prefix + "_x", default_value);
    node.declare_parameter(prefix + "_y", default_value);
    node.declare_parameter(prefix + "_z", default_value);
}

}  // namespace

void ControllerNode::loadParams() {
    loadVehicleParams();
    loadSharedGains();
    if (controller_type_ == "stsmc") {
        loadStSmcGains();
    } else if (controller_type_ == "indi") {
        loadIndiGains();
    } else {
        loadSmcGains();
    }
}

void ControllerNode::loadVehicleParams() {
    this->declare_parameter("uav_parameters.mass", 0.0);
    this->declare_parameter("uav_parameters.arm_length", 0.0);
    this->declare_parameter("uav_parameters.num_of_arms", 4);
    this->declare_parameter("uav_parameters.moment_constant", 0.0);
    this->declare_parameter("uav_parameters.thrust_constant", 0.0);
    this->declare_parameter("uav_parameters.gravity", 0.0);
    this->declare_parameter("uav_parameters.pitch_trim_deg", 0.0);
    this->declare_parameter("uav_parameters.PWM_MIN", 0);
    this->declare_parameter("uav_parameters.PWM_MAX", 0);
    this->declare_parameter("uav_parameters.SIM_GZ_EC_MAX", 0);
    this->declare_parameter("uav_parameters.SIM_GZ_EC_MIN", 0);
    this->declare_parameter("uav_parameters.inertia.ixx", 0.0);
    this->declare_parameter("uav_parameters.inertia.iyy", 0.0);
    this->declare_parameter("uav_parameters.inertia.izz", 0.0);
    this->declare_parameter("uav_parameters.inertia.ixy", 0.0);
    this->declare_parameter("uav_parameters.inertia.ixz", 0.0);
    this->declare_parameter("uav_parameters.inertia.iyz", 0.0);
    this->declare_parameter("uav_parameters.omega_to_pwm_coefficient.x_2", 0.0);
    this->declare_parameter("uav_parameters.omega_to_pwm_coefficient.x_1", 0.0);
    this->declare_parameter("uav_parameters.omega_to_pwm_coefficient.x_0", 0.0);
    this->declare_parameter("uav_parameters.tilt_min_deg", -7.0);
    this->declare_parameter("uav_parameters.tilt_max_deg", 90.0);
    this->declare_parameter("uav_parameters.tilt_yaw_sign", 1.0);
    this->declare_parameter("uav_parameters.rotor_yaw_signs", std::vector<double>{-1.0, 1.0, -1.0});
    this->declare_parameter("uav_parameters.tilt_1_servo_index", 4);
    this->declare_parameter("uav_parameters.tilt_2_servo_index", 5);
    this->declare_parameter("sitl_mode", true);

    // ---- Control law: vehicle model --------------------------------------------
    const double mass = this->get_parameter("uav_parameters.mass").as_double();
    const double gravity = this->get_parameter("uav_parameters.gravity").as_double();
    const double pitch_trim_rad =
        this->get_parameter("uav_parameters.pitch_trim_deg").as_double() * M_PI / 180.0;
    Eigen::Matrix3d inertia;
    const double ixx = this->get_parameter("uav_parameters.inertia.ixx").as_double();
    const double iyy = this->get_parameter("uav_parameters.inertia.iyy").as_double();
    const double izz = this->get_parameter("uav_parameters.inertia.izz").as_double();
    const double ixy = this->get_parameter("uav_parameters.inertia.ixy").as_double();
    const double ixz = this->get_parameter("uav_parameters.inertia.ixz").as_double();
    const double iyz = this->get_parameter("uav_parameters.inertia.iyz").as_double();
    inertia << ixx, ixy, ixz,
               ixy, iyy, iyz,
               ixz, iyz, izz;
    controller_->setUavMass(mass);
    controller_->setInertiaMatrix(inertia);
    controller_->setGravity(gravity);
    controller_->setPitchTrim(pitch_trim_rad);

    // ---- Allocation and output mapping ---------------------------------------------
    px4_offboard::AllocatorConfig &a = allocation_;
    a.num_of_arms = this->get_parameter("uav_parameters.num_of_arms").as_int();
    a.arm_length = this->get_parameter("uav_parameters.arm_length").as_double();
    a.thrust_constant = this->get_parameter("uav_parameters.thrust_constant").as_double();
    a.moment_constant = this->get_parameter("uav_parameters.moment_constant").as_double();
    a.tilt_min_deg = this->get_parameter("uav_parameters.tilt_min_deg").as_double();
    a.tilt_max_deg = this->get_parameter("uav_parameters.tilt_max_deg").as_double();
    a.tilt_yaw_sign = this->get_parameter("uav_parameters.tilt_yaw_sign").as_double() < 0.0 ? -1.0 : 1.0;
    const auto signs = this->get_parameter("uav_parameters.rotor_yaw_signs").as_double_array();
    if (signs.size() == 3) {
        for (int i = 0; i < 3; ++i) a.rotor_yaw_sign[i] = signs[i] < 0.0 ? -1.0 : 1.0;
    } else {
        RCLCPP_ERROR(this->get_logger(),
                     "uav_parameters.rotor_yaw_signs must have 3 entries, got %zu; keeping the "
                     "simulator default (-1, +1, -1).", signs.size());
    }
    a.omega_to_pwm << this->get_parameter("uav_parameters.omega_to_pwm_coefficient.x_2").as_double(),
                      this->get_parameter("uav_parameters.omega_to_pwm_coefficient.x_1").as_double(),
                      this->get_parameter("uav_parameters.omega_to_pwm_coefficient.x_0").as_double();
    a.pwm_min = this->get_parameter("uav_parameters.PWM_MIN").as_int();
    a.pwm_max = this->get_parameter("uav_parameters.PWM_MAX").as_int();
    a.sim_ec_max = this->get_parameter("uav_parameters.SIM_GZ_EC_MAX").as_int();
    a.sim_ec_min = this->get_parameter("uav_parameters.SIM_GZ_EC_MIN").as_int();
    in_sitl_mode_ = this->get_parameter("sitl_mode").as_bool();

    RCLCPP_INFO(this->get_logger(), "Allocation: %s",
                a.num_of_arms == 3 ? "3x3 pseudo-inverse, yaw from differential tilt"
                                   : "4x4 pseudo-inverse");

    // ActuatorServos carries 8 channels. An asymmetric tilt IS the yaw axis on
    // this airframe, so a bad index is not a small error.
    tilt_1_servo_index_ = this->get_parameter("uav_parameters.tilt_1_servo_index").as_int();
    tilt_2_servo_index_ = this->get_parameter("uav_parameters.tilt_2_servo_index").as_int();
    if (tilt_1_servo_index_ < 0 || tilt_1_servo_index_ > 7 ||
        tilt_2_servo_index_ < 0 || tilt_2_servo_index_ > 7 ||
        tilt_1_servo_index_ == tilt_2_servo_index_) {
        RCLCPP_ERROR(this->get_logger(),
                     "Invalid tilt servo indices (%d, %d): must be distinct and within [0, 7]. "
                     "Falling back to 4 and 5.", tilt_1_servo_index_, tilt_2_servo_index_);
        tilt_1_servo_index_ = 4;
        tilt_2_servo_index_ = 5;
    }
    // The yaw sign is invisible until the aircraft spins, and a yaml proves
    // nothing if the binary predates the parameter: this line is the evidence.
    RCLCPP_INFO(this->get_logger(),
                "Tilt config: yaw_sign %+.0f, rotor yaw signs (%+.0f %+.0f %+.0f), "
                "travel [%.1f, %.1f] deg, servo indices %d and %d.",
                a.tilt_yaw_sign, a.rotor_yaw_sign[0], a.rotor_yaw_sign[1], a.rotor_yaw_sign[2],
                a.tilt_min_deg, a.tilt_max_deg, tilt_1_servo_index_, tilt_2_servo_index_);
    if (a.tilt_yaw_sign < 0.0) {
        RCLCPP_WARN(this->get_logger(),
                    "tilt_yaw_sign is NEGATIVE: differential tilt is inverted relative to the "
                    "simulator's geometry. This is correct for the real T2 and wrong for gz.");
    }
    if (!(a.tilt_max_deg > a.tilt_min_deg)) {
        RCLCPP_ERROR(this->get_logger(),
                     "uav_parameters.tilt_max_deg (%.1f) must exceed tilt_min_deg (%.1f); "
                     "falling back to [-7, 90].", a.tilt_max_deg, a.tilt_min_deg);
        a.tilt_min_deg = -7.0;
        a.tilt_max_deg = 90.0;
    }

    allocator_.configure(a);
    if (!allocator_.supported()) {
        RCLCPP_ERROR(this->get_logger(),
                     "Unsupported uav_parameters.num_of_arms = %d (supported: 3, 4). Control "
                     "allocation not computed.", a.num_of_arms);
    }

    // ---- Topic names -------------------------------------------------------------------
    this->declare_parameter("topics_names.command_traj_topic", "default");
    this->declare_parameter("topics_names.odometry_topic", "default");
    this->declare_parameter("topics_names.status_topic", "default");
    this->declare_parameter("topics_names.offboard_control_topic", "default");
    this->declare_parameter("topics_names.actuator_control_topic", "default");
    this->declare_parameter("topics_names.servos_control_topic", "default");
    this->declare_parameter("topics_names.servos_status_topic", "default");
    command_traj_topic_ = this->get_parameter("topics_names.command_traj_topic").as_string();
    odometry_topic_ = this->get_parameter("topics_names.odometry_topic").as_string();
    status_topic_ = this->get_parameter("topics_names.status_topic").as_string();
    offboard_control_topic_ = this->get_parameter("topics_names.offboard_control_topic").as_string();
    actuator_control_topic_ = this->get_parameter("topics_names.actuator_control_topic").as_string();
    servos_control_topic_ = this->get_parameter("topics_names.servos_control_topic").as_string();
    servos_status_topic_ = this->get_parameter("topics_names.servos_status_topic").as_string();
}

// Gains read by both laws.
void ControllerNode::loadSharedGains() {
    this->declare_parameter("control_gains.f_ext_observer_gain", 0.0);
    this->declare_parameter("control_gains.f_ext_max_fraction", 0.30);
    this->declare_parameter("control_gains.f_ext_max_fraction_xy", 0.0);
    this->declare_parameter("control_gains.omega_ref_filter_hz", 0.0);

    const double f_ext_gain = this->get_parameter("control_gains.f_ext_observer_gain").as_double();
    const double fext_z = this->get_parameter("control_gains.f_ext_max_fraction").as_double();
    const double fext_xy = this->get_parameter("control_gains.f_ext_max_fraction_xy").as_double();
    controller_->setExternalForceGain(f_ext_gain);
    controller_->setFextMaxFraction(fext_z);
    controller_->setFextMaxFractionXy(fext_xy);
    RCLCPP_INFO(this->get_logger(), "f_ext bound: vertical %.2f, horizontal %s", fext_z,
                fext_xy > 0.0 ? std::to_string(fext_xy).c_str() : "(same)");
    RCLCPP_INFO(this->get_logger(), "External-force observer (item 8): %s, gain %.2f rad/s",
                f_ext_gain > 0.0 ? "ON" : "OFF", f_ext_gain);

    const double omega_ref_hz = this->get_parameter("control_gains.omega_ref_filter_hz").as_double();
    controller_->setReferenceRateFilterHz(omega_ref_hz);
    RCLCPP_INFO(this->get_logger(), "Reference-rate filter on omega_ref: %s, %.2f Hz",
                omega_ref_hz > 0.0 ? "ON" : "OFF", omega_ref_hz);
}

void ControllerNode::loadStSmcGains() {
    declareVector3(*this, "control_gains.STA_Lambda", 0.0);
    declareVector3(*this, "control_gains.STA_K1", 0.0);
    declareVector3(*this, "control_gains.STA_K2", 0.0);
    declareVector3(*this, "control_gains.STA_K4", 0.0);
    declareVector3(*this, "control_gains.STA_beta", 0.0);
    this->declare_parameter("control_gains.STA_term_gamma", 0.0);
    this->declare_parameter("control_gains.STA_term_gain", 0.0);
    this->declare_parameter("control_gains.STA_w_limit_fraction", 0.40);
    declareVector3(*this, "control_gains.STA_Lambda_R", 0.0);
    declareVector3(*this, "control_gains.STA_K1_R", 0.0);
    declareVector3(*this, "control_gains.STA_K2_R", 0.0);
    // Geometric PID for the attitude loop; gains default to J*wn^2 / 2*zeta*J*wn
    // at the bandwidth Lambda_R sets, so the two attitude laws differ only in
    // their reaching law.
    this->declare_parameter("control_gains.geometric_rot", false);
    this->declare_parameter("control_gains.GEO_KR_x", 2.022);
    this->declare_parameter("control_gains.GEO_KR_y", 3.140);
    this->declare_parameter("control_gains.GEO_KR_z", 0.815);
    this->declare_parameter("control_gains.GEO_KW_x", 0.647);
    this->declare_parameter("control_gains.GEO_KW_y", 1.005);
    this->declare_parameter("control_gains.GEO_KW_z", 0.652);
    this->declare_parameter("control_gains.GEO_KI_x", 0.405);
    this->declare_parameter("control_gains.GEO_KI_y", 0.628);
    this->declare_parameter("control_gains.GEO_KI_z", 0.163);

    const Eigen::Vector3d lambda = vector3Param(*this, "control_gains.STA_Lambda");
    const Eigen::Vector3d k1 = vector3Param(*this, "control_gains.STA_K1");
    const Eigen::Vector3d k2 = vector3Param(*this, "control_gains.STA_K2");
    const Eigen::Vector3d k4 = vector3Param(*this, "control_gains.STA_K4");
    const Eigen::Vector3d beta = vector3Param(*this, "control_gains.STA_beta");
    const double term_gamma = this->get_parameter("control_gains.STA_term_gamma").as_double();
    const double term_gain = this->get_parameter("control_gains.STA_term_gain").as_double();
    const Eigen::Vector3d lambda_r = vector3Param(*this, "control_gains.STA_Lambda_R");
    const Eigen::Vector3d k1_r = vector3Param(*this, "control_gains.STA_K1_R");
    const Eigen::Vector3d k2_r = vector3Param(*this, "control_gains.STA_K2_R");
    const bool geo = this->get_parameter("control_gains.geometric_rot").as_bool();

    auto *st = static_cast<StSmcController *>(controller_.get());
    st->setLambda(lambda);
    st->setK1(k1);
    st->setK2(k2);
    st->setK4(k4);
    st->setBeta(beta);
    st->setStaTerminal(term_gamma, term_gain);
    st->setStaWLimitFraction(this->get_parameter("control_gains.STA_w_limit_fraction").as_double());
    st->setLambdaR(lambda_r);
    st->setK1R(k1_r);
    st->setK2R(k2_r);
    st->setGeometricRot(geo);
    st->setGeometricGains(vector3Param(*this, "control_gains.GEO_KR"),
                          vector3Param(*this, "control_gains.GEO_KW"),
                          vector3Param(*this, "control_gains.GEO_KI"));

    // tools/verify_cells.sh reads the Lambda and K1 lines to confirm the gains
    // that were actually loaded; keep their format.
    RCLCPP_INFO(this->get_logger(), "===== STSMC PARAMETERS LOADED =====");
    RCLCPP_INFO(this->get_logger(), "Lambda:   [%.2f, %.2f, %.2f]", lambda(0), lambda(1), lambda(2));
    RCLCPP_INFO(this->get_logger(), "K1:       [%.2f, %.2f, %.2f]", k1(0), k1(1), k1(2));
    RCLCPP_INFO(this->get_logger(), "K2:       [%.2f, %.2f, %.2f]", k2(0), k2(1), k2(2));
    RCLCPP_INFO(this->get_logger(), "K4:       [%.2f, %.2f, %.2f]", k4(0), k4(1), k4(2));
    RCLCPP_INFO(this->get_logger(), "Lambda_R: [%.2f, %.2f, %.2f]", lambda_r(0), lambda_r(1), lambda_r(2));
    RCLCPP_INFO(this->get_logger(), "K1_R:     [%.2f, %.2f, %.2f]", k1_r(0), k1_r(1), k1_r(2));
    RCLCPP_INFO(this->get_logger(), "K2_R:     [%.2f, %.2f, %.2f]", k2_r(0), k2_r(1), k2_r(2));
    RCLCPP_INFO(this->get_logger(), "Sliding SURFACE: %s",
                (term_gamma > 0.0 && term_gain > 0.0) ? "FAST TERMINAL (finite-time e_p)"
                                                      : "linear (classical)");
    if (term_gamma > 0.0 && term_gain > 0.0) {
        RCLCPP_INFO(this->get_logger(),
                    "  s = e_v + Lambda*e_p + %.4f*|e_p|^%.2f   (terms equal at e_p = %.3f m)",
                    term_gain, term_gamma, std::pow(term_gain / 1.5, 1.0 / (1.0 - term_gamma)));
    }
    RCLCPP_INFO(this->get_logger(), "Uniform STA |s|^3/2 beta: [%.2f %.2f %.2f]%s", beta(0), beta(1),
                beta(2), beta.norm() > 0.0 ? "" : "   (classical law)");
    RCLCPP_INFO(this->get_logger(), "Rotational law: %s", geo ? "GEOMETRIC PID" : "super-twisting");
    RCLCPP_INFO(this->get_logger(), "==================================");
}

void ControllerNode::loadSmcGains() {
    declareVector3(*this, "control_gains.Lambda", 0.0);
    declareVector3(*this, "control_gains.K_s", 0.0);
    declareVector3(*this, "control_gains.Phi", 0.0);
    declareVector3(*this, "control_gains.Lambda_R", 0.0);
    declareVector3(*this, "control_gains.K_s_R", 0.0);
    declareVector3(*this, "control_gains.Phi_R", 0.0);

    const Eigen::Vector3d lambda = vector3Param(*this, "control_gains.Lambda");
    const Eigen::Vector3d k_s = vector3Param(*this, "control_gains.K_s");
    const Eigen::Vector3d phi = vector3Param(*this, "control_gains.Phi");
    const Eigen::Vector3d lambda_r = vector3Param(*this, "control_gains.Lambda_R");
    const Eigen::Vector3d k_s_r = vector3Param(*this, "control_gains.K_s_R");
    const Eigen::Vector3d phi_r = vector3Param(*this, "control_gains.Phi_R");

    auto *smc = static_cast<SmcController *>(controller_.get());
    smc->setLambda(lambda);
    smc->setKs(k_s);
    smc->setPhi(phi);
    smc->setLambdaR(lambda_r);
    smc->setKsR(k_s_r);
    smc->setPhiR(phi_r);

    RCLCPP_INFO(this->get_logger(), "===== SMC PARAMETERS LOADED =====");
    RCLCPP_INFO(this->get_logger(), "Lambda: [%.2f, %.2f, %.2f]", lambda(0), lambda(1), lambda(2));
    RCLCPP_INFO(this->get_logger(), "K_s:    [%.2f, %.2f, %.2f]", k_s(0), k_s(1), k_s(2));
    RCLCPP_INFO(this->get_logger(), "Phi:    [%.2f, %.2f, %.2f]", phi(0), phi(1), phi(2));
    RCLCPP_INFO(this->get_logger(), "Lambda_R: [%.2f, %.2f, %.2f]", lambda_r(0), lambda_r(1), lambda_r(2));
    RCLCPP_INFO(this->get_logger(), "K_s_R:    [%.2f, %.2f, %.2f]", k_s_r(0), k_s_r(1), k_s_r(2));
    RCLCPP_INFO(this->get_logger(), "Phi_R:    [%.2f, %.2f, %.2f]", phi_r(0), phi_r(1), phi_r(2));
    RCLCPP_INFO(this->get_logger(), "==================================");
}

// INDI. The linear gains are in acceleration units; their defaults close both
// loops at the STSMC's bandwidth (Kp = Lambda^2, Kd = 2*Lambda at Lambda =
// 1.5/1.5/3; K_R, K_omega = GEO_KR/J, GEO_KW/J, i.e. wn 5/5/2 rad/s, zeta 0.8).
void ControllerNode::loadIndiGains() {
    this->declare_parameter("control_gains.INDI_Kp_x", 2.25);
    this->declare_parameter("control_gains.INDI_Kp_y", 2.25);
    this->declare_parameter("control_gains.INDI_Kp_z", 9.00);
    this->declare_parameter("control_gains.INDI_Kd_x", 3.00);
    this->declare_parameter("control_gains.INDI_Kd_y", 3.00);
    this->declare_parameter("control_gains.INDI_Kd_z", 6.00);
    this->declare_parameter("control_gains.INDI_KR_x", 25.0);
    this->declare_parameter("control_gains.INDI_KR_y", 25.0);
    this->declare_parameter("control_gains.INDI_KR_z", 4.0);
    this->declare_parameter("control_gains.INDI_Kw_x", 8.0);
    this->declare_parameter("control_gains.INDI_Kw_y", 8.0);
    this->declare_parameter("control_gains.INDI_Kw_z", 3.2);
    // Synchronisation filters [Hz] (0 = pass-through) and actuator lags [s].
    this->declare_parameter("control_gains.INDI_filter_rot_hz", 8.0);
    this->declare_parameter("control_gains.INDI_filter_trans_hz", 4.0);
    this->declare_parameter("control_gains.INDI_filter_order", 2);
    this->declare_parameter("control_gains.INDI_lag_rot_s", 0.0125);
    this->declare_parameter("control_gains.INDI_lag_trans_s", 0.20);
    // Bounds.
    this->declare_parameter("control_gains.INDI_alpha_max_x", 10.0);
    this->declare_parameter("control_gains.INDI_alpha_max_y", 10.0);
    this->declare_parameter("control_gains.INDI_alpha_max_z", 2.0);
    this->declare_parameter("control_gains.INDI_thrust_min_fraction", 0.10);
    this->declare_parameter("control_gains.INDI_thrust_max_fraction", 2.00);
    this->declare_parameter("control_gains.INDI_max_lean_deg", 35.0);
    this->declare_parameter("control_gains.INDI_accel_max_xy", 4.0);
    this->declare_parameter("control_gains.INDI_accel_max_z", 5.0);
    this->declare_parameter("control_gains.INDI_claim_max_xy", 0.60);
    this->declare_parameter("control_gains.INDI_claim_max_z", 0.40);
    this->declare_parameter("control_gains.INDI_pinned_demand", 1.0);
    this->declare_parameter("control_gains.INDI_pinned_accel", 1.0);
    this->declare_parameter("control_gains.INDI_pinned_speed", 0.25);
    this->declare_parameter("control_gains.INDI_pinned_hold_s", 0.30);
    // Structure.
    this->declare_parameter("control_gains.INDI_translational", false);
    this->declare_parameter<std::string>("control_gains.INDI_trans_law", "pd");
    this->declare_parameter("control_gains.INDI_rotational", true);
    this->declare_parameter<std::string>("control_gains.INDI_rot_law", "pd");
    this->declare_parameter("control_gains.INDI_STA_R_w_limit", 2.0);
    this->declare_parameter("control_gains.INDI_reference_omega", false);
    this->declare_parameter("control_gains.INDI_use_f_ext", true);
    this->declare_parameter("control_gains.INDI_px4_omega_dot", true);
    this->declare_parameter("control_gains.INDI_px4_accel", true);
    // The super-twisting gains, for INDI_trans_law / INDI_rot_law "sta".
    declareVector3(*this, "control_gains.STA_Lambda", 0.0);
    declareVector3(*this, "control_gains.STA_K1", 0.0);
    declareVector3(*this, "control_gains.STA_K2", 0.0);
    declareVector3(*this, "control_gains.STA_K4", 0.0);
    declareVector3(*this, "control_gains.STA_beta", 0.0);
    this->declare_parameter("control_gains.STA_term_gamma", 0.0);
    this->declare_parameter("control_gains.STA_term_gain", 0.0);
    this->declare_parameter("control_gains.STA_w_limit_fraction", 0.40);
    declareVector3(*this, "control_gains.STA_Lambda_R", 0.0);
    declareVector3(*this, "control_gains.STA_K1_R", 0.0);
    declareVector3(*this, "control_gains.STA_K2_R", 0.0);

    auto dbl = [this](const char *name) { return this->get_parameter(name).as_double(); };
    const Eigen::Vector3d kp = vector3Param(*this, "control_gains.INDI_Kp");
    const Eigen::Vector3d kd = vector3Param(*this, "control_gains.INDI_Kd");
    const Eigen::Vector3d kr = vector3Param(*this, "control_gains.INDI_KR");
    const Eigen::Vector3d kw = vector3Param(*this, "control_gains.INDI_Kw");
    const Eigen::Vector3d amax = vector3Param(*this, "control_gains.INDI_alpha_max");
    const double f_rot = dbl("control_gains.INDI_filter_rot_hz");
    const double f_tr = dbl("control_gains.INDI_filter_trans_hz");
    const int f_ord = static_cast<int>(this->get_parameter("control_gains.INDI_filter_order").as_int());
    const double lag_r = dbl("control_gains.INDI_lag_rot_s");
    const double lag_t = dbl("control_gains.INDI_lag_trans_s");
    const bool tr_indi = this->get_parameter("control_gains.INDI_translational").as_bool();
    const bool rt_indi = this->get_parameter("control_gains.INDI_rotational").as_bool();
    const bool use_fext = this->get_parameter("control_gains.INDI_use_f_ext").as_bool();
    const bool ref_omega = this->get_parameter("control_gains.INDI_reference_omega").as_bool();
    indi_use_px4_omega_dot_ = this->get_parameter("control_gains.INDI_px4_omega_dot").as_bool();
    indi_use_px4_accel_ = this->get_parameter("control_gains.INDI_px4_accel").as_bool();

    IndiController *indi = indi_;
    indi->setTranslationalGains(kp, kd);
    indi->setRotationalGains(kr, kw);
    indi->setFilters(f_rot, f_tr, f_ord);
    indi->setActuatorLags(lag_r, lag_t);
    indi->setMaxAngularAcceleration(amax);
    indi->setThrustBounds(dbl("control_gains.INDI_thrust_min_fraction"),
                          dbl("control_gains.INDI_thrust_max_fraction"));
    indi->setMaxLeanDeg(dbl("control_gains.INDI_max_lean_deg"));
    indi->setAccelMax(dbl("control_gains.INDI_accel_max_xy"), dbl("control_gains.INDI_accel_max_z"));
    indi->setClaimBounds(dbl("control_gains.INDI_claim_max_xy"), dbl("control_gains.INDI_claim_max_z"));
    indi->setPinnedDetector(dbl("control_gains.INDI_pinned_demand"),
                            dbl("control_gains.INDI_pinned_accel"),
                            dbl("control_gains.INDI_pinned_speed"),
                            dbl("control_gains.INDI_pinned_hold_s"));

    // One selector for the translational law: the increment wins, otherwise
    // INDI_trans_law picks the super-twisting law or the PD.
    const std::string trans_law = this->get_parameter("control_gains.INDI_trans_law").as_string();
    if (trans_law != "pd" && trans_law != "sta") {
        RCLCPP_WARN(this->get_logger(), "Unknown INDI_trans_law '%s'; using 'pd'.", trans_law.c_str());
    }
    if (tr_indi) {
        if (trans_law == "sta") {
            RCLCPP_WARN(this->get_logger(),
                        "INDI_translational true overrides INDI_trans_law 'sta'; using the increment.");
        }
        indi->setTransLaw(IndiController::TransLaw::kIndi);
    } else if (trans_law == "sta") {
        indi->setTransLaw(IndiController::TransLaw::kSta);
    } else {
        indi->setTransLaw(IndiController::TransLaw::kPd);
    }
    indi->setStaTranslational(vector3Param(*this, "control_gains.STA_Lambda"),
                              vector3Param(*this, "control_gains.STA_K1"),
                              vector3Param(*this, "control_gains.STA_K2"),
                              vector3Param(*this, "control_gains.STA_K4"),
                              vector3Param(*this, "control_gains.STA_beta"));
    indi->setStaTerminal(dbl("control_gains.STA_term_gamma"), dbl("control_gains.STA_term_gain"));
    indi->setStaWLimitFraction(dbl("control_gains.STA_w_limit_fraction"));

    const std::string rot_law = this->get_parameter("control_gains.INDI_rot_law").as_string();
    if (rot_law == "sta") {
        indi->setRotLaw(IndiController::RotLaw::kSta);
    } else if (rot_law != "pd") {
        RCLCPP_WARN(this->get_logger(), "Unknown INDI_rot_law '%s'; using 'pd'.", rot_law.c_str());
    }
    indi->setStaRotational(vector3Param(*this, "control_gains.STA_Lambda_R"),
                           vector3Param(*this, "control_gains.STA_K1_R"),
                           vector3Param(*this, "control_gains.STA_K2_R"));
    indi->setStaRotWLimit(dbl("control_gains.INDI_STA_R_w_limit"));

    indi->setReferenceOmega(ref_omega);
    indi->setRotationalIndi(rt_indi);
    indi->setUseFextFeedforward(use_fext);
    indi->setMeasurementsExternal(indi_use_px4_omega_dot_, indi_use_px4_accel_);

    const char *trans_name = (indi->transLaw() == IndiController::TransLaw::kIndi)
                                 ? "INCREMENTAL (U += m*(a_des - a_meas))"
                             : (indi->transLaw() == IndiController::TransLaw::kSta)
                                 ? "super-twisting (STSMC outer + INDI inner)"
                                 : "geometric PD + model";
    RCLCPP_INFO(this->get_logger(), "===== INDI PARAMETERS LOADED =====");
    RCLCPP_INFO(this->get_logger(), "Translational law:  %s%s", trans_name,
                (use_fext && indi->transLaw() == IndiController::TransLaw::kPd)
                    ? ", observer fed forward" : "");
    RCLCPP_INFO(this->get_logger(), "Rotational loop:    %s, %s",
                rt_indi ? "INCREMENTAL (tau += J*(nu - omega_dot_meas))" : "NDI (full model inversion)",
                (indi->rotLaw() == IndiController::RotLaw::kSta) ? "super-twisting on nu" : "PD");
    RCLCPP_INFO(this->get_logger(), "Kp:  [%.2f, %.2f, %.2f]   Kd: [%.2f, %.2f, %.2f]",
                kp(0), kp(1), kp(2), kd(0), kd(1), kd(2));
    RCLCPP_INFO(this->get_logger(), "K_R: [%.2f, %.2f, %.2f]   K_w:[%.2f, %.2f, %.2f]",
                kr(0), kr(1), kr(2), kw(0), kw(1), kw(2));
    RCLCPP_INFO(this->get_logger(), "Sync filter: rot %.2f Hz, trans %.2f Hz, order %d; "
                "actuator lag: rot %.4f s, trans %.3f s", f_rot, f_tr, f_ord, lag_r, lag_t);
    RCLCPP_INFO(this->get_logger(), "omega_ref from: %s",
                ref_omega ? "the reference acceleration" : "the commanded attitude");
    RCLCPP_INFO(this->get_logger(), "Measurements: omega_dot from %s, accel from %s",
                indi_use_px4_omega_dot_ ? "PX4" : "odometry", indi_use_px4_accel_ ? "PX4" : "odometry");
    RCLCPP_INFO(this->get_logger(), "==================================");
}
