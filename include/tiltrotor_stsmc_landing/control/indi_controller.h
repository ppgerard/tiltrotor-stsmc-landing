#ifndef CONTROLLER_INDI_CONTROLLER_H
#define CONTROLLER_INDI_CONTROLLER_H

#include "tiltrotor_stsmc_landing/control/controller_base.h"
#include "tiltrotor_stsmc_landing/control/indi_filters.h"
#include "tiltrotor_stsmc_landing/control/sta_reaching_law.h"

// Incremental Nonlinear Dynamic Inversion (controller_type:=indi).
//
// Instead of inverting the model, invert the INCREMENT about the state the
// aircraft is actually in:
//
//     J*omega_dot = tau - omega x J*omega + tau_aero + ...
//  => tau_cmd = tau_0 + J*(nu - omega_dot_0)
//
// Every state-dependent term (gyroscopic, aerodynamic, CG offset, battery) is
// inside the measured omega_dot_0 and cancels, so the model dependence reduces
// to the inertia and the control effectiveness. Sieberling, Chu & Mulder (JGCD
// 2010); Smeur, Chu & de Croon (JGCD 2016) for multirotors; Smeur, de Croon &
// Chu (CEP 2018) for the translational (cascaded) increment; Tal & Karaman
// (TCST 2021) for the geometric reference used here.
//
// Shared with the other laws, so a comparison is of inversions and not of
// tunings: the tracking errors, the desired attitude and its reference rate
// (commandAttitude(), same 2 Hz filter), the attitude errors, the lean/tilt
// split and the allocation. The linear gains close both loops at the STSMC's
// bandwidth: Kp = Lambda^2, Kd = 2*Lambda; K_R, K_omega = GEO_KR/J, GEO_KW/J.
//
// Filter synchronisation is the correctness condition: omega_dot_0 and tau_0
// must carry the same delay, or the law differences a present measurement
// against a past command. One cutoff per loop drives both paths
// (indi_filters.h), and the command path also passes through the actuator lag
// so that tau_0 is the torque DELIVERED.
//
// The anti-windup of an incremental law is a bound with WRITE-BACK (the
// recursion stores what it was allowed to command). Freezing it on saturation,
// as the super-twisting integral is frozen, holds the command that saturated
// the allocation for ever.
class IndiController : public ControllerBase {
public:
    IndiController();
    void calculateControllerOutput(Eigen::VectorXd *controller_torque_thrust,
                                   Eigen::Quaterniond *desired_quaternion) override;

    // The increments are recursions, so they are re-anchored here: the force at
    // hover (the operating point at engagement), the torque at zero.
    void reset() override {
        ControllerBase::reset();
        U_cmd_W_ = _uav_mass * _gravity * Eigen::Vector3d::UnitZ();
        tau_cmd_.setZero();
        omega_prev_.setZero();
        velocity_prev_indi_.setZero();
        omega_dot_internal_.setZero();
        accel_internal_.setZero();
        first_measurement_ = true;
        pinned_seconds_ = 0.0;
        w_.setZero();
        w_R_.setZero();
        configureFilters();
    }

    // ---- Linear error gains (acceleration units, so free of vehicle parameters)
    // a_des = a_ref - Kp.*e_p - Kd.*e_v                      [1/s^2, 1/s]
    void setTranslationalGains(const Eigen::Vector3d &kp, const Eigen::Vector3d &kd) {
        K_p_ = kp;
        K_d_ = kd;
    }
    // nu = -K_R.*e_R - K_omega.*e_omega                      [1/s^2, 1/s]
    void setRotationalGains(const Eigen::Vector3d &kr, const Eigen::Vector3d &kw) {
        K_R_ = kr;
        K_omega_ = kw;
    }

    // ---- Synchronisation filters and actuator lag --------------------------
    // One cutoff per loop, on BOTH the measurement and the command path; 0 is an
    // exact pass-through.
    void setFilters(double rot_hz, double trans_hz, int order) {
        filter_rot_hz_ = std::max(0.0, rot_hz);
        filter_trans_hz_ = std::max(0.0, trans_hz);
        filter_order_ = order;
        configureFilters();
    }
    // First-order actuator lag on the COMMAND path [s]; 0 disables. Rotational:
    // the rotor time constant (12.5 ms in the model, 25-56 ms estimated for the
    // real T2). Translational: the attitude loop's, since the attitude is that
    // loop's actuator.
    void setActuatorLags(double rot_s, double trans_s) {
        lag_rot_s_ = std::max(0.0, rot_s);
        lag_trans_s_ = std::max(0.0, trans_s);
        configureFilters();
    }

    // ---- Bounds ------------------------------------------------------------
    // Commanded angular acceleration [rad/s^2] per axis, hence the torque bound.
    // Yaw is small because yaw on this tricopter is differential tilt (~0.4 N.m).
    void setMaxAngularAcceleration(const Eigen::Vector3d &a) { alpha_max_ = a.cwiseAbs(); }
    // Commanded rotor force, as fractions of hover thrust.
    void setThrustBounds(double min_fraction, double max_fraction) {
        thrust_min_fraction_ = min_fraction;
        thrust_max_fraction_ = max_fraction;
    }
    // Lean the translational recursion may STORE [deg]. Held on the pad the
    // increment otherwise winds to ~80 deg and the projected thrust collapses.
    void setMaxLeanDeg(double deg) { indi_max_lean_rad_ = (deg > 0.0) ? deg * M_PI / 180.0 : 0.0; }
    // Outer-loop acceleration demand [m/s^2]; 0 disables. Binds on a raw
    // setpoint step, not on the jerk-limited landing reference.
    void setAccelMax(double xy, double z) {
        accel_max_xy_ = std::max(0.0, xy);
        accel_max_z_ = std::max(0.0, z);
    }
    // Disturbance the translational increment may claim, as fractions of hover
    // thrust: the observer's bound on f_ext_hat, so both arms have the same
    // disturbance authority.
    void setClaimBounds(double xy, double z) {
        claim_max_xy_ = std::max(0.0, xy);
        claim_max_z_ = std::max(0.0, z);
    }
    // "The plant is not answering": a demand above `demand` [m/s^2] met by less
    // than `accel` [m/s^2] at less than `speed` [m/s], held `hold` [s]. The
    // translational increment then falls back to the model. On the pad the gap
    // between demand and response is permanent and an increment would wind up;
    // in flight the three conditions cannot hold together for `hold`.
    void setPinnedDetector(double demand, double accel, double speed, double hold) {
        pinned_demand_ = demand;
        pinned_accel_ = accel;
        pinned_speed_ = speed;
        pinned_hold_seconds_ = hold;
    }
    bool plantPinned() const { return pinned_seconds_ > pinned_hold_seconds_; }

    // Difference omega_ref from the attitude implied by the REFERENCE
    // acceleration instead of the commanded attitude. With the translational
    // increment on, differencing the command feeds the increment back into the
    // torque (a ~0.4 Hz limit cycle); the reference is jerk-limited, so its
    // derivative is bounded. R_d itself is unchanged.
    void setReferenceOmega(bool on) { indi_reference_omega_ = on; }

    // ---- Translational law --------------------------------------------------
    //   kPd   : a_des through the model (m*(a_des + g*e3)) minus the observer's
    //           estimate -- attitude-only INDI (Smeur 2016)
    //   kSta  : StSmcController's translational law, expression for expression
    //           (checked against it in the offline suite) -> STSMC outer + INDI inner
    //   kIndi : the translational increment (Smeur 2018); needs
    //           setReferenceOmega(true) to be stable here
    enum class TransLaw { kIndi, kSta, kPd };
    void setTransLaw(TransLaw law) { trans_law_ = law; }
    TransLaw transLaw() const { return trans_law_; }
    void setStaTranslational(const Eigen::Vector3d &lambda, const Eigen::Vector3d &k1,
                             const Eigen::Vector3d &k2, const Eigen::Vector3d &k4,
                             const Eigen::Vector3d &beta) {
        Lambda_ = lambda; K1_ = k1; K2_ = k2; K4_ = k4; Beta_ = beta;
    }
    void setStaTerminal(double gamma, double gain) {
        sta_term_gamma_ = (gamma > 0.0 && gamma < 1.0) ? gamma : 0.0;
        sta_term_gain_ = std::max(0.0, gain);
    }
    void setStaWLimitFraction(double f) { if (f > 0.0) { sta_w_limit_fraction_ = f; } }

    // ---- Rotational law inside the increment --------------------------------
    //   kPd  : the linear geometric PD
    //   kSta : adds a super-twisting term on s_R = e_omega + Lambda_R*e_R to nu
    //          (incremental sliding mode, Wang et al. JGCD 2019). u_sta is an
    //          angular acceleration and J is applied by the increment, so its
    //          gains [rad/s^2] do not depend on the inertia.
    enum class RotLaw { kPd, kSta };
    void setRotLaw(RotLaw law) { rot_law_ = law; }
    RotLaw rotLaw() const { return rot_law_; }
    void setStaRotational(const Eigen::Vector3d &lambda_r, const Eigen::Vector3d &k1_r,
                          const Eigen::Vector3d &k2_r) {
        Lambda_R_ = lambda_r; K1_R_ = k1_r; K2_R_ = k2_r;
    }
    // Bound on its integral state [rad/s^2]; 0 = kStaMaxAngularAcceleration.
    void setStaRotWLimit(double a) { sta_rot_w_limit_ = std::max(0.0, a); }

    // ---- Structural switches --------------------------------------------------
    // false: full model inversion (NDI) in the attitude loop.
    void setRotationalIndi(bool on) { rotational_indi_ = on; }
    // Feed the momentum observer's estimate forward (kPd). With the translational
    // increment on this double-counts the disturbance.
    void setUseFextFeedforward(bool on) { use_fext_feedforward_ = on; }
    // Take omega_dot and the specific force from PX4 (vehicle_angular_velocity,
    // sensor_combined) instead of differentiating the odometry here.
    void setMeasurementsExternal(bool omega_dot, bool accel) {
        want_external_omega_dot_ = omega_dot;
        want_external_accel_ = accel;
    }

    // ---- Measurements (used only when the switches above ask for them) ------
    // Angular acceleration, body FLU [rad/s^2].
    void setMeasuredAngularAcceleration(const Eigen::Vector3d &omega_dot_B, bool fresh) {
        external_omega_dot_B_ = omega_dot_B;
        external_omega_dot_fresh_ = fresh;
    }
    // Specific force, body FLU [m/s^2]: excludes gravity, includes aerodynamics.
    void setMeasuredSpecificForce(const Eigen::Vector3d &a_spf_B, bool fresh) {
        external_spf_B_ = a_spf_B;
        external_spf_fresh_ = fresh;
    }

    // ---- Diagnostics ----------------------------------------------------------
    // Which measurement each loop used last cycle.
    bool usingExternalOmegaDot() const { return used_external_omega_dot_; }
    bool usingExternalAccel() const { return used_external_accel_; }
    // Disturbance the translational increment has absorbed, m*(a_des+g*e3) - U,
    // comparable with the observer's f_ext_hat.
    const Eigen::Vector3d &learnedDisturbance() const { return f_learned_; }
    double filterDelayRotSeconds() const { return omega_dot_filter_.groupDelaySeconds(1.0 / dt_); }

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

private:
    void configureFilters() {
        const double fs = (dt_ > 0.0) ? 1.0 / dt_ : 100.0;
        omega_dot_filter_.configure(filter_rot_hz_, fs, filter_order_);
        tau_sync_filter_.configure(filter_rot_hz_, fs, filter_order_);
        accel_filter_.configure(filter_trans_hz_, fs, filter_order_);
        force_sync_filter_.configure(filter_trans_hz_, fs, filter_order_);
        tau_lag_.configure(lag_rot_s_, dt_);
        force_lag_.configure(lag_trans_s_, dt_);
        omega_dot_filter_.reset(Eigen::Vector3d::Zero());
        tau_sync_filter_.reset(Eigen::Vector3d::Zero());
        tau_lag_.reset(Eigen::Vector3d::Zero());
        const Eigen::Vector3d hover = _uav_mass * _gravity * Eigen::Vector3d::UnitZ();
        accel_filter_.reset(Eigen::Vector3d::Zero());
        force_sync_filter_.reset(hover);
        force_lag_.reset(hover);
    }

    // Linear error gains.
    Eigen::Vector3d K_p_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d K_d_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d K_R_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d K_omega_ = Eigen::Vector3d::Zero();

    // The two increments: the law's state.
    Eigen::Vector3d U_cmd_W_ = Eigen::Vector3d::Zero();   // rotor force, world [N]
    Eigen::Vector3d tau_cmd_ = Eigen::Vector3d::Zero();   // body torque [N.m]

    // Synchronisation filters (one per path, same coefficients per loop) and
    // the actuator lag on each command path.
    px4_offboard::LowPass3 omega_dot_filter_;
    px4_offboard::LowPass3 tau_sync_filter_;
    px4_offboard::LowPass3 accel_filter_;
    px4_offboard::LowPass3 force_sync_filter_;
    px4_offboard::ActuatorLag3 tau_lag_;
    px4_offboard::ActuatorLag3 force_lag_;
    double filter_rot_hz_ = 0.0;
    double filter_trans_hz_ = 0.0;
    int filter_order_ = 2;
    double lag_rot_s_ = 0.0;
    double lag_trans_s_ = 0.0;

    // Bounds.
    Eigen::Vector3d alpha_max_{10.0, 10.0, 2.0};
    double thrust_min_fraction_ = 0.10;
    double thrust_max_fraction_ = 2.00;
    double indi_max_lean_rad_ = 35.0 * M_PI / 180.0;
    double accel_max_xy_ = 4.0;
    double accel_max_z_ = 5.0;
    double claim_max_xy_ = 0.60;
    double claim_max_z_ = 0.40;

    // Plant-not-answering detector.
    double pinned_demand_ = 1.0;
    double pinned_accel_ = 1.0;
    double pinned_speed_ = 0.25;
    double pinned_hold_seconds_ = 0.30;
    double pinned_seconds_ = 0.0;

    bool indi_reference_omega_ = false;

    // Super-twisting translational law (kSta).
    TransLaw trans_law_ = TransLaw::kPd;
    Eigen::Vector3d Lambda_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d K1_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d K2_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d K4_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d Beta_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d w_ = Eigen::Vector3d::Zero();
    double sta_term_gamma_ = 0.0;
    double sta_term_gain_ = 0.0;
    double sta_w_limit_fraction_ = px4_offboard::kStaThrustHoverFraction;

    // Super-twisting term inside the rotational increment (kSta).
    RotLaw rot_law_ = RotLaw::kPd;
    Eigen::Vector3d Lambda_R_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d K1_R_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d K2_R_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d w_R_ = Eigen::Vector3d::Zero();
    double sta_rot_w_limit_ = 0.0;

    bool rotational_indi_ = true;
    bool use_fext_feedforward_ = false;

    // Internal differentiation of the odometry (the fallback measurement path).
    // A derivative also removes a constant bias, which PX4's velocity carries.
    Eigen::Vector3d omega_prev_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d velocity_prev_indi_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d omega_dot_internal_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d accel_internal_ = Eigen::Vector3d::Zero();
    bool first_measurement_ = true;

    // External measurements.
    Eigen::Vector3d external_omega_dot_B_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d external_spf_B_ = Eigen::Vector3d::Zero();
    bool external_omega_dot_fresh_ = false;
    bool external_spf_fresh_ = false;
    bool want_external_omega_dot_ = false;
    bool want_external_accel_ = false;
    bool used_external_omega_dot_ = false;
    bool used_external_accel_ = false;

    Eigen::Vector3d f_learned_ = Eigen::Vector3d::Zero();
};

#endif  // CONTROLLER_INDI_CONTROLLER_H
