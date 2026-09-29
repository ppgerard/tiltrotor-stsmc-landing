#ifndef TILTROTOR_STSMC_LANDING_INDI_FILTERS_H
#define TILTROTOR_STSMC_LANDING_INDI_FILTERS_H

// Filters for the incremental nonlinear dynamic inversion law. ROS-free and
// header-only so test/indi_controller_test.cpp can exercise them offline.
//
// WHY THESE ARE THE WHOLE CONTROLLER'S CORRECTNESS CONDITION
// ---------------------------------------------------------
// INDI commands an increment about the CURRENT operating point:
//
//     tau_cmd = tau_0 + J * ( nu - omega_dot_0 )
//
// where tau_0 is the torque the actuators were ACTUALLY producing at the instant
// omega_dot_0 was measured. Neither is available directly: omega_dot has to be
// filtered (it is a differentiated rate), and tau_0 has to be inferred from the
// previous command. The increment is only meaningful if the two carry the SAME
// delay -- otherwise the law subtracts a present measurement from a past command
// and the difference is a phase error rather than a disturbance.
//
// Sieberling, Chu & Mulder (2010) and Smeur, Chu & de Croon (2016) both make this
// the central implementation requirement: one filter design, applied to both
// paths, and the achievable bandwidth is then set by that filter rather than by
// the gains. So the filter pair lives in one place here, is constructed once from
// one cutoff, and the test asserts the property that matters -- that a constant
// input passes through both paths identically, so a steady state produces an
// increment of exactly zero rather than an offset.

#include <algorithm>
#include <cmath>
#include <complex>

#include <eigen3/Eigen/Eigen>

namespace px4_offboard {

// Second-order Butterworth low-pass in direct form I, plus a first-order option.
// order 0 (or a non-positive cutoff) is an exact pass-through, which is what
// makes an INDI/no-filter A/B possible against one binary -- and the test asserts
// it is bit-exact rather than merely close.
struct LowPass {
    void configure(double cutoff_hz, double sample_hz, int order) {
        order_ = (cutoff_hz > 0.0 && sample_hz > 0.0) ? std::clamp(order, 0, 2) : 0;
        if (order_ == 0) {
            return;
        }
        // Pre-warped bilinear transform, so the discrete cutoff lands on the
        // requested frequency rather than near it.
        const double k = std::tan(M_PI * cutoff_hz / sample_hz);
        if (order_ == 1) {
            const double norm = 1.0 / (1.0 + k);
            b0_ = k * norm;
            b1_ = b0_;
            b2_ = 0.0;
            a1_ = (k - 1.0) * norm;
            a2_ = 0.0;
        } else {
            const double kk = k * k;
            const double norm = 1.0 / (1.0 + M_SQRT2 * k + kk);
            b0_ = kk * norm;
            b1_ = 2.0 * b0_;
            b2_ = b0_;
            a1_ = 2.0 * (kk - 1.0) * norm;
            a2_ = (1.0 - M_SQRT2 * k + kk) * norm;
        }
    }

    // Prime every state with one value, so the filter starts settled on it
    // instead of ramping up from zero at engagement.
    void reset(double value) {
        x1_ = x2_ = y1_ = y2_ = value;
    }

    double apply(double x) {
        if (order_ == 0) {
            return x;
        }
        const double y = b0_ * x + b1_ * x1_ + b2_ * x2_ - a1_ * y1_ - a2_ * y2_;
        x2_ = x1_;
        x1_ = x;
        y2_ = y1_;
        y1_ = y;
        return y;
    }

    bool enabled() const { return order_ != 0; }

    // Phase lag [rad] at a frequency, from the coefficients themselves rather
    // than from the nominal design. Used only to report the delay the law is
    // operating with; an INDI loop's margin is set by it.
    double groupDelaySeconds(double sample_hz) const {
        if (order_ == 0 || sample_hz <= 0.0) {
            return 0.0;
        }
        // Low-frequency delay of the difference equation: -dPhase/dOmega at DC,
        // which for these forms is (a1 + 2*a2 + b1 + 2*b2) / sample_hz with the
        // sign convention above. Evaluated numerically to avoid sign slips.
        const double w = 2.0 * M_PI * 0.5 / sample_hz;  // 0.5 Hz probe
        const std::complex<double> z = std::exp(std::complex<double>(0.0, w));
        const std::complex<double> num = b0_ + b1_ / z + b2_ / (z * z);
        const std::complex<double> den = 1.0 + a1_ / z + a2_ / (z * z);
        const double phase = std::arg(num / den);
        return -phase / (2.0 * M_PI * 0.5);
    }

private:
    int order_ = 0;
    double b0_ = 1.0, b1_ = 0.0, b2_ = 0.0, a1_ = 0.0, a2_ = 0.0;
    double x1_ = 0.0, x2_ = 0.0, y1_ = 0.0, y2_ = 0.0;
};

// Three identical scalar low-passes, for a vector signal.
struct LowPass3 {
    void configure(double cutoff_hz, double sample_hz, int order) {
        for (auto &f : f_) {
            f.configure(cutoff_hz, sample_hz, order);
        }
    }
    void reset(const Eigen::Vector3d &value) {
        for (int i = 0; i < 3; ++i) {
            f_[i].reset(value(i));
        }
    }
    Eigen::Vector3d apply(const Eigen::Vector3d &x) {
        Eigen::Vector3d y;
        for (int i = 0; i < 3; ++i) {
            y(i) = f_[i].apply(x(i));
        }
        return y;
    }
    bool enabled() const { return f_[0].enabled(); }
    double groupDelaySeconds(double sample_hz) const { return f_[0].groupDelaySeconds(sample_hz); }

private:
    LowPass f_[3];
};

// First-order lag, used as the ACTUATOR model on the command path.
//
// The increment needs the torque the actuators were producing, not the torque
// they were asked for. Where the actuator is slow compared with the sync filter,
// using the raw command over-states what was delivered and the law commands a
// second increment for a response still on its way -- which is the mechanism
// Smeur (2016) identifies behind INDI's characteristic oscillation. Passing the
// command through the actuator's own lag first removes it.
//
// tau <= 0 disables it, and then this is an exact pass-through.
struct ActuatorLag3 {
    void configure(double time_constant_s, double dt) {
        alpha_ = (time_constant_s > 0.0 && dt > 0.0) ? dt / (time_constant_s + dt) : 1.0;
    }
    void reset(const Eigen::Vector3d &value) { state_ = value; }
    Eigen::Vector3d apply(const Eigen::Vector3d &x) {
        state_ += alpha_ * (x - state_);
        return state_;
    }
    bool enabled() const { return alpha_ < 1.0; }

private:
    double alpha_ = 1.0;
    Eigen::Vector3d state_ = Eigen::Vector3d::Zero();
};

}  // namespace px4_offboard

#endif  // TILTROTOR_STSMC_LANDING_INDI_FILTERS_H
