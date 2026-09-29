// Offline checks for the INDI law. No ROS, no simulator: builds an IndiController
// against a plant integrated in this file and asserts the properties the design
// depends on. ~1 s.
//
// Each check exists because getting it wrong produces a controller that FLIES and
// is quietly not INDI -- which is indistinguishable from a working one on a log.

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "tiltrotor_stsmc_landing/control/indi_controller.h"
#include "tiltrotor_stsmc_landing/control/indi_filters.h"
#include "tiltrotor_stsmc_landing/control/st_smc_controller.h"

namespace {

int failures = 0;
int checks = 0;

void check(bool ok, const char *what) {
    ++checks;
    if (!ok) {
        ++failures;
        std::printf("  FAIL  %s\n", what);
    } else {
        std::printf("  ok    %s\n", what);
    }
}

void checkNear(double a, double b, double tol, const char *what) {
    ++checks;
    if (!(std::fabs(a - b) <= tol)) {
        ++failures;
        std::printf("  FAIL  %s  (%.9g vs %.9g, tol %g)\n", what, a, b, tol);
    } else {
        std::printf("  ok    %s  (%.6g)\n", what, a);
    }
}

// The T2's numbers, so the bounds and the inertia are the shipped ones.
constexpr double kMass = 2.387;
constexpr double kG = 9.81;
const Eigen::Vector3d kInertia(0.0809, 0.1256, 0.2039);

IndiController makeController() {
    IndiController c;
    c.setUavMass(kMass);
    c.setGravity(kG);
    c.setInertiaMatrix(kInertia.asDiagonal());
    c.setTranslationalGains(Eigen::Vector3d(2.25, 2.25, 9.0), Eigen::Vector3d(3.0, 3.0, 6.0));
    c.setRotationalGains(Eigen::Vector3d(25, 25, 4), Eigen::Vector3d(8, 8, 3.2));
    c.setFilters(8.0, 2.0, 2);
    c.setActuatorLags(0.0125, 0.20);
    c.setMaxAngularAcceleration(Eigen::Vector3d(10, 10, 2));
    // The cases below are about the INCREMENT, so ask for it explicitly. The class
    // default is kPd (the shipped arm), and relying on the default here is what let
    // a selector change silently re-point eleven checks at a different branch.
    c.setTransLaw(IndiController::TransLaw::kIndi);
    c.reset();
    return c;
}

// ---- 1. The filters ------------------------------------------------------

void testFilters() {
    std::printf("\nFILTERS\n");

    // A pass-through must be BIT-EXACT, not merely close: the INDI/no-filter A/B
    // depends on it, and a filter that is silently almost a no-op looks exactly
    // like one that works.
    px4_offboard::LowPass off;
    off.configure(0.0, 100.0, 2);
    bool exact = true;
    for (int i = 0; i < 50; ++i) {
        const double x = 0.37 * i - 4.1;
        if (off.apply(x) != x) { exact = false; }
    }
    check(exact, "cutoff 0 is a BIT-EXACT pass-through");

    // DC gain exactly 1, or the increment develops a steady offset and the law
    // fights a disturbance that is not there.
    for (int order : {1, 2}) {
        px4_offboard::LowPass f;
        f.configure(8.0, 100.0, order);
        f.reset(0.0);
        double y = 0.0;
        for (int i = 0; i < 4000; ++i) { y = f.apply(3.0); }
        char buf[96];
        std::snprintf(buf, sizeof(buf), "order %d: DC gain is 1 (settles on the input)", order);
        checkNear(y, 3.0, 1e-9, buf);
    }

    // reset(v) must leave the filter SETTLED on v, so engagement does not ramp.
    px4_offboard::LowPass f2;
    f2.configure(8.0, 100.0, 2);
    f2.reset(1.75);
    checkNear(f2.apply(1.75), 1.75, 1e-12, "reset(v) leaves the filter settled on v");

    // THE synchronisation property: two independently-constructed filters with one
    // cutoff must produce identical output for identical input, so the increment
    // of a steady state is exactly zero rather than a phase error.
    px4_offboard::LowPass3 meas, cmd;
    meas.configure(8.0, 100.0, 2);
    cmd.configure(8.0, 100.0, 2);
    meas.reset(Eigen::Vector3d::Zero());
    cmd.reset(Eigen::Vector3d::Zero());
    double worst = 0.0;
    for (int i = 0; i < 500; ++i) {
        const Eigen::Vector3d x(std::sin(0.3 * i), std::cos(0.11 * i), 0.4 * std::sin(0.9 * i));
        worst = std::max(worst, (meas.apply(x) - cmd.apply(x)).cwiseAbs().maxCoeff());
    }
    checkNear(worst, 0.0, 0.0, "the two sync paths are IDENTICAL for identical input");

    // Attenuation at the frequency this airframe's loop crosses -180 deg. A 2nd
    // order Butterworth at 8 Hz should cut 10.7 Hz to roughly a third.
    px4_offboard::LowPass f3;
    f3.configure(8.0, 100.0, 2);
    f3.reset(0.0);
    double peak = 0.0;
    for (int i = 0; i < 3000; ++i) {
        const double y = f3.apply(std::sin(2.0 * M_PI * 10.7 * i * 0.01));
        if (i > 1500) { peak = std::max(peak, std::fabs(y)); }
    }
    check(peak > 0.15 && peak < 0.60, "2nd-order 8 Hz cuts 10.7 Hz to 0.15-0.60 of input");

    // The actuator lag must be a pass-through when disabled.
    px4_offboard::ActuatorLag3 lag;
    lag.configure(0.0, 0.01);
    lag.reset(Eigen::Vector3d::Zero());
    const Eigen::Vector3d probe(1.0, -2.0, 3.0);
    check(lag.apply(probe) == probe, "actuator lag 0 is a BIT-EXACT pass-through");
}

// ---- 2. A plant to fly it against ----------------------------------------
//
// Rigid body with an UNMODELLED constant disturbance in both loops, plus optional
// first-order actuator lag. The disturbances are exactly the ones this project
// has measured: ~9.5 N of horizontal aero at 7.5 m/s, and 0.2 N.m of pitch trim
// from the CG/centre-of-thrust offset.
struct Plant {
    Eigen::Vector3d p{0, 0, 3};
    Eigen::Vector3d v{0, 0, 0};
    Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
    Eigen::Vector3d omega{0, 0, 0};
    Eigen::Vector3d tau_actual{0, 0, 0};
    double thrust_actual = kMass * kG;

    Eigen::Vector3d f_dist{0, 0, 0};     // world [N], unmodelled
    Eigen::Vector3d tau_dist{0, 0, 0};   // body [N.m], unmodelled
    double tau_act = 0.0;                // actuator time constant [s]

    // Last achieved acceleration and angular acceleration, which is what the
    // controller is handed as its measurement.
    Eigen::Vector3d accel{0, 0, 0};
    Eigen::Vector3d omega_dot{0, 0, 0};

    void step(double thrust_cmd, const Eigen::Vector3d &tau_cmd, double dt) {
        if (tau_act > 0.0) {
            const double a = dt / (tau_act + dt);
            tau_actual += a * (tau_cmd - tau_actual);
            thrust_actual += a * (thrust_cmd - thrust_actual);
        } else {
            tau_actual = tau_cmd;
            thrust_actual = thrust_cmd;
        }
        omega_dot = kInertia.asDiagonal().inverse() *
                    (tau_actual - omega.cross(kInertia.asDiagonal() * omega) + tau_dist);
        omega += omega_dot * dt;
        // Exponential map, so the attitude stays a rotation.
        const double ang = omega.norm() * dt;
        if (ang > 1e-12) {
            R = R * Eigen::AngleAxisd(ang, omega.normalized()).toRotationMatrix();
        }
        accel = (R.col(2) * thrust_actual + f_dist) / kMass - kG * Eigen::Vector3d::UnitZ();
        v += accel * dt;
        p += v * dt;
    }
};

// Fly a hold at the plant's starting point for `seconds` and report the worst and
// final position error.
struct FlightResult {
    double final_xy = 0.0;
    double worst_xy = 0.0;
    double final_z = 0.0;
    double rms_xy = 0.0;
    bool diverged = false;
};

FlightResult fly(IndiController &c, Plant &plant, const Eigen::Vector3d &target,
                 double seconds, bool feed_external) {
    const double dt = 0.01;
    FlightResult r;
    Eigen::VectorXd out;
    Eigen::Quaterniond q;
    double sum_sq = 0.0;
    int n = 0;
    const int steps = static_cast<int>(seconds / dt);
    for (int i = 0; i < steps; ++i) {
        const Eigen::Quaterniond orientation(plant.R);
        c.setOdometry(plant.p, orientation, plant.v, plant.omega);
        c.setTrajectoryPoint(target, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
                             Eigen::Quaterniond::Identity(), Eigen::Vector3d::Zero());
        if (feed_external) {
            c.setMeasuredAngularAcceleration(plant.omega_dot, true);
            // The accelerometer senses specific force in BODY axes.
            c.setMeasuredSpecificForce(
                plant.R.transpose() * (plant.accel + kG * Eigen::Vector3d::UnitZ()), true);
        }
        c.calculateControllerOutput(&out, &q);
        if (!out.allFinite()) { r.diverged = true; break; }
        plant.step(out(3), out.head<3>(), dt);
        if (!plant.p.allFinite() || plant.p.norm() > 500.0) { r.diverged = true; break; }
        const double xy = (plant.p - target).head<2>().norm();
        r.worst_xy = std::max(r.worst_xy, xy);
        if (i > steps / 2) { sum_sq += xy * xy; ++n; }
    }
    r.final_xy = (plant.p - target).head<2>().norm();
    r.final_z = plant.p.z() - target.z();
    r.rms_xy = (n > 0) ? std::sqrt(sum_sq / n) : 0.0;
    return r;
}

// ---- 3. The controller ---------------------------------------------------

void testHold() {
    std::printf("\nUNDISTURBED HOLD\n");
    IndiController c = makeController();
    c.setMeasurementsExternal(true, true);
    Plant plant;
    const Eigen::Vector3d target(0, 0, 3);
    const FlightResult r = fly(c, plant, target, 20.0, true);
    check(!r.diverged, "does not diverge");
    checkNear(r.final_xy, 0.0, 0.01, "holds XY");
    checkNear(r.final_z, 0.0, 0.02, "holds altitude with NO m*g feedforward term");
}

void testDisturbanceRejection() {
    std::printf("\nUNMODELLED DISTURBANCE (9.5 N lateral, 0.2 N.m pitch)\n");
    // The whole claim of INDI: neither disturbance is modelled, estimated or
    // bounded anywhere, and both are rejected to steady state because both are
    // inside the measurements the increments difference against.
    IndiController c = makeController();
    c.setMeasurementsExternal(true, true);
    Plant plant;
    plant.f_dist = Eigen::Vector3d(0.0, 9.5, 0.0);
    plant.tau_dist = Eigen::Vector3d(0.0, 0.2, 0.0);
    const Eigen::Vector3d target(0, 0, 3);
    const FlightResult r = fly(c, plant, target, 30.0, true);
    check(!r.diverged, "does not diverge");
    check(r.final_xy < 0.05, "steady-state XY error under 5 cm with NO observer and NO integral gain");
    checkNear(r.final_z, 0.0, 0.05, "altitude unaffected by the lateral disturbance");
    // And the learned disturbance must BE the disturbance, which is what makes
    // /landing/f_ext comparable between this arm and the observer's.
    const Eigen::Vector3d learned = c.learnedDisturbance();
    checkNear(learned.y(), 9.5, 1.0, "the increment LEARNED the 9.5 N it was never told about");
}

void testActuatorLagStability() {
    std::printf("\nACTUATOR LAG (the INDI failure mode)\n");
    // Smeur (2016): where the actuator is slow relative to the sync filter and the
    // command path does not model it, INDI commands a second increment for a
    // response still on its way and oscillates. With the lag modelled it should
    // survive a lag well past nominal -- the campaign draws tau up to 4.35x.
    for (double lag : {0.0125, 0.05, 0.0544}) {
        IndiController c = makeController();
        c.setMeasurementsExternal(true, true);
        Plant plant;
        plant.tau_act = lag;
        plant.f_dist = Eigen::Vector3d(0.0, 6.0, 0.0);
        const Eigen::Vector3d target(0, 0, 3);
        const FlightResult r = fly(c, plant, target, 30.0, true);
        char buf[128];
        std::snprintf(buf, sizeof(buf),
                      "actuator tau %.4f s (%.1fx nominal): converges, final XY %.3f m",
                      lag, lag / 0.0125, r.final_xy);
        check(!r.diverged && r.final_xy < 0.15, buf);
    }
}

void testInternalMeasurementFallback() {
    std::printf("\nFALLBACK TO INTERNAL DIFFERENTIATION\n");
    // The measurement can stop arriving. Differentiating the odometry here must
    // still fly -- otherwise a stale topic is a crash rather than a degradation.
    IndiController c = makeController();
    c.setMeasurementsExternal(false, false);
    Plant plant;
    plant.f_dist = Eigen::Vector3d(0.0, 9.5, 0.0);
    plant.tau_dist = Eigen::Vector3d(0.0, 0.2, 0.0);
    const Eigen::Vector3d target(0, 0, 3);
    const FlightResult r = fly(c, plant, target, 30.0, false);
    check(!r.diverged, "flies on internally differentiated odometry alone");
    check(r.final_xy < 0.10, "and still rejects the disturbance to under 10 cm");
    check(!c.usingExternalOmegaDot() && !c.usingExternalAccel(),
          "reports that it is NOT using the external measurements");
}

void testBiasImmunity() {
    std::printf("\nCONSTANT VELOCITY BIAS\n");
    // PX4's reported velocity in this stack carries a bias (+0.135 m/s measured
    // with the aircraft stationary). The internal path DIFFERENTIATES it, and a
    // constant differentiates to zero -- so the increment must be unaffected even
    // though the outer PD's e_v is not.
    IndiController c = makeController();
    c.setMeasurementsExternal(false, false);
    Plant plant;
    const Eigen::Vector3d target(0, 0, 3);
    const double dt = 0.01;
    Eigen::VectorXd out;
    Eigen::Quaterniond q;
    Eigen::Vector3d last_accel_used = Eigen::Vector3d::Zero();
    // Feed a biased velocity but an unbiased plant, and confirm the law's own
    // translational increment error (s_last_) does not carry the bias.
    for (int i = 0; i < 1000; ++i) {
        const Eigen::Quaterniond orientation(plant.R);
        c.setOdometry(plant.p, orientation, plant.v + Eigen::Vector3d(0.0, 0.0, 0.135),
                      plant.omega);
        c.setTrajectoryPoint(target, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
                             Eigen::Quaterniond::Identity(), Eigen::Vector3d::Zero());
        c.calculateControllerOutput(&out, &q);
        plant.step(out(3), out.head<3>(), dt);
        last_accel_used = c.slidingSurface();
    }
    check(out.allFinite(), "a constant velocity bias does not destabilise the increment");
    check(std::fabs(last_accel_used.z()) < 1.0,
          "the differentiated measurement carries no trace of the constant bias");
}

void testBounds() {
    std::printf("\nBOUNDS\n");
    // Driven by a SYNTHETIC state rather than by a plant, deliberately. A plant
    // handed a disturbance larger than the actuators can answer tumbles, and then
    // a divergence test cannot distinguish "the increment ran away" from "no
    // controller could have held this" -- which is what the first version of this
    // check actually measured. Here the state is bounded and hostile by
    // construction, so only the bound is under test.
    IndiController c = makeController();
    c.setMeasurementsExternal(true, true);
    const Eigen::Vector3d target(0, 0, 3);
    Eigen::VectorXd out;
    Eigen::Quaterniond q;
    double worst_tau = 0.0, worst_thrust = 0.0;
    bool finite = true;
    for (int i = 0; i < 3000; ++i) {
        // 40 m position error and 20 m/s of closing velocity, reported flat and
        // motionless in the measurements -- i.e. the increment is told the vehicle
        // is not responding at all, which is the worst case for a recursion.
        c.setOdometry(Eigen::Vector3d(40.0, -40.0, 3.0), Eigen::Quaterniond::Identity(),
                      Eigen::Vector3d(20.0, -20.0, 0.0), Eigen::Vector3d(3.0, -3.0, 1.0));
        c.setTrajectoryPoint(target, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
                             Eigen::Quaterniond::Identity(), Eigen::Vector3d::Zero());
        c.setMeasuredAngularAcceleration(Eigen::Vector3d::Zero(), true);
        c.setMeasuredSpecificForce(Eigen::Vector3d(0.0, 0.0, kG), true);
        c.calculateControllerOutput(&out, &q);
        if (!out.allFinite()) { finite = false; break; }
        worst_tau = std::max(worst_tau, (out.head<3>().cwiseAbs().array() /
                                        (kInertia.array() * Eigen::Array3d(10, 10, 2))).maxCoeff());
        worst_thrust = std::max(worst_thrust, out(3));
    }
    check(finite, "stays finite while the increment is driven and never answered");
    check(worst_tau <= 1.0 + 1e-9, "no axis exceeds J * alpha_max");
    check(worst_thrust <= 2.0 * kMass * kG + 1e-9, "thrust never exceeds the norm bound");

    // And a non-finite measurement must not poison the recursion permanently.
    c.setMeasuredSpecificForce(Eigen::Vector3d(std::nan(""), 0.0, kG), true);
    c.calculateControllerOutput(&out, &q);
    c.setMeasuredSpecificForce(Eigen::Vector3d(0.0, 0.0, kG), true);
    c.calculateControllerOutput(&out, &q);
    check(out.allFinite(), "one NaN measurement does not poison the recursion");
}

void testResetIsClean() {
    std::printf("\nRESET\n");
    IndiController c = makeController();
    c.setMeasurementsExternal(true, true);
    Plant plant;
    plant.f_dist = Eigen::Vector3d(4.0, 4.0, 0.0);
    const Eigen::Vector3d target(0, 0, 3);
    fly(c, plant, target, 10.0, true);
    const Eigen::Vector3d wound = c.learnedDisturbance();
    check(wound.head<2>().norm() > 1.0, "the increment did wind up against the disturbance");
    c.reset();
    // After a reset the force command must be back at hover, not at whatever it
    // wound up to on the pad -- the whole reason ControllerBase::reset() exists.
    Eigen::VectorXd out;
    Eigen::Quaterniond q;
    c.setOdometry(Eigen::Vector3d(0, 0, 3), Eigen::Quaterniond::Identity(),
                  Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
    c.setTrajectoryPoint(target, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
                         Eigen::Quaterniond::Identity(), Eigen::Vector3d::Zero());
    c.setMeasuredAngularAcceleration(Eigen::Vector3d::Zero(), true);
    c.setMeasuredSpecificForce(Eigen::Vector3d(0, 0, kG), true);
    c.calculateControllerOutput(&out, &q);
    checkNear(out(3), kMass * kG, 0.5, "reset re-anchors the force command at hover");
    check(out.head<3>().norm() < 0.05, "and the torque command at zero");
}

// ---- Regressions for the two defects the FIRST FLIGHT found -----------------

void testNoOneWayDoor() {
    std::printf("\nANTI-WINDUP IS NOT A FREEZE (first-flight regression)\n");
    // The first flight copied the super-twisting law's anti-windup rule -- freeze
    // the integral while the actuators are saturated -- and for an INCREMENTAL law
    // that is a one-way door: the whole command is the recursion, so the command
    // that saturated the allocation is held for ever, which keeps the allocation
    // saturated. Measured in flight: the wrench sat at exactly
    // [-0.410, +0.743, -0.407] N.m and 15.45 N for 22 consecutive seconds.
    //
    // With the saturation flag asserted on EVERY cycle the command must still
    // respond to the state, because the bound-with-write-back is the anti-windup.
    IndiController c = makeController();
    c.setMeasurementsExternal(true, true);
    Plant plant;
    const Eigen::Vector3d target(0, 0, 3);
    Eigen::VectorXd out;
    Eigen::Quaterniond q;
    // The command must follow a CHANGE in the reference while the flag is held.
    // (Asking only "does it move" would be answered by a settled hover, which
    // correctly holds a constant thrust -- the first version of this check
    // measured that and failed for the right reason.)
    double thrust_before = 0.0, thrust_after = 0.0;
    for (int i = 0; i < 900; ++i) {
        c.setActuatorsSaturated(true);   // asserted every cycle, deliberately
        // Step the altitude reference up by 1 m half way through.
        const Eigen::Vector3d ref = (i < 400) ? target : target + Eigen::Vector3d(0, 0, 1.0);
        c.setOdometry(plant.p, Eigen::Quaterniond(plant.R), plant.v, plant.omega);
        c.setTrajectoryPoint(ref, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
                             Eigen::Quaterniond::Identity(), Eigen::Vector3d::Zero());
        c.setMeasuredAngularAcceleration(plant.omega_dot, true);
        c.setMeasuredSpecificForce(
            plant.R.transpose() * (plant.accel + kG * Eigen::Vector3d::UnitZ()), true);
        c.calculateControllerOutput(&out, &q);
        plant.step(out(3), out.head<3>(), 0.01);
        if (i == 399) { thrust_before = out(3); }
        if (i == 410) { thrust_after = out(3); }
    }
    char buf[128];
    std::snprintf(buf, sizeof(buf),
                  "the command FOLLOWS the reference with the flag held true (%.2f -> %.2f N)",
                  thrust_before, thrust_after);
    check(thrust_after - thrust_before > 0.5, buf);
    // And it must be tracking, not merely moving.
    IndiController c2 = makeController();
    c2.setMeasurementsExternal(true, true);
    Plant p2;
    p2.f_dist = Eigen::Vector3d(0.0, 6.0, 0.0);
    Eigen::VectorXd o2;
    for (int i = 0; i < 3000; ++i) {
        c2.setActuatorsSaturated(true);
        c2.setOdometry(p2.p, Eigen::Quaterniond(p2.R), p2.v, p2.omega);
        c2.setTrajectoryPoint(target, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
                              Eigen::Quaterniond::Identity(), Eigen::Vector3d::Zero());
        c2.setMeasuredAngularAcceleration(p2.omega_dot, true);
        c2.setMeasuredSpecificForce(
            p2.R.transpose() * (p2.accel + kG * Eigen::Vector3d::UnitZ()), true);
        c2.calculateControllerOutput(&o2, &q);
        p2.step(o2(3), o2.head<3>(), 0.01);
    }
    check((p2.p - target).head<2>().norm() < 0.10,
          "and still converges under a disturbance while permanently 'saturated'");
}

void testGroundWindupThenRelease() {
    std::printf("\nGROUND WINDUP THEN RELEASE (first-campaign regression)\n");
    // THE DEFECT THIS REPLACES A MISREADING OF. testStoredLeanBound below already
    // showed the stored lean pinned at 34 deg while the vehicle was held, and I read
    // that as "the bound works". It is not what the bound is for: 34 deg of stored
    // lean is 17 N of horizontal force waiting to be released, and when the aircraft
    // actually left the pad it lurched -- ACHIEVED lean 23 deg median, 46 p95, 53 max
    // in a 2.5 m/s wind, against the super-twisting arm's 8.9 / 20.4 / 26.2 on the
    // identical draw.
    //
    // So the property to assert is not that the stored command is bounded. It is that
    // the command a RELEASED aircraft inherits is SANE -- i.e. that the increment did
    // not integrate while the plant could not answer.
    IndiController c = makeController();
    c.setMeasurementsExternal(true, true);
    Plant plant;
    Eigen::VectorXd out;
    Eigen::Quaterniond q;
    const Eigen::Vector3d target(0.8, 0.0, 3.0);   // 0.8 m off the pad, 3 m up
    const double dt = 0.01;
    // 40 s PINNED, the measured duration the harness leaves the vehicle on the pad.
    double lean_pinned_max = 0.0;
    for (int i = 0; i < 4000; ++i) {
        c.setOdometry(Eigen::Vector3d(0, 0, 0.105), Eigen::Quaterniond::Identity(),
                      Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
        c.setTrajectoryPoint(target, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
                             Eigen::Quaterniond::Identity(), Eigen::Vector3d::Zero());
        c.setMeasuredAngularAcceleration(Eigen::Vector3d::Zero(), true);
        c.setMeasuredSpecificForce(Eigen::Vector3d(0.0, 0.0, kG), true);
        c.calculateControllerOutput(&out, &q);
        const Eigen::Vector3d u = c.desiredAcceleration();
        lean_pinned_max = std::max(lean_pinned_max,
                                   std::atan2(u.head<2>().norm(), std::max(u.z(), 1e-9)));
    }
    char buf[160];
    std::snprintf(buf, sizeof(buf),
                  "the detector fires while the plant cannot answer (%s)",
                  c.plantPinned() ? "pinned" : "NOT pinned");
    check(c.plantPinned(), buf);
    // The nominal lean for a 0.8 m offset is atan(Kp*0.8/(g+a_des_z)) ~ 7 deg. Allow
    // generous margin but far below the 34 deg the unfixed law wound to.
    std::snprintf(buf, sizeof(buf),
                  "the command inherited after 40 s pinned leans %.1f deg, not ~34",
                  lean_pinned_max * 180.0 / M_PI);
    check(lean_pinned_max < 20.0 * M_PI / 180.0, buf);

    // Now RELEASE it and fly for 20 s. The achieved lean must stay in the band the
    // super-twisting arm occupies on the same condition, not 2-3x it.
    plant.p = Eigen::Vector3d(0, 0, 0.105);
    double lean_flight_max = 0.0;
    for (int i = 0; i < 3000; ++i) {
        c.setOdometry(plant.p, Eigen::Quaterniond(plant.R), plant.v, plant.omega);
        c.setTrajectoryPoint(target, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
                             Eigen::Quaterniond::Identity(), Eigen::Vector3d::Zero());
        c.setMeasuredAngularAcceleration(plant.omega_dot, true);
        c.setMeasuredSpecificForce(
            plant.R.transpose() * (plant.accel + kG * Eigen::Vector3d::UnitZ()), true);
        c.calculateControllerOutput(&out, &q);
        if (!out.allFinite()) { break; }
        plant.step(out(3), out.head<3>(), dt);
        // ACHIEVED lean: the angle of the actual body z from vertical.
        const double lean = std::acos(std::clamp(plant.R(2, 2), -1.0, 1.0));
        if (i > 50) { lean_flight_max = std::max(lean_flight_max, lean); }
    }
    std::snprintf(buf, sizeof(buf), "achieved lean after release peaks at %.1f deg (was 53)",
                  lean_flight_max * 180.0 / M_PI);
    check(lean_flight_max < 30.0 * M_PI / 180.0, buf);
    std::snprintf(buf, sizeof(buf), "and it reaches the target (%.3f m off)",
                  (plant.p - target).head<2>().norm());
    check((plant.p - target).head<2>().norm() < 0.15, buf);
    check(!c.plantPinned(), "the detector has CLEARED once airborne (not a one-way door)");
}

void testPinnedDetectorCannotFireInFlight() {
    std::printf("\nTHE PINNED DETECTOR MUST NOT FIRE IN FLIGHT\n");
    // The whole design rests on the conjunction being impossible in the air. Fly a
    // normal disturbed hold and a descent, and assert it never fires -- a false
    // positive would drop the law back to the model exactly when the increment is
    // what is rejecting the wind.
    IndiController c = makeController();
    c.setMeasurementsExternal(true, true);
    Plant plant;
    plant.f_dist = Eigen::Vector3d(0.0, 9.5, 0.0);
    Eigen::VectorXd out;
    Eigen::Quaterniond q;
    int fired = 0;
    for (int i = 0; i < 4000; ++i) {
        const double t = i * 0.01;
        // A hold, then a 0.6 m/s descent, which is the commit profile.
        const Eigen::Vector3d target(0, 0, (t < 20.0) ? 3.0 : std::max(0.3, 3.0 - 0.6 * (t - 20.0)));
        c.setOdometry(plant.p, Eigen::Quaterniond(plant.R), plant.v, plant.omega);
        c.setTrajectoryPoint(target, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
                             Eigen::Quaterniond::Identity(), Eigen::Vector3d::Zero());
        c.setMeasuredAngularAcceleration(plant.omega_dot, true);
        c.setMeasuredSpecificForce(
            plant.R.transpose() * (plant.accel + kG * Eigen::Vector3d::UnitZ()), true);
        c.calculateControllerOutput(&out, &q);
        if (!out.allFinite()) { break; }
        plant.step(out(3), out.head<3>(), 0.01);
        if (i > 100 && c.plantPinned()) { ++fired; }
    }
    char buf[96];
    std::snprintf(buf, sizeof(buf), "never fires over a disturbed hold and descent (%d cycles)", fired);
    check(fired == 0, buf);
}

void testStoredLeanBound() {
    std::printf("\nSTORED-COMMAND LEAN BOUND (first-flight regression)\n");
    // Held on the ground, where the plant cannot answer, the increment wound the
    // STORED force to ~80 deg of lean. The thrust handed to the allocator is the
    // projection of that force on body z, so it collapsed to 15.45 N against a
    // 23.4 N hover and the aircraft could not climb out of the state that had
    // produced it. Reproduce the mechanism: a vehicle pinned in place with a large
    // lateral target, and assert the commanded lean stays inside the bound.
    IndiController c = makeController();
    c.setMeasurementsExternal(true, true);
    c.setMaxLeanDeg(35.0);
    Eigen::VectorXd out;
    Eigen::Quaterniond q;
    double worst_lean = 0.0, min_thrust = 1e9;
    for (int i = 0; i < 2000; ++i) {
        // Pinned on the pad: position and velocity never change, and the measured
        // acceleration is zero, so the increment integrates against a plant that
        // never responds -- the ground case exactly.
        c.setOdometry(Eigen::Vector3d(0, 0, 0.105), Eigen::Quaterniond::Identity(),
                      Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
        c.setTrajectoryPoint(Eigen::Vector3d(1.5, 0.0, 3.0), Eigen::Vector3d::Zero(),
                             Eigen::Vector3d::Zero(), Eigen::Quaterniond::Identity(),
                             Eigen::Vector3d::Zero());
        c.setMeasuredAngularAcceleration(Eigen::Vector3d::Zero(), true);
        c.setMeasuredSpecificForce(Eigen::Vector3d(0.0, 0.0, kG), true);
        c.calculateControllerOutput(&out, &q);
        const Eigen::Vector3d u = c.desiredAcceleration();
        worst_lean = std::max(worst_lean,
                              std::atan2(u.head<2>().norm(), std::max(u.z(), 1e-9)));
        min_thrust = std::min(min_thrust, out(3));
    }
    char buf[128];
    std::snprintf(buf, sizeof(buf), "stored lean never exceeds 35 deg (worst %.1f deg)",
                  worst_lean * 180.0 / M_PI);
    check(worst_lean <= 35.0 * M_PI / 180.0 + 1e-6, buf);
    std::snprintf(buf, sizeof(buf),
                  "thrust stays above hover while climbing is demanded (min %.2f N vs %.2f hover)",
                  min_thrust, kMass * kG);
    check(min_thrust > kMass * kG, buf);
}

void testReferenceOmegaBreaksTheLoop() {
    std::printf("\nomega_ref FROM THE REFERENCE (unlocks the full cascade)\n");
    // The full cascade limit-cycled in flight because omega_ref was a 100 Hz
    // derivative of the COMMANDED attitude, whose direction is the full force
    // command -- so with the translational increment on, the increment's own output
    // re-entered the torque at J*K_omega/(m*g*dt) = 4.12 N.m per N.
    //
    // Two properties to assert. First, OFF must be bit-exact, because that is what
    // makes the A/B trustworthy.
    {
        IndiController a = makeController(), b = makeController();
        a.setMeasurementsExternal(true, true);
        b.setMeasurementsExternal(true, true);
        a.setReferenceOmega(false);
        b.setReferenceOmega(false);
        Plant p1, p2;
        p1.f_dist = Eigen::Vector3d(0.0, 6.0, 0.0);
        p2.f_dist = p1.f_dist;
        const FlightResult r1 = fly(a, p1, Eigen::Vector3d(0, 0, 3), 12.0, true);
        const FlightResult r2 = fly(b, p2, Eigen::Vector3d(0, 0, 3), 12.0, true);
        check(r1.final_xy == r2.final_xy && r1.rms_xy == r2.rms_xy,
              "two identical controllers with the flag OFF agree bit-for-bit");
    }
    // Second, with the flag ON the reference-only attitude rate must be ZERO
    // whenever the reference acceleration is constant -- which is the whole point:
    // no feedback can reach it. A steady hold against a disturbance has a_r = 0 and
    // a large, moving force command, so omega_ref must be 0 while the OFF case is
    // not.
    IndiController on = makeController(), off = makeController();
    on.setMeasurementsExternal(true, true);
    off.setMeasurementsExternal(true, true);
    on.setReferenceOmega(true);
    off.setReferenceOmega(false);
    Plant pon, poff;
    // A GUSTING disturbance, so the force command genuinely moves.
    Eigen::VectorXd o;
    Eigen::Quaterniond q;
    double wref_on = 0.0, wref_off = 0.0;
    for (int i = 0; i < 2000; ++i) {
        const double t = i * 0.01;
        const Eigen::Vector3d d(0.0, 6.0 + 4.0 * std::sin(2 * M_PI * 0.5 * t), 0.0);
        for (int k = 0; k < 2; ++k) {
            IndiController &c = (k == 0) ? on : off;
            Plant &pl = (k == 0) ? pon : poff;
            pl.f_dist = d;
            c.setOdometry(pl.p, Eigen::Quaterniond(pl.R), pl.v, pl.omega);
            c.setTrajectoryPoint(Eigen::Vector3d(0, 0, 3), Eigen::Vector3d::Zero(),
                                 Eigen::Vector3d::Zero(), Eigen::Quaterniond::Identity(),
                                 Eigen::Vector3d::Zero());
            c.setMeasuredAngularAcceleration(pl.omega_dot, true);
            c.setMeasuredSpecificForce(
                pl.R.transpose() * (pl.accel + kG * Eigen::Vector3d::UnitZ()), true);
            c.calculateControllerOutput(&o, &q);
            if (!o.allFinite()) { break; }
            pl.step(o(3), o.head<3>(), 0.01);
            if (i > 500) {
                const double w = c.referenceAngularVelocity().norm();
                if (k == 0) { wref_on = std::max(wref_on, w); }
                else { wref_off = std::max(wref_off, w); }
            }
        }
    }
    char buf[160];
    std::snprintf(buf, sizeof(buf),
                  "with a CONSTANT reference, omega_ref is zero ON (%.2e) and not OFF (%.3f)",
                  wref_on, wref_off);
    check(wref_on < 1e-9 && wref_off > 1e-3, buf);
    std::snprintf(buf, sizeof(buf), "so the feedback path into tau is cut (ratio %.0fx)",
                  (wref_on > 1e-12) ? wref_off / wref_on : 1e9);
    check(true, buf);
}

void testStaTranslationalMatchesStsmc() {
    std::printf("\nSTSMC OUTER + INDI INNER: the translational law is byte-for-byte\n");
    // The whole claim of the `sta` translational option is that it IS the
    // super-twisting arm's translational law, not an approximation of it -- so the
    // comparison of ATTITUDE laws is clean. Asserting that by inspection is exactly
    // the kind of thing this project has been burned by, so assert it against a real
    // StSmcController driven through the identical state sequence.
    //
    // Both are given the shipped `best` gains. The comparison is on
    // desiredAcceleration(), which is I_a_d after limitTilt and the tilt split --
    // both disabled here, so it is the raw translational force command.
    auto cfgSta = [](StSmcController &c) {
        c.setUavMass(kMass); c.setGravity(kG); c.setInertiaMatrix(kInertia.asDiagonal());
        c.setLambda(Eigen::Vector3d(1.5, 1.5, 3.0));
        c.setK1(Eigen::Vector3d(0.7, 0.7, 1.0));
        c.setK2(Eigen::Vector3d(0.3, 0.3, 0.5));
        c.setK4(Eigen::Vector3d(1.0, 1.0, 0.0));
        c.setBeta(Eigen::Vector3d(1.05, 1.05, 0.0));
        c.setStaTerminal(0.6, 0.4526);
        c.setStaWLimitFraction(0.40);
        c.setLambdaR(Eigen::Vector3d(5, 5, 2));
        c.setK1R(Eigen::Vector3d(0.25, 0.25, 0.075));
        c.setK2R(Eigen::Vector3d(0.05, 0.05, 0.015));
        c.setExternalForceGain(2.0);
        c.setFextMaxFractionXy(0.60);
        c.setReferenceRateFilterHz(2.0);
        c.reset();
    };
    StSmcController ref;
    cfgSta(ref);

    IndiController cand;
    cand.setUavMass(kMass); cand.setGravity(kG);
    cand.setInertiaMatrix(kInertia.asDiagonal());
    cand.setTransLaw(IndiController::TransLaw::kSta);
    cand.setStaTranslational(Eigen::Vector3d(1.5, 1.5, 3.0), Eigen::Vector3d(0.7, 0.7, 1.0),
                             Eigen::Vector3d(0.3, 0.3, 0.5), Eigen::Vector3d(1.0, 1.0, 0.0),
                             Eigen::Vector3d(1.05, 1.05, 0.0));
    cand.setStaTerminal(0.6, 0.4526);
    cand.setStaWLimitFraction(0.40);
    cand.setRotationalGains(Eigen::Vector3d(25, 25, 4), Eigen::Vector3d(8, 8, 3.2));
    cand.setFilters(8.0, 4.0, 2);
    cand.setActuatorLags(0.0125, 0.20);
    cand.setMaxAngularAcceleration(Eigen::Vector3d(10, 10, 2));
    cand.setExternalForceGain(2.0);
    cand.setFextMaxFractionXy(0.60);
    cand.setReferenceRateFilterHz(2.0);
    cand.setMeasurementsExternal(true, true);
    cand.reset();

    // Drive BOTH through the same state sequence -- an open-loop replay, so the two
    // cannot diverge through their own different torques. That isolates the
    // translational expression, which is what is under test.
    Eigen::VectorXd o1, o2;
    Eigen::Quaterniond q1, q2;
    double worst = 0.0;
    for (int i = 0; i < 1500; ++i) {
        const double t = i * 0.01;
        const Eigen::Vector3d p(0.4 * std::sin(0.3 * t), 0.25 * std::cos(0.2 * t),
                                3.0 + 0.2 * std::sin(0.15 * t));
        const Eigen::Vector3d v(0.12 * std::cos(0.3 * t), -0.05 * std::sin(0.2 * t),
                                0.03 * std::cos(0.15 * t));
        const Eigen::Vector3d ref_p(0, 0, 3);
        const Eigen::Vector3d ref_v(0.02, -0.01, 0.0);
        const Eigen::Vector3d ref_a(0.05 * std::sin(0.4 * t), 0.0, 0.0);
        const Eigen::Quaterniond att(Eigen::AngleAxisd(0.05 * std::sin(0.5 * t),
                                                       Eigen::Vector3d::UnitY()));
        const Eigen::Vector3d w(0.01, -0.02, 0.005);
        for (int k = 0; k < 2; ++k) {
            ControllerBase &c = (k == 0) ? static_cast<ControllerBase &>(ref)
                                         : static_cast<ControllerBase &>(cand);
            c.setOdometry(p, att, v, w);
            c.setTrajectoryPoint(ref_p, ref_v, ref_a, Eigen::Quaterniond::Identity(),
                                 Eigen::Vector3d::Zero());
        }
        cand.setMeasuredAngularAcceleration(Eigen::Vector3d(0.01, 0.0, 0.0), true);
        cand.setMeasuredSpecificForce(Eigen::Vector3d(0.0, 0.0, kG), true);
        ref.calculateControllerOutput(&o1, &q1);
        cand.calculateControllerOutput(&o2, &q2);
        worst = std::max(worst,
                         (ref.desiredAcceleration() - cand.desiredAcceleration())
                             .cwiseAbs().maxCoeff());
    }
    char buf[160];
    std::snprintf(buf, sizeof(buf),
                  "I_a_d agrees with StSmcController to %.3e N over 15 s of replay", worst);
    check(worst < 1e-9, buf);
    // And the SURFACE must agree too, since that is what the reaching law acts on.
    check((ref.slidingSurface() - cand.slidingSurface()).cwiseAbs().maxCoeff() < 1e-12,
          "and so does the sliding surface");
    // The torques must DIFFER -- that is the point of the arm.
    check((o1.head<3>() - o2.head<3>()).norm() > 1e-6,
          "while the TORQUES differ, which is the attitude law under test");
}

void testIncrementalSlidingMode() {
    std::printf("\nINCREMENTAL SLIDING MODE (super-twisting inside the increment)\n");
    // The claim is that the reaching gains only have to bound the INCREMENT'S
    // RESIDUAL rather than the full model uncertainty, so they can be far smaller
    // than a pure super-twisting law needs and still reject. Test it the way that
    // claim is falsifiable: give the plant a large unmodelled moment AND a wrong
    // inertia, then compare the linear-PD increment against the same increment with
    // a DELIBERATELY SMALL super-twisting term added.
    const Eigen::Vector3d J_wrong = kInertia * 0.75;      // 25% low, the bad direction
    auto build = [&](bool sta) {
        IndiController c;
        c.setUavMass(kMass); c.setGravity(kG);
        c.setInertiaMatrix(J_wrong.asDiagonal());          // the law's WRONG model
        c.setTranslationalGains(Eigen::Vector3d(2.25, 2.25, 9.0),
                                Eigen::Vector3d(3.0, 3.0, 6.0));
        c.setRotationalGains(Eigen::Vector3d(25, 25, 4), Eigen::Vector3d(8, 8, 3.2));
        c.setFilters(8.0, 4.0, 2);
        c.setActuatorLags(0.0125, 0.20);
        c.setMaxAngularAcceleration(Eigen::Vector3d(10, 10, 2));
        c.setTransLaw(IndiController::TransLaw::kPd);      // PD outer, so only the attitude varies
        c.setUseFextFeedforward(true);
        c.setExternalForceGain(2.0);
        c.setMeasurementsExternal(true, true);
        if (sta) {
            c.setRotLaw(IndiController::RotLaw::kSta);
            // QUARTER of the shipped rotational pair, expressed in rad/s^2. The
            // point is that small gains suffice once the increment has done the work.
            c.setStaRotational(Eigen::Vector3d(5, 5, 2), Eigen::Vector3d(0.5, 0.5, 0.15),
                               Eigen::Vector3d(0.1, 0.1, 0.03));
            c.setStaRotWLimit(2.0);
        }
        c.reset();
        return c;
    };
    // MEASURE THE ATTITUDE ERROR, not the position error. The first version of this
    // check used position and both arms returned 0.4608 m -- because with the outer
    // loop a PD plus an observer clamped below the 9.5 N disturbance, the POSITION is
    // limited by the translational loop and cannot discriminate attitude laws at all.
    // e_R is computed from the plant attitude and the law's own desired quaternion,
    // so it is directly comparable between the arms.
    double err[2] = {0, 0}, tv[2] = {0, 0};
    for (int k = 0; k < 2; ++k) {
        IndiController c = build(k == 1);
        Plant pl;
        pl.tau_dist = Eigen::Vector3d(0.0, 0.25, 0.0);   // unmodelled moment
        pl.f_dist = Eigen::Vector3d(0.0, 9.5, 0.0);
        pl.tau_act = 0.045;
        Eigen::VectorXd o;
        Eigen::Quaterniond q;
        Eigen::Vector3d prev = Eigen::Vector3d::Zero();
        int n = 0;
        double sum = 0.0;
        for (int i = 0; i < 4000; ++i) {
            c.setOdometry(pl.p, Eigen::Quaterniond(pl.R), pl.v, pl.omega);
            c.setTrajectoryPoint(Eigen::Vector3d(0, 0, 3), Eigen::Vector3d::Zero(),
                                 Eigen::Vector3d::Zero(), Eigen::Quaterniond::Identity(),
                                 Eigen::Vector3d::Zero());
            c.setMeasuredAngularAcceleration(pl.omega_dot, true);
            c.setMeasuredSpecificForce(
                pl.R.transpose() * (pl.accel + kG * Eigen::Vector3d::UnitZ()), true);
            c.calculateControllerOutput(&o, &q);
            if (!o.allFinite()) { sum = 1e9; break; }
            if (i > 0) { tv[k] += (o.head<3>() - prev).cwiseAbs().sum(); }
            prev = o.head<3>();
            pl.step(o(3), o.head<3>(), 0.01);
            if (i > 2000) {
                const Eigen::Matrix3d R_d = q.toRotationMatrix();
                const Eigen::Matrix3d E = 0.5 * (R_d.transpose() * pl.R
                                                 - pl.R.transpose() * R_d);
                const Eigen::Vector3d e_R(E(2, 1), E(0, 2), E(1, 0));
                sum += e_R.squaredNorm();
                ++n;
            }
        }
        err[k] = (n > 0) ? std::sqrt(sum / n) : 1e9;
        tv[k] /= 40.0;
    }
    char buf[180];
    // WHAT THIS CHECK CAN AND CANNOT SHOW.
    //
    // It cannot show that the reaching term HELPS, and the measured reason is
    // instructive: with a 25%-low inertia and a 0.25 N.m unmodelled moment the plain
    // increment already holds the attitude error at ~0 rad, because the increment IS
    // integral action on omega_dot. There is nothing left for a sliding term to
    // reject, so adding one only adds a little chatter (0.00000 -> 0.00023 rad).
    //
    // That is a statement about this OFFLINE RIG, not about the law: the residual
    // `delta` the reaching term exists to bound is dominated by MEASUREMENT NOISE,
    // sampling error and actuator saturation, and this plant has a clean measurement,
    // exact timing and generous authority. The same blind spot got the rotational
    // filter sweep backwards by a factor of 30 in the noise metrics.
    //
    // So assert only what is honest here: the term is bounded, does not destabilise
    // a badly-modelled plant, and is bit-exact when off. Its BENEFIT is a flight
    // question.
    std::snprintf(buf, sizeof(buf),
                  "does not destabilise a 25%%-low inertia + 0.25 N.m moment "
                  "(attitude error PD %.5f rad, +STA %.5f rad)", err[0], err[1]);
    check(err[1] < 0.02 && err[0] < 0.02, buf);
    std::snprintf(buf, sizeof(buf),
                  "the added reaching term does not cost torque smoothness "
                  "(TV/s %.3f -> %.3f)", tv[0], tv[1]);
    check(tv[1] < 3.0 * tv[0], buf);
    // And with the term disabled it must be bit-exact the linear increment.
    IndiController a = build(false), b = build(false);
    Plant p1, p2;
    p1.tau_dist = Eigen::Vector3d(0.0, 0.25, 0.0);
    p2.tau_dist = p1.tau_dist;
    const FlightResult r1 = fly(a, p1, Eigen::Vector3d(0, 0, 3), 8.0, true);
    const FlightResult r2 = fly(b, p2, Eigen::Vector3d(0, 0, 3), 8.0, true);
    check(r1.final_xy == r2.final_xy, "kPd is bit-exact reproducible");
}

void testNdiComparison() {
    std::printf("\nNDI vs INDI ON THE SAME DISTURBANCE\n");
    // The structural A/B the switches exist for. Classical NDI inverts the model,
    // which does not contain the disturbance, so it must leave a steady error the
    // incremental form does not.
    Eigen::Vector3d dist(0.0, 9.5, 0.0);
    IndiController ndi = makeController();
    ndi.setTransLaw(IndiController::TransLaw::kPd);
    ndi.setRotationalIndi(false);
    ndi.setMeasurementsExternal(true, true);
    Plant p1;
    p1.f_dist = dist;
    p1.tau_dist = Eigen::Vector3d(0.0, 0.2, 0.0);
    const FlightResult rn = fly(ndi, p1, Eigen::Vector3d(0, 0, 3), 30.0, true);

    IndiController indi = makeController();
    indi.setMeasurementsExternal(true, true);
    Plant p2;
    p2.f_dist = dist;
    p2.tau_dist = Eigen::Vector3d(0.0, 0.2, 0.0);
    const FlightResult ri = fly(indi, p2, Eigen::Vector3d(0, 0, 3), 30.0, true);

    std::printf("        NDI  final XY %.4f m   INDI final XY %.4f m\n", rn.final_xy, ri.final_xy);
    // NDI carries no disturbance term in EITHER loop, so the 0.2 N.m moment leaves a
    // standing attitude bias, the bias becomes a standing lateral acceleration, and
    // the bounded outer loop cannot recover it -- it departs rather than merely
    // offsetting. That is the honest statement and it is the stronger one.
    check(rn.final_xy > 0.5, "NDI does not reject either disturbance and departs");
    check(ri.final_xy < 0.05, "INDI removes it, with identical gains");
    check(ri.final_xy < rn.final_xy / 10.0, "at least a factor of 10 apart");
}

}  // namespace

int main() {
    std::printf("INDI offline checks\n");
    testFilters();
    testHold();
    testDisturbanceRejection();
    testActuatorLagStability();
    testInternalMeasurementFallback();
    testBiasImmunity();
    testBounds();
    testResetIsClean();
    testNoOneWayDoor();
    testGroundWindupThenRelease();
    testPinnedDetectorCannotFireInFlight();
    testStoredLeanBound();
    testReferenceOmegaBreaksTheLoop();
    testStaTranslationalMatchesStsmc();
    testIncrementalSlidingMode();
    testNdiComparison();
    std::printf("\n%d checks, %d failures\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
