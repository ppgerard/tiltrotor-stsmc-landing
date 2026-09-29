// Offline checks for the CLOSED-FORM lean/tilt split (ControllerBase::
// splitTiltShare). ROS-free, no simulator, ~0 s.
//
// The split exists because the attitude and the allocator were both serving the
// same horizontal force. The previous fix fed the achieved value forward one
// cycle, which is a discrete loop with eigenvalue -alpha in the allocator's F_x
// weight -- marginal at alpha ~ 1, and measured bimodal in flight. These checks
// assert the properties that make a closed-form rule a rule rather than a loop:
// the force is CONSERVED, the share is bounded by what the tilt can physically
// reach, and nothing depends on a previous cycle.
#include "../include/px4_offboard_lowlevel/controller_base.h"
#include <cstdio>
#include <cmath>

static int failures = 0;
static void check(bool ok, const char* what, double got, double want) {
    std::printf("%-58s got %10.5f  want %10.5f  %s\n", what, got, want,
                ok ? "ok" : "FAIL");
    if (!ok) { ++failures; }
}
static void close_to(double got, double want, double tol, const char* what) {
    check(std::fabs(got - want) <= tol, what, got, want);
}

// The base class has one pure virtual; the split touches none of the state it
// needs, so a do-nothing override is the whole harness.
class SplitProbe : public ControllerBase {
public:
    void calculateControllerOutput(Eigen::VectorXd*, Eigen::Quaterniond*) override {}
    // The node supplies these in flight; the test sets them directly.
    void setLastTauZForTest(double t) { last_tau_z_ = t; }
    void setDtForTest(double d) { dt_ = d; }
};

static const double kMass = 2.4864, kG = 9.81;

// Body-x force the tilt delivers for a share X, by the allocator's own
// geometry: only the two front rotors tilt, so |F_x| = (2/3)|T| sin(t).
static double tiltAngleFor(double X, double fz) {
    return std::asin(std::max(-1.0, std::min(1.0, 1.5 * X / fz)));
}

int main() {
    const double fz = kMass * kG;

    // 1. DISABLED is a bit-exact pass-through, and claims no share. This is what
    //    lets the whole feature A/B against one binary.
    {
        SplitProbe p;
        p.setTiltSplitMaxDeg(0.0);
        const Eigen::Vector3d d(3.0, -1.0, fz);
        const Eigen::Vector3d out = p.splitTiltShare(d, 0.7);
        check((out - d).norm() == 0.0, "1a disabled is bit-exact", (out - d).norm(), 0.0);
        close_to(p.commandedBodyX(), 0.0, 0.0, "1b disabled claims no share");
    }

    // 2. A demand inside the tilt's reach is served ENTIRELY by the tilt, so the
    //    attitude is asked for no longitudinal force at all -- pitch is exactly
    //    zero. This is the case the split is for.
    {
        SplitProbe p;
        p.setTiltSplitMaxDeg(15.0);
        const Eigen::Vector3d d(2.4, 0.0, fz);
        const Eigen::Vector3d out = p.splitTiltShare(d, 0.0);
        close_to(p.commandedBodyX(), 2.4, 1e-12, "2a tilt serves the whole demand");
        close_to(out.x(), 0.0, 1e-12, "2b attitude asked for zero body-x");
        close_to(std::atan2(out.x(), out.z()) * 180.0 / M_PI, 0.0, 1e-9,
                 "2c residual pitch [deg]");
        close_to(tiltAngleFor(p.commandedBodyX(), fz) * 180.0 / M_PI, 8.4874, 1e-3,
                 "2d tilt angle it implies [deg]");
    }

    // 3. FORCE IS CONSERVED. The residual handed to the attitude plus the share
    //    handed to the allocator must equal the original demand -- otherwise the
    //    split is quietly throwing force away (or inventing it, which is what
    //    double-serving did).
    {
        SplitProbe p;
        p.setTiltSplitMaxDeg(15.0);
        int bad = 0;
        for (double yaw : {0.0, 0.6, 1.5707963, 2.9, -1.2}) {
            for (double fx : {-6.0, -1.0, 0.0, 2.4, 9.0}) {
                const Eigen::Vector3d d(fx, 1.3, fz);
                // Demand expressed in the WORLD frame at this heading.
                const double c = std::cos(yaw), s = std::sin(yaw);
                const Eigen::Vector3d dw(c * d.x() - s * d.y(), s * d.x() + c * d.y(), fz);
                const Eigen::Vector3d out = p.splitTiltShare(dw, yaw);
                const double X = p.commandedBodyX();
                const Eigen::Vector3d served(c * X, s * X, 0.0);
                const double err = (out + served - dw).norm();
                if (err > 1e-12) {
                    std::printf("   yaw %.2f fx %.1f -> residual+share off by %.3e\n",
                                yaw, fx, err);
                    ++bad;
                }
            }
        }
        std::printf("%-58s %s\n", "3  force conserved over 25 yaw/demand cases",
                    bad == 0 ? "ok" : "FAIL");
        failures += bad;
    }

    // 4. The share is CLAMPED to what the tilt can physically reach, and the
    //    attitude picks up every newton of the remainder. Handing the allocator
    //    a share it cannot serve is the bug that put lean p95 at 77.8 deg.
    {
        SplitProbe p;
        p.setTiltSplitMaxDeg(15.0);
        const double x_max = (2.0 / 3.0) * fz * std::sin(15.0 * M_PI / 180.0);
        const Eigen::Vector3d d(9.0, 0.0, fz);
        const Eigen::Vector3d out = p.splitTiltShare(d, 0.0);
        close_to(p.commandedBodyX(), x_max, 1e-12, "4a share clamped to X_max");
        close_to(x_max, 4.2087, 1e-3, "4b X_max at 15 deg [N]");
        close_to(out.x(), 9.0 - x_max, 1e-12, "4c attitude takes the remainder");
        close_to(tiltAngleFor(p.commandedBodyX(), fz) * 180.0 / M_PI, 15.0, 1e-9,
                 "4d clamped share implies exactly t_max");
    }

    // 5. Sign symmetry -- a headwind and a tailwind are the same problem.
    {
        SplitProbe p;
        p.setTiltSplitMaxDeg(15.0);
        p.splitTiltShare(Eigen::Vector3d(-2.4, 0.0, fz), 0.0);
        close_to(p.commandedBodyX(), -2.4, 1e-12, "5  negative demand, negative share");
    }

    // 6. The split acts along the HEADING, not along world x. At 90 deg of yaw a
    //    demand in world +y is longitudinal to the aircraft and IS the tilt's to
    //    serve; a demand in world +x is lateral and is not.
    {
        SplitProbe p;
        p.setTiltSplitMaxDeg(15.0);
        const double yaw = M_PI / 2.0;
        p.splitTiltShare(Eigen::Vector3d(0.0, 2.4, fz), yaw);
        close_to(p.commandedBodyX(), 2.4, 1e-9, "6a world +y at yaw 90 is the tilt's");
        const Eigen::Vector3d out = p.splitTiltShare(Eigen::Vector3d(2.4, 0.0, fz), yaw);
        close_to(p.commandedBodyX(), 0.0, 1e-9, "6b world +x at yaw 90 is not");
        check((out - Eigen::Vector3d(2.4, 0.0, fz)).norm() < 1e-12,
              "6c  lateral demand passes through untouched",
              (out - Eigen::Vector3d(2.4, 0.0, fz)).norm(), 0.0);
    }

    // 7. LATERAL force is never taken. Both nacelles rotate about body y, so the
    //    tilt cannot make body-y force at all -- this is the reason the split is
    //    one scalar and not two, and the reason it cannot help the 90 deg cell.
    {
        SplitProbe p;
        p.setTiltSplitMaxDeg(15.0);
        const Eigen::Vector3d d(1.0, 3.0, fz);
        const Eigen::Vector3d out = p.splitTiltShare(d, 0.0);
        close_to(out.y(), 3.0, 1e-12, "7  body-y demand untouched by the split");
    }

    // 8. The split never INCREASES the lean. It is the minimum-lean solution for
    //    the same total force, which is the whole reason to want it.
    {
        SplitProbe p;
        p.setTiltSplitMaxDeg(15.0);
        double worst = -1.0;
        for (double fx = -12.0; fx <= 12.0; fx += 0.25) {
            const Eigen::Vector3d d(fx, 2.0, fz);
            const Eigen::Vector3d out = p.splitTiltShare(d, 0.0);
            const double lean0 = std::atan2(std::hypot(d.x(), d.y()), d.z());
            const double lean1 = std::atan2(std::hypot(out.x(), out.y()), out.z());
            worst = std::max(worst, lean1 - lean0);
        }
        check(worst <= 1e-12, "8  lean never increases (worst delta, rad)", worst, 0.0);
    }

    // 9. A non-positive vertical demand passes through. X_max is proportional to
    //    fz, so a negative one would invert the share's sign and push the
    //    aircraft the wrong way.
    {
        SplitProbe p;
        p.setTiltSplitMaxDeg(15.0);
        const Eigen::Vector3d d(3.0, 0.0, -1.0);
        const Eigen::Vector3d out = p.splitTiltShare(d, 0.0);
        check((out - d).norm() == 0.0, "9a non-positive fz passes through",
              (out - d).norm(), 0.0);
        close_to(p.commandedBodyX(), 0.0, 0.0, "9b and claims no share");
    }

    // 10. NO HISTORY. Calling it twice on the same demand gives the same answer,
    //     and an intervening call with a different demand changes nothing. That
    //     is the property the one-cycle feedback form could not have, and it is
    //     why this cannot oscillate.
    {
        SplitProbe p;
        p.setTiltSplitMaxDeg(15.0);
        const Eigen::Vector3d d(2.4, 0.5, fz);
        const Eigen::Vector3d a = p.splitTiltShare(d, 0.3);
        const double Xa = p.commandedBodyX();
        p.splitTiltShare(Eigen::Vector3d(-8.0, -4.0, fz), 0.3);
        const Eigen::Vector3d b = p.splitTiltShare(d, 0.3);
        check((a - b).norm() == 0.0 && Xa == p.commandedBodyX(),
              "10 stateless: same demand, same answer", (a - b).norm(), 0.0);
    }

    // 11. The ASYMMETRIC servo range. [-7, +90] deg means a headwind is served
    //     on the generous side and a tailwind on the 7 deg side, so the two
    //     directions do NOT have the same tilt authority and the split must not
    //     pretend they do. Promising an unreachable backward share would hand
    //     the attitude a deficit one cycle late -- the loop this replaces.
    {
        SplitProbe p;
        p.setTiltSplitMaxDeg(15.0);
        p.setTiltSplitMinDeg(-7.0);
        const double x_max = (2.0 / 3.0) * fz * std::sin(15.0 * M_PI / 180.0);
        const double x_min = (2.0 / 3.0) * fz * std::sin(-7.0 * M_PI / 180.0);
        p.splitTiltShare(Eigen::Vector3d(9.0, 0.0, fz), 0.0);
        close_to(p.commandedBodyX(), x_max, 1e-12, "11a headwind gets the full 15 deg");
        const Eigen::Vector3d out = p.splitTiltShare(Eigen::Vector3d(-9.0, 0.0, fz), 0.0);
        close_to(p.commandedBodyX(), x_min, 1e-12, "11b tailwind stops at -7 deg");
        close_to(x_min, -1.9814, 1e-3, "11c backward share available [N]");
        close_to(out.x(), -9.0 - x_min, 1e-12, "11d attitude carries the rest");
        // And the forward side is still 2.1x the backward one, which is the fact
        // any tail-on result has to be read against.
        close_to(x_max / -x_min, 2.1241, 1e-3, "11e forward/backward authority ratio");
    }

    // 12. The YAW RESERVE. Yaw is differential tilt here, so the two nacelles
    //     are never at the same angle and the common-mode angle -- the only part
    //     that makes body-x force -- is their MEAN. Sizing the share on the stop
    //     promises force the allocator cannot deliver, and the deficit lands
    //     nowhere because the attitude already took the remainder. Measured
    //     offline: at a 15 deg stop the pair sits at 15.00 / 12.50.
    {
        SplitProbe p;
        p.setTiltSplitMaxDeg(15.0);
        p.setTiltSplitMinDeg(-7.0);
        p.setTiltSplitYawReserveDeg(2.0);
        p.splitTiltShare(Eigen::Vector3d(9.0, 0.0, fz), 0.0);
        close_to(p.commandedBodyX(),
                 (2.0 / 3.0) * fz * std::sin(13.0 * M_PI / 180.0), 1e-12,
                 "12a forward share sized on 15-2 deg");
        close_to(p.commandedBodyX(), 3.6576, 1e-3, "12b forward share [N]");
        p.splitTiltShare(Eigen::Vector3d(-9.0, 0.0, fz), 0.0);
        close_to(p.commandedBodyX(), -1.4173, 1e-3, "12c backward share, -7+2 deg [N]");
        // The reserve can never invert a bound -- a reserve wider than the stop
        // must give zero share, not a share pushing the wrong way.
        SplitProbe q;
        q.setTiltSplitMaxDeg(3.0);
        q.setTiltSplitMinDeg(-2.0);
        q.setTiltSplitYawReserveDeg(9.0);
        const Eigen::Vector3d out = q.splitTiltShare(Eigen::Vector3d(5.0, 0.0, fz), 0.0);
        close_to(q.commandedBodyX(), 0.0, 1e-12, "12d over-wide reserve yields no share");
        check((out - Eigen::Vector3d(5.0, 0.0, fz)).norm() == 0.0,
              "12e  and passes the demand through", 
              (out - Eigen::Vector3d(5.0, 0.0, fz)).norm(), 0.0);
        q.splitTiltShare(Eigen::Vector3d(-5.0, 0.0, fz), 0.0);
        close_to(q.commandedBodyX(), 0.0, 1e-12, "12f same on the backward side");
    }

    // 13. YAW IS PRICED LIVE, not reserved by a constant. Every degree of
    //     common-mode tilt spent on force is a degree the yaw axis cannot have,
    //     because yaw IS differential tilt here. The old constant 2 deg reserve
    //     measured 1.99 deg of headroom against a 2.4 deg hover demand -- i.e.
    //     at the full share the allocator had to give yaw up, and its weight
    //     says give yaw up first.
    {
        SplitProbe p;
        p.setTiltSplitMaxDeg(15.0);
        p.setTiltSplitMinDeg(-7.0);
        p.setTiltSplitYawReserveDeg(2.0);
        p.setYawTiltEffectiveness(3.36);

        // Quiet yaw -> the floor applies, the tilt keeps its range.
        p.setLastTauZForTest(0.0);
        p.splitTiltShare(Eigen::Vector3d(9.0, 0.0, fz), 0.0);
        const double quiet = p.commandedBodyX();
        close_to(quiet, 3.6576, 1e-3, "13a yaw quiet: share sized on 15-2 deg");

        // Yaw working at the hover rotor-drag torque (2.4 deg = 0.0419 rad
        // -> 0.141 N.m) -> the reserve GROWS and the share yields.
        p.setLastTauZForTest(3.36 * 2.4 * M_PI / 180.0);
        p.splitTiltShare(Eigen::Vector3d(9.0, 0.0, fz), 0.0);
        const double busy = p.commandedBodyX();
        close_to(busy, (2.0/3.0)*fz*std::sin((15.0-2.4)*M_PI/180.0), 1e-9,
                 "13b yaw at hover demand: share sized on 15-2.4 deg");
        check(busy < quiet, "13c busy yaw yields tilt to the yaw axis", busy, quiet);

        // A large yaw demand takes priority outright.
        p.setLastTauZForTest(3.36 * 14.0 * M_PI / 180.0);
        p.splitTiltShare(Eigen::Vector3d(9.0, 0.0, fz), 0.0);
        check(p.commandedBodyX() < 0.30 * quiet,
              "13d large yaw demand starves the force share, not yaw",
              p.commandedBodyX(), 0.0);
    }

    // 14. The RATE constraint makes it a FREQUENCY split. The tilt slews at a
    //     finite rate, so a share it cannot reach this cycle is one the attitude
    //     should take -- which is the right way round for their bandwidths.
    {
        SplitProbe p;
        p.setTiltSplitMaxDeg(15.0);
        p.setTiltSplitMinDeg(-7.0);
        p.setTiltSplitYawReserveDeg(2.0);
        p.setDtForTest(0.01);
        p.setTiltSplitRateDps(90.0);
        // From rest, one cycle may move 0.9 deg of tilt and no more.
        p.splitTiltShare(Eigen::Vector3d(9.0, 0.0, fz), 0.0);
        const double step1 = p.commandedBodyX();
        close_to(step1, (2.0/3.0)*fz*std::sin(0.9*M_PI/180.0), 1e-9,
                 "14a one cycle moves 0.9 deg of tilt, not 13");
        // It converges on the unrate-limited answer if the demand persists.
        for (int i = 0; i < 400; ++i) { p.splitTiltShare(Eigen::Vector3d(9.0, 0.0, fz), 0.0); }
        close_to(p.commandedBodyX(), 3.6576, 1e-3, "14b converges to the full share");
        // And the ATTITUDE carries the remainder meanwhile -- force is still
        // conserved every cycle, which is what stops the deficit going nowhere.
        SplitProbe q;
        q.setTiltSplitMaxDeg(15.0); q.setTiltSplitMinDeg(-7.0);
        q.setTiltSplitYawReserveDeg(2.0); q.setDtForTest(0.01); q.setTiltSplitRateDps(90.0);
        const Eigen::Vector3d dem(9.0, 1.0, fz);
        int bad = 0;
        for (int i = 0; i < 50; ++i) {
            const Eigen::Vector3d out = q.splitTiltShare(dem, 0.0);
            if (std::fabs((out.x() + q.commandedBodyX()) - dem.x()) > 1e-12) { ++bad; }
        }
        check(bad == 0, "14c force conserved on every rate-limited cycle", bad, 0);
    }

    // 15. Rate limit 0 restores the unconstrained answer exactly, so the
    //     constraint can be removed without changing anything else.
    {
        SplitProbe p;
        p.setTiltSplitMaxDeg(15.0); p.setTiltSplitMinDeg(-7.0);
        p.setTiltSplitYawReserveDeg(2.0); p.setDtForTest(0.01);
        p.setTiltSplitRateDps(0.0);
        p.splitTiltShare(Eigen::Vector3d(9.0, 0.0, fz), 0.0);
        close_to(p.commandedBodyX(), 3.6576, 1e-3, "15  rate 0 = unconstrained");
    }

    std::printf("\n%s: %d failure(s)\n", failures ? "FAILED" : "PASSED", failures);
    return failures ? 1 : 0;
}
