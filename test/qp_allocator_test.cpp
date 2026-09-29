// Offline checks for the constrained allocator. No simulator, no ROS.
//   ./qp_allocator_test   -- prints a table, returns non-zero if any check fails
#include "../include/px4_offboard_lowlevel/qp_allocator.h"
#include <cstdio>
#include <cmath>

using namespace px4_offboard;
static int failures = 0;
static void check(bool ok, const char *what, double got = 0, double want = 0) {
    if (!ok) { ++failures; std::printf("  FAIL  %-58s got %.6g want %.6g\n", what, got, want); }
    else     { std::printf("  ok    %-58s\n", what); }
}

int main() {
    TricopterGeometry g;
    AllocLimits lim; AllocWeights wt;
    const double m = 2.4864, gr = 9.81, hover = m * gr;
    const double w_hover = (hover / 3.0) / g.ct;          // omega^2 per rotor

    std::printf("\n=== 1. hover is a fixed point (level, no tilt) ===\n");
    AllocState h; h.w << w_hover, w_hover, w_hover; h.t0 = h.t1 = 0.0;
    auto y = allocWrench(g, h);
    check(std::fabs(y(4) - hover) < 1e-6, "F_z equals weight", y(4), hover);
    check(std::fabs(y(3)) < 1e-9, "F_x zero at zero tilt", y(3), 0.0);
    check(std::fabs(y(0)) < 1e-9, "tau_x zero", y(0), 0.0);
    // tau_y: tail at -0.40 and fronts at +0.20 with equal thrust balances
    check(std::fabs(y(1)) < 1e-6, "tau_y zero (l3x = 2*l1x balances)", y(1), 0.0);
    // tau_z: spin signs (-1,+1,+1) do NOT cancel -- that is the real aircraft
    std::printf("        (tau_z at hover = %+.4f N.m, the drag the tilt must cancel)\n", y(2));

    std::printf("\n=== 2. COMMON-MODE TILT makes body-x force ===\n");
    AllocState c = h; c.t0 = c.t1 = 10.0 * M_PI / 180.0;
    auto yc = allocWrench(g, c);
    // only the FRONT TWO rotors tilt, so 2/3 of the weight is available for F_x
    const double want_fx = (2.0/3.0) * hover * std::sin(c.t0);
    check(std::fabs(yc(3) - want_fx) < 1e-6, "F_x = (2/3)|T| sin(t): only the fronts tilt", yc(3), want_fx);
    check(std::fabs(yc(2) - y(2) * std::cos(c.t0)) < 0.02, "common mode makes little yaw", yc(2), y(2)*std::cos(c.t0));
    std::printf("        F_x %.3f N at 10 deg, F_z %.3f N (was %.3f) -> vertical loss %.2f%%\n",
                yc(3), yc(4), y(4), (1.0 - yc(4)/y(4)) * 100.0);

    std::printf("\n=== 3. DIFFERENTIAL tilt makes yaw, not body-x ===\n");
    AllocState d = h; d.t0 = 6.0 * M_PI/180.0; d.t1 = -6.0 * M_PI/180.0;
    auto yd = allocWrench(g, d);
    check(std::fabs(yd(3)) < 1e-9, "F_x zero for pure differential", yd(3), 0.0);
    check(std::fabs(yd(2) - y(2)) > 0.02, "tau_z moves for pure differential", yd(2), y(2));

    std::printf("\n=== 4. the solve recovers a reachable demand ===\n");
    auto target = allocWrench(g, c);                 // a state we know is feasible
    auto r1 = allocate(g, lim, wt, h, target, 6);
    check(r1.residual.head<3>().norm() < 1e-3, "torques recovered", r1.residual.head<3>().norm(), 0.0);
    check(std::fabs(r1.residual(3)) < 1e-3, "F_x recovered", r1.residual(3), 0.0);
    check(std::fabs(r1.residual(4)) < 1e-3, "F_z recovered", r1.residual(4), 0.0);
    std::printf("        solved in %d iterations, tilts %.2f / %.2f deg\n",
                r1.iterations, r1.x.t0*180/M_PI, r1.x.t1*180/M_PI);

    std::printf("\n=== 5. body-x demand is SERVED BY TILT, not by leaning ===\n");
    Eigen::Matrix<double,5,1> want = y;  want(3) = 2.4;   // 2.4 N body-x, nose-on
    auto r2 = allocate(g, lim, wt, h, want, 8);
    check(std::fabs(r2.residual(3)) < 0.05, "2.4 N of body-x delivered", r2.achieved(3), 2.4);
    check(std::fabs(r2.residual(4)) < 0.05, "and F_z held at weight", r2.achieved(4), y(4));
    check(r2.x.t0 > 0.05 && r2.x.t1 > 0.05, "BOTH tilts positive = common mode", r2.x.t0, r2.x.t1);
    std::printf("        tilts %.2f / %.2f deg, F_x %.3f N, F_z %.3f N\n",
                r2.x.t0*180/M_PI, r2.x.t1*180/M_PI, r2.achieved(3), r2.achieved(4));

    std::printf("\n=== 6. LIMITS are respected (feasible by construction) ===\n");
    AllocLimits tight = lim; tight.tilt_max = 5.0 * M_PI/180.0;
    Eigen::Matrix<double,5,1> big = y; big(3) = 12.0;      // far beyond 5 deg of tilt
    auto r3 = allocate(g, tight, wt, h, big, 8);
    check(r3.x.t0 <= tight.tilt_max + 1e-9 && r3.x.t1 <= tight.tilt_max + 1e-9,
          "tilt stays inside its bound", r3.x.t0*180/M_PI, 5.0);
    check(r3.achieved(3) > 0.0, "still delivers what it can (graceful)", r3.achieved(3), 0.0);
    std::printf("        asked 12 N, delivered %.3f N at %.2f deg (bound 5 deg)\n",
                r3.achieved(3), r3.x.t0*180/M_PI);

    std::printf("\n=== 7. RATE limits bound one cycle (this is where tau enters) ===\n");
    AllocLimits slow = lim; slow.dtilt_max = 0.9 * M_PI/180.0;   // 90 deg/s at 100 Hz
    auto r4 = allocate(g, slow, wt, h, want, 8);
    check(std::fabs(r4.x.t0 - h.t0) <= slow.dtilt_max + 1e-9,
          "tilt step within the servo rate limit", std::fabs(r4.x.t0-h.t0)*180/M_PI, 0.9);
    std::printf("        moved %.3f deg this cycle (limit %.3f)\n",
                std::fabs(r4.x.t0-h.t0)*180/M_PI, slow.dtilt_max*180/M_PI);

    std::printf("\n=== 8. YAW WEIGHT decides what is given up under saturation ===\n");
    Eigen::Matrix<double,5,1> conflict = y; conflict(3) = 6.0; conflict(2) = y(2) + 0.5;
    AllocWeights cheap_yaw = wt;  cheap_yaw.w_out(2) = 0.05;
    AllocWeights dear_yaw  = wt;  dear_yaw.w_out(2) = 5.0;
    auto rc = allocate(g, tight, cheap_yaw, h, conflict, 8);
    auto rd = allocate(g, tight, dear_yaw,  h, conflict, 8);
    check(std::fabs(rc.residual(3)) < std::fabs(rd.residual(3)),
          "cheap yaw -> more body-x delivered", std::fabs(rc.residual(3)), std::fabs(rd.residual(3)));
    std::printf("        cheap yaw: F_x err %.3f, tau_z err %.3f\n", rc.residual(3), rc.residual(2));
    std::printf("        dear  yaw: F_x err %.3f, tau_z err %.3f\n", rd.residual(3), rd.residual(2));

    std::printf("\n=== 9. GYROSCOPIC term: inert by default, correct when enabled ===\n");
    {
        AllocState prev = h, now = h;
        now.t0 = now.t1 = 0.9 * M_PI/180.0;          // 90 deg/s at 100 Hz
        auto off = allocWrench(g, now, &prev, 0.01); // rotor_spin_rate = 0 by default
        auto ref = allocWrench(g, now);
        check((off - ref).norm() < 1e-12, "disabled -> bit-exact the no-gyro model", (off-ref).norm(), 0.0);

        TricopterGeometry gs = g; gs.rotor_spin_rate = 698.0;
        auto on  = allocWrench(gs, now, &prev, 0.01);
        auto base= allocWrench(gs, now);
        const double dMx = on(0) - base(0);
        // front rotors spin OPPOSITE ways, so a COMMON-mode tilt largely cancels in roll
        check(std::fabs(dMx) < 0.05, "common-mode tilt: gyro roll nearly cancels", dMx, 0.0);

        AllocState dnow = h; dnow.t0 = 0.9*M_PI/180.0; dnow.t1 = -0.9*M_PI/180.0;
        auto ond = allocWrench(gs, dnow, &prev, 0.01);
        auto bsd = allocWrench(gs, dnow);
        const double dMxd = ond(0) - bsd(0);
        check(std::fabs(dMxd) > 0.2, "differential tilt: gyro roll does NOT cancel", std::fabs(dMxd), 0.2);
        std::printf("        common-mode dMx %+.4f N.m, differential dMx %+.4f N.m (at 90 deg/s)\n", dMx, dMxd);
    }

    std::printf("\n%s (%d failure%s)\n", failures ? "FAILED" : "ALL CHECKS PASSED",
                failures, failures == 1 ? "" : "s");
    return failures ? 1 : 0;
}
