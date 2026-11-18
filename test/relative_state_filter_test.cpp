// Offline checks for the relative-state EKF. No ROS, no simulator, no camera:
// the filter is plain arithmetic, so its correctness and -- more importantly --
// its CONSISTENCY can be established in a second on a laptop, before a single
// SITL run is spent on it.
//
// Consistency is the point. An estimator that is accurate on average while
// claiming a covariance it does not have is worse than a fixed gain, because
// everything downstream (the chi-squared gate here, the descent gate in §06, the
// failsafe tiers in §07) is built on that covariance being true. So the headline
// numbers below are NIS (does the innovation match S?) and NEES (does the error
// match P?), not centimetres.
//
//   ./relative_state_filter_test           runs everything, prints a table
//
// Returns non-zero if any check fails, so it can be a build test.

#include "tiltrotor_stsmc_landing/landing/range_geometry.h"
#include "tiltrotor_stsmc_landing/landing/relative_state_filter.h"
#include "tiltrotor_stsmc_landing/landing/tag_loss_ladder.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <random>
#include <string>
#include <vector>

namespace {

using landing::CameraIntrinsics;
using landing::CornerObservation;
using landing::RelativeStateFilter;
using landing::RelativeStateFilterConfig;
using landing::TagLossInputs;
using landing::TagLossThresholds;
using landing::TagLossTier;
using landing::tagLossTier;

int g_failures = 0;

void check(bool condition, const std::string &name, const std::string &detail) {
  std::printf("%-6s %-46s %s\n", condition ? "ok" : "FAIL", name.c_str(), detail.c_str());
  if (!condition) {
    ++g_failures;
  }
}

// ---- The rig: camera, tags and a flight ------------------------------------
// Mirrors the SITL vehicle: mono_cam at 1280x960 with a 1.74 rad horizontal FOV,
// the camera 0.10 m below the body origin, and the two concentric markers of the
// frozen tag layout. Note this shares its constants with the filter, exactly as
// fake_tag_tf.py does -- so it validates the ALGEBRA and the statistics, and can
// no more validate the camera extrinsic than the synthetic harness can.
// tools/landing_perception_test.sh remains the only gate on that.
constexpr int kImageWidth = 1280;
constexpr int kImageHeight = 960;

CameraIntrinsics simCamera() {
  CameraIntrinsics camera;
  camera.fx = kImageWidth / (2.0 * std::tan(1.74 / 2.0));
  camera.fy = camera.fx;
  camera.cx = (kImageWidth + 1) / 2.0;
  camera.cy = (kImageHeight + 1) / 2.0;
  return camera;
}

Eigen::Matrix3d bodyFromCamera() {
  const Eigen::AngleAxisd rot_z(M_PI / 2.0, Eigen::Vector3d::UnitZ());
  const Eigen::AngleAxisd rot_x(M_PI, Eigen::Vector3d::UnitX());
  return (rot_x * rot_z).toRotationMatrix();
}

// Corner order follows the detector's object points (pose_estimation.cpp):
// (-s/2,-s/2), (+s/2,-s/2), (+s/2,+s/2), (-s/2,+s/2) about the tag centre.
std::vector<Eigen::Vector3d> tagCorners(double size) {
  const double h = size / 2.0;
  return {{-h, -h, 0.0}, {h, -h, 0.0}, {h, h, 0.0}, {-h, h, 0.0}};
}

struct Rig {
  CameraIntrinsics camera = simCamera();
  Eigen::Matrix3d R_body_camera = bodyFromCamera();
  // The mounting the filter is TOLD (read off the SDF), and the one the rig
  // actually projects through. Keeping them separate is the only way to test
  // b_cam at all: with a single value the calibration error is zero by
  // construction, which is exactly the blind spot every synthetic rig in this
  // project has had -- and the reason a 180 degree extrinsic error once survived
  // three items of work.
  Eigen::Vector3d r_camera_body{0.0, 0.0, -0.10};
  Eigen::Vector3d r_camera_body_true{0.0, 0.0, -0.10};
  double platform_yaw = 0.15;  // the pad is not aligned with the EKF world yaw
  std::vector<double> tag_sizes{0.6, 0.16};
};

Eigen::Matrix3d yawMatrix(double psi) {
  return Eigen::AngleAxisd(psi, Eigen::Vector3d::UnitZ()).toRotationMatrix();
}

// True pixel of a platform-frame point, for a vehicle at p with attitude R_wb.
bool projectTruth(const Rig &rig, const Eigen::Vector3d &p, const Eigen::Matrix3d &R_wb,
                  const Eigen::Vector3d &point_platform, Eigen::Vector2d &pixel) {
  const Eigen::Matrix3d M = R_wb * rig.R_body_camera;
  const Eigen::Vector3d camera_position = p + R_wb * rig.r_camera_body_true;
  const Eigen::Vector3d d =
      M.transpose() * (yawMatrix(rig.platform_yaw) * point_platform - camera_position);
  if (d(2) < 0.1) {
    return false;
  }
  pixel = Eigen::Vector2d(rig.camera.fx * d(0) / d(2) + rig.camera.cx,
                          rig.camera.fy * d(1) / d(2) + rig.camera.cy);
  return true;
}

bool insideImage(const Eigen::Vector2d &pixel) {
  return pixel(0) >= 0.0 && pixel(0) <= kImageWidth && pixel(1) >= 0.0 && pixel(1) <= kImageHeight;
}

// A landing-shaped flight: descends from 3 m to 0.15 m over 30 s, blown about
// laterally the way 5 m/s of wind blows the real one about, with the attitude
// leaning into the acceleration and the lateral excursion shrinking with height
// -- which is what the descent cone (§06) enforces, and what keeps the tag in
// frame all the way down. A profile that stays a metre off-centre at 0.5 m flies
// the board out of the camera entirely, which measures the rig's visibility model
// rather than the filter.
struct Truth {
  Eigen::Vector3d position;
  Eigen::Vector3d velocity;
  Eigen::Matrix3d attitude;
};

// How far the vehicle yaws during the flight [rad]. A landing barely yaws at all
// -- the project constraint pins the heading to the platform -- and that turns out
// to decide whether the camera mounting is observable at all. See testCameraBias().
double g_yaw_amplitude = 0.08;

Truth truthAt(double t) {
  Truth truth;
  const bool descending = 3.0 - 0.095 * t > 0.15;
  const double height = descending ? 3.0 - 0.095 * t : 0.15;
  const double vz = descending ? -0.095 : 0.0;
  const double scale = height / 3.0;
  const double scale_rate = vz / 3.0;

  const double fx = 0.6 * std::cos(0.35 * t) - 0.6 + 0.05 * std::sin(1.7 * t);
  const double fx_dot = -0.21 * std::sin(0.35 * t) + 0.085 * std::cos(1.7 * t);
  const double fy = 0.45 * std::sin(0.28 * t) + 0.04 * std::cos(1.3 * t);
  const double fy_dot = 0.126 * std::cos(0.28 * t) - 0.052 * std::sin(1.3 * t);

  truth.position = Eigen::Vector3d(scale * fx, scale * fy, height);
  truth.velocity = Eigen::Vector3d(scale_rate * fx + scale * fx_dot,
                                   scale_rate * fy + scale * fy_dot, vz);
  // Roughly the attitude that produces that acceleration, plus a slow yaw.
  const double roll = 0.05 * std::sin(0.28 * t);
  const double pitch = 0.06 * std::cos(0.35 * t);
  const double yaw = g_yaw_amplitude * std::sin(0.11 * t);
  truth.attitude = (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
                    Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
                    Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()))
                       .toRotationMatrix();
  return truth;
}

// Build the corner observation a detector would produce at time t, with pixel
// noise, dropping any tag not wholly inside the frame -- which is what actually
// happens on approach (the 0.16 m tag is too small to detect from 3 m) and near
// the ground (the 0.6 m tag no longer fits).
// The attitude handed to the filter is the navigation solution's, not the truth
// the photons obeyed. That difference is the dominant measurement error in
// flight, and leaving it out of this rig is what made an offline-consistent
// filter come back from SITL claiming a sigma six times smaller than its error.
bool observationAt(const Rig &rig, const Truth &truth, double pixel_noise, std::mt19937 &rng,
                   CornerObservation &observation,
                   const Eigen::Matrix3d &estimated_attitude) {
  std::normal_distribution<double> noise(0.0, pixel_noise);
  observation = CornerObservation{};
  observation.camera = rig.camera;
  observation.R_world_body = estimated_attitude;
  observation.R_body_camera = rig.R_body_camera;
  observation.r_camera_body = rig.r_camera_body;

  for (double size : rig.tag_sizes) {
    std::vector<Eigen::Vector2d> pixels;
    std::vector<Eigen::Vector3d> points;
    bool visible = true;
    for (const Eigen::Vector3d &corner : tagCorners(size)) {
      Eigen::Vector2d pixel;
      if (!projectTruth(rig, truth.position, truth.attitude, corner, pixel) || !insideImage(pixel)) {
        visible = false;
        break;
      }
      pixels.push_back(pixel);
      points.push_back(corner);
    }
    // A tag whose image is only a few pixels across is not decodable.
    if (visible) {
      const double span = (pixels[0] - pixels[2]).norm();
      visible = span > 20.0;
    }
    if (!visible) {
      continue;
    }
    for (std::size_t i = 0; i < pixels.size(); ++i) {
      observation.pixels.push_back(pixels[i] + Eigen::Vector2d(noise(rng), noise(rng)));
      observation.points_platform.push_back(points[i]);
    }
  }
  return !observation.pixels.empty();
}

// The shipped defaults. The tests below are what chose them: the Q/R sweep they
// come from trades consistency while the tag is visible against honesty when it
// is lost, and neither is visible from a single flight.
// Every tuning number below can be overridden from the environment, so a value can
// be chosen from a sweep rather than by hand -- e.g.
//   for q in 0.005 0.01 0.02 0.03 0.05; do RSF_VEL_BIAS_Q=$q ./relative_state_filter_test; done
// prints the consistency of each. Defaults are the shipped ones.
double envOr(const char *name, double fallback) {
  const char *value = std::getenv(name);
  return value != nullptr ? std::atof(value) : fallback;
}

RelativeStateFilterConfig simConfig() {
  RelativeStateFilterConfig config;
  config.velocity_bias_noise_density =
      envOr("RSF_VEL_BIAS_Q", config.velocity_bias_noise_density);
  config.velocity_sigma = envOr("RSF_VEL_SIGMA", config.velocity_sigma);
  config.accel_noise_density = envOr("RSF_ACCEL_Q", config.accel_noise_density);
  return config;
}

// Corner noise used by the rig unless a test overrides it [px].
constexpr double options_pixel_noise = 1.0;

// ---- Statistics ------------------------------------------------------------
struct Accumulator {
  double sum = 0.0;
  double sum_sq = 0.0;
  long n = 0;
  void add(double v) {
    sum += v;
    sum_sq += v * v;
    ++n;
  }
  double mean() const { return n > 0 ? sum / n : 0.0; }
  double rms() const { return n > 0 ? std::sqrt(sum_sq / n) : 0.0; }
};

// ---- 1. The Jacobian -------------------------------------------------------
void testJacobian() {
  Rig rig;
  RelativeStateFilter filter(simConfig());
  const Truth truth = truthAt(7.0);

  std::mt19937 rng(1);
  CornerObservation observation;
  observationAt(rig, truth, 0.0, rng, observation, truth.attitude);

  const Eigen::Vector3d p0 = truth.position + Eigen::Vector3d(0.08, -0.05, 0.03);
  const Eigen::Vector3d v0(0.2, -0.1, -0.09);
  const double psi0 = rig.platform_yaw + 0.04;

  filter.initialize(0.0, p0, v0, psi0);
  Eigen::VectorXd innovation0;
  Eigen::MatrixXd H;
  const bool ok = filter.cornerModel(observation, innovation0, H);

  const double delta = 1e-6;
  Eigen::MatrixXd H_numeric = Eigen::MatrixXd::Zero(H.rows(), H.cols());
  for (int j = 0; j < RelativeStateFilter::kStateDim; ++j) {
    Eigen::Vector3d p = p0;
    Eigen::Vector3d v = v0;
    Eigen::Vector3d bias = Eigen::Vector3d::Zero();
    Eigen::Vector3d camera_bias = Eigen::Vector3d::Zero();
    double psi = psi0;
    if (j < 3) {
      p(j) += delta;
    } else if (j < 6) {
      v(j - 3) += delta;
    } else if (j == 6) {
      psi += delta;
    } else if (j < 10) {
      bias(j - 7) += delta;  // must not move the projection at all
    } else {
      camera_bias(j - 10) += delta;  // b_cam: moves it exactly like the mounting does
    }
    filter.initialize(0.0, p, v, psi, bias, camera_bias);
    Eigen::VectorXd innovation;
    Eigen::MatrixXd unused;
    filter.cornerModel(observation, innovation, unused);
    // innovation = z - h(x), so dh/dx = -(d innovation / dx).
    H_numeric.col(j) = -(innovation - innovation0) / delta;
  }

  const double error = (H - H_numeric).cwiseAbs().maxCoeff();
  const double scale = H.cwiseAbs().maxCoeff();
  char detail[160];
  std::snprintf(detail, sizeof(detail), "max |H - H_num| = %.2e  (|H|max = %.1f, %d rows)", error,
                scale, static_cast<int>(H.rows()));
  check(ok && error < 1e-4 * std::max(scale, 1.0), "corner Jacobian vs numerical difference",
        detail);
}

// ---- 1b. The attitude Jacobian ---------------------------------------------
// The block that turns attitude uncertainty into correlated pixel noise. It is
// worth checking numerically for the same reason as H: get it wrong and the
// filter is confidently wrong rather than obviously broken.
void testAttitudeJacobian() {
  Rig rig;
  RelativeStateFilter filter(simConfig());
  const Truth truth = truthAt(9.0);
  std::mt19937 rng(4);
  CornerObservation observation;
  observationAt(rig, truth, 0.0, rng, observation, truth.attitude);

  const Eigen::Vector3d p0 = truth.position + Eigen::Vector3d(0.05, 0.02, -0.01);
  filter.initialize(0.0, p0, truth.velocity, rig.platform_yaw);
  Eigen::VectorXd innovation0;
  Eigen::MatrixXd H;
  Eigen::MatrixXd A;
  filter.cornerModel(observation, innovation0, H, &A);

  const double delta = 1e-6;
  Eigen::MatrixXd A_numeric = Eigen::MatrixXd::Zero(A.rows(), 3);
  for (int j = 0; j < 3; ++j) {
    Eigen::Vector3d axis = Eigen::Vector3d::Zero();
    axis(j) = 1.0;
    CornerObservation perturbed = observation;
    perturbed.R_world_body =
        observation.R_world_body * Eigen::AngleAxisd(delta, axis).toRotationMatrix();
    Eigen::VectorXd innovation;
    Eigen::MatrixXd unused;
    filter.cornerModel(perturbed, innovation, unused);
    A_numeric.col(j) = -(innovation - innovation0) / delta;
  }
  const double error = (A - A_numeric).cwiseAbs().maxCoeff();
  const double scale = A.cwiseAbs().maxCoeff();
  char detail[160];
  std::snprintf(detail, sizeof(detail), "max |A - A_num| = %.2e  (|A|max = %.0f px/rad)", error,
                scale);
  check(error < 1e-3 * std::max(scale, 1.0), "attitude Jacobian vs numerical difference", detail);
}

// ---- 2-3. One flight through the filter ------------------------------------
struct RunOptions {
  RelativeStateFilterConfig config = simConfig();
  // The rig's TRUE camera mounting minus the one the filter is told. Zero means a
  // perfectly calibrated camera, which is the case every synthetic rig in this
  // project has silently assumed and the case b_cam cannot be tested against.
  Eigen::Vector3d camera_body_error = Eigen::Vector3d::Zero();
  bool use_pixels = true;         // false: pose measurements (the bring-up mode)
  double measurement_latency = 0.08;
  bool honest_stamps = true;      // false: submit stale data as if it were current
  double pixel_noise = 1.0;
  double attitude_error_sigma = 0.010;  // [rad] per axis, correlated over seconds
  double pose_noise = 0.10;
  double outlier_fraction = 0.0;  // fraction of measurements corrupted
  double blackout_start = -1.0;   // stop delivering detections at this time [s]
  double blackout_end = -1.0;
  unsigned seed = 1;
};

struct RunResult {
  Accumulator position_error_xy;
  Accumulator position_error_z;
  Eigen::Vector3d mean_error = Eigen::Vector3d::Zero();
  // The component of the error along the direction of travel. This is the
  // signature of the P0 defect and the reason the plain mean is useless for it:
  // on a path that reverses, a lag bias averages to nothing in world axes while
  // remaining a systematic error at every instant.
  Accumulator along_track_error;
  Accumulator nees_position;   // 3-dof: consistent when the mean is ~3
  // Below half a metre the 0.6 m marker no longer fits in frame and only the
  // 0.16 m one is left: the case a pose solve handles worst and corner rows
  // handle by simply having fewer of them.
  Accumulator low_altitude_error_xy;
  Accumulator low_altitude_corners;
  double blackout_peak_error = 0.0;   // worst XY error while no tag was delivered [m]
  double blackout_peak_sigma_ratio = 0.0;
  double mean_normalised_nis = 0.0;
  long applied = 0;
  long rejected = 0;
  double yaw_error_final = 0.0;
  Eigen::Vector3d camera_bias_final = Eigen::Vector3d::Zero();
};

RunResult runFlight(const RunOptions &options) {
  Rig rig;
  rig.r_camera_body_true = rig.r_camera_body + options.camera_body_error;
  RelativeStateFilter filter(options.config);
  std::mt19937 rng(options.seed);
  std::normal_distribution<double> pose_noise(0.0, options.pose_noise);
  // EKF2 velocity, as measured in this project: a few cm/s, and correlated over
  // seconds rather than white. kVelocityCorrelation/kVelocityDrive give a
  // stationary sigma of 0.05 m/s with a ~2 s time constant; kVelocityWhite is the
  // per-sample part on top.
  std::normal_distribution<double> velocity_drive(0.0, 0.05 * std::sqrt(1.0 - 0.99 * 0.99));
  std::normal_distribution<double> velocity_white(0.0, 0.02);
  std::normal_distribution<double> range_noise(0.0, 0.02);
  std::uniform_real_distribution<double> uniform(0.0, 1.0);

  const double dt = 0.01;
  const double duration = 30.0;
  const double measurement_period = 1.0 / 15.0;

  // EKF2's velocity error is time-correlated, not white; an AR(1) with a 1 s time
  // constant is the cheapest way to make the test lie about it in the same
  // direction the real thing does. The attitude error is modelled the same way,
  // at options.attitude_error_sigma per axis.
  Eigen::Vector3d velocity_bias = Eigen::Vector3d::Zero();
  Eigen::Vector3d attitude_error = Eigen::Vector3d::Zero();
  std::normal_distribution<double> attitude_drive(
      0.0, options.attitude_error_sigma * std::sqrt(1.0 - 0.995 * 0.995));

  const Truth start = truthAt(0.0);
  filter.initialize(0.0, start.position + Eigen::Vector3d(0.5, -0.4, 0.05),
                    start.velocity, 0.0);

  struct Pending {
    double stamp;
    double release;
    CornerObservation observation;
    Eigen::Vector3d pose;
    bool is_outlier;
  };
  std::vector<Pending> in_flight;
  double next_measurement = 1.0;
  RunResult result;
  Eigen::Vector3d error_sum = Eigen::Vector3d::Zero();
  long error_samples = 0;

  // Step on an integer counter, not on an accumulated double: fmod() of a summed
  // float misses roughly half the sub-rate updates once the rounding error is
  // comparable with the tolerance, which silently halves the measurement rate the
  // test thinks it is providing.
  const int steps = static_cast<int>(duration / dt);
  for (int step = 1; step <= steps; ++step) {
    const double t = step * dt;
    const Truth truth = truthAt(t);
    filter.predict(t);

    attitude_error = 0.995 * attitude_error + Eigen::Vector3d(attitude_drive(rng),
                                                              attitude_drive(rng),
                                                              attitude_drive(rng));
    const Eigen::Matrix3d estimated_attitude =
        truth.attitude *
        Eigen::AngleAxisd(attitude_error.norm() + 1e-12,
                          (attitude_error + Eigen::Vector3d(1e-12, 0, 0)).normalized())
            .toRotationMatrix();

    // Navigation velocity at 50 Hz.
    if (step % 2 == 0) {
      velocity_bias = 0.99 * velocity_bias +
                      Eigen::Vector3d(velocity_drive(rng), velocity_drive(rng), velocity_drive(rng));
      const Eigen::Vector3d white(velocity_white(rng), velocity_white(rng), velocity_white(rng));
      filter.addVelocity(t, truth.velocity + velocity_bias + white);
    }
    // Rangefinder-aided altitude while the beam is out of its blind zone, and the
    // blind-zone bound at 5 Hz once it is inside it.
    if (step % 2 == 0 && truth.position(2) > 0.25) {
      filter.addRangeAltitude(t, truth.position(2) + range_noise(rng));
    } else if (truth.position(2) < 0.245) {
      filter.addAltitudeBounds(t, 0.0, 0.245);
    }

    // Detections: generated at t, delivered a latency later. A blackout window
    // stops them entirely, which is the tag-loss case the covariance is supposed
    // to describe.
    const bool blacked_out =
        options.blackout_start >= 0.0 && t >= options.blackout_start && t < options.blackout_end;
    if (t >= next_measurement && !blacked_out) {
      next_measurement += measurement_period;
      Pending pending;
      pending.stamp = t;
      pending.release = t + options.measurement_latency;
      pending.is_outlier = uniform(rng) < options.outlier_fraction;
      if (options.use_pixels) {
        if (observationAt(rig, truth, options.pixel_noise, rng, pending.observation,
                          estimated_attitude)) {
          if (truth.position(2) < 0.5) {
            result.low_altitude_corners.add(
                static_cast<double>(pending.observation.pixels.size()));
          }
          if (pending.is_outlier) {
            // A mis-decoded tag: the corner correspondences come back rotated by
            // one, which is what an orientation flip actually looks like.
            std::rotate(pending.observation.points_platform.begin(),
                        pending.observation.points_platform.begin() + 1,
                        pending.observation.points_platform.end());
          }
          in_flight.push_back(pending);
        }
      } else {
        pending.pose = truth.position + Eigen::Vector3d(pose_noise(rng), pose_noise(rng),
                                                        pose_noise(rng)) +
                       truth.position(2) * Eigen::Vector3d(attitude_error(1), -attitude_error(0),
                                                           0.0);
        if (pending.is_outlier) {
          pending.pose += Eigen::Vector3d(1.2, -0.9, 0.0);
        }
        in_flight.push_back(pending);
      }
    }

    for (auto it = in_flight.begin(); it != in_flight.end();) {
      if (it->release > t) {
        ++it;
        continue;
      }
      const double stamp = options.honest_stamps ? it->stamp : t;
      if (options.use_pixels) {
        filter.addCorners(stamp, it->observation);
      } else {
        filter.addPose(stamp, it->pose);
      }
      it = in_flight.erase(it);
    }

    // Score only once the filter has had a chance to converge.
    if (t > 3.0) {
      const Eigen::Vector3d error = filter.positionRelative() - truth.position;
      result.position_error_xy.add(error.head<2>().norm());
      result.position_error_z.add(error(2));
      error_sum += error;
      ++error_samples;
      const Eigen::Vector2d heading = truth.velocity.head<2>();
      if (heading.norm() > 0.05) {
        result.along_track_error.add(error.head<2>().dot(heading.normalized()));
      }
      if (truth.position(2) < 0.5) {
        result.low_altitude_error_xy.add(error.head<2>().norm());
      }
      if (blacked_out) {
        const double sigma_xy =
            std::sqrt(filter.covariance()(0, 0) + filter.covariance()(1, 1));
        result.blackout_peak_error = std::max(result.blackout_peak_error, error.head<2>().norm());
        result.blackout_peak_sigma_ratio =
            std::max(result.blackout_peak_sigma_ratio, error.head<2>().norm() / sigma_xy);
      }
      const Eigen::Matrix3d P = filter.covariance().block<3, 3>(0, 0);
      result.nees_position.add(error.dot(P.ldlt().solve(error)));
    }
  }

  result.mean_error = error_samples > 0 ? (error_sum / error_samples).eval() : Eigen::Vector3d::Zero();
  result.mean_normalised_nis = filter.meanNormalisedNIS();
  result.applied = filter.appliedCount();
  result.rejected = filter.rejectedCount();
  result.yaw_error_final = filter.platformYaw() - rig.platform_yaw;
  result.camera_bias_final = filter.cameraBias();
  return result;
}

void testPoseMode() {
  RunOptions options;
  options.use_pixels = false;
  Accumulator nis;
  Accumulator nees;
  Accumulator rms;
  for (unsigned seed = 1; seed <= 8; ++seed) {
    options.seed = seed;
    const RunResult run = runFlight(options);
    nis.add(run.mean_normalised_nis);
    nees.add(run.nees_position.mean());
    rms.add(run.position_error_xy.rms());
  }
  char detail[200];
  std::snprintf(detail, sizeof(detail), "NIS/dof %.2f (want ~1), NEES %.2f (want ~3), XY RMS %.1f cm",
                nis.mean(), nees.mean(), rms.mean() * 100.0);
  // Pose mode is the bring-up path, and its 10 cm measurement is a stand-in
  // rather than a modelled sensor, so it is held to a looser bound than the
  // pixel mode that actually flies.
  check(nis.mean() > 0.6 && nis.mean() < 1.6 && nees.mean() > 0.5 && nees.mean() < 8.0,
        "pose mode: consistency over 8 flights", detail);
}

void testPixelMode() {
  RunOptions options;
  options.use_pixels = true;
  Accumulator nis;
  Accumulator nees;
  Accumulator rms;
  Accumulator yaw;
  Accumulator rejects;
  for (unsigned seed = 1; seed <= 8; ++seed) {
    options.seed = seed;
    const RunResult run = runFlight(options);
    nis.add(run.mean_normalised_nis);
    nees.add(run.nees_position.mean());
    rms.add(run.position_error_xy.rms());
    yaw.add(std::abs(run.yaw_error_final));
    const double total = static_cast<double>(run.applied + run.rejected);
    rejects.add(total > 0 ? run.rejected / total : 0.0);
  }
  char detail[240];
  std::snprintf(detail, sizeof(detail),
                "NIS/dof %.2f (~1), NEES %.2f (~3), XY RMS %.1f cm, yaw %.2f deg, %.0f%% gated out",
                nis.mean(), nees.mean(), rms.mean() * 100.0, yaw.mean() * 180.0 / M_PI,
                rejects.mean() * 100.0);
  // NEES of 3 would be exactly consistent; below it the covariance is
  // conservative, which is the safe direction and is where the tuning
  // deliberately sits (see velocity_bias_noise_density).
  check(nis.mean() > 0.6 && nis.mean() < 1.5 && nees.mean() > 0.4 && nees.mean() < 4.0,
        "pixel mode: consistency over 8 flights", detail);
  check(yaw.mean() < 0.02, "pixel mode: platform yaw observable",
        "final |psi_pf - truth| averaged over 8 flights");
}

// ---- 4. The P0 defect ------------------------------------------------------
void testLatencyCompensation() {
  Accumulator honest;
  Accumulator naive;
  Accumulator honest_rms;
  Accumulator naive_rms;
  for (unsigned seed = 1; seed <= 8; ++seed) {
    RunOptions options;
    options.seed = seed;
    options.honest_stamps = true;
    const RunResult with_stamp = runFlight(options);
    honest.add(with_stamp.along_track_error.mean());
    honest_rms.add(with_stamp.position_error_xy.rms());
    options.honest_stamps = false;
    const RunResult without = runFlight(options);
    naive.add(without.along_track_error.mean());
    naive_rms.add(without.position_error_xy.rms());
  }
  char detail[220];
  std::snprintf(detail, sizeof(detail),
                "along-track bias %+.2f cm with the stamp, %+.2f cm without; XY RMS %.1f vs %.1f cm",
                honest.mean() * 100.0, naive.mean() * 100.0, honest_rms.mean() * 100.0,
                naive_rms.mean() * 100.0);
  check(std::abs(honest.mean()) < std::abs(naive.mean()) - 0.005,
        "80 ms latency: rewind removes the motion bias", detail);
}

// ---- 5. Gating -------------------------------------------------------------
void testGating() {
  RunOptions clean;
  clean.seed = 3;
  const RunResult without = runFlight(clean);

  RunOptions dirty = clean;
  dirty.outlier_fraction = 0.15;
  const RunResult with = runFlight(dirty);

  char detail[220];
  std::snprintf(detail, sizeof(detail),
                "15%% corrupted: %ld rejected of %ld, XY RMS %.1f cm vs %.1f cm clean",
                with.rejected, with.applied + with.rejected, with.position_error_xy.rms() * 100.0,
                without.position_error_xy.rms() * 100.0);
  check(with.rejected > 0 && with.position_error_xy.rms() < 3.0 * without.position_error_xy.rms(),
        "chi-squared gate: outliers rejected, estimate holds", detail);
}

// ---- 5b. Tag loss ----------------------------------------------------------
// The covariance is the failsafe's input (§07 / item 5), so what it does when the
// measurements stop matters as much as what it does when they arrive. It cannot
// be exactly right here -- the drift it is describing is correlated and this
// filter models it as a random walk -- but it must not be optimistic.
void testTagLoss() {
  Accumulator peak_error;
  Accumulator peak_ratio;
  for (unsigned seed = 1; seed <= 8; ++seed) {
    RunOptions options;
    options.seed = seed;
    options.blackout_start = 12.0;
    options.blackout_end = 16.0;
    const RunResult run = runFlight(options);
    peak_error.add(run.blackout_peak_error);
    peak_ratio.add(run.blackout_peak_sigma_ratio);
  }
  char detail[200];
  std::snprintf(detail, sizeof(detail), "4 s without a tag: drifts %.0f cm, worst %.1f sigma",
                peak_error.mean() * 100.0, peak_ratio.mean());
  check(peak_ratio.mean() < 3.5, "tag loss: covariance still bounds the error", detail);
}

// ---- 5c. Partial visibility ------------------------------------------------
void testPartialVisibility() {
  Accumulator low_error;
  Accumulator corners;
  for (unsigned seed = 1; seed <= 8; ++seed) {
    RunOptions options;
    options.seed = seed;
    const RunResult run = runFlight(options);
    low_error.add(run.low_altitude_error_xy.rms());
    corners.add(run.low_altitude_corners.mean());
  }
  char detail[200];
  std::snprintf(detail, sizeof(detail), "below 0.5 m: %.1f corners per update, XY RMS %.1f cm",
                corners.mean(), low_error.mean() * 100.0);
  // The bound is 6 cm rather than 3 because the rig's camera now sits where the SDF
  // puts it, 0.10 m below the body origin instead of 0.03. That is 7 cm closer to
  // the pad, so the 0.16 m marker leaves the frame at 0.19 m of body height rather
  // than 0.12 m, and the profile's last 4 cm are genuinely measurement-free. The
  // content of this check is the corner count -- that losing the big marker does
  // not stop the update -- and the error bound is a sanity limit on the tail.
  check(corners.mean() < 8.0 && low_error.mean() < 0.06,
        "one tag out of frame: the rest still updates", detail);
}

// ---- 5d. Recovery from a confidently wrong estimate -------------------------
// The failure this filter actually had in flight: the gate is a one-way door.
// Start it badly wrong with no bootstrap, so every measurement is rejected, and
// check that it lets itself back in rather than starving.
void testGateRecovery() {
  Rig rig;
  RelativeStateFilterConfig config = simConfig();
  config.bootstrap_updates = 0;
  RelativeStateFilter filter(config);
  std::mt19937 rng(7);

  const Truth start = truthAt(0.0);
  // A metre out and a radian of platform yaw wrong: exactly the shape of a
  // filter that has drifted, or of a platform-frame convention rotated by a right
  // angle on the real detector.
  filter.initialize(0.0, start.position + Eigen::Vector3d(1.0, -0.8, 0.0), start.velocity,
                    rig.platform_yaw + 1.0);

  double recovered_at = -1.0;
  const double dt = 0.01;
  double next_measurement = 0.0;
  for (int step = 1; step <= 1500; ++step) {
    const double t = step * dt;
    const Truth truth = truthAt(t);
    filter.predict(t);
    if (step % 2 == 0) {
      filter.addVelocity(t, truth.velocity);
    }
    if (t >= next_measurement) {
      next_measurement += 1.0 / 15.0;
      CornerObservation observation;
      if (observationAt(rig, truth, options_pixel_noise, rng, observation, truth.attitude)) {
        filter.addCorners(t, observation);
      }
    }
    const double error = (filter.positionRelative() - truth.position).head<2>().norm();
    if (recovered_at < 0.0 && error < 0.05 && std::abs(filter.platformYaw() - rig.platform_yaw) <
                                                  0.05) {
      recovered_at = t;
    }
  }
  char detail[200];
  std::snprintf(detail, sizeof(detail),
                "1 m and 57 deg wrong with no bootstrap: back inside 5 cm after %.1f s",
                recovered_at);
  check(recovered_at > 0.0 && recovered_at < 6.0, "gate lockout is recoverable", detail);
}

// ---- 5e. b_cam: the camera mounting as a state ------------------------------
// The question is not "does it converge" but "is it OBSERVABLE on this mission",
// and the answer turns out to be no -- for a reason worth writing down.
//
// The pixels see the camera position, p + R_wb (r_nom + b_cam). A world-frame
// position error and a body-frame mounting error therefore produce the SAME
// pixels, and only the vehicle's own rotation separates them: b_cam turns with
// the body, p does not. Range diversity does nothing for it, which is where the
// original argument for this state went wrong -- a descent scales the pixel
// effect of BOTH errors identically.
//
// A landing barely rotates. Yaw is pinned to the platform heading by project
// constraint, and the tilt in wind is a few degrees, so the separation available
// is (R_wb - I) b_cam ~ 0.05 * 0.03 m, about a millimetre and a half. The test
// below measures exactly that: no convergence on the landing profile, clean
// convergence once the vehicle is allowed to yaw.
void testCameraBias() {
  const Eigen::Vector3d error(0.03, -0.02, 0.02);  // what a drawing gets you

  struct Outcome {
    Accumulator horizontal, vertical, low_altitude_error;
  };
  auto sweep = [&](double yaw_amplitude, const Eigen::Vector3d &prior) {
    Outcome outcome;
    g_yaw_amplitude = yaw_amplitude;
    for (unsigned seed = 1; seed <= 6; ++seed) {
      RunOptions options;
      options.seed = seed;
      options.camera_body_error = error;
      options.config.initial_camera_bias_sigma = prior;
      options.config.estimate_camera_bias = prior.norm() > 0.0;
      const RunResult run = runFlight(options);
      const Eigen::Vector3d remaining = run.camera_bias_final - error;
      outcome.horizontal.add(remaining.head<2>().norm());
      outcome.vertical.add(std::abs(remaining(2)));
      outcome.low_altitude_error.add(run.low_altitude_error_xy.rms());
    }
    g_yaw_amplitude = 0.08;
    return outcome;
  };

  const Eigen::Vector3d shipped(0.0, 0.0, 0.03);   // boresight only
  const Eigen::Vector3d all_axes(0.03, 0.03, 0.03);
  const Eigen::Vector3d none(0.0, 0.0, 0.0);

  const Outcome boresight = sweep(0.08, shipped);
  const Outcome lateral_too = sweep(0.08, all_axes);
  const Outcome lateral_yawing = sweep(1.0, all_axes);
  const Outcome assumed = sweep(0.08, none);

  char detail[240];
  std::snprintf(detail, sizeof(detail),
                "%.1f cm of a %.1f cm boresight error left, on the landing profile, no manoeuvre",
                boresight.vertical.mean() * 100.0, std::abs(error(2)) * 100.0);
  check(boresight.vertical.mean() < 0.25 * std::abs(error(2)),
        "b_cam: the boresight offset IS observable", detail);

  std::snprintf(detail, sizeof(detail),
                "lateral: %.1f cm of %.1f cm left at +-5 deg yaw, %.1f cm at +-57 deg",
                lateral_too.horizontal.mean() * 100.0, error.head<2>().norm() * 100.0,
                lateral_yawing.horizontal.mean() * 100.0);
  check(lateral_too.horizontal.mean() > 0.6 * error.head<2>().norm(),
        "b_cam: the lateral offset is not, without rotation", detail);

  std::snprintf(detail, sizeof(detail),
                "below 0.5 m: %.1f cm boresight-only, %.1f cm all three axes, %.1f cm assuming",
                boresight.low_altitude_error.mean() * 100.0,
                lateral_too.low_altitude_error.mean() * 100.0,
                assumed.low_altitude_error.mean() * 100.0);
  // The shipped configuration must not be worse than assuming the mounting, and
  // estimating the unobservable axes must be visibly worse than not -- which is
  // the whole reason the prior is per-axis rather than a single number.
  check(boresight.low_altitude_error.mean() <= assumed.low_altitude_error.mean() &&
            lateral_too.low_altitude_error.mean() > boresight.low_altitude_error.mean(),
        "b_cam: estimating only what is observable pays", detail);
}

// ---- 6. The blind zone -----------------------------------------------------
void testBlindZoneCeiling() {
  RelativeStateFilter filter(simConfig());
  filter.initialize(0.0, Eigen::Vector3d(0.0, 0.0, 0.30), Eigen::Vector3d(0.0, 0.0, -0.4), 0.0);

  // Descend for 8 s on dead reckoning alone, with the velocity measurement lying
  // about the descent -- the shape of the stalled run that reported 0.338 m after
  // descending from 0.300 m.
  double t = 0.0;
  for (int i = 0; i < 800; ++i) {
    t += 0.01;
    filter.predict(t);
    filter.addVelocity(t, Eigen::Vector3d(0.0, 0.0, 0.02));
  }
  const double drifted = filter.positionRelative()(2);

  for (int i = 0; i < 40; ++i) {
    t += 0.2;
    filter.predict(t);
    filter.addVelocity(t, Eigen::Vector3d(0.0, 0.0, 0.02));
    filter.addAltitudeBounds(t, 0.0, 0.245);
  }
  const double bounded = filter.positionRelative()(2);

  char detail[200];
  std::snprintf(detail, sizeof(detail), "drifted to %.3f m, ceiling pulled it to %.3f m", drifted,
                bounded);
  check(drifted > 0.30 && bounded <= 0.245 + 1e-6, "blind zone: silence bounds the altitude",
        detail);

  // And it must leave an altitude that is already inside the interval alone.
  RelativeStateFilter low(simConfig());
  low.initialize(0.0, Eigen::Vector3d(0.0, 0.0, 0.12), Eigen::Vector3d::Zero(), 0.0);
  for (int i = 0; i < 20; ++i) {
    low.predict(0.2 * (i + 1));
    low.addAltitudeBounds(0.2 * (i + 1), 0.0, 0.245);
  }
  char detail_low[120];
  std::snprintf(detail_low, sizeof(detail_low), "0.120 m stayed at %.3f m",
                low.positionRelative()(2));
  check(std::abs(low.positionRelative()(2) - 0.12) < 1e-6,
        "blind zone: inside the interval, nothing moves", detail_low);

  // The other side, which is the one that broke a real-camera landing: sitting on
  // the pad while the navigation solution insists the vehicle is still going down.
  RelativeStateFilter sinking(simConfig());
  sinking.initialize(0.0, Eigen::Vector3d(0.0, 0.0, 0.15), Eigen::Vector3d(0.0, 0.0, -0.4), 0.0);
  double t_sink = 0.0;
  for (int i = 0; i < 400; ++i) {
    t_sink += 0.01;
    sinking.predict(t_sink);
    sinking.addVelocity(t_sink, Eigen::Vector3d(0.0, 0.0, -0.14));
    sinking.addAltitudeBounds(t_sink, 0.0, 0.245);
  }
  char detail_sink[160];
  std::snprintf(detail_sink, sizeof(detail_sink),
                "4 s of a -0.14 m/s velocity that is not real: held at %.3f m, not underground",
                sinking.positionRelative()(2));
  check(sinking.positionRelative()(2) > -1e-6, "blind zone: the pad is a floor too", detail_sink);
}

// ---- 7. Rewind exactness ---------------------------------------------------
// A measurement inserted late must leave the filter where it would have been had
// it arrived on time. If that is not exact, every NIS number above is measuring
// the approximation rather than the model.
void testRewindExactness() {
  Rig rig;
  std::mt19937 rng(11);
  const Truth truth = truthAt(5.0);
  CornerObservation observation;
  observationAt(rig, truth, 0.0, rng, observation, truth.attitude);

  auto build = [&](bool late) {
    RelativeStateFilter filter(simConfig());
    filter.initialize(0.0, truth.position + Eigen::Vector3d(0.2, 0.1, 0.02), truth.velocity, 0.1);
    if (!late) {
      filter.predict(0.10);
      filter.addCorners(0.10, observation);
      for (int i = 11; i <= 30; ++i) {
        filter.predict(0.01 * i);
        filter.addVelocity(0.01 * i, truth.velocity);
      }
    } else {
      for (int i = 10; i <= 30; ++i) {
        filter.predict(0.01 * i);
        if (i > 10) {
          filter.addVelocity(0.01 * i, truth.velocity);
        }
      }
      filter.addCorners(0.10, observation);  // same measurement, delivered 0.2 s late
    }
    return filter.state();
  };

  const RelativeStateFilter::StateVector in_order = build(false);
  const RelativeStateFilter::StateVector late = build(true);
  const double difference = (in_order - late).cwiseAbs().maxCoeff();
  char detail[160];
  std::snprintf(detail, sizeof(detail), "max state difference %.2e after a 0.2 s rewind",
                difference);
  check(difference < 1e-9, "rewind reproduces in-order processing exactly", detail);
}

// ---- 8. The raw beam -------------------------------------------------------
// The tilt correction and the lever arm, which is the arithmetic that was silently
// zero inside EKF2 for the whole project and cost 14.5 cm of altitude bias.
void testRangeGeometry() {
  landing::RangeGeometry geometry;  // 0.10 m forward, 0.145 m below the body origin

  // Level: the beam reads short of the body height by exactly the lever arm.
  const landing::RangeAltitude level =
      landing::rangeToAltitude(0.155, Eigen::Matrix3d::Identity(), geometry, 0.01);
  char detail[200];
  std::snprintf(detail, sizeof(detail), "beam 0.155 m level -> %.4f m (want 0.300)",
                level.altitude);
  check(level.valid && std::abs(level.altitude - 0.300) < 1e-9,
        "range geometry: lever arm at level", detail);

  // Tilted 10 degrees, with the vehicle truly at 1.0 m: the slant range is longer,
  // and the correction has to give the altitude back.
  const double tilt = 10.0 * M_PI / 180.0;
  const Eigen::Matrix3d R_tilt =
      Eigen::AngleAxisd(tilt, Eigen::Vector3d::UnitY()).toRotationMatrix();
  const double truth = 1.0;
  const double lever_z = (R_tilt * geometry.r_sensor_body)(2);
  const double slant = (truth + lever_z) / std::cos(tilt);  // what the beam would read
  const landing::RangeAltitude tilted = landing::rangeToAltitude(slant, R_tilt, geometry, 0.01);
  std::snprintf(detail, sizeof(detail), "10 deg, beam %.4f m -> %.4f m (want %.3f), sigma %.3f m",
                slant, tilted.altitude, truth, tilted.sigma);
  check(tilted.valid && std::abs(tilted.altitude - truth) < 1e-9,
        "range geometry: tilt correction", detail);

  // Sigma grows with range and with tilt, and never below the fixed floor.
  const landing::RangeAltitude near_beam =
      landing::rangeToAltitude(0.5, Eigen::Matrix3d::Identity(), geometry, 0.01);
  const landing::RangeAltitude far_beam =
      landing::rangeToAltitude(3.0, Eigen::Matrix3d::Identity(), geometry, 0.01);
  std::snprintf(detail, sizeof(detail), "sigma %.3f m at 0.5 m, %.3f m at 3 m, %.3f m at 10 deg",
                near_beam.sigma, far_beam.sigma, tilted.sigma);
  check(far_beam.sigma > near_beam.sigma && tilted.sigma > 0.0,
        "range geometry: sigma scales with range", detail);

  // Past the tilt limit it refuses rather than returning a number built on a
  // flat-ground assumption that no longer holds.
  const Eigen::Matrix3d R_steep =
      Eigen::AngleAxisd(30.0 * M_PI / 180.0, Eigen::Vector3d::UnitY()).toRotationMatrix();
  const landing::RangeAltitude steep = landing::rangeToAltitude(1.2, R_steep, geometry, 0.01);
  check(!steep.valid, "range geometry: refuses past the tilt limit", "30 deg > 20 deg limit");

  // And the blind-zone ceiling is the same arithmetic at the sensor's minimum.
  const double ceiling = landing::blindZoneCeiling(0.1, Eigen::Matrix3d::Identity(), geometry);
  std::snprintf(detail, sizeof(detail), "minimum 0.1 m -> ceiling %.4f m (want 0.245)", ceiling);
  check(std::abs(ceiling - 0.245) < 1e-9, "range geometry: blind-zone ceiling derived", detail);
}

}  // namespace

// ---- 9. The tag-loss ladder (item 5, §07) ----------------------------------
// The failsafe's decision function, checked without a simulator. Every case here
// is one a SITL run can only reach by accident, and two of them are the
// constraints that must never be violated.
void testTagLossLadder() {
  const TagLossThresholds t;  // the shipped thresholds

  auto tier = [&t](double age, double sigma, double height, double xy_error,
                   int attempts = 0, bool acquired = true) {
    TagLossInputs in;
    in.age = age;
    in.sigma_xy = sigma;
    in.height = height;
    in.xy_error = xy_error;
    in.attempts_used = attempts;
    in.ever_acquired = acquired;
    return tagLossTier(in, t);
  };

  // Before the first detection the ladder is disarmed: the approach is searching,
  // not coasting, and its age is infinite by construction.
  const double never = std::numeric_limits<double>::infinity();
  check(tier(never, 0.0, 3.0, 0.0, 0, false) == TagLossTier::kCoast,
        "tag loss: disarmed before the tag is ever acquired",
        "age inf, never acquired -> COAST (the approach owns the search)");

  // A blink is not a failure, at any height.
  check(tier(0.1, 0.05, 3.0, 0.1) == TagLossTier::kCoast &&
            tier(0.1, 0.05, 0.5, 0.05) == TagLossTier::kCoast,
        "tag loss: a blink is still a coast", "0.1 s at 3.0 m and at 0.5 m -> COAST");

  // The altitude scaling, which is the whole point of using sigma rather than a
  // clock. The SAME 0.5 s outage with the SAME covariance is a coast at 3 m and a
  // hold at the commit altitude, because the cone it is descending through has
  // narrowed from 0.95 m to 0.14 m.
  const double sigma_at_half_second = 0.0514;  // measured on this filter
  const TagLossTier high = tier(0.5, sigma_at_half_second, 3.0, 0.10);
  const TagLossTier low = tier(0.5, sigma_at_half_second, 0.35, 0.06);
  char detail[220];
  std::snprintf(detail, sizeof(detail),
                "0.5 s / sigma %.3f m: %s at 3.0 m (cone %.2f m), %s at 0.35 m (cone %.2f m)",
                sigma_at_half_second, high == TagLossTier::kCoast ? "COAST" : "HOLD",
                t.cone_slope * 3.0 + t.cone_radius_min,
                low == TagLossTier::kCoast ? "COAST" : "HOLD",
                t.cone_slope * 0.35 + t.cone_radius_min);
  check(high == TagLossTier::kCoast && low == TagLossTier::kHold,
        "tag loss: the same age means different things at different heights", detail);

  // Nothing coasts for ever, however wide the cone -- and the ceiling has to
  // leave room for a Hold before the climb, or the ladder skips a rung.
  check(tier(t.coast_max_seconds + 0.01, 0.01, 3.0, 0.0) == TagLossTier::kHold &&
            t.coast_max_seconds < t.reacquire_seconds,
        "tag loss: the coast has a ceiling, and Hold is reachable under it",
        "1.01 s dead centre under a 0.95 m cone -> HOLD, before the 1.5 s climb");

  // §07's clock thresholds still bound the upper tiers.
  check(tier(1.6, 0.07, 3.0, 0.10) == TagLossTier::kReacquire &&
            tier(5.1, 0.11, 3.0, 0.10) == TagLossTier::kAbort,
        "tag loss: §07's clock thresholds bound the upper tiers",
        "1.6 s -> REACQUIRE, 5.1 s -> ABORT at 3 m");

  // Geometry can raise Hold to Reacquire before the clock does: a tag that cannot
  // be in frame from here is not going to be reacquired by waiting.
  const TagLossTier out = tier(0.6, 0.10, 0.8, 1.4);
  std::snprintf(detail, sizeof(detail), "1.4 m off centre at 0.8 m: footprint %.2f m -> %s",
                t.footprint_slope * 0.8, out == TagLossTier::kReacquire ? "REACQUIRE" : "other");
  check(out == TagLossTier::kReacquire, "tag loss: out of the footprint climbs early", detail);
  // ... and does not, when the tag is comfortably inside it.
  check(tier(1.2, 0.05, 3.0, 0.20) == TagLossTier::kHold,
        "tag loss: inside the footprint, altitude buys nothing",
        "1.2 s, 0.20 m off centre at 3 m (footprint 3.57 m) -> HOLD, no climb");

  // Attempts are capped, and running out PARKS THE LADDER AT HOLD rather than
  // aborting. The old behaviour turned an exhausted budget into an abort in the
  // same cycle the geometry raised Hold to Reacquire, which is how every hardware
  // landing of 12 Sep ended with a tag that was 0.3-1.0 s stale.
  check(tier(1.6, 0.07, 3.0, 0.10, t.max_attempts + 1) == TagLossTier::kHold,
        "tag loss: an exhausted attempt budget holds, it does not abort",
        "4 attempts used of 3 at 1.6 s -> HOLD (was ABORT)");

  // ABORT is a decision about TIME. Geometry and the budget cannot reach it; only
  // a tag that has genuinely been gone for abort_seconds can.
  check(tier(t.abort_seconds + 0.1, 0.11, 3.0, 0.10, t.max_attempts + 1) == TagLossTier::kAbort,
        "tag loss: a sustained loss still aborts with the budget spent",
        "5.1 s and 4 attempts of 3 -> ABORT");

  // The flight this change is for, replayed with the REAL camera's footprint
  // slope rather than the default: bag 2 of 12 Sep, 0.43 m up, 0.07 m off
  // centre, sigma 0.049 m, 1.0 s stale, budget spent. The T2's slope is 0.344
  // (measured), so the footprint at that height is 0.148 m and the reach is
  // 0.168 m -- the geometry rung genuinely fires, and the old code turned that
  // into an ABORT on an aircraft 13 cm from committing.
  //
  // The default slope is 1.19, SITL's, under which this case cannot arise at
  // all; using it here would make the test pass for the wrong reason.
  TagLossThresholds hw = t;
  hw.footprint_slope = 0.344;
  TagLossInputs bag2_in;
  bag2_in.age = 1.0;
  bag2_in.sigma_xy = 0.049;
  bag2_in.height = 0.43;
  bag2_in.xy_error = 0.07;
  bag2_in.attempts_used = hw.max_attempts + 1;
  bag2_in.ever_acquired = true;
  const TagLossTier bag2 = tagLossTier(bag2_in, hw);
  std::snprintf(detail, sizeof(detail),
                "slope 0.344: reach %.3f m vs footprint %.3f m at 0.43 m, budget spent -> %s",
                bag2_in.xy_error + hw.sigma_margin * bag2_in.sigma_xy,
                hw.footprint_slope * bag2_in.height,
                bag2 == TagLossTier::kAbort ? "ABORT" : "HOLD");
  check(bag2_in.xy_error + hw.sigma_margin * bag2_in.sigma_xy >
            hw.footprint_slope * bag2_in.height && bag2 == TagLossTier::kHold,
        "tag loss: out of the footprint near the ground holds, it does not abort", detail);

  // THE TWO CONSTRAINTS. Below the commit height both markers are out of frame in
  // every landing, so the terminal phase is permanently "tag lost": the ladder
  // must never climb there and must never abort there, at any age at all.
  bool never_climbs = true;
  bool never_aborts = true;
  for (double height = 0.0; height < t.no_escalation_below; height += 0.01) {
    for (double age : {0.4, 1.6, 5.1, 60.0, never}) {
      for (double sigma : {0.0, 0.05, 0.5, 5.0}) {
        for (int attempts = 0; attempts <= t.max_attempts + 2; ++attempts) {
          const TagLossTier got = tier(age, sigma, height, 0.5 * height + sigma, attempts);
          if (got == TagLossTier::kReacquire) never_climbs = false;
          if (got == TagLossTier::kAbort) never_aborts = false;
        }
      }
    }
  }
  std::snprintf(detail, sizeof(detail),
                "every height below %.2f m x {0.4, 1.6, 5.1, 60 s, never} x sigma to 5 m x "
                "attempts to %d: no REACQUIRE, no ABORT",
                t.no_escalation_below, t.max_attempts + 2);
  check(never_climbs && never_aborts,
        "tag loss: below the commit height it can neither climb nor abort", detail);
}

// ---- 9b. What the ladder's thresholds are calibrated against ----------------
// The Coast->Hold boundary is a comparison between the filter's XY sigma and the
// descent cone, so a change to the filter that alters how fast the covariance
// grows silently retunes the failsafe. Pin the growth here, where it is cheap to
// see, rather than discovering it in a flight.
void testTagLossSigmaGrowth() {
  RelativeStateFilter filter(simConfig());
  filter.initialize(0.0, Eigen::Vector3d(0.0, 0.0, 1.5), Eigen::Vector3d::Zero(), 0.0);
  // Converge it the way a tracking flight would, then take the tag away while the
  // navigation velocity and the beam keep arriving -- which is what an occlusion
  // actually looks like to this filter.
  for (int step = 1; step <= 400; ++step) {
    const double t = step * 0.01;
    filter.predict(t);
    if (step % 2 == 0) {
      filter.addVelocity(t, Eigen::Vector3d::Zero());
      filter.addRangeAltitude(t, 1.5);
    }
    if (step % 7 == 0) {
      filter.addPose(t, Eigen::Vector3d(0.0, 0.0, 1.5));
    }
  }
  const double converged = filter.positionStdDev().head<2>().norm();
  double at_coast_min = 0.0, at_coast_max = 0.0, at_abort = 0.0;
  for (int step = 401; step <= 1000; ++step) {
    const double t = step * 0.01;
    filter.predict(t);
    if (step % 2 == 0) {
      filter.addVelocity(t, Eigen::Vector3d::Zero());
      filter.addRangeAltitude(t, 1.5);
    }
    const double outage = t - 4.0;
    if (std::abs(outage - 0.3) < 5e-3) at_coast_min = filter.positionStdDev().head<2>().norm();
    if (std::abs(outage - 1.0) < 5e-3) at_coast_max = filter.positionStdDev().head<2>().norm();
    if (std::abs(outage - 5.0) < 5e-3) at_abort = filter.positionStdDev().head<2>().norm();
  }
  char detail[220];
  std::snprintf(detail, sizeof(detail),
                "XY sigma %.3f m converged -> %.3f m at 0.3 s -> %.3f m at 1 s -> %.3f m at 5 s",
                converged, at_coast_min, at_coast_max, at_abort);
  // What the ladder needs from this growth rate, at both ends of the descent.
  // High up the uncertainty must be NEGLIGIBLE against the cone, so the clock
  // ceiling is what bounds coasting there and the aircraft is not stopped by a
  // covariance that means nothing at 3 m. At the commit altitude it must be
  // COMPARABLE with the cone, so the geometry is what bounds it and a few
  // centimetres of real offset is enough to stop the descent. If the filter ever
  // grows its covariance much faster or much slower, the ladder still runs but
  // its two rungs stop being the ones §07 describes -- so pin the ratio, not the
  // metres.
  const TagLossThresholds thresholds;
  const double cone_high = thresholds.cone_slope * 3.0 + thresholds.cone_radius_min;
  const double cone_low = thresholds.cone_slope * 0.30 + thresholds.cone_radius_min;
  const double reach = 2.0 * at_coast_max;
  const bool negligible_high = reach < 0.25 * cone_high;
  const bool comparable_low = reach > 0.50 * cone_low;
  std::snprintf(detail + std::strlen(detail), sizeof(detail) - std::strlen(detail),
                "; 2 sigma at the ceiling = %.0f%% of the 3 m cone, %.0f%% of the 0.30 m cone",
                100.0 * reach / cone_high, 100.0 * reach / cone_low);
  check(converged < 0.10 && at_abort < 0.25 && negligible_high && comparable_low,
        "tag loss: sigma growth still straddles the cone the ladder compares it to", detail);
}

int main() {
  std::printf("\nrelative_state_filter -- offline checks\n\n");
  testJacobian();
  testAttitudeJacobian();
  testRewindExactness();
  testPoseMode();
  testPixelMode();
  testLatencyCompensation();
  testGating();
  testTagLoss();
  testPartialVisibility();
  testGateRecovery();
  testCameraBias();
  testBlindZoneCeiling();
  testRangeGeometry();
  testTagLossLadder();
  testTagLossSigmaGrowth();
  std::printf("\n%s (%d failure%s)\n\n", g_failures == 0 ? "PASS" : "FAIL", g_failures,
              g_failures == 1 ? "" : "s");
  return g_failures == 0 ? 0 : 1;
}
