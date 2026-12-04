#ifndef LANDING_LANDING_PARAMETERS_H
#define LANDING_LANDING_PARAMETERS_H

// Every parameter of the landing nodes, declared and read in one place
// (landing_parameters.cpp). Defaults here are the C++ defaults, which is what
// the hardware launch flies: it does NOT load config/uav_parameters/t2_param.yaml.

#include <map>
#include <string>

#include <eigen3/Eigen/Eigen>

#include "rclcpp/rclcpp.hpp"

#include "tiltrotor_stsmc_landing/landing/heading_planner.h"
#include "tiltrotor_stsmc_landing/landing/range_geometry.h"
#include "tiltrotor_stsmc_landing/landing/relative_state_filter.h"

namespace landing {

// Which estimate the guidance steers on. Both estimators always run and both
// are published, so one flight scores them in the same wind.
enum class EstimatorMode {
  kComplementary,  // fixed-gain filter on the detector's TF pose (TagPoseEstimator)
  kFilterPose,     // relative-state EKF fed the TF pose (bring-up)
  kFilterPixels,   // relative-state EKF fed the corner pixels (default)
};

// One marker of the platform layout, in platform axes. Must agree with the
// detector's own configuration (apriltag_ros_enhanced/cfg/tags_36h11.yaml).
struct TagLayout {
  std::string family;
  double size = 0.0;
  Eigen::Vector3d position = Eigen::Vector3d::Zero();
};

struct LandingParameters {
  // ---- Topics and frames -------------------------------------------------------
  // PX4 versioned topic names: the "_v<N>" suffix comes from the FIRMWARE's
  // message version and differs between releases. Subscribing to the wrong
  // name is silent, so check `ros2 topic list | grep fmu/out` on the vehicle.
  std::string status_topic = "/fmu/out/vehicle_status_v1";
  std::string local_position_topic = "/fmu/out/vehicle_local_position_v1";
  std::string detections_topic = "/apriltag/detections";
  std::string camera_info_topic = "/sensor/imager/camera_info";
  std::string camera_frame_id = "t2_cruza_vtol_0/camera_link/imager";
  std::string platform_frame_id = "platform";

  // ---- Camera and rangefinder mounting ------------------------------------------
  Eigen::Matrix3d R_body_camera = Eigen::Matrix3d::Identity();  // optical -> body FLU
  Eigen::Vector3d r_camera_body = Eigen::Vector3d(0.0, 0.0, -0.03);  // [m], body FLU
  RangeGeometry range_geometry;

  // ---- Estimation ------------------------------------------------------------------
  EstimatorMode estimator = EstimatorMode::kFilterPixels;
  std::string estimator_name = "ekf";
  RelativeStateFilterConfig filter;
  std::map<int, TagLayout> tag_layout;

  // ---- Reference generator (third-order, jerk-limited) --------------------------------
  // bandwidth 0 keeps the legacy low-pass-and-difference path.
  double reference_model_bandwidth = 0.0;  // [rad/s]
  double reference_model_damping = 1.0;
  double reference_model_max_jerk_xy = 8.0;  // [m/s^3]
  double reference_model_max_jerk_z = 4.0;   // [m/s^3]

  // ---- Phase 1: approach -------------------------------------------------------------
  double max_velocity_xy = 1.0;      // [m/s]
  double xy_error_threshold = 0.3;   // XY error that counts as "over the tag" [m]
  // Where the no-tag branch searches, in the LOCAL (odometry) frame. Equal to
  // the pad only when the vehicle took off from it.
  Eigen::Vector3d phase1_search_target = Eigen::Vector3d(0.0, 0.0, 3.0);

  // ---- Phase 2: vision descent on a cone ---------------------------------------------
  double phase2_max_velocity_xy = 0.5;      // [m/s]
  double phase2_max_velocity_z = 0.3;       // [m/s]
  double phase2_max_acceleration_xy = 0.8;  // [m/s^2]
  double phase2_max_acceleration_z = 0.3;   // [m/s^2]
  double cone_slope = 0.30;                 // cone radius per metre of height [m/m]
  // Ground radius the camera sees per metre of height. The default is the SITL
  // camera (99.7 deg HFOV); the real T2's is 0.344 (t2_hw_param.yaml).
  double camera_footprint_slope = 1.19;

  // ---- Phase 3: commit ------------------------------------------------------------
  // Commit below this altitude, which must sit above the rangefinder's blind
  // zone (its minimum range plus the lever arm) so the decision is taken on a
  // live measurement. Also the tag-loss ladder's no-escalation floor.
  double commit_altitude = 0.30;           // [m]
  double commit_descent_rate = 0.4;        // [m/s]
  double commit_max_acceleration_z = 0.0;  // ramp into the descent [m/s^2]; 0 = the Phase 2 cap
  // Keep steering XY at the pad while the tag is fresh (false = freeze XY).
  bool commit_steer_xy = false;
  // Aim upwind by this fraction of the drift predicted over the blind descent
  // (0 = the pad centre, 1 = the full prediction). Needs commit_steer_xy.
  double commit_wind_lead = 0.0;
  // The alignment timeout commits regardless of XY error; this refuses beyond
  // it [m] (0 = no limit), leaving the tag-loss ladder to decide.
  double commit_fallback_xy_max = 0.0;

  // ---- Heading (landing/heading_planner.h) ----------------------------------------
  // heading_mode: platform (0, every result before 1 Dec 2026) | fixed | wind | free.
  // fixed takes heading_fixed_deg (ENU), overridden by the HEADING_FIXED_DEG
  // environment variable when set (the harness's per-draw oracle: nose into the
  // true wind).
  HeadingPlannerConfig heading;
  std::string heading_mode_name = "platform";
  // Where the wind mode reads the wind force: the controller's estimate on
  // /landing/f_ext (observer), or the lean needed to hold station (lean, for
  // arms whose controller publishes no estimate, i.e. PX4).
  bool heading_from_lean = false;
  // lean_momentum: the lean corrected for the vehicle's own acceleration
  // (landing::LeanWindObserver), so a manoeuvre is not read as wind.
  bool heading_lean_momentum = false;
  double heading_lean_observer_gain = 1.0;  // [rad/s]
  // Hold the heading from the start of the descent (Phase 2) instead of from the
  // commit: it is chosen in the settled hold, and nothing near the ground can
  // then turn the aircraft through its own reaction to a gust.
  bool heading_freeze_at_descent = false;
  // The lean alone misses the force a tiltrotor makes with its NACELLES: PX4's
  // airframe holds station facing the wind with forward tilt (VT_FWD_THRUST_EN),
  // fuselage level. So the lean source rebuilds the thrust vector from PX4's
  // own outputs on /fmu/out/actuator_{motors,servos}: rotors 0 and 1 tilt on
  // these servo indices (SITL 4/5 after the four surfaces; hardware 3/4), over
  // [tilt_min, tilt_max] deg; rotor 2 does not tilt. Thrust ~ command^2.
  int heading_tilt_servo_a = 4;
  int heading_tilt_servo_b = 5;
  double heading_tilt_min_deg = -7.0;
  double heading_tilt_max_deg = 90.0;
  // PX4 arm only: a disturbance-observer feedforward. The momentum observer on
  // PX4's thrust vector (the same rebuild as the lean heading source, same form
  // as the controllers' own observers) estimates the horizontal external force,
  // and -f_hat/m is added to the TrajectorySetpoint acceleration, which PX4's
  // position controller uses as feedforward. Off = bit-exact.
  bool px4_wind_feedforward = false;
  double px4_wind_feedforward_gain = 1.0;          // observer bandwidth [rad/s]
  double px4_wind_feedforward_max_fraction = 0.6;  // |f_hat| <= this x m g
  // Phase 1 waits at most this long, once airborne, for the heading to settle
  // before it lets the descent start anyway [s].
  double heading_settle_timeout = 30.0;
};

// Declares every landing parameter on `node`, reads it, and logs the summary
// lines the harnesses expect.
LandingParameters loadLandingParameters(rclcpp::Node &node);

}  // namespace landing

#endif  // LANDING_LANDING_PARAMETERS_H
