#include "tiltrotor_stsmc_landing/landing/landing_parameters.h"

#include <cmath>
#include <cstdlib>
#include <vector>

#include "tiltrotor_stsmc_landing/common/camera_extrinsics.h"

namespace landing {

namespace {

constexpr const char *kPrefix = "landing_parameters.";

double declareDouble(rclcpp::Node &node, const std::string &name, double default_value) {
  return node.declare_parameter(kPrefix + name, default_value);
}

}  // namespace

LandingParameters loadLandingParameters(rclcpp::Node &node) {
  LandingParameters p;
  const rclcpp::Logger logger = node.get_logger();

  // ---- Topics and frames ----------------------------------------------------------
  p.status_topic = node.declare_parameter("topics_names.status_topic", p.status_topic);
  p.local_position_topic =
      node.declare_parameter("topics_names.local_position_topic", p.local_position_topic);
  p.detections_topic =
      node.declare_parameter(std::string(kPrefix) + "detections_topic", p.detections_topic);
  p.camera_info_topic =
      node.declare_parameter(std::string(kPrefix) + "camera_info_topic", p.camera_info_topic);
  p.camera_frame_id =
      node.declare_parameter(std::string(kPrefix) + "camera_frame_id", p.camera_frame_id);
  p.platform_frame_id =
      node.declare_parameter(std::string(kPrefix) + "platform_frame_id", p.platform_frame_id);

  // ---- Camera: built from the same parameters and helper as extrinsic_check_node ----
  const double camera_rotation_z_deg = declareDouble(node, "camera_rotation_z_deg", 90.0);
  const double camera_rotation_x_deg = declareDouble(node, "camera_rotation_x_deg", 180.0);
  p.R_body_camera = px4_offboard::bodyFromCameraOptical(camera_rotation_z_deg, camera_rotation_x_deg);
  p.r_camera_body = Eigen::Vector3d(declareDouble(node, "camera_offset_body.x", 0.0),
                                    declareDouble(node, "camera_offset_body.y", 0.0),
                                    declareDouble(node, "camera_offset_body.z", -0.03));

  // ---- Rangefinder: must match EKF2_RNG_POS_X/Y/Z (FRD, so z negated). The mount
  // is off-centre because the centreline has no clear line of sight down.
  p.range_geometry.r_sensor_body =
      Eigen::Vector3d(declareDouble(node, "rangefinder_offset_body.x", 0.10),
                      declareDouble(node, "rangefinder_offset_body.y", 0.0),
                      declareDouble(node, "rangefinder_offset_body.z", -0.145));
  p.range_geometry.max_tilt = declareDouble(node, "rangefinder_max_tilt_deg", 20.0) * M_PI / 180.0;
  p.range_geometry.sigma_base = declareDouble(node, "rangefinder_sigma_base", 0.02);
  p.range_geometry.sigma_scale = declareDouble(node, "rangefinder_sigma_scale", 0.01);
  p.range_geometry.sigma_lever = declareDouble(node, "rangefinder_sigma_lever", 0.01);

  // ---- Reference generator ------------------------------------------------------------
  p.reference_model_bandwidth = declareDouble(node, "reference_model_bandwidth", 0.0);
  p.reference_model_damping = declareDouble(node, "reference_model_damping", 1.0);
  p.reference_model_max_jerk_xy = declareDouble(node, "reference_model_max_jerk_xy", 8.0);
  p.reference_model_max_jerk_z = declareDouble(node, "reference_model_max_jerk_z", 4.0);

  // ---- Guidance ------------------------------------------------------------------------
  p.max_velocity_xy = declareDouble(node, "max_velocity_xy", 1.0);
  p.xy_error_threshold = declareDouble(node, "xy_error_threshold", 0.3);
  p.phase1_search_target = Eigen::Vector3d(declareDouble(node, "phase1_target_x", 0.0),
                                           declareDouble(node, "phase1_target_y", 0.0),
                                           declareDouble(node, "phase1_target_z", 3.0));
  p.phase2_max_velocity_xy = declareDouble(node, "phase2_max_velocity_xy", 0.5);
  p.phase2_max_velocity_z = declareDouble(node, "phase2_max_velocity_z", 0.3);
  p.phase2_max_acceleration_xy = declareDouble(node, "phase2_max_acceleration_xy", 0.8);
  p.phase2_max_acceleration_z = declareDouble(node, "phase2_max_acceleration_z", 0.3);
  p.cone_slope = declareDouble(node, "cone_slope", 0.30);
  p.camera_footprint_slope = declareDouble(node, "camera_footprint_slope", 1.19);
  p.commit_altitude = declareDouble(node, "commit_altitude", 0.30);
  p.commit_descent_rate = declareDouble(node, "commit_descent_rate", 0.4);
  p.commit_max_acceleration_z = declareDouble(node, "commit_max_acceleration_z", 0.0);
  p.commit_steer_xy = node.declare_parameter(std::string(kPrefix) + "commit_steer_xy", false);
  p.commit_wind_lead = declareDouble(node, "commit_wind_lead", 0.0);
  p.commit_fallback_xy_max = declareDouble(node, "commit_fallback_xy_max", 0.0);
  RCLCPP_INFO(logger, "Guidance XY authority: phase1 %.2f m/s, phase2 %.2f m/s, phase2 accel %.2f m/s2",
              p.max_velocity_xy, p.phase2_max_velocity_xy, p.phase2_max_acceleration_xy);

  // ---- Heading -------------------------------------------------------------------------------
  p.heading_mode_name =
      node.declare_parameter(std::string(kPrefix) + "heading_mode", std::string("platform"));
  HeadingPlannerConfig &h = p.heading;
  if (p.heading_mode_name == "fixed") {
    h.mode = HeadingMode::kFixed;
  } else if (p.heading_mode_name == "wind") {
    h.mode = HeadingMode::kWind;
  } else if (p.heading_mode_name == "free") {
    h.mode = HeadingMode::kFree;
  } else {
    h.mode = HeadingMode::kPlatform;
    if (p.heading_mode_name != "platform") {
      RCLCPP_WARN(logger, "Unknown heading_mode '%s'; holding the platform heading. "
                  "Valid values: platform, fixed, wind, free.", p.heading_mode_name.c_str());
      p.heading_mode_name = "platform";
    }
  }
  double fixed_deg = declareDouble(node, "heading_fixed_deg", 0.0);
  const char *fixed_env = std::getenv("HEADING_FIXED_DEG");
  const bool fixed_from_env = fixed_env != nullptr && fixed_env[0] != '\0';
  if (fixed_from_env) {
    fixed_deg = std::atof(fixed_env);
  }
  h.fixed_heading = fixed_deg * M_PI / 180.0;
  h.gain = declareDouble(node, "heading_gain", h.gain);
  h.rate_max = declareDouble(node, "heading_rate_max_deg", h.rate_max * 180.0 / M_PI) * M_PI / 180.0;
  h.direction_tau = declareDouble(node, "heading_direction_tau", h.direction_tau);
  h.magnitude_tau = declareDouble(node, "heading_magnitude_tau", h.magnitude_tau);
  h.force_on = declareDouble(node, "heading_force_on", h.force_on);
  h.force_off = declareDouble(node, "heading_force_off", h.force_off);
  h.settle_tolerance =
      declareDouble(node, "heading_settle_tolerance_deg", h.settle_tolerance * 180.0 / M_PI) * M_PI / 180.0;
  h.min_observe = declareDouble(node, "heading_min_observe", h.min_observe);
  p.heading_settle_timeout = declareDouble(node, "heading_settle_timeout", p.heading_settle_timeout);
  const std::string source =
      node.declare_parameter(std::string(kPrefix) + "heading_force_source", std::string("observer"));
  p.heading_from_lean = (source == "lean" || source == "lean_momentum");
  p.heading_lean_momentum = (source == "lean_momentum");
  if (source != "observer" && source != "lean" && source != "lean_momentum") {
    RCLCPP_WARN(logger, "Unknown heading_force_source '%s'; using the observer.", source.c_str());
  }
  p.heading_lean_observer_gain =
      declareDouble(node, "heading_lean_observer_gain", p.heading_lean_observer_gain);
  p.heading_freeze_at_descent = node.declare_parameter(
      std::string(kPrefix) + "heading_freeze_at_descent", p.heading_freeze_at_descent);
  p.heading_tilt_servo_a = static_cast<int>(
      node.declare_parameter(std::string(kPrefix) + "heading_tilt_servo_a", int64_t{4}));
  p.heading_tilt_servo_b = static_cast<int>(
      node.declare_parameter(std::string(kPrefix) + "heading_tilt_servo_b", int64_t{5}));
  p.px4_wind_feedforward = node.declare_parameter(
      std::string(kPrefix) + "px4_wind_feedforward", p.px4_wind_feedforward);
  p.px4_wind_feedforward_gain =
      declareDouble(node, "px4_wind_feedforward_gain", p.px4_wind_feedforward_gain);
  p.px4_wind_feedforward_max_fraction =
      declareDouble(node, "px4_wind_feedforward_max_fraction", p.px4_wind_feedforward_max_fraction);
  if (p.px4_wind_feedforward) {
    RCLCPP_INFO(logger, "PX4 wind feedforward: ON, observer %.2f rad/s, bound %.2f m g",
                p.px4_wind_feedforward_gain, p.px4_wind_feedforward_max_fraction);
  }
  p.heading_tilt_min_deg = declareDouble(node, "heading_tilt_min_deg", -7.0);
  p.heading_tilt_max_deg = declareDouble(node, "heading_tilt_max_deg", 90.0);
  if (h.mode == HeadingMode::kPlatform) {
    RCLCPP_INFO(logger, "Heading mode: platform (heading 0)");
  } else if (h.mode == HeadingMode::kFixed) {
    RCLCPP_INFO(logger, "Heading mode: fixed at %.1f deg ENU%s, turning at <= %.0f deg/s", fixed_deg,
                fixed_from_env ? " (from HEADING_FIXED_DEG)" : "", h.rate_max * 180.0 / M_PI);
  } else if (h.mode == HeadingMode::kWind) {
    RCLCPP_INFO(logger, "Heading mode: wind, force from %s, gate %.2f/%.2f N, gain %.2f /s, "
                "<= %.0f deg/s", p.heading_lean_momentum ? "the lean corrected for acceleration"
                : p.heading_from_lean ? "the lean" : "/landing/f_ext", h.force_on,
                h.force_off, h.gain, h.rate_max * 180.0 / M_PI);
  } else {
    RCLCPP_INFO(logger, "Heading mode: free (reference follows the measured heading)");
  }
  if (h.mode != HeadingMode::kPlatform && h.mode != HeadingMode::kFree) {
    RCLCPP_INFO(logger, "Heading held from %s", p.heading_freeze_at_descent
                ? "the start of the descent (Phase 2)" : "the commit");
  }

  // ---- Estimator selection -----------------------------------------------------------------
  p.estimator_name = node.declare_parameter(std::string(kPrefix) + "estimator", std::string("ekf"));
  if (p.estimator_name == "ekf") {
    p.estimator = EstimatorMode::kFilterPixels;
  } else if (p.estimator_name == "ekf_pose") {
    p.estimator = EstimatorMode::kFilterPose;
  } else {
    p.estimator = EstimatorMode::kComplementary;
    if (p.estimator_name != "complementary") {
      RCLCPP_WARN(logger,
                  "Unknown estimator '%s'; using the complementary filter. "
                  "Valid values: complementary, ekf, ekf_pose.", p.estimator_name.c_str());
    }
  }

  // ---- Relative-state EKF tuning ------------------------------------------------------------
  // Defaults from the offline consistency sweep (test/relative_state_filter_test.cpp).
  RelativeStateFilterConfig &f = p.filter;
  f.pixel_sigma = declareDouble(node, "filter.pixel_sigma", 1.0);
  f.velocity_sigma = declareDouble(node, "filter.velocity_sigma", 0.15);
  f.range_sigma = declareDouble(node, "filter.range_sigma", 0.03);
  f.pose_sigma = declareDouble(node, "filter.pose_sigma", 0.10);
  f.accel_noise_density = declareDouble(node, "filter.accel_noise_density", 2.0);
  f.position_noise_density = declareDouble(node, "filter.position_noise_density", 0.02);
  // 0 = the velocity-bias state is off; zero process noise and a zero initial
  // sigma together pin it.
  f.velocity_bias_noise_density = declareDouble(node, "filter.velocity_bias_noise_density", 0.0);
  f.initial_velocity_bias_sigma = f.velocity_bias_noise_density > 0.0 ? 0.10 : 0.0;
  f.platform_yaw_noise_density = declareDouble(node, "filter.platform_yaw_noise_density", 0.01);
  f.gate_probability = declareDouble(node, "filter.gate_probability", 0.999);
  // The three CORRELATED per-frame terms of R. They do not transfer between rigs
  // (hardware's fx is 3.2x SITL's), so hardware sets its own in t2_hw_param.yaml.
  f.attitude_sigma = declareDouble(node, "filter.attitude_sigma", 0.010);
  f.extrinsic_sigma = declareDouble(node, "filter.extrinsic_sigma", 0.02);
  f.latency_sigma = declareDouble(node, "filter.latency_sigma", 0.03);
  // Camera mounting bias: only the boresight (z) is observable on a landing.
  const double camera_bias_xy = declareDouble(node, "filter.camera_bias_sigma_xy", 0.0);
  const double camera_bias_z = declareDouble(node, "filter.camera_bias_sigma_z", 0.03);
  f.initial_camera_bias_sigma = Eigen::Vector3d(camera_bias_xy, camera_bias_xy, camera_bias_z);
  f.estimate_camera_bias = f.initial_camera_bias_sigma.norm() > 0.0;

  // ---- Marker layout ------------------------------------------------------------------------
  const auto ids = node.declare_parameter(std::string(kPrefix) + "tag_ids", std::vector<int64_t>{2, 1});
  const auto families = node.declare_parameter(std::string(kPrefix) + "tag_families",
                                               std::vector<std::string>{"Custom48h12", "36h11"});
  const auto sizes = node.declare_parameter(std::string(kPrefix) + "tag_sizes", std::vector<double>{0.35, 0.091});
  const auto x = node.declare_parameter(std::string(kPrefix) + "tag_positions_x", std::vector<double>{0.0, 0.0});
  const auto y = node.declare_parameter(std::string(kPrefix) + "tag_positions_y", std::vector<double>{0.0, 0.0});
  const auto z = node.declare_parameter(std::string(kPrefix) + "tag_positions_z", std::vector<double>{0.0, 0.0});
  if (ids.size() != sizes.size() || ids.size() != x.size() || ids.size() != y.size() ||
      ids.size() != z.size() || (!families.empty() && families.size() != ids.size())) {
    RCLCPP_ERROR(logger,
                 "Tag layout parameters disagree in length (%zu ids, %zu sizes, %zu families); "
                 "the pixel estimator will have no markers to match.",
                 ids.size(), sizes.size(), families.size());
    return p;
  }
  for (std::size_t i = 0; i < ids.size(); ++i) {
    TagLayout layout;
    layout.family = families.empty() ? std::string() : families[i];
    layout.size = sizes[i];
    layout.position = Eigen::Vector3d(x[i], y[i], z[i]);
    p.tag_layout[static_cast<int>(ids[i])] = layout;
    RCLCPP_INFO(logger, "Tag %ld (%s): %.3f m at platform [%.2f %.2f %.2f]", ids[i],
                layout.family.empty() ? "any family" : layout.family.c_str(), layout.size, x[i],
                y[i], z[i]);
  }
  RCLCPP_INFO(logger,
              "Estimator steering the landing: %s (the other one still runs and is still "
              "published, so both are scored in this flight)",
              p.estimator_name.c_str());
  return p;
}

}  // namespace landing
