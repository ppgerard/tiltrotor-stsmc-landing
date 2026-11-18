#include "tiltrotor_stsmc_landing/landing/relative_state_estimator.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <limits>
#include <string>

namespace landing {

namespace {

// The detector reports the AprilTag library's family name ("tag36h11") while the
// configuration uses the key that selects it ("36h11"): compare names, not
// spellings. Before this, every detection of a whole flight was dropped.
std::string normaliseFamily(const std::string &family) {
  std::string lowered;
  lowered.reserve(family.size());
  for (char c : family) {
    lowered.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(c))));
  }
  if (lowered.rfind("tag", 0) == 0) {
    lowered.erase(0, 3);
  }
  return lowered;
}

}  // namespace

void RelativeStateEstimator::configure(const LandingParameters &params, const rclcpp::Time &now) {
  filter_.setConfig(params.filter);
  pixel_measurements_ = params.estimator != EstimatorMode::kFilterPose;
  R_body_camera_ = params.R_body_camera;
  r_camera_body_ = params.r_camera_body;
  camera_info_topic_ = params.camera_info_topic;
  tag_layout_ = params.tag_layout;
  range_geometry_ = params.range_geometry;
  last_update_time_ = now;
}

void RelativeStateEstimator::initialize(double time, const Eigen::Vector3d &position,
                                        const Eigen::Vector3d &velocity) {
  // The platform yaw starts at zero with a wide prior; the first measurements
  // are accepted ungated so a large initial error can be corrected.
  filter_.initialize(time, position, velocity, 0.0);
  initialized_ = true;
  refresh();
}

void RelativeStateEstimator::predict(double time) {
  if (!initialized_) {
    return;
  }
  filter_.predict(time);
  refresh();
}

void RelativeStateEstimator::addVelocity(double time, const Eigen::Vector3d &velocity) {
  if (initialized_) {
    filter_.addVelocity(time, velocity);
  }
}

void RelativeStateEstimator::addPose(double time, const Eigen::Vector3d &position,
                                     const rclcpp::Time &now) {
  if (!initialized_) {
    return;
  }
  if (filter_.addPose(time, position) == RelativeStateFilter::Result::kApplied) {
    measurement_received_ = true;
    last_update_time_ = now;
  }
  refresh();
}

void RelativeStateEstimator::refresh() {
  if (!initialized_) {
    return;
  }
  position_ = filter_.positionRelative();
  sigma_ = filter_.positionStdDev();
  platform_yaw_ = filter_.platformYaw();
  platform_yaw_sigma_ = filter_.platformYawStdDev();
}

// The measurement's own time, on this node's clock. When the stamp is on another
// clock (the real detector stamps on the simulator clock, which here runs at
// ~0.67x wall time) the measurement time is not recoverable -- a fitted offset
// drifts -- so the measurement is treated as current and the lost latency is
// declared to the filter as extra noise along the direction of travel.
rclcpp::Time RelativeStateEstimator::measurementTime(const rclcpp::Time &stamp,
                                                     const rclcpp::Time &arrival,
                                                     const rclcpp::Logger &logger) {
  const double offset = (arrival - stamp).seconds();
  if (std::abs(offset) < kImplausibleMeasurementAge) {
    return stamp;
  }
  if (!detection_clock_differs_) {
    detection_clock_differs_ = true;
    RelativeStateFilterConfig config = filter_.config();
    config.latency_sigma = kLatencySigmaUnsynced;
    filter_.setConfig(config);
    RCLCPP_WARN(logger,
                "Detection stamps are not on this node's clock (offset %.0f s): they carry "
                "simulator time while this node runs on wall time, and the two clocks do not "
                "even run at the same rate, so the measurement time cannot be recovered from "
                "them. Treating detections as current and widening the measurement noise to "
                "%.0f ms of unknown delay. Bridge /clock and set use_sim_time to get the real "
                "timestamps back -- neither alone is enough.",
                offset, kLatencySigmaUnsynced * 1000.0);
  }
  return arrival;
}

void RelativeStateEstimator::onCameraInfo(const sensor_msgs::msg::CameraInfo &msg,
                                          const rclcpp::Logger &logger) {
  // K = [fx 0 cx; 0 fy cy; 0 0 1]. Distortion is ignored: a real lens must have
  // its corners undistorted upstream.
  if (msg.k[0] <= 0.0 || msg.k[4] <= 0.0) {
    return;
  }
  camera_intrinsics_.fx = msg.k[0];
  camera_intrinsics_.fy = msg.k[4];
  camera_intrinsics_.cx = msg.k[2];
  camera_intrinsics_.cy = msg.k[5];
  if (!camera_info_received_) {
    camera_info_received_ = true;
    RCLCPP_INFO(logger, "Camera intrinsics: fx=%.1f fy=%.1f cx=%.1f cy=%.1f",
                camera_intrinsics_.fx, camera_intrinsics_.fy, camera_intrinsics_.cx,
                camera_intrinsics_.cy);
  }
}

// One update per TAG rather than per message, so a marker whose corners are bad
// is gated out on its own and the other one still contributes.
void RelativeStateEstimator::onDetections(const apriltag_msgs::msg::AprilTagDetectionArray &msg,
                                          const AttitudeHistory &attitudes, rclcpp::Node &node) {
  if (!pixel_measurements_) {
    return;  // ekf_pose mode is fed the TF pose instead; fusing both would double count
  }
  if (!initialized_ || msg.detections.empty()) {
    return;
  }
  const rclcpp::Logger logger = node.get_logger();
  if (!camera_info_received_) {
    RCLCPP_WARN_THROTTLE(logger, *node.get_clock(), 5000,
                         "Detections are arriving but no camera_info on '%s'; the pixel "
                         "estimator cannot project anything without intrinsics.",
                         camera_info_topic_.c_str());
    return;
  }

  ++detections_received_;
  const rclcpp::Time arrival = node.now();
  const rclcpp::Time stamp(msg.header.stamp, node.get_clock()->get_clock_type());
  const rclcpp::Time measurement_stamp = measurementTime(stamp, arrival, logger);

  Eigen::Quaterniond orientation;
  if (!attitudes.at(measurement_stamp, orientation)) {
    if (attitudes.empty()) {
      return;
    }
    orientation = attitudes.latest();
  }

  for (const auto &detection : msg.detections) {
    const auto entry = tag_layout_.find(detection.id);
    if (entry == tag_layout_.end()) {
      RCLCPP_WARN_ONCE(logger,
                       "Detected tag id %d is not in landing_parameters.tag_ids; ignoring it. "
                       "This node's layout must match the detector's cfg.", detection.id);
      continue;
    }
    if (!entry->second.family.empty() &&
        normaliseFamily(detection.family) != normaliseFamily(entry->second.family)) {
      RCLCPP_WARN_ONCE(logger,
                       "Tag %d arrived as family '%s' but is configured as '%s'; ignoring it. "
                       "Fix landing_parameters.tag_families to match the detector.",
                       detection.id, detection.family.c_str(), entry->second.family.c_str());
      continue;
    }

    CornerObservation observation;
    observation.camera = camera_intrinsics_;
    observation.R_world_body = orientation.toRotationMatrix();
    observation.R_body_camera = R_body_camera_;
    observation.r_camera_body = r_camera_body_;
    observation.pixels.reserve(4);
    observation.points_platform.reserve(4);

    // Corner order follows the detector's object points (pose_estimation.cpp):
    // (-s/2,-s/2), (+s/2,-s/2), (+s/2,+s/2), (-s/2,+s/2) about the tag centre.
    // Getting this wrong is a yaw error of a right angle, not noise.
    const double half = 0.5 * entry->second.size;
    const Eigen::Vector3d centre = entry->second.position;
    const Eigen::Vector3d corners[4] = {centre + Eigen::Vector3d(-half, -half, 0.0),
                                        centre + Eigen::Vector3d(half, -half, 0.0),
                                        centre + Eigen::Vector3d(half, half, 0.0),
                                        centre + Eigen::Vector3d(-half, half, 0.0)};
    for (std::size_t i = 0; i < 4; ++i) {
      observation.pixels.emplace_back(detection.corners[i].x, detection.corners[i].y);
      observation.points_platform.push_back(corners[i]);
    }

    const RelativeStateFilter::Result result =
        filter_.addCorners(measurement_stamp.seconds(), observation);
    if (result == RelativeStateFilter::Result::kApplied) {
      measurement_received_ = true;
      last_update_time_ = arrival;
    } else if (result == RelativeStateFilter::Result::kRejected) {
      // A gated-out measurement does NOT count as having seen the tag.
      RCLCPP_WARN_THROTTLE(logger, *node.get_clock(), 3000,
                           "Tag %d gated out: NIS %.1f against a %.1f threshold (%.0f%% of "
                           "measurements rejected so far).",
                           detection.id, filter_.lastNIS(), filter_.lastGateThreshold(),
                           filter_.rejectFraction() * 100.0);
    }
  }
  refresh();
}

// The RAW rangefinder, tilt-corrected, as the altitude measurement -- not
// dist_bottom, which is EKF2's filtered terrain estimate of the same beam. The
// raw beam also reports its own blindness: a non-finite reading inside the
// minimum range, where dist_bottom_valid stays TRUE while EKF2 coasts. That
// silence bounds the altitude from above, and it is fused as a bound.
void RelativeStateEstimator::onDistanceSensor(const px4_msgs::msg::DistanceSensor &msg,
                                              const Eigen::Matrix3d &R_world_body, bool airborne,
                                              double time, rclcpp::Node &node) {
  if (!initialized_) {
    return;
  }
  const rclcpp::Logger logger = node.get_logger();
  if (msg.orientation != px4_msgs::msg::DistanceSensor::ROTATION_DOWNWARD_FACING) {
    RCLCPP_WARN_ONCE(logger,
                     "Ignoring a distance sensor with orientation %u: this filter's geometry "
                     "assumes a downward-facing beam.", msg.orientation);
    return;
  }

  // The message stamp is microseconds since flight-controller boot, not the node
  // clock, so the beam is paired with the latest attitude (well under a degree
  // at 50 Hz against a 100 Hz attitude).
  const double range = msg.current_distance;
  const double min_range = msg.min_distance > 0.0f ? msg.min_distance : 0.1;
  const bool returned = std::isfinite(range) && range >= min_range && range <= msg.max_distance;
  // signal_quality 0 means invalid; -1 means no opinion (what SITL reports).
  const bool quality_ok = msg.signal_quality != 0;

  if (returned && quality_ok) {
    const RangeAltitude beam =
        rangeToAltitude(range, R_world_body, range_geometry_, filter_.config().attitude_sigma);
    if (beam.valid) {
      filter_.addRangeAltitude(time, beam.altitude, beam.sigma);
      blind_zone_active_ = false;
    } else {
      // Too far off level for the flat-pad assumption: the gate doing its job.
      ++beam_tilt_rejections_;
      RCLCPP_WARN_THROTTLE(logger, *node.get_clock(), 5000,
                           "Rangefinder rejected on tilt (%.1f deg > %.1f deg limit), %d so far; "
                           "altitude is running on the tag and dead reckoning.",
                           std::acos(std::clamp(beam.cos_tilt, -1.0, 1.0)) * 180.0 / M_PI,
                           range_geometry_.max_tilt * 180.0 / M_PI, beam_tilt_rejections_);
    }
  } else {
    // At these altitudes the only way to lose the return is the minimum range,
    // so a non-finite reading means the vehicle is inside the blind zone.
    const bool below_minimum = !std::isfinite(range) || range < min_range;
    if (below_minimum) {
      beam_ceiling_ = blindZoneCeiling(min_range, R_world_body, range_geometry_);
      if (!blind_zone_active_) {
        RCLCPP_INFO(logger,
                    "Rangefinder blind zone entered (beam %.3f m, minimum %.3f m): altitude is "
                    "now bounded to [%.2f, %.2f] m rather than measured.",
                    range, min_range, kBlindZoneFloor, beam_ceiling_);
      }
      blind_zone_active_ = true;
    }
  }

  // Both sides of the bound, on every message. The floor (the vehicle is not
  // below the pad) does not wait for the beam: the case that needs it is the one
  // where the beam has stopped reporting.
  const double ceiling = (blind_zone_active_ && airborne) ? beam_ceiling_
                                                          : std::numeric_limits<double>::infinity();
  filter_.addAltitudeBounds(time, kBlindZoneFloor, ceiling);
}

}  // namespace landing
