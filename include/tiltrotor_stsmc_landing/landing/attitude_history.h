#ifndef LANDING_ATTITUDE_HISTORY_H
#define LANDING_ATTITUDE_HISTORY_H

// A short history of the vehicle attitude, so a tag measurement stamped at image
// capture is resolved with the attitude AT ITS OWN STAMP rather than the newest
// one. Rotating an old translation by a new attitude would put the vision
// latency straight back in as an attitude error.
//
// Samples are stamped with their ARRIVAL time on the node clock, not with the
// PX4 timestamp in the message (microseconds since flight-controller boot, not
// comparable with ROS-clock stamps).

#include <algorithm>
#include <deque>

#include <eigen3/Eigen/Eigen>

#include "rclcpp/rclcpp.hpp"

namespace landing {

class AttitudeHistory {
public:
  explicit AttitudeHistory(double length_seconds = 1.0) : length_seconds_(length_seconds) {}

  void push(const rclcpp::Time &time, const Eigen::Quaterniond &orientation) {
    samples_.push_back({time, orientation});
    while (!samples_.empty() && (time - samples_.front().time).seconds() > length_seconds_) {
      samples_.pop_front();
    }
  }

  bool empty() const { return samples_.empty(); }
  const Eigen::Quaterniond &latest() const { return samples_.back().orientation; }
  double lengthSeconds() const { return length_seconds_; }

  // Attitude at `time`, slerped between the bracketing samples.
  //
  // Returns false when the stamp cannot be resolved, and the caller must then
  // fall back explicitly. A stamp a few milliseconds past the newest sample is
  // the normal case and clamps to it; a stamp that predates the whole buffer is
  // refused, because clamping it to the oldest sample would quietly resolve
  // every measurement with a second-old rotation.
  bool at(const rclcpp::Time &time, Eigen::Quaterniond &orientation) const {
    if (samples_.empty()) {
      return false;
    }
    if (time < samples_.front().time) {
      return false;
    }
    if (time >= samples_.back().time) {
      orientation = samples_.back().orientation;
      return true;
    }
    const auto after = std::lower_bound(
        samples_.begin(), samples_.end(), time,
        [](const Sample &sample, const rclcpp::Time &t) { return sample.time < t; });
    const Sample &before = *(after - 1);
    const double span = (after->time - before.time).seconds();
    const double ratio = span > 0.0 ? (time - before.time).seconds() / span : 0.0;
    orientation = before.orientation.slerp(ratio, after->orientation);
    return true;
  }

private:
  struct Sample {
    rclcpp::Time time;
    Eigen::Quaterniond orientation;
  };
  std::deque<Sample> samples_;
  double length_seconds_;
};

}  // namespace landing

#endif  // LANDING_ATTITUDE_HISTORY_H
