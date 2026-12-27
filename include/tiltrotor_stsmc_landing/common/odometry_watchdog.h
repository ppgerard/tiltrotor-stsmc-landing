// What a controller that commands the motors directly does when the odometry stops arriving (ROS-free, test/odometry_watchdog_test.cpp).
#pragma once

namespace px4_offboard {

// Without it the law goes on with the last state it received and keeps telling PX4 that offboard is alive: when only PX4's messages
// to this computer are lost, PX4 never takes over. Lost after `timeout` seconds without odometry; timeout <= 0: never.
class OdometryWatchdog {
public:
  explicit OdometryWatchdog(double timeout = 0.0) : timeout_(timeout) {}
  void received(double t) { last_ = t; requests_ = 0; }
  bool lost(double t) const { return timeout_ > 0.0 && last_ >= 0.0 && t - last_ > timeout_; }
  // Whether to ask PX4 for Position mode in this cycle: three times, 0.1 s apart (one may be lost), then no longer, so that it never
  // overrides a mode the pilot chooses.
  bool requestPosition(double t) {
    if (!lost(t) || requests_ >= 3 || (requests_ > 0 && t - asked_ < 0.1)) { return false; }
    ++requests_;
    asked_ = t;
    return true;
  }

private:
  double timeout_ = 0.0, last_ = -1.0, asked_ = 0.0;
  int requests_ = 0;
};

}  // namespace px4_offboard
