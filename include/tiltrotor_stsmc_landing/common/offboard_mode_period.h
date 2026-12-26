// How often a node tells PX4 that offboard is alive.
#pragma once

#include <chrono>
#include <stdexcept>

#include <rclcpp/rclcpp.hpp>

namespace px4_offboard {

// Period of the OffboardControlMode message, from the parameter offboard_mode_hz. It must stay well below PX4's
// COM_OF_LOSS_T, or PX4 leaves offboard between two messages. 0 (the default) keeps the historical 0.33 s, which
// needs COM_OF_LOSS_T 1 s; the vehicle flies COM_OF_LOSS_T 0.3 s and sets 50 Hz.
inline std::chrono::duration<double> offboardModePeriod(rclcpp::Node &node) {
  const double hz = node.declare_parameter<double>("offboard_mode_hz", 0.0);
  if (hz != 0.0 && !(hz >= 2.0 && hz <= 100.0)) {
    throw std::invalid_argument("offboard_mode_hz must be 0 (0.33 s) or 2 to 100");
  }
  return std::chrono::duration<double>(hz > 0.0 ? 1.0 / hz : 0.33);
}

}  // namespace px4_offboard
