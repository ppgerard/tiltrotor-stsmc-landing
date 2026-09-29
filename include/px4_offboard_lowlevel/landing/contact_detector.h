#ifndef LANDING_CONTACT_DETECTOR_H
#define LANDING_CONTACT_DETECTOR_H

// Touchdown evidence for the terminal descent. ROS-free.
//
// Contact is declared when, for long enough, all three hold:
//   - the reference is running away below the vehicle (the commit descent keeps
//     sinking it, so on the ground the gap grows), from odometry and the
//     reference only;
//   - the vehicle has stopped descending;
//   - the altitude estimate is close to the pad.
//
// PX4's land detector plays no part: in offboard direct-actuator mode both its
// stages read a throttle value nobody publishes, and it has reported ground
// contact at 0.71 m in flight.
//
// The vertical speed is the DERIVATIVE OF THE REPORTED POSITION, low-passed:
// PX4's reported vz reads up to +0.135 m/s with the aircraft stationary on the
// pad, above the stall threshold, which made contact undetectable.

#include <algorithm>
#include <cmath>

namespace landing {

class ContactDetector {
public:
  static constexpr double kMaxAltitude = 0.30;   // contact only this close to the pad [m]
  static constexpr double kReferenceGap = 0.25;  // reference this far below = not following [m]
  static constexpr double kStallSpeed = 0.10;    // filtered descent rate below this = stopped [m/s]
  static constexpr double kHoldTime = 0.7;       // evidence to accumulate [s]
  static constexpr double kSpeedFilterAlpha = 0.05;

  // Feed one position-derived vertical speed sample [m/s].
  void observeVerticalSpeed(double vz) {
    vertical_speed_filtered_ =
        kSpeedFilterAlpha * vz + (1.0 - kSpeedFilterAlpha) * vertical_speed_filtered_;
  }

  // One control cycle. Integrates rather than requiring an unbroken window: on
  // the ground, rotor wash and vibration put isolated samples outside the
  // velocity band, and a plain hysteresis timer would restart on every one.
  bool update(bool airborne, double vehicle_z, double reference_z, double altitude, double dt) {
    // Never call a touchdown before the vehicle has actually left the ground.
    if (!airborne) {
      score_ = 0.0;
      return false;
    }
    not_following_ = (vehicle_z - reference_z) > kReferenceGap;
    descent_stopped_ = std::abs(vertical_speed_filtered_) < kStallSpeed;
    near_pad_ = altitude < kMaxAltitude;
    if (not_following_ && descent_stopped_ && near_pad_) {
      score_ = std::min(score_ + dt, kHoldTime);
    } else {
      score_ = std::max(score_ - dt, 0.0);
    }
    return score_ >= kHoldTime;
  }

  void reset() { score_ = 0.0; }

  // Which condition is holding a stalled commit up; kept for the log.
  bool notFollowing() const { return not_following_; }
  bool descentStopped() const { return descent_stopped_; }
  bool nearPad() const { return near_pad_; }

private:
  double vertical_speed_filtered_ = 0.0;
  double score_ = 0.0;
  bool not_following_ = false;
  bool descent_stopped_ = false;
  bool near_pad_ = false;
};

}  // namespace landing

#endif  // LANDING_CONTACT_DETECTOR_H
