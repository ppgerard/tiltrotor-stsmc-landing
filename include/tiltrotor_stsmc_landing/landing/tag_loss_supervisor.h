#ifndef LANDING_TAG_LOSS_SUPERVISOR_H
#define LANDING_TAG_LOSS_SUPERVISOR_H

// The tag-loss failsafe around the ladder decision (tag_loss_ladder.h):
// Coast / Hold / Reacquire / Abort, driven by the estimator rather than a clock.
//
// It owns the per-landing state the pure decision cannot: the reacquire-attempt
// budget, the abort latch, and the transition log. It is evaluated every cycle
// in every phase, so the tier is always published; WHICH phases act on it is the
// guidance's business (only Phase 2 descends on the tag).

#include "rclcpp/rclcpp.hpp"

#include "tiltrotor_stsmc_landing/landing/tag_loss_ladder.h"

namespace landing {

class TagLossSupervisor {
public:
  void configure(const TagLossThresholds &thresholds) { thresholds_ = thresholds; }

  // One cycle. `age` is the age of the last ACCEPTED measurement (may be
  // infinite), `sigma_xy` the estimator's XY standard deviation (0 when it has
  // none), `height`/`xy_error` the steering estimate.
  void update(double age, double sigma_xy, double height, double xy_error, bool ever_acquired,
              bool offboard_active, double now_seconds, const rclcpp::Logger &logger);

  // Log a tier change, in both directions (a recovery is as informative as a loss).
  void reportTransition(const rclcpp::Logger &logger, double altitude, double xy,
                        double reject_fraction, double nis_per_dof);

  // The abort is LATCHED until the next offboard engagement (restart()).
  void latchAbort() { aborted_ = true; }
  void restart() {
    aborted_ = false;
    attempts_ = 0;
    coast_since_ = -1.0;
  }

  TagLossTier tier() const { return tier_; }
  bool aborted() const { return aborted_; }
  int attempts() const { return attempts_; }
  double age() const { return age_; }
  double sigmaXY() const { return sigma_xy_; }
  const TagLossThresholds &thresholds() const { return thresholds_; }

  static const char *name(TagLossTier tier);

private:
  static constexpr double kAttemptResetSeconds = 5.0;  // healthy tag this long returns the budget [s]

  TagLossThresholds thresholds_;
  TagLossTier tier_ = TagLossTier::kCoast;
  TagLossTier reported_ = TagLossTier::kCoast;
  int attempts_ = 0;
  // When the tier last settled at Coast with fresh measurements; < 0 = not settled.
  double coast_since_ = -1.0;
  bool aborted_ = false;
  double age_ = 0.0;       // [s] what the ladder is reading
  double sigma_xy_ = 0.0;  // [m]
};

}  // namespace landing

#endif  // LANDING_TAG_LOSS_SUPERVISOR_H
