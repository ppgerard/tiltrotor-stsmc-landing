#include "tiltrotor_stsmc_landing/landing/tag_loss_supervisor.h"

#include <algorithm>

namespace landing {

const char *TagLossSupervisor::name(TagLossTier tier) {
  switch (tier) {
    case TagLossTier::kCoast: return "COAST";
    case TagLossTier::kHold: return "HOLD";
    case TagLossTier::kReacquire: return "REACQUIRE";
    case TagLossTier::kAbort: return "ABORT";
  }
  return "?";
}

void TagLossSupervisor::update(double age, double sigma_xy, double height, double xy_error,
                               bool ever_acquired, bool offboard_active, double now_seconds,
                               const rclcpp::Logger &logger) {
  age_ = age;
  sigma_xy_ = sigma_xy;

  // Latched: keep publishing the age and sigma, but freeze the tier, so a
  // reacquisition cannot put "descent released" in the log of a flight this
  // node has already stopped flying.
  if (aborted_) {
    tier_ = TagLossTier::kAbort;
    return;
  }

  TagLossInputs inputs;
  inputs.age = age;
  inputs.sigma_xy = sigma_xy;
  inputs.height = height;
  inputs.xy_error = xy_error;
  inputs.attempts_used = attempts_;
  inputs.ever_acquired = ever_acquired;

  const TagLossTier tier = tagLossTier(inputs, thresholds_);
  if (tier != tier_) {
    // An attempt is a climb STARTED, counted on the way in, and only while this
    // node is flying: climbs "spent" while the pilot flew the approach in
    // position mode are not attempts at this landing.
    if (tier == TagLossTier::kReacquire && offboard_active) {
      ++attempts_;
    }
    tier_ = tier;
  }

  // Sustained health returns the budget: Coast, with measurements actually
  // being accepted, for kAttemptResetSeconds continuously. Much longer than the
  // ladder's own thresholds, so thrashing cannot earn a reset.
  if (tier_ == TagLossTier::kCoast && age_ < thresholds_.coast_min_seconds) {
    if (coast_since_ < 0.0) {
      coast_since_ = now_seconds;
    } else if (attempts_ > 0 && now_seconds - coast_since_ >= kAttemptResetSeconds) {
      RCLCPP_INFO(logger, "Tag healthy for %.0f s; returning the reacquire budget (was %d of %d used).",
                  kAttemptResetSeconds, attempts_, thresholds_.max_attempts);
      attempts_ = 0;
      coast_since_ = now_seconds;
    }
  } else {
    coast_since_ = -1.0;
  }
}

void TagLossSupervisor::reportTransition(const rclcpp::Logger &logger, double altitude, double xy,
                                         double reject_fraction, double nis_per_dof) {
  if (tier_ == reported_) {
    return;
  }
  const bool escalating = tier_ > reported_;
  RCLCPP_WARN(logger,
              "Tag health %s -> %s (age %.2f s, sigma %.3f m, altitude %.2f m, XY %.2f m, "
              "%.0f%% of measurements gated out, NIS/dof %.2f)",
              name(reported_), name(tier_), age_, sigma_xy_, altitude, xy, reject_fraction * 100.0,
              nis_per_dof);
  if (!escalating && tier_ == TagLossTier::kCoast) {
    RCLCPP_INFO(logger, "Tag reacquired; descent released (%d reacquire attempt(s) used of %d).",
                attempts_, thresholds_.max_attempts);
  }
  reported_ = tier_;
}

}  // namespace landing
