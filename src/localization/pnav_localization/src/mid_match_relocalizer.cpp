#include "pnav_localization/mid_match_relocalizer.hpp"

#include <algorithm>
#include <cmath>

namespace pnav_localization {

MidMatchRelocalizer::MidMatchRelocalizer(const MidMatchRelocConfig& cfg) {
  configure(cfg);
}

void MidMatchRelocalizer::configure(const MidMatchRelocConfig& cfg) {
  cfg_ = cfg;
  cfg_.degraded_trigger_s = std::isfinite(cfg_.degraded_trigger_s)
                                ? std::max(0.5, cfg_.degraded_trigger_s)
                                : 3.0;
  cfg_.min_consecutive_red = std::max(1, cfg_.min_consecutive_red);
  cfg_.cooldown_s = std::isfinite(cfg_.cooldown_s) ? std::max(0.5, cfg_.cooldown_s) : 6.0;
  cfg_.search_radius_m = std::isfinite(cfg_.search_radius_m)
                             ? std::clamp(cfg_.search_radius_m, 1.0, 20.0)
                             : 4.0;
  if (!cfg_.enabled) {
    clearDivergenceState();
  }
}

void MidMatchRelocalizer::setEnabled(bool enabled) {
  cfg_.enabled = enabled;
  if (!enabled) {
    clearDivergenceState();
  }
}

void MidMatchRelocalizer::reset() {
  clearDivergenceState();
}

void MidMatchRelocalizer::clearDivergenceState() {
  epoch_reset_pending_ = false;
  degraded_since_s_ = -1.0;
  consecutive_red_ = 0;
  last_trigger_s_ = -1e9;
}

void MidMatchRelocalizer::setPaused(bool paused) {
  paused_ = paused;
  if (paused_) {
    epoch_reset_pending_ = false;
    degraded_since_s_ = -1.0;
    consecutive_red_ = 0;
  }
}

void MidMatchRelocalizer::onEpochReset(double stamp_s) {
  if (!cfg_.enabled || paused_) return;
  if (std::isfinite(stamp_s) && stamp_s > 0.0 && stamp_s < last_trigger_s_) {
    last_trigger_s_ = -1e9;
  }
  epoch_reset_pending_ = true;
}

void MidMatchRelocalizer::onSoftMatchObservation(double stamp_s,
                                                 bool is_red_or_zero_pts,
                                                 bool has_prior,
                                                 bool paused) {
  paused_ = paused;
  if (!cfg_.enabled || !has_prior || paused_ || !std::isfinite(stamp_s)) {
    degraded_since_s_ = -1.0;
    consecutive_red_ = 0;
    if (!cfg_.enabled || !has_prior || paused_) {
      epoch_reset_pending_ = false;
    }
    return;
  }
  if (!is_red_or_zero_pts) {
    // Healthy GREEN/YELLOW match clears active divergence and any unconsumed reset trigger.
    degraded_since_s_ = -1.0;
    consecutive_red_ = 0;
    epoch_reset_pending_ = false;
    return;
  }
  if (degraded_since_s_ < 0.0 || stamp_s < degraded_since_s_) {
    degraded_since_s_ = stamp_s;
    consecutive_red_ = 1;
    return;
  }
  ++consecutive_red_;
}

bool MidMatchRelocalizer::consumeTrigger(double stamp_s, std::string* reason_out) {
  if (!cfg_.enabled || paused_ || !std::isfinite(stamp_s)) return false;
  if (stamp_s < last_trigger_s_) {
    last_trigger_s_ = -1e9;
  }
  if ((stamp_s - last_trigger_s_) < cfg_.cooldown_s) {
    return false;
  }
  if (epoch_reset_pending_) {
    epoch_reset_pending_ = false;
    degraded_since_s_ = -1.0;
    consecutive_red_ = 0;
    last_trigger_s_ = stamp_s;
    ++trigger_count_;
    last_reason_ = "epoch_reset";
    if (reason_out) *reason_out = last_reason_;
    return true;
  }
  if (degraded_since_s_ >= 0.0 &&
      consecutive_red_ >= cfg_.min_consecutive_red &&
      (stamp_s - degraded_since_s_) >= cfg_.degraded_trigger_s) {
    degraded_since_s_ = -1.0;
    consecutive_red_ = 0;
    last_trigger_s_ = stamp_s;
    ++trigger_count_;
    last_reason_ = "sustained_divergence";
    if (reason_out) *reason_out = last_reason_;
    return true;
  }
  return false;
}

void MidMatchRelocalizer::recordAttemptResult(bool applied_green, const std::string& summary) {
  if (applied_green) {
    ++applied_count_;
  }
  last_result_summary_ = summary;
}

}  // namespace pnav_localization
