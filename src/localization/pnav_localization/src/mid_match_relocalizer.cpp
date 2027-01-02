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
  blackout_return_pending_ = false;
  confirm_followup_pending_ = false;
  confirm_armed_at_s_ = -1e9;
  degraded_since_s_ = -1.0;
  consecutive_red_ = 0;
  last_trigger_s_ = -1e9;
}

void MidMatchRelocalizer::setPaused(bool paused) {
  paused_ = paused;
  if (paused_) {
    epoch_reset_pending_ = false;
    blackout_return_pending_ = false;
    confirm_followup_pending_ = false;
    degraded_since_s_ = -1.0;
    consecutive_red_ = 0;
  }
}

void MidMatchRelocalizer::onEpochReset(double stamp_s) {
  if (!cfg_.enabled || paused_) return;
  if (std::isfinite(stamp_s) && stamp_s > 0.0 && stamp_s < last_trigger_s_) {
    last_trigger_s_ = -1e9;
  }
  confirm_followup_pending_ = false;
  epoch_reset_pending_ = true;
}

void MidMatchRelocalizer::onBlackoutReturn(double stamp_s, double blackout_duration_s) {
  if (!cfg_.enabled || paused_) return;
  if (std::isfinite(stamp_s) && stamp_s > 0.0 && stamp_s < last_trigger_s_) {
    last_trigger_s_ = -1e9;
  }
  const double dur = std::isfinite(blackout_duration_s) ? std::max(0.0, blackout_duration_s) : 1.0;
  blackout_search_radius_m_ = std::clamp(1.5 + 1.2 * dur, 2.5, 5.5);
  blackout_return_pending_ = true;
  confirm_followup_pending_ = false;
}

void MidMatchRelocalizer::armConfirmationFollowup(double stamp_s, double search_radius_m) {
  if (!cfg_.enabled || paused_ || !std::isfinite(stamp_s)) return;
  confirm_followup_pending_ = true;
  confirm_armed_at_s_ = stamp_s;
  confirm_search_radius_m_ =
      std::isfinite(search_radius_m) ? std::clamp(search_radius_m, 1.0, 20.0) : cfg_.search_radius_m;
}

void MidMatchRelocalizer::onSoftMatchObservation(double stamp_s,
                                                 bool is_red_or_zero_pts,
                                                 bool has_prior,
                                                 bool paused,
                                                 bool is_green) {
  paused_ = paused;
  if (!cfg_.enabled || !has_prior || paused_ || !std::isfinite(stamp_s)) {
    degraded_since_s_ = -1.0;
    consecutive_red_ = 0;
    if (!cfg_.enabled || !has_prior || paused_) {
      epoch_reset_pending_ = false;
      blackout_return_pending_ = false;
      confirm_followup_pending_ = false;
    }
    return;
  }
  if (!is_red_or_zero_pts) {
    // Non-RED observation clears sustained RED buildup; ONLY a confirmed GREEN match clears
    // pending epoch_reset / blackout_return relocalization (never a weak single YELLOW frame!).
    degraded_since_s_ = -1.0;
    consecutive_red_ = 0;
    if (is_green) {
      epoch_reset_pending_ = false;
      blackout_return_pending_ = false;
    }
    return;
  }
  if (degraded_since_s_ < 0.0 || stamp_s < degraded_since_s_) {
    degraded_since_s_ = stamp_s;
    consecutive_red_ = 1;
    return;
  }
  ++consecutive_red_;
}

bool MidMatchRelocalizer::consumeTrigger(double stamp_s, std::string* reason_out,
                                         double* search_radius_out) {
  if (!cfg_.enabled || paused_ || !std::isfinite(stamp_s)) return false;
  if (stamp_s < last_trigger_s_) {
    last_trigger_s_ = -1e9;
  }
  // 1. Immediate blackout-return trigger (bypasses full 6s cooldown; guards against <0.5s spam)
  if (blackout_return_pending_ && (stamp_s - last_trigger_s_) >= 0.5) {
    blackout_return_pending_ = false;
    epoch_reset_pending_ = false;
    confirm_followup_pending_ = false;
    degraded_since_s_ = -1.0;
    consecutive_red_ = 0;
    last_trigger_s_ = stamp_s;
    ++trigger_count_;
    last_reason_ = "blackout_return";
    if (reason_out) *reason_out = last_reason_;
    if (search_radius_out) *search_radius_out = blackout_search_radius_m_;
    return true;
  }
  // 2. Rapid 2-of-2 temporal consistency confirmation follow-up (~0.35s after 1st GREEN candidate)
  if (confirm_followup_pending_) {
    if (stamp_s < confirm_armed_at_s_) {
      confirm_armed_at_s_ = stamp_s;
    }
    if ((stamp_s - confirm_armed_at_s_) >= 0.35) {
      confirm_followup_pending_ = false;
      last_trigger_s_ = stamp_s;
      ++trigger_count_;
      last_reason_ = "confirm_2of2";
      if (reason_out) *reason_out = last_reason_;
      if (search_radius_out) *search_radius_out = confirm_search_radius_m_;
      return true;
    }
    return false;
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
    if (search_radius_out) *search_radius_out = cfg_.search_radius_m;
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
    if (search_radius_out) *search_radius_out = cfg_.search_radius_m;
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
