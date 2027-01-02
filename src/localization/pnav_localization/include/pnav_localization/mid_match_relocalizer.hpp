#pragma once

#include <cstdint>
#include <string>

namespace pnav_localization {

struct MidMatchRelocConfig {
  bool enabled = true;
  double degraded_trigger_s = 3.0;
  int min_consecutive_red = 4;
  double cooldown_s = 6.0;
  double search_radius_m = 4.0;
};

/// Standalone, zero-ROS-dependency policy state machine for switchable mid-match divergence
/// global relocalization. Completely decoupled from ZLIO, continuous_match_correction, and
/// downstream navigation modules: when disabled, every hook is a zero-side-effect no-op and
/// consumeTrigger() always returns false.
class MidMatchRelocalizer {
 public:
  explicit MidMatchRelocalizer(const MidMatchRelocConfig& cfg = {});

  void configure(const MidMatchRelocConfig& cfg);
  const MidMatchRelocConfig& config() const { return cfg_; }

  void setEnabled(bool enabled);
  bool enabled() const { return cfg_.enabled; }

  /// Clear all transient divergence timers/counters/pending flags while preserving enabled/paused state.
  void reset();

  /// Update pause state (e.g., TUNNEL_DUCK gate A). Pausing clears active divergence buildup.
  void setPaused(bool paused);
  bool paused() const { return paused_; }

  /// Record an in-match ZLIO epoch reset divergence event (no-op when disabled or paused).
  void onEpochReset(double stamp_s);

  /// Record LiDAR return after a blackout (>0.5s): arms immediate relocalization with
  /// kinematic-bounded search radius clamp(1.5 + 1.2 * blackout_duration_s, 2.5, 5.5).
  void onBlackoutReturn(double stamp_s, double blackout_duration_s);

  /// Arm a rapid 2nd-of-2 temporal confirmation pass (~0.35s later) after a 1st GREEN jump candidate.
  void armConfirmationFollowup(double stamp_s, double search_radius_m);

  /// Observe a match evaluation result during in-match operation.
  /// Tracks sustained RED / 0-point degradation; any non-RED resets RED streak, while ONLY a
  /// confirmed GREEN match clears pending epoch-reset / blackout-return relocalization!
  void onSoftMatchObservation(double stamp_s, bool is_red_or_zero_pts, bool has_prior, bool paused,
                              bool is_green = false);

  /// Returns true (and atomically consumes the pending trigger, respecting cooldown_s) ONLY when
  /// enabled == true, not paused, and a relocalization trigger condition is met.
  bool consumeTrigger(double stamp_s, std::string* reason_out = nullptr,
                      double* search_radius_out = nullptr);

  /// Record completion diagnostics of a triggered relocalization attempt.
  void recordAttemptResult(bool applied_green, const std::string& summary);

  uint64_t triggerCount() const { return trigger_count_; }
  uint64_t appliedCount() const { return applied_count_; }
  int consecutiveRedCount() const { return consecutive_red_; }
  const std::string& lastReason() const { return last_reason_; }
  const std::string& lastResultSummary() const { return last_result_summary_; }

 private:
  void clearDivergenceState();

  MidMatchRelocConfig cfg_;
  bool paused_ = false;
  bool epoch_reset_pending_ = false;
  bool blackout_return_pending_ = false;
  double blackout_search_radius_m_ = 4.0;
  bool confirm_followup_pending_ = false;
  double confirm_armed_at_s_ = -1e9;
  double confirm_search_radius_m_ = 4.0;
  double degraded_since_s_ = -1.0;
  int consecutive_red_ = 0;
  double last_trigger_s_ = -1e9;
  uint64_t trigger_count_ = 0;
  uint64_t applied_count_ = 0;
  std::string last_reason_;
  std::string last_result_summary_;
};

}  // namespace pnav_localization
