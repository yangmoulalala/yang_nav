#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "sentry_nav_core/always_plan_astar.hpp"
#include "sentry_nav_core/local_costmap.hpp"
#include "sentry_nav_core/omni_mppi.hpp"
#include "sentry_nav_core/terrain_grid.hpp"

namespace sentry_nav_core {

/// Explicit yaw_mode (Fix #01): completely decouples slope zero-wr lock from free spin!
enum YawMode : uint8_t {
  YAW_FREE_SPIN = 0,    // Normal cruising: MCU free-spins, requests UNFOLDED
  YAW_NAV_WR = 1,       // Slope/narrow-corridor alignment: MCU obeys wr (even when wr==0), requests UNFOLDED
  YAW_TUNNEL_DUCK = 2   // Tunnel passage: MCU stops spin + obeys wr + requests sequential fold (FOLDED)
};

/// MCU-reported 5-state fold feedback from 0xA4.fold_state.
enum FoldState : uint8_t {
  FOLD_UNFOLDED = 0,    // Unfolded (cannot enter tunnel)
  FOLD_FOLDING = 1,     // Folding in progress (cannot enter tunnel)
  FOLD_FOLDED = 2,      // Folded in place (safe to enter tunnel)
  FOLD_UNFOLDING = 3,   // Unfolding in progress (cannot enter tunnel)
  FOLD_FAULT = 4        // Motor offline or double timeout; MCU forces chassis stop
};

inline const char* foldStateName(uint8_t state) {
  switch (state) {
    case FOLD_UNFOLDED: return "UNFOLDED";
    case FOLD_FOLDING: return "FOLDING";
    case FOLD_FOLDED: return "FOLDED";
    case FOLD_UNFOLDING: return "UNFOLDING";
    case FOLD_FAULT: return "FAULT";
    default: return "UNKNOWN";
  }
}

struct NavEngineConfig {
  bool use_prior_terrain_map = true;
  float arena_length_m = 8.0f;
  float arena_width_m = 12.0f;
  float tunnel_trigger_margin_m = 1.0f;
  float tunnel_duck_margin_m = 0.45f;
  float tunnel_exit_hysteresis_m = 0.25f;
  float tunnel_timeout_s = 15.0f;          // Max continuous TUNNEL_DUCK traversal time before retreat + reroute
  float tunnel_ban_duration_s = 30.0f;     // Soft-ban TTL on failed tunnel so A* takes an alternate route
  float tunnel_ban_cost = 60.0f;           // Per-cell soft penalty (~60x detour ratio, strictly below static wall 5000)
  float tunnel_retreat_timeout_s = 8.0f;   // Fallback switch to alternate safe exit if retreat mouth is also blocked
  bool require_fold_feedback = false;      // True in runtime configs: require fresh fold_state==FOLDED before tunnel entry
  float tunnel_fold_gate_margin_m = 0.25f; // Extra standoff clearance beyond R_circ from TERRAIN_TUNNEL before FOLDED
  float fold_state_timeout_s = 0.50f;      // Freshness timeout (s) for /chassis/fold_state
  float fold_wait_timeout_s = 3.5f;        // Max continuous WAITING_FOLD hold before global fold degradation
  float fold_fault_reroute_s = 3.0f;       // Prolonged FAULT outside tunnel triggers tunnel ban & reroute on recovery
  float slope_exit_hysteresis_m = 0.30f;
  float slope_exit_confirm_s = 0.45f;      // Minimum clear dwell time before exiting SLOPE_ALIGN (rejects real-LiDAR 1-cell jitter)
  float xy_goal_tolerance_m = 0.15f;
  float reacquire_distance_m = 0.25f;
  float replan_period_s = 0.20f;
  float control_rate_hz = 50.0f;
  float stuck_check_window_s = 1.5f;
  float stuck_min_displacement_m = 0.05f;
  float stuck_escape_speed_mps = 0.45f;
  float stuck_escape_duration_s = 0.9f;
  float overhead_confirm_s = 0.30f;
  /// Monotonic receive-time freshness timeout (s) for /localization/odometry.
  /// Sized for 200Hz odom while tolerating frontend <=0.15s input gaps and scheduling jitter.
  float odom_timeout_s = 0.50f;

  CostmapConfig costmap;
  PlannerConfig planner;
  MppiConfig mppi;
};

/// Result of evaluating monotonic receive-time freshness for /localization/odometry.
struct OdomFreshnessStatus {
  bool fresh = false;
  bool ever_received = false;
  double age_s = -1.0;
};

/// Pure helper evaluating whether odometry with receive age `age_s` is fresh under `timeout_s`.
/// Unreceived odometry (`has_odom == false`) or non-positive/non-finite timeouts are never fresh;
/// boundary `age_s <= timeout_s` is treated as fresh (negative clock deltas clamp to 0).
inline OdomFreshnessStatus evaluateOdomFreshness(bool has_odom, double age_s, double timeout_s) {
  if (!has_odom) {
    return OdomFreshnessStatus{false, false, -1.0};
  }
  if (!std::isfinite(age_s) || !std::isfinite(timeout_s) || timeout_s <= 0.0) {
    return OdomFreshnessStatus{false, true, age_s};
  }
  const double clamped_age = std::max(0.0, age_s);
  return OdomFreshnessStatus{clamped_age <= timeout_s, true, clamped_age};
}

/// Steady-clock overload of `evaluateOdomFreshness`.
inline OdomFreshnessStatus evaluateOdomFreshness(
    bool has_odom,
    std::chrono::steady_clock::time_point last_odom_rx,
    std::chrono::steady_clock::time_point now_steady,
    double timeout_s) {
  if (!has_odom) {
    return OdomFreshnessStatus{false, false, -1.0};
  }
  const double age_s = std::chrono::duration<double>(now_steady - last_odom_rx).count();
  return evaluateOdomFreshness(true, age_s, timeout_s);
}

struct NavStepInput {
  double now_s = 0.0;
  Eigen::Isometry3d T_map_odom = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d T_odom_gimbal = Eigen::Isometry3d::Identity();
  Eigen::Vector2f vel_map{0.f, 0.f};
  float yaw_enc_rad = 0.f;          // base_link +X -> gimbal_nav +X (CCW positive)
  float spin_rate_radps = 0.f;      // estimated chassis spin rate
  bool has_goal = false;
  Eigen::Vector2f goal_xy{0.f, 0.f};
  bool emergency_locked = false;    // WebUI manual control lock ONLY!
  bool has_odom = true;             // False before first /localization/odometry arrives (defaults true for offline callers)
  bool odom_fresh = true;           // False when /localization/odometry is unreceived or stale beyond odom_timeout_s
  bool has_fold_state = false;      // True when fresh MCU /chassis/fold_state feedback is available
  uint8_t fold_state = FOLD_UNFOLDED;  // MCU 0xA4.fold_state (0=UNFOLDED..4=FAULT)
  std::vector<Eigen::Vector3f> cloud_in_gimbal;
  std::shared_ptr<const std::vector<Eigen::Vector3f>> cloud_in_gimbal_ptr;  // Optional zero-copy cloud frame
  Eigen::Vector3f sensor_origin_in_gimbal{0.f, 0.f, 0.f};  // LiDAR optical center in gimbal_nav for exact 3D ray origin
  bool has_new_cloud = true;        // False when 50Hz tick has no fresh LiDAR frame (avoids turret-sweep ghosting!)
  Eigen::Isometry3d T_odom_gimbal_cloud = Eigen::Isometry3d::Identity();
  bool has_cloud_pose = false;      // True when T_odom_gimbal_cloud holds capture-time TF of cloud_in_gimbal
  uint64_t odom_epoch = 0;          // Frontend ZLIO odom epoch (increments on reset/re-anchor)
  uint64_t map_epoch = 0;           // Backend discrete map relocalization epoch
  float recommended_max_vel_mps = 0.0f;  // <= 0 means no extra localization-health speed cap
  uint8_t loc_health_mode = 0;      // LocalizationHealth::MODE_* (0=LOCKED..5=FRONTEND_FAILED)
  bool loc_locked = true;           // True when localization is locked (defaults true for offline callers)
};

struct NavStepOutput {
  // Final downlink command sent to STM32H723:
  // - vx_gimbal, vy_gimbal: translational velocity in gimbal_nav frame (m/s)
  // - wr_radps: CHASSIS (base_link) rotation angular velocity (rad/s, CCW positive); nav NEVER controls gimbal yaw!
  float vx_gimbal = 0.f;
  float vy_gimbal = 0.f;
  float wr_radps = 0.f;
  uint8_t yaw_mode = YAW_FREE_SPIN;
  uint8_t is_through_hole = 0;      // Convenience mirror: 1 iff yaw_mode == YAW_TUNNEL_DUCK
  bool pause_tx_for_lock = false;   // True ONLY when WebUI emergency_locked == true
  bool pause_match_update = false;  // Gate A: true during TUNNEL_DUCK

  // Structured FSM state for WebUI visualization & flight blackbox
  PassageMode passage_mode = PassageMode::FREE_CRUISE;
  std::string nav_state = "IDLE";   // IDLE | HOLDING_GOAL | NAVIGATING | WAITING_FOLD | FOLD_FAULT | TUNNEL_RETREAT | ESCAPE_STUCK | EMERGENCY_LOCKED
  std::string detail = "";
  float dist_to_goal_m = 0.f;
  float min_clearance_m = 10.f;
  double mppi_ms = 0.0;
  float tunnel_duck_elapsed_s = 0.f;
  bool tunnel_retreating = false;
  int tunnel_timeout_count = 0;
  uint8_t fold_state = FOLD_UNFOLDED;
  bool fold_state_fresh = false;
  bool waiting_for_fold = false;
  bool fold_fault_active = false;
  bool fold_capability_degraded = false;
  bool lock_braking_active = false;

  PlanResult plan;
  MppiOutput mppi;
};

/// Top-level single-loop navigation engine (< 200 lines of crystal-clear scheduling).
/// Zero ROS dependency — shared directly by ROS 2 NavNode, fast light_sim, and gtest!
class NavEngine {
public:
  bool loadConfigYaml(const std::string& yaml_path, std::string* error = nullptr);
  void configure(const NavEngineConfig& cfg);
  bool loadTerrainBin(const std::string& bin_path, std::string* error = nullptr);
  void clearTerrain();
  void resetForMapReload();
  TerrainGrid& terrain() { return terrain_; }
  const TerrainGrid& terrain() const { return terrain_; }
  const LocalCostmap& costmap() const { return costmap_; }
  LocalCostmap& costmap() { return costmap_; }
  const NavEngineConfig& config() const { return cfg_; }
  void setUsePriorTerrain(bool use_prior) { cfg_.use_prior_terrain_map = use_prior; }
  void setObsZMax(float z_max_m) {
    costmap_.setObsZMax(z_max_m);
    cfg_.costmap.normal_obs_z_max_m = costmap_.obsZMax();
  }
  float obsZMax() const { return costmap_.obsZMax(); }
  void setDuckObsZMax(float z_max_m) {
    costmap_.setDuckObsZMax(z_max_m);
    cfg_.costmap.duck_obs_z_max_m = costmap_.duckObsZMax();
  }
  float duckObsZMax() const { return costmap_.duckObsZMax(); }
  void setMaxVelXy(float max_vel_mps) {
    mppi_.setMaxVelXy(max_vel_mps);
    cfg_.mppi.max_vel_xy_mps = mppi_.maxVelXy();
  }
  float maxVelXy() const { return mppi_.maxVelXy(); }
  void setAllowFreePriorRayClear(bool enabled) {
    costmap_.setAllowFreePriorRayClear(enabled);
    cfg_.costmap.allow_free_prior_ray_clear = costmap_.allowFreePriorRayClear();
  }
  bool allowFreePriorRayClear() const { return costmap_.allowFreePriorRayClear(); }

  /// Single 50Hz deterministic step: input latest state + goal -> output gimbal_nav velocity & yaw_mode.
  NavStepOutput step(const NavStepInput& in);

private:
  PassageMode updatePassageMode(const Eigen::Vector2f& pos_xy, float speed_mps, double now_s,
                                bool allow_immediate_tunnel_exit = false);
  void onEnterTunnelDuck(double now_s);
  void resetTunnelTimeoutState(bool clear_retreat = true);
  bool banTunnelNear(const Eigen::Vector2f& seed_xy, double now_s);
  void triggerGlobalFoldDegradation(double now_s);
  void recordDynamicBottleneck(const Eigen::Vector2f& blk_xy, double now_s);
  bool isCostmapPointClear(float x, float y, float min_sd_m) const;
  bool isSafeTunnelRetreatAnchor(const Eigen::Vector2f& xy, float margin_m, float min_sd_m) const;
  bool selectTunnelRetreatTarget(const Eigen::Vector2f& pos_xy,
                                 float full_exit_margin,
                                 Eigen::Vector2f& out_xy,
                                 const Eigen::Vector2f* avoid_xy = nullptr,
                                 float avoid_radius_m = 0.0f) const;
  void resetStuckState();

  NavEngineConfig cfg_;
  TerrainGrid terrain_;
  LocalCostmap costmap_;
  AlwaysPlanAStar planner_;
  OmniMppiController mppi_;

  // Single top-level explicit hysteretic state
  PassageMode passage_mode_ = PassageMode::FREE_CRUISE;
  bool on_slope_context_ = false;   // True when current/upcoming passage involves a slope (incl. slope+tunnel)
  bool holding_goal_ = false;
  bool has_last_raw_goal_ = false;
  Eigen::Vector2f last_raw_goal_xy_{0.f, 0.f};
  bool has_tunnel_anchor_ = false;
  Eigen::Vector2f tunnel_anchor_xy_{0.f, 0.f};
  bool has_slope_anchor_ = false;
  Eigen::Vector2f slope_anchor_xy_{0.f, 0.f};
  bool has_narrow_corridor_ = false;
  float narrow_corridor_axis_rad_ = 0.0f;
  double last_replan_s_ = -1e9;
  double last_step_s_ = -1e9;
  PlanResult last_plan_;

  // Gate B overhead clearance & SLOPE_ALIGN exit persistence timers
  double overhead_clear_since_s_ = -1.0;
  double slope_clear_since_s_ = -1.0;

  // Tunnel traversal timeout & retreat-then-reroute state
  bool has_last_outside_tunnel_ = false;
  Eigen::Vector2f last_outside_tunnel_xy_{0.f, 0.f};
  bool has_tunnel_entry_safe_ = false;
  Eigen::Vector2f tunnel_entry_safe_xy_{0.f, 0.f};
  double tunnel_duck_elapsed_s_ = 0.0;
  double last_tunnel_tick_s_ = -1.0;
  bool tunnel_retreating_ = false;
  double tunnel_retreat_started_s_ = -1.0;
  bool tunnel_retreat_tried_alt_ = false;
  Eigen::Vector2f tunnel_retreat_xy_{0.f, 0.f};
  bool has_pending_ban_seed_ = false;
  Eigen::Vector2f pending_ban_seed_xy_{0.f, 0.f};
  int tunnel_ban_seq_ = 0;
  int tunnel_timeout_count_ = 0;

  // Decision A3 brake-then-pause lock tracking & discrete map_epoch tracking
  bool has_lock_start_ = false;
  double lock_started_s_ = -1.0;
  bool has_last_map_epoch_ = false;
  uint64_t last_map_epoch_ = 0;

  // B3: Off-screen dynamic bottleneck soft-ban pool (remembers blocked corridor past 6m LiDAR range)
  struct DynamicBottleneckSlot {
    bool active = false;
    std::string name;
    Eigen::Vector2f xy{0.f, 0.f};
    double stamp_s = -1e9;
  };
  static constexpr size_t kMaxBottleneckSlots = 4;
  std::array<DynamicBottleneckSlot, kMaxBottleneckSlots> bottleneck_slots_{};

  // MCU fold_state == FAULT & global fold-actuator degradation supervisor (B10 + real rmpp 1.0s pulses)
  double fold_fault_elapsed_s_ = 0.0;
  double last_fold_fault_tick_s_ = -1.0;
  bool fold_fault_banned_tunnel_ = false;
  int fold_fault_ticks_ = 0;
  bool prev_fold_fault_debounced_ = false;
  std::vector<double> fold_fault_episode_times_;
  bool fold_capability_degraded_ = false;
  double fold_degraded_until_s_ = -1.0;
  double waiting_fold_elapsed_s_ = 0.0;
  double last_waiting_fold_tick_s_ = -1.0;

  // Unified output slew-rate limiter (prevents step jumps on ESCAPE_STUCK transitions)
  Eigen::Vector2f last_cmd_vel_world_{0.f, 0.f};
  double last_cmd_vel_s_ = -1.0;

  // Stuck watchdog state
  Eigen::Vector2f stuck_anchor_xy_{0.f, 0.f};
  double stuck_anchor_s_ = -1.0;
  double escape_until_s_ = -1.0;
  Eigen::Vector2f escape_dir_{1.f, 0.f};
  Eigen::Vector2f escape_start_xy_{0.f, 0.f};
  float escape_start_cl_ = 0.0f;
  float escape_start_hard_cl_ = 10.0f;
  float escape_speed_mps_ = 0.45f;
  bool escape_pure_rot_fallback_ = false;
  bool has_stuck_cluster_ = false;
  Eigen::Vector2f stuck_cluster_xy_{0.f, 0.f};
  int consecutive_escape_fails_ = 0;
  std::vector<Eigen::Vector2f> failed_escape_dirs_;
};

}  // namespace sentry_nav_core
