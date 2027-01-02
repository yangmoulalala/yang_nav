#pragma once

#include <Eigen/Core>
#include <cstdint>
#include <random>
#include <vector>

#include "sentry_nav_core/local_costmap.hpp"

namespace sentry_nav_core {

enum class PassageMode : uint8_t {
  FREE_CRUISE = 0,   // yaw_mode = 0 (FREE_SPIN): 2-DOF MPPI (vx, vy), wr = 0
  SLOPE_ALIGN = 1,   // yaw_mode = 1 (NAV_WR):    3-DOF MPPI (vx, vy, wr), hole = 0
  TUNNEL_DUCK = 2    // yaw_mode = 2 (TUNNEL_DUCK): 3-DOF MPPI (vx, vy, wr), hole = 1
};

inline const char* passageModeName(PassageMode m) {
  switch (m) {
    case PassageMode::FREE_CRUISE: return "FREE_CRUISE";
    case PassageMode::SLOPE_ALIGN: return "SLOPE_ALIGN";
    case PassageMode::TUNNEL_DUCK: return "TUNNEL_DUCK";
  }
  return "FREE_CRUISE";
}

struct MppiConfig {
  int horizon_steps = 20;
  float dt_s = 0.05f;
  int num_samples = 256;
  float temperature = 0.35f;
  float noise_std_vx = 0.45f;
  float noise_std_vy = 0.45f;
  float noise_std_wr = 0.80f;
  float max_vel_xy_mps = 2.2f;
  float tunnel_max_vel_mps = 1.8f;
  float slope_max_vel_mps = 1.8f;
  float max_acc_xy_mps2 = 4.0f;
  float max_wr_radps = 2.8f;
  float max_acc_wr_radps2 = 8.0f;
  float brake_window_s = 0.25f;
  float weight_path = 14.0f;
  float weight_progress = 10.0f;
  float weight_obstacle = 45.0f;
  float weight_smooth = 1.5f;
  float weight_yaw_align = 22.0f;
  // Enhancements inspired by tdt-nav-kit (toggleable for clean ablation testing)
  bool enable_cubic_shot_seed = true;    // Analytical cubic BVP optimal-time Shot seed trajectory
  float weight_passage_axis_vel = 1.8f;  // Gentle lateral-velocity alignment along tunnel/slope axis
};

struct MppiInput {
  Eigen::Vector2f pos_map{0.f, 0.f};
  Eigen::Vector2f vel_map{0.f, 0.f};
  float yaw_base_map = 0.f;
  float spin_rate_radps = 0.f;
  PassageMode mode = PassageMode::FREE_CRUISE;
  bool on_slope = false;           // True when on/approaching a slope (including composite slope+tunnel terrain)
  float target_axis_rad = 0.f;
  bool use_axis_prior = false;
  bool allow_goal_ram = false;
  float goal_ram_radius_m = 0.0f;
  float control_dt_s = 0.02f;               // Actual control loop period (50Hz = 0.02s)
  float max_vel_override_mps = 0.0f;        // > 0 caps effective vmax (e.g. degraded localization / LiDAR blackout)
  bool goal_is_dynamic_occ = false;         // True when goal is occupied by dynamic enemy vs static wall
  Eigen::Vector2f raw_goal_map{0.f, 0.f};   // Exact raw goal position for tight goal-footprint RAM masking
};

struct MppiOutput {
  Eigen::Vector2f vel_world{0.f, 0.f};
  float wr_radps = 0.f;
  float min_predicted_clearance_m = 10.f;
  double solve_time_ms = 0.0;
  std::vector<Eigen::Vector2f> best_trajectory;
};

/// 90-degree 4-way symmetric shortest yaw error in [-pi/4, +pi/4].
inline float symmetricYawError90(float target_rad, float current_rad) {
  const float d = target_rad - current_rad;
  return 0.25f * std::atan2(std::sin(4.0f * d), std::cos(4.0f * d));
}

/// Effective swept-square spin angle shared by MPPI rollout checks and active escape footprint checks.
inline float effectiveSpinSweepRad(PassageMode mode, float spin_rate_radps, const MppiConfig& cfg) {
  if (mode == PassageMode::FREE_CRUISE) return 1.5707963f;
  const float excess_spin = std::max(0.0f, std::abs(spin_rate_radps) - cfg.max_wr_radps);
  return std::min(1.5707963f, excess_spin * cfg.brake_window_s);
}

/// Standalone 50Hz C++20 Omni-MPPI controller:
/// - Fixed-world frame (map) rollout with decoupled control-slew anchor & terrain-aware tracking-lag budget
/// - Exact fractional time-base warm-start shifting (control_dt_s / dt_s)
/// - Automatically runs 2-DOF (vx, vy) in FREE_CRUISE and 3-DOF (vx, vy, wr) in TUNNEL_DUCK/SLOPE_ALIGN
/// - Queries conservative 20-disk flush-edge cover on Signed ESDF with horizon spin-sweep decay
/// - Always injects deterministic Pure-Pursuit (+ optional Cubic Shot) seed trajectories & post-blend safety guard
class OmniMppiController {
public:
  OmniMppiController();
  void configure(const MppiConfig& cfg);
  void setMaxVelXy(float max_vel_mps);
  float maxVelXy() const { return cfg_.max_vel_xy_mps; }
  void resetTrajectoryWarmStart();
  void resetWarmStart();

  MppiOutput solve(const MppiInput& in,
                   const std::vector<Eigen::Vector2f>& path,
                   const LocalCostmap& costmap);

private:
  MppiConfig cfg_;
  float base_tunnel_max_vel_mps_ = 1.8f;
  float base_slope_max_vel_mps_ = 1.8f;
  std::vector<Eigen::Vector3f> warm_u_;  // (vx_world, vy_world, wr_chassis) per step
  bool warm_u_valid_ = false;
  Eigen::Vector2f vel_est_{0.f, 0.f};
  bool has_vel_est_ = false;
  Eigen::Vector2f last_vel_cmd_{0.f, 0.f};
  bool has_last_vel_cmd_ = false;
  Eigen::Vector2f vel_drag_est_{0.f, 0.f};  // Smooth disturbance-observer estimate of slope/friction velocity deficit
  float last_wr_cmd_ = 0.0f;             // Previous commanded chassis angular velocity (rad/s)
  std::mt19937 rng_;
};

}  // namespace sentry_nav_core
