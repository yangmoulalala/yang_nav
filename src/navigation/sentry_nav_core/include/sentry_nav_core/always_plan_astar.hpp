#pragma once

#include <Eigen/Core>
#include <string>
#include <vector>

#include "sentry_nav_core/local_costmap.hpp"

namespace sentry_nav_core {

struct PlannerConfig {
  float reroute_hysteresis_ratio = 0.15f;
  float block_confirm_s = 0.30f;
  float distinct_route_deviation_m = 1.5f;
  float distinct_reroute_confirm_s = 0.60f;
  float reroute_cooldown_s = 4.0f;
  float goal_project_max_radius_m = 4.0f;

  // Enhancements inspired by tdt-nav-kit (toggleable for clean ablation testing)
  bool reuse_search_buffers = true;          // O(1) generation-stamped scratch buffers
  bool enable_dp_hypot_simplify = true;      // ESDF-safe Douglas-Peucker + directed chord shortcut
  float dp_threshold_m = 0.10f;              // DP deviation tolerance (m)
  float simplify_min_clearance_m = 0.48f;    // Target ESDF clearance preserved by chord shortcuts
  bool enable_curve_smooth = true;           // Always-smooth ESDF-safe convex B-spline/elastic-band smoother
  int curve_smooth_iters = 24;               // Diffusion passes (controls corner fillet radius ~0.4-0.6m)
  float resample_step_m = 0.10f;             // Uniform output spacing for MPPI & lookahead consumers
};

struct PlanResult {
  std::vector<Eigen::Vector2f> path;
  Eigen::Vector2f effective_goal{0.f, 0.f};
  double path_cost = 0.0;
  bool start_was_in_obstacle = false;
  bool used_straight_breakout = false;
  bool goal_projected = false;
  bool goal_in_obstacle = false;
  bool rerouted_around_block = false;
  bool fallback_ignored_dynamic = false;
  std::string status = "OK";
};

/// Never-abort Always-Plan A* global planner:
/// 1. Enemy blocking -> replans alternate corridor/tunnel (with hysteresis)
/// 2. Start in obstacle -> outward Signed ESDF escape + straight-line breakout fallback
/// 3. Goal occupied/in obstacle -> plan directly into the raw goal (ram through until reached!)
/// 4. Unknown/out-of-map -> optimistic passable cost
class AlwaysPlanAStar {
public:
  void configure(const PlannerConfig& cfg) { cfg_ = cfg; }

  PlanResult plan(const Eigen::Vector2f& start_xy,
                  const Eigen::Vector2f& goal_xy,
                  const LocalCostmap& costmap,
                  double now_s,
                  const TerrainGrid* prior_terrain = nullptr);

  void resetRerouteState();

 private:
  bool runAStar(const Eigen::Vector2f& start_xy,
                const Eigen::Vector2f& goal_xy,
                const LocalCostmap& costmap,
                bool ignore_dynamic,
                const TerrainGrid* prior_terrain,
                std::vector<Eigen::Vector2f>& out_path,
                double& out_cost) const;

  void postProcessPath(const std::vector<Eigen::Vector2f>& raw_path,
                       const LocalCostmap& costmap,
                       bool ignore_dynamic,
                       const TerrainGrid* prior_terrain,
                       std::vector<Eigen::Vector2f>& out_path) const;

  Eigen::Vector2f projectGoalToFree(const Eigen::Vector2f& start_xy,
                                    const Eigen::Vector2f& goal_xy,
                                    const LocalCostmap& costmap,
                                    bool& projected) const;

  double evaluatePathCost(const std::vector<Eigen::Vector2f>& path,
                          const LocalCostmap& costmap,
                          const Eigen::Vector2f& robot_xy) const;

  bool isPathBlockedByDynamic(const std::vector<Eigen::Vector2f>& path,
                              const LocalCostmap& costmap,
                              const Eigen::Vector2f& robot_xy) const;

  PlannerConfig cfg_;
  std::vector<Eigen::Vector2f> active_path_;
  double active_path_cost_ = 1e9;
  Eigen::Vector2f last_goal_{1e9f, 1e9f};
  double blocked_since_s_ = -1.0;
  std::vector<Eigen::Vector2f> pending_cand_path_;
  double cand_better_since_s_ = -1.0;
  double last_distinct_switch_s_ = -1.0;
  int distinct_switch_count_ = 0;

  // Reusable O(1)-reset generation-stamped search buffers
  struct HeapNode {
    float f;
    int32_t idx;
  };
  mutable std::vector<float> g_score_buf_;
  mutable std::vector<int32_t> parent_buf_;
  mutable std::vector<uint32_t> seen_stamp_buf_;
  mutable std::vector<uint32_t> closed_stamp_buf_;
  mutable std::vector<float> cell_cost_buf_;
  mutable std::vector<uint32_t> cell_cost_stamp_buf_;
  mutable std::vector<HeapNode> open_heap_;
  mutable uint32_t search_stamp_ = 0;
  mutable uint32_t cost_stamp_ = 0;

  // Reusable occupied-goal reverse-boundary search buffers
  mutable std::vector<float> obs_dist_buf_;
  mutable std::vector<int32_t> obs_parent_buf_;
  mutable std::vector<uint32_t> obs_seen_stamp_buf_;
  mutable std::vector<uint32_t> obs_closed_stamp_buf_;
  mutable std::vector<uint32_t> obs_entry_stamp_buf_;
  mutable uint32_t obs_stamp_ = 0;

  mutable std::vector<uint32_t> bfs_stamp_buf_;
  mutable uint32_t bfs_stamp_ = 0;
};

}  // namespace sentry_nav_core
