#include "sentry_nav_core/nav_engine.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <filesystem>

namespace sentry_nav_core {

namespace {
inline float yawOf(const Eigen::Matrix3d& R) {
  return static_cast<float>(std::atan2(R(1, 0), R(0, 0)));
}
}  // namespace

bool NavEngine::loadConfigYaml(const std::string& yaml_path, std::string* error) {
  if (!std::filesystem::exists(yaml_path)) {
    if (error) *error = "config file not found: " + yaml_path;
    return false;
  }
  YAML::Node root;
  try {
    root = YAML::LoadFile(yaml_path);
  } catch (const std::exception& e) {
    if (error) *error = std::string("invalid YAML in ") + yaml_path + ": " + e.what();
    return false;
  }
  NavEngineConfig c;
  if (const auto sw = root["switches"]) {
    c.use_prior_terrain_map = sw["use_prior_terrain_map"].as<bool>(c.use_prior_terrain_map);
  }
  if (const auto ar = root["arena"]) {
    c.arena_length_m = ar["length_m"].as<float>(8.0f);
    c.arena_width_m = ar["width_m"].as<float>(12.0f);
    c.costmap.arena_length_m = c.arena_length_m;
    c.costmap.arena_width_m = c.arena_width_m;
    c.costmap.gimbal_height_m = ar["gimbal_height_m"].as<float>(0.05f);
  }
  if (const auto rb = root["robot"]) {
    c.costmap.chassis_width_m = rb["chassis_width_m"].as<float>(0.594f);
    c.costmap.self_filter_margin_m = rb["self_filter_margin_m"].as<float>(0.04f);
    c.mppi.brake_window_s = rb["brake_window_s"].as<float>(0.25f);
  }
  if (const auto pc = root["perception"]) {
    c.costmap.grid_resolution_m = pc["grid_resolution_m"].as<float>(0.05f);
    c.costmap.obstacle_ttl_s = pc["obstacle_ttl_s"].as<float>(0.8f);
    if (pc["no_prior_obstacle_ttl_s"]) {
      const float v = pc["no_prior_obstacle_ttl_s"].as<float>(c.costmap.no_prior_obstacle_ttl_s);
      if (std::isfinite(v) && v >= 0.2f) c.costmap.no_prior_obstacle_ttl_s = v;
    }
    c.costmap.near_override_radius_m = pc["near_override_radius_m"].as<float>(3.0f);
    if (pc["allow_free_prior_ray_clear"]) {
      c.costmap.allow_free_prior_ray_clear = pc["allow_free_prior_ray_clear"].as<bool>(false);
    }
    if (pc["prior_clear_confirm_s"]) {
      const float v = pc["prior_clear_confirm_s"].as<float>(c.costmap.prior_clear_confirm_s);
      if (std::isfinite(v) && v >= 0.0f) c.costmap.prior_clear_confirm_s = v;
    }
    if (pc["prior_clear_hold_s"]) {
      const float v = pc["prior_clear_hold_s"].as<float>(c.costmap.prior_clear_hold_s);
      if (std::isfinite(v) && v >= 0.5f) c.costmap.prior_clear_hold_s = v;
    }
    c.costmap.obs_z_min_m = pc["obs_z_min_m"].as<float>(0.06f);
    c.costmap.normal_obs_z_max_m = pc["normal_obs_z_max_m"].as<float>(0.21f);
    c.costmap.duck_obs_z_max_m = pc["duck_obs_z_max_m"].as<float>(c.costmap.normal_obs_z_max_m);
    c.costmap.overhead_check_radius_m = pc["overhead_check_radius_m"].as<float>(0.60f);
    c.costmap.overhead_z_min_m = pc["overhead_z_min_m"].as<float>(0.22f);
    c.costmap.overhead_z_max_m = pc["overhead_z_max_m"].as<float>(0.45f);
    c.costmap.overhead_min_points = pc["overhead_min_points"].as<int>(6);
  }
  if (const auto ps = root["passage"]) {
    c.tunnel_trigger_margin_m = ps["tunnel_trigger_margin_m"].as<float>(1.0f);
    c.tunnel_duck_margin_m = ps["tunnel_duck_margin_m"].as<float>(0.45f);
    c.tunnel_exit_hysteresis_m = ps["tunnel_exit_hysteresis_m"].as<float>(0.25f);
    c.slope_exit_hysteresis_m = ps["slope_exit_hysteresis_m"].as<float>(0.30f);
    if (ps["slope_exit_confirm_s"]) {
      const float v = ps["slope_exit_confirm_s"].as<float>(c.slope_exit_confirm_s);
      if (std::isfinite(v) && v >= 0.0f) c.slope_exit_confirm_s = v;
    }
    if (ps["tunnel_timeout_s"]) {
      const float v = ps["tunnel_timeout_s"].as<float>(c.tunnel_timeout_s);
      if (std::isfinite(v) && v > 0.0f) c.tunnel_timeout_s = v;
    }
    if (ps["tunnel_ban_duration_s"]) {
      const float v = ps["tunnel_ban_duration_s"].as<float>(c.tunnel_ban_duration_s);
      if (std::isfinite(v) && v > 0.0f) c.tunnel_ban_duration_s = v;
    }
    if (ps["tunnel_ban_cost"]) {
      const float v = ps["tunnel_ban_cost"].as<float>(c.tunnel_ban_cost);
      if (std::isfinite(v) && v > 0.0f) c.tunnel_ban_cost = v;
    }
    if (ps["tunnel_retreat_timeout_s"]) {
      const float v = ps["tunnel_retreat_timeout_s"].as<float>(c.tunnel_retreat_timeout_s);
      if (std::isfinite(v) && v > 0.0f) c.tunnel_retreat_timeout_s = v;
    }
    if (ps["require_fold_feedback"]) {
      c.require_fold_feedback = ps["require_fold_feedback"].as<bool>(c.require_fold_feedback);
    }
    if (ps["tunnel_fold_gate_margin_m"]) {
      const float v = ps["tunnel_fold_gate_margin_m"].as<float>(c.tunnel_fold_gate_margin_m);
      if (std::isfinite(v) && v >= 0.0f) c.tunnel_fold_gate_margin_m = v;
    }
    if (ps["fold_state_timeout_s"]) {
      const float v = ps["fold_state_timeout_s"].as<float>(c.fold_state_timeout_s);
      if (std::isfinite(v) && v > 0.0f) c.fold_state_timeout_s = v;
    }
    if (ps["fold_wait_timeout_s"]) {
      const float v = ps["fold_wait_timeout_s"].as<float>(c.fold_wait_timeout_s);
      if (std::isfinite(v) && v >= 0.0f) c.fold_wait_timeout_s = v;
    }
    if (ps["fold_fault_reroute_s"]) {
      const float v = ps["fold_fault_reroute_s"].as<float>(c.fold_fault_reroute_s);
      if (std::isfinite(v) && v >= 0.0f) c.fold_fault_reroute_s = v;
    }
  }
  if (const auto pl = root["planner"]) {
    const float hz = pl["replan_rate_hz"].as<float>(5.0f);
    c.replan_period_s = 1.0f / std::max(1.0f, hz);
    c.costmap.inflation_radius_m = pl["inflation_radius_m"].as<float>(0.65f);
    c.costmap.unknown_cell_cost = pl["unknown_cell_cost"].as<float>(2.0f);
    c.costmap.no_go_soft_cost = pl["no_go_soft_cost"].as<float>(50.0f);
    c.costmap.dynamic_block_cost = pl["dynamic_block_cost"].as<float>(80.0f);
    c.planner.reroute_hysteresis_ratio = pl["reroute_hysteresis_ratio"].as<float>(0.15f);
    c.planner.block_confirm_s = pl["block_confirm_s"].as<float>(0.30f);
    c.planner.distinct_route_deviation_m = pl["distinct_route_deviation_m"].as<float>(1.5f);
    c.planner.distinct_reroute_confirm_s = pl["distinct_reroute_confirm_s"].as<float>(0.60f);
    c.planner.reroute_cooldown_s = pl["reroute_cooldown_s"].as<float>(4.0f);
  }
  if (const auto ct = root["controller"]) {
    if (ct["control_rate_hz"]) {
      const float hz = ct["control_rate_hz"].as<float>(c.control_rate_hz);
      if (std::isfinite(hz) && hz >= 10.0f && hz <= 200.0f) c.control_rate_hz = hz;
    }
    c.xy_goal_tolerance_m = ct["xy_goal_tolerance_m"].as<float>(0.15f);
    c.reacquire_distance_m = ct["reacquire_distance_m"].as<float>(0.25f);
    c.mppi.horizon_steps = ct["horizon_steps"].as<int>(20);
    c.mppi.dt_s = ct["dt_s"].as<float>(0.05f);
    c.mppi.num_samples = ct["num_samples"].as<int>(256);
    c.mppi.temperature = ct["temperature"].as<float>(0.35f);
    c.mppi.noise_std_vx = ct["noise_std_vx"].as<float>(0.45f);
    c.mppi.noise_std_vy = ct["noise_std_vy"].as<float>(0.45f);
    c.mppi.noise_std_wr = ct["noise_std_wr"].as<float>(0.80f);
    c.mppi.max_vel_xy_mps = ct["max_vel_xy_mps"].as<float>(2.2f);
    c.mppi.tunnel_max_vel_mps = ct["tunnel_max_vel_mps"].as<float>(1.8f);
    c.mppi.slope_max_vel_mps = ct["slope_max_vel_mps"].as<float>(1.8f);
    c.mppi.max_acc_xy_mps2 = ct["max_acc_xy_mps2"].as<float>(4.0f);
    c.mppi.max_wr_radps = ct["max_wr_radps"].as<float>(2.8f);
    c.mppi.max_acc_wr_radps2 = ct["max_acc_wr_radps2"].as<float>(8.0f);
    c.mppi.weight_path = ct["weight_path"].as<float>(14.0f);
    c.mppi.weight_progress = ct["weight_progress"].as<float>(10.0f);
    c.mppi.weight_obstacle = ct["weight_obstacle"].as<float>(45.0f);
    c.mppi.weight_smooth = ct["weight_smooth"].as<float>(1.5f);
    c.mppi.weight_yaw_align = ct["weight_yaw_align"].as<float>(22.0f);
    c.stuck_check_window_s = ct["stuck_check_window_s"].as<float>(1.5f);
    c.stuck_min_displacement_m = ct["stuck_min_displacement_m"].as<float>(0.05f);
    c.stuck_escape_speed_mps = ct["stuck_escape_speed_mps"].as<float>(0.45f);
    c.stuck_escape_duration_s = ct["stuck_escape_duration_s"].as<float>(0.9f);
    if (ct["odom_timeout_s"]) {
      const float parsed_timeout = ct["odom_timeout_s"].as<float>(c.odom_timeout_s);
      if (std::isfinite(parsed_timeout) && parsed_timeout > 0.0f) {
        c.odom_timeout_s = parsed_timeout;
      }
    }
  }

  configure(c);
  return true;
}

void NavEngine::configure(const NavEngineConfig& cfg) {
  cfg_ = cfg;
  costmap_.configure(cfg_.costmap);
  planner_.configure(cfg_.planner);
  mppi_.configure(cfg_.mppi);
  if (!terrain_.empty()) {
    if (std::abs(terrain_.tunnelTriggerMargin() - cfg_.tunnel_trigger_margin_m) > 1e-4f) {
      terrain_.rebuildTunnelTrigger(cfg_.tunnel_trigger_margin_m);
    }
    if (std::abs(terrain_.tunnelDuckMargin() - cfg_.tunnel_duck_margin_m) > 1e-4f) {
      terrain_.rebuildTunnelDuck(cfg_.tunnel_duck_margin_m);
    }
  }
}

void NavEngine::resetForMapReload() {
  costmap_.invalidateStaticCache();
  costmap_.clearAllTacticalZones();
  planner_.resetRerouteState();
  last_plan_ = PlanResult{};
  last_replan_s_ = -1e9;
  holding_goal_ = false;
  has_last_raw_goal_ = false;
  passage_mode_ = PassageMode::FREE_CRUISE;
  on_slope_context_ = false;
  has_tunnel_anchor_ = false;
  has_slope_anchor_ = false;
  has_narrow_corridor_ = false;
  overhead_clear_since_s_ = -1.0;
  slope_clear_since_s_ = -1.0;
  has_last_outside_tunnel_ = false;
  has_lock_start_ = false;
  lock_started_s_ = -1.0;
  has_last_map_epoch_ = false;
  last_map_epoch_ = 0;
  for (size_t i = 0; i < kMaxBottleneckSlots; ++i) {
    bottleneck_slots_[i].active = false;
    bottleneck_slots_[i].name = "dyn_bottleneck_" + std::to_string(i);
    bottleneck_slots_[i].xy.setZero();
    bottleneck_slots_[i].stamp_s = -1e9;
  }
  fold_fault_elapsed_s_ = 0.0;
  last_fold_fault_tick_s_ = -1.0;
  fold_fault_banned_tunnel_ = false;
  fold_fault_ticks_ = 0;
  prev_fold_fault_debounced_ = false;
  fold_fault_episode_times_.clear();
  fold_capability_degraded_ = false;
  fold_degraded_until_s_ = -1.0;
  waiting_fold_elapsed_s_ = 0.0;
  last_waiting_fold_tick_s_ = -1.0;
  last_cmd_vel_world_.setZero();
  last_cmd_vel_s_ = -1.0;
  resetStuckState();
  resetTunnelTimeoutState(true);
  mppi_.resetWarmStart();
}

void NavEngine::clearTerrain() {
  terrain_.clear();
  resetForMapReload();
}

bool NavEngine::loadTerrainBin(const std::string& bin_path, std::string* error) {
  if (!terrain_.loadBin(bin_path, error)) return false;
  if (std::abs(terrain_.tunnelTriggerMargin() - cfg_.tunnel_trigger_margin_m) > 1e-4f) {
    terrain_.rebuildTunnelTrigger(cfg_.tunnel_trigger_margin_m);
  }
  if (std::abs(terrain_.tunnelDuckMargin() - cfg_.tunnel_duck_margin_m) > 1e-4f) {
    terrain_.rebuildTunnelDuck(cfg_.tunnel_duck_margin_m);
  }
  resetForMapReload();
  return true;
}

PassageMode NavEngine::updatePassageMode(const Eigen::Vector2f& pos_xy, float speed_mps, double now_s,
                                         bool allow_immediate_tunnel_exit) {
  if (!cfg_.use_prior_terrain_map || terrain_.empty()) {
    // Pure no-prior mode: never blindly duck, treat 250mm tunnel lintel as solid wall and go around!
    on_slope_context_ = false;
    slope_clear_since_s_ = -1.0;
    return PassageMode::FREE_CRUISE;
  }

  // Path-aware lookahead entry check:
  // - TUNNEL_DUCK: look >= 0.75m ahead along global path (combined with tunnel_duck_margin_m for ducking & align-on-the-fly)
  // - SLOPE_ALIGN: look >= 0.85m ahead along global path for TERRAIN_SLOPE OR true two-sided narrow corridors
  //   whose wall-to-wall width is narrower than spinning clearance (2*(R_circ + 0.04m)) yet passable when aligned!
  const float tunnel_lead = std::max(0.75f, speed_mps * 0.55f);
  const float slope_lead = std::max(0.85f, speed_mps * 0.55f);
  const float slope_stay_lead = slope_lead + cfg_.slope_exit_hysteresis_m;
  const bool in_slope_align = (passage_mode_ == PassageMode::SLOPE_ALIGN);
  const float eff_slope_lead = in_slope_align ? slope_stay_lead : slope_lead;
  const float r_circ = 0.5f * std::sqrt(2.0f) * cfg_.costmap.chassis_width_m;
  // Close the dead zone between FREE_CRUISE safe_margin (r_circ + 0.09m = 0.51m) and narrow-corridor
  // 3-DOF aligned-square handoff (enter at r_circ + 0.07m = 0.49m, exit with +0.09m hysteresis at 0.58m).
  const float narrow_enter_sd = r_circ + 0.07f;
  const float narrow_exit_sd = r_circ + 0.16f;
  const float eff_narrow_sd = in_slope_align ? narrow_exit_sd : narrow_enter_sd;
  const float narrow_min_sd = 0.5f * cfg_.costmap.chassis_width_m - 0.05f;
  const bool costmap_ready = (costmap_.width() > 1 && costmap_.height() > 1);

  // Sphere-trace ESDF along unit direction u up to max_half to measure exact free-space span to wall.
  auto rayDistToWall = [&](const Eigen::Vector2f& p, const Eigen::Vector2f& u, float max_half) -> float {
    float d = 0.0f;
    for (int step = 0; step < 12 && d < max_half; ++step) {
      const float sd = costmap_.signedDistance(p.x() + u.x() * d, p.y() + u.y() * d);
      if (sd <= 0.0f) return std::max(0.0f, d + sd);
      d += std::max(0.04f, sd);
    }
    return max_half;
  };
  // Two-sided narrow corridor & diagonal corner-pinch check:
  // Rejects single walls and convex outer corners (where ESDF rises into open space on one side),
  // while catching both straight chutes (ray width < 2*max_sd) and corner-to-corner diagonal pinches
  // (where 1D rays can slip past a corner tip, yet ESDF strictly drops on BOTH sides of a medial ridge!).
  auto isTwoSidedNarrow = [&](const Eigen::Vector2f& p, const Eigen::Vector2f& normal_hint, float max_sd) -> bool {
    if (!costmap_ready) return false;
    const float sd = costmap_.signedDistance(p.x(), p.y());
    if (!(sd < max_sd && sd > narrow_min_sd)) return false;
    const float max_half = max_sd + 0.25f;
    const float max_width = 2.0f * max_sd;
    float best_w = 1e9f;
    Eigen::Vector2f probe_axes[6];
    int num_axes = 0;
    if (normal_hint.squaredNorm() > 0.25f) {
      probe_axes[num_axes++] = normal_hint.normalized();
    }
    const Eigen::Vector2f grad = costmap_.signedGradient(p.x(), p.y());
    if (grad.norm() > 0.15f) {
      probe_axes[num_axes++] = grad.normalized();
    }
    static constexpr float kAxes[4][2] = {{1.f, 0.f}, {0.f, 1.f}, {0.70710678f, 0.70710678f}, {-0.70710678f, 0.70710678f}};
    for (const auto& a : kAxes) {
      probe_axes[num_axes++] = Eigen::Vector2f(a[0], a[1]);
    }
    for (int k = 0; k < num_axes; ++k) {
      const Eigen::Vector2f& u = probe_axes[k];
      best_w = std::min(best_w, rayDistToWall(p, u, max_half) + rayDistToWall(p, -u, max_half));
    }
    if (best_w < max_width && best_w > 2.0f * narrow_min_sd) {
      return true;
    }
    // Medial-ridge pinch check along cross-section axes: true only when BOTH +/- sides drop in ESDF!
    const int ridge_axes = std::min(num_axes, 4);
    for (int k = 0; k < ridge_axes; ++k) {
      const Eigen::Vector2f& u = probe_axes[k];
      for (float delta : {0.15f, 0.22f}) {
        const float sd_p = costmap_.signedDistance(p.x() + u.x() * delta, p.y() + u.y() * delta);
        const float sd_m = costmap_.signedDistance(p.x() - u.x() * delta, p.y() - u.y() * delta);
        if (sd_p < sd - 0.02f && sd_m < sd - 0.02f &&
            (sd_p + sd_m + 2.0f * delta) < max_width + 0.06f) {
          return true;
        }
      }
    }
    return false;
  };

  size_t start_i = 0;
  if (last_plan_.path.size() >= 2) {
    float best_d2 = 1e9f;
    for (size_t i = 0; i < last_plan_.path.size(); ++i) {
      const float d2 = (last_plan_.path[i] - pos_xy).squaredNorm();
      if (d2 < best_d2) { best_d2 = d2; start_i = i; }
    }
  }
  auto pathNormalAt = [&](size_t idx) -> Eigen::Vector2f {
    if (last_plan_.path.size() < 2) return Eigen::Vector2f::Zero();
    const size_t ia = (idx > 0) ? (idx - 1) : 0;
    const size_t ib = std::min(last_plan_.path.size() - 1, idx + 1);
    const Eigen::Vector2f tang = last_plan_.path[ib] - last_plan_.path[ia];
    if (tang.norm() < 1e-3f) return Eigen::Vector2f::Zero();
    return Eigen::Vector2f(-tang.y(), tang.x()).normalized();
  };

  const Eigen::Vector2f pos_normal = pathNormalAt(start_i);
  bool entering_tunnel = terrain_.inTunnelDuck(pos_xy.x(), pos_xy.y());
  if (entering_tunnel && fold_capability_degraded_ &&
      terrain_.tunnelGeoDistance(pos_xy.x(), pos_xy.y()) > 0.15f) {
    // Fold actuator is globally degraded and chassis is outside the lintel: do not magnetically re-duck
    // while pulling away onto an open/slope detour (path lookahead below still catches intentional entry).
    entering_tunnel = false;
  }
  const bool pos_on_slope = (terrain_.labelAt(pos_xy.x(), pos_xy.y()) == TERRAIN_SLOPE);
  bool entering_slope = pos_on_slope || terrain_.inSlopeRegion(pos_xy.x(), pos_xy.y(), 0.25f);
  const bool pos_is_narrow_enter = isTwoSidedNarrow(pos_xy, pos_normal, eff_narrow_sd);
  bool entering_narrow = pos_is_narrow_enter;
  bool tunnel_has_climb = false;
  const float z_here = terrain_.groundZAt(pos_xy.x(), pos_xy.y(), 0.0f);
  if (entering_tunnel) {
    tunnel_anchor_xy_ = pos_xy;
    has_tunnel_anchor_ = true;
  }
  bool found_path_slope_anchor = false;
  if (pos_on_slope) {
    slope_anchor_xy_ = pos_xy;
    has_slope_anchor_ = true;
  }

  // Always scan the global path ahead to detect upcoming tunnels/slopes/narrow corridors AND
  // continuously refresh slope_anchor_xy_ (prevents 60-deg corner jitter on hexagonal fortresses)
  // and narrow_corridor_axis_rad_ along the true straight corridor span!
  int first_narrow_i = pos_is_narrow_enter ? static_cast<int>(start_i) : -1;
  int last_narrow_i = first_narrow_i;
  float narrow_span_acc = 0.0f;
  if (last_plan_.path.size() >= 2) {
    const float max_lead = std::max(tunnel_lead, eff_slope_lead);
    const float max_scan = max_lead + 0.90f;
    float acc = 0.0f;
    for (size_t i = start_i; i + 1 < last_plan_.path.size() && acc < max_scan; ++i) {
      const float seg = (last_plan_.path[i + 1] - last_plan_.path[i]).norm();
      acc += seg;
      const Eigen::Vector2f& pt = last_plan_.path[i + 1];
      if (!entering_tunnel && acc <= tunnel_lead && terrain_.inTunnelDuck(pt.x(), pt.y())) {
        entering_tunnel = true;
        tunnel_anchor_xy_ = pt;
        has_tunnel_anchor_ = true;
      }
      if (!found_path_slope_anchor && acc <= eff_slope_lead &&
          terrain_.labelAt(pt.x(), pt.y()) == TERRAIN_SLOPE) {
        entering_slope = true;
        found_path_slope_anchor = true;
        // Prefer the upcoming path TERRAIN_SLOPE cell whenever not physically standing on a slope cell
        // (smoothly pre-aligns to the exact fortress entry/exit ramp face instead of nearest corner!).
        if (!pos_on_slope) {
          slope_anchor_xy_ = pt;
          has_slope_anchor_ = true;
        }
      }
      if (!tunnel_has_climb && acc <= tunnel_lead) {
        const TerrainLabel pt_lab = terrain_.labelAt(pt.x(), pt.y());
        if (pt_lab == TERRAIN_SLOPE ||
            (pt_lab == TERRAIN_TUNNEL && std::abs(terrain_.groundZAt(pt.x(), pt.y(), z_here) - z_here) >= 0.05f)) {
          tunnel_has_climb = true;
        }
      }
      const Eigen::Vector2f pt_norm = pathNormalAt(i + 1);
      if (first_narrow_i < 0) {
        if (acc <= eff_slope_lead && isTwoSidedNarrow(pt, pt_norm, eff_narrow_sd)) {
          entering_narrow = true;
          first_narrow_i = static_cast<int>(i + 1);
          last_narrow_i = first_narrow_i;
          narrow_span_acc = 0.0f;
        }
      } else if (narrow_span_acc < 0.90f) {
        if (isTwoSidedNarrow(pt, pt_norm, narrow_exit_sd)) {
          last_narrow_i = static_cast<int>(i + 1);
          narrow_span_acc += seg;
        } else if (acc > eff_slope_lead) {
          break;
        }
      }
    }
  }

  // Refresh narrow corridor alignment axis from the true inside-corridor chord (or wall tangent fallback).
  if (first_narrow_i >= 0 && last_plan_.path.size() >= 2) {
    const Eigen::Vector2f chord = last_plan_.path[static_cast<size_t>(last_narrow_i)] -
                                  last_plan_.path[static_cast<size_t>(first_narrow_i)];
    if (chord.norm() >= 0.25f) {
      narrow_corridor_axis_rad_ = std::atan2(chord.y(), chord.x());
      has_narrow_corridor_ = true;
    } else {
      const Eigen::Vector2f& ref_pt = last_plan_.path[static_cast<size_t>(first_narrow_i)];
      const Eigen::Vector2f grad = costmap_.signedGradient(ref_pt.x(), ref_pt.y());
      if (grad.norm() > 0.25f) {
        // Wall tangent = perpendicular to outward ESDF gradient (90-deg symmetric!)
        narrow_corridor_axis_rad_ = std::atan2(grad.y(), grad.x()) + static_cast<float>(M_PI * 0.5);
        has_narrow_corridor_ = true;
      } else {
        const size_t ia = (first_narrow_i > 0) ? static_cast<size_t>(first_narrow_i - 1) : 0;
        const size_t ib = std::min(last_plan_.path.size() - 1, static_cast<size_t>(first_narrow_i + 2));
        const Eigen::Vector2f tang = last_plan_.path[ib] - last_plan_.path[ia];
        if (tang.norm() > 1e-3f) {
          narrow_corridor_axis_rad_ = std::atan2(tang.y(), tang.x());
          has_narrow_corridor_ = true;
        }
      }
    }
  }

  on_slope_context_ = entering_slope || tunnel_has_climb ||
                      terrain_.inSlopeRegion(pos_xy.x(), pos_xy.y(), cfg_.slope_exit_hysteresis_m);
  if (!entering_slope && !terrain_.inSlopeRegion(pos_xy.x(), pos_xy.y(), cfg_.slope_exit_hysteresis_m)) {
    has_slope_anchor_ = false;
  }

  if (passage_mode_ == PassageMode::TUNNEL_DUCK) {
    slope_clear_since_s_ = -1.0;
    // Optimistic exit policy (confirmed on real robot where chassis parts partially occlude MID-360):
    // stand up cleanly once NOT entering a tunnel and full chassis circumscribed radius + hysteresis has
    // cleared TERRAIN_TUNNEL (Pillar 1 single-dilated geodesic API, zero double dilation / cross-wall bleed!).
    const float full_margin = r_circ + cfg_.tunnel_exit_hysteresis_m;
    const bool body_out = terrain_.bodyCompletelyOutsideTunnel(pos_xy.x(), pos_xy.y(), full_margin);
    const double exit_confirm_s = std::min(0.25, static_cast<double>(cfg_.overhead_confirm_s));
    if (!entering_tunnel && body_out) {
      if (allow_immediate_tunnel_exit) {
        overhead_clear_since_s_ = -1.0;
        has_tunnel_anchor_ = false;
        return (entering_slope || entering_narrow) ? PassageMode::SLOPE_ALIGN : PassageMode::FREE_CRUISE;
      }
      if (overhead_clear_since_s_ < 0.0 || now_s < overhead_clear_since_s_) overhead_clear_since_s_ = now_s;
      if (now_s - overhead_clear_since_s_ >= exit_confirm_s) {
        overhead_clear_since_s_ = -1.0;
        has_tunnel_anchor_ = false;
        return (entering_slope || entering_narrow) ? PassageMode::SLOPE_ALIGN : PassageMode::FREE_CRUISE;
      }
    } else {
      overhead_clear_since_s_ = -1.0;
    }
    return PassageMode::TUNNEL_DUCK;
  }

  overhead_clear_since_s_ = -1.0;
  if (entering_tunnel) {
    slope_clear_since_s_ = -1.0;
    return PassageMode::TUNNEL_DUCK;
  }
  has_tunnel_anchor_ = false;
  if (passage_mode_ == PassageMode::SLOPE_ALIGN) {
    const bool still_narrow = entering_narrow || isTwoSidedNarrow(pos_xy, pos_normal, narrow_exit_sd);
    if (entering_slope || terrain_.inSlopeRegion(pos_xy.x(), pos_xy.y(), cfg_.slope_exit_hysteresis_m) || still_narrow) {
      slope_clear_since_s_ = -1.0;
      return PassageMode::SLOPE_ALIGN;
    }
    const double confirm_s = std::max(0.0, static_cast<double>(cfg_.slope_exit_confirm_s));
    if (confirm_s > 0.0) {
      if (slope_clear_since_s_ < 0.0 || now_s < slope_clear_since_s_) {
        slope_clear_since_s_ = now_s;
      }
      if (now_s - slope_clear_since_s_ < confirm_s) {
        return PassageMode::SLOPE_ALIGN;
      }
    }
    slope_clear_since_s_ = -1.0;
    has_slope_anchor_ = false;
    has_narrow_corridor_ = false;
    return PassageMode::FREE_CRUISE;
  }
  slope_clear_since_s_ = -1.0;
  if (entering_slope || entering_narrow) {
    return PassageMode::SLOPE_ALIGN;
  }
  has_slope_anchor_ = false;
  has_narrow_corridor_ = false;
  return PassageMode::FREE_CRUISE;
}

void NavEngine::onEnterTunnelDuck(double now_s) {
  tunnel_duck_elapsed_s_ = 0.0;
  last_tunnel_tick_s_ = now_s;
  has_tunnel_entry_safe_ = has_last_outside_tunnel_;
  tunnel_entry_safe_xy_ = last_outside_tunnel_xy_;
}

void NavEngine::resetTunnelTimeoutState(bool clear_retreat) {
  tunnel_duck_elapsed_s_ = 0.0;
  last_tunnel_tick_s_ = -1.0;
  if (clear_retreat) {
    tunnel_retreating_ = false;
    tunnel_retreat_started_s_ = -1.0;
    tunnel_retreat_tried_alt_ = false;
    has_pending_ban_seed_ = false;
    has_tunnel_entry_safe_ = false;
  }
}

bool NavEngine::banTunnelNear(const Eigen::Vector2f& seed_xy, double now_s) {
  if (!seed_xy.allFinite()) return false;
  const std::string layer_name = "tunnel_ban_" + std::to_string(++tunnel_ban_seq_);
  const float search_r = std::max(1.5f, cfg_.tunnel_duck_margin_m + 1.5f);
  const float dilate_m = std::max(0.25f, cfg_.tunnel_duck_margin_m);
  std::vector<Eigen::Vector2f> pts;
  if (cfg_.use_prior_terrain_map && !terrain_.empty() &&
      terrain_.collectTunnelComponentPoints(seed_xy.x(), seed_xy.y(), search_r, dilate_m, pts)) {
    const float stamp_r = std::max(0.03f, 0.6f * terrain_.resolution());
    return costmap_.setTacticalPoints(layer_name, pts, stamp_r, now_s,
                                      static_cast<double>(cfg_.tunnel_ban_duration_s),
                                      cfg_.tunnel_ban_cost);
  }
  return costmap_.setTacticalCircle(layer_name, seed_xy, dilate_m + 0.5f, now_s,
                                    static_cast<double>(cfg_.tunnel_ban_duration_s),
                                    cfg_.tunnel_ban_cost);
}

void NavEngine::triggerGlobalFoldDegradation(double now_s) {
  constexpr double kDegradeDurationS = 45.0;
  constexpr float kDegradeCost = 120.0f;
  fold_capability_degraded_ = true;
  fold_degraded_until_s_ = now_s + kDegradeDurationS;
  waiting_fold_elapsed_s_ = 0.0;
  last_waiting_fold_tick_s_ = -1.0;
  if (cfg_.use_prior_terrain_map && !terrain_.empty()) {
    std::vector<Eigen::Vector2f> pts;
    if (terrain_.collectAllTunnelPoints(0.40f, pts)) {
      costmap_.setTacticalPoints("fold_actuator_all_tunnels", pts, 0.05f, now_s,
                                 kDegradeDurationS, kDegradeCost);
    }
  }
  if (passage_mode_ == PassageMode::TUNNEL_DUCK) {
    passage_mode_ = PassageMode::FREE_CRUISE;
    has_tunnel_anchor_ = false;
    overhead_clear_since_s_ = -1.0;
  }
  resetTunnelTimeoutState(true);
  resetStuckState();
  planner_.resetRerouteState();
  last_plan_.path.clear();
  last_replan_s_ = -1e9;
  mppi_.resetTrajectoryWarmStart();
}

void NavEngine::recordDynamicBottleneck(const Eigen::Vector2f& blk_xy, double now_s) {
  if (!blk_xy.allFinite()) return;
  constexpr double kBottleneckTtlS = 10.0;
  constexpr float kBottleneckRadiusM = 0.75f;
  constexpr float kBottleneckCost = 75.0f;

  // Reuse an existing nearby slot to avoid duplicating overlapping circles, otherwise pick an inactive or oldest slot.
  size_t chosen = kMaxBottleneckSlots;
  for (size_t i = 0; i < kMaxBottleneckSlots; ++i) {
    if (bottleneck_slots_[i].name.empty()) {
      bottleneck_slots_[i].name = "dyn_bottleneck_" + std::to_string(i);
    }
    if (bottleneck_slots_[i].active && (bottleneck_slots_[i].xy - blk_xy).norm() <= 0.80f) {
      chosen = i;
      break;
    }
  }
  if (chosen == kMaxBottleneckSlots) {
    for (size_t i = 0; i < kMaxBottleneckSlots; ++i) {
      if (!bottleneck_slots_[i].active) {
        chosen = i;
        break;
      }
    }
  }
  if (chosen == kMaxBottleneckSlots) {
    chosen = 0;
    for (size_t i = 1; i < kMaxBottleneckSlots; ++i) {
      if (bottleneck_slots_[i].stamp_s < bottleneck_slots_[chosen].stamp_s) {
        chosen = i;
      }
    }
  }
  auto& slot = bottleneck_slots_[chosen];
  if (slot.name.empty()) {
    slot.name = "dyn_bottleneck_" + std::to_string(chosen);
  }
  slot.active = true;
  slot.xy = blk_xy;
  slot.stamp_s = now_s;
  costmap_.setTacticalCircle(slot.name, blk_xy, kBottleneckRadiusM, now_s, kBottleneckTtlS, kBottleneckCost);
}

bool NavEngine::isCostmapPointClear(float x, float y, float min_sd_m) const {
  if (!std::isfinite(x) || !std::isfinite(y)) return false;
  if (costmap_.width() <= 1 || costmap_.height() <= 1) return true;
  int c = 0, r = 0;
  if (!costmap_.worldToCell(x, y, c, r)) return false;
  if (costmap_.isCellStaticBaseOccupied(c, r) || costmap_.isCellOccupied(c, r, false)) return false;
  return costmap_.planningSignedDistance(x, y, false) >= min_sd_m;
}

bool NavEngine::isSafeTunnelRetreatAnchor(const Eigen::Vector2f& xy, float margin_m, float min_sd_m) const {
  if (!xy.allFinite() || terrain_.empty()) return false;
  const TerrainLabel lab = terrain_.labelAt(xy.x(), xy.y());
  if (lab == TERRAIN_OBSTACLE || lab == TERRAIN_HARD_FORBIDDEN || lab == TERRAIN_UNKNOWN) return false;
  if (!terrain_.bodyCompletelyOutsideTunnel(xy.x(), xy.y(), margin_m)) return false;
  return isCostmapPointClear(xy.x(), xy.y(), min_sd_m);
}

bool NavEngine::selectTunnelRetreatTarget(const Eigen::Vector2f& pos_xy,
                                          float full_exit_margin,
                                          Eigen::Vector2f& out_xy,
                                          const Eigen::Vector2f* avoid_xy,
                                          float avoid_radius_m) const {
  const float r_circ = 0.5f * std::sqrt(2.0f) * cfg_.costmap.chassis_width_m;
  const float r_inscribed = 0.5f * cfg_.costmap.chassis_width_m;
  const float spin_clear_sd = r_circ + 0.05f;
  const float body_clear_sd = r_inscribed + 0.03f;

  // Tier 1: Prefer the recorded pre-entry anchor when still spin-clear & unblocked in the live costmap.
  if (!avoid_xy && has_tunnel_entry_safe_ && tunnel_entry_safe_xy_.allFinite() &&
      (tunnel_entry_safe_xy_ - pos_xy).norm() <= 6.0f &&
      isSafeTunnelRetreatAnchor(tunnel_entry_safe_xy_, full_exit_margin, r_circ + 0.03f)) {
    out_xy = tunnel_entry_safe_xy_;
    return true;
  }

  // Tier 2: Connected BFS to nearest outside-tunnel cell with full spin-clear ESDF margin (guarantees plan=OK).
  if (terrain_.findNearestSafeOutsideTunnel(
          pos_xy.x(), pos_xy.y(), full_exit_margin + 0.15f, 8.0f, out_xy, avoid_xy, avoid_radius_m,
          [this, spin_clear_sd](float wx, float wy) { return isCostmapPointClear(wx, wy, spin_clear_sd); })) {
    return true;
  }

  // Tier 3: Relax to inscribed-body clearance in tight corridors if no spin-clear cell exists within 8m.
  if (terrain_.findNearestSafeOutsideTunnel(
          pos_xy.x(), pos_xy.y(), full_exit_margin + 0.15f, 8.0f, out_xy, avoid_xy, avoid_radius_m,
          [this, body_clear_sd](float wx, float wy) { return isCostmapPointClear(wx, wy, body_clear_sd); })) {
    return true;
  }

  // Tier 4: Terrain-only BFS fallback.
  return terrain_.findNearestSafeOutsideTunnel(
      pos_xy.x(), pos_xy.y(), full_exit_margin + 0.15f, 8.0f, out_xy, avoid_xy, avoid_radius_m);
}

void NavEngine::resetStuckState() {
  stuck_anchor_s_ = -1.0;
  escape_until_s_ = -1.0;
  escape_speed_mps_ = cfg_.stuck_escape_speed_mps;
  escape_pure_rot_fallback_ = false;
  has_stuck_cluster_ = false;
  consecutive_escape_fails_ = 0;
  failed_escape_dirs_.clear();
}

NavStepOutput NavEngine::step(const NavStepInput& in) {
  NavStepOutput out;
  out.fold_state = in.fold_state;
  out.fold_state_fresh = in.has_fold_state;

  const double now_s = std::isfinite(in.now_s) ? in.now_s : (last_step_s_ > -1e8 ? last_step_s_ : 0.0);
  const float yaw_enc_rad = std::isfinite(in.yaw_enc_rad) ? in.yaw_enc_rad : 0.0f;
  const float spin_rate_radps = std::isfinite(in.spin_rate_radps) ? in.spin_rate_radps : 0.0f;
  const Eigen::Vector2f vel_map = in.vel_map.allFinite() ? in.vel_map : Eigen::Vector2f::Zero();
  const bool pose_finite = in.T_map_odom.translation().allFinite() && in.T_map_odom.linear().allFinite() &&
                           in.T_odom_gimbal.translation().allFinite() && in.T_odom_gimbal.linear().allFinite();
  const bool odom_fresh_eff = in.odom_fresh && pose_finite;
  const bool cloud_pose_ok =
      in.has_cloud_pose && in.T_odom_gimbal_cloud.translation().allFinite() &&
      in.T_odom_gimbal_cloud.linear().allFinite();
  const std::vector<Eigen::Vector3f>& cloud_ref =
      in.cloud_in_gimbal_ptr ? *in.cloud_in_gimbal_ptr : in.cloud_in_gimbal;

  const double prev_step_s = last_step_s_;
  // Handle backward clock rewind (e.g. bag replay --loop or Gazebo reset) so timers/cooldowns never freeze!
  if (last_step_s_ > -1e8 && now_s < last_step_s_ - 1e-4) {
    last_replan_s_ = -1e9;
    overhead_clear_since_s_ = -1.0;
    slope_clear_since_s_ = -1.0;
    last_tunnel_tick_s_ = -1.0;
    last_fold_fault_tick_s_ = -1.0;
    last_waiting_fold_tick_s_ = -1.0;
    waiting_fold_elapsed_s_ = 0.0;
    fold_fault_episode_times_.clear();
    if (fold_capability_degraded_ && fold_degraded_until_s_ > now_s + 45.0) {
      fold_degraded_until_s_ = now_s + 45.0;
    }
    if (has_lock_start_ && now_s < lock_started_s_) {
      lock_started_s_ = now_s;
    }
    if (tunnel_retreating_) tunnel_retreat_started_s_ = now_s;
    for (auto& slot : bottleneck_slots_) {
      if (slot.active && now_s < slot.stamp_s) {
        slot.stamp_s = now_s;
      }
    }
    last_cmd_vel_s_ = -1.0;
    resetStuckState();
  }
  last_step_s_ = now_s;

  const float nominal_dt = 1.0f / std::max(10.0f, cfg_.control_rate_hz);
  const float control_dt_s =
      (prev_step_s > -1e8 && now_s > prev_step_s)
          ? std::clamp(static_cast<float>(now_s - prev_step_s), 0.005f, 0.20f)
          : nominal_dt;

  auto syncPassageOutputs = [&](PassageMode m) {
    out.passage_mode = m;
    const bool duck_m = (m == PassageMode::TUNNEL_DUCK);
    out.pause_match_update = duck_m;  // Gate A: pause background ICP corrections during tunnel traversal
    out.is_through_hole = duck_m ? 1 : 0;
    out.yaw_mode = duck_m ? YAW_TUNNEL_DUCK
                          : ((m == PassageMode::SLOPE_ALIGN) ? YAW_NAV_WR : YAW_FREE_SPIN);
  };
  auto syncTunnelTelemetry = [&]() {
    out.tunnel_duck_elapsed_s = static_cast<float>(tunnel_duck_elapsed_s_);
    out.tunnel_retreating = tunnel_retreating_;
    out.tunnel_timeout_count = tunnel_timeout_count_;
    out.fold_capability_degraded = fold_capability_degraded_;
  };
  auto computeModeVelCap = [&]() -> float {
    float cap = cfg_.mppi.max_vel_xy_mps;
    if (passage_mode_ == PassageMode::TUNNEL_DUCK) {
      cap = on_slope_context_
                ? std::min(cfg_.mppi.max_vel_xy_mps,
                           std::max(cfg_.mppi.tunnel_max_vel_mps, cfg_.mppi.slope_max_vel_mps))
                : std::min(cfg_.mppi.max_vel_xy_mps, cfg_.mppi.tunnel_max_vel_mps);
    } else if (passage_mode_ == PassageMode::SLOPE_ALIGN) {
      cap = std::min(cfg_.mppi.max_vel_xy_mps, cfg_.mppi.slope_max_vel_mps);
    }
    if (std::isfinite(in.recommended_max_vel_mps) && in.recommended_max_vel_mps > 0.05f) {
      cap = std::min(cap, in.recommended_max_vel_mps);
    }
    return std::max(0.10f, cap);
  };

  // 0. Manual WebUI Emergency Control Lock (Decision A3 brake-then-pause):
  // First 0.30s actively sends (0, 0, 0) with YAW_NAV_WR (or YAW_TUNNEL_DUCK under lintel) to brake
  // chassis translation + spin cleanly, then sets pause_tx_for_lock=true to trigger MCU offline watchdog.
  // Still refresh costmap when odom is fresh so operators can inspect live obstacles before unlocking.
  if (in.emergency_locked) {
    if (!has_lock_start_ || now_s < lock_started_s_) {
      has_lock_start_ = true;
      lock_started_s_ = now_s;
    }
    const bool lock_braking = ((now_s - lock_started_s_) < 0.30 - 1e-6);

    if (odom_fresh_eff) {
      const Eigen::Isometry3d T_mg_lk = in.T_map_odom * in.T_odom_gimbal;
      const float yaw_b_lk = yawOf(T_mg_lk.linear()) - yaw_enc_rad;
      const bool duck_lk = (passage_mode_ == PassageMode::TUNNEL_DUCK);
      const bool allow_corr_lk =
          (passage_mode_ == PassageMode::TUNNEL_DUCK || passage_mode_ == PassageMode::SLOPE_ALIGN);
      const float sweep_lk = effectiveSpinSweepRad(passage_mode_, spin_rate_radps, cfg_.mppi);
      costmap_.update(now_s, in.T_map_odom, in.T_odom_gimbal, yaw_b_lk,
                      cloud_ref, &terrain_, cfg_.use_prior_terrain_map, duck_lk,
                      in.has_new_cloud, cloud_pose_ok ? &in.T_odom_gimbal_cloud : nullptr,
                      in.sensor_origin_in_gimbal, allow_corr_lk, sweep_lk,
                      in.odom_epoch, in.map_epoch);
    }
    // Preserve YAW_TUNNEL_DUCK under a lintel; otherwise command YAW_NAV_WR with wr=0 so spin brakes to 0!
    syncPassageOutputs(passage_mode_);
    out.yaw_mode = (passage_mode_ == PassageMode::TUNNEL_DUCK) ? YAW_TUNNEL_DUCK : YAW_NAV_WR;
    out.vx_gimbal = 0.f;
    out.vy_gimbal = 0.f;
    out.wr_radps = 0.f;
    out.pause_tx_for_lock = !lock_braking;
    out.lock_braking_active = lock_braking;
    out.nav_state = "EMERGENCY_LOCKED";
    out.detail = lock_braking ? "lock_braking" : "lock_tx_paused";
    mppi_.resetWarmStart();
    last_tunnel_tick_s_ = -1.0;
    last_fold_fault_tick_s_ = -1.0;
    last_waiting_fold_tick_s_ = -1.0;
    fold_fault_ticks_ = 0;
    prev_fold_fault_debounced_ = false;
    last_cmd_vel_world_.setZero();
    last_cmd_vel_s_ = now_s;
    slope_clear_since_s_ = -1.0;
    resetStuckState();
    syncTunnelTelemetry();
    return out;
  }
  has_lock_start_ = false;
  lock_started_s_ = -1.0;

  // 1. Odometry freshness & finiteness gate: never drive, update map, or trigger stuck escape from stale/NaN odom!
  // B16: Preserve pause_match_update = (passage_mode_ == TUNNEL_DUCK) even in IDLE so localizer never jumps under a lintel.
  if (!odom_fresh_eff) {
    out.vx_gimbal = 0.f;
    out.vy_gimbal = 0.f;
    out.wr_radps = 0.f;
    out.pause_tx_for_lock = false;   // Keep chassis receiving explicit zero-velocity commands
    syncPassageOutputs(passage_mode_);
    out.nav_state = "IDLE";
    out.detail = !pose_finite
                     ? "non-finite localization pose; holding zero velocity"
                     : (in.has_odom ? "localization odometry stale; holding zero velocity"
                                    : "waiting for /localization/odometry");
    mppi_.resetWarmStart();
    last_plan_.path.clear();
    last_replan_s_ = -1e9;
    last_tunnel_tick_s_ = -1.0;
    last_fold_fault_tick_s_ = -1.0;
    last_waiting_fold_tick_s_ = -1.0;
    fold_fault_ticks_ = 0;
    prev_fold_fault_debounced_ = false;
    last_cmd_vel_world_.setZero();
    last_cmd_vel_s_ = now_s;
    slope_clear_since_s_ = -1.0;
    resetStuckState();
    syncTunnelTelemetry();
    return out;
  }

  const Eigen::Isometry3d T_map_gimbal = in.T_map_odom * in.T_odom_gimbal;
  const Eigen::Vector2f pos_xy = T_map_gimbal.translation().head<2>().cast<float>();
  const float yaw_gimbal = yawOf(T_map_gimbal.linear());
  const float yaw_base = yaw_gimbal - yaw_enc_rad;

  const bool has_prior_terrain = (cfg_.use_prior_terrain_map && !terrain_.empty());
  const float r_circ = 0.5f * std::sqrt(2.0f) * cfg_.costmap.chassis_width_m;
  // Pillar 1 single-dilated geodesic stand-up margin (R_circ + exit_hysteresis ≈ 0.67m directly from TERRAIN_TUNNEL)
  const float full_exit_margin = r_circ + cfg_.tunnel_exit_hysteresis_m;
  if (!has_prior_terrain) {
    resetTunnelTimeoutState(true);
    has_last_outside_tunnel_ = false;
  }

  // Decisions A1 & A2: detect discrete map_epoch relocalization jump -> immediate replan & trajectory reset!
  bool map_epoch_advanced = false;
  if (in.map_epoch != 0) {
    if (has_last_map_epoch_ && in.map_epoch != last_map_epoch_) {
      map_epoch_advanced = true;
      last_replan_s_ = -1e9;
      planner_.resetRerouteState();
      mppi_.resetTrajectoryWarmStart();
    }
    last_map_epoch_ = in.map_epoch;
    has_last_map_epoch_ = true;
  }

  // Auto-recover global fold degradation once cooldown expires and MCU reports healthy UNFOLDED (when required)
  if (fold_capability_degraded_ && now_s >= fold_degraded_until_s_ &&
      (!cfg_.require_fold_feedback || (in.has_fold_state && in.fold_state == FOLD_UNFOLDED))) {
    fold_capability_degraded_ = false;
    fold_degraded_until_s_ = -1.0;
    costmap_.clearTacticalZone("fold_actuator_all_tunnels");
  }

  // 1b. MCU fold_state == FAULT (4) supervisor (B10 + real rmpp 1.0s FAULT pulse detection):
  // MCU has forced chassis stop (vx=vy=wr=0). Keep costmap fresh and keep sending zero-velocity heartbeat
  // (never pause TX), hold TUNNEL_DUCK under a lintel, and wait for recovery.
  // If FAULT persists >= min(fold_fault_reroute_s, 0.85s) OR >= 2 distinct FAULT pulses occur within 15.0s
  // while safely clear of any tunnel lintel, declare global fold capability degradation (soft-ban ALL tunnels
  // for 45s and exit TUNNEL_DUCK) so the sentry immediately detours via open/slope lanes on recovery.
  const bool raw_fold_fault = (in.has_fold_state && in.fold_state == FOLD_FAULT);
  if (raw_fold_fault) {
    ++fold_fault_ticks_;
  } else {
    fold_fault_ticks_ = 0;
  }
  // Debounce single-frame (<=40ms) slip-ring glitches in FREE_CRUISE; stay immediate when near/in tunnel!
  const bool fold_fault_debounced =
      raw_fold_fault && (passage_mode_ == PassageMode::TUNNEL_DUCK || fold_fault_ticks_ >= 3);
  if (fold_fault_debounced) {
    const bool duck_fault = (passage_mode_ == PassageMode::TUNNEL_DUCK);
    const bool allow_corridor_override =
        (passage_mode_ == PassageMode::TUNNEL_DUCK || passage_mode_ == PassageMode::SLOPE_ALIGN);
    const float sweep_fault = effectiveSpinSweepRad(passage_mode_, spin_rate_radps, cfg_.mppi);
    costmap_.update(now_s, in.T_map_odom, in.T_odom_gimbal, yaw_base,
                    cloud_ref, &terrain_, cfg_.use_prior_terrain_map, duck_fault,
                    in.has_new_cloud, cloud_pose_ok ? &in.T_odom_gimbal_cloud : nullptr,
                    in.sensor_origin_in_gimbal, allow_corridor_override, sweep_fault,
                    in.odom_epoch, in.map_epoch);

    if (!prev_fold_fault_debounced_) {
      fold_fault_episode_times_.push_back(now_s);
      fold_fault_episode_times_.erase(
          std::remove_if(fold_fault_episode_times_.begin(), fold_fault_episode_times_.end(),
                         [now_s](double t) { return (now_s - t) > 15.0 || t > now_s + 1e-4; }),
          fold_fault_episode_times_.end());
      prev_fold_fault_debounced_ = true;
    }

    if (last_fold_fault_tick_s_ >= 0.0 && now_s >= last_fold_fault_tick_s_) {
      fold_fault_elapsed_s_ += (now_s - last_fold_fault_tick_s_);
    }
    last_fold_fault_tick_s_ = now_s;

    // Pillar 1 single-dilated lintel safety check (R_circ + 0.10m = 0.52m directly from TERRAIN_TUNNEL)
    const bool clear_of_lintel =
        !has_prior_terrain || !terrain_.hasTunnelCells() ||
        terrain_.bodyCompletelyOutsideTunnel(pos_xy.x(), pos_xy.y(), r_circ + 0.10f);
    const bool prolonged_fault =
        (cfg_.fold_fault_reroute_s > 0.0f) &&
        (fold_fault_elapsed_s_ + 1e-6 >=
         static_cast<double>(std::min(cfg_.fold_fault_reroute_s, 0.85f)));
    const bool repeated_fault = (fold_fault_episode_times_.size() >= 2);
    if (has_prior_terrain && clear_of_lintel && !fold_fault_banned_tunnel_ &&
        (prolonged_fault || repeated_fault)) {
      triggerGlobalFoldDegradation(now_s);
      fold_fault_banned_tunnel_ = true;
    }

    syncPassageOutputs(passage_mode_);
    out.vx_gimbal = 0.f;
    out.vy_gimbal = 0.f;
    out.wr_radps = 0.f;
    out.pause_tx_for_lock = false;
    out.fold_fault_active = true;
    out.nav_state = "FOLD_FAULT";
    out.detail = fold_fault_banned_tunnel_
                     ? "MCU fold_state=FAULT persisted; degraded fold capability & banned all tunnels"
                     : "MCU fold_state=FAULT; holding zero velocity waiting for recovery";
    if (in.has_goal && in.goal_xy.allFinite()) {
      out.dist_to_goal_m = (in.goal_xy - pos_xy).norm();
    }
    mppi_.resetWarmStart();
    resetStuckState();
    last_cmd_vel_world_.setZero();
    last_cmd_vel_s_ = now_s;
    last_tunnel_tick_s_ = -1.0;
    last_waiting_fold_tick_s_ = -1.0;
    slope_clear_since_s_ = -1.0;
    syncTunnelTelemetry();
    return out;
  }
  fold_fault_elapsed_s_ = 0.0;
  last_fold_fault_tick_s_ = -1.0;
  fold_fault_banned_tunnel_ = false;
  prev_fold_fault_debounced_ = false;

  // 1c. Update single top-level hysteretic passage mode
  const PassageMode prev_passage_mode = passage_mode_;
  if (tunnel_retreating_ && has_prior_terrain) {
    // Stay ducked & 3-DOF aligned while backing out of the failed tunnel so we never stand up under the lintel!
    passage_mode_ = PassageMode::TUNNEL_DUCK;
  } else {
    passage_mode_ = updatePassageMode(pos_xy, vel_map.norm(), now_s);
  }
  if (prev_passage_mode != PassageMode::TUNNEL_DUCK && passage_mode_ == PassageMode::TUNNEL_DUCK) {
    onEnterTunnelDuck(now_s);
  } else if (prev_passage_mode == PassageMode::TUNNEL_DUCK && passage_mode_ != PassageMode::TUNNEL_DUCK) {
    resetTunnelTimeoutState(true);
    waiting_fold_elapsed_s_ = 0.0;
    last_waiting_fold_tick_s_ = -1.0;
  }
  // B7 pre-check: keep SLOPE_ALIGN active for costmap spin-sweep consistency when approaching a single-wall near-goal
  if (in.has_goal && in.goal_xy.allFinite() && !holding_goal_ && !tunnel_retreating_ &&
      passage_mode_ != PassageMode::TUNNEL_DUCK && costmap_.width() > 1 && costmap_.height() > 1) {
    const Eigen::Vector2f pre_goal =
        (last_plan_.hard_safety_projected && last_plan_.effective_goal.allFinite())
            ? last_plan_.effective_goal
            : in.goal_xy;
    if ((pre_goal - pos_xy).norm() < 0.90f &&
        costmap_.staticSignedDistance(pre_goal.x(), pre_goal.y()) < 0.51f) {
      passage_mode_ = PassageMode::SLOPE_ALIGN;
      slope_clear_since_s_ = -1.0;
    }
  }
  const bool duck = (passage_mode_ == PassageMode::TUNNEL_DUCK);
  syncPassageOutputs(passage_mode_);

  // 2. Update fused costmap + true Signed ESDF
  // Only ingests cloud when has_new_cloud==true using its exact capture-time pose (zero turret-sweep ghosting!)
  // Allow near-field drift ray-override of physical narrow corridor walls in both TUNNEL_DUCK and SLOPE_ALIGN
  // so 8-15cm localization drift never pinches a 0.80m tunnel entry chute before TUNNEL_DUCK engages!
  const bool allow_corridor_override =
      (passage_mode_ == PassageMode::TUNNEL_DUCK || passage_mode_ == PassageMode::SLOPE_ALIGN);
  const float costmap_spin_sweep = effectiveSpinSweepRad(passage_mode_, spin_rate_radps, cfg_.mppi);
  costmap_.update(now_s, in.T_map_odom, in.T_odom_gimbal, yaw_base,
                  cloud_ref, &terrain_, cfg_.use_prior_terrain_map, duck,
                  in.has_new_cloud, cloud_pose_ok ? &in.T_odom_gimbal_cloud : nullptr,
                  in.sensor_origin_in_gimbal, allow_corridor_override, costmap_spin_sweep,
                  in.odom_epoch, in.map_epoch);

  // B3: Auto-expire or early-clear off-screen dynamic bottleneck soft-bans once live 3D rays verify clear
  // (radius = ray_clear_max_range_m - 0.5m = 5.5m, preserving off-screen bans while releasing promptly in view).
  constexpr double kBottleneckTtlS = 10.0;
  const float bottleneck_clear_r = std::max(3.5f, cfg_.costmap.dynamic_ray_clear_radius_m - 0.5f);
  bool bottleneck_early_cleared = false;
  for (auto& slot : bottleneck_slots_) {
    if (!slot.active) continue;
    if (now_s - slot.stamp_s >= kBottleneckTtlS) {
      slot.active = false;
      continue;
    }
    if ((pos_xy - slot.xy).norm() < bottleneck_clear_r && (now_s - slot.stamp_s) > 1.0) {
      int bc = 0, br = 0;
      if (costmap_.worldToCell(slot.xy.x(), slot.xy.y(), bc, br)) {
        bool any_dyn = false;
        for (int dr = -2; dr <= 2 && !any_dyn; ++dr) {
          for (int dc = -2; dc <= 2; ++dc) {
            if (costmap_.isCellDynamicOccupied(bc + dc, br + dr)) {
              any_dyn = true;
              break;
            }
          }
        }
        if (!any_dyn) {
          costmap_.clearTacticalZone(slot.name);
          slot.active = false;
          bottleneck_early_cleared = true;
        }
      }
    }
  }

  // Track the latest spin-clear pose strictly outside any tunnel (R_circ + exit_hysteresis + 0.15m = 0.82m) as retreat anchor.
  if (has_prior_terrain && passage_mode_ != PassageMode::TUNNEL_DUCK && !tunnel_retreating_) {
    if (isSafeTunnelRetreatAnchor(pos_xy, full_exit_margin + 0.15f, r_circ + 0.05f)) {
      last_outside_tunnel_xy_ = pos_xy;
      has_last_outside_tunnel_ = true;
    }
  }

  // 3. Continuous state-stream servoing: ALWAYS track latest finite goal_xy (including (0,0)!)
  if (!in.has_goal || !in.goal_xy.allFinite()) {
    holding_goal_ = false;
    has_last_raw_goal_ = false;
    last_plan_ = PlanResult{};
    planner_.resetRerouteState();
    last_replan_s_ = -1e9;
    resetStuckState();
    resetTunnelTimeoutState(true);
    waiting_fold_elapsed_s_ = 0.0;
    last_waiting_fold_tick_s_ = -1.0;
    // Re-evaluate passage mode without stale path lookahead so IDLE never latches TUNNEL_DUCK outside a tunnel!
    if (passage_mode_ != PassageMode::FREE_CRUISE) {
      passage_mode_ = updatePassageMode(pos_xy, 0.0f, now_s);
      syncPassageOutputs(passage_mode_);
    }
    mppi_.resetWarmStart();
    last_cmd_vel_world_.setZero();
    last_cmd_vel_s_ = now_s;
    out.nav_state = "IDLE";
    out.detail = !in.has_goal ? "waiting for goal_xy" : "ignoring non-finite goal_xy";
    syncTunnelTelemetry();
    return out;
  }

  // B9: Distinguish minor/streaming goal shifts (keep momentum & stuck watchdog alive!) vs macroscopic jumps
  bool goal_changed = false;
  if (!has_last_raw_goal_) {
    goal_changed = true;
    last_raw_goal_xy_ = in.goal_xy;
    has_last_raw_goal_ = true;
    holding_goal_ = false;
    last_plan_.hard_safety_projected = false;
    last_replan_s_ = -1e9;
    mppi_.resetTrajectoryWarmStart();
    planner_.resetRerouteState();
    resetStuckState();
  } else {
    const float goal_delta = (in.goal_xy - last_raw_goal_xy_).norm();
    if (goal_delta > 0.05f) {
      goal_changed = true;
      const Eigen::Vector2f v_old = last_raw_goal_xy_ - pos_xy;
      const Eigen::Vector2f v_new = in.goal_xy - pos_xy;
      const bool flipped_90 =
          (v_old.squaredNorm() > 1e-4f && v_new.squaredNorm() > 1e-4f && v_old.dot(v_new) < 0.0f);
      const bool macro_change = (goal_delta > 0.60f) || flipped_90;
      last_raw_goal_xy_ = in.goal_xy;
      if (last_plan_.hard_safety_projected || (in.goal_xy - pos_xy).norm() > cfg_.xy_goal_tolerance_m) {
        holding_goal_ = false;
      }
      last_plan_.hard_safety_projected = false;
      last_replan_s_ = -1e9;
      if (macro_change) {
        mppi_.resetTrajectoryWarmStart();
        resetStuckState();
        planner_.resetRerouteState();
      }
    }
  }

  auto emitHoldingGoal = [&]() -> NavStepOutput {
    // When holding goal on flat/open ground (including the flat center top of the RMUC fortress!),
    // resume free spin immediately instead of staying latched in SLOPE_ALIGN from climb hysteresis.
    // Keep TUNNEL_DUCK if holding under a lintel, and keep SLOPE_ALIGN if parked directly on an inclined ramp.
    if (has_prior_terrain) {
      const TerrainLabel cur_lab = terrain_.labelAt(pos_xy.x(), pos_xy.y());
      const bool in_tunnel_now = terrain_.inTunnelDuck(pos_xy.x(), pos_xy.y());
      const bool on_slope_now = (cur_lab == TERRAIN_SLOPE);
      if (!in_tunnel_now && !on_slope_now && passage_mode_ == PassageMode::SLOPE_ALIGN) {
        passage_mode_ = PassageMode::FREE_CRUISE;
        slope_clear_since_s_ = -1.0;
        has_slope_anchor_ = false;
        has_narrow_corridor_ = false;
        syncPassageOutputs(passage_mode_);
      }
    }
    out.plan = last_plan_;
    out.vx_gimbal = 0.f;
    out.vy_gimbal = 0.f;
    out.wr_radps = 0.f;
    out.nav_state = "HOLDING_GOAL";
    out.detail = (passage_mode_ == PassageMode::FREE_CRUISE)
                     ? ("at goal (free spin; auto-reacquire if bumped > " +
                        std::to_string(cfg_.reacquire_distance_m).substr(0, 4) + "m)")
                     : ("at goal (aligned hold on " + std::string(passageModeName(passage_mode_)) + ")");
    mppi_.resetWarmStart();
    resetStuckState();
    last_tunnel_tick_s_ = -1.0;
    waiting_fold_elapsed_s_ = 0.0;
    last_waiting_fold_tick_s_ = -1.0;
    last_cmd_vel_world_.setZero();
    last_cmd_vel_s_ = now_s;
    syncTunnelTelemetry();
    return out;
  };

  // B12: Evaluate goal arrival/hold against projected boundary goal when hard_safety_projected == true,
  // otherwise against raw goal_xy (only when NOT actively backing out of a failed tunnel).
  const bool use_projected_goal =
      !tunnel_retreating_ && last_plan_.hard_safety_projected && last_plan_.effective_goal.allFinite();
  const Eigen::Vector2f hold_eval_goal = use_projected_goal ? last_plan_.effective_goal : in.goal_xy;
  const float hold_dist_goal = (hold_eval_goal - pos_xy).norm();
  out.dist_to_goal_m = hold_dist_goal;
  if (!tunnel_retreating_) {
    if (holding_goal_) {
      if (hold_dist_goal > cfg_.reacquire_distance_m) {
        holding_goal_ = false;  // Bumped away! Immediately re-engage navigation!
        mppi_.resetWarmStart();
        last_replan_s_ = -1e9;
      }
    } else if (hold_dist_goal <= cfg_.xy_goal_tolerance_m) {
      holding_goal_ = true;
    }

    if (holding_goal_) {
      return emitHoldingGoal();
    }
  }

  // Helper to evaluate tunnel fold gate state for the current passage_mode_
  const bool fold_gate_enforced = in.has_fold_state || cfg_.require_fold_feedback;
  const bool fold_ready =
      !fold_gate_enforced || (in.has_fold_state && in.fold_state == FOLD_FOLDED);
  auto evalFoldGate = [&](bool& gate_out, float& d_gate_out, float& raw_lintel_out, bool& hold_out) {
    gate_out = (passage_mode_ == PassageMode::TUNNEL_DUCK) && !tunnel_retreating_ && !fold_ready &&
               has_prior_terrain && terrain_.hasTunnelCells();
    d_gate_out = std::numeric_limits<float>::infinity();
    raw_lintel_out = std::numeric_limits<float>::infinity();
    if (gate_out) {
      const float gate_standoff_m = r_circ + std::max(0.0f, cfg_.tunnel_fold_gate_margin_m);
      raw_lintel_out = terrain_.distToTunnelLintel(pos_xy.x(), pos_xy.y());
      d_gate_out = raw_lintel_out - gate_standoff_m;
    }
    const bool under_lintel_offline = (raw_lintel_out <= 0.10f) && !in.has_fold_state;
    hold_out = gate_out && !under_lintel_offline && (d_gate_out <= 0.05f);
  };

  // 3b. Tunnel timeout watchdog & safe retreat-then-reroute supervisor:
  // Strictly measures local tunnel obstruction while FOLDED traversing (!waiting_for_fold);
  // WAITING_FOLD timeouts are handled separately by global fold degradation (fold_wait_timeout_s).
  bool just_finished_tunnel_retreat = false;
  if (has_prior_terrain) {
    const bool body_out = terrain_.bodyCompletelyOutsideTunnel(pos_xy.x(), pos_xy.y(), full_exit_margin);
    if (tunnel_retreating_) {
      if (body_out) {
        // Safely cleared the failed tunnel: activate soft ban now, exit retreat, and replan alternate route!
        const Eigen::Vector2f ban_seed = has_pending_ban_seed_ ? pending_ban_seed_xy_ : pos_xy;
        banTunnelNear(ban_seed, now_s);
        resetTunnelTimeoutState(true);
        resetStuckState();
        mppi_.resetWarmStart();
        planner_.resetRerouteState();
        last_replan_s_ = -1e9;
        just_finished_tunnel_retreat = true;
      } else if (cfg_.tunnel_retreat_timeout_s > 0.0f &&
                 tunnel_retreat_started_s_ >= 0.0 &&
                 (now_s - tunnel_retreat_started_s_) >= static_cast<double>(cfg_.tunnel_retreat_timeout_s)) {
        // Active retreat mouth is blocked: probe an alternate connected safe tunnel exit and reset the retry
        // timer so if both mouths are temporarily blocked, the robot periodically alternates probes (while
        // strictly staying ducked under the 250mm lintel) and exits as soon as either side opens.
        Eigen::Vector2f alt_xy;
        if (selectTunnelRetreatTarget(pos_xy, full_exit_margin, alt_xy, &tunnel_retreat_xy_, 1.2f) ||
            selectTunnelRetreatTarget(pos_xy, full_exit_margin, alt_xy)) {
          tunnel_retreat_xy_ = alt_xy;
          tunnel_retreat_tried_alt_ = !tunnel_retreat_tried_alt_;
          tunnel_retreat_started_s_ = now_s;
          resetStuckState();
          mppi_.resetWarmStart();
          planner_.resetRerouteState();
          last_replan_s_ = -1e9;
        } else {
          tunnel_retreat_started_s_ = now_s;
        }
      }
    } else if (passage_mode_ == PassageMode::TUNNEL_DUCK) {
      bool pre_gate = false, pre_hold = false;
      float pre_d_gate = 0.0f, pre_raw_lintel = 0.0f;
      evalFoldGate(pre_gate, pre_d_gate, pre_raw_lintel, pre_hold);
      if (pre_hold) {
        // Held outside lintel waiting for fold actuator -> pause local tunnel traversal timer
        last_tunnel_tick_s_ = -1.0;
      } else {
        if (last_tunnel_tick_s_ >= 0.0 && now_s >= last_tunnel_tick_s_) {
          tunnel_duck_elapsed_s_ += (now_s - last_tunnel_tick_s_);
        }
        last_tunnel_tick_s_ = now_s;

        if (cfg_.tunnel_timeout_s > 0.0f &&
            tunnel_duck_elapsed_s_ + 1e-6 >= static_cast<double>(cfg_.tunnel_timeout_s)) {
          ++tunnel_timeout_count_;
          const Eigen::Vector2f ban_seed =
              (terrain_.labelAt(pos_xy.x(), pos_xy.y()) == TERRAIN_TUNNEL)
                  ? pos_xy
                  : (has_tunnel_anchor_ ? tunnel_anchor_xy_ : pos_xy);
          if (body_out) {
            // Already clear of the tunnel mouth (e.g. stalled in path-lookahead approach zone):
            // ban this tunnel immediately and replan an alternate route without extra backing up.
            banTunnelNear(ban_seed, now_s);
            resetTunnelTimeoutState(true);
            resetStuckState();
            mppi_.resetWarmStart();
            planner_.resetRerouteState();
            last_replan_s_ = -1e9;
            just_finished_tunnel_retreat = true;
          } else {
            // Still inside tunnel/duck zone: back out to a spin-clear safe point outside the tunnel while staying ducked,
            // then ban this tunnel once clear so A* cannot choose to push forward through the failed tunnel!
            Eigen::Vector2f retreat_xy;
            if (!selectTunnelRetreatTarget(pos_xy, full_exit_margin, retreat_xy)) {
              const float ax = terrain_.tunnelAxisAt(pos_xy.x(), pos_xy.y());
              retreat_xy = pos_xy - Eigen::Vector2f(std::cos(ax), std::sin(ax)) * 1.5f;
            }
            tunnel_retreating_ = true;
            tunnel_retreat_started_s_ = now_s;
            tunnel_retreat_tried_alt_ = false;
            tunnel_retreat_xy_ = retreat_xy;
            pending_ban_seed_xy_ = ban_seed;
            has_pending_ban_seed_ = true;
            tunnel_duck_elapsed_s_ = 0.0;
            last_tunnel_tick_s_ = -1.0;
            resetStuckState();
            mppi_.resetWarmStart();
            planner_.resetRerouteState();
            last_replan_s_ = -1e9;
          }
        }
      }
    }
  }

  // 4. Periodic 5-10Hz Always-Plan A* global planning (to retreat exit during TUNNEL_RETREAT, else raw goal).
  const Eigen::Vector2f active_goal_xy = tunnel_retreating_ ? tunnel_retreat_xy_ : in.goal_xy;
  const bool need_plan = last_plan_.path.empty() || goal_changed || just_finished_tunnel_retreat ||
                         map_epoch_advanced || bottleneck_early_cleared ||
                         (!holding_goal_ && (now_s - last_replan_s_) >= cfg_.replan_period_s);
  if (need_plan) {
    const TerrainGrid* tptr = has_prior_terrain ? &terrain_ : nullptr;
    last_plan_ = planner_.plan(pos_xy, active_goal_xy, costmap_, now_s, tptr);
    last_replan_s_ = now_s;
    // B3: Remember dynamically blocked bottlenecks past 6m LiDAR range for 10s (prevents 18m corridor yo-yoing!)
    if (!tunnel_retreating_ && last_plan_.rerouted_around_block && planner_.hasLastBlockedWorldXY()) {
      recordDynamicBottleneck(planner_.lastBlockedWorldXY(), now_s);
    }
    // Immediately reflect path-lookahead entry on a fresh plan (zero 20ms lag) or immediate safe stand-up
    // right after tunnel timeout/retreat replans onto an alternate non-tunnel route.
    if (!tunnel_retreating_ &&
        (passage_mode_ == PassageMode::FREE_CRUISE ||
         (just_finished_tunnel_retreat && passage_mode_ == PassageMode::TUNNEL_DUCK))) {
      const PassageMode before_refresh = passage_mode_;
      const PassageMode updated = updatePassageMode(pos_xy, vel_map.norm(), now_s,
                                                    /*allow_immediate_tunnel_exit=*/just_finished_tunnel_retreat);
      if (updated != before_refresh) {
        passage_mode_ = updated;
        if (before_refresh != PassageMode::TUNNEL_DUCK && passage_mode_ == PassageMode::TUNNEL_DUCK) {
          onEnterTunnelDuck(now_s);
        } else if (before_refresh == PassageMode::TUNNEL_DUCK && passage_mode_ != PassageMode::TUNNEL_DUCK) {
          resetTunnelTimeoutState(true);
          waiting_fold_elapsed_s_ = 0.0;
          last_waiting_fold_tick_s_ = -1.0;
        }
        syncPassageOutputs(passage_mode_);
      }
    }
  }
  out.plan = last_plan_;

  // B12: Immediate arrival check when a fresh plan projected an OOB / HARD_FORBIDDEN goal onto the legal boundary
  if (!tunnel_retreating_ && last_plan_.hard_safety_projected && last_plan_.effective_goal.allFinite()) {
    const float proj_dist = (last_plan_.effective_goal - pos_xy).norm();
    out.dist_to_goal_m = proj_dist;
    if (proj_dist <= cfg_.xy_goal_tolerance_m) {
      holding_goal_ = true;
      return emitHoldingGoal();
    }
  }

  // 4b. Tunnel entry fold gate + B10 WAITING_FOLD global fold-degradation timeout:
  // MCU does NOT limit chassis translation during folding, so nav must confirm fold_state == FOLDED (2)
  // before allowing the body to enter the 250mm tunnel lintel! While waiting outside the lintel, hold
  // translation and continue aligning chassis yaw (wr) to the 90-deg tunnel axis.
  // If held >= fold_wait_timeout_s (default 3.5s) outside the lintel, declare global fold capability
  // degradation, soft-ban all tunnels for 45s, exit TUNNEL_DUCK, and immediately replan via open/slope lanes.
  bool gate_tunnel_entry = false;
  bool hold_for_fold = false;
  float d_tunnel_gate = std::numeric_limits<float>::infinity();
  float raw_lintel_dist = std::numeric_limits<float>::infinity();
  evalFoldGate(gate_tunnel_entry, d_tunnel_gate, raw_lintel_dist, hold_for_fold);

  if (hold_for_fold) {
    if (last_waiting_fold_tick_s_ >= 0.0 && now_s >= last_waiting_fold_tick_s_) {
      waiting_fold_elapsed_s_ += (now_s - last_waiting_fold_tick_s_);
    }
    last_waiting_fold_tick_s_ = now_s;

    const bool safe_exit_for_degrade =
        terrain_.bodyCompletelyOutsideTunnel(pos_xy.x(), pos_xy.y(), r_circ + 0.10f) ||
        (in.has_fold_state && in.fold_state == FOLD_UNFOLDED && raw_lintel_dist > 0.10f);
    if (cfg_.fold_wait_timeout_s > 0.0f && safe_exit_for_degrade &&
        waiting_fold_elapsed_s_ + 1e-6 >= static_cast<double>(cfg_.fold_wait_timeout_s)) {
      triggerGlobalFoldDegradation(now_s);
      const TerrainGrid* tptr = has_prior_terrain ? &terrain_ : nullptr;
      last_plan_ = planner_.plan(pos_xy, active_goal_xy, costmap_, now_s, tptr);
      last_replan_s_ = now_s;
      out.plan = last_plan_;
      passage_mode_ = updatePassageMode(pos_xy, vel_map.norm(), now_s, /*allow_immediate_tunnel_exit=*/true);
      syncPassageOutputs(passage_mode_);
      evalFoldGate(gate_tunnel_entry, d_tunnel_gate, raw_lintel_dist, hold_for_fold);
    }
  } else {
    waiting_fold_elapsed_s_ = 0.0;
    last_waiting_fold_tick_s_ = -1.0;
  }

  // Active target distance for stuck watchdog, B7 near-wall alignment, and goal-ramming
  const Eigen::Vector2f eff_goal = last_plan_.effective_goal.allFinite() ? last_plan_.effective_goal : active_goal_xy;
  const float dist_active_goal = (eff_goal - pos_xy).norm();
  if (!tunnel_retreating_) {
    out.dist_to_goal_m = dist_active_goal;
  }

  // B7: Near-wall arrival alignment (eliminates 17.9% single-wall dead-zone between R_circ=0.42m and half_w=0.297m):
  // When approaching a goal within <0.90m whose static wall clearance <0.51m (and not in TUNNEL_DUCK),
  // engage SLOPE_ALIGN (YAW_NAV_WR) aligned flush with the wall tangent so the square chassis reaches <=0.15m!
  bool near_wall_goal_align = false;
  float near_wall_axis_rad = 0.0f;
  if (!holding_goal_ && !tunnel_retreating_ && passage_mode_ != PassageMode::TUNNEL_DUCK &&
      costmap_.width() > 1 && costmap_.height() > 1 &&
      dist_active_goal < 0.90f &&
      costmap_.staticSignedDistance(eff_goal.x(), eff_goal.y()) < 0.51f) {
    Eigen::Vector2f wg = costmap_.signedGradient(eff_goal.x(), eff_goal.y());
    if (wg.norm() <= 0.10f) {
      wg = costmap_.signedGradient(pos_xy.x(), pos_xy.y());
    }
    if (wg.norm() > 0.10f) {
      near_wall_goal_align = true;
      near_wall_axis_rad = std::atan2(wg.x(), -wg.y());
      passage_mode_ = PassageMode::SLOPE_ALIGN;
      slope_clear_since_s_ = -1.0;
      syncPassageOutputs(passage_mode_);
    }
  }

  // Shared 3-DOF passage alignment axis resolver (used by both ESCAPE_STUCK and Omni-MPPI)
  auto resolvePassageAxis = [&](float& axis_out) -> bool {
    if (passage_mode_ == PassageMode::TUNNEL_DUCK && has_prior_terrain) {
      const Eigen::Vector2f axis_q =
          (!terrain_.inTunnelTrigger(pos_xy.x(), pos_xy.y()) && has_tunnel_anchor_) ? tunnel_anchor_xy_ : pos_xy;
      axis_out = terrain_.tunnelAxisAt(axis_q.x(), axis_q.y());
      return true;
    }
    if (passage_mode_ == PassageMode::SLOPE_ALIGN) {
      float slope_axis = 0.0f;
      if (has_prior_terrain && terrain_.labelAt(pos_xy.x(), pos_xy.y()) == TERRAIN_SLOPE) {
        axis_out = terrain_.axisAt(pos_xy.x(), pos_xy.y());
        return true;
      }
      if (has_prior_terrain && has_slope_anchor_ &&
          terrain_.labelAt(slope_anchor_xy_.x(), slope_anchor_xy_.y()) == TERRAIN_SLOPE) {
        axis_out = terrain_.axisAt(slope_anchor_xy_.x(), slope_anchor_xy_.y());
        return true;
      }
      if (has_prior_terrain &&
          terrain_.nearestSlopeAxis(pos_xy.x(), pos_xy.y(),
                                    std::max(0.35f, cfg_.slope_exit_hysteresis_m), slope_axis)) {
        axis_out = slope_axis;
        return true;
      }
      if (near_wall_goal_align) {
        axis_out = near_wall_axis_rad;
        return true;
      }
      if (has_narrow_corridor_) {
        axis_out = narrow_corridor_axis_rad_;
        return true;
      }
    }
    return false;
  };

  // Compute goal-ramming radius when goal itself lies inside/on an obstacle (never ram during tunnel retreat):
  // bounded strictly around the occupied terminal zone so narrow corridors never disable obstacle avoidance for meters!
  float goal_ram_radius = 0.0f;
  float ram_pin_radius = 0.35f;
  bool goal_is_dynamic_occ = false;
  if (!tunnel_retreating_ && last_plan_.goal_in_obstacle) {
    const float goal_sd = costmap_.signedDistance(eff_goal.x(), eff_goal.y());
    const float half_w = 0.5f * cfg_.costmap.chassis_width_m;
    const float clear_thresh = r_circ + 0.14f;
    const float walk_thresh = half_w + 0.08f;
    float entry_dist = 0.0f;
    for (int i = static_cast<int>(last_plan_.path.size()) - 1; i >= 0; --i) {
      const Eigen::Vector2f& pt = last_plan_.path[static_cast<size_t>(i)];
      if (costmap_.signedDistance(pt.x(), pt.y()) < walk_thresh) {
        entry_dist = std::max(entry_dist, (pt - eff_goal).norm());
      } else {
        break;
      }
    }
    const float base_ram = std::max(0.0f, -goal_sd) + clear_thresh + 0.25f;
    goal_ram_radius = std::min(1.80f, std::max(base_ram, entry_dist + 0.25f));
    // Physical closest bumper distance to the obstacle containing the goal:
    // on a flat-floor enemy-occupied goal (goal_sd >= 0) this stays tight (~0.42m),
    // while for a goal deeply inside a solid static block (goal_sd < 0) it matches (-goal_sd + half_w + margin)
    // so pressing the block face keeps pushing without ESCAPE_STUCK ping-pong.
    ram_pin_radius = std::max(0.40f, std::max(0.0f, -goal_sd) + half_w + 0.12f);

    int gc = 0, gr = 0;
    const bool in_grid = costmap_.worldToCell(eff_goal.x(), eff_goal.y(), gc, gr);
    const bool static_occ = in_grid && costmap_.isCellStaticBaseOccupied(gc, gr);
    const bool dyn_occ = in_grid && costmap_.isCellDynamicOccupied(gc, gr);
    const float static_sd = costmap_.staticSignedDistance(eff_goal.x(), eff_goal.y());
    goal_is_dynamic_occ = !static_occ && (dyn_occ || static_sd >= half_w);
  }
  const bool ramming_goal = !tunnel_retreating_ && last_plan_.goal_in_obstacle && (dist_active_goal <= goal_ram_radius);

  Eigen::Vector2f vel_world = Eigen::Vector2f::Zero();
  float wr_cmd = 0.0f;

  if (hold_for_fold) {
    resetStuckState();
    mppi_.resetWarmStart();
    const Eigen::Vector2f axis_q =
        (!terrain_.inTunnelTrigger(pos_xy.x(), pos_xy.y()) && has_tunnel_anchor_) ? tunnel_anchor_xy_ : pos_xy;
    const float target_axis = terrain_.tunnelAxisAt(axis_q.x(), axis_q.y());
    const float yaw_err = symmetricYawError90(target_axis, yaw_base);
    wr_cmd = (std::abs(yaw_err) < 0.02f)
                 ? 0.0f
                 : std::clamp(4.0f * yaw_err, -cfg_.mppi.max_wr_radps, cfg_.mppi.max_wr_radps);
    const float hold_sweep = effectiveSpinSweepRad(passage_mode_, spin_rate_radps, cfg_.mppi);
    out.min_clearance_m = costmap_.sweptSquareClearance(pos_xy.x(), pos_xy.y(), yaw_base, hold_sweep);
    out.waiting_for_fold = true;
    out.nav_state = "WAITING_FOLD";
    out.detail = std::string("waiting for MCU fold_state=FOLDED (current=") +
                 (in.has_fold_state ? foldStateName(in.fold_state) : "OFFLINE") + ")";
  } else {
  // 5. Stuck watchdog (B7 & B16):
  // Disable floor lowered to xy_goal_tolerance_m (0.15m); during ramming_goal mute only when pinned at the goal's own obstacle!
  if ((!tunnel_retreating_ && dist_active_goal <= cfg_.xy_goal_tolerance_m) ||
      (ramming_goal && dist_active_goal <= ram_pin_radius)) {
    resetStuckState();
  } else {
    if (has_stuck_cluster_ &&
        (pos_xy - stuck_cluster_xy_).norm() >= std::max(0.15f, 3.0f * cfg_.stuck_min_displacement_m)) {
      has_stuck_cluster_ = false;
      consecutive_escape_fails_ = 0;
      failed_escape_dirs_.clear();
    }
    if (stuck_anchor_s_ < 0.0) {
      stuck_anchor_xy_ = pos_xy;
      stuck_anchor_s_ = now_s;
    } else if ((pos_xy - stuck_anchor_xy_).norm() >= cfg_.stuck_min_displacement_m) {
      stuck_anchor_xy_ = pos_xy;
      stuck_anchor_s_ = now_s;
    } else if (now_s - stuck_anchor_s_ >= cfg_.stuck_check_window_s && now_s > escape_until_s_) {
      if (has_stuck_cluster_) {
        if (escape_dir_.squaredNorm() > 0.25f) {
          failed_escape_dirs_.push_back(escape_dir_);
        }
        ++consecutive_escape_fails_;
      } else {
        has_stuck_cluster_ = true;
        stuck_cluster_xy_ = pos_xy;
        consecutive_escape_fails_ = 0;
        failed_escape_dirs_.clear();
      }

      const float escape_sweep = effectiveSpinSweepRad(passage_mode_, spin_rate_radps, cfg_.mppi);
      const float cur_cl = costmap_.sweptSquareClearance(pos_xy.x(), pos_xy.y(), yaw_base, escape_sweep);
      const float cur_hard_cl = costmap_.hardSafetyClearance(pos_xy.x(), pos_xy.y(), yaw_base, escape_sweep);

      std::vector<Eigen::Vector2f> candidates;
      candidates.reserve(18);
      if (costmap_.hasHardSafety() && cur_hard_cl < 0.08f) {
        const Eigen::Vector2f hgrad = costmap_.hardSafetyGradient(pos_xy.x(), pos_xy.y());
        if (hgrad.norm() > 0.05f) {
          candidates.push_back(hgrad.normalized());
        }
      }
      const Eigen::Vector2f grad = costmap_.signedGradient(pos_xy.x(), pos_xy.y());
      if (grad.norm() > 0.05f) {
        candidates.push_back(grad.normalized());
      }
      for (int k = 0; k < 16; ++k) {
        const float ang = static_cast<float>(k) * (static_cast<float>(M_PI) * 0.125f);
        candidates.emplace_back(std::cos(ang), std::sin(ang));
      }

      auto evalDir = [&](const Eigen::Vector2f& d, float& min_cl_out, float& end_cl_out,
                         float& hard_min_out, float& hard_end_out) -> float {
        static constexpr float kSteps[4] = {0.08f, 0.18f, 0.32f, 0.48f};
        min_cl_out = 1e9f;
        end_cl_out = 1e9f;
        hard_min_out = 1e9f;
        hard_end_out = 1e9f;
        for (float dist : kSteps) {
          const float qx = pos_xy.x() + d.x() * dist;
          const float qy = pos_xy.y() + d.y() * dist;
          const float c_val = costmap_.sweptSquareClearance(qx, qy, yaw_base, escape_sweep);
          const float h_val = costmap_.hardSafetyClearance(qx, qy, yaw_base, escape_sweep);
          min_cl_out = std::min(min_cl_out, c_val);
          end_cl_out = c_val;
          hard_min_out = std::min(hard_min_out, h_val);
          hard_end_out = h_val;
        }
        return min_cl_out + 0.35f * end_cl_out;
      };

      auto isFailedDir = [&](const Eigen::Vector2f& d) -> bool {
        for (const auto& f : failed_escape_dirs_) {
          if (d.dot(f) > 0.76f) return true;  // within ~40 deg of a direction that already failed here
        }
        return false;
      };

      Eigen::Vector2f best_dir = Eigen::Vector2f::Zero();
      float best_score = -1e9f;
      Eigen::Vector2f best_hard_safe_dir = Eigen::Vector2f::Zero();
      float best_hard_safe_score = -1e9f;

      for (int pass = 0; pass < 2; ++pass) {
        if (pass == 1) {
          // Every non-colliding direction was already tried; clear memory and cycle cleanly.
          failed_escape_dirs_.clear();
        }
        for (const auto& d : candidates) {
          if (pass == 0 && isFailedDir(d)) continue;
          float min_cl = -1e9f, end_cl = -1e9f;
          float hard_min = -1e9f, hard_end = -1e9f;
          const float score = evalDir(d, min_cl, end_cl, hard_min, hard_end);
          const bool hard_safe =
              !costmap_.hasHardSafety() ||
              ((cur_hard_cl >= 0.0f) ? (hard_min >= 0.0f)
                                     : (hard_min > cur_hard_cl && hard_end > cur_hard_cl + 0.02f));
          if (!hard_safe) continue;
          if (score > best_hard_safe_score) {
            best_hard_safe_score = score;
            best_hard_safe_dir = d;
          }
          const bool cl_safe =
              (cur_cl >= 0.0f)
                  ? (min_cl >= -0.02f && (end_cl >= cur_cl - 0.03f || end_cl > 0.02f))
                  : (end_cl > cur_cl + 0.02f && min_cl >= cur_cl - 0.02f);
          if (!cl_safe) continue;
          if (score > best_score) {
            best_score = score;
            best_dir = d;
          }
        }
        if (best_dir.norm() > 0.5f) break;
      }

      const float mode_vel_cap = computeModeVelCap();
      // Anchor ESCAPE_STUCK slew-rate limiter at actual physical velocity vel_map (shedding stalled MPPI windup!)
      {
        Eigen::Vector2f v_anchor = vel_map;
        const float van = v_anchor.norm();
        if (van > mode_vel_cap && van > 1e-6f) v_anchor *= (mode_vel_cap / van);
        last_cmd_vel_world_ = v_anchor;
        last_cmd_vel_s_ = now_s - static_cast<double>(control_dt_s);
      }
      if (best_dir.norm() > 0.5f) {
        const float boost = 1.0f + 0.35f * static_cast<float>(std::min(consecutive_escape_fails_, 3));
        escape_dir_ = best_dir;
        escape_pure_rot_fallback_ = false;
        escape_start_xy_ = pos_xy;
        escape_start_cl_ = cur_cl;
        escape_start_hard_cl_ = cur_hard_cl;
        escape_speed_mps_ = std::min({1.0f, mode_vel_cap, cfg_.stuck_escape_speed_mps * boost});
        escape_until_s_ = now_s + cfg_.stuck_escape_duration_s;
        mppi_.resetWarmStart();
      } else {
        // B16: Never silently no-op when all 18 translation directions fail cl_safe:
        // fall back to pure-rotation un-wedge (in 3-DOF) + 0.30 m/s best hard_safe ESDF-gradient slide!
        escape_pure_rot_fallback_ = true;
        escape_start_xy_ = pos_xy;
        escape_start_cl_ = cur_cl;
        escape_start_hard_cl_ = cur_hard_cl;
        if (best_hard_safe_dir.norm() > 0.5f) {
          escape_dir_ = best_hard_safe_dir;
          escape_speed_mps_ = std::min(0.30f, mode_vel_cap);
        } else {
          const Eigen::Vector2f fallback_grad =
              (costmap_.hasHardSafety() && cur_hard_cl < 0.05f)
                  ? costmap_.hardSafetyGradient(pos_xy.x(), pos_xy.y())
                  : grad;
          if (fallback_grad.norm() > 0.05f) {
            escape_dir_ = fallback_grad.normalized();
            escape_speed_mps_ = std::min(0.30f, mode_vel_cap);
          } else {
            escape_dir_.setZero();
            escape_speed_mps_ = 0.0f;
          }
        }
        escape_until_s_ = now_s + cfg_.stuck_escape_duration_s;
        mppi_.resetWarmStart();
      }
      stuck_anchor_s_ = now_s;
      stuck_anchor_xy_ = pos_xy;
    }
  }

  // Per-tick safety & progress re-evaluation during active ESCAPE_STUCK pulse (never run blind open-loop!)
  const float active_escape_sweep = effectiveSpinSweepRad(passage_mode_, spin_rate_radps, cfg_.mppi);
  if (now_s <= escape_until_s_) {
    const float cur_cl = costmap_.sweptSquareClearance(pos_xy.x(), pos_xy.y(), yaw_base, active_escape_sweep);
    const float cur_hard_cl = costmap_.hardSafetyClearance(pos_xy.x(), pos_xy.y(), yaw_base, active_escape_sweep);
    const Eigen::Vector2f mid_xy = pos_xy + escape_dir_ * (escape_speed_mps_ * 0.06f);
    const Eigen::Vector2f look_xy = pos_xy + escape_dir_ * (escape_speed_mps_ * 0.12f);
    const float mid_cl = costmap_.sweptSquareClearance(mid_xy.x(), mid_xy.y(), yaw_base, active_escape_sweep);
    const float look_cl = costmap_.sweptSquareClearance(look_xy.x(), look_xy.y(), yaw_base, active_escape_sweep);
    const float next_cl = std::min(mid_cl, look_cl);
    const float mid_hard_cl = costmap_.hardSafetyClearance(mid_xy.x(), mid_xy.y(), yaw_base, active_escape_sweep);
    const float look_hard_cl = costmap_.hardSafetyClearance(look_xy.x(), look_xy.y(), yaw_base, active_escape_sweep);
    const float next_hard_min = std::min(mid_hard_cl, look_hard_cl);

    const bool hard_unsafe =
        costmap_.hasHardSafety() &&
        ((cur_hard_cl >= 0.0f && next_hard_min < 0.0f) ||
         (cur_hard_cl < 0.0f && escape_speed_mps_ > 1e-3f &&
          (next_hard_min <= cur_hard_cl || look_hard_cl <= cur_hard_cl + 0.005f)));
    const bool cl_worsened =
        escape_pure_rot_fallback_
            ? (escape_speed_mps_ > 1e-3f && next_cl < cur_cl - 0.03f)
            : ((escape_start_cl_ >= 0.0f)
                   ? (cur_cl < -0.02f || next_cl < -0.02f ||
                      (cur_cl < escape_start_cl_ - 0.05f && next_cl < cur_cl))
                   : (next_cl < cur_cl - 0.02f));
    const bool freed =
        ((pos_xy - escape_start_xy_).norm() >= std::max(0.18f, 3.0f * cfg_.stuck_min_displacement_m)) &&
        cur_cl >= 0.05f;

    if (hard_unsafe || cl_worsened || freed) {
      escape_until_s_ = -1.0;
      escape_pure_rot_fallback_ = false;
      stuck_anchor_s_ = now_s;
      stuck_anchor_xy_ = pos_xy;
      mppi_.resetWarmStart();
      planner_.resetRerouteState();
      const TerrainGrid* tptr = has_prior_terrain ? &terrain_ : nullptr;
      last_plan_ = planner_.plan(pos_xy, active_goal_xy, costmap_, now_s, tptr);
      last_replan_s_ = now_s;
      out.plan = last_plan_;
    }
  }

  if (now_s <= escape_until_s_) {
    const float live_vel_cap = computeModeVelCap();
    vel_world = escape_dir_ * std::min(escape_speed_mps_, live_vel_cap);
    // B16: 3-DOF active angular un-wedge during ESCAPE_STUCK in SLOPE_ALIGN / TUNNEL_DUCK
    if (passage_mode_ != PassageMode::FREE_CRUISE) {
      if (consecutive_escape_fails_ >= 1 || escape_pure_rot_fallback_) {
        const double rem_s = std::max(0.0, escape_until_s_ - now_s);
        const int half_cycle = static_cast<int>(std::floor(rem_s / 0.30)) + consecutive_escape_fails_;
        const float sign = (half_cycle % 2 == 0) ? 1.0f : -1.0f;
        wr_cmd = std::clamp(sign * 1.2f, -cfg_.mppi.max_wr_radps, cfg_.mppi.max_wr_radps);
      } else {
        float target_axis = 0.0f;
        if (resolvePassageAxis(target_axis)) {
          const float yaw_err = symmetricYawError90(target_axis, yaw_base);
          wr_cmd = (std::abs(yaw_err) < 0.02f)
                       ? 0.0f
                       : std::clamp(3.5f * yaw_err, -cfg_.mppi.max_wr_radps, cfg_.mppi.max_wr_radps);
        }
      }
    }
    out.nav_state = "ESCAPE_STUCK";
    out.detail = escape_pure_rot_fallback_
                     ? "3-DOF un-wedge + hard-safe ESDF gradient slide"
                     : (tunnel_retreating_ ? "tunnel retreat ESDF footprint escape pulse"
                                           : "ESDF footprint escape pulse");
    out.min_clearance_m = costmap_.sweptSquareClearance(pos_xy.x(), pos_xy.y(), yaw_base, active_escape_sweep);
  } else {
    // 6. 50Hz Standalone C++ Omni-MPPI (2-DOF in FREE_CRUISE, 3-DOF in TUNNEL_DUCK/SLOPE_ALIGN)
    MppiInput mi;
    mi.pos_map = pos_xy;
    mi.vel_map = vel_map;
    mi.yaw_base_map = yaw_base;
    mi.spin_rate_radps = spin_rate_radps;
    mi.mode = passage_mode_;
    mi.on_slope = on_slope_context_;
    mi.allow_goal_ram = !tunnel_retreating_ && last_plan_.goal_in_obstacle;
    mi.goal_ram_radius_m = goal_ram_radius;
    mi.control_dt_s = control_dt_s;
    mi.max_vel_override_mps =
        (std::isfinite(in.recommended_max_vel_mps) && in.recommended_max_vel_mps > 0.0f)
            ? in.recommended_max_vel_mps
            : 0.0f;
    mi.goal_is_dynamic_occ = goal_is_dynamic_occ;
    mi.raw_goal_map = active_goal_xy;
    float resolved_axis = 0.0f;
    if (passage_mode_ != PassageMode::FREE_CRUISE && resolvePassageAxis(resolved_axis)) {
      mi.target_axis_rad = resolved_axis;
      mi.use_axis_prior = true;
    }
    out.mppi = mppi_.solve(mi, last_plan_.path, costmap_);
    vel_world = out.mppi.vel_world;
    wr_cmd = out.mppi.wr_radps;
    out.min_clearance_m = out.mppi.min_predicted_clearance_m;
    out.mppi_ms = out.mppi.solve_time_ms;
    if (tunnel_retreating_) {
      out.nav_state = "TUNNEL_RETREAT";
      out.detail = "tunnel timeout; backing out before reroute | plan=" + last_plan_.status;
    } else {
      out.nav_state = "NAVIGATING";
      out.detail = std::string(passageModeName(passage_mode_)) + " | plan=" + last_plan_.status;
    }
  }

  // Smooth inward stopping-distance speed cap when approaching the tunnel gate while still folding.
  if (gate_tunnel_entry) {
    const Eigen::Vector2f n_out = terrain_.tunnelOutwardDir(pos_xy.x(), pos_xy.y());
    if (n_out.squaredNorm() > 0.5f) {
      const float v_in = -vel_world.dot(n_out);
      const float a_gate = std::max(1.0f, 0.55f * cfg_.mppi.max_acc_xy_mps2);
      const float v_in_cap = std::sqrt(2.0f * a_gate * std::max(0.0f, d_tunnel_gate - 0.05f));
      if (v_in > v_in_cap) {
        vel_world += (v_in - v_in_cap) * n_out;
        out.waiting_for_fold = true;
        if (v_in_cap < 0.25f) {
          resetStuckState();
        }
      }
    }
  }
  }  // end if (!hold_for_fold)

  syncTunnelTelemetry();

  // 6b. Unified output slew-rate limiter (on ESCAPE_STUCK transitions) & unified mode+health velocity cap
  {
    if (out.nav_state == "ESCAPE_STUCK") {
      const float dt_tick =
          (last_cmd_vel_s_ >= 0.0 && now_s > last_cmd_vel_s_)
              ? std::clamp(static_cast<float>(now_s - last_cmd_vel_s_), 0.005f, 0.15f)
              : control_dt_s;
      const float max_dv = std::max(0.05f, cfg_.mppi.max_acc_xy_mps2 * dt_tick);
      const Eigen::Vector2f dv = vel_world - last_cmd_vel_world_;
      const float dn = dv.norm();
      if (dn > max_dv && dn > 1e-6f) {
        vel_world = last_cmd_vel_world_ + dv * (max_dv / dn);
      }
    }
    const float out_vel_cap = computeModeVelCap();
    const float vn = vel_world.norm();
    if (vn > out_vel_cap && vn > 1e-6f) {
      vel_world *= (out_vel_cap / vn);
    }
    last_cmd_vel_world_ = vel_world;
    last_cmd_vel_s_ = now_s;
  }

  // 7. Convert world-frame velocity -> gimbal_nav frame (STM32 locally rotates to 4 wheels at 1kHz!)
  const float cg = std::cos(-yaw_gimbal);
  const float sg = std::sin(-yaw_gimbal);
  out.vx_gimbal = cg * vel_world.x() - sg * vel_world.y();
  out.vy_gimbal = sg * vel_world.x() + cg * vel_world.y();
  out.wr_radps = wr_cmd;

  // NaN/Inf safety sanitize
  if (!std::isfinite(out.vx_gimbal)) out.vx_gimbal = 0.f;
  if (!std::isfinite(out.vy_gimbal)) out.vy_gimbal = 0.f;
  if (!std::isfinite(out.wr_radps)) out.wr_radps = 0.f;
  return out;
}

}  // namespace sentry_nav_core
