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
  last_plan_.path.clear();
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
  fold_fault_elapsed_s_ = 0.0;
  last_fold_fault_tick_s_ = -1.0;
  fold_fault_banned_tunnel_ = false;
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
  bool entering_slope = terrain_.inSlopeRegion(pos_xy.x(), pos_xy.y(), 0.25f);
  const bool pos_is_narrow_enter = isTwoSidedNarrow(pos_xy, pos_normal, eff_narrow_sd);
  bool entering_narrow = pos_is_narrow_enter;
  bool tunnel_has_climb = false;
  const float z_here = terrain_.groundZAt(pos_xy.x(), pos_xy.y(), 0.0f);
  if (entering_tunnel) {
    tunnel_anchor_xy_ = pos_xy;
    has_tunnel_anchor_ = true;
  }
  if (entering_slope) {
    slope_anchor_xy_ = pos_xy;
    has_slope_anchor_ = true;
  }

  // Always scan the global path ahead to detect upcoming tunnels/slopes/narrow corridors AND
  // continuously refresh narrow_corridor_axis_rad_ along the true straight corridor span
  // (never latching a stale curved approach tangent!).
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
      if (!entering_slope && acc <= eff_slope_lead && terrain_.labelAt(pt.x(), pt.y()) == TERRAIN_SLOPE) {
        entering_slope = true;
        slope_anchor_xy_ = pt;
        has_slope_anchor_ = true;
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
    // stand up cleanly once NOT entering a tunnel and full chassis footprint has cleared the tunnel zone + hysteresis!
    const float full_margin = 0.5f * cfg_.costmap.chassis_width_m + cfg_.tunnel_exit_hysteresis_m;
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
  if (lab == TERRAIN_OBSTACLE || lab == TERRAIN_UNKNOWN) return false;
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

  // Handle backward clock rewind (e.g. bag replay --loop or Gazebo reset) so timers/cooldowns never freeze!
  if (last_step_s_ > -1e8 && now_s < last_step_s_ - 1e-4) {
    last_replan_s_ = -1e9;
    overhead_clear_since_s_ = -1.0;
    slope_clear_since_s_ = -1.0;
    last_tunnel_tick_s_ = -1.0;
    last_fold_fault_tick_s_ = -1.0;
    if (tunnel_retreating_) tunnel_retreat_started_s_ = now_s;
    resetStuckState();
  }
  last_step_s_ = now_s;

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
  };

  // 0. Manual WebUI Emergency Control Lock (ONLY reason to pause TX!)
  // Still refresh costmap when odom is fresh so operators can inspect live static/dynamic obstacles & hot-reloaded maps
  // BEFORE unlocking chassis transmission on a real robot.
  if (in.emergency_locked) {
    if (odom_fresh_eff) {
      const Eigen::Isometry3d T_mg_lk = in.T_map_odom * in.T_odom_gimbal;
      const float yaw_b_lk = yawOf(T_mg_lk.linear()) - yaw_enc_rad;
      const bool duck_lk = (passage_mode_ == PassageMode::TUNNEL_DUCK);
      const bool allow_corr_lk =
          (passage_mode_ == PassageMode::TUNNEL_DUCK || passage_mode_ == PassageMode::SLOPE_ALIGN);
      const float sweep_lk = effectiveSpinSweepRad(passage_mode_, spin_rate_radps, cfg_.mppi);
      costmap_.update(now_s, in.T_map_odom, in.T_odom_gimbal, yaw_b_lk,
                      in.cloud_in_gimbal, &terrain_, cfg_.use_prior_terrain_map, duck_lk,
                      in.has_new_cloud, cloud_pose_ok ? &in.T_odom_gimbal_cloud : nullptr,
                      in.sensor_origin_in_gimbal, allow_corr_lk, sweep_lk);
    }
    // Preserve current passage_mode yaw_mode (e.g. YAW_TUNNEL_DUCK under a lintel) even while locked
    // so neither Gazebo nor post-unlock frames ever command an accidental unfold under a 250mm tunnel roof!
    syncPassageOutputs(passage_mode_);
    out.pause_tx_for_lock = true;
    out.nav_state = "EMERGENCY_LOCKED";
    out.detail = "WebUI control lock active";
    last_tunnel_tick_s_ = -1.0;
    last_fold_fault_tick_s_ = -1.0;
    fold_fault_ticks_ = 0;
    last_cmd_vel_world_.setZero();
    last_cmd_vel_s_ = now_s;
    slope_clear_since_s_ = -1.0;
    resetStuckState();
    syncTunnelTelemetry();
    return out;
  }

  // 1. Odometry freshness & finiteness gate: never drive, update map, or trigger stuck escape from stale/NaN odom!
  if (!odom_fresh_eff) {
    out.vx_gimbal = 0.f;
    out.vy_gimbal = 0.f;
    out.wr_radps = 0.f;
    out.pause_tx_for_lock = false;   // Keep chassis receiving explicit zero-velocity commands
    out.pause_match_update = false;  // Do not block backend localization recovery
    out.passage_mode = passage_mode_;
    out.is_through_hole = (passage_mode_ == PassageMode::TUNNEL_DUCK) ? 1 : 0;
    out.yaw_mode = (passage_mode_ == PassageMode::TUNNEL_DUCK)
                       ? YAW_TUNNEL_DUCK
                       : ((passage_mode_ == PassageMode::SLOPE_ALIGN) ? YAW_NAV_WR : YAW_FREE_SPIN);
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
    fold_fault_ticks_ = 0;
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
  const float full_exit_margin = 0.5f * cfg_.costmap.chassis_width_m + cfg_.tunnel_exit_hysteresis_m;
  if (!has_prior_terrain) {
    resetTunnelTimeoutState(true);
    has_last_outside_tunnel_ = false;
  }

  // 1b. MCU fold_state == FAULT (4) supervisor:
  // MCU has forced chassis stop (vx=vy=wr=0). Keep costmap fresh and keep sending zero-velocity heartbeat
  // (never pause TX), hold current passage_mode under a lintel, and wait for recovery to UNFOLDED/FOLDED.
  // If FAULT persists past fold_fault_reroute_s while outside a tunnel we were trying to enter, ban that
  // tunnel and release TUNNEL_DUCK so recovery immediately takes an alternate route.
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
                    in.cloud_in_gimbal, &terrain_, cfg_.use_prior_terrain_map, duck_fault,
                    in.has_new_cloud, cloud_pose_ok ? &in.T_odom_gimbal_cloud : nullptr,
                    in.sensor_origin_in_gimbal, allow_corridor_override, sweep_fault);

    if (last_fold_fault_tick_s_ >= 0.0 && now_s >= last_fold_fault_tick_s_) {
      fold_fault_elapsed_s_ += (now_s - last_fold_fault_tick_s_);
    }
    last_fold_fault_tick_s_ = now_s;

    // Physically clear of the 250mm lintel (R_circ + 0.15m = 0.57m, matching WAITING_FOLD standoff ~0.67m)
    // allows safe stand-up & tunnel-ban reroute on persistent FAULT without deadlocking at the fold gate!
    const float r_circ_fault = 0.5f * std::sqrt(2.0f) * cfg_.costmap.chassis_width_m;
    const bool clear_of_lintel =
        !has_prior_terrain || !terrain_.hasTunnelCells() ||
        terrain_.bodyCompletelyOutsideTunnel(pos_xy.x(), pos_xy.y(), full_exit_margin) ||
        (terrain_.distToTunnelLintel(pos_xy.x(), pos_xy.y()) >= r_circ_fault + 0.15f);
    if (has_prior_terrain && passage_mode_ == PassageMode::TUNNEL_DUCK && clear_of_lintel &&
        !fold_fault_banned_tunnel_ && cfg_.fold_fault_reroute_s > 0.0f &&
        fold_fault_elapsed_s_ + 1e-6 >= static_cast<double>(cfg_.fold_fault_reroute_s)) {
      const Eigen::Vector2f ban_seed =
          (terrain_.labelAt(pos_xy.x(), pos_xy.y()) == TERRAIN_TUNNEL)
              ? pos_xy
              : (has_tunnel_anchor_ ? tunnel_anchor_xy_ : pos_xy);
      banTunnelNear(ban_seed, now_s);
      passage_mode_ = PassageMode::FREE_CRUISE;
      has_tunnel_anchor_ = false;
      resetTunnelTimeoutState(true);
      planner_.resetRerouteState();
      last_plan_.path.clear();
      last_replan_s_ = -1e9;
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
                     ? "MCU fold_state=FAULT persisted; banned tunnel and waiting for recovery"
                     : "MCU fold_state=FAULT; holding zero velocity waiting for recovery";
    if (in.has_goal && in.goal_xy.allFinite()) {
      out.dist_to_goal_m = (in.goal_xy - pos_xy).norm();
    }
    mppi_.resetWarmStart();
    resetStuckState();
    last_cmd_vel_world_.setZero();
    last_cmd_vel_s_ = now_s;
    last_tunnel_tick_s_ = -1.0;
    slope_clear_since_s_ = -1.0;
    syncTunnelTelemetry();
    return out;
  }
  fold_fault_elapsed_s_ = 0.0;
  last_fold_fault_tick_s_ = -1.0;
  fold_fault_banned_tunnel_ = false;

  // 1. Update single top-level hysteretic passage mode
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
  }
  const bool duck = (passage_mode_ == PassageMode::TUNNEL_DUCK);
  syncPassageOutputs(passage_mode_);

  // 2. Update fused costmap + true Signed ESDF (unified 0.21m obstacle ceiling, live-tunable via WebUI)
  // Only ingests cloud when has_new_cloud==true using its exact capture-time pose (zero turret-sweep ghosting!)
  // Allow near-field drift ray-override of physical narrow corridor walls in both TUNNEL_DUCK and SLOPE_ALIGN
  // so 8-15cm localization drift never pinches a 0.80m tunnel entry chute before TUNNEL_DUCK engages!
  const bool allow_corridor_override =
      (passage_mode_ == PassageMode::TUNNEL_DUCK || passage_mode_ == PassageMode::SLOPE_ALIGN);
  const float costmap_spin_sweep = effectiveSpinSweepRad(passage_mode_, spin_rate_radps, cfg_.mppi);
  costmap_.update(now_s, in.T_map_odom, in.T_odom_gimbal, yaw_base,
                  in.cloud_in_gimbal, &terrain_, cfg_.use_prior_terrain_map, duck,
                  in.has_new_cloud, cloud_pose_ok ? &in.T_odom_gimbal_cloud : nullptr,
                  in.sensor_origin_in_gimbal, allow_corridor_override, costmap_spin_sweep);

  // Track the latest spin-clear pose strictly outside any tunnel duck+hysteresis zone as the retreat anchor.
  if (has_prior_terrain && passage_mode_ != PassageMode::TUNNEL_DUCK && !tunnel_retreating_) {
    const float r_circ_anchor = 0.5f * std::sqrt(2.0f) * cfg_.costmap.chassis_width_m;
    if (isSafeTunnelRetreatAnchor(pos_xy, full_exit_margin + 0.15f, r_circ_anchor + 0.05f)) {
      last_outside_tunnel_xy_ = pos_xy;
      has_last_outside_tunnel_ = true;
    }
  }

  // 3. Continuous state-stream servoing: ALWAYS track latest finite goal_xy (including (0,0)!)
  if (!in.has_goal || !in.goal_xy.allFinite()) {
    holding_goal_ = false;
    has_last_raw_goal_ = false;
    last_plan_.path.clear();
    planner_.resetRerouteState();
    last_replan_s_ = -1e9;
    resetStuckState();
    resetTunnelTimeoutState(true);
    // Re-evaluate passage mode without stale path lookahead so IDLE never latches TUNNEL_DUCK outside a tunnel!
    if (passage_mode_ != PassageMode::FREE_CRUISE) {
      passage_mode_ = updatePassageMode(pos_xy, 0.0f, now_s);
      syncPassageOutputs(passage_mode_);
    }
    last_cmd_vel_world_.setZero();
    last_cmd_vel_s_ = now_s;
    out.nav_state = "IDLE";
    out.detail = !in.has_goal ? "waiting for goal_xy" : "ignoring non-finite goal_xy";
    syncTunnelTelemetry();
    return out;
  }

  // Detect goal update so holding_goal_ immediately releases and replans for the new goal
  const bool goal_changed = !has_last_raw_goal_ || (in.goal_xy - last_raw_goal_xy_).norm() > 0.05f;
  if (goal_changed) {
    last_raw_goal_xy_ = in.goal_xy;
    has_last_raw_goal_ = true;
    holding_goal_ = false;
    mppi_.resetWarmStart();
    last_replan_s_ = -1e9;
    resetStuckState();
  }

  // Evaluate raw goal hold (only when NOT actively backing out of a failed tunnel)
  const float raw_dist_goal = (in.goal_xy - pos_xy).norm();
  out.dist_to_goal_m = raw_dist_goal;
  if (!tunnel_retreating_) {
    if (holding_goal_) {
      if (raw_dist_goal > cfg_.reacquire_distance_m) {
        holding_goal_ = false;  // Bumped away! Immediately re-engage navigation!
        mppi_.resetWarmStart();
        last_replan_s_ = -1e9;
      }
    } else if (raw_dist_goal <= cfg_.xy_goal_tolerance_m) {
      holding_goal_ = true;
    }

    if (holding_goal_) {
      out.plan = last_plan_;
      out.nav_state = "HOLDING_GOAL";
      out.detail = "at goal (free spin; auto-reacquire if bumped > " +
                   std::to_string(cfg_.reacquire_distance_m).substr(0, 4) + "m)";
      mppi_.resetWarmStart();
      resetStuckState();
      last_tunnel_tick_s_ = -1.0;
      syncTunnelTelemetry();
      return out;
    }
  }

  // 3b. Tunnel timeout watchdog & safe retreat-then-reroute supervisor:
  // Never stay folded in TUNNEL_DUCK indefinitely; if traversal fails past tunnel_timeout_s (default 15s),
  // back out clear of the tunnel (keeping ducked while under the lintel), soft-ban ONLY this failed tunnel
  // component in TacticalBitMask, and immediately replan an alternate route.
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
            const float ax = terrain_.axisAt(pos_xy.x(), pos_xy.y());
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

  // 4. Periodic 5-10Hz Always-Plan A* global planning (to retreat exit during TUNNEL_RETREAT, else raw goal).
  const Eigen::Vector2f active_goal_xy = tunnel_retreating_ ? tunnel_retreat_xy_ : in.goal_xy;
  const bool need_plan = last_plan_.path.empty() || goal_changed || just_finished_tunnel_retreat ||
                         (!holding_goal_ && (now_s - last_replan_s_) >= cfg_.replan_period_s);
  if (need_plan) {
    const TerrainGrid* tptr = has_prior_terrain ? &terrain_ : nullptr;
    last_plan_ = planner_.plan(pos_xy, active_goal_xy, costmap_, now_s, tptr);
    last_replan_s_ = now_s;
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
        }
        syncPassageOutputs(passage_mode_);
      }
    }
  }
  out.plan = last_plan_;

  // Active target distance for stuck watchdog & goal-ramming (keep out.dist_to_goal_m relative to raw goal!)
  const Eigen::Vector2f eff_goal = last_plan_.effective_goal.allFinite() ? last_plan_.effective_goal : active_goal_xy;
  const float dist_active_goal = (eff_goal - pos_xy).norm();
  if (!tunnel_retreating_) {
    out.dist_to_goal_m = dist_active_goal;
  }

  // Compute goal-ramming radius when goal itself lies inside/on an obstacle (never ram during tunnel retreat):
  // bounded strictly around the occupied terminal zone so narrow corridors never disable obstacle avoidance for meters!
  float goal_ram_radius = 0.0f;
  if (!tunnel_retreating_ && last_plan_.goal_in_obstacle) {
    const float goal_sd = costmap_.signedDistance(eff_goal.x(), eff_goal.y());
    const float r_circ = 0.5f * std::sqrt(2.0f) * cfg_.costmap.chassis_width_m;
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
  }
  const bool ramming_goal = !tunnel_retreating_ && last_plan_.goal_in_obstacle && (dist_active_goal <= goal_ram_radius);

  // 4b. Tunnel entry fold gate:
  // MCU does NOT limit chassis translation during folding, so nav must confirm fold_state == FOLDED (2)
  // before allowing the body to enter the 250mm tunnel lintel! While waiting outside the lintel, hold
  // translation and continue aligning chassis yaw (wr) to the 90-deg tunnel axis.
  const bool fold_gate_enforced = in.has_fold_state || cfg_.require_fold_feedback;
  const bool fold_ready =
      !fold_gate_enforced || (in.has_fold_state && in.fold_state == FOLD_FOLDED);
  const bool gate_tunnel_entry =
      (passage_mode_ == PassageMode::TUNNEL_DUCK) && !tunnel_retreating_ && !fold_ready &&
      has_prior_terrain && terrain_.hasTunnelCells();
  float d_tunnel_gate = std::numeric_limits<float>::infinity();
  float raw_lintel_dist = std::numeric_limits<float>::infinity();
  if (gate_tunnel_entry) {
    const float r_circ_gate = 0.5f * std::sqrt(2.0f) * cfg_.costmap.chassis_width_m;
    const float gate_standoff_m = r_circ_gate + std::max(0.0f, cfg_.tunnel_fold_gate_margin_m);
    raw_lintel_dist = terrain_.distToTunnelLintel(pos_xy.x(), pos_xy.y());
    d_tunnel_gate = raw_lintel_dist - gate_standoff_m;
  }
  // If already physically under the 250mm lintel and fold feedback drops briefly (e.g. serial reconnect),
  // never lock brakes inside the tunnel; continue clearing out instead.
  const bool already_under_lintel_offline = (raw_lintel_dist <= 0.10f) && !in.has_fold_state;
  const bool hold_for_fold = gate_tunnel_entry && !already_under_lintel_offline && (d_tunnel_gate <= 0.05f);

  Eigen::Vector2f vel_world = Eigen::Vector2f::Zero();
  float wr_cmd = 0.0f;

  if (hold_for_fold) {
    resetStuckState();
    mppi_.resetWarmStart();
    const Eigen::Vector2f axis_q =
        (!terrain_.inTunnelTrigger(pos_xy.x(), pos_xy.y()) && has_tunnel_anchor_) ? tunnel_anchor_xy_ : pos_xy;
    const float target_axis = terrain_.axisAt(axis_q.x(), axis_q.y());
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
  // 5. Stuck watchdog: if making < 5cm progress for 1.5s while > 0.35m from active target (or anytime during
  // TUNNEL_RETREAT before clearing the tunnel, and NOT intentionally ramming goal),
  // inject swept-footprint-checked escape pulse with failed-direction rotation & mild speed escalation.
  if ((!tunnel_retreating_ && dist_active_goal < 0.35f) || ramming_goal) {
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
        failed_escape_dirs_.push_back(escape_dir_);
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
          const bool cl_safe =
              (cur_cl >= 0.0f)
                  ? (min_cl >= -0.02f && (end_cl >= cur_cl - 0.03f || end_cl > 0.02f))
                  : (end_cl > cur_cl + 0.02f && min_cl >= cur_cl - 0.02f);
          if (!hard_safe || !cl_safe) continue;
          if (score > best_score) {
            best_score = score;
            best_dir = d;
          }
        }
        if (best_dir.norm() > 0.5f) break;
      }

      if (best_dir.norm() > 0.5f) {
        const float boost = 1.0f + 0.35f * static_cast<float>(std::min(consecutive_escape_fails_, 3));
        escape_dir_ = best_dir;
        escape_start_xy_ = pos_xy;
        escape_start_cl_ = cur_cl;
        escape_start_hard_cl_ = cur_hard_cl;
        const float mode_vel_cap =
            (passage_mode_ == PassageMode::TUNNEL_DUCK)
                ? std::min(cfg_.mppi.max_vel_xy_mps, cfg_.mppi.tunnel_max_vel_mps)
                : (passage_mode_ == PassageMode::SLOPE_ALIGN
                       ? std::min(cfg_.mppi.max_vel_xy_mps, cfg_.mppi.slope_max_vel_mps)
                       : cfg_.mppi.max_vel_xy_mps);
        escape_speed_mps_ = std::min({1.0f, mode_vel_cap, cfg_.stuck_escape_speed_mps * boost});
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
         (cur_hard_cl < 0.0f && (next_hard_min <= cur_hard_cl || look_hard_cl <= cur_hard_cl + 0.005f)));
    const bool cl_worsened =
        (escape_start_cl_ >= 0.0f)
            ? (cur_cl < -0.02f || next_cl < -0.02f ||
               (cur_cl < escape_start_cl_ - 0.05f && next_cl < cur_cl))
            : (next_cl < cur_cl - 0.02f);
    const bool freed =
        ((pos_xy - escape_start_xy_).norm() >= std::max(0.18f, 3.0f * cfg_.stuck_min_displacement_m)) &&
        cur_cl >= 0.05f;

    if (hard_unsafe || cl_worsened || freed) {
      escape_until_s_ = -1.0;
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
    const float live_vel_cap =
        (passage_mode_ == PassageMode::TUNNEL_DUCK)
            ? std::min(cfg_.mppi.max_vel_xy_mps, cfg_.mppi.tunnel_max_vel_mps)
            : (passage_mode_ == PassageMode::SLOPE_ALIGN
                   ? std::min(cfg_.mppi.max_vel_xy_mps, cfg_.mppi.slope_max_vel_mps)
                   : cfg_.mppi.max_vel_xy_mps);
    vel_world = escape_dir_ * std::min(escape_speed_mps_, live_vel_cap);
    out.nav_state = "ESCAPE_STUCK";
    out.detail = tunnel_retreating_ ? "tunnel retreat ESDF footprint escape pulse"
                                    : "ESDF footprint escape pulse";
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
    if (passage_mode_ != PassageMode::FREE_CRUISE && has_prior_terrain) {
      if (passage_mode_ == PassageMode::TUNNEL_DUCK) {
        const Eigen::Vector2f axis_q =
            (!terrain_.inTunnelTrigger(pos_xy.x(), pos_xy.y()) && has_tunnel_anchor_) ? tunnel_anchor_xy_ : pos_xy;
        mi.target_axis_rad = terrain_.axisAt(axis_q.x(), axis_q.y());
        mi.use_axis_prior = true;
      } else if (passage_mode_ == PassageMode::SLOPE_ALIGN) {
        float slope_axis = 0.0f;
        if (terrain_.labelAt(pos_xy.x(), pos_xy.y()) == TERRAIN_SLOPE) {
          mi.target_axis_rad = terrain_.axisAt(pos_xy.x(), pos_xy.y());
          mi.use_axis_prior = true;
        } else if (has_slope_anchor_ &&
                   terrain_.labelAt(slope_anchor_xy_.x(), slope_anchor_xy_.y()) == TERRAIN_SLOPE) {
          mi.target_axis_rad = terrain_.axisAt(slope_anchor_xy_.x(), slope_anchor_xy_.y());
          mi.use_axis_prior = true;
        } else if (terrain_.nearestSlopeAxis(pos_xy.x(), pos_xy.y(),
                                             std::max(0.35f, cfg_.slope_exit_hysteresis_m), slope_axis)) {
          mi.target_axis_rad = slope_axis;
          mi.use_axis_prior = true;
        } else if (has_narrow_corridor_) {
          mi.target_axis_rad = narrow_corridor_axis_rad_;
          mi.use_axis_prior = true;
        }
      }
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

  // 6b. Unified output speed cap (guarantees ESCAPE_STUCK and all modes strictly obey max_vel_xy_mps)
  {
    const float out_vel_cap =
        (passage_mode_ == PassageMode::TUNNEL_DUCK)
            ? std::min(cfg_.mppi.max_vel_xy_mps, cfg_.mppi.tunnel_max_vel_mps)
            : (passage_mode_ == PassageMode::SLOPE_ALIGN
                   ? std::min(cfg_.mppi.max_vel_xy_mps, cfg_.mppi.slope_max_vel_mps)
                   : cfg_.mppi.max_vel_xy_mps);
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
