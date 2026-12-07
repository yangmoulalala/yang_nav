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
  const YAML::Node root = YAML::LoadFile(yaml_path);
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
    c.costmap.near_override_radius_m = pc["near_override_radius_m"].as<float>(3.0f);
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
    c.tunnel_exit_hysteresis_m = ps["tunnel_exit_hysteresis_m"].as<float>(0.35f);
    c.slope_exit_hysteresis_m = ps["slope_exit_hysteresis_m"].as<float>(0.30f);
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
  }
  if (const auto ct = root["controller"]) {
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
    c.mppi.tunnel_max_vel_mps = ct["tunnel_max_vel_mps"].as<float>(1.5f);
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
  }

  configure(c);
  return true;
}

void NavEngine::configure(const NavEngineConfig& cfg) {
  cfg_ = cfg;
  costmap_.configure(cfg_.costmap);
  planner_.configure(cfg_.planner);
  mppi_.configure(cfg_.mppi);
}

bool NavEngine::loadTerrainBin(const std::string& bin_path, std::string* error) {
  return terrain_.loadBin(bin_path, error);
}

PassageMode NavEngine::updatePassageMode(const Eigen::Vector2f& pos_xy, float speed_mps, double now_s) {
  if (!cfg_.use_prior_terrain_map || terrain_.empty()) {
    // Pure no-prior mode: never blindly duck, treat 250mm tunnel lintel as solid wall and go around!
    on_slope_context_ = false;
    return PassageMode::FREE_CRUISE;
  }

  // Path-aware lookahead entry check:
  // - TUNNEL_DUCK: look >= 1.05m ahead along global path (1.0m trigger box guarantees ducking & align-on-the-fly)
  // - SLOPE_ALIGN: look >= 0.85m ahead along global path for TERRAIN_SLOPE only (steps/fly_slope/undulation excluded)
  const float tunnel_lead = std::max(1.05f, speed_mps * 0.65f);
  const float slope_lead = std::max(0.85f, speed_mps * 0.55f);
  bool entering_tunnel = terrain_.inTunnelTrigger(pos_xy.x(), pos_xy.y());
  bool entering_slope = terrain_.inSlopeRegion(pos_xy.x(), pos_xy.y(), 0.25f);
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
  if (last_plan_.path.size() >= 2 && (!entering_tunnel || !entering_slope || !tunnel_has_climb)) {
    size_t start_i = 0;
    float best_d2 = 1e9f;
    for (size_t i = 0; i < last_plan_.path.size(); ++i) {
      const float d2 = (last_plan_.path[i] - pos_xy).squaredNorm();
      if (d2 < best_d2) { best_d2 = d2; start_i = i; }
    }
    const float max_lead = std::max(tunnel_lead, slope_lead);
    float acc = 0.0f;
    for (size_t i = start_i; i + 1 < last_plan_.path.size() && acc < max_lead; ++i) {
      acc += (last_plan_.path[i + 1] - last_plan_.path[i]).norm();
      const Eigen::Vector2f& pt = last_plan_.path[i + 1];
      if (!entering_tunnel && acc <= tunnel_lead && terrain_.inTunnelTrigger(pt.x(), pt.y())) {
        entering_tunnel = true;
        tunnel_anchor_xy_ = pt;
        has_tunnel_anchor_ = true;
      }
      if (!entering_slope && acc <= slope_lead && terrain_.labelAt(pt.x(), pt.y()) == TERRAIN_SLOPE) {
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
      if (entering_tunnel && entering_slope && tunnel_has_climb) break;
    }
  }

  on_slope_context_ = entering_slope || tunnel_has_climb ||
                      terrain_.inSlopeRegion(pos_xy.x(), pos_xy.y(), cfg_.slope_exit_hysteresis_m);

  if (passage_mode_ == PassageMode::TUNNEL_DUCK) {
    // Optimistic exit policy (confirmed on real robot where chassis parts partially occlude MID-360):
    // stand up cleanly once NOT entering a tunnel and full chassis footprint has cleared the tunnel zone + hysteresis!
    const float full_margin = 0.5f * cfg_.costmap.chassis_width_m + cfg_.tunnel_exit_hysteresis_m;
    const bool body_out = terrain_.bodyCompletelyOutsideTunnel(pos_xy.x(), pos_xy.y(), full_margin);
    const double exit_confirm_s = std::min(0.25, static_cast<double>(cfg_.overhead_confirm_s));
    if (!entering_tunnel && body_out) {
      if (overhead_clear_since_s_ < 0.0) overhead_clear_since_s_ = now_s;
      if (now_s - overhead_clear_since_s_ >= exit_confirm_s) {
        overhead_clear_since_s_ = -1.0;
        has_tunnel_anchor_ = false;
        return entering_slope ? PassageMode::SLOPE_ALIGN : PassageMode::FREE_CRUISE;
      }
    } else {
      overhead_clear_since_s_ = -1.0;
    }
    return PassageMode::TUNNEL_DUCK;
  }

  overhead_clear_since_s_ = -1.0;
  if (entering_tunnel) {
    return PassageMode::TUNNEL_DUCK;
  }
  has_tunnel_anchor_ = false;
  if (passage_mode_ == PassageMode::SLOPE_ALIGN) {
    if (entering_slope || terrain_.inSlopeRegion(pos_xy.x(), pos_xy.y(), cfg_.slope_exit_hysteresis_m)) {
      return PassageMode::SLOPE_ALIGN;
    }
    has_slope_anchor_ = false;
    return PassageMode::FREE_CRUISE;
  }
  if (entering_slope) {
    return PassageMode::SLOPE_ALIGN;
  }
  has_slope_anchor_ = false;
  return PassageMode::FREE_CRUISE;
}

NavStepOutput NavEngine::step(const NavStepInput& in) {
  NavStepOutput out;

  // 0. Manual WebUI Emergency Control Lock (ONLY reason to pause TX!)
  if (in.emergency_locked) {
    out.pause_tx_for_lock = true;
    out.nav_state = "EMERGENCY_LOCKED";
    out.detail = "WebUI control lock active";
    out.passage_mode = passage_mode_;
    stuck_anchor_s_ = -1.0;
    escape_until_s_ = -1.0;
    return out;
  }

  const Eigen::Isometry3d T_map_gimbal = in.T_map_odom * in.T_odom_gimbal;
  const Eigen::Vector2f pos_xy = T_map_gimbal.translation().head<2>().cast<float>();
  const float yaw_gimbal = yawOf(T_map_gimbal.linear());
  const float yaw_base = yaw_gimbal - in.yaw_enc_rad;

  // 1. Update single top-level hysteretic passage mode
  passage_mode_ = updatePassageMode(pos_xy, in.vel_map.norm(), in.now_s);
  const bool duck = (passage_mode_ == PassageMode::TUNNEL_DUCK);
  out.passage_mode = passage_mode_;
  out.pause_match_update = duck;  // Gate A: pause background ICP corrections during ~2s tunnel traversal
  out.is_through_hole = duck ? 1 : 0;
  out.yaw_mode = (passage_mode_ == PassageMode::TUNNEL_DUCK)
                     ? YAW_TUNNEL_DUCK
                     : ((passage_mode_ == PassageMode::SLOPE_ALIGN) ? YAW_NAV_WR : YAW_FREE_SPIN);

  // 2. Update fused costmap + true Signed ESDF (height limit drops 0.45m -> 0.21m when ducked!)
  // Only ingests cloud when has_new_cloud==true using its exact capture-time pose (zero turret-sweep ghosting!)
  costmap_.update(in.now_s, in.T_map_odom, in.T_odom_gimbal, yaw_base,
                  in.cloud_in_gimbal, &terrain_, cfg_.use_prior_terrain_map, duck,
                  in.has_new_cloud, in.has_cloud_pose ? &in.T_odom_gimbal_cloud : nullptr,
                  in.sensor_origin_in_gimbal);

  // 3. Continuous state-stream servoing: ALWAYS track latest finite goal_xy (including (0,0)!)
  if (!in.has_goal || !in.goal_xy.allFinite()) {
    holding_goal_ = false;
    has_last_raw_goal_ = false;
    stuck_anchor_s_ = -1.0;
    escape_until_s_ = -1.0;
    out.nav_state = "IDLE";
    out.detail = !in.has_goal ? "waiting for goal_xy" : "ignoring non-finite goal_xy";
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
    stuck_anchor_s_ = -1.0;
    escape_until_s_ = -1.0;
  }

  // 4. Periodic 5-10Hz Always-Plan A* global planning.
  const bool need_plan = last_plan_.path.empty() || goal_changed ||
                         (!holding_goal_ && (in.now_s - last_replan_s_) >= cfg_.replan_period_s);
  if (need_plan) {
    const TerrainGrid* tptr = (cfg_.use_prior_terrain_map && !terrain_.empty()) ? &terrain_ : nullptr;
    last_plan_ = planner_.plan(pos_xy, in.goal_xy, costmap_, in.now_s, tptr);
    last_replan_s_ = in.now_s;
    // Immediately reflect path-lookahead entry on a fresh plan so first-tick alignment has zero 20ms lag
    if (passage_mode_ == PassageMode::FREE_CRUISE) {
      const PassageMode updated = updatePassageMode(pos_xy, in.vel_map.norm(), in.now_s);
      if (updated != passage_mode_) {
        passage_mode_ = updated;
        const bool duck_now = (passage_mode_ == PassageMode::TUNNEL_DUCK);
        out.passage_mode = passage_mode_;
        out.pause_match_update = duck_now;
        out.is_through_hole = duck_now ? 1 : 0;
        out.yaw_mode = duck_now ? YAW_TUNNEL_DUCK : YAW_NAV_WR;
      }
    }
  }
  out.plan = last_plan_;

  // Always evaluate goal hold against the raw goal (never stop early at a projected proxy point!)
  const Eigen::Vector2f eff_goal = last_plan_.effective_goal.allFinite() ? last_plan_.effective_goal : in.goal_xy;
  const float dist_goal = (eff_goal - pos_xy).norm();
  out.dist_to_goal_m = dist_goal;

  // Hysteretic goal hold: stop translating inside xy_goal_tolerance; auto-reacquire if bumped > reacquire_distance!
  if (holding_goal_) {
    if (dist_goal > cfg_.reacquire_distance_m) {
      holding_goal_ = false;  // Bumped away! Immediately re-engage navigation!
      mppi_.resetWarmStart();
      last_replan_s_ = -1e9;
    }
  } else if (dist_goal <= cfg_.xy_goal_tolerance_m) {
    holding_goal_ = true;
  }

  if (holding_goal_) {
    out.nav_state = "HOLDING_GOAL";
    out.detail = "at goal (free spin; auto-reacquire if bumped > " +
                 std::to_string(cfg_.reacquire_distance_m).substr(0, 4) + "m)";
    stuck_anchor_s_ = -1.0;
    escape_until_s_ = -1.0;
    return out;
  }

  // Compute goal-ramming radius when goal itself lies inside/on an obstacle:
  // covers both obstacle depth around goal and the terminal obstacle-penetration segment of the planned path.
  float goal_ram_radius = 0.0f;
  if (last_plan_.goal_in_obstacle) {
    const float goal_sd = costmap_.signedDistance(eff_goal.x(), eff_goal.y());
    const float r_circ = 0.5f * std::sqrt(2.0f) * cfg_.costmap.chassis_width_m;
    const float clear_thresh = r_circ + 0.14f;
    float entry_dist = 0.0f;
    for (int i = static_cast<int>(last_plan_.path.size()) - 1; i >= 0; --i) {
      const Eigen::Vector2f& pt = last_plan_.path[static_cast<size_t>(i)];
      if (costmap_.signedDistance(pt.x(), pt.y()) < clear_thresh) {
        entry_dist = std::max(entry_dist, (pt - eff_goal).norm());
      } else {
        break;
      }
    }
    goal_ram_radius = std::max(std::max(0.0f, -goal_sd) + clear_thresh + 0.25f, entry_dist + 0.25f);
  }
  const bool ramming_goal = last_plan_.goal_in_obstacle && (dist_goal <= goal_ram_radius);

  // 5. Stuck watchdog: if making < 5cm progress for 1.5s while > 0.35m from goal (and NOT intentionally ramming goal),
  // inject ESDF-checked safe escape pulse
  if (dist_goal < 0.35f || ramming_goal) {
    stuck_anchor_s_ = -1.0;
    escape_until_s_ = -1.0;
  } else if (stuck_anchor_s_ < 0.0) {
    stuck_anchor_xy_ = pos_xy;
    stuck_anchor_s_ = in.now_s;
  } else if ((pos_xy - stuck_anchor_xy_).norm() >= cfg_.stuck_min_displacement_m) {
    stuck_anchor_xy_ = pos_xy;
    stuck_anchor_s_ = in.now_s;
  } else if (in.now_s - stuck_anchor_s_ >= cfg_.stuck_check_window_s && in.now_s > escape_until_s_) {
    // Pick safest escape direction via ESDF pre-check across 8 directions (never blindly sprint into a wall!)
    Eigen::Vector2f best_dir = Eigen::Vector2f::Zero();
    float best_sd = -1e9f;
    const Eigen::Vector2f grad = costmap_.signedGradient(pos_xy.x(), pos_xy.y());
    if (grad.norm() > 0.05f) {
      const Eigen::Vector2f gdir = grad.normalized();
      const float sd_g = costmap_.signedDistance(pos_xy.x() + gdir.x() * 0.35f, pos_xy.y() + gdir.y() * 0.35f);
      best_sd = sd_g;
      best_dir = gdir;
    }
    for (int k = 0; k < 8; ++k) {
      const float ang = static_cast<float>(k) * (static_cast<float>(M_PI) * 0.25f);
      const Eigen::Vector2f d(std::cos(ang), std::sin(ang));
      const float sd = costmap_.signedDistance(pos_xy.x() + d.x() * 0.35f, pos_xy.y() + d.y() * 0.35f);
      if (sd > best_sd) {
        best_sd = sd;
        best_dir = d;
      }
    }
    if (best_dir.norm() > 0.5f && best_sd > 0.05f) {
      escape_dir_ = best_dir;
      escape_until_s_ = in.now_s + cfg_.stuck_escape_duration_s;
    }
    stuck_anchor_s_ = in.now_s;
    stuck_anchor_xy_ = pos_xy;
  }

  Eigen::Vector2f vel_world = Eigen::Vector2f::Zero();
  float wr_cmd = 0.0f;

  if (in.now_s <= escape_until_s_) {
    vel_world = escape_dir_ * cfg_.stuck_escape_speed_mps;
    out.nav_state = "ESCAPE_STUCK";
    out.detail = "ESDF free-space escape pulse";
    out.min_clearance_m = costmap_.sweptSquareClearance(pos_xy.x(), pos_xy.y(), yaw_base, 0.0f);
  } else {
    // 6. 50Hz Standalone C++ Omni-MPPI (2-DOF in FREE_CRUISE, 3-DOF in TUNNEL_DUCK/SLOPE_ALIGN)
    MppiInput mi;
    mi.pos_map = pos_xy;
    mi.vel_map = in.vel_map;
    mi.yaw_base_map = yaw_base;
    mi.spin_rate_radps = in.spin_rate_radps;
    mi.mode = passage_mode_;
    mi.on_slope = on_slope_context_;
    mi.allow_goal_ram = last_plan_.goal_in_obstacle;
    mi.goal_ram_radius_m = goal_ram_radius;
    if (passage_mode_ != PassageMode::FREE_CRUISE && cfg_.use_prior_terrain_map && !terrain_.empty()) {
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
        }
      }
    }
    out.mppi = mppi_.solve(mi, last_plan_.path, costmap_);
    vel_world = out.mppi.vel_world;
    wr_cmd = out.mppi.wr_radps;
    out.min_clearance_m = out.mppi.min_predicted_clearance_m;
    out.mppi_ms = out.mppi.solve_time_ms;
    out.nav_state = "NAVIGATING";
    out.detail = std::string(passageModeName(passage_mode_)) + " | plan=" + last_plan_.status;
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
