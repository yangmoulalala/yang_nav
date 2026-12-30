#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

#include "sentry_nav_core/nav_engine.hpp"

using namespace sentry_nav_core;

namespace {

struct SimEnemy {
  float x, y, vx, vy, radius;
};

struct ScenarioSpec {
  std::string name;
  Eigen::Vector2f start;
  Eigen::Vector2f goal;
  float start_yaw_base = 0.0f;
  float max_time_s = 22.0f;
  Eigen::Vector2f drift_xy{0.f, 0.f};
  float drift_yaw = 0.0f;
  float bump_time_s = -1.0f;
  Eigen::Vector2f bump_delta{0.f, 0.f};
  std::vector<SimEnemy> enemies;
  bool synthetic_tunnel_test = false;
  bool synthetic_slope_test = false;
  bool synthetic_start_buried = false;
};

// Synthesize a lightweight 2.5D raycast scan in gimbal frame from true world geometry + enemies
std::vector<Eigen::Vector3f> simulateScan(const Eigen::Vector2f& true_pos,
                                          float true_yaw_gimbal,
                                          const TerrainGrid& true_terrain,
                                          const std::vector<SimEnemy>& enemies) {
  std::vector<Eigen::Vector3f> pts;
  pts.reserve(720);
  const float cg = std::cos(-true_yaw_gimbal), sg = std::sin(-true_yaw_gimbal);

  auto addWorldPt = [&](float wx, float wy, float wz) {
    const float dx = wx - true_pos.x();
    const float dy = wy - true_pos.y();
    const float lx = cg * dx - sg * dy;
    const float ly = sg * dx + cg * dy;
    pts.emplace_back(lx, ly, wz - 0.20f);
  };

  // Cast 180 horizontal rays (2 deg step) at low wall band (z=0.14m) and lintel band (z=0.28m)
  for (int i = 0; i < 180; ++i) {
    const float ang = static_cast<float>(i) * (2.0f * static_cast<float>(M_PI) / 180.0f);
    const float ux = std::cos(ang), uy = std::sin(ang);
    bool hit_low = false;
    bool hit_lintel = false;

    for (float r = 0.35f; r <= 7.5f; r += 0.05f) {
      const float wx = true_pos.x() + ux * r;
      const float wy = true_pos.y() + uy * r;

      // Check dynamic enemies first (height 0.14m & 0.32m)
      bool hit_enemy = false;
      for (const auto& e : enemies) {
        if ((wx - e.x) * (wx - e.x) + (wy - e.y) * (wy - e.y) <= e.radius * e.radius) {
          addWorldPt(wx, wy, 0.14f);
          addWorldPt(wx, wy, 0.32f);
          hit_enemy = true;
          break;
        }
      }
      if (hit_enemy) { hit_low = true; hit_lintel = true; break; }

      const TerrainLabel lab = true_terrain.labelAt(wx, wy);
      if (!hit_low && (lab == TERRAIN_OBSTACLE || lab == TERRAIN_UNKNOWN)) {
        addWorldPt(wx, wy, 0.14f);
        addWorldPt(wx, wy, 0.35f);
        hit_low = true;
        hit_lintel = true;
        break;
      }
      if (!hit_lintel && lab == TERRAIN_TUNNEL) {
        // Tunnel lintel at 0.25-0.30m (disappears when ducked z_max=0.21m!)
        addWorldPt(wx, wy, 0.27f);
        hit_lintel = true;
      }
    }
    // High stadium ceiling point for Gate B open-above confirmation when NOT directly under tunnel
    if (true_terrain.labelAt(true_pos.x() + ux * 0.45f, true_pos.y() + uy * 0.45f) != TERRAIN_TUNNEL) {
      addWorldPt(true_pos.x() + ux * 0.45f, true_pos.y() + uy * 0.45f, 4.0f);
    }
  }
  return pts;
}

bool runScenario(const ScenarioSpec& sc, const std::string& terrain_bin, const std::string& out_dir) {
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 12.0f;
  cfg.arena_width_m = 8.0f;
  cfg.costmap.arena_length_m = 12.0f;
  cfg.costmap.arena_width_m = 8.0f;
  cfg.require_fold_feedback = true;

  ScenarioSpec eff_sc = sc;
  TerrainGrid true_terrain;
  if (sc.synthetic_tunnel_test) {
    // 12x8m arena with horizontal wall at x=5.5..6.3 containing a single 0.80m wide tunnel at y=3.6..4.4!
    eng.configure(cfg);
    true_terrain.createSynthetic(240, 160, 0.05f, 0.0f, 0.0f);
    true_terrain.setRect(0, 0, 12, 0.1, TERRAIN_OBSTACLE);
    true_terrain.setRect(0, 7.9, 12, 8, TERRAIN_OBSTACLE);
    true_terrain.setRect(0, 0, 0.1, 8, TERRAIN_OBSTACLE);
    true_terrain.setRect(11.9, 0, 12, 8, TERRAIN_OBSTACLE);
    true_terrain.setRect(5.5f, 0.1f, 6.3f, 3.60f, TERRAIN_OBSTACLE);
    true_terrain.setRect(5.5f, 4.40f, 6.3f, 7.9f, TERRAIN_OBSTACLE);
    true_terrain.setRect(5.5f, 3.60f, 6.3f, 4.40f, TERRAIN_TUNNEL, 0.0f, 0.25f, 0.0f);
    true_terrain.rebuildTunnelTrigger(cfg.tunnel_trigger_margin_m);
    true_terrain.rebuildTunnelDuck(cfg.tunnel_duck_margin_m);
    eng.terrain() = true_terrain;
  } else if (sc.synthetic_slope_test) {
    eng.configure(cfg);
    true_terrain.createSynthetic(240, 160, 0.05f, 0.0f, 0.0f);
    true_terrain.setRect(4.0f, 2.0f, 7.0f, 6.0f, TERRAIN_SLOPE, 0.15f, 1e6f, 0.0f);
    eng.terrain() = true_terrain;
  } else if (sc.synthetic_start_buried) {
    eng.configure(cfg);
    true_terrain.createSynthetic(240, 160, 0.05f, 0.0f, 0.0f);
    true_terrain.setRect(0.8f, 3.0f, 2.6f, 5.0f, TERRAIN_OBSTACLE);
    eng.terrain() = true_terrain;
  } else {
    std::string err;
    if (!true_terrain.loadBin(terrain_bin, &err) || !eng.loadTerrainBin(terrain_bin, &err)) {
      std::cerr << "[" << sc.name << "] failed loading terrain.bin: " << err << "\n";
      return false;
    }
    const float span_x = true_terrain.width() * true_terrain.resolution();
    const float span_y = true_terrain.height() * true_terrain.resolution();
    if (span_x < 10.5f && span_y > 10.5f) {
      // New 3v3 RMUL frame: X in [0, 8], Y in [0, 12] (x_new = 8 - y_old, y_new = x_old)
      cfg.arena_length_m = 8.0f;
      cfg.arena_width_m = 12.0f;
      cfg.costmap.arena_length_m = 8.0f;
      cfg.costmap.arena_width_m = 12.0f;
      auto mapPt = [](const Eigen::Vector2f& p) { return Eigen::Vector2f(8.0f - p.y(), p.x()); };
      auto mapVec = [](const Eigen::Vector2f& v) { return Eigen::Vector2f(-v.y(), v.x()); };
      eff_sc.start = mapPt(sc.start);
      eff_sc.goal = mapPt(sc.goal);
      eff_sc.start_yaw_base = sc.start_yaw_base + static_cast<float>(M_PI * 0.5);
      eff_sc.drift_xy = mapVec(sc.drift_xy);
      eff_sc.bump_delta = mapVec(sc.bump_delta);
      for (auto& e : eff_sc.enemies) {
        const float nx = 8.0f - e.y;
        const float ny = e.x;
        const float nvx = -e.vy;
        const float nvy = e.vx;
        e.x = nx; e.y = ny; e.vx = nvx; e.vy = nvy;
      }
    }
    eng.configure(cfg);
  }

  std::filesystem::create_directories(out_dir);
  std::ofstream log(std::filesystem::path(out_dir) / (eff_sc.name + ".jsonl"));
  log << std::fixed << std::setprecision(4);

  Eigen::Vector2f true_pos = eff_sc.start;
  Eigen::Vector2f true_vel(0.f, 0.f);
  float true_yaw_base = eff_sc.start_yaw_base;
  float true_yaw_gimbal = 0.0f;
  float spin_rate = 12.56f;  // 120 RPM free spin
  float sim_fold_progress = 0.0f;
  uint8_t sim_fold_state = FOLD_UNFOLDED;
  auto enemies = eff_sc.enemies;
  bool bumped = false;
  bool reached = false;
  bool reacquired = false;
  bool ever_ducked = false;
  bool ever_slope_locked = false;
  bool ever_rerouted = false;
  double max_mppi_ms = 0.0;
  float min_wall_clear = 10.0f;
  const float dt = 0.02f;  // 50Hz

  for (double t = 0.0; t <= eff_sc.max_time_s; t += dt) {
    // Move dynamic enemies
    for (auto& e : enemies) {
      e.x += e.vx * dt;
      e.y += e.vy * dt;
    }

    // Apply external bump test after arriving
    if (eff_sc.bump_time_s > 0.0f && !bumped && (reached || t >= eff_sc.bump_time_s)) {
      true_pos += eff_sc.bump_delta;
      bumped = true;
    }

    // Estimated pose includes injected SLAM drift!
    const Eigen::Vector2f est_pos = true_pos + eff_sc.drift_xy;
    const float est_yaw_gimbal = true_yaw_gimbal + eff_sc.drift_yaw;
    const float yaw_enc = std::atan2(std::sin(true_yaw_gimbal - true_yaw_base),
                                     std::cos(true_yaw_gimbal - true_yaw_base));

    NavStepInput in;
    in.now_s = t;
    in.T_odom_gimbal = Eigen::Isometry3d::Identity();
    in.T_odom_gimbal.linear() = Eigen::AngleAxisd(est_yaw_gimbal, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    in.T_odom_gimbal.translation() = Eigen::Vector3d(est_pos.x(), est_pos.y(), 0.20);
    in.vel_map = true_vel;
    in.yaw_enc_rad = yaw_enc;
    in.spin_rate_radps = spin_rate;
    in.has_goal = true;
    in.goal_xy = eff_sc.goal;
    in.has_fold_state = true;
    in.fold_state = sim_fold_state;
    in.cloud_in_gimbal = simulateScan(true_pos, true_yaw_gimbal, true_terrain, enemies);

    const NavStepOutput out = eng.step(in);
    max_mppi_ms = std::max(max_mppi_ms, out.mppi_ms);
    if (out.is_through_hole) ever_ducked = true;
    if (out.yaw_mode == YAW_NAV_WR) ever_slope_locked = true;
    if (out.plan.rerouted_around_block) ever_rerouted = true;

    // Simulate MCU sequential fold handshake (0.5s fold/unfold transition)
    constexpr float kSimFoldDurationS = 0.50f;
    if (out.yaw_mode == YAW_TUNNEL_DUCK) {
      sim_fold_progress = std::min(1.0f, sim_fold_progress + dt / kSimFoldDurationS);
      sim_fold_state = (sim_fold_progress >= 1.0f) ? FOLD_FOLDED : FOLD_FOLDING;
    } else {
      sim_fold_progress = std::max(0.0f, sim_fold_progress - dt / kSimFoldDurationS);
      sim_fold_state = (sim_fold_progress <= 0.0f) ? FOLD_UNFOLDED : FOLD_UNFOLDING;
    }

    // Simulate STM32 1kHz local rotation (gimbal_nav -> world via true_yaw_gimbal) + first-order chassis lag
    const float cg = std::cos(true_yaw_gimbal), sg = std::sin(true_yaw_gimbal);
    const Eigen::Vector2f cmd_world(cg * out.vx_gimbal - sg * out.vy_gimbal,
                                    sg * out.vx_gimbal + cg * out.vy_gimbal);
    const float alpha = dt / (0.08f + dt);
    true_vel = (1.0f - alpha) * true_vel + alpha * cmd_world;

    if (out.yaw_mode == YAW_FREE_SPIN) {
      spin_rate = 12.56f;
    } else {
      spin_rate = 0.5f * spin_rate + 0.5f * out.wr_radps;
    }
    true_yaw_base = std::atan2(std::sin(true_yaw_base + spin_rate * dt),
                               std::cos(true_yaw_base + spin_rate * dt));

    // Advance true position (gentle sliding collision against true walls when not buried start)
    const Eigen::Vector2f next_pos = true_pos + true_vel * dt;
    if (eff_sc.synthetic_start_buried || true_terrain.labelAt(next_pos.x(), next_pos.y()) != TERRAIN_OBSTACLE) {
      true_pos = next_pos;
    } else {
      true_vel *= 0.2f;
    }

    const float d_goal = (true_pos - eff_sc.goal).norm();
    const float d_est_goal = (est_pos - eff_sc.goal).norm();
    if (d_est_goal <= 0.25f) {
      if (!bumped) reached = true;
      else reacquired = true;
    }
    if (t > 0.5 && !eff_sc.synthetic_start_buried) {
      min_wall_clear = std::min(min_wall_clear, out.min_clearance_m);
    }

    if (static_cast<int>(std::round(t / dt)) % 2 == 0) {
      log << "{\"t\":" << t << ",\"x\":" << true_pos.x() << ",\"y\":" << true_pos.y()
          << ",\"est_x\":" << est_pos.x() << ",\"est_y\":" << est_pos.y()
          << ",\"yaw_b\":" << true_yaw_base << ",\"gx\":" << eff_sc.goal.x() << ",\"gy\":" << eff_sc.goal.y()
          << ",\"vx\":" << true_vel.x() << ",\"vy\":" << true_vel.y() << ",\"wr\":" << out.wr_radps
          << ",\"yaw_mode\":" << static_cast<int>(out.yaw_mode)
          << ",\"mode\":\"" << passageModeName(out.passage_mode) << "\""
          << ",\"state\":\"" << out.nav_state << "\""
          << ",\"plan\":\"" << out.plan.status << "\""
          << ",\"cl\":" << out.min_clearance_m << ",\"ms\":" << out.mppi_ms << ",\"d_goal\":" << d_goal << "}\n";
    }
  }

  const float final_d = (true_pos - eff_sc.goal).norm();
  bool pass = true;
  if (eff_sc.bump_time_s > 0.0f) pass = reached && reacquired && (final_d < 0.35f);
  else if (eff_sc.synthetic_tunnel_test) pass = ever_ducked && (true_pos.x() > 7.5f);
  else if (eff_sc.synthetic_slope_test) pass = ever_slope_locked && (final_d < 0.35f);
  else if (eff_sc.synthetic_start_buried) pass = (final_d < 0.40f);
  else pass = (final_d < 0.45f);

  std::cout << "[SIM] " << sc.name << ": " << (pass ? "PASS" : "FAIL")
            << " | final_dist=" << final_d << "m"
            << " | duck=" << ever_ducked << " slope_lock=" << ever_slope_locked
            << " reroute=" << ever_rerouted
            << " | max_mppi_ms=" << max_mppi_ms << "ms\n";
  return pass;
}

}  // namespace

int main(int argc, char** argv) {
  const std::string terrain_bin = (argc >= 2) ? argv[1] : "maps/cad_rmul/terrain.bin";
  const std::string out_dir = (argc >= 3) ? argv[2] : "tests/reports/phase2_sim";

  std::vector<ScenarioSpec> suite = {
      // 1. RMUL real arena cross-field roundtrip
      {"rmul_cross_field", {1.2f, 1.2f}, {10.5f, 6.8f}, 0.0f, 20.0f},
      // 2. Start buried inside obstacle -> automatic escape & reach goal
      {"start_buried_escape", {1.7f, 4.0f}, {7.5f, 4.0f}, 0.0f, 18.0f, {0, 0}, 0, -1, {0, 0}, {}, false, false, true},
      // 3. Goal reached -> bumped 0.55m away -> automatic reacquisition
      {"bump_reacquire", {1.2f, 1.5f}, {5.0f, 1.5f}, 0.0f, 16.0f, {0, 0}, 0, 5.0f, {-0.55f, 0.35f}},
      // 4. Enemy intentionally blocking main corridor -> automatic reroute
      {"enemy_block_reroute", {1.2f, 4.0f}, {10.5f, 4.0f}, 0.0f, 24.0f, {0, 0}, 0, -1, {0, 0},
       {{5.8f, 4.0f, 0.f, 0.f, 0.55f}, {5.8f, 3.0f, 0.f, 0.f, 0.55f}, {5.8f, 5.0f, 0.f, 0.f, 0.55f}}},
      // 5. 40cm SLAM drift + 8 deg yaw error through 0.80m x 0.25m narrow tunnel!
      {"drift40cm_tunnel", {2.2f, 4.0f}, {9.2f, 4.0f}, 0.42f, 22.0f, {0.32f, -0.24f}, 0.14f, -1, {0, 0}, {}, true},
      // 6. Slope climbing with explicit YAW_NAV_WR lock
      {"slope_climb_align", {1.5f, 4.0f}, {9.0f, 4.0f}, 0.52f, 18.0f, {0, 0}, 0, -1, {0, 0}, {}, false, true},
  };

  int passed = 0;
  for (const auto& sc : suite) {
    if (runScenario(sc, terrain_bin, out_dir)) ++passed;
  }
  std::cout << "\n=== Phase 2 Closed-Loop Summary: " << passed << "/" << suite.size() << " PASSED ===\n";
  return (passed == static_cast<int>(suite.size())) ? 0 : 1;
}
