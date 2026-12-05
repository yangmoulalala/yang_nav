#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <random>
#include <string>
#include <vector>

#include "sentry_nav_core/nav_engine.hpp"

using namespace sentry_nav_core;

namespace {

using Clock = std::chrono::steady_clock;

struct Stats {
  double avg_us = 0.0;
  double p95_us = 0.0;
  double p99_us = 0.0;
  double max_us = 0.0;
};

Stats computeStats(std::vector<double> samples_us) {
  Stats s;
  if (samples_us.empty()) return s;
  std::sort(samples_us.begin(), samples_us.end());
  s.avg_us = std::accumulate(samples_us.begin(), samples_us.end(), 0.0) / static_cast<double>(samples_us.size());
  s.p95_us = samples_us[static_cast<size_t>(0.95 * (samples_us.size() - 1))];
  s.p99_us = samples_us[static_cast<size_t>(0.99 * (samples_us.size() - 1))];
  s.max_us = samples_us.back();
  return s;
}

Eigen::Isometry3d pose2d(double x, double y, double yaw, double z = 0.20) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  T.translation() = Eigen::Vector3d(x, y, z);
  return T;
}

TerrainGrid buildSyntheticRmuc28x15() {
  TerrainGrid tg;
  tg.createSynthetic(560, 300, 0.05f, 0.0f, 0.0f);
  // Outer walls
  tg.setRect(0, 0, 28, 0.15f, TERRAIN_OBSTACLE);
  tg.setRect(0, 14.85f, 28, 15.0f, TERRAIN_OBSTACLE);
  tg.setRect(0, 0, 0.15f, 15.0f, TERRAIN_OBSTACLE);
  tg.setRect(27.85f, 0, 28.0f, 15.0f, TERRAIN_OBSTACLE);
  // Symmetric RMUC-style central highlands, pillars, bunkers, corridors & tunnels
  tg.setRect(11.0f, 5.2f, 17.0f, 9.8f, TERRAIN_OBSTACLE);
  tg.setRect(6.0f, 2.5f, 7.6f, 6.2f, TERRAIN_OBSTACLE);
  tg.setRect(20.4f, 8.8f, 22.0f, 12.5f, TERRAIN_OBSTACLE);
  tg.setRect(6.5f, 9.5f, 9.5f, 11.2f, TERRAIN_OBSTACLE);
  tg.setRect(18.5f, 3.8f, 21.5f, 5.5f, TERRAIN_OBSTACLE);
  tg.setRect(13.2f, 0.15f, 14.8f, 3.3f, TERRAIN_OBSTACLE);
  tg.setRect(13.2f, 11.7f, 14.8f, 14.85f, TERRAIN_OBSTACLE);
  // Narrow tunnels flanking central fortress
  tg.setRect(13.2f, 3.3f, 14.8f, 4.15f, TERRAIN_TUNNEL, 0.0f, 0.25f, 0.0f);
  tg.setRect(13.2f, 10.85f, 14.8f, 11.7f, TERRAIN_TUNNEL, 0.0f, 0.25f, 0.0f);
  tg.rebuildTunnelTrigger(1.0f);
  return tg;
}

struct PathQuality {
  double avg_len_m = 0.0;
  double avg_turn_deg = 0.0;
  double avg_max_turn_deg = 0.0;
  double avg_min_sd_m = 0.0;
  int min_sd_violations = 0;
  Stats latency;
};

PathQuality benchPlannerConfig(const std::string& label,
                               const TerrainGrid& tg,
                               const LocalCostmap& cm,
                               const std::vector<std::pair<Eigen::Vector2f, Eigen::Vector2f>>& pairs,
                               const PlannerConfig& pcfg) {
  AlwaysPlanAStar planner;
  planner.configure(pcfg);

  std::vector<double> times_us;
  times_us.reserve(pairs.size());
  double sum_len = 0.0, sum_turn = 0.0, sum_max_turn = 0.0, sum_min_sd = 0.0;
  int violations = 0;

  for (size_t i = 0; i < pairs.size(); ++i) {
    planner.resetRerouteState();
    const auto t0 = Clock::now();
    const PlanResult res = planner.plan(pairs[i].first, pairs[i].second, cm, static_cast<double>(i), &tg);
    const double us = std::chrono::duration<double, std::micro>(Clock::now() - t0).count();
    times_us.push_back(us);

    double len = 0.0, turn_rad = 0.0, max_turn_rad = 0.0;
    float min_sd = 10.0f;
    for (size_t k = 0; k < res.path.size(); ++k) {
      min_sd = std::min(min_sd, cm.signedDistance(res.path[k].x(), res.path[k].y()));
      if (k > 0) len += (res.path[k] - res.path[k - 1]).norm();
      if (k > 0 && k + 1 < res.path.size()) {
        const Eigen::Vector2f a = res.path[k] - res.path[k - 1];
        const Eigen::Vector2f b = res.path[k + 1] - res.path[k];
        if (a.norm() > 1e-4f && b.norm() > 1e-4f) {
          const double ang = std::acos(std::clamp(a.normalized().dot(b.normalized()), -1.0f, 1.0f));
          turn_rad += ang;
          max_turn_rad = std::max(max_turn_rad, ang);
        }
      }
    }
    if (min_sd < 0.0f) ++violations;
    sum_len += len;
    sum_turn += turn_rad * 180.0 / M_PI;
    sum_max_turn += max_turn_rad * 180.0 / M_PI;
    sum_min_sd += min_sd;
  }

  PathQuality q;
  const double inv_n = 1.0 / static_cast<double>(pairs.size());
  q.avg_len_m = sum_len * inv_n;
  q.avg_turn_deg = sum_turn * inv_n;
  q.avg_max_turn_deg = sum_max_turn * inv_n;
  q.avg_min_sd_m = sum_min_sd * inv_n;
  q.min_sd_violations = violations;
  q.latency = computeStats(times_us);

  std::cout << "  " << std::left << std::setw(34) << label
            << " | avg=" << std::setw(7) << std::fixed << std::setprecision(1) << q.latency.avg_us << "us"
            << " p99=" << std::setw(7) << q.latency.p99_us << "us"
            << " | len=" << std::setprecision(3) << q.avg_len_m << "m"
            << " | turn=" << std::setprecision(1) << std::setw(6) << q.avg_turn_deg << "deg"
            << " max_turn=" << std::setw(5) << q.avg_max_turn_deg << "deg"
            << " | min_sd=" << std::setprecision(3) << q.avg_min_sd_m << "m"
            << " coll=" << q.min_sd_violations << "\n";
  return q;
}

void benchCostmap50Hz(const std::string& arena_name, const TerrainGrid& tg, float len_m, float wid_m) {
  std::cout << "\n[2] LocalCostmap 50Hz Loop Ablation (" << arena_name
            << ", 250 ticks = 5s @ 50Hz with 10Hz LiDAR):\n";
  // Synthetic 180-point scan
  std::vector<Eigen::Vector3f> scan;
  scan.reserve(360);
  for (int i = 0; i < 180; ++i) {
    const float a = static_cast<float>(i) * (2.0f * static_cast<float>(M_PI) / 180.0f);
    scan.emplace_back(2.5f * std::cos(a), 2.5f * std::sin(a), 0.14f);
  }

  auto runMode = [&](const std::string& label, bool reuse_edt, bool cache_esdf) {
    LocalCostmap cm;
    CostmapConfig cfg;
    cfg.arena_length_m = len_m;
    cfg.arena_width_m = wid_m;
    cfg.reuse_edt_buffers = reuse_edt;
    cfg.cache_unchanged_esdf = cache_esdf;
    cm.configure(cfg);

    std::vector<double> times_us;
    times_us.reserve(250);
    int skipped = 0;
    for (int tick = 0; tick < 250; ++tick) {
      const double now_s = tick * 0.02;
      const bool new_cloud = (tick % 5 == 0);
      const auto T = pose2d(2.0 + 0.01 * tick, 3.0, 0.0);
      const auto t0 = Clock::now();
      cm.update(now_s, Eigen::Isometry3d::Identity(), T, 0.0,
                new_cloud ? scan : std::vector<Eigen::Vector3f>{},
                &tg, true, false, new_cloud);
      times_us.push_back(std::chrono::duration<double, std::micro>(Clock::now() - t0).count());
      if (cm.lastEdtSkipped()) ++skipped;
    }
    const Stats s = computeStats(times_us);
    std::cout << "  " << std::left << std::setw(34) << label
              << " | avg=" << std::setw(7) << std::fixed << std::setprecision(1) << s.avg_us << "us"
              << " p99=" << std::setw(7) << s.p99_us << "us"
              << " max=" << std::setw(7) << s.max_us << "us"
              << " | edt_skipped=" << skipped << "/250\n";
  };

  runMode("Baseline (alloc + always EDT)", false, false);
  runMode("+ EDT scratch buffer reuse", true, false);
  runMode("+ Unchanged-occ ESDF cache", true, true);
}

struct ClosedLoopMetrics {
  bool reached = false;
  double arrive_s = 20.0;
  double jerk_rms = 0.0;
  float min_clear = 10.0f;
  float tunnel_lat_rms = 0.0f;
  double avg_mppi_ms = 0.0;
  double max_mppi_ms = 0.0;
  float final_dist = 0.0f;
};

ClosedLoopMetrics runClosedLoopCase(const TerrainGrid& true_terrain,
                                    Eigen::Vector2f start,
                                    Eigen::Vector2f goal,
                                    Eigen::Vector2f init_vel,
                                    float max_time_s,
                                    const NavEngineConfig& cfg,
                                    bool check_tunnel_lat = false) {
  NavEngine eng;
  eng.configure(cfg);
  eng.terrain() = true_terrain;

  Eigen::Vector2f pos = start;
  Eigen::Vector2f vel = init_vel;
  Eigen::Vector2f prev_acc = Eigen::Vector2f::Zero();
  Eigen::Vector2f prev_vel = init_vel;
  float yaw_base = 0.35f;
  float spin_rate = 12.56f;
  const float dt = 0.02f;

  ClosedLoopMetrics m;
  double sum_jerk2 = 0.0;
  int jerk_cnt = 0;
  double sum_lat2 = 0.0;
  int lat_cnt = 0;
  double sum_mppi = 0.0;
  int mppi_cnt = 0;

  for (int step = 0; step <= static_cast<int>(max_time_s / dt); ++step) {
    const double t = step * dt;
    NavStepInput in;
    in.now_s = t;
    in.T_odom_gimbal = pose2d(pos.x(), pos.y(), 0.0, 0.20);
    in.vel_map = vel;
    in.yaw_enc_rad = std::atan2(std::sin(-yaw_base), std::cos(-yaw_base));
    in.spin_rate_radps = spin_rate;
    in.has_goal = true;
    in.goal_xy = goal;
    in.has_new_cloud = (step % 5 == 0);

    const NavStepOutput out = eng.step(in);
    if (out.nav_state == "NAVIGATING") {
      sum_mppi += out.mppi_ms;
      m.max_mppi_ms = std::max(m.max_mppi_ms, out.mppi_ms);
      ++mppi_cnt;
    }

    const Eigen::Vector2f cmd(out.vx_gimbal, out.vy_gimbal);
    const float alpha = dt / (0.08f + dt);
    vel = (1.0f - alpha) * vel + alpha * cmd;
    if (out.yaw_mode == YAW_FREE_SPIN) spin_rate = 12.56f;
    else spin_rate = 0.5f * spin_rate + 0.5f * out.wr_radps;
    yaw_base = std::atan2(std::sin(yaw_base + spin_rate * dt), std::cos(yaw_base + spin_rate * dt));

    const Eigen::Vector2f next_pos = pos + vel * dt;
    if (true_terrain.labelAt(next_pos.x(), next_pos.y()) != TERRAIN_OBSTACLE) {
      pos = next_pos;
    } else {
      vel *= 0.2f;
    }

    const Eigen::Vector2f acc = (vel - prev_vel) / dt;
    if (step >= 2) {
      const Eigen::Vector2f jerk = (acc - prev_acc) / dt;
      sum_jerk2 += jerk.squaredNorm();
      ++jerk_cnt;
    }
    prev_vel = vel;
    prev_acc = acc;

    if (t > 0.4) m.min_clear = std::min(m.min_clear, out.min_clearance_m);
    if (check_tunnel_lat && pos.x() >= 5.3f && pos.x() <= 6.5f) {
      const float dy = pos.y() - 4.0f;
      sum_lat2 += dy * dy;
      ++lat_cnt;
    }

    if (!m.reached && (pos - goal).norm() <= 0.20f) {
      m.reached = true;
      m.arrive_s = t;
      break;
    }
  }
  m.final_dist = (pos - goal).norm();
  m.jerk_rms = (jerk_cnt > 0) ? std::sqrt(sum_jerk2 / jerk_cnt) : 0.0;
  m.tunnel_lat_rms = (lat_cnt > 0) ? static_cast<float>(std::sqrt(sum_lat2 / lat_cnt)) : 0.0f;
  m.avg_mppi_ms = (mppi_cnt > 0) ? (sum_mppi / mppi_cnt) : 0.0;
  return m;
}

void benchTacticalBitMask() {
  std::cout << "\n[4] TacticalBitMask 64-bit Multi-Layer Benchmark (RMUC 560x300):\n";
  TacticalBitMask mask;
  mask.configure(560, 300, 0.05f, 0.0f, 0.0f);

  std::vector<Eigen::Vector2f> poly = {{10.0f, 5.0f}, {12.5f, 5.0f}, {12.5f, 7.5f}, {10.0f, 7.5f}};
  const auto t0 = Clock::now();
  for (int i = 0; i < 100; ++i) {
    mask.setPolygonLayer("zone_" + std::to_string(i % 70), poly, 1.0, 2.0, 50.0f);
  }
  const double poly_us = std::chrono::duration<double, std::micro>(Clock::now() - t0).count() / 100.0;

  const auto t1 = Clock::now();
  volatile float sink = 0.0f;
  for (int r = 0; r < 300; ++r) {
    for (int c = 0; c < 560; ++c) {
      sink += mask.cellSoftCost(c, r);
    }
  }
  const double scan_us = std::chrono::duration<double, std::micro>(Clock::now() - t1).count();
  (void)sink;

  const auto t2 = Clock::now();
  const int exp_cnt = mask.expireLayers(5.0);
  const double exp_us = std::chrono::duration<double, std::micro>(Clock::now() - t2).count();

  std::cout << "  70-layer auto-extended capacity=" << mask.capacity()
            << " | setPolygon avg=" << std::fixed << std::setprecision(1) << poly_us << "us"
            << " | full 168k-cell lookup=" << scan_us << "us (" << std::setprecision(2)
            << (scan_us * 1000.0 / (560.0 * 300.0)) << "ns/cell)"
            << " | expire " << exp_cnt << " layers=" << std::setprecision(1) << exp_us << "us\n";
}

}  // namespace

int main(int argc, char** argv) {
  const std::string terrain_bin =
      (argc >= 2) ? argv[1] : "maps/rmul/RMUL2027_3V3_V1.0.0_terrain/terrain.bin";

  std::cout << "====================================================================\n";
  std::cout << " yang_nav v2 <- tdt-nav-kit Ablation Benchmark\n";
  std::cout << "====================================================================\n";

  // Load real RMUL 12x8m + build RMUC 28x15m
  TerrainGrid rmul_tg;
  std::string err;
  if (!rmul_tg.loadBin(terrain_bin, &err)) {
    std::cerr << "Failed loading " << terrain_bin << ": " << err << "\n";
    return 1;
  }
  TerrainGrid rmuc_tg = buildSyntheticRmuc28x15();

  auto runPlannerSuite = [&](const std::string& name, const TerrainGrid& tg, float len_m, float wid_m, int n_pairs) {
    LocalCostmap cm;
    CostmapConfig ccfg;
    ccfg.arena_length_m = len_m;
    ccfg.arena_width_m = wid_m;
    cm.configure(ccfg);
    cm.update(0.0, Eigen::Isometry3d::Identity(), pose2d(1.5, 1.5, 0.0), 0.0, {}, &tg, true, false);

    std::mt19937 rng(20261202u);
    std::uniform_real_distribution<float> ux(0.8f, len_m - 0.8f);
    std::uniform_real_distribution<float> uy(0.8f, wid_m - 0.8f);
    std::vector<std::pair<Eigen::Vector2f, Eigen::Vector2f>> pairs;
    pairs.reserve(n_pairs);
    while (static_cast<int>(pairs.size()) < n_pairs) {
      Eigen::Vector2f a(ux(rng), uy(rng));
      Eigen::Vector2f b(ux(rng), uy(rng));
      if ((a - b).norm() < 3.5f) continue;
      if (cm.signedDistance(a.x(), a.y()) < 0.45f || cm.signedDistance(b.x(), b.y()) < 0.45f) continue;
      pairs.emplace_back(a, b);
    }

    std::cout << "\n[1] Planner Ablation on " << name << " (" << n_pairs << " random start/goal pairs):\n";

    PlannerConfig base;
    base.reuse_search_buffers = false;
    base.enable_dp_hypot_simplify = false;
    base.enable_curve_smooth = false;
    benchPlannerConfig("0. Baseline (alloc + Laplacian)", tg, cm, pairs, base);

    PlannerConfig c1 = base;
    c1.reuse_search_buffers = true;
    benchPlannerConfig("1. + Stamped buffer reuse", tg, cm, pairs, c1);

    PlannerConfig c2 = c1;
    c2.enable_dp_hypot_simplify = true;
    benchPlannerConfig("2. + ESDF DP + Hypot shortcut", tg, cm, pairs, c2);

    PlannerConfig c3 = c2;
    c3.enable_curve_smooth = true;
    benchPlannerConfig("3. + ESDF Convex Curve Smooth", tg, cm, pairs, c3);
  };

  const float rmul_len = rmul_tg.width() * rmul_tg.resolution();
  const float rmul_wid = rmul_tg.height() * rmul_tg.resolution();
  runPlannerSuite("RMUL (real terrain.bin)", rmul_tg, rmul_len, rmul_wid, 400);
  runPlannerSuite("RMUC 28x15m (560x300 arena)", rmuc_tg, 28.0f, 15.0f, 300);

  benchCostmap50Hz("RMUL (real terrain.bin)", rmul_tg, rmul_len, rmul_wid);
  benchCostmap50Hz("RMUC 28x15m", rmuc_tg, 28.0f, 15.0f);

  // [3] Closed-loop 50Hz Ablation:
  // Case A: RMUL cross-field slalom with sharp corners
  // Case B: High-speed U-turn / 90-deg corner entry (tests Cubic Shot seed!)
  // Case C: Oblique tunnel entry (start off-axis y=1.5 -> tunnel at y=4.0 -> goal at x=9.5, y=4.0)
  std::cout << "\n[3] Closed-Loop 50Hz Navigation Ablation:\n";

  TerrainGrid tunnel_tg;
  tunnel_tg.createSynthetic(240, 160, 0.05f, 0.0f, 0.0f);
  tunnel_tg.setRect(0, 0, 12, 0.1f, TERRAIN_OBSTACLE);
  tunnel_tg.setRect(0, 7.9f, 12, 8.0f, TERRAIN_OBSTACLE);
  tunnel_tg.setRect(0, 0, 0.1f, 8.0f, TERRAIN_OBSTACLE);
  tunnel_tg.setRect(11.9f, 0, 12.0f, 8.0f, TERRAIN_OBSTACLE);
  tunnel_tg.setRect(5.5f, 0.1f, 6.3f, 3.60f, TERRAIN_OBSTACLE);
  tunnel_tg.setRect(5.5f, 4.40f, 6.3f, 7.9f, TERRAIN_OBSTACLE);
  tunnel_tg.setRect(5.5f, 3.60f, 6.3f, 4.40f, TERRAIN_TUNNEL, 0.0f, 0.25f, 0.0f);
  tunnel_tg.rebuildTunnelTrigger(1.0f);

  auto makeCfg = [](float len_m, float wid_m, bool dp_hypot, bool curve_smooth, bool cubic_shot, bool axis_vel) {
    NavEngineConfig cfg;
    cfg.arena_length_m = len_m;
    cfg.arena_width_m = wid_m;
    cfg.costmap.arena_length_m = len_m;
    cfg.costmap.arena_width_m = wid_m;
    cfg.planner.enable_dp_hypot_simplify = dp_hypot;
    cfg.planner.enable_curve_smooth = curve_smooth;
    cfg.mppi.enable_cubic_shot_seed = cubic_shot;
    cfg.mppi.weight_passage_axis_vel = axis_vel ? 1.8f : 0.0f;
    return cfg;
  };

  struct Variant {
    std::string name;
    NavEngineConfig rmul_cfg;
    NavEngineConfig tunnel_cfg;
  };
  std::vector<Variant> variants = {
      {"0. Baseline", makeCfg(rmul_len, rmul_wid, false, false, false, false), makeCfg(12.0f, 8.0f, false, false, false, false)},
      {"1. + ESDF DP+Hypot only", makeCfg(rmul_len, rmul_wid, true, false, false, false), makeCfg(12.0f, 8.0f, true, false, false, false)},
      {"2. + DP/Hypot + Convex", makeCfg(rmul_len, rmul_wid, true, true, false, false), makeCfg(12.0f, 8.0f, true, true, false, false)},
      {"3. + Cubic Shot Seed", makeCfg(rmul_len, rmul_wid, false, false, true, false), makeCfg(12.0f, 8.0f, false, false, true, false)},
      {"4. All Combined", makeCfg(rmul_len, rmul_wid, true, true, true, true), makeCfg(12.0f, 8.0f, true, true, true, true)},
  };

  const Eigen::Vector2f cross_goal = (rmul_len < rmul_wid) ? Eigen::Vector2f(6.6f, 10.5f) : Eigen::Vector2f(10.5f, 6.8f);
  std::cout << "  -- Case A: RMUL Cross-Field (1.2,1.2) -> (" << cross_goal.x() << "," << cross_goal.y() << ")\n";
  for (const auto& v : variants) {
    const auto r = runClosedLoopCase(rmul_tg, {1.2f, 1.2f}, cross_goal, {0.f, 0.f}, 18.0f, v.rmul_cfg);
    std::cout << "    " << std::left << std::setw(26) << v.name
              << " | reached=" << r.reached << " t=" << std::fixed << std::setprecision(2) << r.arrive_s << "s"
              << " | jerk_rms=" << std::setw(5) << r.jerk_rms
              << " | min_cl=" << std::setprecision(3) << r.min_clear << "m"
              << " | mppi=" << std::setprecision(2) << r.avg_mppi_ms << "/" << r.max_mppi_ms << "ms\n";
  }

  std::cout << "  -- Case B: High-Speed 90-deg Turn + Stop (init vel=(2.0,0) -> goal (1.25,6.75))\n";
  for (const auto& v : variants) {
    const auto r = runClosedLoopCase(rmul_tg, {1.25f, 1.25f}, {1.25f, 6.75f}, {2.0f, 0.0f}, 15.0f, v.rmul_cfg);
    std::cout << "    " << std::left << std::setw(26) << v.name
              << " | reached=" << r.reached << " t=" << std::fixed << std::setprecision(2) << r.arrive_s << "s"
              << " | jerk_rms=" << std::setw(5) << r.jerk_rms
              << " | min_cl=" << std::setprecision(3) << r.min_clear << "m"
              << " | mppi=" << std::setprecision(2) << r.avg_mppi_ms << "/" << r.max_mppi_ms << "ms\n";
  }

  std::cout << "  -- Case C: Oblique Narrow Tunnel Entry (2.0,1.5) -> tunnel(5.9,4.0) -> (9.5,4.0)\n";
  for (const auto& v : variants) {
    const auto r = runClosedLoopCase(tunnel_tg, {2.0f, 1.5f}, {9.5f, 4.0f}, {0.f, 0.f}, 20.0f, v.tunnel_cfg, true);
    std::cout << "    " << std::left << std::setw(26) << v.name
              << " | reached=" << r.reached << " t=" << std::fixed << std::setprecision(2) << r.arrive_s << "s"
              << " | jerk_rms=" << std::setw(5) << r.jerk_rms
              << " | tun_lat_rms=" << std::setprecision(3) << r.tunnel_lat_rms << "m"
              << " | min_cl=" << r.min_clear << "m\n";
  }

  benchTacticalBitMask();
  return 0;
}
