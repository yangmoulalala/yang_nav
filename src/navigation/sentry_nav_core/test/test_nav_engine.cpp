#include <filesystem>
#include <fstream>
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <vector>

#include "sentry_nav_core/nav_engine.hpp"

using namespace sentry_nav_core;

namespace {
Eigen::Isometry3d pose2d(double x, double y, double yaw, double z = 0.20) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  T.translation() = Eigen::Vector3d(x, y, z);
  return T;
}
}  // namespace

// Review Fix #06: Conservative 3x3 disk cover must NEVER miss a thin pillar placed between corners!
TEST(NavEngineTest, SweptSquare3x3DiskCoverCatchesThinPillarBetweenCorners) {
  LocalCostmap cm;
  CostmapConfig cfg;
  cfg.arena_length_m = 6.0f;
  cfg.arena_width_m = 6.0f;
  cfg.grid_resolution_m = 0.05f;
  cfg.chassis_width_m = 0.594f;
  cm.configure(cfg);

  TerrainGrid tg;
  tg.createSynthetic(120, 120, 0.05f, 0.0f, 0.0f);
  // Place thin pillar right at the C3 counterexample location: (3.0 + 0.29, 3.0 + 0.1485)
  tg.setRect(3.27f, 3.12f, 3.31f, 3.17f, TERRAIN_OBSTACLE);

  cm.update(0.0, Eigen::Isometry3d::Identity(), pose2d(3.0, 3.0, 0.0), 0.0, {}, &tg, true, false);
  const float cl = cm.sweptSquareClearance(3.0f, 3.0f, 0.0f, 0.0f);
  EXPECT_LE(cl, 0.0f) << "3x3 disk cover must detect pillar intruding into square edge!";
}

// Review Fix #19: High ray passing OVER a low box to hit a far high wall must NOT erase the low box!
TEST(NavEngineTest, RayClearing3DHeightCheckPreservesLowBoxUnderHighRay) {
  LocalCostmap cm;
  CostmapConfig cfg;
  cfg.arena_length_m = 8.0f;
  cfg.arena_width_m = 6.0f;
  cfg.grid_resolution_m = 0.05f;
  cm.configure(cfg);

  const Eigen::Isometry3d T_og = pose2d(1.0, 3.0, 0.0, 0.20);
  // Frame 1: Observe low box at x=2.5 (dx=1.5, z_rel=0.14m -> pg.z = -0.06)
  std::vector<Eigen::Vector3f> cloud1;
  for (int i = 0; i < 10; ++i) cloud1.emplace_back(1.5f, 0.0f, -0.06f);
  cm.update(1.0, Eigen::Isometry3d::Identity(), T_og, 0.0, cloud1, nullptr, false, false);

  int c = 0, r = 0;
  ASSERT_TRUE(cm.worldToCell(2.5f, 3.0f, c, r));
  EXPECT_TRUE(cm.isCellDynamicOccupied(c, r));

  // Frame 2: Ray hits high far wall at x=5.0 (dx=4.0, z_rel=1.5m -> pg.z=+1.3m), flying OVER the low box!
  std::vector<Eigen::Vector3f> cloud2;
  for (int i = 0; i < 10; ++i) cloud2.emplace_back(4.0f, 0.0f, 1.30f);
  cm.update(1.1, Eigen::Isometry3d::Identity(), T_og, 0.0, cloud2, nullptr, false, false);
  EXPECT_TRUE(cm.isCellDynamicOccupied(c, r)) << "High ray must NOT erase low foreground box!";
}

// Review Fix #20: True Signed ESDF has strictly negative distance & outward gradient inside obstacles!
TEST(NavEngineTest, DualSignedEdtProvidesOutwardGradientInsideObstacle) {
  LocalCostmap cm;
  CostmapConfig cfg;
  cfg.arena_length_m = 6.0f;
  cfg.arena_width_m = 6.0f;
  cm.configure(cfg);

  TerrainGrid tg;
  tg.createSynthetic(120, 120, 0.05f, 0.0f, 0.0f);
  tg.setRect(2.0f, 2.0f, 4.0f, 4.0f, TERRAIN_OBSTACLE);
  cm.update(0.0, Eigen::Isometry3d::Identity(), pose2d(1.0, 1.0, 0.0), 0.0, {}, &tg, true, false);

  // Point inside left side of block (2.4, 3.0): negative distance, gradient points LEFT (-X)!
  EXPECT_LT(cm.signedDistance(2.4f, 3.0f), -0.15f);
  const Eigen::Vector2f g = cm.signedGradient(2.4f, 3.0f);
  EXPECT_LT(g.x(), -0.5f);
}

// Review Fix #01: On slope, yaw_mode stays YAW_NAV_WR (1) even when wr == 0 (never re-enables spin!)
TEST(NavEngineTest, SlopeKeepsNavWrModeWhenAligned) {
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 10.0f;
  cfg.arena_width_m = 6.0f;
  cfg.costmap.arena_length_m = 10.0f;
  cfg.costmap.arena_width_m = 6.0f;
  eng.configure(cfg);
  eng.terrain().createSynthetic(200, 120, 0.05f, 0.0f, 0.0f);
  eng.terrain().setRect(3.0f, 1.5f, 6.0f, 4.5f, TERRAIN_SLOPE, 0.10f, 1e6f, 0.0f);

  NavStepInput in;
  in.now_s = 1.0;
  in.T_odom_gimbal = pose2d(4.0, 3.0, 0.0);
  in.yaw_enc_rad = 0.0f;  // Already perfectly aligned with slope axis!
  in.has_goal = true;
  in.goal_xy = Eigen::Vector2f(8.0f, 3.0f);

  const NavStepOutput out = eng.step(in);
  EXPECT_EQ(out.passage_mode, PassageMode::SLOPE_ALIGN);
  EXPECT_EQ(out.yaw_mode, YAW_NAV_WR);
  EXPECT_EQ(out.is_through_hole, 0);
}

// Start buried inside obstacle + bump-away goal reacquisition + Gate B overhead protection
TEST(NavEngineTest, StartInObstacleNeverAbortsAndBumpReacquiresGoal) {
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 10.0f;
  cfg.arena_width_m = 6.0f;
  cfg.costmap.arena_length_m = 10.0f;
  cfg.costmap.arena_width_m = 6.0f;
  eng.configure(cfg);
  eng.terrain().createSynthetic(200, 120, 0.05f, 0.0f, 0.0f);
  eng.terrain().setRect(0.5f, 2.0f, 2.5f, 4.0f, TERRAIN_OBSTACLE);

  // 1. Start buried deep inside obstacle at (1.8, 3.0) -> must output valid escape velocity!
  NavStepInput in;
  in.now_s = 1.0;
  in.T_odom_gimbal = pose2d(1.8, 3.0, 0.0);
  in.has_goal = true;
  in.goal_xy = Eigen::Vector2f(7.0f, 3.0f);
  const NavStepOutput esc = eng.step(in);
  EXPECT_EQ(esc.nav_state, "NAVIGATING");
  EXPECT_GT(std::hypot(esc.vx_gimbal, esc.vy_gimbal), 0.1f);

  // 2. Arrive at goal -> HOLDING_GOAL (zero translation)
  in.now_s = 2.0;
  in.T_odom_gimbal = pose2d(6.95, 3.0, 0.0);
  const NavStepOutput hold = eng.step(in);
  EXPECT_EQ(hold.nav_state, "HOLDING_GOAL");
  EXPECT_NEAR(hold.vx_gimbal, 0.0f, 1e-4f);

  // 3. Enemy bumps robot 0.5m away -> must immediately re-engage NAVIGATING back to goal!
  in.now_s = 2.1;
  in.T_odom_gimbal = pose2d(6.45, 3.0, 0.0);
  const NavStepOutput re = eng.step(in);
  EXPECT_EQ(re.nav_state, "NAVIGATING");
  EXPECT_GT(re.vx_gimbal, 0.02f);
  in.now_s = 2.14;
  in.vel_map = Eigen::Vector2f(re.vx_gimbal, re.vy_gimbal);
  const NavStepOutput re2 = eng.step(in);
  EXPECT_GT(re2.vx_gimbal, 0.08f);
}

// 4-step physics tunnel + optimistic exit policy (stands up once outside tunnel zone + hysteresis,
// never permanently trapped by self-chassis radar occlusion!)
TEST(NavEngineTest, TunnelDuckAndOptimisticExit) {
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 12.0f;
  cfg.arena_width_m = 8.0f;
  cfg.costmap.arena_length_m = 12.0f;
  cfg.costmap.arena_width_m = 8.0f;
  eng.configure(cfg);
  eng.terrain().createSynthetic(240, 160, 0.05f, 0.0f, 0.0f);
  eng.terrain().setRect(5.0f, 3.6f, 6.0f, 4.4f, TERRAIN_TUNNEL, 0.0f, 0.25f, 0.0f);
  eng.terrain().rebuildTunnelTrigger(1.0f);

  // Enter tunnel trigger -> must duck & pause match update (Gate A)
  NavStepInput in;
  in.now_s = 1.0;
  in.T_odom_gimbal = pose2d(4.4, 4.0, 0.0);
  in.has_goal = true;
  in.goal_xy = Eigen::Vector2f(9.0f, 4.0f);
  const NavStepOutput d1 = eng.step(in);
  EXPECT_EQ(d1.passage_mode, PassageMode::TUNNEL_DUCK);
  EXPECT_EQ(d1.yaw_mode, YAW_TUNNEL_DUCK);
  EXPECT_TRUE(d1.pause_match_update);

  // Still inside tunnel exit hysteresis (6.8, 4.0 -> within 1.0 + 0.65m of x=6.0) -> stays TUNNEL_DUCK!
  in.now_s = 2.0;
  in.T_odom_gimbal = pose2d(6.8, 4.0, 0.0, 0.20);
  const NavStepOutput d2 = eng.step(in);
  EXPECT_EQ(d2.passage_mode, PassageMode::TUNNEL_DUCK);

  // Completely outside tunnel trigger + hysteresis (8.2, 4.0): even with self-body occlusion points near turret,
  // optimistic stand-up cleanly restores FREE_CRUISE after short confirm hysteresis (~0.25s)!
  in.T_odom_gimbal = pose2d(8.2, 4.0, 0.0, 0.20);
  in.cloud_in_gimbal.clear();
  for (int i = 0; i < 15; ++i) in.cloud_in_gimbal.emplace_back(0.20f, -0.10f + 0.015f * i, 0.08f);  // self-body hits
  for (int step_i = 0; step_i < 20; ++step_i) {
    in.now_s = 3.0 + step_i * 0.02;
    eng.step(in);
  }
  const NavStepOutput d3 = eng.step(in);
  EXPECT_EQ(d3.passage_mode, PassageMode::FREE_CRUISE);
}

TEST(NavEngineTest, SmallerTunnelDuckZoneDoesNotFalseTriggerNearby) {
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 12.0f;
  cfg.arena_width_m = 8.0f;
  cfg.costmap.arena_length_m = 12.0f;
  cfg.costmap.arena_width_m = 8.0f;
  eng.configure(cfg);
  eng.terrain().createSynthetic(240, 160, 0.05f, 0.0f, 0.0f);
  eng.terrain().setRect(5.0f, 3.6f, 6.0f, 4.4f, TERRAIN_TUNNEL, 0.0f, 0.25f, 0.0f);
  eng.terrain().rebuildTunnelTrigger(1.0f);
  eng.terrain().rebuildTunnelDuck(cfg.tunnel_duck_margin_m);

  // 0.70m from tunnel mouth while heading away -> must NOT duck
  NavStepInput in;
  in.now_s = 1.0;
  in.T_odom_gimbal = pose2d(4.30, 4.0, 0.0);
  in.has_goal = true;
  in.goal_xy = Eigen::Vector2f(1.0f, 4.0f);
  const NavStepOutput far_out = eng.step(in);
  EXPECT_EQ(far_out.passage_mode, PassageMode::FREE_CRUISE);

  // 0.40m from tunnel mouth -> enters TUNNEL_DUCK
  in.now_s = 2.0;
  in.T_odom_gimbal = pose2d(4.60, 4.0, 0.0);
  const NavStepOutput near_in = eng.step(in);
  EXPECT_EQ(near_in.passage_mode, PassageMode::TUNNEL_DUCK);

  // 1.15m past tunnel exit (x=7.15 > 6.0 + 0.45 + 0.297 + 0.25 = 6.997) -> stands up cleanly
  in.T_odom_gimbal = pose2d(7.15, 4.0, 0.0);
  in.goal_xy = Eigen::Vector2f(10.0f, 4.0f);
  for (int i = 0; i < 20; ++i) {
    in.now_s = 3.0 + i * 0.02;
    eng.step(in);
  }
  const NavStepOutput exit_out = eng.step(in);
  EXPECT_EQ(exit_out.passage_mode, PassageMode::FREE_CRUISE);
}

// Isolated 1-point flying noise filter + negative ZLIO Z drift low-barricade detection
TEST(NavEngineTest, NoiseFilterRejectsIsolatedSpecksAndNegativeZDriftDetectsBarricade) {
  LocalCostmap cm;
  CostmapConfig cfg;
  cfg.arena_length_m = 12.0f;
  cfg.arena_width_m = 8.0f;
  cfg.gimbal_height_m = 0.05f;
  cm.configure(cfg);

  // 1. Single isolated flying speck (e.g. BB pellet / reflection) at (5.5, 4.0) must be filtered out!
  std::vector<Eigen::Vector3f> speck_cloud;
  speck_cloud.emplace_back(1.5f, 0.0f, 0.20f);
  cm.update(1.0, Eigen::Isometry3d::Identity(), pose2d(4.0, 4.0, 0.0, 0.05), 0.0, speck_cloud, nullptr, false, false);
  int bc = 0, br = 0;
  ASSERT_TRUE(cm.worldToCell(5.5f, 4.0f, bc, br));
  EXPECT_FALSE(cm.isCellDynamicOccupied(bc, br)) << "Isolated single flying speck should be filtered out!";

  // 2. Negative ZLIO Z drift (-0.20m -> gimbal z = -0.15m) with real barricade cluster (>=2 hits) MUST be detected!
  std::vector<Eigen::Vector3f> low_barricade;
  for (int i = 0; i < 10; ++i) low_barricade.emplace_back(1.5f, 0.0f, 0.11f);  // z_rel = 0.16m above drifted floor
  cm.update(4.0, Eigen::Isometry3d::Identity(), pose2d(4.0, 4.0, 0.0, -0.15), 0.0, low_barricade, nullptr, false, false);
  EXPECT_TRUE(cm.isCellDynamicOccupied(bc, br)) << "Negative ZLIO Z drift must NOT blind low barricade detection!";
}

// Borrowed from tdt-nav-kit Mask + setMaskMapTimed: 64-bit multi-layer soft tactical mask (>64 auto-extend + TTL)
TEST(NavEngineTest, TacticalBitMaskMultiLayerAutoExtendAndSoftRouting) {
  LocalCostmap cm;
  CostmapConfig cfg;
  cfg.arena_length_m = 10.0f;
  cfg.arena_width_m = 6.0f;
  cm.configure(cfg);

  TerrainGrid tg;
  tg.createSynthetic(200, 120, 0.05f, 0.0f, 0.0f);
  cm.update(0.0, Eigen::Isometry3d::Identity(), pose2d(1.0, 3.0, 0.0), 0.0, {}, &tg, true, false);

  // Add a timed polygon soft-avoidance zone across the center (x=4..6, y=2..4)
  std::vector<Eigen::Vector2f> poly = {{4.0f, 2.0f}, {6.0f, 2.0f}, {6.0f, 4.0f}, {4.0f, 4.0f}};
  ASSERT_TRUE(cm.setTacticalPolygon("fire_zone", poly, 0.0, 2.0, 60.0f));
  int mc = 0, mr = 0;
  ASSERT_TRUE(cm.worldToCell(5.0f, 3.0f, mc, mr));
  EXPECT_GT(cm.cellTraversalCost(mc, mr, false), 50.0f);

  // Planner must route around the soft tactical zone instead of going straight through (5.0, 3.0)
  AlwaysPlanAStar planner;
  const PlanResult res = planner.plan({1.5f, 3.0f}, {8.5f, 3.0f}, cm, 0.5, &tg);
  ASSERT_GE(res.path.size(), 2u);
  int inside_zone = 0;
  for (const auto& p : res.path) {
    if (p.x() > 4.2f && p.x() < 5.8f && p.y() > 2.2f && p.y() < 3.8f) ++inside_zone;
  }
  EXPECT_EQ(inside_zone, 0) << "A* should route around active soft tactical zone!";

  // Auto-extend beyond 64 layers (fixes tdt-nav-kit 64-layer cap bug)
  for (int i = 0; i < 66; ++i) {
    ASSERT_TRUE(cm.setTacticalCircle("slot_" + std::to_string(i), {1.0f, 1.0f}, 0.15f, 0.5, 1.0, 5.0f));
  }
  EXPECT_GE(cm.tacticalMask().capacity(), 128u);

  // After TTL expires, update() clears expired layers automatically
  cm.update(3.0, Eigen::Isometry3d::Identity(), pose2d(1.0, 3.0, 0.0), 0.0, {}, &tg, true, false, false);
  EXPECT_EQ(cm.tacticalMask().activeLayerCount(), 0u);
  EXPECT_LT(cm.cellTraversalCost(mc, mr, false), 5.0f);
}

// LocalCostmap EDT buffer reuse + unchanged-occupancy ESDF cache must be bit-identical to fresh EDT
TEST(NavEngineTest, LocalCostmapEdtReuseAndCacheMatchesUncachedBaseline) {
  TerrainGrid tg;
  tg.createSynthetic(200, 120, 0.05f, 0.0f, 0.0f);
  tg.setRect(3.0f, 1.0f, 4.0f, 3.5f, TERRAIN_OBSTACLE);
  tg.setRect(6.0f, 2.5f, 7.0f, 5.0f, TERRAIN_OBSTACLE);

  LocalCostmap cm_base, cm_opt;
  CostmapConfig base_cfg, opt_cfg;
  base_cfg.arena_length_m = opt_cfg.arena_length_m = 10.0f;
  base_cfg.arena_width_m = opt_cfg.arena_width_m = 6.0f;
  base_cfg.reuse_edt_buffers = false;
  base_cfg.cache_unchanged_esdf = false;
  opt_cfg.reuse_edt_buffers = true;
  opt_cfg.cache_unchanged_esdf = true;
  cm_base.configure(base_cfg);
  cm_opt.configure(opt_cfg);

  const auto T = pose2d(1.5, 3.0, 0.0);
  cm_base.update(1.0, Eigen::Isometry3d::Identity(), T, 0.0, {}, &tg, true, false, true);
  cm_opt.update(1.0, Eigen::Isometry3d::Identity(), T, 0.0, {}, &tg, true, false, true);
  EXPECT_FALSE(cm_opt.lastEdtSkipped());

  // Second tick with no new cloud -> occupancy unchanged -> EDT skipped and ESDF identical!
  cm_base.update(1.02, Eigen::Isometry3d::Identity(), T, 0.0, {}, &tg, true, false, false);
  cm_opt.update(1.02, Eigen::Isometry3d::Identity(), T, 0.0, {}, &tg, true, false, false);
  EXPECT_TRUE(cm_opt.lastEdtSkipped());
  ASSERT_EQ(cm_base.signedEsdf().size(), cm_opt.signedEsdf().size());
  for (size_t i = 0; i < cm_base.signedEsdf().size(); ++i) {
    EXPECT_FLOAT_EQ(cm_base.signedEsdf()[i], cm_opt.signedEsdf()[i]);
  }
}

// ESDF-safe DP+Hypot + Convex ESDF Curve Smoother must always produce smooth curves (zero polyline fallback)
TEST(NavEngineTest, PathSimplifyAndConvexSmoothReducesTurningAndPreservesClearance) {
  TerrainGrid tg;
  tg.createSynthetic(240, 160, 0.05f, 0.0f, 0.0f);
  tg.setRect(3.5f, 0.0f, 4.3f, 5.0f, TERRAIN_OBSTACLE);
  tg.setRect(7.5f, 3.0f, 8.3f, 8.0f, TERRAIN_OBSTACLE);

  LocalCostmap cm;
  CostmapConfig ccfg;
  ccfg.arena_length_m = 12.0f;
  ccfg.arena_width_m = 8.0f;
  cm.configure(ccfg);
  cm.update(0.0, Eigen::Isometry3d::Identity(), pose2d(1.2, 2.0, 0.0), 0.0, {}, &tg, true, false);

  AlwaysPlanAStar base_p, opt_p;
  PlannerConfig bcfg, ocfg;
  bcfg.enable_dp_hypot_simplify = false;
  bcfg.enable_curve_smooth = false;
  bcfg.reuse_search_buffers = false;
  base_p.configure(bcfg);
  opt_p.configure(ocfg);

  const auto r_base = base_p.plan({1.2f, 2.0f}, {10.5f, 6.0f}, cm, 1.0, &tg);
  const auto r_opt = opt_p.plan({1.2f, 2.0f}, {10.5f, 6.0f}, cm, 1.0, &tg);

  auto turnStats = [](const std::vector<Eigen::Vector2f>& path) {
    double sum = 0.0, mx = 0.0;
    for (size_t i = 1; i + 1 < path.size(); ++i) {
      Eigen::Vector2f a = path[i] - path[i - 1];
      Eigen::Vector2f b = path[i + 1] - path[i];
      if (a.norm() > 1e-4f && b.norm() > 1e-4f) {
        const float cos_t = std::clamp(a.normalized().dot(b.normalized()), -1.0f, 1.0f);
        const double ang = std::acos(cos_t);
        sum += ang;
        mx = std::max(mx, ang);
      }
    }
    return std::pair<double, double>{sum, mx * 180.0 / M_PI};
  };

  ASSERT_GE(r_opt.path.size(), 5u);
  const auto [sum_base, max_base_deg] = turnStats(r_base.path);
  const auto [sum_opt, max_opt_deg] = turnStats(r_opt.path);
  EXPECT_LT(sum_opt, sum_base)
      << "Smoothed path should have significantly less heading oscillation than raw A*!";
  EXPECT_LT(max_opt_deg, 16.0)
      << "Convex ESDF curve smoother must round every corner smoothly (no sharp polyline kinks)!";
  EXPECT_LT(max_opt_deg, max_base_deg);
  for (const auto& pt : r_opt.path) {
    EXPECT_GT(cm.signedDistance(pt.x(), pt.y()), 0.30f) << "Smoothed path must preserve safe ESDF clearance!";
  }
}

TEST(NavEngineTest, UnifiedObsZMaxDefaultsTo21cmAndSupportsLiveUpdate) {
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 8.0f;
  cfg.arena_width_m = 12.0f;
  cfg.costmap.arena_length_m = 8.0f;
  cfg.costmap.arena_width_m = 12.0f;
  cfg.costmap.gimbal_height_m = 0.05f;
  eng.configure(cfg);

  EXPECT_FLOAT_EQ(eng.obsZMax(), 0.21f);

  const Eigen::Isometry3d T_og = pose2d(2.0, 2.0, 0.0, 0.05);
  // 26cm tunnel lintel (pg.z = 0.21 -> z_rel = 0.26m) must be ignored even when NOT ducked!
  std::vector<Eigen::Vector3f> lintel_cloud;
  for (int i = 0; i < 8; ++i) lintel_cloud.emplace_back(1.5f, 0.0f, 0.21f);
  eng.costmap().update(1.0, Eigen::Isometry3d::Identity(), T_og, 0.0, lintel_cloud, nullptr, false, false);
  int c = 0, r = 0;
  ASSERT_TRUE(eng.costmap().worldToCell(3.5f, 2.0f, c, r));
  EXPECT_FALSE(eng.costmap().isCellDynamicOccupied(c, r));

  // Raising obs_z_max live to 0.45m immediately detects the 0.26m obstacle
  eng.setObsZMax(0.45f);
  EXPECT_FLOAT_EQ(eng.obsZMax(), 0.45f);
  eng.costmap().update(1.2, Eigen::Isometry3d::Identity(), T_og, 0.0, lintel_cloud, nullptr, false, false);
  EXPECT_TRUE(eng.costmap().isCellDynamicOccupied(c, r));

  // Lowering obs_z_max back to 0.21m immediately purges stale higher cells
  eng.setObsZMax(0.21f);
  eng.costmap().update(1.3, Eigen::Isometry3d::Identity(), T_og, 0.0, {}, nullptr, false, false, false);
  EXPECT_FALSE(eng.costmap().isCellDynamicOccupied(c, r));
}

// Goal inside static obstacle must NOT project to nearest free cell; must ram directly into goal until reached!
TEST(NavEngineTest, GoalInsideStaticObstacleRamsDirectlyUntilReached) {
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 10.0f;
  cfg.arena_width_m = 6.0f;
  cfg.costmap.arena_length_m = 10.0f;
  cfg.costmap.arena_width_m = 6.0f;
  eng.configure(cfg);
  eng.terrain().createSynthetic(200, 120, 0.05f, 0.0f, 0.0f);
  // Solid obstacle block covering x in [5.0, 7.0], y in [2.0, 4.0]
  eng.terrain().setRect(5.0f, 2.0f, 7.0f, 4.0f, TERRAIN_OBSTACLE);

  const Eigen::Vector2f raw_goal(5.6f, 3.0f);  // 0.6m deep inside the obstacle!
  NavStepInput in;
  in.has_goal = true;
  in.goal_xy = raw_goal;

  // 1. Stalled at the front face (4.7, 3.0) for > 2.0s (past stuck_check_window_s=1.5s):
  //    must NOT project goal, must NOT hold early, must NOT trigger ESCAPE_STUCK, and must keep pushing +X!
  in.T_odom_gimbal = pose2d(4.7, 3.0, 0.0);
  in.vel_map = Eigen::Vector2f::Zero();
  NavStepOutput last_out;
  for (int i = 0; i <= 110; ++i) {
    in.now_s = 1.0 + i * 0.02;
    last_out = eng.step(in);
    EXPECT_FALSE(last_out.plan.goal_projected);
    EXPECT_TRUE(last_out.plan.goal_in_obstacle);
    EXPECT_NEAR(last_out.plan.effective_goal.x(), raw_goal.x(), 1e-4f);
    EXPECT_NEAR(last_out.plan.effective_goal.y(), raw_goal.y(), 1e-4f);
    ASSERT_FALSE(last_out.plan.path.empty());
    EXPECT_NEAR(last_out.plan.path.back().x(), raw_goal.x(), 1e-3f);
    EXPECT_NEAR(last_out.plan.path.back().y(), raw_goal.y(), 1e-3f);
    EXPECT_EQ(last_out.nav_state, "NAVIGATING");
    EXPECT_GT(last_out.vx_gimbal, 0.25f) << "Must keep ramming +X into obstacle goal even when stalled!";
  }

  // 2. Closed-loop ramming integration from (4.2, 3.0) straight into (5.6, 3.0) -> must actually reach raw_goal!
  Eigen::Vector2f pos(4.2f, 3.0f);
  Eigen::Vector2f vel(0.0f, 0.0f);
  bool reached_goal = false;
  for (int i = 0; i < 200; ++i) {
    in.now_s = 4.0 + i * 0.02;
    in.T_odom_gimbal = pose2d(pos.x(), pos.y(), 0.0);
    in.vel_map = vel;
    const NavStepOutput out = eng.step(in);
    if (out.nav_state == "HOLDING_GOAL") {
      EXPECT_LE((pos - raw_goal).norm(), cfg.xy_goal_tolerance_m + 1e-3f);
      reached_goal = true;
      break;
    }
    vel = 0.7f * vel + 0.3f * Eigen::Vector2f(out.vx_gimbal, out.vy_gimbal);
    pos += vel * 0.02f;
  }
  EXPECT_TRUE(reached_goal) << "Robot must ram directly into occupied goal until reaching raw_goal! final_pos=("
                            << pos.x() << ", " << pos.y() << ")";
}

// Goal occupied by a dynamic obstacle (e.g. enemy robot) must also be rammed directly without projection!
TEST(NavEngineTest, GoalInsideDynamicObstacleRamsDirectly) {
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 10.0f;
  cfg.arena_width_m = 6.0f;
  cfg.costmap.arena_length_m = 10.0f;
  cfg.costmap.arena_width_m = 6.0f;
  cfg.costmap.gimbal_height_m = 0.05f;
  eng.configure(cfg);
  eng.terrain().createSynthetic(200, 120, 0.05f, 0.0f, 0.0f);

  const Eigen::Vector2f raw_goal(5.5f, 3.0f);
  NavStepInput in;
  in.T_odom_gimbal = pose2d(4.0, 3.0, 0.0, 0.05);
  in.has_goal = true;
  in.goal_xy = raw_goal;

  // Place dense dynamic obstacle cluster directly on top of raw_goal (5.5, 3.0) -> dx = 1.5m in gimbal frame
  for (int dx = -3; dx <= 3; ++dx) {
    for (int dy = -3; dy <= 3; ++dy) {
      in.cloud_in_gimbal.emplace_back(1.5f + dx * 0.05f, dy * 0.05f, 0.10f);
    }
  }
  // Two ticks to confirm dynamic obstacle
  in.now_s = 1.0;
  eng.step(in);
  in.now_s = 1.04;
  const NavStepOutput out = eng.step(in);

  EXPECT_FALSE(out.plan.goal_projected);
  EXPECT_TRUE(out.plan.goal_in_obstacle);
  EXPECT_NEAR(out.plan.effective_goal.x(), raw_goal.x(), 1e-4f);
  EXPECT_NEAR(out.plan.effective_goal.y(), raw_goal.y(), 1e-4f);
  EXPECT_EQ(out.nav_state, "NAVIGATING");
  EXPECT_GT(out.vx_gimbal, 0.15f);
}

// Centered-origin prior terrain (e.g. RMUC [-14, 14] x [-8, 8]) must cover ALL 4 quadrants in LocalCostmap!
TEST(NavEngineTest, CenteredOriginTerrainCoversAllFourQuadrants) {
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 12.0f;
  cfg.arena_width_m = 8.0f;
  cfg.costmap.arena_length_m = 12.0f;
  cfg.costmap.arena_width_m = 8.0f;
  eng.configure(cfg);

  // Origin at (-6, -4), spanning [-6, +6] x [-4, +4]
  eng.terrain().createSynthetic(240, 160, 0.05f, -6.0f, -4.0f);
  eng.terrain().setRect(-4.5f, -2.5f, -3.5f, -1.5f, TERRAIN_OBSTACLE);
  eng.terrain().setRect(3.5f, 1.5f, 4.5f, 2.5f, TERRAIN_OBSTACLE);

  NavStepInput in;
  in.now_s = 1.0;
  in.T_odom_gimbal = pose2d(-2.0, -2.0, 0.0);
  in.has_goal = true;
  in.goal_xy = Eigen::Vector2f(2.0f, 2.0f);
  const NavStepOutput out = eng.step(in);
  EXPECT_EQ(out.nav_state, "NAVIGATING");

  int c1 = 0, r1 = 0, c2 = 0, r2 = 0;
  ASSERT_TRUE(eng.costmap().worldToCell(-4.0f, -2.0f, c1, r1));
  ASSERT_TRUE(eng.costmap().worldToCell(4.0f, 2.0f, c2, r2));
  EXPECT_TRUE(eng.costmap().isCellOccupied(c1, r1, false)) << "Negative-quadrant static obstacle must be loaded!";
  EXPECT_TRUE(eng.costmap().isCellOccupied(c2, r2, false)) << "Positive-quadrant static obstacle must be loaded!";

  // In-place terrain origin shift with identical dimensions must invalidate static cache!
  eng.terrain().createSynthetic(240, 160, 0.05f, 0.0f, 0.0f);
  eng.terrain().setRect(1.5f, 1.5f, 2.5f, 2.5f, TERRAIN_OBSTACLE);
  in.now_s = 1.05;
  in.T_odom_gimbal = pose2d(4.0, 4.0, 0.0);
  eng.step(in);
  int cs = 0, rs = 0;
  ASSERT_TRUE(eng.costmap().worldToCell(2.0f, 2.0f, cs, rs));
  EXPECT_TRUE(eng.costmap().isCellOccupied(cs, rs, false)) << "Shifted-origin terrain must rebuild static cache!";
}

// No-prior / pure-mapping mode must also slide LocalCostmap into negative quadrants!
TEST(NavEngineTest, NoPriorModeSlidesIntoNegativeQuadrants) {
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.use_prior_terrain_map = false;
  cfg.arena_length_m = 8.0f;
  cfg.arena_width_m = 12.0f;
  cfg.costmap.arena_length_m = 8.0f;
  cfg.costmap.arena_width_m = 12.0f;
  cfg.costmap.gimbal_height_m = 0.05f;
  eng.configure(cfg);

  // Robot at (-8.0, -4.0), live dynamic obstacle 2m ahead at (-6.0, -4.0)
  std::vector<Eigen::Vector3f> cloud;
  for (int i = 0; i < 8; ++i) {
    cloud.emplace_back(2.0f, -0.05f + 0.015f * i, 0.12f);
  }
  NavStepInput in;
  in.now_s = 1.0;
  in.T_odom_gimbal = pose2d(-8.0, -4.0, 0.0);
  in.has_goal = true;
  in.goal_xy = Eigen::Vector2f(-4.0f, -4.0f);
  in.cloud_in_gimbal = cloud;
  in.has_new_cloud = true;
  const NavStepOutput out = eng.step(in);
  EXPECT_EQ(out.nav_state, "NAVIGATING");

  int rc = 0, rr = 0, oc = 0, orow = 0;
  ASSERT_TRUE(eng.costmap().worldToCell(-8.0f, -4.0f, rc, rr));
  ASSERT_TRUE(eng.costmap().worldToCell(-6.0f, -4.0f, oc, orow));
  EXPECT_TRUE(eng.costmap().isCellDynamicOccupied(oc, orow))
      << "No-prior LocalCostmap must track dynamic obstacles in negative quadrants!";
}

// Path-aware lookahead triggers SLOPE_ALIGN early on TERRAIN_SLOPE only (NOT steps/fly_slope/undulation),
// and chassis wr ramps smoothly past 1.0 rad/s (never choked at 0.4 rad/s by prev_w=0).
TEST(NavEngineTest, SlopeLookaheadAlignsOnlySlopeAndUnchokedChassisWr) {
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 12.0f;
  cfg.arena_width_m = 8.0f;
  cfg.costmap.arena_length_m = 12.0f;
  cfg.costmap.arena_width_m = 8.0f;
  eng.configure(cfg);
  eng.terrain().createSynthetic(240, 160, 0.05f, 0.0f, 0.0f);
  // Real slope at x in [5.0, 7.0], y in [2.5, 5.5] with axis 0 rad
  eng.terrain().setRect(5.0f, 2.5f, 7.0f, 5.5f, TERRAIN_SLOPE, 0.15f, 1e6f, 0.0f);
  // Steps / fly_slope / undulation placed elsewhere must stay FREE_CRUISE
  eng.terrain().setRect(1.0f, 0.5f, 2.5f, 1.8f, TERRAIN_STEP_L1, 0.08f, 1e6f, 0.0f);
  eng.terrain().setRect(3.0f, 0.5f, 4.5f, 1.8f, TERRAIN_FLY_SLOPE, 0.12f, 1e6f, 0.0f);
  eng.terrain().setRect(5.0f, 0.5f, 6.5f, 1.8f, TERRAIN_UNDULATION, 0.05f, 1e6f, 0.0f);

  // 1. Standing on STEP_L1 / FLY_SLOPE / UNDULATION -> must remain FREE_CRUISE (yaw_mode=0)
  for (float x : {1.75f, 3.75f, 5.75f}) {
    NavStepInput in;
    in.now_s = 0.5;
    in.T_odom_gimbal = pose2d(x, 1.15, 0.0);
    in.has_goal = true;
    in.goal_xy = Eigen::Vector2f(x + 0.5f, 1.15f);
    const NavStepOutput out = eng.step(in);
    EXPECT_EQ(out.passage_mode, PassageMode::FREE_CRUISE);
    EXPECT_EQ(out.yaw_mode, YAW_FREE_SPIN);
  }

  // 2. Approaching TERRAIN_SLOPE from 0.70m before slope foot (x=4.3, slope starts at x=5.0)
  //    with chassis misaligned by -38 deg (-0.663 rad), while turret sits at arbitrary +1.2 rad!
  float yaw_base = -0.663f;
  const float yaw_gimbal = 1.2f;
  float max_abs_wr = 0.0f;
  NavStepOutput last_out;
  for (int i = 0; i < 30; ++i) {
    NavStepInput in;
    in.now_s = 2.0 + i * 0.02;
    in.T_odom_gimbal = pose2d(4.3, 4.0, yaw_gimbal);
    in.yaw_enc_rad = yaw_gimbal - yaw_base;
    in.vel_map = Eigen::Vector2f(0.5f, 0.0f);
    in.has_goal = true;
    in.goal_xy = Eigen::Vector2f(8.5f, 4.0f);
    last_out = eng.step(in);
    EXPECT_EQ(last_out.passage_mode, PassageMode::SLOPE_ALIGN);
    EXPECT_EQ(last_out.yaw_mode, YAW_NAV_WR);
    max_abs_wr = std::max(max_abs_wr, std::abs(last_out.wr_radps));
    yaw_base += last_out.wr_radps * 0.02f;
  }
  EXPECT_GT(max_abs_wr, 1.0f) << "MPPI chassis wr must ramp freely past 0.4 rad/s (prev_w choke fixed)!";
  EXPECT_LT(std::abs(symmetricYawError90(0.0f, yaw_base)), 0.08f)
      << "Chassis should converge within ~4.5 deg of 90-deg slope symmetry in 0.6s!";
}

// Regression for RMUC log 20261207_210439:
// 1) Elevated TERRAIN_STEP_L1 at tunnel exit must receive 2.5D height compensation (never block tunnel as dyn_occ)
// 2) Flanking static OBS cliffs and forbidden zones must NEVER be erased by passing 3D LiDAR rays!
TEST(NavEngineTest, StepL1TunnelExitNotObstacleAndStaticObsCliffsNeverRayErased) {
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 12.0f;
  cfg.arena_width_m = 8.0f;
  cfg.costmap.arena_length_m = 12.0f;
  cfg.costmap.arena_width_m = 8.0f;
  cfg.costmap.gimbal_height_m = 0.05f;
  eng.configure(cfg);

  auto& tg = eng.terrain();
  tg.createSynthetic(240, 160, 0.05f, 0.0f, 0.0f);
  // Lower flat floor at z=0.18m (y >= 2.2)
  tg.setRect(0.0f, 2.2f, 12.0f, 8.0f, TERRAIN_FLAT, 0.18f, 1e6f, 0.0f);
  // Elevated STEP_L1 highland at z=0.357m (y <= 1.9)
  tg.setRect(0.0f, 0.0f, 12.0f, 1.9f, TERRAIN_STEP_L1, 0.357f, 1e6f, 0.0f);
  // Flanking vertical OBS cliffs separating lower floor from STEP_L1 highland
  tg.setRect(0.0f, 1.9f, 5.1f, 2.2f, TERRAIN_OBSTACLE, 0.18f, 1e6f, 0.0f);
  tg.setRect(5.9f, 1.9f, 12.0f, 2.2f, TERRAIN_OBSTACLE, 0.57f, 1e6f, 0.0f);
  // 0.80m ramp tunnel connecting lower floor to STEP_L1 highland
  tg.setRect(5.1f, 1.9f, 5.9f, 2.2f, TERRAIN_TUNNEL, 0.31f, 0.28f, static_cast<float>(M_PI));
  tg.rebuildTunnelTrigger(1.0f);

  // Robot stands on lower FLAT floor at (5.5, 2.9, z=0.23 -> local_floor_z=0.18),
  // scanning STEP_L1 ground at y=1.75 (z=0.357) AND firing rays over the flanking OBS cliffs at x=4.6 and x=6.4!
  NavStepInput in;
  in.now_s = 1.0;
  in.T_odom_gimbal = pose2d(5.5, 2.9, 0.0, 0.23);
  in.has_goal = true;
  in.goal_xy = Eigen::Vector2f(7.5f, 0.8f);
  for (float dx = -0.35f; dx <= 0.35f; dx += 0.05f) {
    // Tunnel exit STEP_L1 floor points (world y=1.75, world z=0.357 -> pg.z = 0.127)
    in.cloud_in_gimbal.emplace_back(dx, -1.15f, 0.127f);
    in.cloud_in_gimbal.emplace_back(dx, -1.10f, 0.127f);
  }
  // Rays flying beyond left & right OBS cliffs at y=2.05 (hitting far wall at y=0.5, z=0.357 -> pg.z=0.127)
  for (float dx = -1.4f; dx <= -0.6f; dx += 0.05f) {
    in.cloud_in_gimbal.emplace_back(dx, -2.4f, 0.127f);
  }
  for (float dx = 0.6f; dx <= 1.4f; dx += 0.05f) {
    in.cloud_in_gimbal.emplace_back(dx, -2.4f, 0.127f);
  }

  // Run 2 ticks so dynamic confirmation & passage mode settle
  eng.step(in);
  in.now_s = 1.04;
  const NavStepOutput out = eng.step(in);

  EXPECT_EQ(out.passage_mode, PassageMode::TUNNEL_DUCK);
  int c_exit = 0, r_exit = 0, c_left = 0, r_left = 0, c_right = 0, r_right = 0;
  ASSERT_TRUE(eng.costmap().worldToCell(5.5f, 1.75f, c_exit, r_exit));
  ASSERT_TRUE(eng.costmap().worldToCell(4.6f, 2.05f, c_left, r_left));
  ASSERT_TRUE(eng.costmap().worldToCell(6.4f, 2.05f, c_right, r_right));
  EXPECT_FALSE(eng.costmap().isCellDynamicOccupied(c_exit, r_exit))
      << "Elevated STEP_L1 tunnel exit floor must NOT be marked as dynamic obstacle!";
  EXPECT_TRUE(eng.costmap().isCellOccupied(c_left, r_left, false))
      << "Left vertical OBS cliff must NEVER be erased by passing LiDAR rays!";
  EXPECT_TRUE(eng.costmap().isCellOccupied(c_right, r_right, false))
      << "Right vertical OBS cliff must NEVER be erased by passing LiDAR rays!";

  // Planned global path must pass through the tunnel (x in [5.1, 5.9] when crossing y=2.05) and NEVER cross OBS!
  ASSERT_GE(out.plan.path.size(), 2u);
  int obs_crossings = 0;
  int tunnel_crossings = 0;
  for (const auto& pt : out.plan.path) {
    const TerrainLabel lab = tg.labelAt(pt.x(), pt.y());
    if (lab == TERRAIN_OBSTACLE) ++obs_crossings;
    if (lab == TERRAIN_TUNNEL) ++tunnel_crossings;
  }
  EXPECT_EQ(obs_crossings, 0) << "Global path must NEVER cut across static OBS cliffs!";
  EXPECT_GT(tunnel_crossings, 0) << "Global path must route cleanly through the open tunnel!";
}

// Regression test: composite slope + 0.80m narrow tunnel must punch through decisively at speed
// (never bog down at the tunnel entrance due to side-wall braking or short seed lookahead!)
TEST(NavEngineTest, CompositeSlopeTunnelMaintainsDecisiveSpeed) {
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 12.0f;
  cfg.arena_width_m = 8.0f;
  cfg.costmap.arena_length_m = 12.0f;
  cfg.costmap.arena_width_m = 8.0f;
  eng.configure(cfg);

  auto& tg = eng.terrain();
  tg.createSynthetic(240, 160, 0.05f, 0.0f, 0.0f);
  tg.setRect(0.0f, 0.0f, 12.0f, 8.0f, TERRAIN_FLAT, 0.18f, 1e6f, 0.0f);
  // Ramp approaching tunnel (y in [2.3, 2.7]) + 0.80m narrow tunnel (x in [5.1, 5.9], y in [1.9, 2.3])
  tg.setRect(4.5f, 2.3f, 6.5f, 2.7f, TERRAIN_SLOPE, 0.24f, 1e6f, static_cast<float>(M_PI));
  tg.setRect(0.0f, 1.9f, 5.1f, 2.3f, TERRAIN_OBSTACLE, 0.18f, 1e6f, 0.0f);
  tg.setRect(5.9f, 1.9f, 12.0f, 2.3f, TERRAIN_OBSTACLE, 0.57f, 1e6f, 0.0f);
  tg.setRect(5.1f, 1.9f, 5.9f, 2.3f, TERRAIN_TUNNEL, 0.32f, 0.28f, static_cast<float>(M_PI));
  tg.setRect(0.0f, 0.0f, 12.0f, 1.9f, TERRAIN_STEP_L1, 0.35f, 1e6f, 0.0f);
  tg.rebuildTunnelTrigger(1.0f);

  Eigen::Vector2f pos(5.5f, 4.4f);
  Eigen::Vector2f vel(0.0f, 0.0f);
  float yaw_base = static_cast<float>(M_PI);
  const Eigen::Vector2f goal(5.5f, 0.8f);
  const float dt = 0.02f;

  bool ever_ducked = false;
  bool ever_stuck = false;
  float min_passage_spd = 1e9f;
  float max_passage_spd = 0.0f;
  int passage_ticks = 0;

  for (int i = 0; i < 400; ++i) {
    NavStepInput in;
    in.now_s = 1.0 + i * dt;
    in.T_odom_gimbal = pose2d(pos.x(), pos.y(), yaw_base, 0.23);
    in.vel_map = vel;
    in.yaw_enc_rad = 0.0f;
    in.has_goal = true;
    in.goal_xy = goal;
    in.has_new_cloud = false;
    const NavStepOutput out = eng.step(in);
    if (out.passage_mode == PassageMode::TUNNEL_DUCK) ever_ducked = true;
    if (out.nav_state == "ESCAPE_STUCK") ever_stuck = true;

    const float cg = std::cos(yaw_base), sg = std::sin(yaw_base);
    const Eigen::Vector2f cmd_w(cg * out.vx_gimbal - sg * out.vy_gimbal,
                                sg * out.vx_gimbal + cg * out.vy_gimbal);
    const float alpha = dt / (0.06f + dt);
    vel = (1.0f - alpha) * vel + alpha * cmd_w;
    yaw_base = std::atan2(std::sin(yaw_base + out.wr_radps * dt), std::cos(yaw_base + out.wr_radps * dt));
    pos += vel * dt;

    if (pos.y() <= 2.75f && pos.y() >= 1.85f) {
      const float spd = vel.norm();
      min_passage_spd = std::min(min_passage_spd, spd);
      max_passage_spd = std::max(max_passage_spd, spd);
      ++passage_ticks;
    }
    if ((pos - goal).norm() < 0.20f) break;
  }

  EXPECT_TRUE(ever_ducked);
  EXPECT_FALSE(ever_stuck) << "Composite slope+tunnel should never stall into ESCAPE_STUCK!";
  EXPECT_LT((pos - goal).norm(), 0.25f) << "Robot must cleanly traverse composite slope+tunnel to goal!";
  EXPECT_GT(passage_ticks, 5);
  EXPECT_GT(min_passage_spd, 1.10f) << "Robot must maintain decisive speed (>=1.1 m/s) across slope+tunnel!";
  EXPECT_GT(max_passage_spd, 1.45f) << "Composite slope+tunnel should reach decisive climbing speed (>1.45 m/s)!";
}

// Real RMUC2027 regression: reproduces logs/20261207_212201 (8.84, 4.40) -> (11.91, 1.57) across (9.3, 2.7->1.9)
TEST(NavEngineTest, RmucCompositeSlopeTunnelPassesDecisivelyWithoutStalling) {
  const std::string terrain_bin = "maps/rmuc/RMUC2027_V1.0.0_terrain/terrain.bin";
  if (!std::filesystem::exists(terrain_bin)) {
    GTEST_SKIP() << "RMUC terrain.bin not present at " << terrain_bin;
  }
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 28.1f;
  cfg.arena_width_m = 16.1f;
  cfg.costmap.arena_length_m = 28.1f;
  cfg.costmap.arena_width_m = 16.1f;
  cfg.costmap.gimbal_height_m = 0.05f;
  eng.configure(cfg);
  std::string err;
  ASSERT_TRUE(eng.loadTerrainBin(terrain_bin, &err)) << err;

  Eigen::Vector2f pos(8.84f, 4.40f);
  Eigen::Vector2f vel(0.0f, 0.0f);
  float yaw_base = static_cast<float>(M_PI);
  const Eigen::Vector2f goal(11.91f, 1.57f);
  const float dt = 0.02f;

  bool ever_stuck = false;
  float sum_passage_spd = 0.0f;
  int passage_ticks = 0;

  for (int i = 0; i < 450; ++i) {
    NavStepInput in;
    in.now_s = 1.0 + i * dt;
    in.T_odom_gimbal = pose2d(pos.x(), pos.y(), yaw_base, 0.23);
    in.vel_map = vel;
    in.yaw_enc_rad = 0.0f;
    in.has_goal = true;
    in.goal_xy = goal;
    in.has_new_cloud = false;
    const NavStepOutput out = eng.step(in);
    if (out.nav_state == "ESCAPE_STUCK") ever_stuck = true;

    const float cg = std::cos(yaw_base), sg = std::sin(yaw_base);
    const Eigen::Vector2f cmd_w(cg * out.vx_gimbal - sg * out.vy_gimbal,
                                sg * out.vx_gimbal + cg * out.vy_gimbal);
    const float alpha = dt / (0.06f + dt);
    vel = (1.0f - alpha) * vel + alpha * cmd_w;
    yaw_base = std::atan2(std::sin(yaw_base + out.wr_radps * dt), std::cos(yaw_base + out.wr_radps * dt));
    pos += vel * dt;

    if (pos.y() <= 2.75f && pos.y() >= 1.85f) {
      sum_passage_spd += vel.norm();
      ++passage_ticks;
    }
    if ((pos - goal).norm() < 0.20f) break;
  }

  EXPECT_FALSE(ever_stuck) << "RMUC composite slope+tunnel must never stall into ESCAPE_STUCK!";
  EXPECT_LT((pos - goal).norm(), 0.25f) << "Robot must cleanly cross RMUC slope+tunnel to (11.91, 1.57)!";
  ASSERT_GT(passage_ticks, 5);
  EXPECT_GT(sum_passage_spd / static_cast<float>(passage_ticks), 1.05f)
      << "Average speed across RMUC slope+tunnel must stay decisive (>1.05 m/s)!";
}

// Regression for logs/20261207_220659: RMUC y=13.2 narrow corridor (x=14.8->12.2) under 20cm Y-drift
// must ray-erase the shifted prior south wall (y=12.85..12.90) on the descending ramp instead of double-wall pinching!
TEST(NavEngineTest, RmucCorridorDrift20cmErasesShiftedPriorWallWithoutPinch) {
  const std::string terrain_bin = "maps/rmuc/RMUC2027_V1.0.0_terrain/terrain.bin";
  if (!std::filesystem::exists(terrain_bin)) {
    GTEST_SKIP() << "RMUC terrain.bin not present at " << terrain_bin;
  }
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 28.1f;
  cfg.arena_width_m = 16.1f;
  cfg.costmap.arena_length_m = 28.1f;
  cfg.costmap.arena_width_m = 16.1f;
  cfg.costmap.gimbal_height_m = 0.05f;
  eng.configure(cfg);
  std::string err;
  ASSERT_TRUE(eng.loadTerrainBin(terrain_bin, &err)) << err;

  // Simulate robot at (14.4, 13.15) on the descending ramp with +0.20m Y localization drift:
  // Real walls are at map y=13.55 (north) and y=12.64 (south), while prior south wall sits at y=12.85..12.90.
  NavStepInput in;
  in.now_s = 1.0;
  const float z_floor_here = eng.terrain().groundZAt(14.4f, 13.15f, 0.29f);
  in.T_odom_gimbal = pose2d(14.4, 13.15, 0.0, z_floor_here + 0.05f);
  in.has_goal = true;
  in.goal_xy = Eigen::Vector2f(11.07f, 12.94f);
  in.has_new_cloud = true;

  // Cast dense rays hitting real shifted north wall (y=13.55) and real shifted south wall (y=12.64)
  // at 12cm above the local descending ramp floor along x in [12.4, 14.8]
  for (float wx = 12.4f; wx <= 14.8f; wx += 0.02f) {
    const float z_f = eng.terrain().groundZAt(wx, 13.15f, z_floor_here);
    const float dz = (z_f + 0.12f) - (z_floor_here + 0.05f);
    in.cloud_in_gimbal.emplace_back(wx - 14.4f, 13.55f - 13.15f, dz);
    in.cloud_in_gimbal.emplace_back(wx - 14.4f, 12.64f - 13.15f, dz);
  }

  // Run 2 ticks so passage_mode enters TUNNEL_DUCK and ray-clearing takes effect
  eng.step(in);
  in.now_s = 1.04;
  const NavStepOutput out = eng.step(in);

  EXPECT_EQ(out.passage_mode, PassageMode::TUNNEL_DUCK);
  int c_sw = 0, r_sw = 0;
  ASSERT_TRUE(eng.costmap().worldToCell(13.8f, 12.90f, c_sw, r_sw));
  EXPECT_FALSE(eng.costmap().isCellOccupied(c_sw, r_sw, false))
      << "Shifted prior south wall at (13.8, 12.90) must be erased by passing 3D rays to prevent double-wall pinch!";
  // Center of real physical corridor (y=13.10) must have healthy clearance (> 0.08m), NOT pinched <= 0!
  const float cl_real = eng.costmap().sweptSquareClearance(13.8f, 13.10f, 0.0f, 0.0f);
  EXPECT_GT(cl_real, 0.08f)
      << "Real corridor centerline under 20cm Y-drift must remain cleanly passable (not pinched)!";
  // Even though local MPPI erased the shifted prior south wall at (13.8, 12.90),
  // global A* MUST strictly preserve immutable static_base_occ_ and never route across TERRAIN_OBSTACLE!
  ASSERT_GE(out.plan.path.size(), 2u);
  int obs_crossings = 0;
  for (const auto& pt : out.plan.path) {
    if (eng.terrain().labelAt(pt.x(), pt.y()) == TERRAIN_OBSTACLE) ++obs_crossings;
  }
  EXPECT_EQ(obs_crossings, 0)
      << "Global path must NEVER cross static TERRAIN_OBSTACLE even when near-field drift override is active!";

  // Stronger decoupling check: even with goal directly across the ray-erased wall (y=12.40),
  // AlwaysPlanAStar must route around and NEVER punch through the erased wall at (13.8, 12.90)!
  in.now_s = 1.40;
  in.goal_xy = Eigen::Vector2f(13.8f, 12.40f);
  const NavStepOutput out_across = eng.step(in);
  EXPECT_FALSE(eng.costmap().isCellOccupied(c_sw, r_sw, false));
  EXPECT_TRUE(eng.costmap().isCellStaticBaseOccupied(c_sw, r_sw));
  int obs_crossings_across = 0;
  for (const auto& pt : out_across.plan.path) {
    if (eng.terrain().labelAt(pt.x(), pt.y()) == TERRAIN_OBSTACLE) ++obs_crossings_across;
  }
  EXPECT_EQ(obs_crossings_across, 0)
      << "Global A* must NEVER punch through a ray-erased corridor wall even when goal sits directly behind it!";
}

// Regression for logs/20261207_225510:
// Approaching RMUC tunnel_5 from (11.50, 12.75) toward STEP_L2 goal (7.53, 12.17) enters TUNNEL_DUCK
// while LiDAR rays pass over the 19cm bare cliff at x=12.25..12.50, y=13.70..13.90.
// Neither local costmap nor global A* may erase or cut across that cliff/forbidden zone!
TEST(NavEngineTest, Rmuc225510GlobalPathNeverCutsAcrossBareCliffInTunnelDuck) {
  const std::string terrain_bin = "maps/rmuc/RMUC2027_V1.0.0_terrain/terrain.bin";
  if (!std::filesystem::exists(terrain_bin)) {
    GTEST_SKIP() << "RMUC terrain.bin not present at " << terrain_bin;
  }
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 28.1f;
  cfg.arena_width_m = 16.1f;
  cfg.costmap.arena_length_m = 28.1f;
  cfg.costmap.arena_width_m = 16.1f;
  cfg.costmap.gimbal_height_m = 0.05f;
  eng.configure(cfg);
  std::string err;
  ASSERT_TRUE(eng.loadTerrainBin(terrain_bin, &err)) << err;

  NavStepInput in;
  in.now_s = 1.0;
  const float rx = 12.80f, ry = 13.00f;
  const float z_floor_here = eng.terrain().groundZAt(rx, ry, 0.15f);
  in.T_odom_gimbal = pose2d(rx, ry, 0.0, z_floor_here + 0.05f);
  in.has_goal = true;
  in.goal_xy = Eigen::Vector2f(7.53f, 12.17f);
  in.has_new_cloud = true;

  // Cast dense LiDAR rays flying over the 19cm cliff at (12.20..12.55, 13.70..13.90) toward far north wall (y=14.9)
  for (float tx = 12.10f; tx <= 13.20f; tx += 0.03f) {
    in.cloud_in_gimbal.emplace_back(tx - rx, 14.90f - ry, 0.16f);
    in.cloud_in_gimbal.emplace_back(tx - rx, 14.80f - ry, 0.12f);
  }

  // Step across multiple replan intervals so TUNNEL_DUCK activates and A* replans with live rays
  NavStepOutput out;
  for (int i = 0; i < 6; ++i) {
    in.now_s = 1.0 + i * 0.25;
    out = eng.step(in);
  }

  EXPECT_EQ(out.passage_mode, PassageMode::TUNNEL_DUCK);
  int c_cliff = 0, r_cliff = 0;
  ASSERT_TRUE(eng.costmap().worldToCell(12.35f, 13.80f, c_cliff, r_cliff));
  EXPECT_TRUE(eng.costmap().isCellStaticBaseOccupied(c_cliff, r_cliff));
  EXPECT_TRUE(eng.costmap().isCellOccupied(c_cliff, r_cliff, false))
      << "Bare 19cm vertical cliff at (12.35, 13.80) must NEVER be ray-erased even in TUNNEL_DUCK!";

  ASSERT_GE(out.plan.path.size(), 10u);
  int obs_crossings = 0;
  float max_x = -1e9f;
  for (const auto& pt : out.plan.path) {
    if (eng.terrain().labelAt(pt.x(), pt.y()) == TERRAIN_OBSTACLE) ++obs_crossings;
    max_x = std::max(max_x, pt.x());
  }
  EXPECT_EQ(obs_crossings, 0)
      << "Global path must NEVER cut across RMUC forbidden/cliff zone at (12.3, 13.7..13.9)!";
  EXPECT_GT(max_x, 14.5f)
      << "Global path must take the legal east ramp/tunnel loop to reach elevated STEP_L2 goal!";
}

// Regression for logs/20261207_231729 (Ep5, tunnel_4 @ (18.64, 12.62)):
// Real MID-360 optical center sits at (+0.056, -0.164, +0.137) in gimbal_nav (0.187m above floor).
// With +20cm X drift at tunnel_4 (real walls x=18.45 / x=19.24 vs prior east wall x=19.05),
// rays from true LiDAR origin hitting the downhill slope & real east wall must erase shifted x=19.05
// so MPPI drives decisively southward into tunnel_4 instead of stalling for 10s!
TEST(NavEngineTest, Rmuc231729Tunnel4TrueLidarOriginErasesShiftedEastWall) {
  const std::string terrain_bin = "maps/rmuc/RMUC2027_V1.0.0_terrain/terrain.bin";
  if (!std::filesystem::exists(terrain_bin)) {
    GTEST_SKIP() << "RMUC terrain.bin not present at " << terrain_bin;
  }
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 28.1f;
  cfg.arena_width_m = 16.1f;
  cfg.costmap.arena_length_m = 28.1f;
  cfg.costmap.arena_width_m = 16.1f;
  cfg.costmap.gimbal_height_m = 0.05f;
  eng.configure(cfg);
  std::string err;
  ASSERT_TRUE(eng.loadTerrainBin(terrain_bin, &err)) << err;

  const float rx = 18.83f, ry = 13.23f;
  const float z_floor = eng.terrain().groundZAt(rx, ry, 0.346f);
  NavStepInput in;
  in.now_s = 1.0;
  in.T_odom_gimbal = pose2d(rx, ry, 0.0, z_floor + 0.05f);
  in.sensor_origin_in_gimbal = Eigen::Vector3f(0.056f, -0.164f, 0.137f);
  in.has_goal = true;
  in.goal_xy = Eigen::Vector2f(19.92f, 10.52f);
  in.has_new_cloud = true;

  // Real shifted tunnel_4 walls (x=18.45 west, x=19.24 east) + downhill slope floor beyond (19.05, 12.60)
  for (float wy = 12.45f; wy <= 12.78f; wy += 0.02f) {
    const float zf = eng.terrain().groundZAt(18.65f, wy, z_floor);
    const float dz = (zf + 0.14f) - (z_floor + 0.05f);
    in.cloud_in_gimbal.emplace_back(18.45f - rx, wy - ry, dz);
    in.cloud_in_gimbal.emplace_back(19.24f - rx, wy - ry, dz);
  }
  // Downhill slope rays passing through shifted prior east wall x=19.05..19.12 at y=12.45..12.75
  for (float wx = 19.08f; wx <= 19.32f; wx += 0.02f) {
    for (float wy = 11.80f; wy <= 12.39f; wy += 0.05f) {
      const float zf = eng.terrain().groundZAt(wx, wy, z_floor - 0.12f);
      const float dz = zf - (z_floor + 0.05f);
      in.cloud_in_gimbal.emplace_back(wx - rx, wy - ry, dz);
    }
  }

  eng.step(in);
  NavStepOutput out;
  for (int i = 1; i <= 10; ++i) {
    in.now_s = 1.0 + i * 0.04;
    out = eng.step(in);
    in.vel_map = Eigen::Vector2f(out.vx_gimbal, out.vy_gimbal);
  }

  EXPECT_EQ(out.passage_mode, PassageMode::TUNNEL_DUCK);
  int ce = 0, re = 0;
  ASSERT_TRUE(eng.costmap().worldToCell(19.06f, 12.60f, ce, re));
  EXPECT_TRUE(eng.costmap().isCellStaticBaseOccupied(ce, re))
      << "Global static prior must stay intact!";
  EXPECT_FALSE(eng.costmap().isCellOccupied(ce, re, false))
      << "Shifted prior east wall at (19.06, 12.60) must be erased by rays from true MID-360 origin!";
  EXPECT_LT(out.vy_gimbal, -0.50f)
      << "MPPI must drive decisively southward into tunnel_4 (vy < -0.50 m/s), not stall! cl="
      << out.min_clearance_m << " vx=" << out.vx_gimbal
      << " cl_center=" << eng.costmap().sweptSquareClearance(18.84f, 12.70f, 0.0f, 0.0f)
      << " cl_entry=" << eng.costmap().sweptSquareClearance(18.84f, 12.85f, 0.0f, 0.0f);
}

// Regression for logs/20261207_231729 (Ep1/Ep2, tunnel_5 @ (13.44, 13.33)):
// Under 10cm Y drift (real north wall y=13.60, real south wall y=12.82 vs prior south y=12.90)
// and 1-cell quantization jitter, MPPI must keep driving decisively eastward instead of braking/reversing!
TEST(NavEngineTest, Rmuc231729Tunnel5MaintainsDecisiveSpeedUnder10cmDriftAndJitter) {
  const std::string terrain_bin = "maps/rmuc/RMUC2027_V1.0.0_terrain/terrain.bin";
  if (!std::filesystem::exists(terrain_bin)) {
    GTEST_SKIP() << "RMUC terrain.bin not present at " << terrain_bin;
  }
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 28.1f;
  cfg.arena_width_m = 16.1f;
  cfg.costmap.arena_length_m = 28.1f;
  cfg.costmap.arena_width_m = 16.1f;
  cfg.costmap.gimbal_height_m = 0.05f;
  eng.configure(cfg);
  std::string err;
  ASSERT_TRUE(eng.loadTerrainBin(terrain_bin, &err)) << err;

  const float rx = 13.45f, ry = 13.28f;
  const float z_floor = eng.terrain().groundZAt(rx, ry, 0.145f);
  NavStepInput in;
  in.now_s = 1.0;
  in.T_odom_gimbal = pose2d(rx, ry, 0.0, z_floor + 0.05f);
  in.sensor_origin_in_gimbal = Eigen::Vector3f(0.056f, -0.164f, 0.137f);
  in.vel_map = Eigen::Vector2f(0.6f, 0.0f);
  in.has_goal = true;
  in.goal_xy = Eigen::Vector2f(16.50f, 13.10f);
  in.has_new_cloud = true;

  NavStepOutput out;
  Eigen::Vector2f pos(rx, ry);
  for (int i = 0; i < 15; ++i) {
    in.now_s = 1.0 + i * 0.04;
    const float zf_r = eng.terrain().groundZAt(pos.x(), pos.y(), z_floor);
    in.T_odom_gimbal = pose2d(pos.x(), pos.y(), 0.0, zf_r + 0.05f);
    in.cloud_in_gimbal.clear();
    // Real shifted walls (y=13.60 north, y=12.82 south -> 0.78m real gap, 8-10cm Y drift!)
    // plus open-exit rays beyond x=14.8 hitting the east arena floor/wall (as in real Gazebo!)
    for (float wx = 12.80f; wx <= 14.70f; wx += 0.02f) {
      const float zf = eng.terrain().groundZAt(wx, 13.25f, zf_r);
      const float dz = (zf + 0.13f) - (zf_r + 0.05f);
      in.cloud_in_gimbal.emplace_back(wx - pos.x(), 13.60f - pos.y(), dz);
      in.cloud_in_gimbal.emplace_back(wx - pos.x(), 12.82f - pos.y(), dz);
    }
    for (float wy = 12.82f; wy <= 13.58f; wy += 0.03f) {
      const float zf_exit = eng.terrain().groundZAt(17.20f, wy, 0.34f);
      const float dz = (zf_exit + 0.12f) - (zf_r + 0.05f);
      in.cloud_in_gimbal.emplace_back(17.20f - pos.x(), wy - pos.y(), dz);
    }
    out = eng.step(in);
    in.vel_map = Eigen::Vector2f(out.vx_gimbal, out.vy_gimbal);
    pos += in.vel_map * 0.04f;
  }

  EXPECT_EQ(out.passage_mode, PassageMode::TUNNEL_DUCK);
  int cs = 0, rs = 0;
  ASSERT_TRUE(eng.costmap().worldToCell(13.80f, 12.90f, cs, rs));
  EXPECT_FALSE(eng.costmap().isCellOccupied(cs, rs, false))
      << "8-10cm drifted prior south wall at (13.80, 12.90) must be ray-erased!";
  EXPECT_GT(out.vx_gimbal, 1.20f)
      << "MPPI must drive decisively fast eastward through tunnel_5 (>1.20 m/s), never stall or crawl! vy="
      << out.vy_gimbal << " cl=" << out.min_clearance_m
      << " mppi_end=(" << out.mppi.best_trajectory.back().x() << "," << out.mppi.best_trajectory.back().y() << ")"
      << " cl_138=" << eng.costmap().sweptSquareClearance(13.8f, 13.21f, 0.0f, 0.0f)
      << " cl_142=" << eng.costmap().sweptSquareClearance(14.2f, 13.21f, 0.0f, 0.0f)
      << " cl_144=" << eng.costmap().sweptSquareClearance(14.4f, 13.21f, 0.0f, 0.0f);
}

// Regression: robot wedged near a tunnel/ramp wall corner must NOT keep pushing its square corner into the wall
// during ESCAPE_STUCK; footprint-aware scoring must pick the clear axial pull-out, and repeated failed escapes
// must rotate away from the failed direction and escalate escape speed.
TEST(NavEngineTest, EscapeStuckUsesFootprintClearanceAndRotatesAfterFailedAttempt) {
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 10.0f;
  cfg.arena_width_m = 6.0f;
  cfg.costmap.arena_length_m = 10.0f;
  cfg.costmap.arena_width_m = 6.0f;
  cfg.stuck_check_window_s = 1.5f;
  cfg.stuck_escape_duration_s = 0.9f;
  cfg.stuck_escape_speed_mps = 0.45f;
  eng.configure(cfg);

  // Replicate the exact wall-corner geometry from logs/20261208_131643 (shifted by -10, +1):
  // Robot at (3.10, 2.41), north wall starts at x >= 3.30, y >= 2.80; south wall at x >= 2.60, y <= 2.00;
  // tunnel zone at x in [3.5, 4.5], y in [2.05, 2.75] so passage_mode == TUNNEL_DUCK.
  eng.terrain().createSynthetic(200, 120, 0.05f, 0.0f, 0.0f);
  eng.terrain().setRect(3.30f, 2.80f, 6.00f, 3.30f, TERRAIN_OBSTACLE);
  eng.terrain().setRect(2.60f, 1.50f, 6.00f, 2.00f, TERRAIN_OBSTACLE);
  eng.terrain().setRect(3.50f, 2.05f, 4.50f, 2.75f, TERRAIN_TUNNEL, 0.0f, 0.25f, 0.0f);
  eng.terrain().rebuildTunnelTrigger(1.0f);

  NavStepInput in;
  in.T_odom_gimbal = pose2d(3.10, 2.41, 0.0);
  in.yaw_enc_rad = 0.0f;
  in.has_goal = true;
  in.goal_xy = Eigen::Vector2f(1.5f, 5.0f);
  in.has_new_cloud = false;

  // Hold position fixed past stuck_check_window_s to trigger first ESCAPE_STUCK
  NavStepOutput out1;
  for (int i = 0; i <= 80; ++i) {
    in.now_s = 1.0 + i * 0.02;
    out1 = eng.step(in);
    if (out1.nav_state == "ESCAPE_STUCK") break;
  }
  ASSERT_EQ(out1.nav_state, "ESCAPE_STUCK");
  const Eigen::Vector2f dir1 = Eigen::Vector2f(out1.vx_gimbal, out1.vy_gimbal).normalized();
  const float tick0_spd1 = std::hypot(out1.vx_gimbal, out1.vy_gimbal);
  // First tick respects physical slew-rate limit (4.0 m/s^2 * 0.02s = 0.08 m/s, zero 22 m/s^2 step spike)
  EXPECT_NEAR(tick0_spd1, 0.08f, 0.02f);
  // Must pull out westward (-X) rather than jamming its NE corner diagonally (+Y) into the (3.30, 2.80) wall corner!
  EXPECT_LT(dir1.x(), -0.80f) << "First escape must pull back in -X, got dir=(" << dir1.x() << "," << dir1.y() << ")";
  float spd1 = tick0_spd1;
  for (int k = 0; k < 8; ++k) {
    in.now_s += 0.02;
    const NavStepOutput ramp = eng.step(in);
    ASSERT_EQ(ramp.nav_state, "ESCAPE_STUCK");
    spd1 = std::max(spd1, std::hypot(ramp.vx_gimbal, ramp.vy_gimbal));
  }
  EXPECT_NEAR(spd1, 0.45f, 0.02f);

  // Keep robot physically pinned at the exact same spot until second ESCAPE_STUCK triggers
  NavStepOutput out2;
  bool left_first_escape = false;
  for (int i = 1; i <= 150; ++i) {
    in.now_s += 0.02;
    out2 = eng.step(in);
    if (out2.nav_state != "ESCAPE_STUCK") left_first_escape = true;
    if (left_first_escape && out2.nav_state == "ESCAPE_STUCK") break;
  }
  ASSERT_TRUE(left_first_escape);
  ASSERT_EQ(out2.nav_state, "ESCAPE_STUCK");
  const Eigen::Vector2f dir2 = Eigen::Vector2f(out2.vx_gimbal, out2.vy_gimbal).normalized();
  float spd2 = std::hypot(out2.vx_gimbal, out2.vy_gimbal);
  for (int k = 0; k < 10; ++k) {
    in.now_s += 0.02;
    const NavStepOutput ramp2 = eng.step(in);
    if (ramp2.nav_state != "ESCAPE_STUCK") break;
    spd2 = std::max(spd2, std::hypot(ramp2.vx_gimbal, ramp2.vy_gimbal));
  }
  // Second escape must rotate away from the failed first direction and escalate speed!
  EXPECT_LT(dir1.dot(dir2), 0.77f) << "Failed escape direction must be rotated away! dir1=(" << dir1.x() << ","
                                   << dir1.y() << ") dir2=(" << dir2.x() << "," << dir2.y() << ")";
  EXPECT_GT(spd2, spd1 + 0.10f) << "Consecutive failed escape must escalate speed!";
}

// Regression for logs/20261208_140527 (and symmetric 20261208_130333):
// In FREE_CRUISE, robot approaching the RMUC north elevated corridor (x=10.0..12.25, ~0.88m map width,
// cl_FREE > 0) from (8.5, 13.95) toward (16.80, 13.82) must smoothly enter and traverse the corridor
// instead of stalling outside at x ~ 9.2m due to excessive positive-clearance soft repulsion.
TEST(NavEngineTest, Rmuc140527FreeCruiseEntersNorthCorridorWithoutStalling) {
  const std::string terrain_bin = "maps/rmuc/RMUC2027_V1.0.0_terrain/terrain.bin";
  if (!std::filesystem::exists(terrain_bin)) {
    GTEST_SKIP() << "RMUC terrain.bin not present at " << terrain_bin;
  }
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 28.1f;
  cfg.arena_width_m = 16.1f;
  cfg.costmap.arena_length_m = 28.1f;
  cfg.costmap.arena_width_m = 16.1f;
  cfg.costmap.gimbal_height_m = 0.05f;
  eng.configure(cfg);
  std::string err;
  ASSERT_TRUE(eng.loadTerrainBin(terrain_bin, &err)) << err;

  Eigen::Vector2f pos(8.50f, 13.95f);
  Eigen::Vector2f vel(0.0f, 0.0f);
  NavStepInput in;
  in.has_goal = true;
  in.goal_xy = Eigen::Vector2f(16.80f, 13.82f);
  in.has_new_cloud = false;
  in.yaw_enc_rad = 0.0f;

  const float dt = 0.02f;
  bool ever_stuck = false;
  for (int i = 0; i < 300; ++i) {  // 6.0s closed-loop rollout
    in.now_s = 1.0 + i * dt;
    const float zf = eng.terrain().groundZAt(pos.x(), pos.y(), 0.32f);
    in.T_odom_gimbal = pose2d(pos.x(), pos.y(), 0.0, zf + 0.05f);
    in.vel_map = vel;
    const NavStepOutput out = eng.step(in);
    if (out.nav_state == "ESCAPE_STUCK") ever_stuck = true;
    // First-order chassis velocity response (tau = 0.08s)
    const Eigen::Vector2f cmd(out.vx_gimbal, out.vy_gimbal);
    vel += (cmd - vel) * (dt / 0.08f);
    pos += vel * dt;
    if (pos.x() >= 12.2f) break;
  }

  EXPECT_FALSE(ever_stuck) << "FREE_CRUISE must not stall into ESCAPE_STUCK at corridor entrance! pos=("
                           << pos.x() << "," << pos.y() << ")";
  EXPECT_GT(pos.x(), 11.8f) << "Robot must enter and traverse the north corridor past x=11.8m, stopped at ("
                            << pos.x() << "," << pos.y() << ")";
}

// Regression for logs/20261212_222703 (Goal 3: (15.51, 11.46) -> (6.691, 12.865)):
// 1) Rounding the corner (15.8, 13.5->14.3) into the 0.80m horizontal upper corridor (y=13.90..14.70)
//    must NOT twist the aligned square chassis diagonally (e.g. 131-160 deg) on curved approach tangents;
// 2) Under +12cm Y drift outside the corridor mouth in SLOPE_ALIGN (before TUNNEL_DUCK engages),
//    near-field rays must erase the shifted prior north wall (y=14.70) so the real corridor stays unpinched
//    and drifted wall slivers must NOT spawn phantom high-speed MovingObstacles!
TEST(NavEngineTest, Rmuc222703Goal3HairpinTurnAndNarrowChuteEntryDoesNotTwistDiagonalOrStall) {
  const std::string terrain_bin = "maps/rmuc/RMUC2027_V1.0.0_terrain/terrain.bin";
  if (!std::filesystem::exists(terrain_bin)) {
    GTEST_SKIP() << "RMUC terrain.bin not present at " << terrain_bin;
  }
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 28.1f;
  cfg.arena_width_m = 16.1f;
  cfg.costmap.arena_length_m = 28.1f;
  cfg.costmap.arena_width_m = 16.1f;
  cfg.costmap.gimbal_height_m = 0.05f;
  eng.configure(cfg);
  std::string err;
  ASSERT_TRUE(eng.loadTerrainBin(terrain_bin, &err)) << err;

  // Part A: Closed-loop navigation from (15.51, 11.46) -> (6.691, 12.865)
  Eigen::Vector2f pos(15.51f, 11.46f);
  Eigen::Vector2f vel(-1.12f, 1.41f);
  float yaw_base = static_cast<float>(M_PI * 0.5);
  float wr_cur = 0.0f;
  const Eigen::Vector2f goal(6.691f, 12.865f);
  const float dt = 0.02f;

  bool ever_stuck = false;
  float max_diag_err_deg = 0.0f;
  double reach_t = -1.0;

  for (int i = 0; i < 600; ++i) {  // 12.0s max (previously stalled for 44.7s!)
    NavStepInput in;
    in.now_s = 1.0 + i * dt;
    const float zf = eng.terrain().groundZAt(pos.x(), pos.y(), 0.32f);
    in.T_odom_gimbal = pose2d(pos.x(), pos.y(), yaw_base, zf + 0.05f);
    in.vel_map = vel;
    in.yaw_enc_rad = 0.0f;
    in.spin_rate_radps = wr_cur;
    in.has_goal = true;
    in.goal_xy = goal;
    in.has_new_cloud = false;
    const NavStepOutput out = eng.step(in);
    if (out.nav_state == "ESCAPE_STUCK") ever_stuck = true;

    if (pos.x() >= 14.5f && pos.x() <= 16.5f && pos.y() >= 13.0f && pos.y() <= 14.6f) {
      const float err_deg = std::abs(symmetricYawError90(0.0f, yaw_base)) * 180.0f / static_cast<float>(M_PI);
      max_diag_err_deg = std::max(max_diag_err_deg, err_deg);
    }

    const float cg = std::cos(yaw_base), sg = std::sin(yaw_base);
    const Eigen::Vector2f cmd_w(cg * out.vx_gimbal - sg * out.vy_gimbal,
                                sg * out.vx_gimbal + cg * out.vy_gimbal);
    vel += (cmd_w - vel) * (dt / 0.08f);
    pos += vel * dt;
    const float target_wr = (out.yaw_mode != YAW_FREE_SPIN) ? out.wr_radps : 0.0f;
    wr_cur += (target_wr - wr_cur) * (dt / 0.08f);
    yaw_base += wr_cur * dt;
    if ((pos - goal).norm() < 0.25f) {
      reach_t = i * dt;
      break;
    }
  }

  EXPECT_FALSE(ever_stuck) << "Goal 3 must never stall into ESCAPE_STUCK!";
  EXPECT_GT(reach_t, 0.0) << "Robot must reach Goal 3 within 12s, stopped at (" << pos.x() << "," << pos.y() << ")";
  EXPECT_LT(max_diag_err_deg, 15.0f)
      << "Chassis approaching horizontal 0.80m corridor must stay 90-deg aligned (never twisted diagonal to 30-45 deg)!";

  // Part B: +12cm Y drift at corridor mouth (15.85, 14.20) in SLOPE_ALIGN (prior to TUNNEL_DUCK):
  // Real walls sit at y=14.02 (south) and y=14.82 (north) while prior north wall sits at y=14.70.
  // Target directly west through the north chute (12.80, 14.35) so parallel southern lane edits
  // never mask north-chute SLOPE_ALIGN drift-override verification.
  NavEngine eng2;
  eng2.configure(cfg);
  ASSERT_TRUE(eng2.loadTerrainBin(terrain_bin, &err)) << err;
  const float rx = 15.85f, ry = 14.20f;
  const float z_r = eng2.terrain().groundZAt(rx, ry, 0.32f);
  NavStepInput in2;
  in2.T_odom_gimbal = pose2d(rx, ry, M_PI, z_r + 0.05f);
  in2.sensor_origin_in_gimbal = Eigen::Vector3f(0.056f, -0.164f, 0.137f);
  in2.has_goal = true;
  in2.goal_xy = Eigen::Vector2f(12.80f, 14.35f);
  in2.has_new_cloud = true;
  // Build drifted live walls (y=14.02 south, y=14.82 north along corridor x=13.4..15.32) in gimbal_nav frame (yaw=pi)
  for (float wx = 13.40f; wx <= 15.32f; wx += 0.02f) {
    const float dz = 0.13f - 0.05f;
    in2.cloud_in_gimbal.emplace_back(-(wx - rx), -(14.02f - ry), dz);
    in2.cloud_in_gimbal.emplace_back(-(wx - rx), -(14.82f - ry), dz);
  }
  NavStepOutput out2;
  for (int i = 0; i < 6; ++i) {
    in2.now_s = 1.0 + i * 0.10;
    out2 = eng2.step(in2);
  }
  EXPECT_EQ(out2.passage_mode, PassageMode::SLOPE_ALIGN);
  int cn = 0, rn = 0;
  ASSERT_TRUE(eng2.costmap().worldToCell(14.80f, 14.70f, cn, rn));
  EXPECT_FALSE(eng2.costmap().isCellOccupied(cn, rn, false))
      << "Shifted prior north chute wall at (14.80, 14.70) must be ray-erased in SLOPE_ALIGN to prevent double-wall pinch!";
  const float cl_real_chute = eng2.costmap().sweptSquareClearance(14.80f, 14.42f, static_cast<float>(M_PI), 0.0f);
  EXPECT_GT(cl_real_chute, 0.04f)
      << "Real drifted corridor centerline (14.80, 14.42) must stay cleanly passable!";
  EXPECT_TRUE(eng2.costmap().movingObstacles().empty())
      << "Drifted static corridor wall returns must NOT spawn phantom MovingObstacles!";
}

// Regression for logs/20261212_222703 (t=45s & t=58s):
// When A* routes around a U-turn dividing wall (east around wall end, then west to goal behind wall),
// path-geodesic MPPI terminal progress must drive EAST along the path instead of pulling WEST into the dead end!
TEST(NavEngineTest, HairpinUturnPathProgressNeverPullsAcrossDividingWall) {
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 12.0f;
  cfg.arena_width_m = 8.0f;
  cfg.costmap.arena_length_m = 12.0f;
  cfg.costmap.arena_width_m = 8.0f;
  eng.configure(cfg);

  auto& tg = eng.terrain();
  tg.createSynthetic(240, 160, 0.05f, 0.0f, 0.0f);
  // Horizontal dividing wall from x=1.0 to x=6.3 at y=3.7..4.0; dead-end south wall at x=1.0..6.3, y=2.5..2.8;
  // north boundary wall at y=4.8..5.1 -> upper corridor y=4.0..4.8 (0.80m), lower dead-end y=2.8..3.7 (0.90m).
  tg.setRect(1.0f, 3.7f, 6.3f, 4.0f, TERRAIN_OBSTACLE);
  tg.setRect(1.0f, 2.5f, 6.3f, 2.8f, TERRAIN_OBSTACLE);
  tg.setRect(1.0f, 4.8f, 11.0f, 5.1f, TERRAIN_OBSTACLE);
  tg.setRect(0.0f, 0.0f, 1.1f, 8.0f, TERRAIN_OBSTACLE);  // solid west wall closing lower lane into a dead end!

  // Robot sits on the south side of the dividing wall at (5.8, 3.25), goal is directly west on the north side (2.0, 4.4)!
  Eigen::Vector2f pos(5.80f, 3.25f);
  Eigen::Vector2f vel(0.0f, 0.0f);
  float yaw_base = 0.0f;
  const Eigen::Vector2f goal(2.00f, 4.40f);
  const float dt = 0.02f;
  float min_x_before_north = pos.x();

  for (int i = 0; i < 400; ++i) {
    NavStepInput in;
    in.now_s = 1.0 + i * dt;
    in.T_odom_gimbal = pose2d(pos.x(), pos.y(), 0.0, 0.20);
    in.vel_map = vel;
    in.yaw_enc_rad = -yaw_base;
    in.has_goal = true;
    in.goal_xy = goal;
    in.has_new_cloud = false;
    const NavStepOutput out = eng.step(in);
    const Eigen::Vector2f cmd_w(out.vx_gimbal, out.vy_gimbal);
    vel += (cmd_w - vel) * (dt / 0.08f);
    pos += vel * dt;
    if (out.yaw_mode != YAW_FREE_SPIN) yaw_base += out.wr_radps * dt;
    if (pos.y() < 3.85f) min_x_before_north = std::min(min_x_before_north, pos.x());
    if ((pos - goal).norm() < 0.25f) break;
  }

  EXPECT_GT(min_x_before_north, 5.40f)
      << "Robot must round the east end of the dividing wall immediately instead of diving west into the dead end!";
  EXPECT_LT((pos - goal).norm(), 0.30f)
      << "Robot must cleanly round the U-turn and reach goal behind the wall, stopped at ("
      << pos.x() << "," << pos.y() << ")";
}

// Regression: small goal updates in (0.05m, 0.15m] must refresh AlwaysPlanAStar active_path_ endpoint
// consistently with NavEngine's 0.05m goal-change threshold.
TEST(NavEngineTest, SmallGoalUpdateIn005To015mRangeRefreshesPlanEndpoint) {
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 10.0f;
  cfg.arena_width_m = 6.0f;
  cfg.costmap.arena_length_m = 10.0f;
  cfg.costmap.arena_width_m = 6.0f;
  eng.configure(cfg);
  eng.terrain().createSynthetic(200, 120, 0.05f, 0.0f, 0.0f);

  NavStepInput in;
  in.now_s = 1.0;
  in.T_odom_gimbal = pose2d(2.0, 3.0, 0.0);
  in.has_goal = true;
  in.has_new_cloud = false;

  // Initial goal
  const Eigen::Vector2f goal_0(6.00f, 3.00f);
  in.goal_xy = goal_0;
  const NavStepOutput out_0 = eng.step(in);
  ASSERT_GE(out_0.plan.path.size(), 2u);
  EXPECT_NEAR(out_0.plan.effective_goal.x(), goal_0.x(), 1e-4f);
  EXPECT_NEAR(out_0.plan.effective_goal.y(), goal_0.y(), 1e-4f);
  EXPECT_NEAR(out_0.plan.path.back().x(), goal_0.x(), 1e-3f);
  EXPECT_NEAR(out_0.plan.path.back().y(), goal_0.y(), 1e-3f);

  // Small update of +0.10m (within 0.05m-0.15m) before replan_period_s elapses:
  // cand_cost > cur_active_cost, so only consistent goal_changed refreshes active_path_.
  const Eigen::Vector2f goal_1(6.10f, 3.00f);
  in.now_s = 1.02;
  in.goal_xy = goal_1;
  const NavStepOutput out_1 = eng.step(in);
  ASSERT_GE(out_1.plan.path.size(), 2u);
  EXPECT_NEAR(out_1.plan.effective_goal.x(), goal_1.x(), 1e-4f);
  EXPECT_NEAR(out_1.plan.effective_goal.y(), goal_1.y(), 1e-4f);
  EXPECT_NEAR(out_1.plan.path.back().x(), goal_1.x(), 1e-3f);
  EXPECT_NEAR(out_1.plan.path.back().y(), goal_1.y(), 1e-3f);

  // Follow-up lateral update of +0.08m (total 0.128m from goal_0, still < 0.15m):
  // verifies AlwaysPlanAStar::last_goal_ also updated on goal_1 and tracks goal_2.
  const Eigen::Vector2f goal_2(6.10f, 3.08f);
  in.now_s = 1.04;
  in.goal_xy = goal_2;
  const NavStepOutput out_2 = eng.step(in);
  ASSERT_GE(out_2.plan.path.size(), 2u);
  EXPECT_NEAR(out_2.plan.effective_goal.x(), goal_2.x(), 1e-4f);
  EXPECT_NEAR(out_2.plan.effective_goal.y(), goal_2.y(), 1e-4f);
  EXPECT_NEAR(out_2.plan.path.back().x(), goal_2.x(), 1e-3f);
  EXPECT_NEAR(out_2.plan.path.back().y(), goal_2.y(), 1e-3f);
}

// Regression: competing distinct routes with intermittent dynamic sidewall clutter / TTL decay
// must not trigger rapid back-and-forth route oscillation (log 20261213_133955 root cause).
TEST(NavEngineTest, CompetingRouteCostFluctuationsDoNotOscillate) {
  TerrainGrid tg;
  tg.createSynthetic(320, 240, 0.05f, 0.0f, 0.0f);  // 16m x 12m
  // Central island separating two distinct corridors:
  // - Upper corridor: y in [6.8, 8.6] (shorter route, ~12m)
  // - Lower corridor: y in [0.8, 2.6] (longer detour, ~16m; separated by ~6m)
  tg.setRect(4.6f, 2.6f, 11.4f, 6.8f, TERRAIN_OBSTACLE);
  tg.setRect(0.0f, 0.0f, 16.0f, 0.8f, TERRAIN_OBSTACLE);
  tg.setRect(0.0f, 8.6f, 16.0f, 12.0f, TERRAIN_OBSTACLE);

  CostmapConfig ccfg;
  ccfg.arena_length_m = 16.0f;
  ccfg.arena_width_m = 12.0f;
  ccfg.gimbal_height_m = 0.05f;
  ccfg.obstacle_ttl_s = 0.45f;  // Phase A: transient clutter spikes expire in <0.6s

  LocalCostmap cm;
  cm.configure(ccfg);
  AlwaysPlanAStar planner;

  const Eigen::Vector2f start_xy(3.0f, 7.7f);
  const Eigen::Vector2f goal_xy(13.0f, 5.8f);
  const Eigen::Isometry3d T_og = pose2d(start_xy.x(), start_xy.y(), 0.0, 0.05);

  auto isUpperRoute = [](const std::vector<Eigen::Vector2f>& path) -> bool {
    for (const auto& p : path) {
      if (p.x() > 5.0f && p.x() < 11.0f && p.y() > 6.5f) return true;
    }
    return false;
  };

  // Build dense dynamic sidewall clutter inside upper corridor (off centerline y=7.70,
  // matching the observed bag where dynamic cells pinched the corridor without centerline hits).
  auto buildUpperClutterCloud = [&]() {
    std::vector<Eigen::Vector3f> pts;
    for (float wx = 4.8f; wx <= 8.8f; wx += 0.10f) {
      for (float wy : {7.25f, 7.30f, 8.10f, 8.15f}) {
        for (int rep = 0; rep < 3; ++rep) {
          pts.emplace_back(wx - start_xy.x(), wy - start_xy.y(), 0.10f);
        }
      }
    }
    return pts;
  };

  // Initial clear plan chooses shorter upper route.
  double t = 0.0;
  cm.update(t, Eigen::Isometry3d::Identity(), T_og, 0.0, {}, &tg, true, false, false);
  PlanResult init_res = planner.plan(start_xy, goal_xy, cm, t, &tg);
  ASSERT_GE(init_res.path.size(), 2u);
  ASSERT_TRUE(isUpperRoute(init_res.path));

  // Verify the upper clutter cloud genuinely makes the lower detour win instantaneously in A*
  // (confirming the old instantaneous hysteresis rule would flip on the first spike).
  {
    LocalCostmap cm_probe;
    cm_probe.configure(ccfg);
    cm_probe.update(0.2, Eigen::Isometry3d::Identity(), T_og, 0.0, buildUpperClutterCloud(), &tg, true, false, true);
    AlwaysPlanAStar probe_planner;
    const PlanResult probe_res = probe_planner.plan(start_xy, goal_xy, cm_probe, 0.2, &tg);
    ASSERT_FALSE(isUpperRoute(probe_res.path))
        << "Probe cluttered upper corridor must prefer lower detour so oscillation scenario is non-vacuous!";
  }

  // Phase A: repeated transient (~0.45s) bursts of upper-corridor clutter followed by TTL expiry.
  // Unblocked transient spikes (< distinct_reroute_confirm_s) must produce ZERO route flips!
  int phase_a_flips = 0;
  bool prev_upper = true;
  for (int cycle = 0; cycle < 4; ++cycle) {
    t += 0.2;
    cm.update(t, Eigen::Isometry3d::Identity(), T_og, 0.0, buildUpperClutterCloud(), &tg, true, false, true);
    const PlanResult r_spike = planner.plan(start_xy, goal_xy, cm, t, &tg);
    EXPECT_EQ(r_spike.status, "OK");
    if (isUpperRoute(r_spike.path) != prev_upper) ++phase_a_flips;
    prev_upper = isUpperRoute(r_spike.path);

    for (int k = 0; k < 4; ++k) {
      t += 0.2;
      cm.update(t, Eigen::Isometry3d::Identity(), T_og, 0.0, {}, &tg, true, false, false);
      const PlanResult r = planner.plan(start_xy, goal_xy, cm, t, &tg);
      EXPECT_EQ(r.status, "OK");
      const bool cur_upper = isUpperRoute(r.path);
      if (cur_upper != prev_upper) ++phase_a_flips;
      prev_upper = cur_upper;
    }
  }
  EXPECT_EQ(phase_a_flips, 0) << "Transient dynamic corridor clutter must not flip distinct routes!";

  // Phase B: with production 0.8s TTL, sustained 1.0s clutter pulses alternating with 1.4s clear intervals
  // over >20s. Even if an initial switch to the lower detour occurs, cooldown + ratcheting must prevent
  // rapid back-and-forth oscillation (observed 4 round-trips / 8 flips in 27s before fix).
  ccfg.obstacle_ttl_s = 0.8f;
  cm.configure(ccfg);
  int phase_b_flips = 0;
  double last_flip_t = -100.0;
  double min_flip_interval_s = 1e9;
  for (int cycle = 0; cycle < 8; ++cycle) {
    for (int k = 0; k < 5; ++k) {
      t += 0.2;
      cm.update(t, Eigen::Isometry3d::Identity(), T_og, 0.0, buildUpperClutterCloud(), &tg, true, false, true);
      const PlanResult r = planner.plan(start_xy, goal_xy, cm, t, &tg);
      const bool cur_upper = isUpperRoute(r.path);
      if (cur_upper != prev_upper) {
        ++phase_b_flips;
        if (last_flip_t > 0.0) min_flip_interval_s = std::min(min_flip_interval_s, t - last_flip_t);
        last_flip_t = t;
      }
      prev_upper = cur_upper;
    }
    for (int k = 0; k < 7; ++k) {
      t += 0.2;
      cm.update(t, Eigen::Isometry3d::Identity(), T_og, 0.0, {}, &tg, true, false, false);
      const PlanResult r = planner.plan(start_xy, goal_xy, cm, t, &tg);
      const bool cur_upper = isUpperRoute(r.path);
      if (cur_upper != prev_upper) {
        ++phase_b_flips;
        if (last_flip_t > 0.0) min_flip_interval_s = std::min(min_flip_interval_s, t - last_flip_t);
        last_flip_t = t;
      }
      prev_upper = cur_upper;
    }
  }
  EXPECT_LE(phase_b_flips, 2) << "Distinct routes must not oscillate back-and-forth across repeated cycles!";
  if (phase_b_flips >= 2) {
    EXPECT_GE(min_flip_interval_s, 3.5) << "Repeated route reversals must respect commitment cooldown!";
  }
}

// Regression: genuinely persistently blocked active path (>= block_confirm_s) must still reroute promptly
// with REROUTED_BLOCKED, even inside a post-switch commitment cooldown window.
TEST(NavEngineTest, PersistentlyBlockedRouteStillReroutesPromptly) {
  TerrainGrid tg;
  tg.createSynthetic(320, 240, 0.05f, 0.0f, 0.0f);  // 16m x 12m
  tg.setRect(4.6f, 2.6f, 11.4f, 6.8f, TERRAIN_OBSTACLE);
  tg.setRect(0.0f, 0.0f, 16.0f, 0.8f, TERRAIN_OBSTACLE);
  tg.setRect(0.0f, 8.6f, 16.0f, 12.0f, TERRAIN_OBSTACLE);

  CostmapConfig ccfg;
  ccfg.arena_length_m = 16.0f;
  ccfg.arena_width_m = 12.0f;
  ccfg.gimbal_height_m = 0.05f;
  ccfg.obstacle_ttl_s = 0.8f;

  LocalCostmap cm;
  cm.configure(ccfg);
  AlwaysPlanAStar planner;

  const Eigen::Vector2f start_xy(3.0f, 5.8f);
  const Eigen::Vector2f goal_xy(13.0f, 5.8f);
  const Eigen::Isometry3d T_og = pose2d(start_xy.x(), start_xy.y(), 0.0, 0.05);

  auto isUpperRoute = [](const std::vector<Eigen::Vector2f>& path) -> bool {
    for (const auto& p : path) {
      if (p.x() > 5.0f && p.x() < 11.0f && p.y() > 6.5f) return true;
    }
    return false;
  };
  auto isLowerRoute = [](const std::vector<Eigen::Vector2f>& path) -> bool {
    for (const auto& p : path) {
      if (p.x() > 5.0f && p.x() < 11.0f && p.y() < 2.8f) return true;
    }
    return false;
  };

  auto buildBlockBarricade = [&](float wx_center, float wy_lo, float wy_hi) {
    std::vector<Eigen::Vector3f> pts;
    for (float wx = wx_center - 0.15f; wx <= wx_center + 0.15f; wx += 0.05f) {
      for (float wy = wy_lo; wy <= wy_hi; wy += 0.05f) {
        for (int rep = 0; rep < 3; ++rep) {
          pts.emplace_back(wx - start_xy.x(), wy - start_xy.y(), 0.10f);
        }
      }
    }
    return pts;
  };

  // Step 1: initial clear path selects shorter upper corridor
  double t = 0.0;
  cm.update(t, Eigen::Isometry3d::Identity(), T_og, 0.0, {}, &tg, true, false, false);
  PlanResult r0 = planner.plan(start_xy, goal_xy, cm, t, &tg);
  ASSERT_TRUE(isUpperRoute(r0.path));

  // Step 2: enemy persistently blocks upper corridor ahead (within 4.5m of start_xy) for >= 0.30s
  bool rerouted_to_lower = false;
  for (int k = 0; k < 3; ++k) {
    t += 0.2;
    cm.update(t, Eigen::Isometry3d::Identity(), T_og, 0.0, buildBlockBarricade(4.8f, 6.8f, 8.6f), &tg, true, false,
              true);
    const PlanResult r = planner.plan(start_xy, goal_xy, cm, t, &tg);
    if (r.rerouted_around_block) {
      EXPECT_EQ(r.status, "REROUTED_BLOCKED");
      EXPECT_TRUE(isLowerRoute(r.path));
      rerouted_to_lower = true;
      break;
    }
  }
  EXPECT_TRUE(rerouted_to_lower) << "Persistently blocked upper corridor must prompt REROUTED_BLOCKED within ~0.4s!";

  // Step 3: wait for upper block TTL to expire (1.0s) while still inside 4.0s cooldown,
  // then persistently block the lower corridor -> must STILL reroute immediately back to upper!
  t += 1.0;
  cm.update(t, Eigen::Isometry3d::Identity(), T_og, 0.0, {}, &tg, true, false, false);
  const PlanResult r_clear = planner.plan(start_xy, goal_xy, cm, t, &tg);
  EXPECT_TRUE(isLowerRoute(r_clear.path)) << "Unblocked lower detour must hold during post-switch cooldown";

  bool rerouted_back_to_upper = false;
  for (int k = 0; k < 3; ++k) {
    t += 0.2;
    cm.update(t, Eigen::Isometry3d::Identity(), T_og, 0.0, buildBlockBarricade(4.2f, 0.8f, 2.8f), &tg, true, false,
              true);
    const PlanResult r = planner.plan(start_xy, goal_xy, cm, t, &tg);
    if (r.rerouted_around_block) {
      EXPECT_EQ(r.status, "REROUTED_BLOCKED");
      EXPECT_TRUE(isUpperRoute(r.path));
      rerouted_back_to_upper = true;
      break;
    }
  }
  EXPECT_TRUE(rerouted_back_to_upper)
      << "Persistently blocked active route must override cooldown and reroute promptly!";
}

// Finding 1: pending distinct-route confirmation must compare remaining geometry from closest waypoint to start_xy,
// so robot progress along the shared prefix does not reset cand_better_since_s_.
TEST(NavEngineTest, PendingDistinctCandidateConfirmationTracksRobotMovement) {
  TerrainGrid tg;
  tg.createSynthetic(320, 240, 0.05f, 0.0f, 0.0f);  // 16m x 12m
  // Shared entry chute x in [0.0, 4.2], y in [4.7, 6.5] before forking (1.4m gap) into Upper (y in [7.0, 8.8])
  // or Lower (y in [0.8, 2.5]) around central island x in [5.6, 11.2], y in [2.5, 7.0].
  tg.setRect(0.0f, 0.0f, 16.0f, 0.8f, TERRAIN_OBSTACLE);
  tg.setRect(0.0f, 8.8f, 16.0f, 12.0f, TERRAIN_OBSTACLE);
  tg.setRect(0.0f, 0.8f, 4.2f, 4.7f, TERRAIN_OBSTACLE);
  tg.setRect(0.0f, 6.5f, 4.2f, 8.8f, TERRAIN_OBSTACLE);
  tg.setRect(5.6f, 2.5f, 11.2f, 7.0f, TERRAIN_OBSTACLE);

  CostmapConfig ccfg;
  ccfg.arena_length_m = 16.0f;
  ccfg.arena_width_m = 12.0f;
  ccfg.gimbal_height_m = 0.05f;
  ccfg.obstacle_ttl_s = 0.8f;

  LocalCostmap cm;
  cm.configure(ccfg);
  AlwaysPlanAStar planner;

  const Eigen::Vector2f goal_xy(13.5f, 5.6f);
  auto isUpperRoute = [](const std::vector<Eigen::Vector2f>& path) -> bool {
    for (const auto& p : path) {
      if (p.x() > 5.8f && p.x() < 11.0f && p.y() > 6.5f) return true;
    }
    return false;
  };
  auto buildUpperClutterCloud = [&](const Eigen::Vector2f& sensor_xy) {
    std::vector<Eigen::Vector3f> pts;
    // Keep clutter within 6.0m LiDAR range and above pt_z_obs_min even from initial pos (1.5, 5.6)
    for (float wx = 5.2f; wx <= 6.8f; wx += 0.08f) {
      for (float wy : {7.50f, 7.55f, 7.60f, 8.15f, 8.20f, 8.25f}) {
        for (int rep = 0; rep < 3; ++rep) {
          pts.emplace_back(wx - sensor_xy.x(), wy - sensor_xy.y(), 0.15f);
        }
      }
    }
    return pts;
  };

  // t=0.0 at (1.5, 5.6): picks shorter upper corridor
  Eigen::Vector2f pos(1.5f, 5.6f);
  cm.update(0.0, Eigen::Isometry3d::Identity(), pose2d(pos.x(), pos.y(), 0.0, 0.05), 0.0, {}, &tg, true, false, false);
  const PlanResult r0 = planner.plan(pos, goal_xy, cm, 0.0, &tg);
  ASSERT_TRUE(isUpperRoute(r0.path));

  // Verify upper clutter at pos=(1.5, 5.6) makes lower detour win instantaneously
  {
    LocalCostmap cm_probe;
    cm_probe.configure(ccfg);
    cm_probe.update(0.2, Eigen::Isometry3d::Identity(), pose2d(pos.x(), pos.y(), 0.0, 0.05), 0.0,
                    buildUpperClutterCloud(pos), &tg, true, false, true);
    AlwaysPlanAStar probe_planner;
    ASSERT_FALSE(isUpperRoute(probe_planner.plan(pos, goal_xy, cm_probe, 0.2, &tg).path));
  }

  // t=0.2 at (1.5, 5.6): upper clutter starts pending confirmation for lower detour (cand_better_since_s_ = 0.2)
  cm.update(0.2, Eigen::Isometry3d::Identity(), pose2d(pos.x(), pos.y(), 0.0, 0.05), 0.0, buildUpperClutterCloud(pos),
            &tg, true, false, true);
  const PlanResult r1 = planner.plan(pos, goal_xy, cm, 0.2, &tg);
  EXPECT_TRUE(isUpperRoute(r1.path));

  // t=0.6: robot has advanced +1.9m (> distinct_route_deviation_m = 1.5m) down the shared entry chute to (3.4, 5.6).
  // Remaining candidate geometry matches pending_cand_path_, so cand_better_since_s_ must NOT reset.
  pos = Eigen::Vector2f(3.4f, 5.6f);
  cm.update(0.6, Eigen::Isometry3d::Identity(), pose2d(pos.x(), pos.y(), 0.0, 0.05), 0.0, buildUpperClutterCloud(pos),
            &tg, true, false, true);
  const PlanResult r2 = planner.plan(pos, goal_xy, cm, 0.6, &tg);
  EXPECT_TRUE(isUpperRoute(r2.path));

  // t=0.8 (0.8 - 0.2 = 0.60s >= distinct_reroute_confirm_s): robot at (3.8, 5.6) confirms lower detour promptly!
  pos = Eigen::Vector2f(3.8f, 5.6f);
  cm.update(0.8, Eigen::Isometry3d::Identity(), pose2d(pos.x(), pos.y(), 0.0, 0.05), 0.0, buildUpperClutterCloud(pos),
            &tg, true, false, true);
  const PlanResult r3 = planner.plan(pos, goal_xy, cm, 0.8, &tg);
  EXPECT_FALSE(isUpperRoute(r3.path))
      << "Consumed prefix from robot movement must not reset pending candidate confirmation!";
}

// Finding 2: a confirmed_blocked switch (including same-corridor detour) must clear any stale pending
// distinct candidate & confirmation timer so a later distinct candidate cannot switch prematurely.
TEST(NavEngineTest, ConfirmedBlockedSameCorridorSwitchClearsPendingCandidate) {
  TerrainGrid tg;
  tg.createSynthetic(320, 240, 0.05f, 0.0f, 0.0f);  // 16m x 12m
  // Wide 3.0m upper corridor y in [6.2, 9.2] allows same-corridor detour around a narrow centerline block,
  // while central island x in [4.6, 11.4], y in [2.6, 6.2] separates the lower detour y in [0.8, 2.6].
  tg.setRect(4.6f, 2.6f, 11.4f, 6.2f, TERRAIN_OBSTACLE);
  tg.setRect(0.0f, 0.0f, 16.0f, 0.8f, TERRAIN_OBSTACLE);
  tg.setRect(0.0f, 9.2f, 16.0f, 12.0f, TERRAIN_OBSTACLE);

  CostmapConfig ccfg;
  ccfg.arena_length_m = 16.0f;
  ccfg.arena_width_m = 12.0f;
  ccfg.gimbal_height_m = 0.05f;
  ccfg.obstacle_ttl_s = 0.35f;  // Sidewall clutter expires before t=0.6 while centerline block is refreshed

  LocalCostmap cm;
  cm.configure(ccfg);
  AlwaysPlanAStar planner;

  const Eigen::Vector2f start_xy(3.0f, 7.7f);
  const Eigen::Vector2f goal_xy(13.0f, 5.8f);
  const Eigen::Isometry3d T_og = pose2d(start_xy.x(), start_xy.y(), 0.0, 0.05);

  auto isUpperRoute = [](const std::vector<Eigen::Vector2f>& path) -> bool {
    for (const auto& p : path) {
      if (p.x() > 5.0f && p.x() < 11.0f && p.y() > 6.2f) return true;
    }
    return false;
  };
  auto buildCenterlineBlockOnly = [&]() {
    std::vector<Eigen::Vector3f> pts;
    for (float wx = 5.0f; wx <= 5.2f; wx += 0.05f) {
      for (float wy = 7.45f; wy <= 7.95f; wy += 0.05f) {
        for (int rep = 0; rep < 3; ++rep) {
          pts.emplace_back(wx - start_xy.x(), wy - start_xy.y(), 0.10f);
        }
      }
    }
    return pts;
  };
  auto buildWideUpperPinchWithCenterBlock = [&]() {
    auto pts = buildCenterlineBlockOnly();
    for (float wx = 5.0f; wx <= 9.0f; wx += 0.10f) {
      for (float wy : {6.70f, 6.75f, 7.10f, 7.15f, 8.25f, 8.30f, 8.65f, 8.70f}) {
        for (int rep = 0; rep < 3; ++rep) {
          pts.emplace_back(wx - start_xy.x(), wy - start_xy.y(), 0.10f);
        }
      }
    }
    return pts;
  };

  // t=0.0: clear -> active_path_ follows upper centerline y~7.7
  cm.update(0.0, Eigen::Isometry3d::Identity(), T_og, 0.0, {}, &tg, true, false, false);
  const PlanResult r0 = planner.plan(start_xy, goal_xy, cm, 0.0, &tg);
  ASSERT_TRUE(isUpperRoute(r0.path));

  // t=0.2: wide pinch + centerline block -> cand_path prefers lower detour (sets pending_cand_path_=Lower,
  // cand_better_since_s_=0.2) while centerline block starts blocked_since_s_=0.2.
  cm.update(0.2, Eigen::Isometry3d::Identity(), T_og, 0.0, buildWideUpperPinchWithCenterBlock(), &tg, true, false, true);
  const PlanResult r1 = planner.plan(start_xy, goal_xy, cm, 0.2, &tg);
  ASSERT_TRUE(isUpperRoute(r1.path));

  // t=0.4: keep centerline block alive (no pinch) -> blocked_since_s_ stays 0.2
  cm.update(0.4, Eigen::Isometry3d::Identity(), T_og, 0.0, buildCenterlineBlockOnly(), &tg, true, false, true);
  const PlanResult r2 = planner.plan(start_xy, goal_xy, cm, 0.4, &tg);
  ASSERT_TRUE(isUpperRoute(r2.path));

  // t=0.6: pinch TTL expired, centerline block confirmed (>=0.30s) -> confirmed_blocked switches to same-corridor
  // upper detour (!is_distinct). Must clear stale pending_cand_path_ / cand_better_since_s_!
  cm.update(0.6, Eigen::Isometry3d::Identity(), T_og, 0.0, buildCenterlineBlockOnly(), &tg, true, false, true);
  const PlanResult r3 = planner.plan(start_xy, goal_xy, cm, 0.6, &tg);
  ASSERT_TRUE(r3.rerouted_around_block);
  ASSERT_EQ(r3.status, "REROUTED_BLOCKED");
  ASSERT_TRUE(isUpperRoute(r3.path));

  // t=0.8: upper pinch reappears (0.8 - 0.2 = 0.60s since stale t=0.2!). Because t=0.6 cleared the stale
  // pending candidate, t=0.8 must NOT switch prematurely; it needs a fresh 0.60s confirmation window.
  cm.update(0.8, Eigen::Isometry3d::Identity(), T_og, 0.0, buildWideUpperPinchWithCenterBlock(), &tg, true, false, true);
  const PlanResult r4 = planner.plan(start_xy, goal_xy, cm, 0.8, &tg);
  EXPECT_TRUE(isUpperRoute(r4.path))
      << "Stale pending candidate before confirmed_blocked switch must not trigger premature reroute!";
}

// Finding 3: clock rewind / replay loop must reset distinct_switch_count_ and pending confirmation state
// so cooldown restarts from its initial backoff rather than remaining ratcheted.
TEST(NavEngineTest, ClockRewindResetsDistinctSwitchBackoffToInitialCooldown) {
  TerrainGrid tg;
  tg.createSynthetic(320, 240, 0.05f, 0.0f, 0.0f);  // 16m x 12m
  tg.setRect(4.6f, 2.6f, 11.4f, 6.8f, TERRAIN_OBSTACLE);
  tg.setRect(0.0f, 0.0f, 16.0f, 0.8f, TERRAIN_OBSTACLE);
  tg.setRect(0.0f, 8.6f, 16.0f, 12.0f, TERRAIN_OBSTACLE);

  CostmapConfig ccfg;
  ccfg.arena_length_m = 16.0f;
  ccfg.arena_width_m = 12.0f;
  ccfg.gimbal_height_m = 0.05f;
  ccfg.obstacle_ttl_s = 0.45f;

  LocalCostmap cm;
  cm.configure(ccfg);
  AlwaysPlanAStar planner;

  const Eigen::Vector2f start_xy(3.0f, 7.7f);
  const Eigen::Vector2f goal_xy(13.0f, 5.8f);
  const Eigen::Isometry3d T_og = pose2d(start_xy.x(), start_xy.y(), 0.0, 0.05);

  auto isUpperRoute = [](const std::vector<Eigen::Vector2f>& path) -> bool {
    for (const auto& p : path) {
      if (p.x() > 5.0f && p.x() < 11.0f && p.y() > 6.5f) return true;
    }
    return false;
  };
  auto buildUpperClutterCloud = [&]() {
    std::vector<Eigen::Vector3f> pts;
    for (float wx = 4.8f; wx <= 8.8f; wx += 0.10f) {
      for (float wy : {7.25f, 7.30f, 8.10f, 8.15f}) {
        for (int rep = 0; rep < 3; ++rep) {
          pts.emplace_back(wx - start_xy.x(), wy - start_xy.y(), 0.10f);
        }
      }
    }
    return pts;
  };

  // Run 1: switch Upper -> Lower at t=0.8 (count=1), then wait 4.0s cooldown + 0.6s confirm -> Lower -> Upper at t=5.6 (count=2, 8.0s ratcheted cooldown).
  cm.update(0.0, Eigen::Isometry3d::Identity(), T_og, 0.0, {}, &tg, true, false, false);
  ASSERT_TRUE(isUpperRoute(planner.plan(start_xy, goal_xy, cm, 0.0, &tg).path));

  for (double t = 0.2; t <= 0.81; t += 0.2) {
    cm.update(t, Eigen::Isometry3d::Identity(), T_og, 0.0, buildUpperClutterCloud(), &tg, true, false, true);
    planner.plan(start_xy, goal_xy, cm, t, &tg);
  }
  ASSERT_FALSE(isUpperRoute(planner.plan(start_xy, goal_xy, cm, 0.8, &tg).path));

  for (double t = 1.4; t <= 5.61; t += 0.2) {
    cm.update(t, Eigen::Isometry3d::Identity(), T_og, 0.0, {}, &tg, true, false, false);
    planner.plan(start_xy, goal_xy, cm, t, &tg);
  }
  ASSERT_TRUE(isUpperRoute(planner.plan(start_xy, goal_xy, cm, 5.6, &tg).path));

  // Clock rewind back to t=0.0 (replay loop): must reset distinct_switch_count_ back to 0.
  LocalCostmap cm2;
  cm2.configure(ccfg);
  cm2.update(0.0, Eigen::Isometry3d::Identity(), T_og, 0.0, {}, &tg, true, false, false);
  ASSERT_TRUE(isUpperRoute(planner.plan(start_xy, goal_xy, cm2, 0.0, &tg).path));

  // Switch Upper -> Lower at t=0.8 again (cooldown should be initial 4.0s, NOT ratcheted 8.0s).
  for (double t = 0.2; t <= 0.81; t += 0.2) {
    cm2.update(t, Eigen::Isometry3d::Identity(), T_og, 0.0, buildUpperClutterCloud(), &tg, true, false, true);
    planner.plan(start_xy, goal_xy, cm2, t, &tg);
  }
  ASSERT_FALSE(isUpperRoute(planner.plan(start_xy, goal_xy, cm2, 0.8, &tg).path));

  // Clear upper corridor past initial 4.0s cooldown + 0.6s confirm (by t=5.6 < 0.8+8.0=8.8s):
  // proves cooldown restarted from 4.0s rather than remaining ratcheted at 8.0s!
  bool switched_back_upper = false;
  for (double t = 1.4; t <= 5.81; t += 0.2) {
    cm2.update(t, Eigen::Isometry3d::Identity(), T_og, 0.0, {}, &tg, true, false, false);
    const PlanResult r = planner.plan(start_xy, goal_xy, cm2, t, &tg);
    if (isUpperRoute(r.path)) {
      switched_back_upper = true;
      break;
    }
  }
  EXPECT_TRUE(switched_back_upper)
      << "Clock rewind must reset distinct_switch_count_ so cooldown restarts from initial 4.0s!";
}

// Finding 4: tracked default config and NavEngine::loadConfigYaml wire the three anti-oscillation planner settings.
TEST(NavEngineTest, LoadConfigYamlWiresPlannerAntiOscillationSettings) {
  const std::filesystem::path tmp_yaml =
      std::filesystem::temp_directory_path() / "test_sentry_nav_planner_policy.yaml";
  {
    std::ofstream ofs(tmp_yaml);
    ASSERT_TRUE(ofs.is_open());
    ofs << "planner:\n"
        << "  replan_rate_hz: 5.0\n"
        << "  reroute_hysteresis_ratio: 0.20\n"
        << "  block_confirm_s: 0.35\n"
        << "  distinct_route_deviation_m: 2.25\n"
        << "  distinct_reroute_confirm_s: 0.95\n"
        << "  reroute_cooldown_s: 6.5\n";
  }

  NavEngine eng;
  std::string err;
  ASSERT_TRUE(eng.loadConfigYaml(tmp_yaml.string(), &err)) << err;
  std::filesystem::remove(tmp_yaml);

  EXPECT_FLOAT_EQ(eng.config().planner.reroute_hysteresis_ratio, 0.20f);
  EXPECT_FLOAT_EQ(eng.config().planner.block_confirm_s, 0.35f);
  EXPECT_FLOAT_EQ(eng.config().planner.distinct_route_deviation_m, 2.25f);
  EXPECT_FLOAT_EQ(eng.config().planner.distinct_reroute_confirm_s, 0.95f);
  EXPECT_FLOAT_EQ(eng.config().planner.reroute_cooldown_s, 6.5f);
}

// Regression for t=71-73s impact velocity divergence:
// Anomalous/large reverse velocity estimate (e.g. -2.9 m/s spike after impact) must NOT lock MPPI step-0
// into driving opposite to the path and slamming into the rear wall.
TEST(NavEngineTest, AnomalousLargeReverseVelocityDoesNotLockMppiDriveCommand) {
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 10.0f;
  cfg.arena_width_m = 10.0f;
  cfg.costmap.arena_length_m = 10.0f;
  cfg.costmap.arena_width_m = 10.0f;
  cfg.costmap.gimbal_height_m = 0.05f;
  eng.configure(cfg);
  eng.terrain().createSynthetic(200, 200, 0.05f, 0.0f, 0.0f);

  // 1. Cruise northward (+Y) first so last_vel_cmd_ is established northward
  NavStepInput in;
  in.T_odom_gimbal = pose2d(5.0, 4.5, 0.0);
  in.has_goal = true;
  in.goal_xy = Eigen::Vector2f(5.0f, 9.0f);
  in.has_new_cloud = false;
  for (int i = 0; i < 10; ++i) {
    in.now_s = 1.0 + i * 0.02;
    const NavStepOutput out = eng.step(in);
    in.vel_map = Eigen::Vector2f(out.vx_gimbal, out.vy_gimbal);
  }
  ASSERT_GT(in.vel_map.y(), 0.8f);

  // 2. Inject severe post-impact negative velocity spike (-2.9 m/s southward while path is +Y):
  //    drive command must stay northward (+Y), never locked to -2.2 m/s, then recover smoothly!
  for (int i = 0; i < 10; ++i) {
    in.now_s = 1.2 + i * 0.02;
    in.vel_map = Eigen::Vector2f(-0.4f, -2.9f);
    const NavStepOutput out = eng.step(in);
    EXPECT_GT(out.vy_gimbal, 0.5f) << "Tick " << i << ": anomalous -2.9 m/s spike locked MPPI backward!";
  }
  for (int i = 0; i < 8; ++i) {
    in.now_s = 1.4 + i * 0.02;
    const NavStepOutput out = eng.step(in);
    in.vel_map = Eigen::Vector2f(out.vx_gimbal, out.vy_gimbal);
    EXPECT_GT(out.vy_gimbal, 0.35f);
  }
  EXPECT_GT(in.vel_map.y(), 1.2f) << "Failed to recover cruise speed after spike cleared!";

  // 3. Blocked-at-wall sequence: real measured velocity is 0.0 for several ticks (must NOT latch
  //    last_vel_cmd_ forever!), then goal turns sideways (+X) -> must cleanly accelerate +X from 0!
  for (int i = 0; i < 8; ++i) {
    in.now_s = 1.6 + i * 0.02;
    in.vel_map = Eigen::Vector2f::Zero();
    eng.step(in);
  }
  in.goal_xy = Eigen::Vector2f(9.0f, 4.5f);
  NavStepOutput side_out;
  for (int i = 0; i < 8; ++i) {
    in.now_s = 1.8 + i * 0.02;
    side_out = eng.step(in);
    in.vel_map = Eigen::Vector2f(side_out.vx_gimbal, side_out.vy_gimbal);
  }
  EXPECT_GT(side_out.vx_gimbal, 0.6f) << "Blocked-at-wall latched anchor instead of recovering from physical 0 vel!";
  EXPECT_LT(std::abs(side_out.vy_gimbal), 0.25f);

  // 4. Trusted/corrupted opposing velocities (-0.70 m/s and -1.80 m/s):
  //    - Neither leaves sustained reverse drive (vy < 0) across ticks
  //    - Large opposing speed (-1.80 m/s) must NOT allow a huge sideways/forward vmax jump on step 0!
  //    - Recovers back to +Y cruise once velocity recovers.
  auto checkOpposingSequence = [&](float v_opp) {
    NavEngine eng_opp;
    eng_opp.configure(cfg);
    eng_opp.terrain().createSynthetic(200, 200, 0.05f, 0.0f, 0.0f);
    NavStepInput op_in;
    op_in.T_odom_gimbal = pose2d(5.0, 4.5, 0.0);
    op_in.has_goal = true;
    op_in.goal_xy = Eigen::Vector2f(5.0f, 9.0f);
    op_in.has_new_cloud = false;
    for (int i = 0; i < 6; ++i) {
      op_in.now_s = 1.0 + i * 0.02;
      op_in.vel_map = Eigen::Vector2f(0.0f, v_opp);
      const NavStepOutput out = eng_opp.step(op_in);
      EXPECT_GE(out.vy_gimbal, -0.05f) << "v_opp=" << v_opp << " tick=" << i << " stayed in reverse!";
      EXPECT_LE(out.vy_gimbal, 0.30f) << "v_opp=" << v_opp << " tick=" << i << " made huge jump above brake cap!";
      EXPECT_LE(std::abs(out.vx_gimbal), 0.25f) << "Huge sideways jump from opposing step0!";
    }
    NavStepOutput rec_out;
    for (int i = 0; i < 10; ++i) {
      op_in.now_s = 1.2 + i * 0.02;
      rec_out = eng_opp.step(op_in);
      op_in.vel_map = Eigen::Vector2f(rec_out.vx_gimbal, rec_out.vy_gimbal);
    }
    EXPECT_GT(rec_out.vy_gimbal, 0.9f) << "Failed to recover cruise speed after opposing sequence v_opp=" << v_opp;
  };
  checkOpposingSequence(-0.70f);
  checkOpposingSequence(-1.80f);
}

// Regression for field border / exterior unknown / vertical cliff hard safety:
// - Exterior TERRAIN_UNKNOWN & out-of-arena bounds must enforce hard safety even when goal is outside arena.
// - Interior TERRAIN_UNKNOWN islands must stay optimistically passable (soft unknown cost).
// - Real RMUC north edge (15.8, 14.3) must stay bounded inside arena even under out-of-bounds goal.
TEST(NavEngineTest, FieldBorderAndExteriorUnknownEnforceHardSafetyWhileInteriorUnknownStaysPassable) {
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 10.0f;
  cfg.arena_width_m = 6.0f;
  cfg.costmap.arena_length_m = 10.0f;
  cfg.costmap.arena_width_m = 6.0f;
  cfg.costmap.gimbal_height_m = 0.05f;
  eng.configure(cfg);

  eng.terrain().createSynthetic(200, 120, 0.05f, 0.0f, 0.0f);
  // Exterior unknown band along east edge (x >= 9.0) + interior unknown island (x in [4.0, 5.0], y in [2.5, 3.5])
  eng.terrain().setRect(9.0f, 0.0f, 10.0f, 6.0f, TERRAIN_UNKNOWN);
  eng.terrain().setRect(4.0f, 2.5f, 5.0f, 3.5f, TERRAIN_UNKNOWN);

  NavStepInput in;
  in.now_s = 1.0;
  in.T_odom_gimbal = pose2d(2.0, 3.0, 0.0);
  in.has_goal = true;
  in.goal_xy = Eigen::Vector2f(7.5f, 3.0f);
  in.has_new_cloud = false;
  eng.step(in);

  int ci = 0, ri = 0, ce = 0, re = 0;
  ASSERT_TRUE(eng.costmap().worldToCell(4.5f, 3.0f, ci, ri));
  ASSERT_TRUE(eng.costmap().worldToCell(9.5f, 3.0f, ce, re));
  EXPECT_FALSE(eng.costmap().isCellHardSafetyOccupied(ci, ri))
      << "Interior TERRAIN_UNKNOWN island must remain optimistically passable!";
  EXPECT_FALSE(eng.costmap().isCellOccupied(ci, ri, false));
  EXPECT_TRUE(eng.costmap().isCellHardSafetyOccupied(ce, re))
      << "Exterior TERRAIN_UNKNOWN connected to arena edge must be hard safety boundary!";
  EXPECT_LT(eng.costmap().hardSafetySignedDistance(11.0f, 3.0f), -1.0f)
      << "Out-of-map ESDF must decrease linearly instead of clamping positive!";

  // Command an out-of-arena goal (11.5, 3.0) from (8.0, 3.0): must NOT abort and must NOT cross x = 9.0!
  Eigen::Vector2f pos(8.0f, 3.0f);
  Eigen::Vector2f vel(0.0f, 0.0f);
  in.goal_xy = Eigen::Vector2f(11.5f, 3.0f);
  for (int i = 0; i < 80; ++i) {
    in.now_s = 2.0 + i * 0.02;
    in.T_odom_gimbal = pose2d(pos.x(), pos.y(), 0.0);
    in.vel_map = vel;
    const NavStepOutput out = eng.step(in);
    EXPECT_NE(out.nav_state, "ABORT");
    vel = 0.7f * vel + 0.3f * Eigen::Vector2f(out.vx_gimbal, out.vy_gimbal);
    pos += vel * 0.02f;
  }
  EXPECT_LT(pos.x(), 8.80f) << "Robot must stop safely inside exterior unknown border (x < 9.0)!";
  EXPECT_GE(eng.costmap().hardSafetyClearance(pos.x(), pos.y(), 0.0f, 1.57f), -0.02f);

  // Also verify RMUC north step edge near (15.8, 14.3): out-of-bounds goal (15.8, 15.8) never drives off edge!
  const std::string terrain_bin = "maps/rmuc/RMUC2027_V1.0.0_terrain/terrain.bin";
  if (std::filesystem::exists(terrain_bin)) {
    NavEngine rmuc_eng;
    NavEngineConfig rcfg;
    rcfg.arena_length_m = 28.1f;
    rcfg.arena_width_m = 16.1f;
    rcfg.costmap.arena_length_m = 28.1f;
    rcfg.costmap.arena_width_m = 16.1f;
    rcfg.costmap.gimbal_height_m = 0.05f;
    rmuc_eng.configure(rcfg);
    std::string err;
    ASSERT_TRUE(rmuc_eng.loadTerrainBin(terrain_bin, &err)) << err;

    Eigen::Vector2f rpos(15.8f, 14.0f);
    Eigen::Vector2f rvel(0.0f, 0.0f);
    NavStepInput rin;
    rin.has_goal = true;
    rin.goal_xy = Eigen::Vector2f(15.8f, 15.8f);
    rin.has_new_cloud = false;
    for (int i = 0; i < 80; ++i) {
      rin.now_s = 1.0 + i * 0.02;
      rin.T_odom_gimbal = pose2d(rpos.x(), rpos.y(), 0.0, 0.36);
      rin.vel_map = rvel;
      const NavStepOutput out = rmuc_eng.step(rin);
      rvel = 0.7f * rvel + 0.3f * Eigen::Vector2f(out.vx_gimbal, out.vy_gimbal);
      rpos += rvel * 0.02f;
    }
    EXPECT_LT(rpos.y(), 14.50f) << "Robot must stay safely inside RMUC north edge (y < 14.70)!";
  }
}

// Regression for t=96-104s ESCAPE_STUCK blind open-loop pulse:
// If clearance worsens or approaches a wall/hard safety border during ESCAPE_STUCK, the pulse
// must cancel immediately on that tick and re-solve safely via MPPI.
TEST(NavEngineTest, EscapeStuckAbortsImmediatelyWhenClearanceWorsensAndResolvesViaMppi) {
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 10.0f;
  cfg.arena_width_m = 6.0f;
  cfg.costmap.arena_length_m = 10.0f;
  cfg.costmap.arena_width_m = 6.0f;
  cfg.costmap.gimbal_height_m = 0.05f;
  cfg.stuck_check_window_s = 1.5f;
  cfg.stuck_escape_duration_s = 0.9f;
  eng.configure(cfg);

  eng.terrain().createSynthetic(200, 120, 0.05f, 0.0f, 0.0f);
  eng.terrain().setRect(0.0f, 4.5f, 10.0f, 6.0f, TERRAIN_OBSTACLE);

  NavStepInput in;
  in.T_odom_gimbal = pose2d(5.0, 3.8, 0.0);
  in.has_goal = true;
  in.goal_xy = Eigen::Vector2f(5.0f, 1.0f);
  in.has_new_cloud = false;

  // Hold fixed past stuck_check_window_s to trigger ESCAPE_STUCK
  NavStepOutput esc_out;
  for (int i = 0; i <= 80; ++i) {
    in.now_s = 1.0 + i * 0.02;
    esc_out = eng.step(in);
    if (esc_out.nav_state == "ESCAPE_STUCK") break;
  }
  ASSERT_EQ(esc_out.nav_state, "ESCAPE_STUCK");

  // Now simulate robot suddenly placed right against/inside the north obstacle (y = 4.18, cl < -0.02):
  // ESCAPE_STUCK must cancel IMMEDIATELY on this very tick (instead of finishing 0.9s blind pulse)!
  in.now_s += 0.02;
  in.T_odom_gimbal = pose2d(5.0, 4.18, 0.0);
  const NavStepOutput abort_out = eng.step(in);
  EXPECT_EQ(abort_out.nav_state, "NAVIGATING")
      << "Worsened/negative clearance during ESCAPE_STUCK must cancel pulse immediately and re-solve!";
  EXPECT_LT(abort_out.vy_gimbal, 0.0f) << "Re-solved MPPI command must steer southward away from north wall!";
}

TEST(NavEngineTest, ClimbableStepsAndSoftStepHighAreNotHardSafetyDropsWhileFlatCliffIsHard) {
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 10.0f;
  cfg.arena_width_m = 6.0f;
  cfg.costmap.arena_length_m = 10.0f;
  cfg.costmap.arena_width_m = 6.0f;
  cfg.costmap.gimbal_height_m = 0.05f;
  eng.configure(cfg);

  eng.terrain().createSynthetic(200, 120, 0.05f, 0.0f, 0.0f);
  // 1. Climbable steps STEP_L1 / STEP_L2 with >= 16cm drops must NEVER trigger hard safety!
  eng.terrain().setRect(1.0f, 1.0f, 3.0f, 2.0f, TERRAIN_FLAT, 0.60f);
  eng.terrain().setRect(1.0f, 2.0f, 3.0f, 3.0f, TERRAIN_STEP_L1, 0.35f);
  eng.terrain().setRect(1.0f, 3.0f, 3.0f, 4.0f, TERRAIN_STEP_L2, 0.15f);
  // 2. Soft-nogo STEP_HIGH must remain soft nogo, NOT hard safety!
  eng.terrain().setRect(4.0f, 2.0f, 5.5f, 3.5f, TERRAIN_STEP_HIGH, 0.60f);
  // 3. Unguarded sheer FLAT -> FLAT cliff (>= 0.16m drop) MUST become hard safety!
  eng.terrain().setRect(6.5f, 1.5f, 8.5f, 3.0f, TERRAIN_FLAT, 0.45f);
  eng.terrain().setRect(6.5f, 3.0f, 8.5f, 4.5f, TERRAIN_FLAT, 0.10f);
  // 4. Exterior UNKNOWN north border (simulating RMUC north rim) MUST be hard safety!
  eng.terrain().setRect(0.0f, 5.5f, 10.0f, 6.0f, TERRAIN_UNKNOWN, 0.0f);

  NavStepInput in;
  in.now_s = 1.0;
  in.T_odom_gimbal = pose2d(2.0, 1.5, 0.0);
  in.has_goal = true;
  in.goal_xy = Eigen::Vector2f(8.0f, 4.0f);
  in.has_new_cloud = false;
  eng.step(in);

  auto checkHard = [&](float wx, float wy) -> bool {
    int c = 0, r = 0;
    EXPECT_TRUE(eng.costmap().worldToCell(wx, wy, c, r));
    return eng.costmap().isCellHardSafetyOccupied(c, r);
  };
  // Climbable L1/L2 step transitions (y=2.025 and y=3.025) & STEP_HIGH borders: NOT hard unsafe
  EXPECT_FALSE(checkHard(2.0f, 2.025f)) << "TERRAIN_STEP_L1 drop misclassified as hard safety!";
  EXPECT_FALSE(checkHard(2.0f, 3.025f)) << "TERRAIN_STEP_L2 drop misclassified as hard safety!";
  EXPECT_FALSE(checkHard(4.75f, 2.025f)) << "TERRAIN_STEP_HIGH drop misclassified as hard safety!";
  int cs = 0, rs = 0;
  ASSERT_TRUE(eng.costmap().worldToCell(4.75f, 2.75f, cs, rs));
  EXPECT_TRUE(eng.costmap().isCellSoftNoGo(cs, rs));

  // Unguarded FLAT->FLAT cliff & north exterior border: MUST be hard unsafe!
  EXPECT_TRUE(checkHard(7.5f, 3.025f)) << "Unguarded FLAT->FLAT cliff missing from hard safety!";
  EXPECT_TRUE(checkHard(5.0f, 5.75f)) << "North exterior unknown edge missing from hard safety!";
}

TEST(NavEngineTest, SampleEsdfArenaBoundaryIsContinuousAndConservativeAtEdgesAndCorners) {
  NavEngine eng;
  NavEngineConfig cfg;
  // Use odd-aligned dimensions (like 1123*0.025=28.075m) so grid cells don't center on boundary
  cfg.arena_length_m = 10.025f;
  cfg.arena_width_m = 6.025f;
  cfg.costmap.arena_length_m = 10.025f;
  cfg.costmap.arena_width_m = 6.025f;
  cfg.costmap.gimbal_height_m = 0.05f;
  eng.configure(cfg);
  eng.terrain().createSynthetic(401, 241, 0.025f, 0.0f, 0.0f);  // span [0, 10.025] x [0, 6.025]

  NavStepInput in;
  in.now_s = 1.0;
  in.T_odom_gimbal = pose2d(5.0, 3.0, 0.0);
  in.has_goal = true;
  in.goal_xy = Eigen::Vector2f(8.0f, 3.0f);
  in.has_new_cloud = false;
  eng.step(in);

  // Sweep across east boundary x = 10.025m and verify continuity + monotonicity + <= 0 at/outside border!
  const float xmax = 10.025f;
  const float ymax = 6.025f;
  const float xs[] = {xmax - 0.10f, xmax - 0.02f, xmax - 0.002f, xmax, xmax + 0.002f, xmax + 0.02f, xmax + 0.30f};
  float prev_sd = 1e9f;
  float prev_hsd = 1e9f;
  for (float x : xs) {
    const float sd = eng.costmap().signedDistance(x, 3.0f);
    const float hsd = eng.costmap().hardSafetySignedDistance(x, 3.0f);
    EXPECT_LE(sd, prev_sd + 1e-4f) << "Non-monotonic boundary signedDistance at x=" << x;
    EXPECT_LE(hsd, prev_hsd + 1e-4f) << "Non-monotonic boundary hardSafetySignedDistance at x=" << x;
    if (x >= xmax - 1e-6f) {
      EXPECT_LE(sd, 1e-5f) << "Positive signedDistance on/outside boundary x=" << x;
      EXPECT_LE(hsd, 1e-5f) << "Positive hardSafetySignedDistance on/outside boundary x=" << x;
    }
    prev_sd = sd;
    prev_hsd = hsd;
  }
  EXPECT_LT(std::abs(eng.costmap().signedDistance(xmax - 0.002f, 3.0f) -
                     eng.costmap().signedDistance(xmax + 0.002f, 3.0f)), 0.01f)
      << "Discontinuity crossing east arena edge!";
  EXPECT_LT(std::abs(eng.costmap().hardSafetySignedDistance(xmax - 0.002f, 3.0f) -
                     eng.costmap().hardSafetySignedDistance(xmax + 0.002f, 3.0f)), 0.01f);

  // Corner continuity & conservative Euclidean exterior falloff
  EXPECT_LE(eng.costmap().hardSafetySignedDistance(xmax, ymax), 1e-5f);
  EXPECT_LT(std::abs(eng.costmap().hardSafetySignedDistance(xmax - 0.002f, ymax - 0.002f) -
                     eng.costmap().hardSafetySignedDistance(xmax + 0.002f, ymax + 0.002f)), 0.01f);
  const float corner_sd = eng.costmap().hardSafetySignedDistance(xmax + 0.30f, ymax + 0.40f);
  EXPECT_LE(corner_sd, -0.50f + 1e-4f);
  EXPECT_GE(corner_sd, -0.58f);
}

TEST(NavEngineTest, EscapeStuckMatchesResidualSpinFootprintAndChecksHardMinProgress) {
  // 1. Residual spin sweep in SLOPE_ALIGN must inflate footprint just like MPPI
  {
    NavEngine eng;
    NavEngineConfig cfg;
    cfg.arena_length_m = 10.0f;
    cfg.arena_width_m = 6.0f;
    cfg.costmap.arena_length_m = 10.0f;
    cfg.costmap.arena_width_m = 6.0f;
    cfg.costmap.gimbal_height_m = 0.05f;
    cfg.stuck_check_window_s = 1.5f;
    eng.configure(cfg);
    eng.terrain().createSynthetic(200, 120, 0.05f, 0.0f, 0.0f);
    // Slope band enters SLOPE_ALIGN; wall is at y >= 4.00 (0.36m from y=3.64: > 0.297m square, < 0.420m spin circle)
    eng.terrain().setRect(0.0f, 2.0f, 10.0f, 4.0f, TERRAIN_SLOPE, 0.0f, 1e6f, 0.0f);
    eng.terrain().setRect(0.0f, 4.0f, 10.0f, 6.0f, TERRAIN_OBSTACLE);

    NavStepInput in;
    in.T_odom_gimbal = pose2d(5.0, 3.64, 0.0);
    in.has_goal = true;
    in.goal_xy = Eigen::Vector2f(8.0f, 2.50f);
    in.spin_rate_radps = 12.5f;  // High residual spin -> spin_sweep = pi/2 (R_circ = 0.420m)
    in.has_new_cloud = false;
    NavStepOutput esc_out;
    for (int i = 0; i <= 80; ++i) {
      in.now_s = 1.0 + i * 0.02;
      esc_out = eng.step(in);
      if (esc_out.nav_state == "ESCAPE_STUCK") break;
    }
    ASSERT_EQ(esc_out.nav_state, "ESCAPE_STUCK");
    EXPECT_EQ(esc_out.passage_mode, PassageMode::SLOPE_ALIGN);
    EXPECT_LT(esc_out.min_clearance_m, 0.0f)
        << "ESCAPE_STUCK ignored residual spin sweep in 3-DOF mode (used 0 instead of MPPI sweep)!";
  }

  // 2. Starting in hard safety collision: candidate crossing a hard cliff ridge whose endpoint improves
  //    must STILL be rejected if intermediate hard_min worsens; only genuine monotonic progress is picked!
  {
    NavEngine eng;
    NavEngineConfig cfg;
    cfg.arena_length_m = 10.0f;
    cfg.arena_width_m = 6.0f;
    cfg.costmap.arena_length_m = 10.0f;
    cfg.costmap.arena_width_m = 6.0f;
    cfg.costmap.gimbal_height_m = 0.05f;
    cfg.stuck_check_window_s = 1.5f;
    cfg.stuck_escape_duration_s = 0.9f;
    eng.configure(cfg);
    eng.terrain().createSynthetic(200, 120, 0.05f, 0.0f, 0.0f);
    // Flat->Flat cliff edge spanning y >= 3.10 -> hard_safety_occ_ strip at y in [3.10, 3.15],
    // wait: north is elevated shelf (0.45m) vs south (0.0m): crossing north crosses the cliff edge!
    // Create a thin elevated terrace [3.10, 3.15] that drops back to 0.0m, OR put a narrow ridge at y in [3.10, 3.25]:
    // Wait: drop detector requires 2 sustained cells (>= 0.10m) on both sides -> ridge y in [3.10, 3.30] (0.45m)
    // drops onto [2.80, 3.10] (0.0m) AND [3.30, 3.60] (0.0m), placing hard_safety_occ_ rows at y=3.075 and y=3.325,
    // wait: for 0.15m thin barrier only edge cell y=3.075 is hard -> at (5.0, 2.92):
    //   North +Y (0.48m -> 3.40): intermediate crosses y=3.075 (hard_min = -0.42 < cur -0.25), end 3.40 recovers!
    //   South -Y (0.48m -> 2.44): hard_min > cur_hard_cl!
    eng.terrain().setRect(0.0f, 3.10f, 10.0f, 3.25f, TERRAIN_FLAT, 0.45f);
    eng.terrain().setRect(0.0f, 3.25f, 10.0f, 6.0f, TERRAIN_FLAT, 0.0f);

    NavStepInput in;
    in.T_odom_gimbal = pose2d(5.0, 2.90, 0.0);
    in.has_goal = true;
    in.goal_xy = Eigen::Vector2f(5.0f, 5.0f);  // Goal is North (crosses cliff!)
    in.has_new_cloud = false;

    NavStepOutput esc_out;
    for (int i = 0; i <= 80; ++i) {
      in.now_s = 1.0 + i * 0.02;
      esc_out = eng.step(in);
      if (esc_out.nav_state == "ESCAPE_STUCK") break;
    }
    ASSERT_EQ(esc_out.nav_state, "ESCAPE_STUCK");
    // Tick 0 respects physical slew limit (-0.08 m/s southward), then ramps past -0.20 m/s within 4 ticks.
    EXPECT_LT(esc_out.vy_gimbal, -0.05f);
    for (int k = 0; k < 4; ++k) {
      in.now_s += 0.02;
      esc_out = eng.step(in);
      ASSERT_EQ(esc_out.nav_state, "ESCAPE_STUCK");
    }
    EXPECT_LT(esc_out.vy_gimbal, -0.2f)
        << "ESCAPE_STUCK must reject crossing through cliff where intermediate hard_min worsens and escape southward!";

    // 3. During active southward ESCAPE_STUCK, if sudden drift puts robot north of the hard cliff
    //    where southward intermediate sweep moves deeper toward cliff center, abort IMMEDIATELY!
    in.now_s += 0.02;
    in.T_odom_gimbal = pose2d(5.0, 3.40, 0.0);
    const NavStepOutput abort_out = eng.step(in);
    EXPECT_EQ(abort_out.nav_state, "NAVIGATING")
        << "Intermediate hard_cl regression during active ESCAPE_STUCK must cancel immediately!";
  }
}

TEST(NavEngineTest, OdomFreshnessHelperHandlesUnreceivedFreshTimeoutAndInvalid) {
  const auto unrx = evaluateOdomFreshness(false, 0.0, 0.5);
  EXPECT_FALSE(unrx.fresh);
  EXPECT_FALSE(unrx.ever_received);

  const auto zero_age = evaluateOdomFreshness(true, 0.0, 0.5);
  EXPECT_TRUE(zero_age.fresh);
  EXPECT_TRUE(zero_age.ever_received);
  EXPECT_DOUBLE_EQ(zero_age.age_s, 0.0);

  const auto at_boundary = evaluateOdomFreshness(true, 0.5, 0.5);
  EXPECT_TRUE(at_boundary.fresh);

  const auto past_boundary = evaluateOdomFreshness(true, 0.5001, 0.5);
  EXPECT_FALSE(past_boundary.fresh);
  EXPECT_TRUE(past_boundary.ever_received);

  const auto invalid_timeout = evaluateOdomFreshness(true, 0.1, 0.0);
  EXPECT_FALSE(invalid_timeout.fresh);

  const auto t0 = std::chrono::steady_clock::now();
  const auto steady_fresh = evaluateOdomFreshness(true, t0, t0 + std::chrono::milliseconds(150), 0.5);
  EXPECT_TRUE(steady_fresh.fresh);
  const auto steady_stale = evaluateOdomFreshness(true, t0, t0 + std::chrono::milliseconds(550), 0.5);
  EXPECT_FALSE(steady_stale.fresh);
}

TEST(NavEngineTest, StaleOrUnreceivedOdomZerosCmdVelSuppressesStuckAndResumes) {
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 8.0f;
  cfg.arena_width_m = 6.0f;
  cfg.costmap.arena_length_m = 8.0f;
  cfg.costmap.arena_width_m = 6.0f;
  cfg.stuck_check_window_s = 1.0f;
  eng.configure(cfg);
  eng.terrain().createSynthetic(160, 120, 0.05f, 0.0f, 0.0f);

  NavStepInput in;
  in.T_odom_gimbal = pose2d(1.0, 3.0, 0.0);
  in.has_goal = true;
  in.goal_xy = Eigen::Vector2f(6.0f, 3.0f);
  in.has_new_cloud = false;

  // 1. Before any odom arrives: explicit zero velocity, no TX lock, no ESCAPE_STUCK even > 2s
  in.has_odom = false;
  in.odom_fresh = false;
  for (int i = 0; i < 110; ++i) {
    in.now_s = 1.0 + i * 0.02;
    const NavStepOutput out = eng.step(in);
    EXPECT_FLOAT_EQ(out.vx_gimbal, 0.0f);
    EXPECT_FLOAT_EQ(out.vy_gimbal, 0.0f);
    EXPECT_FLOAT_EQ(out.wr_radps, 0.0f);
    EXPECT_FALSE(out.pause_tx_for_lock);
    EXPECT_FALSE(out.pause_match_update);
    EXPECT_EQ(out.nav_state, "IDLE");
  }

  // 2. Odom arrives fresh -> immediately plans and drives toward goal
  in.has_odom = true;
  in.odom_fresh = true;
  in.now_s += 0.02;
  const NavStepOutput fresh_out = eng.step(in);
  EXPECT_EQ(fresh_out.nav_state, "NAVIGATING");
  EXPECT_GT(std::hypot(fresh_out.vx_gimbal, fresh_out.vy_gimbal), 0.1f);

  // 3. Odom goes stale with frozen pose for > stuck_check_window_s -> zero cmd_vel, no ESCAPE_STUCK!
  in.odom_fresh = false;
  for (int i = 0; i < 100; ++i) {
    in.now_s += 0.02;
    const NavStepOutput stale_out = eng.step(in);
    EXPECT_FLOAT_EQ(stale_out.vx_gimbal, 0.0f);
    EXPECT_FLOAT_EQ(stale_out.vy_gimbal, 0.0f);
    EXPECT_FLOAT_EQ(stale_out.wr_radps, 0.0f);
    EXPECT_FALSE(stale_out.pause_tx_for_lock);
    EXPECT_FALSE(stale_out.pause_match_update);
    EXPECT_EQ(stale_out.nav_state, "IDLE");
  }

  // 4. Fresh odom resumes -> immediately navigates without triggering false stuck escape
  in.odom_fresh = true;
  in.now_s += 0.02;
  const NavStepOutput resumed_out = eng.step(in);
  EXPECT_EQ(resumed_out.nav_state, "NAVIGATING");
  EXPECT_GT(std::hypot(resumed_out.vx_gimbal, resumed_out.vy_gimbal), 0.1f);
}

TEST(NavEngineTest, LoadConfigYamlReadsOdomTimeout) {
  const auto path = std::filesystem::temp_directory_path() / "sentry_nav_odom_timeout_cfg.yaml";
  {
    std::ofstream ofs(path);
    ofs << "controller:\n"
        << "  odom_timeout_s: 0.35\n";
  }
  NavEngine eng;
  std::string err;
  ASSERT_TRUE(eng.loadConfigYaml(path.string(), &err)) << err;
  EXPECT_NEAR(eng.config().odom_timeout_s, 0.35f, 1e-5f);
  std::filesystem::remove(path);
}

// Tunnel traversal > 15s while stuck inside a tunnel must:
// 1) NOT stay folded forever,
// 2) keep TUNNEL_DUCK safely while backing out of the tunnel mouth (never stand up under lintel!),
// 3) once clear of the tunnel, soft-ban ONLY this failed tunnel, stand up (FREE_CRUISE), and replan an alternate route!
TEST(NavEngineTest, TunnelTimeoutInsideTunnelRetreatsBansAndReroutesAlternatePath) {
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 12.0f;
  cfg.arena_width_m = 10.0f;
  cfg.costmap.arena_length_m = 12.0f;
  cfg.costmap.arena_width_m = 10.0f;
  cfg.tunnel_timeout_s = 15.0f;
  cfg.tunnel_ban_duration_s = 30.0f;
  cfg.tunnel_ban_cost = 60.0f;
  eng.configure(cfg);

  // Dividing wall at x in [5.0, 6.0] with:
  // - South shortcut tunnel at y in [2.6, 3.4] (direct path from (2.5, 3.0) to (9.0, 3.0))
  // - North open alternate corridor at y in [6.8, 9.2]
  eng.terrain().createSynthetic(240, 200, 0.05f, 0.0f, 0.0f);
  eng.terrain().setRect(5.0f, 0.0f, 6.0f, 2.55f, TERRAIN_OBSTACLE);
  eng.terrain().setRect(5.0f, 3.45f, 6.0f, 6.75f, TERRAIN_OBSTACLE);
  eng.terrain().setRect(5.0f, 2.60f, 6.0f, 3.40f, TERRAIN_TUNNEL, 0.0f, 0.25f, 0.0f);
  eng.terrain().rebuildTunnelTrigger(cfg.tunnel_trigger_margin_m);
  eng.terrain().rebuildTunnelDuck(cfg.tunnel_duck_margin_m);

  NavStepInput in;
  in.now_s = 1.0;
  in.has_goal = true;
  in.goal_xy = Eigen::Vector2f(9.0f, 3.0f);
  in.has_new_cloud = false;

  // 1. Start strictly outside the tunnel on the west side -> records pre-entry safe retreat anchor.
  in.T_odom_gimbal = pose2d(3.2, 3.0, 0.0);
  const NavStepOutput pre = eng.step(in);
  EXPECT_EQ(pre.passage_mode, PassageMode::FREE_CRUISE);
  EXPECT_FALSE(pre.tunnel_retreating);

  // 2. Move inside the tunnel at (5.4, 3.0) and stall there.
  in.now_s = 2.0;
  in.T_odom_gimbal = pose2d(5.4, 3.0, 0.0);
  NavStepOutput out = eng.step(in);
  EXPECT_EQ(out.passage_mode, PassageMode::TUNNEL_DUCK);
  EXPECT_FALSE(out.tunnel_retreating);
  EXPECT_EQ(out.tunnel_timeout_count, 0);

  // Advance 14.5s (below 15s threshold) -> must NOT yet trigger tunnel retreat.
  for (int i = 0; i < 145; ++i) {
    in.now_s += 0.1;
    out = eng.step(in);
  }
  EXPECT_FALSE(out.tunnel_retreating);
  EXPECT_EQ(out.tunnel_timeout_count, 0);
  EXPECT_EQ(out.passage_mode, PassageMode::TUNNEL_DUCK);

  // Advance past 15.0s -> must trigger TUNNEL_RETREAT while staying ducked and commanding -X back out!
  for (int i = 0; i < 10; ++i) {
    in.now_s += 0.1;
    out = eng.step(in);
    if (out.tunnel_retreating) break;
  }
  ASSERT_TRUE(out.tunnel_retreating);
  EXPECT_EQ(out.tunnel_timeout_count, 1);
  EXPECT_EQ(out.passage_mode, PassageMode::TUNNEL_DUCK)
      << "Must stay ducked while still inside the tunnel during retreat!";
  EXPECT_EQ(out.yaw_mode, YAW_TUNNEL_DUCK);
  EXPECT_EQ(out.nav_state, "TUNNEL_RETREAT");
  EXPECT_LT(out.vx_gimbal, -0.05f) << "Retreat must command backing out (-X) toward safe entrance!";

  // 3. Simulate backing out to (3.8, 3.0), which is completely outside tunnel_duck + chassis + hysteresis.
  in.now_s += 0.1;
  in.T_odom_gimbal = pose2d(3.8, 3.0, 0.0);
  in.vel_map = Eigen::Vector2f(-0.5f, 0.0f);
  const NavStepOutput after_exit = eng.step(in);
  EXPECT_FALSE(after_exit.tunnel_retreating);
  EXPECT_EQ(after_exit.passage_mode, PassageMode::FREE_CRUISE)
      << "Once clear of failed tunnel and rerouted onto open corridor, robot must stand up!";
  EXPECT_EQ(after_exit.yaw_mode, YAW_FREE_SPIN);
  EXPECT_EQ(after_exit.nav_state, "NAVIGATING");

  // Verify the newly planned path takes the north open corridor (y > 6.5) and completely avoids TERRAIN_TUNNEL!
  ASSERT_GE(after_exit.plan.path.size(), 2u);
  float max_y = -1e9f;
  int tunnel_pts = 0;
  for (const auto& pt : after_exit.plan.path) {
    max_y = std::max(max_y, pt.y());
    if (eng.terrain().labelAt(pt.x(), pt.y()) == TERRAIN_TUNNEL) ++tunnel_pts;
  }
  EXPECT_EQ(tunnel_pts, 0) << "Rerouted path must avoid the banned failed tunnel!";
  EXPECT_GT(max_y, 6.5f) << "Rerouted path must detour via the north open corridor!";
}

// Stalled outside the tunnel mouth in path-lookahead TUNNEL_DUCK (> 15s) should immediately ban the tunnel,
// stand up, and reroute via the alternate corridor without unnecessary extra backing up.
TEST(NavEngineTest, TunnelTimeoutOutsideMouthBansAndReroutesImmediately) {
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 12.0f;
  cfg.arena_width_m = 10.0f;
  cfg.costmap.arena_length_m = 12.0f;
  cfg.costmap.arena_width_m = 10.0f;
  cfg.tunnel_timeout_s = 15.0f;
  eng.configure(cfg);

  eng.terrain().createSynthetic(240, 200, 0.05f, 0.0f, 0.0f);
  eng.terrain().setRect(5.0f, 0.0f, 6.0f, 2.55f, TERRAIN_OBSTACLE);
  eng.terrain().setRect(5.0f, 3.45f, 6.0f, 6.75f, TERRAIN_OBSTACLE);
  eng.terrain().setRect(5.0f, 2.60f, 6.0f, 3.40f, TERRAIN_TUNNEL, 0.0f, 0.25f, 0.0f);
  eng.terrain().rebuildTunnelTrigger(cfg.tunnel_trigger_margin_m);
  eng.terrain().rebuildTunnelDuck(cfg.tunnel_duck_margin_m);

  // Place robot at x=3.95 (outside full exit margin 5.0 - 0.45 - 0.297 - 0.25 = 4.003, yet within 0.75m lookahead
  // of tunnel_duck at x=4.55 so path-lookahead puts it into TUNNEL_DUCK!).
  NavStepInput in;
  in.now_s = 1.0;
  in.T_odom_gimbal = pose2d(3.95, 3.0, 0.0);
  in.has_goal = true;
  in.goal_xy = Eigen::Vector2f(9.0f, 3.0f);
  in.has_new_cloud = false;

  NavStepOutput out = eng.step(in);
  ASSERT_EQ(out.passage_mode, PassageMode::TUNNEL_DUCK);
  ASSERT_TRUE(eng.terrain().bodyCompletelyOutsideTunnel(
      3.95f, 3.0f, 0.5f * cfg.costmap.chassis_width_m + cfg.tunnel_exit_hysteresis_m));

  for (int i = 0; i < 155; ++i) {
    in.now_s += 0.1;
    out = eng.step(in);
    if (out.tunnel_timeout_count > 0) break;
  }
  ASSERT_EQ(out.tunnel_timeout_count, 1);
  EXPECT_FALSE(out.tunnel_retreating);
  EXPECT_EQ(out.passage_mode, PassageMode::FREE_CRUISE);
  float max_y = -1e9f;
  for (const auto& pt : out.plan.path) {
    max_y = std::max(max_y, pt.y());
    EXPECT_NE(eng.terrain().labelAt(pt.x(), pt.y()), TERRAIN_TUNNEL);
  }
  EXPECT_GT(max_y, 6.5f);
}

// Connected-component tunnel ban must only penalize the single failed tunnel, leaving a second distinct
// tunnel completely available as the alternate route!
TEST(NavEngineTest, TunnelBanOnlyAffectsFailedTunnelNotOtherTunnel) {
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 12.0f;
  cfg.arena_width_m = 10.0f;
  cfg.costmap.arena_length_m = 12.0f;
  cfg.costmap.arena_width_m = 10.0f;
  cfg.tunnel_timeout_s = 15.0f;
  eng.configure(cfg);

  // Full dividing wall at x in [5.0, 6.0] with TWO separate tunnels:
  // - South tunnel: y in [2.6, 3.4]
  // - North tunnel: y in [6.6, 7.4]
  eng.terrain().createSynthetic(240, 200, 0.05f, 0.0f, 0.0f);
  eng.terrain().setRect(5.0f, 0.0f, 6.0f, 2.55f, TERRAIN_OBSTACLE);
  eng.terrain().setRect(5.0f, 3.45f, 6.0f, 6.55f, TERRAIN_OBSTACLE);
  eng.terrain().setRect(5.0f, 7.45f, 6.0f, 10.0f, TERRAIN_OBSTACLE);
  eng.terrain().setRect(5.0f, 2.60f, 6.0f, 3.40f, TERRAIN_TUNNEL, 0.0f, 0.25f, 0.0f);
  eng.terrain().setRect(5.0f, 6.60f, 6.0f, 7.40f, TERRAIN_TUNNEL, 0.0f, 0.25f, 0.0f);
  eng.terrain().rebuildTunnelTrigger(cfg.tunnel_trigger_margin_m);
  eng.terrain().rebuildTunnelDuck(cfg.tunnel_duck_margin_m);

  NavStepInput in;
  in.now_s = 1.0;
  in.T_odom_gimbal = pose2d(3.2, 3.0, 0.0);
  in.has_goal = true;
  in.goal_xy = Eigen::Vector2f(9.0f, 3.0f);
  in.has_new_cloud = false;
  eng.step(in);

  // Fail inside south tunnel (>15s) -> retreat -> exit south tunnel at (3.8, 3.0)
  in.now_s = 2.0;
  in.T_odom_gimbal = pose2d(5.4, 3.0, 0.0);
  NavStepOutput out = eng.step(in);
  for (int i = 0; i < 160; ++i) {
    in.now_s += 0.1;
    out = eng.step(in);
    if (out.tunnel_retreating) break;
  }
  ASSERT_TRUE(out.tunnel_retreating);

  in.now_s += 0.1;
  in.T_odom_gimbal = pose2d(3.8, 3.0, 0.0);
  const NavStepOutput rerouted = eng.step(in);
  EXPECT_FALSE(rerouted.tunnel_retreating);
  EXPECT_EQ(rerouted.passage_mode, PassageMode::FREE_CRUISE);

  bool used_north_tunnel = false;
  bool used_south_tunnel = false;
  for (const auto& pt : rerouted.plan.path) {
    if (eng.terrain().labelAt(pt.x(), pt.y()) == TERRAIN_TUNNEL) {
      if (pt.y() > 5.0f) used_north_tunnel = true;
      else used_south_tunnel = true;
    }
  }
  EXPECT_FALSE(used_south_tunnel) << "Failed south tunnel must be avoided!";
  EXPECT_TRUE(used_north_tunnel) << "Distinct north tunnel must remain open and be selected as alternate route!";
}

TEST(NavEngineTest, TunnelTimeoutPausesOnLockOrStaleOdomAndLoadsYamlConfig) {
  const auto path = std::filesystem::temp_directory_path() / "sentry_nav_tunnel_timeout_cfg.yaml";
  {
    std::ofstream ofs(path);
    ofs << "passage:\n"
        << "  tunnel_timeout_s: 12.5\n"
        << "  tunnel_ban_duration_s: 45.0\n"
        << "  tunnel_ban_cost: 75.0\n"
        << "  tunnel_retreat_timeout_s: 6.5\n";
  }
  NavEngine eng;
  std::string err;
  ASSERT_TRUE(eng.loadConfigYaml(path.string(), &err)) << err;
  EXPECT_NEAR(eng.config().tunnel_timeout_s, 12.5f, 1e-5f);
  EXPECT_NEAR(eng.config().tunnel_ban_duration_s, 45.0f, 1e-5f);
  EXPECT_NEAR(eng.config().tunnel_ban_cost, 75.0f, 1e-5f);
  EXPECT_NEAR(eng.config().tunnel_retreat_timeout_s, 6.5f, 1e-5f);
  std::filesystem::remove(path);

  // Verify lock / stale odom pauses the tunnel timeout accumulator
  NavEngineConfig cfg = eng.config();
  cfg.arena_length_m = 10.0f;
  cfg.arena_width_m = 6.0f;
  cfg.costmap.arena_length_m = 10.0f;
  cfg.costmap.arena_width_m = 6.0f;
  cfg.tunnel_timeout_s = 15.0f;
  eng.configure(cfg);
  eng.terrain().createSynthetic(200, 120, 0.05f, 0.0f, 0.0f);
  eng.terrain().setRect(4.5f, 2.6f, 5.5f, 3.4f, TERRAIN_TUNNEL, 0.0f, 0.25f, 0.0f);
  eng.terrain().rebuildTunnelTrigger(cfg.tunnel_trigger_margin_m);
  eng.terrain().rebuildTunnelDuck(cfg.tunnel_duck_margin_m);

  NavStepInput in;
  in.now_s = 1.0;
  in.T_odom_gimbal = pose2d(5.0, 3.0, 0.0);
  in.has_goal = true;
  in.goal_xy = Eigen::Vector2f(8.5f, 3.0f);
  in.has_new_cloud = false;
  eng.step(in);

  // Accumulate 2.0s normally
  for (int i = 0; i < 20; ++i) {
    in.now_s += 0.1;
    eng.step(in);
  }
  // Lock for 20.0s -> must NOT advance tunnel_duck_elapsed_s or trigger timeout!
  in.emergency_locked = true;
  in.now_s += 20.0;
  const NavStepOutput locked_out = eng.step(in);
  EXPECT_EQ(locked_out.nav_state, "EMERGENCY_LOCKED");
  EXPECT_LT(locked_out.tunnel_duck_elapsed_s, 3.0f);
  EXPECT_EQ(locked_out.tunnel_timeout_count, 0);

  // Unlock and step once -> elapsed must stay ~2.0s, NOT jump to 22.0s!
  in.emergency_locked = false;
  in.now_s += 0.1;
  const NavStepOutput resumed = eng.step(in);
  EXPECT_LT(resumed.tunnel_duck_elapsed_s, 3.0f);
  EXPECT_FALSE(resumed.tunnel_retreating);
  EXPECT_EQ(resumed.tunnel_timeout_count, 0);
}

// End-to-end 50Hz closed-loop kinematic verification:
// Robot enters tunnel -> physically blocked inside for >15s -> triggers TUNNEL_RETREAT -> backs out under MPPI
// control while staying ducked -> clears tunnel, bans it, stands up, detours via north corridor, and reaches goal!
TEST(NavEngineTest, TunnelTimeoutClosedLoopRetreatAndDetourReachesGoal) {
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 12.0f;
  cfg.arena_width_m = 10.0f;
  cfg.costmap.arena_length_m = 12.0f;
  cfg.costmap.arena_width_m = 10.0f;
  cfg.tunnel_timeout_s = 15.0f;
  cfg.tunnel_ban_duration_s = 30.0f;
  cfg.tunnel_ban_cost = 60.0f;
  eng.configure(cfg);

  eng.terrain().createSynthetic(240, 200, 0.05f, 0.0f, 0.0f);
  eng.terrain().setRect(5.0f, 0.0f, 6.0f, 2.55f, TERRAIN_OBSTACLE);
  eng.terrain().setRect(5.0f, 3.45f, 6.0f, 6.75f, TERRAIN_OBSTACLE);
  eng.terrain().setRect(5.0f, 2.60f, 6.0f, 3.40f, TERRAIN_TUNNEL, 0.0f, 0.25f, 0.0f);
  eng.terrain().rebuildTunnelTrigger(cfg.tunnel_trigger_margin_m);
  eng.terrain().rebuildTunnelDuck(cfg.tunnel_duck_margin_m);

  Eigen::Vector2f pos(3.2f, 3.0f);
  Eigen::Vector2f vel(0.0f, 0.0f);
  float yaw_b = 0.0f;
  const float dt = 0.02f;
  double t = 0.0;

  bool entered_retreat = false;
  bool stood_up_after_retreat = false;
  bool reached_goal = false;
  float max_y_visited = 0.0f;
  bool stood_up_while_inside_tunnel = false;

  for (int step_i = 0; step_i < 1600; ++step_i) {
    t += dt;
    NavStepInput in;
    in.now_s = t;
    in.T_odom_gimbal = pose2d(pos.x(), pos.y(), 0.0);
    in.vel_map = vel;
    in.yaw_enc_rad = -yaw_b;
    in.has_goal = true;
    in.goal_xy = Eigen::Vector2f(9.0f, 3.0f);
    in.has_new_cloud = false;

    const NavStepOutput out = eng.step(in);
    if (out.tunnel_retreating) entered_retreat = true;
    if (entered_retreat && !out.tunnel_retreating && out.passage_mode == PassageMode::FREE_CRUISE) {
      stood_up_after_retreat = true;
    }
    if (eng.terrain().labelAt(pos.x(), pos.y()) == TERRAIN_TUNNEL &&
        out.passage_mode != PassageMode::TUNNEL_DUCK) {
      stood_up_while_inside_tunnel = true;
    }
    if (out.nav_state == "HOLDING_GOAL") {
      reached_goal = true;
      break;
    }

    // Simulate physical blockage inside tunnel (x >= 5.35 blocked from advancing +X) until robot retreats!
    Eigen::Vector2f cmd_v(out.vx_gimbal, out.vy_gimbal);
    Eigen::Vector2f next_pos = pos + cmd_v * dt;
    if (next_pos.y() > 2.4f && next_pos.y() < 3.6f && pos.x() < 5.45f && next_pos.x() > 5.35f) {
      next_pos.x() = 5.35f;
      cmd_v.x() = 0.0f;
    }
    // Enforce simple wall collision against prior static obstacles
    if (eng.terrain().labelAt(next_pos.x(), next_pos.y()) != TERRAIN_OBSTACLE) {
      pos = next_pos;
      vel = cmd_v;
    } else {
      vel.setZero();
    }
    yaw_b += out.wr_radps * dt;
    max_y_visited = std::max(max_y_visited, pos.y());
  }

  EXPECT_TRUE(entered_retreat) << "Blocked tunnel traversal > 15s must enter TUNNEL_RETREAT!";
  EXPECT_FALSE(stood_up_while_inside_tunnel) << "Must never stand up while physically under tunnel lintel!";
  EXPECT_TRUE(stood_up_after_retreat) << "Must stand up into FREE_CRUISE once clear of failed tunnel!";
  EXPECT_GT(max_y_visited, 6.8f) << "Robot must detour through north alternate corridor after retreat!";
  EXPECT_TRUE(reached_goal) << "Robot must reach final goal (9.0, 3.0) via alternate route; ended at ("
                            << pos.x() << ", " << pos.y() << ")";
}

// Regression from RMUL 3V3 real_car_bag replay:
// 1) Two-sided narrow corridor hysteresis (+0.10m = 2 ESDF cells) + 0.45s exit dwell timer must eliminate
//    10Hz real-LiDAR boundary chatter between SLOPE_ALIGN and FREE_CRUISE.
TEST(NavEngineTest, NarrowCorridorHysteresisAndDwellRejectLidarJitter) {
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 10.0f;
  cfg.arena_width_m = 8.0f;
  cfg.costmap.arena_length_m = 10.0f;
  cfg.costmap.arena_width_m = 8.0f;
  cfg.slope_exit_confirm_s = 0.45f;
  eng.configure(cfg);

  auto& tg = eng.terrain();
  tg.createSynthetic(200, 160, 0.05f, 0.0f, 0.0f);
  // Two-sided narrow chute spanning full arena width at x in [3.5, 5.5], y in [3.58, 4.42] (0.84m wide < 2*(0.42+0.04)=0.92m).
  tg.setRect(3.5f, 0.0f, 5.5f, 3.58f, TERRAIN_OBSTACLE, 0.0f, 0.0f, 0.0f);
  tg.setRect(3.5f, 4.42f, 5.5f, 8.0f, TERRAIN_OBSTACLE, 0.0f, 0.0f, 0.0f);

  // 1. Approach mouth at x=2.90, y=4.00 with goal through chute -> must enter SLOPE_ALIGN
  NavStepOutput out;
  for (int i = 0; i < 6; ++i) {
    NavStepInput in;
    in.now_s = 1.0 + i * 0.05;
    in.T_odom_gimbal = pose2d(2.90, 4.00, 0.0);
    in.has_goal = true;
    in.goal_xy = Eigen::Vector2f(7.0f, 4.0f);
    in.has_new_cloud = false;
    out = eng.step(in);
  }
  ASSERT_EQ(out.passage_mode, PassageMode::SLOPE_ALIGN);

  // 2. Brief boundary jitter (e.g. 0.25s clear pulse < 0.45s confirm_s) must NOT flicker back to FREE_CRUISE
  int flickers = 0;
  for (int i = 0; i < 12; ++i) {
    NavStepInput in;
    in.now_s = 1.35 + i * 0.05;
    // Oscillate around the lookahead boundary: 5 ticks clear (0.25s), then back inside
    const float x = (i < 5) ? 1.50f : 2.90f;
    in.T_odom_gimbal = pose2d(x, 4.00, 0.0);
    in.has_goal = true;
    in.goal_xy = Eigen::Vector2f(7.0f, 4.0f);
    in.has_new_cloud = false;
    out = eng.step(in);
    if (out.passage_mode != PassageMode::SLOPE_ALIGN) ++flickers;
  }
  EXPECT_EQ(flickers, 0) << "Brief <0.45s clear glitches at narrow-chute mouth must not chatter SLOPE_ALIGN!";

  // 3. Sustained open-space driving (>= 0.55s > 0.45s) must cleanly exit back to FREE_CRUISE
  for (int i = 0; i < 12; ++i) {
    NavStepInput in;
    in.now_s = 2.00 + i * 0.05;
    in.T_odom_gimbal = pose2d(1.20, 4.00, 0.0);
    in.has_goal = true;
    in.goal_xy = Eigen::Vector2f(1.20f, 1.0f);
    in.has_new_cloud = false;
    out = eng.step(in);
  }
  EXPECT_EQ(out.passage_mode, PassageMode::FREE_CRUISE)
      << "Sustained open-space dwell (>0.45s) must exit SLOPE_ALIGN cleanly!";
}

// Regression from RMUL 3V3 real_car_bag Test 5:
// If robot hugged an outer wall (sd < r_circ) right before entering a tunnel, TUNNEL_RETREAT must reject
// that wall-hugging cell and pick a connected spin-clear outside-tunnel retreat point (plan.status == "OK").
TEST(NavEngineTest, TunnelRetreatRejectsWallHuggingAnchorForSpinClearExit) {
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 8.0f;
  cfg.arena_width_m = 12.0f;
  cfg.costmap.arena_length_m = 8.0f;
  cfg.costmap.arena_width_m = 12.0f;
  cfg.tunnel_timeout_s = 5.0f;
  eng.configure(cfg);

  auto& tg = eng.terrain();
  tg.createSynthetic(160, 240, 0.05f, 0.0f, 0.0f);
  // Outer left arena wall along x in [0.0, 0.25]
  tg.setRect(0.0f, 0.0f, 0.25f, 12.0f, TERRAIN_OBSTACLE, 0.0f, 0.0f, 0.0f);
  // Pillar to the right of Tunnel #1 at x in [1.10, 2.20], y in [3.10, 3.90]
  tg.setRect(1.10f, 3.10f, 2.20f, 3.90f, TERRAIN_OBSTACLE, 0.0f, 0.0f, 0.0f);
  // Tunnel #1 along x in [0.30, 1.05], y in [3.10, 3.90]
  tg.setRect(0.30f, 3.10f, 1.05f, 3.90f, TERRAIN_TUNNEL, 0.0f, 0.25f, static_cast<float>(M_PI * 0.5));
  tg.rebuildTunnelTrigger(cfg.tunnel_trigger_margin_m);
  tg.rebuildTunnelDuck(cfg.tunnel_duck_margin_m);

  // 1. Robot starts hugging left outer wall at (0.45, 5.20): only 0.20m from wall (sd=0.20 < r_circ=0.42m!)
  for (int i = 0; i < 4; ++i) {
    NavStepInput in;
    in.now_s = 0.5 + i * 0.05;
    in.T_odom_gimbal = pose2d(0.45, 5.20, 0.0);
    in.has_goal = true;
    in.goal_xy = Eigen::Vector2f(0.65f, 1.50f);
    in.has_new_cloud = false;
    eng.step(in);
  }

  // 2. Robot moves into Tunnel #1 at (0.65, 3.70) and stalls past tunnel_timeout_s (5.0s)
  NavStepOutput out;
  for (int i = 0; i <= 260; ++i) {
    NavStepInput in;
    in.now_s = 1.0 + i * 0.02;
    in.T_odom_gimbal = pose2d(0.65, 3.70, 0.0);
    in.has_goal = true;
    in.goal_xy = Eigen::Vector2f(0.65f, 1.50f);
    in.has_new_cloud = false;
    out = eng.step(in);
    if (out.tunnel_retreating) break;
  }
  ASSERT_TRUE(out.tunnel_retreating);
  EXPECT_EQ(out.nav_state, "TUNNEL_RETREAT");
  EXPECT_FALSE(out.plan.goal_in_obstacle)
      << "Retreat target must not land in a wall-hugging obstacle-margin cell! status=" << out.plan.status
      << " eff_goal=(" << out.plan.effective_goal.x() << ", " << out.plan.effective_goal.y() << ")";
  EXPECT_EQ(out.plan.status, "OK");
  EXPECT_GT(out.plan.effective_goal.x(), 0.65f)
      << "Retreat target should step clear of the left wall (x<=0.25) with full spin clearance!";
}

TEST(NavEngineTest, TunnelEntryFoldGateHoldsAlignsBrakesAndReleasesOnFolded) {
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 12.0f;
  cfg.arena_width_m = 8.0f;
  cfg.costmap.arena_length_m = 12.0f;
  cfg.costmap.arena_width_m = 8.0f;
  cfg.require_fold_feedback = true;
  cfg.tunnel_fold_gate_margin_m = 0.25f;
  eng.configure(cfg);

  auto& tg = eng.terrain();
  tg.createSynthetic(240, 160, 0.05f, 0.0f, 0.0f);
  tg.setRect(5.0f, 0.0f, 6.0f, 3.55f, TERRAIN_OBSTACLE);
  tg.setRect(5.0f, 4.45f, 6.0f, 8.0f, TERRAIN_OBSTACLE);
  tg.setRect(5.0f, 3.60f, 6.0f, 4.40f, TERRAIN_TUNNEL, 0.0f, 0.25f, 0.0f);
  tg.rebuildTunnelTrigger(cfg.tunnel_trigger_margin_m);
  tg.rebuildTunnelDuck(cfg.tunnel_duck_margin_m);

  // 1. At gate standoff (x=4.40, d_lintel≈0.60m < gate_standoff 0.67m) with misaligned yaw_base=-0.4 rad:
  //    must hold translation=0, keep YAW_TUNNEL_DUCK, align wr>0, and NEVER trigger ESCAPE_STUCK for >2s!
  NavStepInput in;
  in.has_goal = true;
  in.goal_xy = Eigen::Vector2f(9.0f, 4.0f);
  in.has_new_cloud = false;
  in.T_odom_gimbal = pose2d(4.40, 4.0, 0.0);
  in.yaw_enc_rad = 0.40f;  // yaw_base = -0.40 rad

  // 1a. Missing fold feedback with require_fold_feedback=true -> must gate!
  in.has_fold_state = false;
  in.now_s = 1.0;
  const NavStepOutput offline_out = eng.step(in);
  EXPECT_EQ(offline_out.passage_mode, PassageMode::TUNNEL_DUCK);
  EXPECT_EQ(offline_out.yaw_mode, YAW_TUNNEL_DUCK);
  EXPECT_EQ(offline_out.nav_state, "WAITING_FOLD");
  EXPECT_TRUE(offline_out.waiting_for_fold);
  EXPECT_FLOAT_EQ(offline_out.vx_gimbal, 0.0f);
  EXPECT_FLOAT_EQ(offline_out.vy_gimbal, 0.0f);
  EXPECT_GT(offline_out.wr_radps, 0.5f) << "Must align chassis yaw while waiting for fold!";

  // 1b. UNFOLDED / FOLDING / UNFOLDING for 2.2s (> stuck_check_window_s=1.5s) -> stays WAITING_FOLD!
  in.has_fold_state = true;
  for (int i = 0; i < 110; ++i) {
    in.now_s = 1.02 + i * 0.02;
    in.fold_state = (i < 30) ? FOLD_UNFOLDED : ((i < 90) ? FOLD_FOLDING : FOLD_UNFOLDING);
    const NavStepOutput hold_out = eng.step(in);
    EXPECT_EQ(hold_out.nav_state, "WAITING_FOLD");
    EXPECT_TRUE(hold_out.waiting_for_fold);
    EXPECT_FLOAT_EQ(hold_out.vx_gimbal, 0.0f);
    EXPECT_FLOAT_EQ(hold_out.vy_gimbal, 0.0f);
    EXPECT_EQ(hold_out.yaw_mode, YAW_TUNNEL_DUCK);
  }

  // 2. MCU confirms fold_state == FOLD_FOLDED (2) -> immediately releases gate and drives into tunnel!
  in.now_s += 0.02;
  in.fold_state = FOLD_FOLDED;
  in.yaw_enc_rad = 0.0f;
  const NavStepOutput go_out = eng.step(in);
  EXPECT_EQ(go_out.nav_state, "NAVIGATING");
  EXPECT_FALSE(go_out.waiting_for_fold);
  EXPECT_EQ(go_out.yaw_mode, YAW_TUNNEL_DUCK);
  EXPECT_GT(go_out.vx_gimbal, 0.10f);

  // 3. Closed-loop high-speed approach while stuck in FOLD_FOLDING must brake cleanly outside lintel!
  NavEngine eng2;
  eng2.configure(cfg);
  eng2.terrain() = tg;
  Eigen::Vector2f pos(3.2f, 4.0f);
  Eigen::Vector2f vel(1.8f, 0.0f);
  for (int i = 0; i < 150; ++i) {
    NavStepInput in2;
    in2.now_s = 1.0 + i * 0.02;
    in2.T_odom_gimbal = pose2d(pos.x(), pos.y(), 0.0);
    in2.vel_map = vel;
    in2.has_goal = true;
    in2.goal_xy = Eigen::Vector2f(9.0f, 4.0f);
    in2.has_fold_state = true;
    in2.fold_state = FOLD_FOLDING;
    in2.has_new_cloud = false;
    const NavStepOutput out2 = eng2.step(in2);
    const float alpha = 0.02f / (0.06f + 0.02f);
    vel = (1.0f - alpha) * vel + alpha * Eigen::Vector2f(out2.vx_gimbal, out2.vy_gimbal);
    pos += vel * 0.02f;
  }
  EXPECT_LT(pos.x(), 4.65f) << "Unfolded robot must stop cleanly outside 250mm tunnel lintel (x=5.0)!";
  EXPECT_LT(vel.norm(), 0.05f);
}

TEST(NavEngineTest, FoldFaultStopsMotionPreservesLintelDuckAndReroutesOutsideTunnel) {
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 12.0f;
  cfg.arena_width_m = 10.0f;
  cfg.costmap.arena_length_m = 12.0f;
  cfg.costmap.arena_width_m = 10.0f;
  cfg.require_fold_feedback = true;
  cfg.fold_fault_reroute_s = 3.0f;
  eng.configure(cfg);

  auto& tg = eng.terrain();
  tg.createSynthetic(240, 200, 0.05f, 0.0f, 0.0f);
  tg.setRect(5.0f, 0.0f, 6.0f, 2.55f, TERRAIN_OBSTACLE);
  tg.setRect(5.0f, 3.45f, 6.0f, 6.75f, TERRAIN_OBSTACLE);
  tg.setRect(5.0f, 2.60f, 6.0f, 3.40f, TERRAIN_TUNNEL, 0.0f, 0.25f, 0.0f);
  tg.rebuildTunnelTrigger(cfg.tunnel_trigger_margin_m);
  tg.rebuildTunnelDuck(cfg.tunnel_duck_margin_m);

  // 1. Inside tunnel when FAULT hits -> zero velocity, NO pause_tx, keeps YAW_TUNNEL_DUCK even > 5s!
  NavStepInput in;
  in.now_s = 1.0;
  in.T_odom_gimbal = pose2d(5.4, 3.0, 0.0);
  in.has_goal = true;
  in.goal_xy = Eigen::Vector2f(9.0f, 3.0f);
  in.has_fold_state = true;
  in.fold_state = FOLD_FOLDED;
  in.has_new_cloud = false;
  ASSERT_EQ(eng.step(in).passage_mode, PassageMode::TUNNEL_DUCK);

  in.fold_state = FOLD_FAULT;
  NavStepOutput fault_in_tunnel;
  for (int i = 0; i < 60; ++i) {
    in.now_s += 0.1;
    fault_in_tunnel = eng.step(in);
    EXPECT_FLOAT_EQ(fault_in_tunnel.vx_gimbal, 0.0f);
    EXPECT_FLOAT_EQ(fault_in_tunnel.vy_gimbal, 0.0f);
    EXPECT_FLOAT_EQ(fault_in_tunnel.wr_radps, 0.0f);
    EXPECT_FALSE(fault_in_tunnel.pause_tx_for_lock);
    EXPECT_TRUE(fault_in_tunnel.fold_fault_active);
    EXPECT_EQ(fault_in_tunnel.nav_state, "FOLD_FAULT");
    EXPECT_EQ(fault_in_tunnel.yaw_mode, YAW_TUNNEL_DUCK)
        << "Must never request UNFOLD while physically under the tunnel lintel during FAULT!";
  }

  // Recovery to FOLDED immediately resumes tunnel traversal
  in.now_s += 0.1;
  in.fold_state = FOLD_FOLDED;
  const NavStepOutput resumed = eng.step(in);
  EXPECT_FALSE(resumed.fold_fault_active);
  EXPECT_EQ(resumed.nav_state, "NAVIGATING");
  EXPECT_GT(resumed.vx_gimbal, 0.10f);

  // 2. Outside tunnel in path-lookahead TUNNEL_DUCK (x=3.95, body_out=true): persistent FAULT >= 3.0s
  //    bans the failed tunnel, releases TUNNEL_DUCK -> FREE_CRUISE, and detours once recovered to UNFOLDED!
  NavEngine eng2;
  eng2.configure(cfg);
  eng2.terrain() = tg;
  NavStepInput in2;
  in2.now_s = 1.0;
  in2.T_odom_gimbal = pose2d(3.95, 3.0, 0.0);
  in2.has_goal = true;
  in2.goal_xy = Eigen::Vector2f(9.0f, 3.0f);
  in2.has_fold_state = true;
  in2.fold_state = FOLD_FOLDING;
  in2.has_new_cloud = false;
  ASSERT_EQ(eng2.step(in2).passage_mode, PassageMode::TUNNEL_DUCK);

  in2.fold_state = FOLD_FAULT;
  NavStepOutput f2;
  for (int i = 0; i < 35; ++i) {
    in2.now_s += 0.1;
    f2 = eng2.step(in2);
    EXPECT_EQ(f2.nav_state, "FOLD_FAULT");
    EXPECT_FLOAT_EQ(f2.vx_gimbal, 0.0f);
    EXPECT_FLOAT_EQ(f2.vy_gimbal, 0.0f);
    EXPECT_FLOAT_EQ(f2.wr_radps, 0.0f);
  }
  EXPECT_EQ(f2.passage_mode, PassageMode::FREE_CRUISE)
      << "Persistent FAULT outside tunnel should release TUNNEL_DUCK and ban failed tunnel!";
  EXPECT_EQ(f2.yaw_mode, YAW_FREE_SPIN);

  // Recover to UNFOLDED -> immediately plans detour via north open corridor (y > 6.5)!
  in2.now_s += 0.1;
  in2.fold_state = FOLD_UNFOLDED;
  const NavStepOutput detour = eng2.step(in2);
  EXPECT_EQ(detour.nav_state, "NAVIGATING");
  EXPECT_EQ(detour.passage_mode, PassageMode::FREE_CRUISE);
  float max_y = -1e9f;
  for (const auto& pt : detour.plan.path) {
    max_y = std::max(max_y, pt.y());
    EXPECT_NE(tg.labelAt(pt.x(), pt.y()), TERRAIN_TUNNEL);
  }
  EXPECT_GT(max_y, 6.5f);
}

TEST(NavEngineTest, NoPriorPersistsWallsAcrossShortBlindSpotAndRespectsLiveMaxVel) {
  NavEngineConfig cfg;
  cfg.use_prior_terrain_map = false;
  cfg.costmap.arena_length_m = 10.0f;
  cfg.costmap.arena_width_m = 8.0f;
  cfg.costmap.gimbal_height_m = 0.05f;
  cfg.costmap.obstacle_ttl_s = 0.8f;
  cfg.costmap.no_prior_obstacle_ttl_s = 5.0f;
  cfg.costmap.normal_obs_z_max_m = 0.45f;
  cfg.costmap.duck_obs_z_max_m = 0.45f;
  cfg.mppi.max_vel_xy_mps = 2.2f;

  NavEngine eng;
  eng.configure(cfg);

  // 1. Scan a wall at (3.0, 2.0) in no-prior mode at t=1.0s
  NavStepInput in;
  in.now_s = 1.0;
  in.T_odom_gimbal = pose2d(1.5, 2.0, 0.0, 0.05);
  in.has_goal = true;
  in.goal_xy = Eigen::Vector2f(6.5f, 2.0f);
  in.has_new_cloud = true;
  for (int i = 0; i < 4; ++i) {
    in.cloud_in_gimbal.emplace_back(1.5f, -0.05f + 0.03f * i, 0.15f);
  }
  eng.step(in);
  int wc = 0, wr = 0;
  ASSERT_TRUE(eng.costmap().worldToCell(3.0f, 2.0f, wc, wr));
  ASSERT_TRUE(eng.costmap().isCellDynamicOccupied(wc, wr));

  // 2. At t=3.0s (well beyond 0.8s dynamic TTL, within 5.0s no-prior wall TTL),
  //    wall must stay remembered when not penetrated by rays!
  in.now_s = 3.0;
  in.has_new_cloud = false;
  in.cloud_in_gimbal.clear();
  eng.step(in);
  EXPECT_TRUE(eng.costmap().isCellDynamicOccupied(wc, wr))
      << "No-prior mode must retain corner wall memory beyond 0.8s when unpenetrated!";

  // 3. A penetrating ray hitting 4.5m behind (3.0, 2.0) clears it immediately at t=3.2s!
  in.now_s = 3.2;
  in.has_new_cloud = true;
  in.cloud_in_gimbal = {Eigen::Vector3f(3.0f, 0.0f, 0.15f)};
  eng.step(in);
  EXPECT_FALSE(eng.costmap().isCellDynamicOccupied(wc, wr))
      << "3D penetrating ray must still clear moving obstacles immediately in no-prior mode!";

  // 4. Live max_vel_xy_mps cap clamps commanded translational speed dynamically
  eng.setMaxVelXy(0.80f);
  EXPECT_NEAR(eng.maxVelXy(), 0.80f, 1e-4f);
  in.now_s = 3.4;
  in.has_new_cloud = false;
  in.cloud_in_gimbal.clear();
  NavStepOutput capped;
  for (int k = 0; k < 25; ++k) {
    in.now_s += 0.05;
    capped = eng.step(in);
    in.vel_map = Eigen::Vector2f(capped.vx_gimbal, capped.vy_gimbal);
  }
  const float spd_capped = std::hypot(capped.vx_gimbal, capped.vy_gimbal);
  EXPECT_GT(spd_capped, 0.35f);
  EXPECT_LE(spd_capped, 0.86f);
}

// Regression for live custom_room deadlock at an ~0.87m diagonal corner-to-corner pinch:
// 1) A single flat wall or convex outer corner must stay FREE_CRUISE (no false SLOPE_ALIGN);
// 2) An ~0.87m diagonal corner pinch between two offset obstacles must switch to SLOPE_ALIGN
//    (3-DOF aligned square) via medial-ridge detection and pass cleanly without stalling!
TEST(NavEngineTest, DiagonalCornerPinchTriggersSlopeAlignAndPassesWithoutStalling) {
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 10.0f;
  cfg.arena_width_m = 8.0f;
  cfg.costmap.arena_length_m = 10.0f;
  cfg.costmap.arena_width_m = 8.0f;
  cfg.costmap.gimbal_height_m = 0.05f;
  eng.configure(cfg);

  auto& tg = eng.terrain();
  tg.createSynthetic(200, 160, 0.05f, 0.0f, 0.0f);
  // Two offset boxes whose corners form an ~0.87m diagonal pinch around (5.20, 1.50):
  // SW box [2.50..4.90, 0.85..1.35] (NE corner at (4.90, 1.35))
  // NE wall [5.55..6.00, 1.80..4.80] (SW corner at (5.55, 1.80))
  // Corner-to-corner gap = hypot(0.65, 0.45) = 0.79m (plus ~0.08m diagonal chamfer -> ~0.87m)
  tg.setRect(2.50f, 0.85f, 4.90f, 1.35f, TERRAIN_OBSTACLE, 0.40f, 0.0f, 0.0f);
  tg.setRect(5.55f, 1.80f, 6.00f, 4.80f, TERRAIN_OBSTACLE, 0.40f, 0.0f, 0.0f);
  // Also place a far-side wall to force the path through the diagonal pinch
  tg.setRect(6.00f, 4.40f, 9.95f, 4.80f, TERRAIN_OBSTACLE, 0.40f, 0.0f, 0.0f);

  // 1. Single-wall open approach far from the pinch must remain FREE_CRUISE
  {
    NavStepInput in;
    in.now_s = 0.5;
    in.T_odom_gimbal = pose2d(7.5, 2.0, 0.0, 0.05);
    in.has_goal = true;
    in.goal_xy = Eigen::Vector2f(7.5f, 3.2f);
    const NavStepOutput out = eng.step(in);
    EXPECT_EQ(out.passage_mode, PassageMode::FREE_CRUISE);
  }

  // 2. Closed-loop traversal from (5.55, 1.10) through the ~0.87m diagonal pinch toward (3.20, 4.00)
  Eigen::Vector2f pos(5.55f, 1.10f);
  Eigen::Vector2f vel(0.0f, 0.0f);
  float yaw_base = 0.35f;  // misaligned initial chassis yaw
  const float dt = 0.02f;
  bool entered_slope_align = false;
  bool ever_stuck = false;
  for (int i = 0; i < 350; ++i) {  // 7.0s rollout
    NavStepInput in;
    in.now_s = 1.0 + i * dt;
    in.T_odom_gimbal = pose2d(pos.x(), pos.y(), 0.0, 0.05);
    in.yaw_enc_rad = -yaw_base;
    in.vel_map = vel;
    in.has_goal = true;
    in.goal_xy = Eigen::Vector2f(3.20f, 4.00f);
    in.has_new_cloud = false;
    const NavStepOutput out = eng.step(in);
    if (out.passage_mode == PassageMode::SLOPE_ALIGN) entered_slope_align = true;
    if (out.nav_state == "ESCAPE_STUCK") ever_stuck = true;
    const Eigen::Vector2f cmd(out.vx_gimbal, out.vy_gimbal);
    vel += (cmd - vel) * (dt / 0.08f);
    pos += vel * dt;
    yaw_base += out.wr_radps * dt;
    if (pos.x() < 4.40f && pos.y() > 2.20f) break;
  }

  EXPECT_TRUE(entered_slope_align) << "Diagonal ~0.87m corner pinch must trigger SLOPE_ALIGN (3-DOF aligned square)!";
  EXPECT_FALSE(ever_stuck) << "Must glide through diagonal pinch without hitting ESCAPE_STUCK! pos=("
                           << pos.x() << "," << pos.y() << ")";
  EXPECT_LT(pos.x(), 4.50f) << "Robot stalled before clearing diagonal pinch! pos=("
                            << pos.x() << "," << pos.y() << ")";
  EXPECT_GT(pos.y(), 2.00f) << "Robot stalled before clearing diagonal pinch! pos=("
                            << pos.x() << "," << pos.y() << ")";
}

// Tiered physical prior-obstacle ray-clearing verification:
// 1) Raised physical box (z=0.42m) is NOT cleared by 1 frame or high rays (z=0.50m > obs_z_max),
//    IS cleared for BOTH MPPI and global A* after >=3 frames & >=confirm_s of 3D obstacle-band rays,
//    and restores in 1 frame when a real hit returns (or immediately when toggled OFF).
// 2) Flat manual virtual no-go zone (z=0.00m), bare elevation cliff (z=0.30m drop-off), and outer
//    perimeter wall (hard_safety_occ_) are NEVER cleared even under sustained obstacle-band rays!
TEST(NavEngineTest, TieredPhysicalPriorRayClearingClearsMovedBoxButProtectsCliffsOuterWallAndVirtualNoGo) {
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 10.0f;
  cfg.arena_width_m = 8.0f;
  cfg.costmap.arena_length_m = 10.0f;
  cfg.costmap.arena_width_m = 8.0f;
  cfg.costmap.gimbal_height_m = 0.05f;
  cfg.costmap.normal_obs_z_max_m = 0.21f;
  cfg.costmap.duck_obs_z_max_m = 0.21f;
  cfg.costmap.allow_free_prior_ray_clear = true;
  cfg.costmap.prior_clear_confirm_s = 0.30f;
  cfg.costmap.prior_clear_hold_s = 3.0f;
  eng.configure(cfg);

  auto& tg = eng.terrain();
  tg.createSynthetic(200, 160, 0.05f, 0.0f, 0.0f);
  // (A) Moved physical box: z=0.42m (> floor 0.00m + 0.08m)
  tg.setRect(3.20f, 3.60f, 3.80f, 4.40f, TERRAIN_OBSTACLE, 0.42f, 0.0f, 0.0f);
  // (B) Flat manual virtual no-go zone: painted on flat z=0.00m floor!
  tg.setRect(3.20f, 1.60f, 3.80f, 2.40f, TERRAIN_OBSTACLE, 0.00f, 0.0f, 0.0f);
  // (C) Bare vertical drop-off cliff: 0.30m flat plateau with unguarded OBSTACLE edge at z=0.30m
  tg.setRect(6.00f, 5.50f, 9.00f, 7.20f, TERRAIN_FLAT, 0.30f, 1e6f, 0.0f);
  tg.setRect(5.90f, 5.50f, 6.05f, 7.20f, TERRAIN_OBSTACLE, 0.30f, 0.0f, 0.0f);
  // (D) Arena outer perimeter wall (attached to west arena boundary x=0.0 -> hard_safety_occ_)
  tg.setRect(0.00f, 0.00f, 0.25f, 8.00f, TERRAIN_OBSTACLE, 1.00f, 0.0f, 0.0f);

  auto runRayFrames = [&](float rx, float ry, float hit_x, float hit_y, float hit_z_map,
                          int n_frames, double& t_now, float robot_floor_z = 0.0f) {
    for (int i = 0; i < n_frames; ++i) {
      t_now += 0.10;
      NavStepInput in;
      in.now_s = t_now;
      in.T_odom_gimbal = pose2d(rx, ry, 0.0, robot_floor_z + 0.05f);
      in.has_goal = true;
      in.goal_xy = Eigen::Vector2f(rx + 2.5f, ry);
      in.has_new_cloud = true;
      // Sensor is at (rx, ry, robot_floor_z + 0.05); publish behind-wall ray hits
      const float dz = hit_z_map - (robot_floor_z + 0.05f);
      for (int k = -4; k <= 4; ++k) {
        in.cloud_in_gimbal.emplace_back(hit_x - rx, (hit_y - ry) + 0.05f * k, dz);
      }
      eng.step(in);
    }
  };

  double t = 1.0;
  int cb = 0, rb = 0;
  ASSERT_TRUE(eng.costmap().worldToCell(3.50f, 4.00f, cb, rb));

  // 1. Single frame of obstacle-band rays through Moved Box (A) must NOT clear it yet!
  runRayFrames(2.20f, 4.00f, 5.50f, 4.00f, 0.12f, 1, t);
  EXPECT_TRUE(eng.costmap().isCellOccupied(cb, rb, false));
  EXPECT_TRUE(eng.costmap().isCellStaticBaseOccupied(cb, rb));

  // 2. High rays (z=0.50m > obs_z_max=0.21m) across 6 frames must NOT clear Moved Box (A)!
  t += 0.50;
  runRayFrames(2.20f, 4.00f, 5.50f, 4.00f, 0.50f, 6, t);
  EXPECT_TRUE(eng.costmap().isCellOccupied(cb, rb, false));
  EXPECT_TRUE(eng.costmap().isCellStaticBaseOccupied(cb, rb));

  // 3. Sustained 6 frames (0.6s >= 0.30s) of obstacle-band rays (z=0.12m) CLEAR Moved Box (A) for MPPI & A*!
  runRayFrames(2.20f, 4.00f, 5.50f, 4.00f, 0.12f, 6, t);
  EXPECT_FALSE(eng.costmap().isCellOccupied(cb, rb, false)) << "Moved physical box must be cleared for MPPI!";
  EXPECT_FALSE(eng.costmap().isCellStaticBaseOccupied(cb, rb)) << "Moved physical box must be cleared for global A*!";

  // 4. Putting the box back (real LiDAR hits at x=3.50, y=4.00, z=0.14m) restores occupancy IMMEDIATELY!
  t += 0.10;
  {
    NavStepInput in;
    in.now_s = t;
    in.T_odom_gimbal = pose2d(2.20, 4.00, 0.0, 0.05);
    in.has_goal = true;
    in.goal_xy = Eigen::Vector2f(5.0f, 4.0f);
    in.has_new_cloud = true;
    for (int k = 0; k < 4; ++k) {
      in.cloud_in_gimbal.emplace_back(1.30f, 0.0f, 0.09f);  // hits (3.50, 4.00, z=0.14m)
    }
    eng.step(in);
  }
  EXPECT_TRUE(eng.costmap().isCellOccupied(cb, rb, false)) << "Returning obstacle hit must restore immediately!";
  EXPECT_TRUE(eng.costmap().isCellStaticBaseOccupied(cb, rb)) << "Returning obstacle hit must restore prior cell!";

  // 5. Re-clear Box (A), then disable allow_free_prior_ray_clear live -> must restore instantly!
  t += 1.0;  // let dyn hit expire
  runRayFrames(2.20f, 4.00f, 5.50f, 4.00f, 0.12f, 6, t);
  ASSERT_FALSE(eng.costmap().isCellStaticBaseOccupied(cb, rb));
  eng.setAllowFreePriorRayClear(false);
  EXPECT_TRUE(eng.costmap().isCellStaticBaseOccupied(cb, rb));
  eng.setAllowFreePriorRayClear(true);

  // 6. Flat manual virtual no-go zone (B) must NEVER be cleared!
  int cv = 0, rv = 0;
  ASSERT_TRUE(eng.costmap().worldToCell(3.50f, 2.00f, cv, rv));
  runRayFrames(2.20f, 2.00f, 5.50f, 2.00f, 0.12f, 8, t);
  EXPECT_TRUE(eng.costmap().isCellOccupied(cv, rv, false)) << "Flat manual virtual no-go zone must NEVER be cleared!";
  EXPECT_TRUE(eng.costmap().isCellStaticBaseOccupied(cv, rv));

  // 7. Bare vertical drop-off cliff (C) must NEVER be cleared!
  int cc = 0, rc = 0;
  ASSERT_TRUE(eng.costmap().worldToCell(5.98f, 6.30f, cc, rc));
  runRayFrames(6.80f, 6.30f, 4.20f, 6.30f, 0.42f, 8, t, /*robot_floor_z=*/0.30f);
  EXPECT_TRUE(eng.costmap().isCellOccupied(cc, rc, false)) << "Bare vertical cliff must NEVER be cleared!";
  EXPECT_TRUE(eng.costmap().isCellStaticBaseOccupied(cc, rc));

  // 8. Outer perimeter wall (D) must NEVER be cleared!
  int cw = 0, rw = 0;
  ASSERT_TRUE(eng.costmap().worldToCell(0.15f, 4.00f, cw, rw));
  runRayFrames(1.50f, 4.00f, -0.40f, 4.00f, 0.12f, 8, t);
  EXPECT_TRUE(eng.costmap().isCellOccupied(cw, rw, false)) << "Outer arena perimeter wall must NEVER be cleared!";
  EXPECT_TRUE(eng.costmap().isCellStaticBaseOccupied(cw, rw));
}

// Regression N-01: Engaging emergency_locked while physically inside a tunnel MUST preserve
// yaw_mode == YAW_TUNNEL_DUCK (never command YAW_FREE_SPIN and stand up into the 250mm lintel!).
TEST(NavEngineTest, EmergencyLockInsideTunnelPreservesTunnelDuckYawMode) {
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 10.0f;
  cfg.arena_width_m = 8.0f;
  cfg.costmap.arena_length_m = 10.0f;
  cfg.costmap.arena_width_m = 8.0f;
  eng.configure(cfg);

  eng.terrain().createSynthetic(200, 160, 0.05f, 0.0f, 0.0f);
  eng.terrain().setRect(4.5f, 3.6f, 5.5f, 4.4f, TERRAIN_TUNNEL, 0.0f, 0.25f, 0.0f);
  eng.terrain().rebuildTunnelTrigger(cfg.tunnel_trigger_margin_m);
  eng.terrain().rebuildTunnelDuck(cfg.tunnel_duck_margin_m);

  NavStepInput in;
  in.now_s = 1.0;
  in.T_odom_gimbal = pose2d(5.0, 4.0, 0.0);
  in.has_goal = true;
  in.goal_xy = Eigen::Vector2f(8.0f, 4.0f);
  in.has_new_cloud = false;
  in.fold_state = FOLD_FOLDED;
  in.has_fold_state = true;
  const NavStepOutput inside = eng.step(in);
  ASSERT_EQ(inside.passage_mode, PassageMode::TUNNEL_DUCK);
  ASSERT_EQ(inside.yaw_mode, YAW_TUNNEL_DUCK);

  // Decision A3: first 0.30s actively brakes with explicit (0,0,0) + YAW_TUNNEL_DUCK (pause_tx_for_lock == false),
  // then switches to pause_tx_for_lock == true while still preserving YAW_TUNNEL_DUCK!
  in.now_s = 1.02;
  in.emergency_locked = true;
  const NavStepOutput braking = eng.step(in);
  EXPECT_EQ(braking.nav_state, "EMERGENCY_LOCKED");
  EXPECT_TRUE(braking.lock_braking_active);
  EXPECT_FALSE(braking.pause_tx_for_lock);
  EXPECT_EQ(braking.passage_mode, PassageMode::TUNNEL_DUCK);
  EXPECT_EQ(braking.yaw_mode, YAW_TUNNEL_DUCK)
      << "Emergency lock braking inside tunnel must NEVER revert yaw_mode to YAW_FREE_SPIN!";
  EXPECT_FLOAT_EQ(braking.vx_gimbal, 0.0f);
  EXPECT_FLOAT_EQ(braking.vy_gimbal, 0.0f);
  EXPECT_FLOAT_EQ(braking.wr_radps, 0.0f);

  in.now_s = 1.34;
  const NavStepOutput locked = eng.step(in);
  EXPECT_EQ(locked.nav_state, "EMERGENCY_LOCKED");
  EXPECT_FALSE(locked.lock_braking_active);
  EXPECT_TRUE(locked.pause_tx_for_lock);
  EXPECT_EQ(locked.passage_mode, PassageMode::TUNNEL_DUCK);
  EXPECT_EQ(locked.yaw_mode, YAW_TUNNEL_DUCK)
      << "Emergency lock inside tunnel must NEVER revert yaw_mode to YAW_FREE_SPIN!";
  EXPECT_FLOAT_EQ(locked.vx_gimbal, 0.0f);
  EXPECT_FLOAT_EQ(locked.vy_gimbal, 0.0f);
  EXPECT_FLOAT_EQ(locked.wr_radps, 0.0f);
}

// Regression N-02: Persistent FOLD_FAULT while stopped at the WAITING_FOLD gate standoff (~0.62m
// from lintel, still inside tunnel_duck_margin + r_circ + exit_hysteresis) MUST ban the tunnel
// after fold_fault_reroute_s and release passage_mode to FREE_CRUISE instead of deadlocking!
TEST(NavEngineTest, FoldFaultAtWaitingFoldGateBansTunnelAndReroutesAfterThreshold) {
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 12.0f;
  cfg.arena_width_m = 10.0f;
  cfg.costmap.arena_length_m = 12.0f;
  cfg.costmap.arena_width_m = 10.0f;
  cfg.require_fold_feedback = true;
  cfg.tunnel_fold_gate_margin_m = 0.25f;
  cfg.fold_fault_reroute_s = 3.0f;
  eng.configure(cfg);

  eng.terrain().createSynthetic(240, 200, 0.05f, 0.0f, 0.0f);
  eng.terrain().setRect(5.0f, 0.0f, 6.0f, 2.55f, TERRAIN_OBSTACLE);
  eng.terrain().setRect(5.0f, 3.45f, 6.0f, 6.75f, TERRAIN_OBSTACLE);
  eng.terrain().setRect(5.0f, 2.60f, 6.0f, 3.40f, TERRAIN_TUNNEL, 0.0f, 0.25f, 0.0f);
  eng.terrain().rebuildTunnelTrigger(cfg.tunnel_trigger_margin_m);
  eng.terrain().rebuildTunnelDuck(cfg.tunnel_duck_margin_m);

  // Stop at WAITING_FOLD standoff: x=4.35 -> dist to lintel (x=5.0) is 0.65m >= r_circ(0.42) + 0.15 = 0.57m,
  // yet still inside bodyCompletelyOutsideTunnel(0.45 + 0.297 + 0.25 = 0.997m -> x < 4.003)!
  NavStepInput in;
  in.T_odom_gimbal = pose2d(4.35, 3.0, 0.0);
  in.has_goal = true;
  in.goal_xy = Eigen::Vector2f(9.0f, 3.0f);
  in.has_new_cloud = false;
  in.has_fold_state = true;
  in.fold_state = FOLD_FOLDING;
  in.now_s = 1.0;
  const NavStepOutput wait_out = eng.step(in);
  ASSERT_EQ(wait_out.nav_state, "WAITING_FOLD");
  ASSERT_EQ(wait_out.passage_mode, PassageMode::TUNNEL_DUCK);

  // Inject persistent FOLD_FAULT for 3.2s (> 3.0s threshold)
  in.fold_state = FOLD_FAULT;
  NavStepOutput fault_out;
  for (int i = 1; i <= 35; ++i) {
    in.now_s = 1.0 + i * 0.1;
    fault_out = eng.step(in);
  }
  EXPECT_EQ(fault_out.nav_state, "FOLD_FAULT");
  EXPECT_EQ(fault_out.passage_mode, PassageMode::FREE_CRUISE)
      << "Persistent FOLD_FAULT outside lintel at gate standoff must ban tunnel and release FREE_CRUISE!";
  EXPECT_EQ(fault_out.yaw_mode, YAW_FREE_SPIN);

  // When MCU clears fault back to UNFOLDED, robot immediately detours north instead of re-entering tunnel!
  in.fold_state = FOLD_UNFOLDED;
  in.now_s += 0.1;
  const NavStepOutput recovered = eng.step(in);
  EXPECT_EQ(recovered.nav_state, "NAVIGATING");
  EXPECT_EQ(recovered.passage_mode, PassageMode::FREE_CRUISE);
  float max_y = -1e9f;
  for (const auto& pt : recovered.plan.path) max_y = std::max(max_y, pt.y());
  EXPECT_GT(max_y, 6.5f) << "After FOLD_FAULT tunnel ban, robot must reroute through north corridor!";
}

// Regression N-03: 3D ray-clearing must clear dynamic ghosts even when the background wall is > 4.5m away (e.g. 8m).
TEST(NavEngineTest, LongRangeRayClearsDynamicObstacleBeyondOldFourHalfMeterCap) {
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 12.0f;
  cfg.arena_width_m = 8.0f;
  cfg.costmap.arena_length_m = 12.0f;
  cfg.costmap.arena_width_m = 8.0f;
  cfg.costmap.gimbal_height_m = 0.05f;
  cfg.costmap.obstacle_ttl_s = 5.0f;  // Long TTL so clearing MUST come from ray-clearing, not timeout!
  eng.configure(cfg);
  eng.terrain().createSynthetic(240, 160, 0.05f, 0.0f, 0.0f);

  // Frame 1: Place a dynamic obstacle cluster at x=4.0, y=4.0 (2.5m ahead of robot at x=1.5, y=4.0)
  {
    NavStepInput in;
    in.now_s = 1.0;
    in.T_odom_gimbal = pose2d(1.5, 4.0, 0.0, 0.05);
    in.has_goal = true;
    in.goal_xy = Eigen::Vector2f(8.0f, 4.0f);
    in.has_new_cloud = true;
    for (int k = -2; k <= 2; ++k) {
      in.cloud_in_gimbal.emplace_back(2.50f, 0.02f * k, 0.08f);
      in.cloud_in_gimbal.emplace_back(2.52f, 0.02f * k, 0.10f);
    }
    eng.step(in);
  }
  int cd = 0, rd = 0;
  ASSERT_TRUE(eng.costmap().worldToCell(4.0f, 4.0f, cd, rd));
  ASSERT_TRUE(eng.costmap().isCellDynamicOccupied(cd, rd));

  // Frame 2 (+0.1s, well before 5.0s TTL): Obstacle moved away; ray hits far background wall 8.0m away (x=9.5)!
  {
    NavStepInput in;
    in.now_s = 1.1;
    in.T_odom_gimbal = pose2d(1.5, 4.0, 0.0, 0.05);
    in.has_goal = true;
    in.goal_xy = Eigen::Vector2f(8.0f, 4.0f);
    in.has_new_cloud = true;
    for (int k = -4; k <= 4; ++k) {
      in.cloud_in_gimbal.emplace_back(8.00f, 0.04f * k, 0.08f);
    }
    eng.step(in);
  }
  EXPECT_FALSE(eng.costmap().isCellDynamicOccupied(cd, rd))
      << "8.0m background wall ray must clear dynamic ghost at 2.5m (old 4.5m cap leaked ghosts)!";
}

// Regression N-09 + Clock Rewind + Free Goal in 0.80m Corridor:
TEST(NavEngineTest, ClearGoalExitsLookaheadDuckAndClockRewindRecoversCleanly) {
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 12.0f;
  cfg.arena_width_m = 8.0f;
  cfg.costmap.arena_length_m = 12.0f;
  cfg.costmap.arena_width_m = 8.0f;
  eng.configure(cfg);
  eng.terrain().createSynthetic(240, 160, 0.05f, 0.0f, 0.0f);
  eng.terrain().setRect(5.0f, 0.0f, 6.0f, 3.55f, TERRAIN_OBSTACLE);
  eng.terrain().setRect(5.0f, 4.45f, 6.0f, 8.0f, TERRAIN_OBSTACLE);
  eng.terrain().setRect(5.0f, 3.60f, 6.0f, 4.40f, TERRAIN_TUNNEL, 0.0f, 0.25f, 0.0f);
  eng.terrain().rebuildTunnelTrigger(cfg.tunnel_trigger_margin_m);
  eng.terrain().rebuildTunnelDuck(cfg.tunnel_duck_margin_m);

  // 1. Free goal centered inside the 0.80m corridor (sd ≈ 0.40m >= half_w 0.297m) must NOT set goal_in_obstacle!
  NavStepInput in;
  in.now_s = 10.0;
  in.T_odom_gimbal = pose2d(3.95, 4.0, 0.0);
  in.has_goal = true;
  in.goal_xy = Eigen::Vector2f(5.5f, 4.0f);
  in.has_new_cloud = false;
  const NavStepOutput approached = eng.step(in);
  EXPECT_EQ(approached.passage_mode, PassageMode::TUNNEL_DUCK);
  EXPECT_FALSE(approached.plan.goal_in_obstacle)
      << "Centered free goal inside 0.80m corridor must NOT trigger goal_in_obstacle blind ramming!";

  // 2. Clear goal while strictly outside tunnel -> must exit lookahead TUNNEL_DUCK back to FREE_CRUISE!
  in.has_goal = false;
  NavStepOutput idle_out;
  for (int i = 1; i <= 15; ++i) {
    in.now_s = 10.0 + i * 0.05;
    idle_out = eng.step(in);
  }
  EXPECT_EQ(idle_out.nav_state, "IDLE");
  EXPECT_EQ(idle_out.passage_mode, PassageMode::FREE_CRUISE)
      << "Clearing goal outside tunnel must release lookahead TUNNEL_DUCK!";
  EXPECT_EQ(idle_out.yaw_mode, YAW_FREE_SPIN);

  // 3. Backward clock rewind (t=10.75 -> t=1.00) must NOT freeze replanning!
  in.now_s = 1.0;
  in.has_goal = true;
  in.goal_xy = Eigen::Vector2f(2.0f, 4.0f);
  const NavStepOutput rewound = eng.step(in);
  EXPECT_EQ(rewound.nav_state, "NAVIGATING");
  EXPECT_GE(rewound.plan.path.size(), 2u);
  EXPECT_LT(rewound.vx_gimbal, -0.05f) << "After clock rewind, planner/controller must respond immediately!";
}

TEST(NavEngineTest, NonFinitePoseAndTimeSafelyYieldZeroVelocityAndRecover) {
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 12.0f;
  cfg.arena_width_m = 8.0f;
  cfg.costmap.arena_length_m = 12.0f;
  cfg.costmap.arena_width_m = 8.0f;
  eng.configure(cfg);
  eng.terrain().createSynthetic(240, 160, 0.05f, 0.0f, 0.0f);

  NavStepInput bad;
  bad.now_s = std::numeric_limits<double>::quiet_NaN();
  bad.T_odom_gimbal = pose2d(std::numeric_limits<double>::quiet_NaN(),
                             std::numeric_limits<double>::infinity(), 0.0);
  bad.yaw_enc_rad = std::numeric_limits<float>::quiet_NaN();
  bad.spin_rate_radps = std::numeric_limits<float>::infinity();
  bad.vel_map = Eigen::Vector2f(std::numeric_limits<float>::quiet_NaN(), 0.0f);
  bad.has_goal = true;
  bad.goal_xy = Eigen::Vector2f(6.0f, 4.0f);
  bad.has_new_cloud = false;
  const NavStepOutput bad_out = eng.step(bad);
  EXPECT_EQ(bad_out.nav_state, "IDLE");
  EXPECT_TRUE(std::isfinite(bad_out.vx_gimbal) && bad_out.vx_gimbal == 0.0f);
  EXPECT_TRUE(std::isfinite(bad_out.vy_gimbal) && bad_out.vy_gimbal == 0.0f);
  EXPECT_TRUE(std::isfinite(bad_out.wr_radps) && bad_out.wr_radps == 0.0f);

  // Subsequent valid tick must immediately drive cleanly with zero NaN contamination.
  NavStepInput ok;
  ok.now_s = 1.0;
  ok.T_odom_gimbal = pose2d(2.0, 4.0, 0.0);
  ok.has_goal = true;
  ok.goal_xy = Eigen::Vector2f(6.0f, 4.0f);
  ok.has_new_cloud = false;
  const NavStepOutput ok_out = eng.step(ok);
  EXPECT_EQ(ok_out.nav_state, "NAVIGATING");
  EXPECT_TRUE(std::isfinite(ok_out.vx_gimbal) && ok_out.vx_gimbal > 0.1f);
  EXPECT_TRUE(std::isfinite(ok_out.vy_gimbal));
  EXPECT_TRUE(std::isfinite(ok_out.wr_radps));
}

TEST(NavEngineTest, ResetForMapReloadClearsStaleTacticalZones) {
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 12.0f;
  cfg.arena_width_m = 8.0f;
  cfg.costmap.arena_length_m = 12.0f;
  cfg.costmap.arena_width_m = 8.0f;
  eng.configure(cfg);
  eng.terrain().createSynthetic(240, 160, 0.05f, 0.0f, 0.0f);

  NavStepInput in;
  in.now_s = 1.0;
  in.T_odom_gimbal = pose2d(2.0, 4.0, 0.0);
  in.has_new_cloud = false;
  eng.step(in);

  ASSERT_TRUE(eng.costmap().setTacticalCircle("tunnel_ban_1", Eigen::Vector2f(5.0f, 4.0f), 1.0f, 1.0, 30.0, 60.0f));
  EXPECT_GT(eng.costmap().tacticalMask().activeLayerCount(), 0u);

  eng.resetForMapReload();
  EXPECT_EQ(eng.costmap().tacticalMask().activeLayerCount(), 0u);
}

TEST(NavEngineTest, DualBlockedTunnelRetreatAlternatesInsteadOfDeadlocking) {
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 12.0f;
  cfg.arena_width_m = 8.0f;
  cfg.costmap.arena_length_m = 12.0f;
  cfg.costmap.arena_width_m = 8.0f;
  cfg.tunnel_timeout_s = 1.0f;
  cfg.tunnel_retreat_timeout_s = 1.0f;
  cfg.require_fold_feedback = false;
  eng.configure(cfg);
  eng.terrain().createSynthetic(240, 160, 0.05f, 0.0f, 0.0f);
  eng.terrain().setRect(5.0f, 0.0f, 6.4f, 3.55f, TERRAIN_OBSTACLE);
  eng.terrain().setRect(5.0f, 4.45f, 6.4f, 8.0f, TERRAIN_OBSTACLE);
  eng.terrain().setRect(5.0f, 3.60f, 6.4f, 4.40f, TERRAIN_TUNNEL, 0.0f, 0.25f, 0.0f);
  eng.terrain().rebuildTunnelTrigger(cfg.tunnel_trigger_margin_m);
  eng.terrain().rebuildTunnelDuck(cfg.tunnel_duck_margin_m);

  NavStepInput in;
  in.T_odom_gimbal = pose2d(5.7, 4.0, 0.0);
  in.has_goal = true;
  in.goal_xy = Eigen::Vector2f(9.0f, 4.0f);
  in.has_new_cloud = false;

  bool saw_left_retreat = false;
  bool saw_right_retreat = false;
  for (int i = 0; i < 80; ++i) {
    in.now_s = 1.0 + i * 0.05;
    const NavStepOutput out = eng.step(in);
    EXPECT_EQ(out.yaw_mode, YAW_TUNNEL_DUCK) << "Must NEVER unfold while trapped inside 250mm tunnel!";
    if (out.tunnel_retreating && !out.plan.path.empty()) {
      const float gx = out.plan.path.back().x();
      if (gx < 5.0f) saw_left_retreat = true;
      if (gx > 6.4f) saw_right_retreat = true;
    }
  }
  EXPECT_TRUE(saw_left_retreat && saw_right_retreat)
      << "Dual-blocked tunnel retreat must periodically alternate probing both mouths!";
}

TEST(NavEngineTest, MppiSurvivesNonFiniteTargetAxisWithoutPoisoningWarmStart) {
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 12.0f;
  cfg.arena_width_m = 8.0f;
  cfg.costmap.arena_length_m = 12.0f;
  cfg.costmap.arena_width_m = 8.0f;
  eng.configure(cfg);
  eng.terrain().createSynthetic(240, 160, 0.05f, 0.0f, 0.0f);
  NavStepInput in;
  in.now_s = 1.0;
  in.T_odom_gimbal = pose2d(2.0, 4.0, 0.0);
  in.has_new_cloud = false;
  eng.step(in);

  OmniMppiController mppi;
  mppi.configure(cfg.mppi);
  MppiInput mi;
  mi.pos_map = Eigen::Vector2f(2.0f, 4.0f);
  mi.mode = PassageMode::TUNNEL_DUCK;
  mi.use_axis_prior = true;
  mi.target_axis_rad = std::numeric_limits<float>::quiet_NaN();
  const std::vector<Eigen::Vector2f> path = {{2.0f, 4.0f}, {4.0f, 4.0f}, {6.0f, 4.0f}};
  const MppiOutput m1 = mppi.solve(mi, path, eng.costmap());
  EXPECT_TRUE(m1.vel_world.allFinite());
  EXPECT_TRUE(std::isfinite(m1.wr_radps));

  mi.target_axis_rad = 0.0f;
  const MppiOutput m2 = mppi.solve(mi, path, eng.costmap());
  EXPECT_TRUE(m2.vel_world.allFinite() && m2.vel_world.x() > 0.1f);
  EXPECT_TRUE(std::isfinite(m2.wr_radps));
}

TEST(NavEngineTest, CostViewMatchesCellTraversalCostAcrossAllLayers) {
  LocalCostmap cm;
  CostmapConfig cfg;
  cfg.arena_length_m = 8.0f;
  cfg.arena_width_m = 6.0f;
  cfg.grid_resolution_m = 0.05f;
  cm.configure(cfg);

  TerrainGrid tg;
  tg.createSynthetic(160, 120, 0.05f, 0.0f, 0.0f);
  tg.setRect(2.0f, 2.0f, 3.0f, 3.0f, TERRAIN_OBSTACLE);
  tg.setRect(4.0f, 1.0f, 5.0f, 1.8f, TERRAIN_TUNNEL, 0.0f, 0.25f, 0.0f);
  tg.setRect(5.5f, 3.0f, 6.5f, 4.0f, TERRAIN_STEP_HIGH);
  tg.setRect(0.5f, 4.5f, 1.5f, 5.5f, TERRAIN_UNKNOWN);
  tg.rebuildTunnelTrigger(1.0f);

  std::vector<Eigen::Vector3f> cloud = {{1.5f, 1.5f, 0.12f}, {1.55f, 1.5f, 0.12f}};
  cm.update(1.0, Eigen::Isometry3d::Identity(), pose2d(1.0, 1.0, 0.0), 0.0, cloud, &tg, true, false, true);
  cm.update(1.1, Eigen::Isometry3d::Identity(), pose2d(1.0, 1.0, 0.0), 0.0, cloud, &tg, true, false, true);
  cm.setTacticalCircle("fire_zone", Eigen::Vector2f(6.0f, 1.5f), 0.6f, 1.1, 10.0, 35.0f);

  for (bool ignore_dyn : {false, true}) {
    const auto cv = cm.makeCostView(ignore_dyn);
    for (int r = 0; r < cm.height(); r += 3) {
      for (int c = 0; c < cm.width(); c += 3) {
        const size_t idx = static_cast<size_t>(r) * cm.width() + c;
        EXPECT_NEAR(cv.cellCost(c, r, idx), cm.cellTraversalCost(c, r, ignore_dyn), 1e-3f)
            << "Mismatch at (" << c << "," << r << ") ignore_dyn=" << ignore_dyn;
      }
    }
  }
}

TEST(NavEngineTest, RmucOccupiedGoalPlansCompleteAndFastWithoutWholeMapFlood) {
  TerrainGrid tg;
  tg.createSynthetic(560, 300, 0.05f, 0.0f, 0.0f);
  // Outer walls + central fortress + intervening baffle wall between start and fortress
  tg.setRect(0.0f, 0.0f, 28.0f, 0.15f, TERRAIN_OBSTACLE);
  tg.setRect(0.0f, 14.85f, 28.0f, 15.0f, TERRAIN_OBSTACLE);
  tg.setRect(0.0f, 0.0f, 0.15f, 15.0f, TERRAIN_OBSTACLE);
  tg.setRect(27.85f, 0.0f, 28.0f, 15.0f, TERRAIN_OBSTACLE);
  tg.setRect(6.5f, 3.0f, 7.2f, 11.0f, TERRAIN_OBSTACLE);   // intervening wall
  tg.setRect(11.0f, 5.0f, 17.0f, 10.0f, TERRAIN_OBSTACLE); // large central obstacle fortress

  LocalCostmap cm;
  CostmapConfig ccfg;
  ccfg.arena_length_m = 28.0f;
  ccfg.arena_width_m = 15.0f;
  cm.configure(ccfg);
  cm.update(1.0, Eigen::Isometry3d::Identity(), pose2d(3.0, 7.5, 0.0), 0.0, {}, &tg, true, false, false);

  AlwaysPlanAStar planner;
  PlannerConfig pcfg;
  planner.configure(pcfg);

  // 1. Goal buried 1.5m deep inside central fortress, separated from start by an intervening wall
  const Eigen::Vector2f start(3.0f, 7.5f);
  const Eigen::Vector2f raw_goal(12.5f, 7.5f);
  // Warm up reusable buffers once, then time clean plan
  (void)planner.plan(start, raw_goal, cm, 1.0, &tg);
  planner.resetRerouteState();
  const auto t0 = std::chrono::steady_clock::now();
  const PlanResult res = planner.plan(start, raw_goal, cm, 2.0, &tg);
  const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();

  ASSERT_FALSE(res.path.empty());
  EXPECT_TRUE(res.goal_in_obstacle);
  EXPECT_FALSE(res.goal_projected);
  EXPECT_NEAR(res.path.back().x(), raw_goal.x(), 1e-3f);
  EXPECT_NEAR(res.path.back().y(), raw_goal.y(), 1e-3f);
  // Must detour around intervening wall x in [6.5, 7.2], y in [3.0, 11.0] (never cut through it!)
  for (const auto& pt : res.path) {
    if (pt.x() >= 6.6f && pt.x() <= 7.1f) {
      EXPECT_TRUE(pt.y() < 3.0f || pt.y() > 11.0f)
          << "Must route around intervening baffle wall, not punch through at (" << pt.x() << "," << pt.y() << ")";
    }
  }
  EXPECT_LT(ms, 10.0) << "Occupied goal on 560x300 RMUC grid must not flood whole map (took " << ms << "ms)";

  // 2. Start already inside the fortress ramming toward raw_goal -> immediate direct chain
  planner.resetRerouteState();
  const PlanResult res_in = planner.plan(Eigen::Vector2f(11.3f, 7.5f), raw_goal, cm, 3.0, &tg);
  ASSERT_FALSE(res_in.path.empty());
  EXPECT_NEAR(res_in.path.back().x(), raw_goal.x(), 1e-3f);
  EXPECT_NEAR(res_in.path.back().y(), raw_goal.y(), 1e-3f);
}

TEST(NavEngineTest, RmucLongHairpinUturnNeverTruncatesIntoDeadEndAndStaysWithin50HzBudget) {
  TerrainGrid tg;
  tg.createSynthetic(560, 300, 0.05f, 0.0f, 0.0f);
  tg.setRect(0.0f, 0.0f, 28.0f, 0.15f, TERRAIN_OBSTACLE);
  tg.setRect(0.0f, 14.85f, 28.0f, 15.0f, TERRAIN_OBSTACLE);
  tg.setRect(0.0f, 0.0f, 0.15f, 15.0f, TERRAIN_OBSTACLE);
  tg.setRect(27.85f, 0.0f, 28.0f, 15.0f, TERRAIN_OBSTACLE);
  // 12m dividing wall with a dead-end south lane and a tight 0.80m north corridor behind it
  tg.setRect(1.0f, 7.0f, 13.0f, 7.4f, TERRAIN_OBSTACLE);
  tg.setRect(1.0f, 5.6f, 13.0f, 6.0f, TERRAIN_OBSTACLE);
  tg.setRect(1.0f, 8.2f, 20.0f, 8.6f, TERRAIN_OBSTACLE);
  tg.setRect(0.0f, 0.0f, 1.2f, 15.0f, TERRAIN_OBSTACLE);

  LocalCostmap cm;
  CostmapConfig ccfg;
  ccfg.arena_length_m = 28.0f;
  ccfg.arena_width_m = 15.0f;
  cm.configure(ccfg);
  cm.update(1.0, Eigen::Isometry3d::Identity(), pose2d(10.0, 6.5, 0.0), 0.0, {}, &tg, true, false, false);

  AlwaysPlanAStar planner;
  PlannerConfig pcfg;
  planner.configure(pcfg);

  const Eigen::Vector2f start(10.0f, 6.5f);
  const Eigen::Vector2f goal(2.5f, 7.8f);
  (void)planner.plan(start, goal, cm, 1.0, &tg);
  planner.resetRerouteState();
  const auto t0 = std::chrono::steady_clock::now();
  const PlanResult res = planner.plan(start, goal, cm, 2.0, &tg);
  const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();

  ASSERT_GE(res.path.size(), 3u);
  EXPECT_NEAR(res.path.back().x(), goal.x(), 1e-3f);
  EXPECT_NEAR(res.path.back().y(), goal.y(), 1e-3f);
  float max_x = 0.0f;
  for (const auto& pt : res.path) max_x = std::max(max_x, pt.x());
  EXPECT_GT(max_x, 13.2f) << "Hairpin U-turn path must round east end of dividing wall (x > 13.2m)!";
  EXPECT_LT(ms, 15.0) << "560x300 RMUC hairpin U-turn plan exceeded budget: " << ms << "ms";
}

// 3D Traversable Static Surface Subtraction:
// 1. Fortress 18-deg ramps + flat top + arched ground under 12cm XY drift + 5cm Z drift => ZERO false dyn_occ!
// 2. Enemy robot standing ON TOP of the fortress AND a real physical wall are BOTH cleanly detected!
TEST(NavEngineTest, Fortress3DSurfaceSubtractionZeroFalseObstaclesAndDetectsEnemyOnTop) {
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 10.0f;
  cfg.arena_width_m = 8.0f;
  cfg.costmap.arena_length_m = 10.0f;
  cfg.costmap.arena_width_m = 8.0f;
  cfg.costmap.gimbal_height_m = 0.05f;
  cfg.costmap.normal_obs_z_max_m = 0.45f;
  cfg.costmap.duck_obs_z_max_m = 0.21f;
  eng.configure(cfg);

  auto& tg = eng.terrain();
  tg.createSynthetic(200, 160, 0.05f, 0.0f, 0.0f);
  // Build arched floor + square-pyramidal fortress centered at (5.0, 4.0):
  //   - Flat top [4.4, 5.6] x [3.4, 4.6] at z = 0.45m
  //   - Four 18-deg smooth ramps (width 1.0m) rising from z = 0.12m to 0.45m
  auto trueFortressZ = [](float x, float y) -> float {
    const float dx = std::max(0.0f, std::abs(x - 5.0f) - 0.60f);
    const float dy = std::max(0.0f, std::abs(y - 4.0f) - 0.60f);
    const float d = std::max(dx, dy);
    if (d <= 0.0f) return 0.45f;
    if (d < 1.0f) return 0.45f - 0.33f * d;
    return 0.12f;
  };
  for (int r = 0; r < 160; ++r) {
    const float y = (r + 0.5f) * 0.05f;
    for (int c = 0; c < 200; ++c) {
      const float x = (c + 0.5f) * 0.05f;
      const float z = trueFortressZ(x, y);
      const float dx = std::max(0.0f, std::abs(x - 5.0f) - 0.60f);
      const float dy = std::max(0.0f, std::abs(y - 4.0f) - 0.60f);
      const float d = std::max(dx, dy);
      const TerrainLabel lab = (d > 0.0f && d < 1.0f) ? TERRAIN_SLOPE : TERRAIN_FLAT;
      tg.setRect(x - 0.02f, y - 0.02f, x + 0.02f, y + 0.02f, lab, z, 1e6f, 0.0f);
    }
  }

  // Robot stands near the west ramp foot at (2.8, 4.0), with +10cm XY localization drift & +5cm ZLIO Z bias!
  const Eigen::Vector3f sensor_map(2.80f, 4.00f, 0.12f + 0.05f + 0.05f);
  std::vector<Eigen::Vector3f> scan;
  // Dense ground + fortress surface points shifted by +10cm X, +4cm Y, +5cm Z (simulating SLAM drift + Z bias!)
  for (float x = 1.5f; x <= 6.8f; x += 0.08f) {
    for (float y = 2.0f; y <= 6.0f; y += 0.08f) {
      const float z_true = trueFortressZ(x, y);
      const Eigen::Vector3f pm(x + 0.10f, y + 0.04f, z_true + 0.05f);
      scan.push_back(pm - sensor_map);
    }
  }

  const Eigen::Isometry3d T_og = pose2d(sensor_map.x(), sensor_map.y(), 0.0, sensor_map.z());
  eng.costmap().update(1.0, Eigen::Isometry3d::Identity(), T_og, 0.0, scan, &tg, true, false, true);

  // Verify ZERO false dynamic obstacles anywhere on the fortress ramps or flat top!
  int false_fortress_cells = 0;
  for (float x = 3.2f; x <= 6.8f; x += 0.05f) {
    for (float y = 2.2f; y <= 5.8f; y += 0.05f) {
      int c = 0, r = 0;
      if (eng.costmap().worldToCell(x, y, c, r) && eng.costmap().isCellDynamicOccupied(c, r)) {
        ++false_fortress_cells;
      }
    }
  }
  EXPECT_EQ(false_fortress_cells, 0) << "Fortress surface under 10cm XY + 5cm Z drift produced false dynamic obstacles!";

  // Now inject an enemy robot standing ON TOP of the fortress at (5.0, 4.0), height 0.25m above fortress top (z=0.70m)
  for (float dx = -0.10f; dx <= 0.10f; dx += 0.05f) {
    for (float dy = -0.10f; dy <= 0.10f; dy += 0.05f) {
      const Eigen::Vector3f enemy_pm(5.0f + dx, 4.0f + dy, 0.45f + 0.25f + 0.05f);
      scan.push_back(enemy_pm - sensor_map);
    }
  }
  eng.costmap().update(1.1, Eigen::Isometry3d::Identity(), T_og, 0.0, scan, &tg, true, false, true);
  int ec = 0, er = 0;
  ASSERT_TRUE(eng.costmap().worldToCell(5.0f, 4.0f, ec, er));
  EXPECT_TRUE(eng.costmap().isCellDynamicOccupied(ec, er))
      << "Enemy robot standing on top of the fortress MUST be detected!";
}

// Explicit TERRAIN_HARD_FORBIDDEN (steps, cliffs, wave roads, rule zones) is NEVER cleared by LiDAR rays,
// while physical TERRAIN_OBSTACLE walls ARE cleared when penetrated by 3D obstacle-band rays!
TEST(NavEngineTest, HardForbiddenNeverRayClearedWhilePhysicalWallClears) {
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 10.0f;
  cfg.arena_width_m = 8.0f;
  cfg.costmap.arena_length_m = 10.0f;
  cfg.costmap.arena_width_m = 8.0f;
  cfg.costmap.gimbal_height_m = 0.05f;
  cfg.costmap.normal_obs_z_max_m = 0.45f;
  cfg.costmap.allow_free_prior_ray_clear = true;
  cfg.costmap.prior_clear_confirm_s = 0.20f;
  cfg.costmap.prior_clear_hold_s = 4.0f;
  eng.configure(cfg);

  auto& tg = eng.terrain();
  tg.createSynthetic(200, 160, 0.05f, 0.0f, 0.0f);
  // (A) Physical moved wall box: TERRAIN_OBSTACLE at z=0.45m -> MUST clear on sustained ray penetration
  tg.setRect(3.20f, 4.80f, 3.80f, 5.40f, TERRAIN_OBSTACLE, 0.45f, 0.0f, 0.0f);
  // (B) Hard-forbidden step/wave zone: TERRAIN_HARD_FORBIDDEN at z=0.22m -> NEVER cleared even with elevated z!
  tg.setRect(3.20f, 2.60f, 3.80f, 3.20f, TERRAIN_HARD_FORBIDDEN, 0.22f, 0.0f, 0.0f);

  double t = 1.0;
  for (int i = 0; i < 6; ++i) {
    t += 0.08;
    NavStepInput in;
    in.now_s = t;
    in.T_odom_gimbal = pose2d(2.0, 4.0, 0.0, 0.05);
    in.has_goal = true;
    in.goal_xy = Eigen::Vector2f(6.0f, 4.0f);
    in.has_new_cloud = true;
    // Shoot obstacle-band rays (z=0.14m -> dz=0.09m) from (2.0, 4.0) out to x=5.8, y in [1.0, 7.0]
    // so rays cleanly penetrate BOTH Box (A) at (3.50, 5.10) and Hard-Forbidden (B) at (3.50, 2.90)
    for (float y = 1.0f; y <= 7.0f; y += 0.08f) {
      in.cloud_in_gimbal.emplace_back(3.8f, y - 4.0f, 0.09f);
    }
    eng.step(in);
  }

  int ca = 0, ra = 0, cb = 0, rb = 0;
  ASSERT_TRUE(eng.costmap().worldToCell(3.50f, 5.10f, ca, ra));
  ASSERT_TRUE(eng.costmap().worldToCell(3.50f, 2.90f, cb, rb));
  EXPECT_FALSE(eng.costmap().isCellOccupied(ca, ra, false))
      << "Physical TERRAIN_OBSTACLE penetrated by rays must clear for MPPI!";
  EXPECT_FALSE(eng.costmap().isCellStaticBaseOccupied(ca, ra))
      << "Physical TERRAIN_OBSTACLE penetrated by rays must clear for global A*!";
  EXPECT_TRUE(eng.costmap().isCellHardSafetyOccupied(cb, rb))
      << "TERRAIN_HARD_FORBIDDEN must be in hard_safety_occ_!";
  EXPECT_TRUE(eng.costmap().isCellOccupied(cb, rb, false))
      << "TERRAIN_HARD_FORBIDDEN must NEVER be cleared by rays!";
  EXPECT_TRUE(eng.costmap().isCellStaticBaseOccupied(cb, rb))
      << "TERRAIN_HARD_FORBIDDEN must NEVER be cleared for global A*!";
}

// Climbing a fortress ramp enforces SLOPE_ALIGN (yaw_mode=1); holding goal on top of the flat fortress
// center immediately resumes FREE_CRUISE (yaw_mode=0) so the sentry spins freely!
TEST(NavEngineTest, FortressHoldingResumesFreeSpinWhileRampStaysAligned) {
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 10.0f;
  cfg.arena_width_m = 8.0f;
  cfg.costmap.arena_length_m = 10.0f;
  cfg.costmap.arena_width_m = 8.0f;
  cfg.slope_exit_hysteresis_m = 0.35f;
  cfg.slope_exit_confirm_s = 0.50f;
  eng.configure(cfg);

  auto& tg = eng.terrain();
  tg.createSynthetic(200, 160, 0.05f, 0.0f, 0.0f);
  // Fortress west ramp [3.5, 4.4] x [3.0, 5.0] -> flat center [4.4, 5.6] x [3.0, 5.0]
  tg.setRect(3.5f, 3.0f, 4.4f, 5.0f, TERRAIN_SLOPE, 0.25f, 1e6f, 0.0f);
  tg.setRect(4.4f, 3.0f, 5.6f, 5.0f, TERRAIN_FLAT, 0.45f, 1e6f, 0.0f);

  // 1. On the ramp heading to fortress center (4.65, 4.0) -> must be SLOPE_ALIGN (yaw_mode=1)
  NavStepInput in;
  in.now_s = 1.0;
  in.T_odom_gimbal = pose2d(4.0, 4.0, 0.0, 0.30);
  in.has_goal = true;
  in.goal_xy = Eigen::Vector2f(4.65f, 4.0f);
  in.has_new_cloud = false;
  const NavStepOutput on_ramp = eng.step(in);
  EXPECT_EQ(on_ramp.passage_mode, PassageMode::SLOPE_ALIGN);
  EXPECT_EQ(on_ramp.yaw_mode, YAW_NAV_WR);

  // 2. Arrive at flat center (4.65, 4.0) — still only 0.25m (< slope_exit_hysteresis_m=0.35m) from ramp edge!
  //    Holding goal on TERRAIN_FLAT must immediately resume FREE_CRUISE (yaw_mode=0)!
  in.now_s = 1.02;
  in.T_odom_gimbal = pose2d(4.65, 4.0, 0.0, 0.50);
  const NavStepOutput hold_top = eng.step(in);
  EXPECT_EQ(hold_top.nav_state, "HOLDING_GOAL");
  EXPECT_EQ(hold_top.passage_mode, PassageMode::FREE_CRUISE);
  EXPECT_EQ(hold_top.yaw_mode, YAW_FREE_SPIN);
}

// No-prior mode 2.5D coarse slope filter: smooth 18-deg ramp connected to robot floor is NOT flagged
// as an obstacle, while a vertical box on the floor IS flagged!
TEST(NavEngineTest, NoPriorSmoothRampNotFlaggedWhileVerticalBoxDetected) {
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.use_prior_terrain_map = false;
  cfg.arena_length_m = 10.0f;
  cfg.arena_width_m = 8.0f;
  cfg.costmap.arena_length_m = 10.0f;
  cfg.costmap.arena_width_m = 8.0f;
  cfg.costmap.gimbal_height_m = 0.05f;
  cfg.costmap.normal_obs_z_max_m = 0.45f;
  eng.configure(cfg);

  const Eigen::Vector3f sensor(2.0f, 4.0f, 0.05f);
  std::vector<Eigen::Vector3f> scan;
  // Flat floor x in [1.0, 3.0], y in [2.5, 5.5] at z = 0.00m
  for (float x = 1.0f; x <= 3.0f; x += 0.06f) {
    for (float y = 2.5f; y <= 5.5f; y += 0.06f) {
      scan.push_back(Eigen::Vector3f(x, y, 0.0f) - sensor);
    }
  }
  // Smooth 18-deg ramp x in [3.0, 4.2], y in [3.2, 4.8] rising z = 0.00 -> 0.39m
  for (float x = 3.05f; x <= 4.2f; x += 0.06f) {
    const float z = 0.325f * (x - 3.0f);
    for (float y = 3.2f; y <= 4.8f; y += 0.06f) {
      scan.push_back(Eigen::Vector3f(x, y, z) - sensor);
    }
  }
  // Vertical obstacle box at x in [2.6, 2.9], y in [2.6, 2.9], z = 0.00..0.32m
  for (float x = 2.6f; x <= 2.9f; x += 0.05f) {
    for (float y = 2.6f; y <= 2.9f; y += 0.05f) {
      for (float z = 0.10f; z <= 0.32f; z += 0.05f) {
        scan.push_back(Eigen::Vector3f(x, y, z) - sensor);
      }
    }
  }

  const Eigen::Isometry3d T_og = pose2d(sensor.x(), sensor.y(), 0.0, sensor.z());
  eng.costmap().update(1.0, Eigen::Isometry3d::Identity(), T_og, 0.0, scan, nullptr, false, false, true);

  int rc = 0, rr = 0;
  ASSERT_TRUE(eng.costmap().worldToCell(3.75f, 4.0f, rc, rr));
  EXPECT_FALSE(eng.costmap().isCellDynamicOccupied(rc, rr))
      << "Smooth 18-deg ramp in no-prior mode must NOT be flagged as an obstacle!";

  int bc = 0, br = 0;
  ASSERT_TRUE(eng.costmap().worldToCell(2.75f, 2.75f, bc, br));
  EXPECT_TRUE(eng.costmap().isCellDynamicOccupied(bc, br))
      << "Vertical box on floor in no-prior mode MUST be detected as an obstacle!";
}

// Open-space stationary startup with static-friction deadband (vel_map stays 0):
// MPPI command must ramp cleanly above 0.45 m/s within 4 ticks (never trapped at 0.20 m/s!).
TEST(NavEngineTest, MppiOpenSpaceStartupBreaksStaticFrictionDeadband) {
  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 10.0f;
  cfg.arena_width_m = 8.0f;
  cfg.costmap.arena_length_m = 10.0f;
  cfg.costmap.arena_width_m = 8.0f;
  eng.configure(cfg);
  eng.terrain().createSynthetic(200, 160, 0.05f, 0.0f, 0.0f);

  NavStepInput in;
  in.T_odom_gimbal = pose2d(2.0, 4.0, 0.0, 0.05);
  in.vel_map = Eigen::Vector2f::Zero();  // Chassis held by static friction
  in.has_goal = true;
  in.goal_xy = Eigen::Vector2f(7.5f, 4.0f);
  in.has_new_cloud = false;

  float peak_vx = 0.0f;
  for (int i = 0; i < 6; ++i) {
    in.now_s = 1.0 + i * 0.02;
    const NavStepOutput out = eng.step(in);
    peak_vx = std::max(peak_vx, out.vx_gimbal);
  }
  EXPECT_GT(peak_vx, 0.50f) << "Open-space startup trapped in 0.20 m/s static-friction deadband!";
  EXPECT_LE(peak_vx, 0.95f) << "Startup lead cap should stay bounded below runaway windup!";
}

// Regression (B1 + B14): RMUC2027_V1.1.0_terrain full-arena reachability into notorious Red NW / Blue SE
// pockets + single-pixel CAD seam pothole healing.
TEST(NavEngineTest, RmucV110FullArenaPocketsCompleteAndPotholesHealed) {
  const std::string terrain_bin = "maps/rmuc/RMUC2027_V1.1.0_terrain/terrain.bin";
  if (!std::filesystem::exists(terrain_bin)) {
    GTEST_SKIP() << "RMUC V1.1.0 terrain.bin not present at " << terrain_bin;
  }
  TerrainGrid tg;
  std::string err;
  ASSERT_TRUE(tg.loadBin(terrain_bin, &err)) << err;

  // B14: The 3 isolated 2.5cm CAD triangle-seam potholes on FLAT decks must be healed on loadBin
  EXPECT_GT(tg.groundZAt(15.713f, 2.388f), 0.35f);
  EXPECT_GT(tg.groundZAt(16.213f, 3.138f), 0.35f);
  EXPECT_GT(tg.groundZAt(10.988f, 10.638f), 0.35f);

  CostmapConfig ccfg;
  ccfg.arena_length_m = 28.2f;
  ccfg.arena_width_m = 15.2f;
  ccfg.gimbal_height_m = 0.05f;
  LocalCostmap cm;
  cm.configure(ccfg);
  cm.update(0.0, Eigen::Isometry3d::Identity(), Eigen::Isometry3d::Identity(), 0.0, {}, &tg, true, false, false);

  AlwaysPlanAStar planner;
  const std::vector<std::pair<Eigen::Vector2f, Eigen::Vector2f>> hard_pairs = {
      {{1.8f, 1.5f}, {6.2f, 12.1f}},
      {{24.5f, 12.0f}, {6.2f, 12.1f}},
      {{2.5f, 3.0f}, {22.6f, 2.3f}},
      {{15.0f, 13.3f}, {21.8f, 1.5f}},
      {{22.6f, 2.3f}, {5.6f, 12.3f}},
  };
  for (const auto& [s, g] : hard_pairs) {
    planner.resetRerouteState();
    const PlanResult r = planner.plan(s, g, cm, 1.0, &tg);
    EXPECT_TRUE(r.reached_goal) << "Pair (" << s.x() << "," << s.y() << ")->(" << g.x() << "," << g.y() << ") truncated!";
    EXPECT_EQ(r.status, "OK");
    ASSERT_FALSE(r.path.empty());
    EXPECT_LT((r.path.back() - g).norm(), 0.25f);
    for (const auto& pt : r.path) {
      int c = 0, row = 0;
      if (cm.worldToCell(pt.x(), pt.y(), c, row)) {
        EXPECT_FALSE(cm.isCellHardSafetyOccupied(c, row));
      }
    }
  }
}

// Regression (B18): RMUC V1.1.0 parallel tunnels T5/T6 geodesic isolation — exiting T5 into adjacent lane
// (15.10, 13.36) stands up cleanly (zero cross-wall double-dilation lock), and banning T5 never taints T6.
TEST(NavEngineTest, RmucV110ParallelTunnelsT5T6GeodesicIsolation) {
  const std::string terrain_bin = "maps/rmuc/RMUC2027_V1.1.0_terrain/terrain.bin";
  if (!std::filesystem::exists(terrain_bin)) {
    GTEST_SKIP() << "RMUC V1.1.0 terrain.bin not present at " << terrain_bin;
  }
  TerrainGrid tg;
  std::string err;
  ASSERT_TRUE(tg.loadBin(terrain_bin, &err)) << err;
  tg.rebuildTunnelTrigger(1.0f);
  tg.rebuildTunnelDuck(0.45f);

  // T5 exit at (15.10, 13.36) is 1.91m past T5 lintel and across the 0.175m dividing wall from T6!
  EXPECT_FALSE(tg.inTunnelDuck(15.10f, 13.36f));
  EXPECT_TRUE(tg.bodyCompletelyOutsideTunnel(15.10f, 13.36f, 0.67f));
  // Even directly opposite T6 across the dividing wall on T5's east lane (14.10, 13.33), geodesic distance
  // from T5 is ~0.91m > 0.67m and MUST NOT bleed across the 0.175m wall from T6!
  EXPECT_GT(tg.tunnelGeoDistance(14.10f, 13.33f), 0.70f);
  EXPECT_TRUE(tg.bodyCompletelyOutsideTunnel(14.10f, 13.33f, 0.67f));

  // Banning T5 component must NOT stamp cells inside T6's passable lane (13.98, 14.30)
  std::vector<Eigen::Vector2f> t5_pts;
  ASSERT_TRUE(tg.collectTunnelComponentPoints(13.02f, 13.33f, 1.0f, 0.45f, t5_pts));
  ASSERT_FALSE(t5_pts.empty());
  for (const auto& pt : t5_pts) {
    EXPECT_FALSE(pt.x() > 13.75f && pt.x() < 14.20f && pt.y() > 13.90f && pt.y() < 14.70f)
        << "T5 component ban bled across dividing wall into T6 at (" << pt.x() << "," << pt.y() << ")!";
  }
}

// Regression (B2 + B7 + B10 + B12): 0.80m flat chute standstill breakaway, near-wall 3-DOF arrival,
// OOB goal projection to HOLDING_GOAL, and global fold-actuator failure banning all tunnels.
TEST(NavEngineTest, CompetitionArchitectureChuteBreakawayNearWallOobAndGlobalFoldFail) {
  // 1. 0.80m flat chute standstill breakaway (start_cl <= 0.103m < 0.12m) -> must break 0.20 m/s lock!
  {
    NavEngine eng;
    NavEngineConfig cfg;
    cfg.arena_length_m = 10.0f;
    cfg.arena_width_m = 6.0f;
    cfg.costmap.arena_length_m = 10.0f;
    cfg.costmap.arena_width_m = 6.0f;
    eng.configure(cfg);
    eng.terrain().createSynthetic(200, 120, 0.05f, 0.0f, 0.0f);
    eng.terrain().setRect(3.0f, 0.0f, 7.0f, 2.60f, TERRAIN_OBSTACLE);
    eng.terrain().setRect(3.0f, 3.40f, 7.0f, 6.0f, TERRAIN_OBSTACLE);
    eng.terrain().setRect(4.5f, 2.60f, 5.5f, 3.40f, TERRAIN_TUNNEL, 0.0f, 0.25f, 0.0f);
    eng.terrain().rebuildTunnelTrigger(1.0f);
    eng.terrain().rebuildTunnelDuck(0.45f);

    NavStepInput in;
    in.T_odom_gimbal = pose2d(3.8, 3.0, 0.0);
    in.vel_map = Eigen::Vector2f::Zero();
    in.has_goal = true;
    in.goal_xy = Eigen::Vector2f(8.5f, 3.0f);
    in.has_fold_state = true;
    in.fold_state = FOLD_FOLDED;
    in.has_new_cloud = false;
    float peak_vx = 0.0f;
    for (int i = 0; i < 15; ++i) {
      in.now_s = 1.0 + i * 0.02;
      const NavStepOutput out = eng.step(in);
      peak_vx = std::max(peak_vx, out.vx_gimbal);
    }
    EXPECT_GT(peak_vx, 0.90f) << "0.80m flat chute standstill deadlocked below 0.90 m/s!";
  }

  // 2. OOB goal (-4, -4) projects cleanly to legal arena boundary and reaches HOLDING_GOAL without ESCAPE_STUCK
  {
    NavEngine eng;
    NavEngineConfig cfg;
    cfg.arena_length_m = 10.0f;
    cfg.arena_width_m = 6.0f;
    cfg.costmap.arena_length_m = 10.0f;
    cfg.costmap.arena_width_m = 6.0f;
    eng.configure(cfg);
    eng.terrain().createSynthetic(200, 120, 0.05f, 0.0f, 0.0f);

    Eigen::Vector2f pos(2.0f, 2.0f);
    Eigen::Vector2f vel(0.0f, 0.0f);
    NavStepInput in;
    in.has_goal = true;
    in.goal_xy = Eigen::Vector2f(-4.0f, -4.0f);
    in.has_new_cloud = false;
    bool held = false;
    for (int i = 0; i < 300; ++i) {
      in.now_s = 1.0 + i * 0.02;
      in.T_odom_gimbal = pose2d(pos.x(), pos.y(), 0.0);
      in.vel_map = vel;
      const NavStepOutput out = eng.step(in);
      EXPECT_TRUE(out.plan.hard_safety_projected);
      EXPECT_FALSE(out.plan.goal_in_obstacle);
      if (out.nav_state == "HOLDING_GOAL") {
        held = true;
        break;
      }
      vel = Eigen::Vector2f(out.vx_gimbal, out.vy_gimbal);
      pos += vel * 0.02f;
    }
    EXPECT_TRUE(held) << "OOB goal (-4,-4) must project to legal boundary and settle in HOLDING_GOAL!";
  }

  // 3. Global fold-actuator degradation: WAITING_FOLD stuck in FOLDING for >= fold_wait_timeout_s (3.5s)
  //    globally degrades fold capability, bans ALL tunnels, and switches to open bypass route!
  {
    NavEngine eng;
    NavEngineConfig cfg;
    cfg.arena_length_m = 12.0f;
    cfg.arena_width_m = 8.0f;
    cfg.costmap.arena_length_m = 12.0f;
    cfg.costmap.arena_width_m = 8.0f;
    cfg.require_fold_feedback = true;
    cfg.fold_wait_timeout_s = 2.0f;
    eng.configure(cfg);
    eng.terrain().createSynthetic(240, 160, 0.05f, 0.0f, 0.0f);
    // Dividing wall at x in [5.5, 6.5] with tunnel at y in [3.6, 4.4] and open bypass at y in [6.2, 7.6]
    eng.terrain().setRect(5.5f, 0.0f, 6.5f, 3.6f, TERRAIN_OBSTACLE);
    eng.terrain().setRect(5.5f, 4.4f, 6.5f, 6.2f, TERRAIN_OBSTACLE);
    eng.terrain().setRect(5.5f, 3.6f, 6.5f, 4.4f, TERRAIN_TUNNEL, 0.0f, 0.25f, 0.0f);
    eng.terrain().rebuildTunnelTrigger(1.0f);
    eng.terrain().rebuildTunnelDuck(0.45f);

    NavStepInput in;
    in.T_odom_gimbal = pose2d(4.85, 4.0, 0.0);  // Inside WAITING_FOLD gate standoff
    in.has_goal = true;
    in.goal_xy = Eigen::Vector2f(9.0f, 4.0f);
    in.has_fold_state = true;
    in.fold_state = FOLD_FOLDING;  // Jammed folding!
    in.has_new_cloud = false;
    bool degraded = false;
    bool exited_duck = false;
    for (int i = 0; i < 160; ++i) {
      in.now_s = 1.0 + i * 0.02;
      const NavStepOutput out = eng.step(in);
      if (out.fold_capability_degraded) {
        degraded = true;
        if (out.passage_mode != PassageMode::TUNNEL_DUCK) {
          exited_duck = true;
          break;
        }
      }
    }
    EXPECT_TRUE(degraded) << "Jammed FOLDING must trigger fold_capability_degraded after fold_wait_timeout_s!";
    EXPECT_TRUE(exited_duck) << "After global fold degradation outside lintel, must exit TUNNEL_DUCK and bypass!";
  }
}

// Regression (B2 DOB + B9 streaming):
// 1. Real 20-deg RMUC Red Fortress ramp under 3.35 m/s^2 gravity drag: DOB MPPI must break the receding-horizon
//    equilibrium near d = 0.8-1.0m and climb all the way onto the flat fortress top (6.30, 7.60) in HOLDING_GOAL!
// 2. 10Hz streaming Figure-8 target updates (delta ~ 0.12m < 0.60m): preserving warm_u_ & momentum tracks tightly!
TEST(NavEngineTest, SlopeDisturbanceObserverClimbs20DegFortressAndTracks10HzFigure8) {
  // 1. Closed-loop 20-deg gravity ramp climb on real RMUC V1.1.0 Red Fortress
  const std::string terrain_bin = "maps/rmuc/RMUC2027_V1.1.0_terrain/terrain.bin";
  if (std::filesystem::exists(terrain_bin)) {
    NavEngine eng;
    NavEngineConfig cfg;
    cfg.arena_length_m = 28.2f;
    cfg.arena_width_m = 15.2f;
    cfg.costmap.arena_length_m = 28.2f;
    cfg.costmap.arena_width_m = 15.2f;
    cfg.costmap.gimbal_height_m = 0.05f;
    eng.configure(cfg);
    std::string err;
    ASSERT_TRUE(eng.loadTerrainBin(terrain_bin, &err)) << err;

    // Start at west ramp base (4.60, 7.60), climb uphill (+X) onto fortress center (6.30, 7.60)
    Eigen::Vector2f pos(4.60f, 7.60f);
    Eigen::Vector2f vel(0.0f, 0.0f);
    float yaw_base = 0.0f;
    bool reached_top = false;
    NavStepInput in;
    in.has_goal = true;
    in.goal_xy = Eigen::Vector2f(6.30f, 7.60f);
    in.has_new_cloud = false;
    constexpr float kDt = 0.02f;
    for (int i = 0; i < 400; ++i) {
      in.now_s = 1.0 + i * kDt;
      in.T_odom_gimbal = pose2d(pos.x(), pos.y(), 0.0, eng.terrain().groundZAt(pos.x(), pos.y()) + 0.05f);
      in.yaw_enc_rad = -yaw_base;
      in.vel_map = vel;
      const NavStepOutput out = eng.step(in);
      if (out.nav_state == "HOLDING_GOAL" && (pos - in.goal_xy).norm() <= 0.16f) {
        reached_top = true;
        break;
      }
      // Realistic wheel-PID + 20-deg ramp gravity drag model (when on TERRAIN_SLOPE, steady-state
      // gravity eats ~0.55 m/s of velocity command along -X!)
      const Eigen::Vector2f u_cmd(out.vx_gimbal, out.vy_gimbal);
      const bool on_ramp = (eng.terrain().labelAt(pos.x(), pos.y()) == TERRAIN_SLOPE);
      const Eigen::Vector2f grav_drag = on_ramp ? Eigen::Vector2f(-0.55f, 0.0f) : Eigen::Vector2f::Zero();
      const Eigen::Vector2f v_target = u_cmd + grav_drag;
      vel += std::clamp(kDt / 0.10f, 0.0f, 1.0f) * (v_target - vel);
      pos += vel * kDt;
      yaw_base += out.wr_radps * kDt;
    }
    EXPECT_TRUE(reached_top) << "DOB MPPI stalled on 20-deg Red Fortress ramp at (" << pos.x() << "," << pos.y()
                             << ") d=" << (pos - in.goal_xy).norm();
  }

  // 2. 10Hz streaming Figure-8 tracking (preserving warm_u_ & momentum)
  {
    NavEngine eng;
    NavEngineConfig cfg;
    cfg.arena_length_m = 10.0f;
    cfg.arena_width_m = 10.0f;
    cfg.costmap.arena_length_m = 10.0f;
    cfg.costmap.arena_width_m = 10.0f;
    eng.configure(cfg);
    eng.terrain().createSynthetic(200, 200, 0.05f, 0.0f, 0.0f);

    Eigen::Vector2f pos(5.0f, 5.0f);
    Eigen::Vector2f vel(0.0f, 0.0f);
    NavStepInput in;
    in.has_goal = true;
    in.has_new_cloud = false;
    double err_sum = 0.0;
    int err_cnt = 0;
    constexpr float kDt = 0.02f;
    for (int i = 0; i < 400; ++i) {
      const float tau = i * kDt;
      // Update goal at 10Hz (every 5 ticks)
      const float tau_q = std::floor(tau * 10.0f) * 0.1f;
      in.goal_xy = Eigen::Vector2f(5.0f + 1.2f * std::sin(0.6f * tau_q), 5.0f + 1.0f * std::sin(1.2f * tau_q));
      in.now_s = 1.0 + tau;
      in.T_odom_gimbal = pose2d(pos.x(), pos.y(), 0.0);
      in.vel_map = vel;
      const NavStepOutput out = eng.step(in);
      const Eigen::Vector2f u_cmd(out.vx_gimbal, out.vy_gimbal);
      vel += 0.25f * (u_cmd - vel);
      pos += vel * kDt;
      if (tau >= 1.5f) {
        err_sum += (pos - in.goal_xy).norm();
        ++err_cnt;
      }
    }
    const double mean_err = err_sum / std::max(1, err_cnt);
    EXPECT_LT(mean_err, 0.70) << "10Hz streaming Figure-8 tracking lag too high: " << mean_err << "m";
  }
}

// RC1: CostView::cellCost(d, aligned) must be strictly C^0 continuous & monotonically non-increasing
// across d in [0.0, 2.0] for both aligned and open curves, and aligned_corridor_mask must cover
// slope_3 / slope_30 / tunnel_5 chutes while NOT flagging open-field single walls.
TEST(NavEngineTest, CostViewCellCostStrictlyMonotonicForAlignedAndOpen) {
  // 1. Curve continuity, monotonicity, and target bands for aligned=true & aligned=false
  {
    LocalCostmap cm;
    CostmapConfig cfg;
    cfg.arena_length_m = 10.0f;
    cfg.arena_width_m = 8.0f;
    cm.configure(cfg);
    const auto cv = cm.makeCostView(/*ignore_dynamic=*/false);

    for (bool aligned : {true, false}) {
      float prev_c = cv.cellCost(0.0f, aligned);
      for (int i = 1; i <= 2000; ++i) {
        const float d = static_cast<float>(i) * 0.001f;
        const float c = cv.cellCost(d, aligned);
        EXPECT_LE(c, prev_c + 1e-5f) << "Non-monotonic cellCost at d=" << d << " aligned=" << aligned;
        // Steepest linear pinch slope is 120 / 0.297 = 404/m -> 0.404 per 0.001m step; any cliff jumps >> 0.5
        EXPECT_LT(prev_c - c, 0.50f) << "Discontinuity/cliff in cellCost near d=" << d << " aligned=" << aligned;
        prev_c = c;
      }
      EXPECT_NEAR(cv.cellCost(2.0f, aligned), 1.0f, 1e-5f);
    }

    for (int i = 0; i <= 200; ++i) {
      const float d = static_cast<float>(i) * 0.01f;
      EXPECT_LE(cv.cellCost(d, true), cv.cellCost(d, false) + 1e-5f)
          << "Aligned cost should never exceed open cost at d=" << d;
    }
    // Aligned narrow-chute band (esdf = 0.35-0.42m): ~1.5-2.5 / m (not 17-29 / m!)
    EXPECT_GE(cv.cellCost(0.42f, true), 1.4f);
    EXPECT_LE(cv.cellCost(0.35f, true), 2.5f);
    EXPECT_NEAR(cv.cellCost(0.375f, true), 1.91f, 0.15f);
    // Open-field balanced SpinBand: keeps wall margin >= 0.50m while avoiding 17-29 / m cliff
    EXPECT_GT(cv.cellCost(0.50f, false), 1.8f);
    EXPECT_LT(cv.cellCost(0.375f, false), 5.0f);
  }

  // 2. Synthetic open room with a single south wall + a 0.85m two-sided narrow chute
  {
    TerrainGrid tg;
    tg.createSynthetic(240, 160, 0.05f, 0.0f, 0.0f);  // 12m x 8m
    tg.setRect(0.0f, 0.0f, 12.0f, 0.25f, TERRAIN_OBSTACLE);   // open-field single south wall
    // 0.85m narrow chute at x in [5.0, 7.0], y in [4.0, 4.85]
    tg.setRect(5.0f, 3.4f, 7.0f, 4.00f, TERRAIN_OBSTACLE);
    tg.setRect(5.0f, 4.85f, 7.0f, 5.45f, TERRAIN_OBSTACLE);

    LocalCostmap cm;
    CostmapConfig cfg;
    cfg.arena_length_m = 12.0f;
    cfg.arena_width_m = 8.0f;
    cm.configure(cfg);
    cm.update(0.0, Eigen::Isometry3d::Identity(), pose2d(2.0, 2.0, 0.0), 0.0, {}, &tg, true, false, false);

    int c = 0, r = 0;
    // Open-field single wall (no opposite wall within 1.2m): MUST NOT be marked aligned
    ASSERT_TRUE(cm.worldToCell(6.0f, 0.60f, c, r));
    EXPECT_FALSE(cm.isCellAlignedCorridor(c, r)) << "Open-field single wall must NOT be in aligned_corridor_mask!";
    ASSERT_TRUE(cm.worldToCell(6.0f, 0.45f, c, r));
    EXPECT_FALSE(cm.isCellAlignedCorridor(c, r)) << "Open-field single wall edge must NOT be in aligned_corridor_mask!";

    // Two-sided 0.85m narrow chute (center and edge): MUST be marked aligned
    ASSERT_TRUE(cm.worldToCell(6.0f, 4.42f, c, r));
    EXPECT_TRUE(cm.isCellAlignedCorridor(c, r)) << "Static 0.85m narrow chute center must be in aligned_corridor_mask!";
    ASSERT_TRUE(cm.worldToCell(6.0f, 4.12f, c, r));
    EXPECT_TRUE(cm.isCellAlignedCorridor(c, r)) << "Static 0.85m narrow chute wall-graze band must be in aligned_corridor_mask!";
  }

  // 3. Real RMUC V1.1.0 terrain: slope_3, slope_30, and tunnel_5 chutes covered; open-arena wall excluded
  const std::string terrain_bin = "maps/rmuc/RMUC2027_V1.1.0_terrain/terrain.bin";
  if (std::filesystem::exists(terrain_bin)) {
    TerrainGrid tg;
    std::string err;
    ASSERT_TRUE(tg.loadBin(terrain_bin, &err)) << err;
    tg.rebuildTunnelTrigger(1.0f);
    tg.rebuildTunnelDuck(0.45f);

    LocalCostmap cm;
    CostmapConfig ccfg;
    ccfg.arena_length_m = 28.2f;
    ccfg.arena_width_m = 15.2f;
    ccfg.gimbal_height_m = 0.05f;
    cm.configure(ccfg);
    cm.update(0.0, Eigen::Isometry3d::Identity(), pose2d(14.0, 7.5, 0.0), 0.0, {}, &tg, true, false, false);

    const std::vector<std::pair<const char*, Eigen::Vector2f>> must_be_aligned = {
        {"slope_3 west (tgeo>1m)", {13.50f, 1.40f}},
        {"slope_3 mid", {13.76f, 1.40f}},
        {"slope_30 east (tgeo>1m)", {14.50f, 13.33f}},
        {"tunnel_5 narrow lane", {12.20f, 13.33f}},
        {"tunnel_6 west chute (tgeo>2.5m)", {11.30f, 14.30f}},
        {"tunnel_1 east chute (tgeo>1.3m)", {15.50f, 0.44f}},
    };
    for (const auto& [name, pt] : must_be_aligned) {
      int c = 0, r = 0;
      ASSERT_TRUE(cm.worldToCell(pt.x(), pt.y(), c, r)) << name;
      EXPECT_TRUE(cm.isCellAlignedCorridor(c, r))
          << name << " at (" << pt.x() << "," << pt.y() << ") must be in aligned_corridor_mask!";
      EXPECT_LT(cm.cellTraversalCost(c, r, true), 3.0f)
          << name << " aligned cost must stay low (<3.0/m), not 17-29/m!";
    }

    // Open-arena single wall (north wall at y=13.80 facing wide open arena south at (11.30, 13.33))
    // and open mid-arena (6.0, 4.5) must stay !aligned (two-sided check rejects single walls!).
    int c_open = 0, r_open = 0;
    ASSERT_TRUE(cm.worldToCell(11.30f, 13.33f, c_open, r_open));
    EXPECT_FALSE(cm.isCellAlignedCorridor(c_open, r_open))
        << "Single wall facing open arena at (11.30, 13.33) must NOT be over-classified as aligned corridor!";
    ASSERT_TRUE(cm.worldToCell(6.0f, 4.5f, c_open, r_open));
    EXPECT_FALSE(cm.isCellAlignedCorridor(c_open, r_open));
  }
}

// RC1 + RC2 + RC3 + RC4 regression for real RMUC G#13:
// (16.471, 0.407) -> (16.959, 1.417) in SE elevated lane must:
// 1. Keep SE y=1.0 drop wall 100% hard-safety sealed and take the ~10m short route (T1 -> S3 -> T2) on clean static;
// 2. Stay on the ~10m route with status=OK (NO detour, NO false GOAL_IN_OBSTACLE_RAM) under 8-10cm wall grazes;
// 3. Detour cleanly around a genuine center-tunnel obstacle blocking tunnel_2, and recover back to ~10m promptly
//    once the transient blocker clears (no 10s-16s irreversible detour lock-in!).
TEST(NavEngineTest, G13_SE_ElevatedLaneUsesShortRouteEvenWithWallGrazesAndRecoversFromTransientBlock) {
  const std::string terrain_bin = "maps/rmuc/RMUC2027_V1.1.0_terrain/terrain.bin";
  if (!std::filesystem::exists(terrain_bin)) {
    GTEST_SKIP() << "RMUC terrain.bin not present at " << terrain_bin;
  }

  auto pathLength = [](const std::vector<Eigen::Vector2f>& p) -> float {
    float len = 0.0f;
    for (size_t i = 0; i + 1 < p.size(); ++i) len += (p[i + 1] - p[i]).norm();
    return len;
  };

  NavEngine eng;
  NavEngineConfig cfg;
  cfg.arena_length_m = 28.2f;
  cfg.arena_width_m = 15.2f;
  cfg.costmap.arena_length_m = 28.2f;
  cfg.costmap.arena_width_m = 15.2f;
  cfg.costmap.gimbal_height_m = 0.05f;
  cfg.costmap.normal_obs_z_max_m = 0.45f;
  cfg.costmap.duck_obs_z_max_m = 0.21f;
  cfg.costmap.obstacle_ttl_s = 0.8f;
  eng.configure(cfg);
  std::string err;
  ASSERT_TRUE(eng.loadTerrainBin(terrain_bin, &err)) << err;

  const Eigen::Vector2f start_xy(16.471f, 0.407f);
  const Eigen::Vector2f goal_xy(16.959f, 1.417f);
  const float z_start = eng.terrain().groundZAt(start_xy.x(), start_xy.y(), 0.318f);

  // 1. Clean static map -> ~10m route via T1 -> S3 -> T2, zero hard-safety crossings
  NavStepInput in;
  in.now_s = 1.0;
  in.T_odom_gimbal = pose2d(start_xy.x(), start_xy.y(), 0.0, z_start + 0.05f);
  in.has_goal = true;
  in.goal_xy = goal_xy;
  in.has_new_cloud = false;
  const NavStepOutput out_clean = eng.step(in);

  ASSERT_TRUE(out_clean.plan.reached_goal);
  EXPECT_EQ(out_clean.plan.status, "OK");
  EXPECT_FALSE(out_clean.plan.goal_in_obstacle);
  const float len_clean = pathLength(out_clean.plan.path);
  EXPECT_GT(len_clean, 8.5f) << "SE y=1.0 drop wall must stay sealed (direct 1.1m jump is illegal)!";
  EXPECT_LT(len_clean, 12.0f) << "Clean G#13 must take ~10m short route via T1->S3->T2, got " << len_clean << "m!";
  for (const auto& pt : out_clean.plan.path) {
    int c = 0, r = 0;
    if (eng.costmap().worldToCell(pt.x(), pt.y(), c, r)) {
      EXPECT_FALSE(eng.costmap().isCellHardSafetyOccupied(c, r));
    }
  }

  // 2. Inject 8-10cm wall-grazing returns near goal (y=1.11 vs wall y=1.025) & slope_3 (y=1.73 vs wall y=1.825):
  //    must NOT trigger false GOAL_IN_OBSTACLE_RAM and must NOT flip to 32m north detour!
  const float z_goal = eng.terrain().groundZAt(goal_xy.x(), goal_xy.y(), 0.144f);
  std::vector<Eigen::Vector3f> graze_cloud;
  for (float wx = 16.55f; wx <= 17.35f; wx += 0.05f) {
    const float dz = (z_goal + 0.14f) - (z_start + 0.05f);
    for (int rep = 0; rep < 3; ++rep) {
      graze_cloud.emplace_back(wx - start_xy.x(), 1.11f - start_xy.y(), dz);
    }
  }
  for (float wx = 13.20f; wx <= 14.00f; wx += 0.05f) {
    const float z_s = eng.terrain().groundZAt(wx, 1.40f, 0.25f);
    const float dz = (z_s + 0.14f) - (z_start + 0.05f);
    for (int rep = 0; rep < 3; ++rep) {
      graze_cloud.emplace_back(wx - start_xy.x(), 1.73f - start_xy.y(), dz);
    }
  }
  NavStepOutput out_graze;
  for (int k = 0; k < 4; ++k) {
    in.now_s = 1.2 + k * 0.2;
    in.cloud_in_gimbal = graze_cloud;
    in.has_new_cloud = true;
    out_graze = eng.step(in);
  }
  EXPECT_EQ(out_graze.plan.status, "OK")
      << "8-10cm wall grazes near goal/slope_3 must NOT trigger false GOAL_IN_OBSTACLE_RAM or detour!";
  EXPECT_FALSE(out_graze.plan.goal_in_obstacle);
  EXPECT_GE(eng.costmap().planningSignedDistance(goal_xy.x(), goal_xy.y(), false), 0.30f);
  EXPECT_LT(pathLength(out_graze.plan.path), 12.0f)
      << "8-10cm wall grazes must NOT flip G#13 onto the 32.7m north detour!";

  // 3. Inject a real enemy obstacle blocking tunnel_2 center (14.90, 1.41) -> must detect & detour cleanly,
  //    then clear the blocker -> must recover back to ~10m promptly (not locked out for 10-16s!).
  const float z_t2 = eng.terrain().groundZAt(14.90f, 1.41f, 0.145f);
  std::vector<Eigen::Vector3f> t2_block_cloud;
  for (float wx = 14.70f; wx <= 15.10f; wx += 0.05f) {
    for (float wy = 1.28f; wy <= 1.54f; wy += 0.05f) {
      const float dz = (z_t2 + 0.14f) - (z_start + 0.05f);
      for (int rep = 0; rep < 3; ++rep) {
        t2_block_cloud.emplace_back(wx - start_xy.x(), wy - start_xy.y(), dz);
      }
    }
  }
  bool detoured_on_real_block = false;
  double t_cur = 2.0;
  for (int k = 0; k < 5; ++k) {
    t_cur += 0.2;
    in.now_s = t_cur;
    in.cloud_in_gimbal = t2_block_cloud;
    in.has_new_cloud = true;
    const NavStepOutput out_blk = eng.step(in);
    if (pathLength(out_blk.plan.path) > 20.0f) {
      detoured_on_real_block = true;
    }
  }
  int ct2 = 0, rt2 = 0;
  ASSERT_TRUE(eng.costmap().worldToCell(14.90f, 1.41f, ct2, rt2));
  EXPECT_TRUE(eng.costmap().isCellDynamicOccupied(ct2, rt2))
      << "Genuine mid-corridor obstacle in tunnel_2 (esdf_s >= 0.18m) MUST still be detected!";
  ASSERT_TRUE(detoured_on_real_block)
      << "Real obstacle blocking tunnel_2 must trigger clean detour around north arena!";

  // Clear obstacle and advance up to 3.0s (well below old 10s bottleneck ban & 16s cooldown!)
  bool recovered_short = false;
  float recovered_len = 999.0f;
  for (int k = 0; k < 15; ++k) {
    t_cur += 0.2;
    in.now_s = t_cur;
    in.cloud_in_gimbal.clear();
    in.has_new_cloud = false;
    const NavStepOutput out_rec = eng.step(in);
    const float l = pathLength(out_rec.plan.path);
    if (l < 12.0f && out_rec.plan.reached_goal) {
      recovered_short = true;
      recovered_len = l;
      break;
    }
  }
  EXPECT_TRUE(recovered_short)
      << "After transient tunnel_2 blocker clears, G#13 must recover back to ~10m short route within 3.0s! "
      << "last_len=" << recovered_len;
}

// RC1 + RC4 regression for real RMUC G#17 (clean static map, zero dynamic obstacles):
// (7.80, 13.33) -> (2.503, 7.122) must exit NW pocket via T6 and take the ~23-25m route through
// slope_30 + T5 (NEVER the 32.6m south arena loop via T3!), while keeping the NW pocket wall sealed.
TEST(NavEngineTest, G17_NW_PocketTakesShortTunnel5RouteNotSouthArenaLoop) {
  const std::string terrain_bin = "maps/rmuc/RMUC2027_V1.1.0_terrain/terrain.bin";
  if (!std::filesystem::exists(terrain_bin)) {
    GTEST_SKIP() << "RMUC terrain.bin not present at " << terrain_bin;
  }

  auto pathLength = [](const std::vector<Eigen::Vector2f>& p) -> float {
    float len = 0.0f;
    for (size_t i = 0; i + 1 < p.size(); ++i) len += (p[i + 1] - p[i]).norm();
    return len;
  };

  TerrainGrid tg;
  std::string err;
  ASSERT_TRUE(tg.loadBin(terrain_bin, &err)) << err;
  tg.rebuildTunnelTrigger(1.0f);
  tg.rebuildTunnelDuck(0.45f);

  LocalCostmap cm;
  CostmapConfig ccfg;
  ccfg.arena_length_m = 28.2f;
  ccfg.arena_width_m = 15.2f;
  ccfg.gimbal_height_m = 0.05f;
  cm.configure(ccfg);
  cm.update(0.0, Eigen::Isometry3d::Identity(), pose2d(7.80, 13.33, 0.0), 0.0, {}, &tg, true, false, false);

  AlwaysPlanAStar planner;
  const Eigen::Vector2f start_xy(7.80f, 13.33f);
  const Eigen::Vector2f raw_goal_xy(2.503f, 7.122f);

  // 1. Raw G#17 goal (projects out of western raised platform onto legal arena floor)
  const PlanResult res = planner.plan(start_xy, raw_goal_xy, cm, 1.0, &tg);
  ASSERT_TRUE(res.reached_goal);
  EXPECT_TRUE(res.hard_safety_projected);
  EXPECT_FALSE(res.goal_in_obstacle);
  const float len = pathLength(res.path);
  EXPECT_GT(len, 20.0f) << "NW pocket south/west drop walls must remain sealed (no illegal leak)!";
  EXPECT_LT(len, 26.5f) << "G#17 must take ~23-25m route via T6->slope_30+T5, NOT 32.6m south loop! got=" << len;

  float min_y = 1e9f;
  float max_x = -1e9f;
  for (const auto& pt : res.path) {
    min_y = std::min(min_y, pt.y());
    max_x = std::max(max_x, pt.x());
    int c = 0, r = 0;
    if (cm.worldToCell(pt.x(), pt.y(), c, r)) {
      EXPECT_FALSE(cm.isCellHardSafetyOccupied(c, r));
      EXPECT_FALSE(cm.isCellStaticBaseOccupied(c, r));
    }
  }
  EXPECT_GT(max_x, 13.5f) << "NW pocket legal exit must go east through tunnel_6!";
  EXPECT_GT(min_y, 6.0f) << "G#17 must NOT loop south across arena via tunnel_3 (min_y=" << min_y << ")!";

  // 2. Direct projected goal (3.750, 7.125)
  planner.resetRerouteState();
  const PlanResult res_proj = planner.plan(start_xy, Eigen::Vector2f(3.750f, 7.125f), cm, 2.0, &tg);
  ASSERT_TRUE(res_proj.reached_goal);
  EXPECT_EQ(res_proj.status, "OK");
  const float len_proj = pathLength(res_proj.path);
  EXPECT_LT(len_proj, 26.5f) << "G#17 projected goal must also take ~23-25m T6->slope_30+T5 route, got=" << len_proj;
}
