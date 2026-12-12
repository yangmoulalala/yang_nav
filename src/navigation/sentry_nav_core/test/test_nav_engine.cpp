#include <gtest/gtest.h>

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
  const float spd1 = std::hypot(out1.vx_gimbal, out1.vy_gimbal);
  // Must pull out westward (-X) rather than jamming its NE corner diagonally (+Y) into the (3.30, 2.80) wall corner!
  EXPECT_LT(dir1.x(), -0.80f) << "First escape must pull back in -X, got dir=(" << dir1.x() << "," << dir1.y() << ")";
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
  const float spd2 = std::hypot(out2.vx_gimbal, out2.vy_gimbal);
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
  NavEngine eng2;
  eng2.configure(cfg);
  ASSERT_TRUE(eng2.loadTerrainBin(terrain_bin, &err)) << err;
  const float rx = 15.85f, ry = 14.20f;
  const float z_r = eng2.terrain().groundZAt(rx, ry, 0.32f);
  NavStepInput in2;
  in2.T_odom_gimbal = pose2d(rx, ry, M_PI, z_r + 0.05f);
  in2.sensor_origin_in_gimbal = Eigen::Vector3f(0.056f, -0.164f, 0.137f);
  in2.has_goal = true;
  in2.goal_xy = goal;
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
