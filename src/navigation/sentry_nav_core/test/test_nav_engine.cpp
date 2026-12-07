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
