#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <random>

#include "pnav_localization/auto_mapper.hpp"
#include "pnav_localization/lowband_matcher.hpp"
#include "pnav_localization/pcd_io.hpp"

using namespace pnav_localization;

namespace {
PointList makeSyntheticArenaWalls() {
  PointList pts;
  // 12m x 8m perimeter walls (height 0.1..0.9m) + interior L-shaped obstacle
  auto addWall = [&](float x0, float y0, float x1, float y1) {
    const float len = std::hypot(x1 - x0, y1 - y0);
    const int steps = std::max(2, static_cast<int>(len / 0.05f));
    for (int i = 0; i <= steps; ++i) {
      const float t = static_cast<float>(i) / steps;
      const float x = x0 + t * (x1 - x0);
      const float y = y0 + t * (y1 - y0);
      for (float z = 0.10f; z <= 0.90f; z += 0.06f) {
        pts.emplace_back(x, y, z);
      }
    }
  };
  addWall(0, 0, 12, 0);
  addWall(12, 0, 12, 8);
  addWall(12, 8, 0, 8);
  addWall(0, 8, 0, 0);
  addWall(3.0f, 2.5f, 5.0f, 2.5f);
  addWall(5.0f, 2.5f, 5.0f, 5.5f);
  addWall(7.0f, 2.5f, 7.0f, 5.5f);
  addWall(7.0f, 5.5f, 9.0f, 5.5f);
  return pts;
}
}  // namespace

TEST(LowBandMatcherTest, Rejects85PercentCeilingAndRecoversExactPose) {
  const PointList prior = makeSyntheticArenaWalls();
  LowBandMatcher matcher;
  MatcherConfig cfg;
  cfg.arena_length_m = 12.0f;
  cfg.arena_width_m = 8.0f;
  cfg.match_z_min_m = 0.08f;
  cfg.match_z_max_m = 1.00f;
  cfg.search_radius_m = 2.0f;
  matcher.setConfig(cfg);
  ASSERT_TRUE(matcher.loadPriorCloud(prior));

  // True robot pose at (2.2, 3.4, yaw=37 deg)
  const double true_x = 2.2, true_y = 3.4, true_z = 0.20, true_yaw = 37.0 * M_PI / 180.0;
  Eigen::Isometry3d T_true = Eigen::Isometry3d::Identity();
  T_true.linear() = Eigen::AngleAxisd(true_yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  T_true.translation() = Eigen::Vector3d(true_x, true_y, true_z);
  const Eigen::Isometry3d T_inv = T_true.inverse();

  // Build simulated scan with 85% stadium ceiling outliers at z = 6..8 m!
  PointList scan;
  for (const auto& pw : prior) {
    if ((pw.head<2>() - Eigen::Vector2f(true_x, true_y)).norm() < 7.5f) {
      scan.push_back((T_inv * pw.cast<double>()).cast<float>());
    }
  }
  const size_t field_pts = scan.size();
  std::mt19937 rng(42);
  std::uniform_real_distribution<float> uxy(-15.0f, 15.0f);
  std::uniform_real_distribution<float> uz(5.5f, 8.5f);
  for (size_t i = 0; i < field_pts * 6; ++i) {
    scan.emplace_back(uxy(rng), uxy(rng), uz(rng));  // ~86% ceiling outliers!
  }

  // Perturbed startup hint (+0.7m, -0.5m, +115 deg off)
  Eigen::Isometry3d hint = Eigen::Isometry3d::Identity();
  hint.linear() = Eigen::AngleAxisd((37.0 + 115.0) * M_PI / 180.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  hint.translation() = Eigen::Vector3d(true_x + 0.7, true_y - 0.5, true_z);

  const MatchResult res = matcher.matchAroundHint(scan, hint, /*full_yaw_sweep=*/true);
  EXPECT_EQ(res.confidence, MatchConfidence::GREEN);
  EXPECT_GT(res.inlier_ratio, 0.85);
  EXPECT_LT((res.pose_map.translation().head<2>() - Eigen::Vector2d(true_x, true_y)).norm(), 0.06);
  const double est_yaw = std::atan2(res.pose_map.linear()(1, 0), res.pose_map.linear()(0, 0));
  const double yaw_err = std::abs(std::atan2(std::sin(est_yaw - true_yaw), std::cos(est_yaw - true_yaw)));
  EXPECT_LT(yaw_err, 0.05);
}

TEST(LowBandMatcherTest, PartialRankPreventsSlidingAlongSingleWall) {
  // Single long wall along y = 0 (degenerate along X!)
  PointList wall;
  for (float x = 0.0f; x <= 12.0f; x += 0.05f) {
    for (float z = 0.10f; z <= 0.80f; z += 0.06f) {
      wall.emplace_back(x, 0.0f, z);
    }
  }
  LowBandMatcher matcher;
  MatcherConfig cfg;
  cfg.degeneracy_eigen_ratio = 0.05f;
  matcher.setConfig(cfg);
  ASSERT_TRUE(matcher.loadPriorCloud(wall));

  Eigen::Isometry3d init = Eigen::Isometry3d::Identity();
  init.translation() = Eigen::Vector3d(6.0, 1.5, 0.20);
  // Sensor sees wall at y = -1.35 (so true y = 1.35, 15cm closer)
  PointList scan;
  for (float x = -3.0f; x <= 3.0f; x += 0.05f) {
    for (float z = -0.10f; z <= 0.60f; z += 0.06f) {
      scan.emplace_back(x, -1.35f, z);
    }
  }
  const MatchResult res = matcher.refineLocal(scan, init);
  EXPECT_TRUE(res.degenerate_truncated);
  EXPECT_NEAR(res.pose_map.translation().y(), 1.35, 0.05);
  // Degenerate X direction must NOT slide away from initial x = 6.0
  EXPECT_NEAR(res.pose_map.translation().x(), 6.0, 0.05);
}

TEST(LowBandMatcherTest, CenteredOriginMapSupportsNegativeCoordinates) {
  // Shift synthetic 12x8m arena so origin is at center: x in [-6, 6], y in [-4, 4]
  PointList prior = makeSyntheticArenaWalls();
  for (auto& p : prior) {
    p.x() -= 6.0f;
    p.y() -= 4.0f;
  }
  LowBandMatcher matcher;
  MatcherConfig cfg;
  cfg.arena_length_m = 12.0f;
  cfg.arena_width_m = 8.0f;
  cfg.match_z_min_m = 0.08f;
  cfg.match_z_max_m = 1.00f;
  cfg.search_radius_m = 1.5f;
  matcher.setConfig(cfg);
  ASSERT_TRUE(matcher.loadPriorCloud(prior));
  EXPECT_GT(matcher.priorPointCount(), 1000u);

  const double true_x = -3.8, true_y = -1.6, true_z = 0.20, true_yaw = -25.0 * M_PI / 180.0;
  Eigen::Isometry3d T_true = Eigen::Isometry3d::Identity();
  T_true.linear() = Eigen::AngleAxisd(true_yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  T_true.translation() = Eigen::Vector3d(true_x, true_y, true_z);
  const Eigen::Isometry3d T_inv = T_true.inverse();

  PointList scan;
  for (const auto& pw : prior) {
    if ((pw.head<2>() - Eigen::Vector2f(true_x, true_y)).norm() < 7.0f) {
      scan.push_back((T_inv * pw.cast<double>()).cast<float>());
    }
  }
  Eigen::Isometry3d hint = Eigen::Isometry3d::Identity();
  hint.linear() = Eigen::AngleAxisd((-25.0 + 35.0) * M_PI / 180.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  hint.translation() = Eigen::Vector3d(true_x + 0.4, true_y - 0.3, true_z);

  const MatchResult res = matcher.matchAroundHint(scan, hint, /*full_yaw_sweep=*/false);
  EXPECT_EQ(res.confidence, MatchConfidence::GREEN);
  EXPECT_GT(res.inlier_ratio, 0.90);
  EXPECT_LT((res.pose_map.translation().head<2>() - Eigen::Vector2d(true_x, true_y)).norm(), 0.05);
}

TEST(AutoMapperTest, RayClearingRemovesGhostAndAtomicPcdPersists) {
  const auto tmp_pcd = std::filesystem::temp_directory_path() / "pnav_test_auto_map.pcd";
  std::filesystem::remove(tmp_pcd);

  AutoMapper mapper;
  AutoMapperConfig cfg;
  cfg.output_pcd_path = tmp_pcd.string();
  cfg.save_period_s = 60.0;
  mapper.configure(cfg);

  // Add a temporary person at (3.0, 2.0, 0.5) and a real wall at (5.0, 2.0, 0.5)
  PointList f1;
  for (int i = 0; i < 4; ++i) {
    f1.emplace_back(3.0f, 2.0f, 0.50f);
    f1.emplace_back(5.0f, 2.0f, 0.50f);
  }
  mapper.integrate(f1, Eigen::Vector3f(1.0f, 2.0f, 0.50f));
  EXPECT_GE(mapper.voxelCount(), 2u);

  // Now person leaves; rays from (1,2,0.5) pass straight through (3,2,0.5) to hit wall at (5,2,0.5)
  PointList f2;
  for (int i = 0; i < 6; ++i) f2.emplace_back(5.0f, 2.0f, 0.50f);
  for (int k = 0; k < 6; ++k) mapper.integrate(f2, Eigen::Vector3f(1.0f, 2.0f, 0.50f));

  const PointList snap = mapper.snapshot(2);
  bool found_ghost = false, found_wall = false;
  for (const auto& p : snap) {
    if (std::abs(p.x() - 3.0f) < 0.1f) found_ghost = true;
    if (std::abs(p.x() - 5.0f) < 0.1f) found_wall = true;
  }
  EXPECT_FALSE(found_ghost);
  EXPECT_TRUE(found_wall);

  ASSERT_TRUE(mapper.flushNow());
  PointList reloaded;
  ASSERT_TRUE(readPcdFile(tmp_pcd.string(), reloaded));
  EXPECT_EQ(reloaded.size(), snap.size());
  std::filesystem::remove(tmp_pcd);
}

TEST(AutoMapperTest, NegativeQuadrantPointsAccumulateInAllModes) {
  AutoMapper mapper;
  AutoMapperConfig cfg;
  cfg.use_explicit_roi = false;
  mapper.configure(cfg);

  PointList f;
  for (int i = 0; i < 4; ++i) {
    f.emplace_back(-9.5f, -4.2f, 0.40f);
    f.emplace_back(-11.0f, 3.5f, 0.40f);
  }
  mapper.integrate(f, Eigen::Vector3f(-8.0f, -2.0f, 0.30f));
  const PointList snap = mapper.snapshot(2);
  EXPECT_GE(snap.size(), 2u);

  // Also test explicit centered ROI derived from LowBandMatcher
  LowBandMatcher matcher;
  PointList prior = makeSyntheticArenaWalls();
  for (auto& p : prior) { p.x() -= 6.0f; p.y() -= 4.0f; }
  ASSERT_TRUE(matcher.loadPriorCloud(prior));
  float xmin = 0, xmax = 0, ymin = 0, ymax = 0;
  ASSERT_TRUE(matcher.priorBoundsXY(xmin, xmax, ymin, ymax));
  EXPECT_LT(xmin, -5.5f);
  EXPECT_LT(ymin, -3.5f);

  AutoMapper mapper_roi;
  AutoMapperConfig cfg2;
  cfg2.use_explicit_roi = true;
  cfg2.roi_xmin_m = xmin;
  cfg2.roi_xmax_m = xmax;
  cfg2.roi_ymin_m = ymin;
  cfg2.roi_ymax_m = ymax;
  mapper_roi.configure(cfg2);
  PointList f2;
  for (int i = 0; i < 4; ++i) {
    f2.emplace_back(-5.0f, -3.0f, 0.40f);   // inside centered ROI
    f2.emplace_back(-20.0f, -20.0f, 0.40f); // outside ROI
  }
  mapper_roi.integrate(f2, Eigen::Vector3f(-4.0f, -2.0f, 0.30f));
  const PointList snap2 = mapper_roi.snapshot(2);
  ASSERT_EQ(snap2.size(), 1u);
  EXPECT_NEAR(snap2[0].x(), -5.0f, 0.1f);
  EXPECT_NEAR(snap2[0].y(), -3.0f, 0.1f);
}

TEST(PcdIoTest, CorruptHeadersRejectCleanlyWithoutCrash) {
  const auto dir = std::filesystem::temp_directory_path();
  const auto p_neg = dir / "pnav_test_neg_count.pcd";
  const auto p_oom = dir / "pnav_test_oom_pts.pcd";
  {
    std::ofstream f(p_neg);
    f << "# .PCD v0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 -2\nPOINTS 10\nDATA binary\n";
  }
  {
    std::ofstream f(p_oom);
    f << "# .PCD v0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nPOINTS 5000000000\nDATA binary\n";
  }
  PointList pts;
  std::string err;
  EXPECT_FALSE(readPcdFile(p_neg.string(), pts, &err));
  EXPECT_FALSE(readPcdFile(p_oom.string(), pts, &err));
  std::filesystem::remove(p_neg);
  std::filesystem::remove(p_oom);
}
