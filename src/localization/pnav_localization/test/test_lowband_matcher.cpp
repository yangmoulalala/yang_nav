#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <random>

#include "pnav_localization/auto_mapper.hpp"
#include "pnav_localization/lowband_matcher.hpp"
#include "pnav_localization/mid_match_relocalizer.hpp"
#include "pnav_localization/pcd_io.hpp"
#include "pnav_localization/terrain_elevation.hpp"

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

TEST(AutoMapperTest, DenseRayClearingErasesSaturatedMovingObstacleWhileKeepingWallAndFloor) {
  AutoMapper mapper;
  AutoMapperConfig cfg;
  cfg.voxel_size_m = 0.05f;
  cfg.z_min_m = -0.30f;
  cfg.z_max_m = 1.80f;
  cfg.use_explicit_roi = false;
  mapper.configure(cfg);

  const Eigen::Vector3f sensor(1.0f, 2.0f, 0.25f);
  // 1. Saturate a transient dynamic box at x=3.0, y=2.0, z=0.25 alongside real wall (x=6.0) and floor (z=0.0)
  PointList frame_obs;
  for (int i = 0; i < 6; ++i) {
    frame_obs.emplace_back(3.02f, 2.02f, 0.25f);
    frame_obs.emplace_back(6.02f, 2.02f, 0.25f);
    frame_obs.emplace_back(3.02f, 2.02f, 0.00f);
  }
  for (int f = 0; f < 10; ++f) mapper.integrate(frame_obs, sensor);

  // 2. Dynamic box leaves; 5 frames of behind-wall rays hit x=6.02 plus unrelated clutter points
  PointList frame_clear;
  for (int i = 0; i < 200; ++i) {
    frame_clear.emplace_back(6.02f, 2.02f, 0.25f);
    frame_clear.emplace_back(3.02f, 2.02f, 0.00f);
    frame_clear.emplace_back(1.0f + 0.02f * i, 5.0f, 0.40f);
  }
  for (int f = 0; f < 5; ++f) mapper.integrate(frame_clear, sensor);

  const PointList snap = mapper.snapshot(2);
  bool found_ghost = false, found_wall = false, found_floor = false;
  for (const auto& p : snap) {
    if (std::abs(p.x() - 3.02f) < 0.08f && std::abs(p.y() - 2.02f) < 0.08f && std::abs(p.z() - 0.25f) < 0.08f) {
      found_ghost = true;
    }
    if (std::abs(p.x() - 6.02f) < 0.08f && std::abs(p.y() - 2.02f) < 0.08f && std::abs(p.z() - 0.25f) < 0.08f) {
      found_wall = true;
    }
    if (std::abs(p.x() - 3.02f) < 0.08f && std::abs(p.y() - 2.02f) < 0.08f && std::abs(p.z() - 0.00f) < 0.08f) {
      found_floor = true;
    }
  }
  EXPECT_FALSE(found_ghost) << "Saturated moving dynamic obstacle must be erased by behind-wall 3D rays!";
  EXPECT_TRUE(found_wall) << "Static wall hit surface must never be eroded by ray-clearing!";
  EXPECT_TRUE(found_floor) << "Static floor surface must never be eroded by horizontal/overhead rays!";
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

TEST(LowBandMatcherTest, TerrainElevationAndHighlandZOverrideMatchOnElevatedDeck) {
  // Elevated deck at z_ground = 0.55m with 0.45m walls (z in [0.55, 1.00]m), even when config match_z_max_m = 0.50m
  PointList prior = makeSyntheticArenaWalls();
  for (auto& p : prior) {
    p.z() += 0.55f;
  }
  LowBandMatcher matcher;
  MatcherConfig cfg;
  cfg.arena_length_m = 12.0f;
  cfg.arena_width_m = 8.0f;
  cfg.match_z_min_m = 0.08f;
  cfg.match_z_max_m = 0.50f;
  matcher.setConfig(cfg);
  // With dynamic [z_min, z_max] = [0.63, 1.05]m matching band, highland floor (0.55m) is rejected,
  // highland walls are retained, and 6m stadium ceiling stays rejected!
  ASSERT_TRUE(matcher.loadPriorCloud(prior, 0.63f, 1.05f));

  const double true_x = 2.5, true_y = 3.0, true_z = 0.60, true_yaw = 0.25;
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
  // Add dense horizontal deck floor points at z_field = 0.55m and stadium ceiling at z = 6m
  for (int i = 0; i < 300; ++i) {
    scan.emplace_back(-1.5f + 0.01f * i, 0.5f, 0.55f - static_cast<float>(true_z));
    scan.emplace_back(-1.5f + 0.01f * i, 1.0f, 5.5f);
  }
  const PointList src_kept = matcher.filterSourceLowBand(scan, static_cast<float>(true_z), 0.63f, 1.05f);
  for (const auto& sp : src_kept) {
    const float zf = sp.z() + static_cast<float>(true_z);
    EXPECT_GE(zf, 0.63f - 1e-4f) << "Elevated deck floor point (0.55m) leaked into low-band ICP!";
    EXPECT_LE(zf, 1.05f + 1e-4f);
  }

  Eigen::Isometry3d init = T_true;
  init.translation().x() += 0.12;
  init.translation().y() -= 0.10;
  const MatchResult res = matcher.refineLocal(scan, init, -1.0, 0.63f, 1.05f);
  EXPECT_EQ(res.confidence, MatchConfidence::GREEN);
  EXPECT_GT(res.inlier_ratio, 0.90);
  EXPECT_LT((res.pose_map.translation().head<2>() - Eigen::Vector2d(true_x, true_y)).norm(), 0.05);

  // Verify multi-elevation PNAVTRN2 floor exclusion & elevated walls ABOVE 1.25m (e.g. deck at z=1.50m, walls 1.58..2.00m)
  const auto tmp_bin = std::filesystem::temp_directory_path() / "pnav_test_multilevel_terrain.bin";
  {
    const uint32_t w = 160, h = 100;
    const float res_m = 0.10f;
    std::vector<uint8_t> labels(static_cast<size_t>(w) * h, 0);
    std::vector<uint8_t> triggers(static_cast<size_t>(w) * h, 0);
    std::vector<float> z_ground(static_cast<size_t>(w) * h, 0.45f);
    for (uint32_t r = 0; r < h; ++r) {
      for (uint32_t c = 0; c < w; ++c) {
        if (c >= w / 2) z_ground[static_cast<size_t>(r) * w + c] = 1.50f;
      }
    }
    std::ofstream ofs(tmp_bin, std::ios::binary);
    ofs.write("PNAVTRN2", 8);
    const uint32_t ver = 2;
    ofs.write(reinterpret_cast<const char*>(&ver), 4);
    ofs.write(reinterpret_cast<const char*>(&w), 4);
    ofs.write(reinterpret_cast<const char*>(&h), 4);
    ofs.write(reinterpret_cast<const char*>(&res_m), 4);
    const float ox = 0.0f, oy = 0.0f, tm = 1.0f;
    ofs.write(reinterpret_cast<const char*>(&ox), 4);
    ofs.write(reinterpret_cast<const char*>(&oy), 4);
    ofs.write(reinterpret_cast<const char*>(&tm), 4);
    ofs.write(reinterpret_cast<const char*>(labels.data()), static_cast<std::streamsize>(labels.size()));
    ofs.write(reinterpret_cast<const char*>(triggers.data()), static_cast<std::streamsize>(triggers.size()));
    ofs.write(reinterpret_cast<const char*>(z_ground.data()),
              static_cast<std::streamsize>(z_ground.size() * sizeof(float)));
  }

  TerrainElevation multi_elev;
  std::string terr_err;
  ASSERT_TRUE(multi_elev.loadBin(tmp_bin.string(), &terr_err)) << terr_err;
  EXPECT_NEAR(multi_elev.minPassableZ(), 0.45, 1e-4);
  EXPECT_NEAR(multi_elev.maxPassableZ(), 1.50, 1e-4);

  PointList multi_prior;
  // Upper deck at x in [8, 15], y in [1, 8], z_ground = 1.50m, walls z in [1.62, 1.95] (> 1.25m!)
  for (float x = 8.5f; x <= 15.0f; x += 0.08f) {
    for (float z = 1.62f; z <= 1.95f; z += 0.08f) {
      multi_prior.emplace_back(x, 1.5f, z);
      multi_prior.emplace_back(x, 7.5f, z);
    }
  }
  for (float y = 1.5f; y <= 7.5f; y += 0.08f) {
    for (float z = 1.62f; z <= 1.95f; z += 0.08f) {
      multi_prior.emplace_back(8.5f, y, z);
      multi_prior.emplace_back(15.0f, y, z);
    }
  }
  // Inject flat floor sheets on BOTH decks (0.45m and 1.50m) into raw prior -> must be stripped!
  for (float x = 1.0f; x <= 14.5f; x += 0.25f) {
    for (float y = 2.0f; y <= 7.0f; y += 0.25f) {
      multi_prior.emplace_back(x, y, (x < 8.0f) ? 0.45f : 1.50f);
    }
  }

  LowBandMatcher multi_matcher;
  multi_matcher.setConfig(cfg);
  multi_matcher.setTerrainElevation(&multi_elev);
  ASSERT_TRUE(multi_matcher.loadPriorCloud(multi_prior, 0.53f, 2.00f));
  const auto preview = multi_matcher.priorPreview2D(10000);
  EXPECT_GT(preview.size(), 50u);
  for (const auto& pp : preview) {
    EXPECT_GE(pp.x(), 8.3f) << "Lower-deck floor (0.45m) was NOT excluded from prior!";
  }

  const Eigen::Isometry3d deck2_true = [&]() {
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.linear() = Eigen::AngleAxisd(0.20, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    T.translation() = Eigen::Vector3d(11.5, 4.5, 1.55);
    return T;
  }();
  PointList deck2_scan;
  const Eigen::Isometry3d deck2_inv = deck2_true.inverse();
  for (const auto& pw : multi_prior) {
    if (pw.z() > 1.58f && pw.x() > 8.0f) {
      deck2_scan.push_back((deck2_inv * pw.cast<double>()).cast<float>());
    }
  }
  // Inject 1.50m deck floor points into scan -> must reject floor while retaining >1.25m walls!
  for (int i = 0; i < 200; ++i) {
    deck2_scan.emplace_back(-1.0f + 0.01f * i, 0.2f, 1.50f - 1.55f);
  }
  Eigen::Isometry3d deck2_init = deck2_true;
  deck2_init.translation().x() -= 0.14;
  deck2_init.translation().y() += 0.11;
  const MatchResult mres = multi_matcher.refineLocal(deck2_scan, deck2_init, -1.0, 1.58f, 2.00f);
  EXPECT_EQ(mres.confidence, MatchConfidence::GREEN);
  EXPECT_GT(mres.inlier_ratio, 0.90);
  EXPECT_LT((mres.pose_map.translation().head<2>() - deck2_true.translation().head<2>()).norm(), 0.05);
  std::filesystem::remove(tmp_bin);

  // Verify real RMUC terrain.bin elevation query if present in workspace
  const std::string rmuc_bin = "maps/rmuc/RMUC2027_V1.0.0_terrain/terrain.bin";
  if (std::filesystem::exists(rmuc_bin)) {
    TerrainElevation elev;
    std::string err;
    ASSERT_TRUE(elev.loadBin(rmuc_bin, &err)) << err;
    EXPECT_NEAR(elev.groundZAt(4.44, 7.37, 0.0), 0.30, 0.04);
    EXPECT_GT(elev.maxPassableZ(), 0.50);
  }
}

TEST(TerrainElevationTest, GroundZNeverReturnsObstacleTopHeightAndScalesSearchRadius) {
  // Synthetic 0.025m resolution grid with a 0.60m-wide solid OBSTACLE block storing roof height 2.70m,
  // surrounded by passable FLAT ground at z=0.115m. At 0.025m res, block center is 0.30m (12 cells)
  // from passable ground — old hardcoded kSearchRad=6 (0.15m) fell through and returned 2.70m!
  const auto tmp_bin = std::filesystem::temp_directory_path() / "pnav_test_obs_ground_z.bin";
  {
    const uint32_t w = 200, h = 200;
    const float res_m = 0.025f;
    std::vector<uint8_t> labels(static_cast<size_t>(w) * h, 0);
    std::vector<uint8_t> triggers(static_cast<size_t>(w) * h, 0);
    std::vector<float> z_ground(static_cast<size_t>(w) * h, 0.115f);
    // 24x24 obstacle pillar (0.60m x 0.60m) with roof height 2.70m
    for (uint32_t r = 40; r < 64; ++r) {
      for (uint32_t c = 40; c < 64; ++c) {
        const size_t idx = static_cast<size_t>(r) * w + c;
        labels[idx] = 1;  // OBSTACLE
        z_ground[idx] = 2.70f;
      }
    }
    // Huge 100x100 obstacle region (2.5m x 2.5m): center is >1.0m from any passable cell -> must return fallback_z!
    for (uint32_t r = 90; r < 190; ++r) {
      for (uint32_t c = 90; c < 190; ++c) {
        const size_t idx = static_cast<size_t>(r) * w + c;
        labels[idx] = 1;
        z_ground[idx] = 2.70f;
      }
    }
    std::ofstream ofs(tmp_bin, std::ios::binary);
    ofs.write("PNAVTRN2", 8);
    const uint32_t ver = 2;
    ofs.write(reinterpret_cast<const char*>(&ver), 4);
    ofs.write(reinterpret_cast<const char*>(&w), 4);
    ofs.write(reinterpret_cast<const char*>(&h), 4);
    ofs.write(reinterpret_cast<const char*>(&res_m), 4);
    const float ox = 0.0f, oy = 0.0f, tm = 1.0f;
    ofs.write(reinterpret_cast<const char*>(&ox), 4);
    ofs.write(reinterpret_cast<const char*>(&oy), 4);
    ofs.write(reinterpret_cast<const char*>(&tm), 4);
    ofs.write(reinterpret_cast<const char*>(labels.data()), static_cast<std::streamsize>(labels.size()));
    ofs.write(reinterpret_cast<const char*>(triggers.data()), static_cast<std::streamsize>(triggers.size()));
    ofs.write(reinterpret_cast<const char*>(z_ground.data()),
              static_cast<std::streamsize>(z_ground.size() * sizeof(float)));
  }

  TerrainElevation elev;
  std::string err;
  ASSERT_TRUE(elev.loadBin(tmp_bin.string(), &err)) << err;
  // Center of 0.60m pillar (cell 52,52 -> 1.31m, 1.31m): 0.30m from passable -> must find 0.115m, NOT 2.70m!
  EXPECT_NEAR(elev.groundZAt(1.31, 1.31, 0.25), 0.115, 1e-4);
  // Deep center of 2.5m obstacle (cell 140,140 -> 3.51m, 3.51m): >1.0m from passable -> must return fallback_z (0.25), NEVER 2.70m!
  EXPECT_NEAR(elev.groundZAt(3.51, 3.51, 0.25), 0.25, 1e-4);
  std::filesystem::remove(tmp_bin);

  // Also verify on real RMUC terrain.bin across a dense grid: groundZAt must NEVER exceed maxPassableZ!
  const std::string rmuc_bin = "maps/rmuc/RMUC2027_V1.0.0_terrain/terrain.bin";
  if (std::filesystem::exists(rmuc_bin)) {
    TerrainElevation rmuc;
    ASSERT_TRUE(rmuc.loadBin(rmuc_bin, &err)) << err;
    for (double x = 0.0; x <= 28.0; x += 0.35) {
      for (double y = 0.0; y <= 15.0; y += 0.35) {
        const double gz = rmuc.groundZAt(x, y, rmuc.minPassableZ());
        EXPECT_LE(gz, rmuc.maxPassableZ() + 1e-4)
            << "groundZAt returned obstacle roof height at (" << x << ", " << y << ")";
        EXPECT_GE(gz, rmuc.minPassableZ() - 1e-4);
      }
    }
  }
}

TEST(LowBandMatcherTest, PerPointMultiElevationBandMatchesSimultaneousLowAndStepWalls) {
  // Multi-elevation RMUC-like terrain:
  //   Left half  (x < 6.0):  FLAT z_ground = 0.115m, with tall outer wall up to z=1.90m (prior only keeps [0.195..0.615])
  //   Right half (x >= 6.0): STEP_L1 z_ground = 0.45m, with step walls [0.53..0.95]
  // Robot stands on STEP_L1 at (7.5, 4.0, z=0.50m) with match_z_max_m=0.50m.
  // Old global-slab refineLocal used [0.45+0.08, 0.45+0.50] = [0.53, 0.95], which:
  //   - stripped low-ground walls in [0.195, 0.53]
  //   - kept unmatched tall outer wall slices in [0.615, 0.95] as false outliers!
  // Symmetric per-point localBandAt keeps BOTH tiers cleanly and rejects the tall outer wall!
  const auto tmp_bin = std::filesystem::temp_directory_path() / "pnav_test_per_point_band.bin";
  {
    const uint32_t w = 140, h = 90;
    const float res_m = 0.10f;
    std::vector<uint8_t> labels(static_cast<size_t>(w) * h, 0);
    std::vector<uint8_t> triggers(static_cast<size_t>(w) * h, 0);
    std::vector<float> z_ground(static_cast<size_t>(w) * h, 0.115f);
    for (uint32_t r = 0; r < h; ++r) {
      for (uint32_t c = 60; c < w; ++c) {
        labels[static_cast<size_t>(r) * w + c] = 3;  // STEP_L1
        z_ground[static_cast<size_t>(r) * w + c] = 0.45f;
      }
    }
    std::ofstream ofs(tmp_bin, std::ios::binary);
    ofs.write("PNAVTRN2", 8);
    const uint32_t ver = 2;
    ofs.write(reinterpret_cast<const char*>(&ver), 4);
    ofs.write(reinterpret_cast<const char*>(&w), 4);
    ofs.write(reinterpret_cast<const char*>(&h), 4);
    ofs.write(reinterpret_cast<const char*>(&res_m), 4);
    const float ox = 0.0f, oy = 0.0f, tm = 1.0f;
    ofs.write(reinterpret_cast<const char*>(&ox), 4);
    ofs.write(reinterpret_cast<const char*>(&oy), 4);
    ofs.write(reinterpret_cast<const char*>(&tm), 4);
    ofs.write(reinterpret_cast<const char*>(labels.data()), static_cast<std::streamsize>(labels.size()));
    ofs.write(reinterpret_cast<const char*>(triggers.data()), static_cast<std::streamsize>(triggers.size()));
    ofs.write(reinterpret_cast<const char*>(z_ground.data()),
              static_cast<std::streamsize>(z_ground.size() * sizeof(float)));
  }

  TerrainElevation elev;
  std::string err;
  ASSERT_TRUE(elev.loadBin(tmp_bin.string(), &err)) << err;

  PointList full_world_walls;
  auto addWall = [&](float x0, float y0, float x1, float y1, float z0, float z1) {
    const float len = std::hypot(x1 - x0, y1 - y0);
    const int steps = std::max(2, static_cast<int>(len / 0.06f));
    for (int i = 0; i <= steps; ++i) {
      const float t = static_cast<float>(i) / steps;
      const float x = x0 + t * (x1 - x0);
      const float y = y0 + t * (y1 - y0);
      for (float z = z0; z <= z1; z += 0.05f) {
        full_world_walls.emplace_back(x, y, z);
      }
    }
  };
  // Tall low-ground outer walls (x < 6.0): z up to 1.80m (above gz_low+0.50=0.615m -> prior strips >0.615m!)
  addWall(2.0f, 1.0f, 5.5f, 1.0f, 0.22f, 1.80f);
  addWall(2.0f, 7.0f, 5.5f, 7.0f, 0.22f, 1.80f);
  addWall(2.0f, 1.0f, 2.0f, 7.0f, 0.22f, 1.80f);
  // Elevated step_l1 walls (x >= 6.0): z in [0.55, 0.92]
  addWall(6.5f, 1.0f, 11.5f, 1.0f, 0.55f, 0.92f);
  addWall(6.5f, 7.0f, 11.5f, 7.0f, 0.55f, 0.92f);
  addWall(11.5f, 1.0f, 11.5f, 7.0f, 0.55f, 0.92f);
  addWall(8.5f, 3.0f, 8.5f, 5.0f, 0.55f, 0.92f);

  LowBandMatcher matcher;
  MatcherConfig cfg;
  cfg.match_z_min_m = 0.08f;
  cfg.match_z_max_m = 0.50f;
  cfg.search_radius_m = 3.0f;
  matcher.setConfig(cfg);
  matcher.setTerrainElevation(&elev);
  ASSERT_TRUE(matcher.loadPriorCloud(full_world_walls, 0.195f, 0.95f));

  // Robot stands on elevated STEP_L1 at (7.5, 4.0, 0.50, yaw=0.15)
  const Eigen::Isometry3d T_true = [&]() {
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.linear() = Eigen::AngleAxisd(0.15, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    T.translation() = Eigen::Vector3d(7.5, 4.0, 0.50);
    return T;
  }();
  const Eigen::Isometry3d T_inv = T_true.inverse();
  PointList scan;
  for (const auto& pw : full_world_walls) {
    scan.push_back((T_inv * pw.cast<double>()).cast<float>());
  }
  // Inject floor sheets on BOTH tiers
  for (float x = 2.5f; x <= 11.0f; x += 0.30f) {
    for (float y = 1.5f; y <= 6.5f; y += 0.30f) {
      const float fz = (x < 6.0f) ? 0.115f : 0.45f;
      scan.push_back((T_inv * Eigen::Vector3d(x, y, fz)).cast<float>());
    }
  }

  Eigen::Isometry3d init = T_true;
  init.translation().x() += 0.12;
  init.translation().y() -= 0.10;
  const MatchResult res = matcher.refineLocal(scan, init, -1.0, 0.53f, 0.95f);
  EXPECT_EQ(res.confidence, MatchConfidence::GREEN) << res.summary;
  EXPECT_GT(res.inlier_ratio, 0.92) << res.summary;
  EXPECT_LT((res.pose_map.translation().head<2>() - T_true.translation().head<2>()).norm(), 0.05);

  // Cross-tier global matchAroundHint: hint is placed on the LOWER tier (x=5.4, z=0.165) with +95 deg yaw error,
  // while the robot is actually on STEP_L1 (x=7.5, z=0.50)!
  Eigen::Isometry3d cross_hint = Eigen::Isometry3d::Identity();
  cross_hint.linear() = Eigen::AngleAxisd(0.15 + 95.0 * M_PI / 180.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  cross_hint.translation() = Eigen::Vector3d(5.4, 4.3, 0.115 + 0.05);
  const MatchResult gres = matcher.matchAroundHint(scan, cross_hint, /*full_yaw_sweep=*/true);
  EXPECT_EQ(gres.confidence, MatchConfidence::GREEN) << gres.summary;
  EXPECT_LT((gres.pose_map.translation().head<2>() - T_true.translation().head<2>()).norm(), 0.08);
  EXPECT_NEAR(gres.pose_map.translation().z(), 0.50, 0.08);

  std::filesystem::remove(tmp_bin);
}

TEST(MidMatchRelocalizerTest, DisabledNeverTriggersAndEnabledHandlesEpochSustainedCooldownAndPause) {
  MidMatchRelocConfig cfg;
  cfg.enabled = false;
  cfg.degraded_trigger_s = 3.0;
  cfg.min_consecutive_red = 4;
  cfg.cooldown_s = 6.0;
  cfg.search_radius_m = 4.0;

  MidMatchRelocalizer reloc(cfg);
  std::string reason;

  // 1. OFF: epoch reset + sustained RED must NEVER trigger
  reloc.onEpochReset(1.0);
  for (int i = 0; i < 12; ++i) {
    reloc.onSoftMatchObservation(1.0 + 0.5 * i, /*is_red=*/true, /*has_prior=*/true, /*paused=*/false);
    EXPECT_FALSE(reloc.consumeTrigger(1.0 + 0.5 * i, &reason));
  }
  EXPECT_EQ(reloc.triggerCount(), 0u);
  EXPECT_EQ(reloc.consecutiveRedCount(), 0);

  // 2. Enable -> epoch reset triggers once, then cooldown blocks re-trigger for 6s
  reloc.setEnabled(true);
  EXPECT_FALSE(reloc.consumeTrigger(10.0, &reason));
  reloc.onEpochReset(10.0);
  EXPECT_TRUE(reloc.consumeTrigger(10.2, &reason));
  EXPECT_EQ(reason, "epoch_reset");
  EXPECT_EQ(reloc.triggerCount(), 1u);
  // Immediately requesting again inside cooldown must not trigger
  reloc.onEpochReset(11.0);
  EXPECT_FALSE(reloc.consumeTrigger(12.0, &reason));
  // After cooldown expires, pending epoch reset fires
  EXPECT_TRUE(reloc.consumeTrigger(16.5, &reason));
  EXPECT_EQ(reason, "epoch_reset");

  // 3. Sustained RED triggers only once both min_consecutive_red AND degraded_trigger_s are met
  for (int i = 0; i < 6; ++i) {
    const double t = 25.0 + 0.5 * i;  // elapsed 0.0..2.5s (< 3.0s)
    reloc.onSoftMatchObservation(t, true, true, false);
    EXPECT_FALSE(reloc.consumeTrigger(t, &reason));
  }
  reloc.onSoftMatchObservation(28.0, true, true, false);  // elapsed 3.0s, count 7 >= 4
  EXPECT_TRUE(reloc.consumeTrigger(28.0, &reason));
  EXPECT_EQ(reason, "sustained_divergence");

  // 4. Healthy GREEN/YELLOW observation resets divergence buildup
  reloc.onSoftMatchObservation(36.0, true, true, false);
  reloc.onSoftMatchObservation(38.0, true, true, false);
  reloc.onSoftMatchObservation(39.0, /*is_red=*/false, true, false);
  EXPECT_EQ(reloc.consecutiveRedCount(), 0);
  reloc.onSoftMatchObservation(40.0, true, true, false);
  EXPECT_FALSE(reloc.consumeTrigger(40.0, &reason));

  // 5. Pause (TUNNEL_DUCK) clears divergence & blocks epoch reset triggers
  reloc.setPaused(true);
  reloc.onEpochReset(50.0);
  reloc.onSoftMatchObservation(55.0, true, true, true);
  EXPECT_FALSE(reloc.consumeTrigger(55.0, &reason));
  reloc.setPaused(false);
  EXPECT_FALSE(reloc.consumeTrigger(56.0, &reason));

  // 6. Toggling OFF immediately wipes pending divergence so re-enabling starts clean
  reloc.onEpochReset(70.0);
  reloc.setEnabled(false);
  reloc.setEnabled(true);
  EXPECT_FALSE(reloc.consumeTrigger(71.0, &reason));
}

TEST(TerrainElevationTest, FortressRampEnvelopeAndThickOuterWallAndHardForbidden) {
  const auto tmp_bin = std::filesystem::temp_directory_path() / "pnav_test_fortress_thick_wall.bin";
  {
    const uint32_t w = 120, h = 80;
    const float res_m = 0.05f;
    std::vector<uint8_t> labels(static_cast<size_t>(w) * h, 0);
    std::vector<uint8_t> triggers(static_cast<size_t>(w) * h, 0);
    std::vector<float> z_ground(static_cast<size_t>(w) * h, 0.12f);
    for (uint32_t r = 0; r < h; ++r) {
      for (uint32_t c = 0; c < w; ++c) {
        const size_t idx = static_cast<size_t>(r) * w + c;
        const float x = (c + 0.5f) * res_m;
        if (x < 0.80f) {
          // 0.80m thick outer wall (> 0.35m from passable!) with roof height 1.20m
          labels[idx] = 1;  // OBSTACLE
          z_ground[idx] = 1.20f;
        } else if (x >= 2.0f && x < 3.0f) {
          // Smooth 18 deg fortress ramp (dz/dx = 0.33, z: 0.12 -> 0.45m)
          labels[idx] = 2;  // SLOPE
          z_ground[idx] = 0.12f + 0.33f * (x - 2.0f);
        } else if (x >= 3.0f && x < 4.2f) {
          // Fortress flat center top at z = 0.45m
          labels[idx] = 0;  // FLAT
          z_ground[idx] = 0.45f;
        } else if (x >= 4.8f && x < 5.4f) {
          // HARD_FORBIDDEN (9) 0.25m step podium
          labels[idx] = 9;
          z_ground[idx] = 0.37f;
        }
      }
    }
    std::ofstream ofs(tmp_bin, std::ios::binary);
    ofs.write("PNAVTRN2", 8);
    const uint32_t ver = 2;
    ofs.write(reinterpret_cast<const char*>(&ver), 4);
    ofs.write(reinterpret_cast<const char*>(&w), 4);
    ofs.write(reinterpret_cast<const char*>(&h), 4);
    ofs.write(reinterpret_cast<const char*>(&res_m), 4);
    const float ox = 0.0f, oy = 0.0f, tm = 1.0f;
    ofs.write(reinterpret_cast<const char*>(&ox), 4);
    ofs.write(reinterpret_cast<const char*>(&oy), 4);
    ofs.write(reinterpret_cast<const char*>(&tm), 4);
    ofs.write(reinterpret_cast<const char*>(labels.data()), static_cast<std::streamsize>(labels.size()));
    ofs.write(reinterpret_cast<const char*>(triggers.data()), static_cast<std::streamsize>(triggers.size()));
    ofs.write(reinterpret_cast<const char*>(z_ground.data()),
              static_cast<std::streamsize>(z_ground.size() * sizeof(float)));
  }

  TerrainElevation elev;
  std::string err;
  ASSERT_TRUE(elev.loadBin(tmp_bin.string(), &err)) << err;

  // 1. Thick outer wall at x=0.10m (0.70m from passable!) AND border point at x=-0.15m must both
  //    inherit exact nearest passable ground Z (0.12m), NOT drop localBandAt!
  float zmin = 0.f, zmax = 0.f;
  ASSERT_TRUE(elev.localBandAt(0.10, 2.0, 0.08f, 0.50f, zmin, zmax));
  EXPECT_NEAR(zmin, 0.20f, 1e-3f);
  EXPECT_NEAR(zmax, 0.62f, 1e-3f);
  ASSERT_TRUE(elev.localBandAt(-0.15, 2.0, 0.08f, 0.50f, zmin, zmax));
  EXPECT_NEAR(zmin, 0.20f, 1e-3f);

  // 2. Smooth 18 deg fortress ramp at x=2.50m (true z=0.285m): a ramp point shifted 10cm downhill
  //    (sampled at x=2.50m with z=0.318m + 2cm noise = 0.338m) must STILL be rejected as floor/ramp,
  //    while an enemy robot standing at z=0.50m is NOT rejected!
  EXPECT_TRUE(elev.isConfirmedFloorPoint(2.50, 2.0, 0.338f, 0.08f));
  EXPECT_FALSE(elev.isConfirmedFloorPoint(2.50, 2.0, 0.50f, 0.08f));

  // 3. HARD_FORBIDDEN (9) is NOT passable: groundZAt must return nearest passable ground (0.12m),
  //    NOT step podium top (0.37m), and isConfirmedFloorPoint must return false over it.
  EXPECT_NEAR(elev.groundZAt(5.10, 2.0, 0.0), 0.12, 1e-3);
  EXPECT_FALSE(elev.isConfirmedFloorPoint(5.10, 2.0, 0.15f, 0.08f));

  // 4. Wall-foot passable cell (x=0.85m, right next to 0.80m obstacle wall, inside old 0.12m dead zone):
  //    floor points at z=0.15m MUST now be rejected, while vertical wall points at z=0.25m remain!
  EXPECT_TRUE(elev.isConfirmedFloorPoint(0.85, 2.0, 0.15f, 0.08f));
  EXPECT_FALSE(elev.isConfirmedFloorPoint(0.85, 2.0, 0.25f, 0.08f));

  std::filesystem::remove(tmp_bin);
}

TEST(LowBandMatcherTest, NmsAndScaleAwareAmbiguityNeverRejectsSharpTruePoseOverBlurryAlias) {
  // Build two 4m x 4m rooms 5.5m apart:
  //   Left room  (x in [1, 5], y in [1, 5]): exact crisp walls matching the live scan (<2cm RMSE).
  //   Right room (x in [6.5, 10.5], y in [1, 5]): distorted/blurry alias with walls shifted +-9cm
  //   (gets high inlier ratio ~85-90% within 12cm threshold, but blurry ~8-10cm RMSE!).
  PointList prior;
  auto addWall = [&](float x0, float y0, float x1, float y1) {
    const float len = std::hypot(x1 - x0, y1 - y0);
    const int steps = std::max(2, static_cast<int>(len / 0.06f));
    for (int i = 0; i <= steps; ++i) {
      const float t = static_cast<float>(i) / steps;
      const float x = x0 + t * (x1 - x0);
      const float y = y0 + t * (y1 - y0);
      for (float z = 0.12f; z <= 0.70f; z += 0.07f) {
        prior.emplace_back(x, y, z);
      }
    }
  };
  // Crisp true room
  addWall(1.0f, 1.0f, 5.0f, 1.0f);
  addWall(5.0f, 1.0f, 5.0f, 5.0f);
  addWall(5.0f, 5.0f, 1.0f, 5.0f);
  addWall(1.0f, 5.0f, 1.0f, 1.0f);
  addWall(2.2f, 2.0f, 3.6f, 2.0f);
  addWall(3.6f, 2.0f, 3.6f, 3.2f);
  // Blurry alias room (+5.5m in X, walls distorted by +-0.095m so rmse ~ 9.5cm!)
  addWall(6.50f, 1.095f, 10.50f, 1.095f);
  addWall(10.595f, 1.00f, 10.595f, 5.00f);
  addWall(10.50f, 4.905f, 6.50f, 4.905f);
  addWall(6.405f, 5.00f, 6.405f, 1.00f);
  addWall(7.70f, 2.095f, 9.10f, 2.095f);
  addWall(9.195f, 2.00f, 9.195f, 3.20f);

  LowBandMatcher matcher;
  MatcherConfig cfg;
  cfg.arena_length_m = 12.0f;
  cfg.arena_width_m = 6.0f;
  cfg.match_z_min_m = 0.08f;
  cfg.match_z_max_m = 0.80f;
  cfg.search_radius_m = 3.5f;
  matcher.setConfig(cfg);
  ASSERT_TRUE(matcher.loadPriorCloud(prior));

  // True pose inside crisp left room at (3.0, 3.0, yaw=0)
  const Eigen::Isometry3d T_true = [&]() {
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.translation() = Eigen::Vector3d(3.0, 3.0, 0.05);
    return T;
  }();
  PointList scan;
  for (const auto& p : prior) {
    if (p.x() <= 5.2f) {
      scan.push_back((T_true.inverse() * p.cast<double>()).cast<float>());
    }
  }

  // Hint placed midway between the two rooms at (5.75, 3.0) so both rooms are equidistant (~2.75m)!
  Eigen::Isometry3d hint = Eigen::Isometry3d::Identity();
  hint.translation() = Eigen::Vector3d(5.75, 3.0, 0.05);

  const MatchResult res = matcher.matchAroundHint(scan, hint, /*full_yaw_sweep=*/false);
  EXPECT_EQ(res.confidence, MatchConfidence::GREEN) << res.summary;
  EXPECT_EQ(res.summary.rfind("GREEN ", 0), 0u) << res.summary;
  EXPECT_GT(res.inlier_ratio, 0.95);
  EXPECT_LT(res.rmse_m, 0.04);
  EXPECT_LT((res.pose_map.translation().head<2>() - Eigen::Vector2d(3.0, 3.0)).norm(), 0.06);
}

TEST(LowBandMatcherTest, TrueSymmetricEqualSharpnessAliasDowngradesToYellowWithoutGreenPrefix) {
  // Two IDENTICAL crisp rooms separated by 4.5m -> true symmetric ambiguity!
  PointList prior;
  auto addRoom = [&](float ox) {
    auto addWall = [&](float x0, float y0, float x1, float y1) {
      const float len = std::hypot(x1 - x0, y1 - y0);
      const int steps = std::max(2, static_cast<int>(len / 0.06f));
      for (int i = 0; i <= steps; ++i) {
        const float t = static_cast<float>(i) / steps;
        const float x = ox + x0 + t * (x1 - x0);
        const float y = y0 + t * (y1 - y0);
        for (float z = 0.12f; z <= 0.70f; z += 0.07f) {
          prior.emplace_back(x, y, z);
        }
      }
    };
    addWall(0.0f, 1.0f, 3.0f, 1.0f);
    addWall(3.0f, 1.0f, 3.0f, 4.0f);
    addWall(3.0f, 4.0f, 0.0f, 4.0f);
    addWall(0.0f, 4.0f, 0.0f, 1.0f);
    addWall(0.8f, 1.8f, 1.8f, 1.8f);
    addWall(1.8f, 1.8f, 1.8f, 2.8f);
  };
  addRoom(1.0f);
  addRoom(5.5f);

  LowBandMatcher matcher;
  MatcherConfig cfg;
  cfg.arena_length_m = 10.0f;
  cfg.arena_width_m = 5.0f;
  cfg.match_z_min_m = 0.08f;
  cfg.match_z_max_m = 0.80f;
  cfg.search_radius_m = 3.2f;
  matcher.setConfig(cfg);
  ASSERT_TRUE(matcher.loadPriorCloud(prior));

  Eigen::Isometry3d T_room1 = Eigen::Isometry3d::Identity();
  T_room1.translation() = Eigen::Vector3d(2.5, 2.5, 0.05);
  PointList scan;
  for (const auto& p : prior) {
    if (p.x() <= 4.2f) {
      scan.push_back((T_room1.inverse() * p.cast<double>()).cast<float>());
    }
  }

  // Equidistant hint midway between Room 1 (2.5, 2.5) and Room 2 (7.0, 2.5)
  Eigen::Isometry3d hint = Eigen::Isometry3d::Identity();
  hint.translation() = Eigen::Vector3d(4.75, 2.5, 0.05);

  const MatchResult res = matcher.matchAroundHint(scan, hint, /*full_yaw_sweep=*/false);
  EXPECT_EQ(res.confidence, MatchConfidence::YELLOW) << res.summary;
  EXPECT_EQ(res.summary.rfind("YELLOW ", 0), 0u)
      << "YELLOW match summary must NEVER retain stale 'GREEN ' prefix: " << res.summary;
  EXPECT_EQ(res.summary.find("GREEN "), std::string::npos) << res.summary;
  EXPECT_NE(res.summary.find("ambiguous-peak"), std::string::npos) << res.summary;
}

TEST(LowBandMatcherTest, ZDecoupledHorizontalEigenCheckDoesNotFalselyTruncateSparseValidWalls) {
  // Sparse L-corner prior (two perpendicular walls): only ~48 source points -> H_xx ~ 18, H_yy ~ 16,
  // well below kZPriorWeight=50.0! Old 4x4 eigensolve with H(2,2)+=50 falsely flagged degenerate_truncated!
  PointList prior;
  for (float x = 0.0f; x <= 4.0f; x += 0.05f) {
    for (float z = 0.12f; z <= 0.60f; z += 0.06f) {
      prior.emplace_back(x, 0.0f, z);
    }
  }
  for (float y = 0.0f; y <= 4.0f; y += 0.05f) {
    for (float z = 0.12f; z <= 0.60f; z += 0.06f) {
      prior.emplace_back(0.0f, y, z);
    }
  }

  LowBandMatcher matcher;
  MatcherConfig cfg;
  cfg.voxel_size_m = 0.08f;
  cfg.degeneracy_eigen_ratio = 0.10f;  // Strict threshold: would trivially trip if Hzz=50 polluted lmax!
  matcher.setConfig(cfg);
  ASSERT_TRUE(matcher.loadPriorCloud(prior));

  // Sparse scan: 24 points on y=0 wall + 24 points on x=0 wall (48 points total >= 35 GREEN min!)
  const Eigen::Isometry3d T_true = [&]() {
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.translation() = Eigen::Vector3d(2.0, 2.0, 0.05);
    return T;
  }();
  PointList scan;
  for (int i = 0; i < 12; ++i) {
    const float u = 0.5f + 0.25f * i;
    scan.push_back((T_true.inverse() * Eigen::Vector3d(u, 0.0, 0.22)).cast<float>());
    scan.push_back((T_true.inverse() * Eigen::Vector3d(u, 0.0, 0.42)).cast<float>());
    scan.push_back((T_true.inverse() * Eigen::Vector3d(0.0, u, 0.22)).cast<float>());
    scan.push_back((T_true.inverse() * Eigen::Vector3d(0.0, u, 0.42)).cast<float>());
  }

  Eigen::Isometry3d init = T_true;
  init.translation().x() += 0.10;
  init.translation().y() -= 0.08;
  const MatchResult res = matcher.refineLocal(scan, init);
  EXPECT_FALSE(res.degenerate_truncated) << "Z prior polluted horizontal 3x3 eigensolve: " << res.summary;
  EXPECT_EQ(res.confidence, MatchConfidence::GREEN) << res.summary;
  EXPECT_GE(res.inlier_count, 35);
  EXPECT_LT((res.pose_map.translation().head<2>() - Eigen::Vector2d(2.0, 2.0)).norm(), 0.05);

  // Also verify < 35 inliers NEVER gets GREEN
  PointList tiny_scan(scan.begin(), scan.begin() + 20);
  const MatchResult tiny_res = matcher.refineLocal(tiny_scan, T_true);
  EXPECT_NE(tiny_res.confidence, MatchConfidence::GREEN) << tiny_res.summary;
}

TEST(MidMatchRelocalizerTest, YellowDoesNotClearEpochResetAndBlackoutReturnUsesBoundedRadius) {
  MidMatchRelocConfig cfg;
  cfg.enabled = true;
  cfg.cooldown_s = 6.0;
  cfg.search_radius_m = 4.0;
  MidMatchRelocalizer reloc(cfg);

  // 1. Weak single YELLOW frame (is_red=false, is_green=false) must NOT clear pending epoch_reset!
  reloc.onEpochReset(10.0);
  reloc.onSoftMatchObservation(10.5, /*is_red=*/false, /*has_prior=*/true, /*paused=*/false, /*is_green=*/false);
  std::string reason;
  double radius = 0.0;
  EXPECT_TRUE(reloc.consumeTrigger(10.6, &reason, &radius));
  EXPECT_EQ(reason, "epoch_reset");

  // 2. Confirmed GREEN match DOES clear pending epoch_reset
  reloc.onEpochReset(20.0);
  reloc.onSoftMatchObservation(20.5, /*is_red=*/false, /*has_prior=*/true, /*paused=*/false, /*is_green=*/true);
  EXPECT_FALSE(reloc.consumeTrigger(20.6, &reason, &radius));

  // 3. Blackout return arms immediate reloc with kinematic-bounded search radius clamp(1.5 + 1.2*dur, 2.5, 5.5)
  reloc.onBlackoutReturn(22.0, 2.0);  // 1.5 + 2.4 = 3.9m, fires immediately despite 6s cooldown!
  EXPECT_TRUE(reloc.consumeTrigger(22.1, &reason, &radius));
  EXPECT_EQ(reason, "blackout_return");
  EXPECT_NEAR(radius, 3.9, 1e-4);

  // Extreme blackout duration clamps radius to 5.5m
  reloc.onBlackoutReturn(24.0, 10.0);
  EXPECT_TRUE(reloc.consumeTrigger(24.1, &reason, &radius));
  EXPECT_NEAR(radius, 5.5, 1e-4);
}
