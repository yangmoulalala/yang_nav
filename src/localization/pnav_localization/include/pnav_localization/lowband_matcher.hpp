#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <memory>
#include <string>
#include <vector>

#include "pnav_localization/pcd_io.hpp"
#include "pnav_localization/terrain_elevation.hpp"

namespace pnav_localization {

struct MatcherConfig {
  float voxel_size_m = 0.08f;
  float match_z_min_m = 0.08f;
  float match_z_max_m = 1.00f;
  float arena_length_m = 8.0f;
  float arena_width_m = 12.0f;
  float roi_margin_m = 0.50f;
  float search_radius_m = 2.5f;
  float yaw_search_step_deg = 10.0f;
  float huber_delta_m = 0.15f;
  float max_correspondence_m = 0.60f;
  float inlier_threshold_m = 0.12f;
  float good_inlier_ratio = 0.55f;
  float warn_inlier_ratio = 0.35f;
  float good_rmse_m = 0.08f;
  float degeneracy_eigen_ratio = 0.05f;
  int max_icp_iterations = 20;
};

enum class MatchConfidence { GREEN = 0, YELLOW = 1, RED = 2 };

inline const char* confidenceName(MatchConfidence c) {
  switch (c) {
    case MatchConfidence::GREEN: return "GREEN";
    case MatchConfidence::YELLOW: return "YELLOW";
    default: return "RED";
  }
}

struct MatchResult {
  Eigen::Isometry3d pose_map = Eigen::Isometry3d::Identity();
  double inlier_ratio = 0.0;
  double rmse_m = 99.0;
  double offset_from_hint_m = 0.0;
  int filtered_source_points = 0;
  int inlier_count = 0;
  bool degenerate_truncated = false;
  MatchConfidence confidence = MatchConfidence::RED;
  std::string summary;
  // Downsampled 2D overlay points in map frame (for WebUI Tab 5 & visual verification reports)
  std::vector<Eigen::Vector2f> inliers_2d;
  std::vector<Eigen::Vector2f> outliers_2d;
};

/// Lightweight, transparent, never-fail low-band Huber Point-to-Plane matcher with Partial-Rank truncation.
class LowBandMatcher {
public:
  LowBandMatcher();
  ~LowBandMatcher();

  void setConfig(const MatcherConfig& cfg);
  const MatcherConfig& config() const { return cfg_; }
  /// Optional terrain elevation grid for multi-elevation floor exclusion & local height banding.
  void setTerrainElevation(const TerrainElevation* terrain);

  /// Load prior point cloud (already in self_field frame), crop to low band, build KD-tree + normals.
  bool loadPriorCloud(const PointList& raw_prior, float z_min_override_m = -100.0f,
                      float z_max_override_m = -100.0f);
  bool loadPriorFile(const std::string& pcd_path, std::string* error = nullptr,
                     float z_min_override_m = -100.0f, float z_max_override_m = -100.0f);
  bool hasPrior() const;
  size_t priorPointCount() const;
  bool priorBoundsXY(float& xmin, float& xmax, float& ymin, float& ymax) const;
  std::vector<Eigen::Vector2f> priorPreview2D(size_t max_points = 3000) const;

  /// Filter source cloud (in leveled sensor/body frame with sensor height z_sensor) to field low band ONLY for matching.
  PointList filterSourceLowBand(const PointList& source_leveled, float sensor_z_m,
                                float z_min_override_m = -100.0f,
                                float z_max_override_m = -100.0f) const;

  /// Local refinement around initial_pose (4-DOF x, y, z, yaw with Partial-Rank 4x4 Hessian truncation).
  /// Never fails/locks; always returns best pose + quality metrics + 2D overlay.
  MatchResult refineLocal(const PointList& source_leveled,
                          const Eigen::Isometry3d& initial_pose,
                          double max_corr_override_m = -1.0,
                          float z_min_override_m = -100.0f,
                          float z_max_override_m = -100.0f) const;

  /// Startup / manual multi-hypothesis match around hint_pose within search_radius_m and full/partial yaw sweep.
  /// Never fails/locks; always returns best candidate + confidence lamp + 2D overlay.
  MatchResult matchAroundHint(const PointList& source_leveled,
                              const Eigen::Isometry3d& hint_pose,
                              bool full_yaw_sweep = true,
                              float z_min_override_m = -100.0f,
                              float z_max_override_m = -100.0f,
                              float search_radius_override_m = -1.0f) const;

private:
  void resolveZBand(float z_min_override_m, float z_max_override_m,
                    float& z_min_out, float& z_max_out) const;
  PointList filterSourceForPose(const PointList& source_leveled,
                                const Eigen::Isometry3d& pose_map,
                                float z_min_override_m,
                                float z_max_override_m) const;
  PointList rejectTerrainFloors(const PointList& src_leveled, const Eigen::Isometry3d& pose_map) const;
  MatchResult refineLocalFiltered(const PointList& src,
                                  const Eigen::Isometry3d& initial_pose,
                                  double max_corr_override_m,
                                  const Eigen::Isometry3d* trust_anchor = nullptr,
                                  double max_walk_xy_m = -1.0,
                                  double max_walk_yaw_rad = -1.0) const;
  static std::string formatSummary(const MatchResult& res, const std::string& extra_note = "");
  struct Impl;
  MatcherConfig cfg_;
  std::unique_ptr<Impl> impl_;
};

}  // namespace pnav_localization
