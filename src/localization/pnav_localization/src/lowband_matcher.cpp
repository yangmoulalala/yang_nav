#include "pnav_localization/lowband_matcher.hpp"

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <limits>
#include <nanoflann.hpp>
#include <sstream>

namespace pnav_localization {

namespace {

struct CloudAdaptor {
  const PointList& pts;
  inline size_t kdtree_get_point_count() const { return pts.size(); }
  inline float kdtree_get_pt(const size_t idx, const size_t dim) const { return pts[idx][dim]; }
  template <class BBOX>
  bool kdtree_get_bbox(BBOX&) const { return false; }
};

using KDTree = nanoflann::KDTreeSingleIndexAdaptor<
    nanoflann::L2_Simple_Adaptor<float, CloudAdaptor>, CloudAdaptor, 3, uint32_t>;

inline double extractYaw(const Eigen::Matrix3d& R) {
  return std::atan2(R(1, 0), R(0, 0));
}

inline Eigen::Isometry3d makePose4D(double x, double y, double z, double yaw) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  T.translation() = Eigen::Vector3d(x, y, z);
  return T;
}

}  // namespace

struct LowBandMatcher::Impl {
  PointList prior_pts;
  std::vector<Eigen::Vector3f> prior_normals;
  std::unique_ptr<CloudAdaptor> adaptor;
  std::unique_ptr<KDTree> tree;
  TerrainElevation terrain;
  float roi_xmin = 0.f;
  float roi_xmax = 0.f;
  float roi_ymin = 0.f;
  float roi_ymax = 0.f;
  float prior_zmin = -100.f;
  float prior_zmax = 100.f;
};

LowBandMatcher::LowBandMatcher() : impl_(std::make_unique<Impl>()) {}
LowBandMatcher::~LowBandMatcher() = default;

void LowBandMatcher::setConfig(const MatcherConfig& cfg) { cfg_ = cfg; }

void LowBandMatcher::setTerrainElevation(const TerrainElevation* terrain) {
  if (terrain && terrain->valid()) {
    impl_->terrain = *terrain;
  } else {
    impl_->terrain = TerrainElevation{};
  }
}

void LowBandMatcher::resolveZBand(float z_min_override_m, float z_max_override_m,
                                  float& z_min_out, float& z_max_out) const {
  const bool has_min = std::isfinite(z_min_override_m) && (z_min_override_m > -99.0f);
  const bool has_max = std::isfinite(z_max_override_m) && (z_max_override_m > -99.0f);
  z_min_out = has_min ? z_min_override_m : cfg_.match_z_min_m;
  z_max_out = (has_max && z_max_override_m > z_min_out)
                  ? z_max_override_m
                  : std::max(cfg_.match_z_max_m, z_min_out + 0.10f);
}

bool LowBandMatcher::hasPrior() const {
  return impl_ && impl_->tree && !impl_->prior_pts.empty();
}

size_t LowBandMatcher::priorPointCount() const {
  return impl_ ? impl_->prior_pts.size() : 0;
}

bool LowBandMatcher::priorBoundsXY(float& xmin, float& xmax, float& ymin, float& ymax) const {
  if (!hasPrior()) return false;
  xmin = impl_->roi_xmin;
  xmax = impl_->roi_xmax;
  ymin = impl_->roi_ymin;
  ymax = impl_->roi_ymax;
  return true;
}

std::vector<Eigen::Vector2f> LowBandMatcher::priorPreview2D(size_t max_points) const {
  std::vector<Eigen::Vector2f> out;
  if (!hasPrior()) return out;
  const size_t n = impl_->prior_pts.size();
  const size_t step = std::max<size_t>(1, n / std::max<size_t>(1, max_points));
  out.reserve(std::min(n, max_points));
  for (size_t i = 0; i < n; i += step) {
    out.emplace_back(impl_->prior_pts[i].x(), impl_->prior_pts[i].y());
  }
  return out;
}

bool LowBandMatcher::loadPriorCloud(const PointList& raw_prior, float z_min_override_m,
                                    float z_max_override_m) {
  float z_min = 0.f, z_max = 0.f;
  resolveZBand(z_min_override_m, z_max_override_m, z_min, z_max);
  const bool use_terrain = impl_->terrain.valid();
  PointList filtered;
  filtered.reserve(raw_prior.size());
  for (const auto& p : raw_prior) {
    if (!p.allFinite()) continue;
    float pt_z_min = z_min;
    float pt_z_max = z_max;
    if (use_terrain) {
      float lz_min = 0.f, lz_max = 0.f;
      if (impl_->terrain.localBandAt(p.x(), p.y(), cfg_.match_z_min_m, cfg_.match_z_max_m, lz_min, lz_max)) {
        pt_z_min = lz_min;
        pt_z_max = lz_max;
      }
    }
    if (p.z() < pt_z_min || p.z() > pt_z_max) continue;
    filtered.push_back(p);
  }
  impl_->prior_pts = voxelDownsample(filtered, std::max(0.04f, cfg_.voxel_size_m * 0.75f));
  if (impl_->prior_pts.size() < 20) {
    impl_->tree.reset();
    return false;
  }

  float px_min = impl_->prior_pts.front().x();
  float px_max = px_min;
  float py_min = impl_->prior_pts.front().y();
  float py_max = py_min;
  float pz_min = impl_->prior_pts.front().z();
  float pz_max = pz_min;
  for (const auto& p : impl_->prior_pts) {
    px_min = std::min(px_min, p.x());
    px_max = std::max(px_max, p.x());
    py_min = std::min(py_min, p.y());
    py_max = std::max(py_max, p.y());
    pz_min = std::min(pz_min, p.z());
    pz_max = std::max(pz_max, p.z());
  }
  impl_->roi_xmin = px_min - cfg_.roi_margin_m;
  impl_->roi_xmax = px_max + cfg_.roi_margin_m;
  impl_->roi_ymin = py_min - cfg_.roi_margin_m;
  impl_->roi_ymax = py_max + cfg_.roi_margin_m;
  impl_->prior_zmin = pz_min;
  impl_->prior_zmax = pz_max;

  impl_->adaptor = std::make_unique<CloudAdaptor>(CloudAdaptor{impl_->prior_pts});
  impl_->tree = std::make_unique<KDTree>(
      3, *impl_->adaptor, nanoflann::KDTreeSingleIndexAdaptorParams(16));
  impl_->tree->buildIndex();

  // Precompute local surface normals via k-NN PCA (capped at 2 threads to never starve 50Hz MPPI).
  const size_t n = impl_->prior_pts.size();
  impl_->prior_normals.assign(n, Eigen::Vector3f::Zero());
  constexpr size_t K = 10;
  #pragma omp parallel for schedule(static) num_threads(2)
  for (size_t i = 0; i < n; ++i) {
    uint32_t indices[K];
    float dists_sq[K];
    const size_t found = impl_->tree->knnSearch(impl_->prior_pts[i].data(), K, indices, dists_sq);
    if (found < 5) continue;
    Eigen::Vector3f mean = Eigen::Vector3f::Zero();
    for (size_t k = 0; k < found; ++k) mean += impl_->prior_pts[indices[k]];
    mean /= static_cast<float>(found);
    Eigen::Matrix3f cov = Eigen::Matrix3f::Zero();
    for (size_t k = 0; k < found; ++k) {
      const Eigen::Vector3f d = impl_->prior_pts[indices[k]] - mean;
      cov += d * d.transpose();
    }
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> es(cov);
    if (es.info() == Eigen::Success) {
      // Only trust planar patches (smallest eigenvalue significantly smaller than middle).
      const auto evals = es.eigenvalues();
      if (evals(1) > 1e-6f && evals(0) / evals(1) < 0.25f) {
        impl_->prior_normals[i] = es.eigenvectors().col(0).normalized();
      }
    }
  }
  return true;
}

bool LowBandMatcher::loadPriorFile(const std::string& pcd_path, std::string* error,
                                   float z_min_override_m, float z_max_override_m) {
  PointList pts;
  if (!readPcdFile(pcd_path, pts, error)) return false;
  if (!loadPriorCloud(pts, z_min_override_m, z_max_override_m)) {
    if (error) *error = "prior cloud has too few low-band points in " + pcd_path;
    return false;
  }
  return true;
}

PointList LowBandMatcher::filterSourceLowBand(const PointList& source_leveled,
                                              float sensor_z_m,
                                              float z_min_override_m,
                                              float z_max_override_m) const {
  float z_min = 0.f, z_max = 0.f;
  resolveZBand(z_min_override_m, z_max_override_m, z_min, z_max);
  PointList kept;
  kept.reserve(source_leveled.size() / 4 + 16);
  for (const auto& p : source_leveled) {
    if (!p.allFinite()) continue;
    const float r2 = p.x() * p.x() + p.y() * p.y();
    if (r2 < 0.12f * 0.12f || r2 > 18.0f * 18.0f) continue;
    const float z_field = p.z() + sensor_z_m;
    if (z_field < z_min || z_field > z_max) continue;
    kept.push_back(p);
  }
  return voxelDownsample(kept, cfg_.voxel_size_m);
}

PointList LowBandMatcher::filterSourceForPose(const PointList& source_leveled,
                                              const Eigen::Isometry3d& pose_map,
                                              float z_min_override_m,
                                              float z_max_override_m) const {
  if (!impl_->terrain.valid()) {
    const float sensor_z = static_cast<float>(pose_map.translation().z());
    return filterSourceLowBand(source_leveled, sensor_z, z_min_override_m, z_max_override_m);
  }
  float z_min = 0.f, z_max = 0.f;
  resolveZBand(z_min_override_m, z_max_override_m, z_min, z_max);
  const double tx = pose_map.translation().x();
  const double ty = pose_map.translation().y();
  const double tz = pose_map.translation().z();
  const double yaw = extractYaw(pose_map.linear());
  const double c = std::cos(yaw), s = std::sin(yaw);

  PointList kept;
  kept.reserve(source_leveled.size() / 4 + 16);
  for (const auto& p : source_leveled) {
    if (!p.allFinite()) continue;
    const float r2 = p.x() * p.x() + p.y() * p.y();
    if (r2 < 0.12f * 0.12f || r2 > 18.0f * 18.0f) continue;
    const double qx = c * p.x() - s * p.y() + tx;
    const double qy = s * p.x() + c * p.y() + ty;
    const float qz = static_cast<float>(p.z() + tz);
    if (impl_->terrain.isConfirmedFloorPoint(qx, qy, qz, cfg_.match_z_min_m)) continue;
    float pt_z_min = z_min;
    float pt_z_max = z_max;
    float lz_min = 0.f, lz_max = 0.f;
    if (impl_->terrain.localBandAt(qx, qy, cfg_.match_z_min_m, cfg_.match_z_max_m, lz_min, lz_max)) {
      pt_z_min = lz_min;
      pt_z_max = lz_max;
    }
    if (hasPrior()) {
      pt_z_min = std::max(pt_z_min, impl_->prior_zmin - 0.05f);
      pt_z_max = std::min(pt_z_max, impl_->prior_zmax + 0.05f);
    }
    if (pt_z_min > pt_z_max || qz < pt_z_min || qz > pt_z_max) continue;
    kept.push_back(p);
  }
  return voxelDownsample(kept, cfg_.voxel_size_m);
}

PointList LowBandMatcher::rejectTerrainFloors(const PointList& src_leveled,
                                              const Eigen::Isometry3d& pose_map) const {
  if (!impl_->terrain.valid() || src_leveled.empty()) return src_leveled;
  const double tx = pose_map.translation().x();
  const double ty = pose_map.translation().y();
  const double tz = pose_map.translation().z();
  const double yaw = extractYaw(pose_map.linear());
  const double c = std::cos(yaw), s = std::sin(yaw);
  PointList filtered;
  filtered.reserve(src_leveled.size());
  for (const auto& ps : src_leveled) {
    const double qx = c * ps.x() - s * ps.y() + tx;
    const double qy = s * ps.x() + c * ps.y() + ty;
    const float qz = static_cast<float>(ps.z() + tz);
    if (impl_->terrain.isConfirmedFloorPoint(qx, qy, qz, cfg_.match_z_min_m)) continue;
    filtered.push_back(ps);
  }
  return filtered;
}

MatchResult LowBandMatcher::refineLocal(const PointList& source_leveled,
                                        const Eigen::Isometry3d& initial_pose,
                                        double max_corr_override_m,
                                        float z_min_override_m,
                                        float z_max_override_m) const {
  if (!hasPrior()) {
    MatchResult res;
    res.pose_map = initial_pose;
    res.summary = "no prior map loaded";
    return res;
  }
  if (!initial_pose.translation().allFinite() || !initial_pose.linear().allFinite()) {
    MatchResult res;
    res.pose_map = Eigen::Isometry3d::Identity();
    res.summary = "non-finite initial pose";
    return res;
  }
  const PointList src =
      filterSourceForPose(source_leveled, initial_pose, z_min_override_m, z_max_override_m);
  return refineLocalFiltered(src, initial_pose, max_corr_override_m);
}

std::string LowBandMatcher::formatSummary(const MatchResult& res, const std::string& extra_note) {
  std::ostringstream oss;
  oss << confidenceName(res.confidence)
      << " inlier=" << static_cast<int>(res.inlier_ratio * 100.0) << "%"
      << " rmse=" << res.rmse_m << "m"
      << " pts=" << res.filtered_source_points
      << " inl=" << res.inlier_count
      << (res.degenerate_truncated ? " (partial-rank)" : "");
  if (!extra_note.empty()) {
    oss << " " << extra_note;
  }
  return oss.str();
}

MatchResult LowBandMatcher::refineLocalFiltered(const PointList& src,
                                                const Eigen::Isometry3d& initial_pose,
                                                double max_corr_override_m,
                                                const Eigen::Isometry3d* trust_anchor,
                                                double max_walk_xy_m,
                                                double max_walk_yaw_rad) const {
  MatchResult res;
  if (!initial_pose.translation().allFinite() || !initial_pose.linear().allFinite()) {
    res.pose_map = Eigen::Isometry3d::Identity();
    res.summary = "non-finite initial pose";
    return res;
  }
  res.pose_map = initial_pose;
  if (!hasPrior()) {
    res.summary = "no prior map loaded";
    return res;
  }

  res.filtered_source_points = static_cast<int>(src.size());
  if (src.size() < 15) {
    res.summary = "too few low-band source points (" + std::to_string(src.size()) + ")";
    return res;
  }

  double tx = initial_pose.translation().x();
  double ty = initial_pose.translation().y();
  double tz = initial_pose.translation().z();
  const double init_z = tz;
  double yaw = extractYaw(initial_pose.linear());

  const Eigen::Isometry3d& anchor = trust_anchor ? *trust_anchor : initial_pose;
  const double anchor_x = anchor.translation().x();
  const double anchor_y = anchor.translation().y();
  const double anchor_z = anchor.translation().z();
  const double anchor_yaw = extractYaw(anchor.linear());

  const double max_corr = (max_corr_override_m > 0.0) ? max_corr_override_m
                                                      : static_cast<double>(cfg_.max_correspondence_m);
  const float max_corr_sq = static_cast<float>(max_corr * max_corr);
  const double huber_d = static_cast<double>(cfg_.huber_delta_m);

  const float xmin = impl_->roi_xmin;
  const float xmax = impl_->roi_xmax;
  const float ymin = impl_->roi_ymin;
  const float ymax = impl_->roi_ymax;

  bool any_truncated = false;

  for (int iter = 0; iter < cfg_.max_icp_iterations; ++iter) {
    const double c = std::cos(yaw), s = std::sin(yaw);
    Eigen::Matrix4d H = Eigen::Matrix4d::Zero();
    Eigen::Vector4d b = Eigen::Vector4d::Zero();
    int used = 0;

    for (const auto& ps : src) {
      const double rx = c * ps.x() - s * ps.y();
      const double ry = s * ps.x() + c * ps.y();
      const float qx = static_cast<float>(rx + tx);
      const float qy = static_cast<float>(ry + ty);
      const float qz = static_cast<float>(ps.z() + tz);
      if (qx < xmin || qx > xmax || qy < ymin || qy > ymax) continue;

      const float query[3] = {qx, qy, qz};
      uint32_t nn_idx = 0;
      float dist_sq = 0.f;
      if (impl_->tree->knnSearch(query, 1, &nn_idx, &dist_sq) == 0 || dist_sq > max_corr_sq) {
        continue;
      }

      const Eigen::Vector3f& pt = impl_->prior_pts[nn_idx];
      const Eigen::Vector3f& nm = impl_->prior_normals[nn_idx];
      const Eigen::Vector3d diff(qx - pt.x(), qy - pt.y(), qz - pt.z());

      if (nm.squaredNorm() > 0.5f) {
        // Point-to-plane residual: r = n^T (R(yaw)*p + t - q)
        const Eigen::Vector3d n(nm.x(), nm.y(), nm.z());
        const double r = n.dot(diff);
        const double abs_r = std::abs(r);
        const double w = (abs_r <= huber_d) ? 1.0 : (huber_d / abs_r);
        // dr/d[tx, ty, tz, yaw] = [nx, ny, nz, -nx*ry + ny*rx]
        Eigen::Vector4d J;
        J << n.x(), n.y(), n.z(), (-n.x() * ry + n.y() * rx);
        H.noalias() += w * (J * J.transpose());
        b.noalias() += w * (J * r);
      } else {
        // Fallback isotropic point-to-point with soft weight
        const double d = std::sqrt(static_cast<double>(dist_sq) + 1e-12);
        const double w = 0.25 * ((d <= huber_d) ? 1.0 : (huber_d / d));
        Eigen::Matrix<double, 3, 4> J;
        J << 1, 0, 0, -ry,
             0, 1, 0,  rx,
             0, 0, 1,  0;
        H.noalias() += w * (J.transpose() * J);
        b.noalias() += w * (J.transpose() * diff);
      }
      ++used;
    }

    if (used < 12) break;

    // Decouple Z from 3x3 horizontal (x, y, yaw) Partial-Rank degeneracy check via exact Schur complement!
    // Putting kZPriorWeight=50.0 into a 4x4 eigensolve inflates lambda_max on sparse frames and falsely
    // truncates valid XY walls. Eliminating Z first preserves exact Z coupling while checking horizontal rank only.
    constexpr double kZPriorWeight = 50.0;
    const double Hzz = H(2, 2) + kZPriorWeight;
    const double bz = b(2) + kZPriorWeight * (tz - init_z);

    Eigen::Matrix3d H_xyw;
    H_xyw << H(0, 0), H(0, 1), H(0, 3),
             H(1, 0), H(1, 1), H(1, 3),
             H(3, 0), H(3, 1), H(3, 3);
    const Eigen::Vector3d h_z(H(0, 2), H(1, 2), H(3, 2));
    const Eigen::Vector3d b_xyw(b(0), b(1), b(3));

    const Eigen::Matrix3d H_horiz =
        0.5 * ((H_xyw - (h_z * h_z.transpose()) / Hzz) +
               (H_xyw - (h_z * h_z.transpose()) / Hzz).transpose());
    const Eigen::Vector3d b_horiz = b_xyw - (bz / Hzz) * h_z;

    // Characteristic lever arm scaling so horizontal translation (m) and yaw (rad * L_arm) share scale
    // before 3x3 Partial-Rank eigenvalue truncation (prevents sliding along long straight walls!).
    constexpr double kLeverArm = 3.5;
    Eigen::Vector3d D3;
    D3 << 1.0, 1.0, 1.0 / kLeverArm;
    const Eigen::Matrix3d H3_scaled = D3.asDiagonal() * H_horiz * D3.asDiagonal();
    const Eigen::Vector3d b3_scaled = D3.asDiagonal() * b_horiz;

    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(H3_scaled);
    if (es.info() != Eigen::Success) break;
    const Eigen::Vector3d evals = es.eigenvalues();
    const Eigen::Matrix3d evecs = es.eigenvectors();
    const double lmax = evals.maxCoeff();
    if (lmax <= 1e-6) break;

    Eigen::Vector3d step3_scaled = Eigen::Vector3d::Zero();
    const double thresh = static_cast<double>(cfg_.degeneracy_eigen_ratio) * lmax;
    bool iter_truncated = false;
    for (int k = 0; k < 3; ++k) {
      if (evals(k) >= thresh) {
        const Eigen::Vector3d v = evecs.col(k);
        step3_scaled -= (v.dot(b3_scaled) / (evals(k) + 1e-6)) * v;
      } else {
        iter_truncated = true;
      }
    }
    any_truncated = iter_truncated;
    const Eigen::Vector3d step_xyw = D3.asDiagonal() * step3_scaled;
    const double step_z = -(bz + h_z.dot(step_xyw)) / Hzz;

    // Clamp single-iteration step for stability
    const double sx = std::clamp(step_xyw(0), -0.35, 0.35);
    const double sy = std::clamp(step_xyw(1), -0.35, 0.35);
    const double sz = std::clamp(step_z, -0.05, 0.05);
    const double syaw = std::clamp(step_xyw(2), -0.25, 0.25);

    tx += sx;
    ty += sy;
    tz = std::clamp(tz + sz, anchor_z - 0.20, anchor_z + 0.20);
    yaw = std::atan2(std::sin(yaw + syaw), std::cos(yaw + syaw));

    // Trust-region clamp on cumulative ICP walk from the seed anchor (prevents 14m runaway walks!)
    if (max_walk_xy_m > 0.0) {
      const double wdx = tx - anchor_x;
      const double wdy = ty - anchor_y;
      const double wd = std::hypot(wdx, wdy);
      if (wd > max_walk_xy_m && wd > 1e-6) {
        tx = anchor_x + wdx * (max_walk_xy_m / wd);
        ty = anchor_y + wdy * (max_walk_xy_m / wd);
      }
    }
    if (max_walk_yaw_rad > 0.0) {
      const double wdyaw = std::atan2(std::sin(yaw - anchor_yaw), std::cos(yaw - anchor_yaw));
      if (std::abs(wdyaw) > max_walk_yaw_rad) {
        const double clamped = std::clamp(wdyaw, -max_walk_yaw_rad, max_walk_yaw_rad);
        yaw = std::atan2(std::sin(anchor_yaw + clamped), std::cos(anchor_yaw + clamped));
      }
    }

    if (std::hypot(sx, sy) < 1e-3 && std::abs(syaw) < 1e-3) break;
  }

  // Final evaluation & 2D overlay extraction (strictly using filtered low-band source as denominator!)
  res.pose_map = makePose4D(tx, ty, tz, yaw);
  res.offset_from_hint_m = (res.pose_map.translation().head<2>() -
                            initial_pose.translation().head<2>()).norm();
  res.degenerate_truncated = any_truncated;

  const double c = std::cos(yaw), s = std::sin(yaw);
  const float inl_sq = cfg_.inlier_threshold_m * cfg_.inlier_threshold_m;
  double sum_sq_inl = 0.0;
  int inliers = 0;
  int eval_total = 0;

  res.inliers_2d.reserve(src.size());
  res.outliers_2d.reserve(src.size());

  for (const auto& ps : src) {
    const float qx = static_cast<float>(c * ps.x() - s * ps.y() + tx);
    const float qy = static_cast<float>(s * ps.x() + c * ps.y() + ty);
    const float qz = static_cast<float>(ps.z() + tz);
    ++eval_total;  // NEVER shrink denominator for points pushed outside the arena!
    if (qx < xmin || qx > xmax || qy < ymin || qy > ymax) {
      res.outliers_2d.emplace_back(qx, qy);
      continue;
    }
    const float query[3] = {qx, qy, qz};
    uint32_t nn_idx = 0;
    float dist_sq = 0.f;
    if (impl_->tree->knnSearch(query, 1, &nn_idx, &dist_sq) > 0 && dist_sq <= inl_sq) {
      ++inliers;
      sum_sq_inl += static_cast<double>(dist_sq);
      res.inliers_2d.emplace_back(qx, qy);
    } else {
      res.outliers_2d.emplace_back(qx, qy);
    }
  }

  res.filtered_source_points = eval_total;
  res.inlier_count = inliers;
  res.inlier_ratio = (eval_total > 0) ? (static_cast<double>(inliers) / static_cast<double>(eval_total)) : 0.0;
  res.rmse_m = (inliers > 0) ? std::sqrt(sum_sq_inl / static_cast<double>(inliers)) : 99.0;

  constexpr int kMinGreenInliers = 35;
  if (res.inlier_ratio >= cfg_.good_inlier_ratio &&
      res.rmse_m <= cfg_.good_rmse_m &&
      res.inlier_count >= kMinGreenInliers &&
      !res.degenerate_truncated) {
    res.confidence = MatchConfidence::GREEN;
  } else if (res.inlier_ratio >= cfg_.warn_inlier_ratio && res.inlier_count >= 15) {
    res.confidence = MatchConfidence::YELLOW;
  } else {
    res.confidence = MatchConfidence::RED;
  }

  res.summary = formatSummary(res);
  return res;
}

MatchResult LowBandMatcher::matchAroundHint(const PointList& source_leveled,
                                            const Eigen::Isometry3d& hint_pose,
                                            bool full_yaw_sweep,
                                            float z_min_override_m,
                                            float z_max_override_m,
                                            float search_radius_override_m) const {
  if (!hasPrior()) {
    MatchResult res;
    res.pose_map = hint_pose;
    res.summary = "no prior map loaded";
    return res;
  }
  if (!hint_pose.translation().allFinite() || !hint_pose.linear().allFinite()) {
    MatchResult res;
    res.pose_map = Eigen::Isometry3d::Identity();
    res.summary = "non-finite hint pose";
    return res;
  }

  const double hx = hint_pose.translation().x();
  const double hy = hint_pose.translation().y();
  const double hz = hint_pose.translation().z();
  const double hyaw = extractYaw(hint_pose.linear());
  const bool use_terrain = impl_->terrain.valid();

  double hint_gz = 0.0;
  double est_body_h = 0.05;
  PointList src_flat;
  PointList coarse_src;

  if (!use_terrain) {
    const float sensor_z = static_cast<float>(hz);
    src_flat = filterSourceLowBand(source_leveled, sensor_z, z_min_override_m, z_max_override_m);
    if (src_flat.size() < 15) {
      MatchResult res;
      res.pose_map = hint_pose;
      res.filtered_source_points = static_cast<int>(src_flat.size());
      res.summary = "too few low-band source points";
      return res;
    }
    const size_t cstep = std::max<size_t>(1, src_flat.size() / 200);
    coarse_src.reserve(220);
    for (size_t i = 0; i < src_flat.size(); i += cstep) coarse_src.push_back(src_flat[i]);
  } else {
    // Multi-elevation terrain-aware coarse extraction:
    // keep walls above the robot's own floor AND lower-tier walls (while rejecting stadium ceilings),
    // preventing local deck floor points from starving wall samples in coarse_src.
    hint_gz = impl_->terrain.groundZAt(hx, hy, impl_->terrain.minPassableZ());
    est_body_h = std::clamp(hz - hint_gz, 0.0, 0.50);
    const float min_hz = static_cast<float>(impl_->terrain.minPassableZ() + est_body_h);
    const float max_hz = static_cast<float>(impl_->terrain.maxPassableZ() + est_body_h);
    const float wide_z_min =
        std::max(static_cast<float>(impl_->terrain.minPassableZ()) + cfg_.match_z_min_m,
                 impl_->prior_zmin - 0.05f);
    const float wide_z_max =
        std::min(static_cast<float>(impl_->terrain.maxPassableZ()) + cfg_.match_z_max_m,
                 impl_->prior_zmax + 0.05f);
    const float local_above_thresh = cfg_.match_z_min_m - static_cast<float>(est_body_h);

    PointList raw_above;
    PointList raw_below;
    raw_above.reserve(source_leveled.size() / 4 + 16);
    raw_below.reserve(source_leveled.size() / 8 + 16);
    for (const auto& p : source_leveled) {
      if (!p.allFinite()) continue;
      const float r2 = p.x() * p.x() + p.y() * p.y();
      if (r2 < 0.12f * 0.12f || r2 > 18.0f * 18.0f) continue;
      if (p.z() + min_hz > wide_z_max) continue;
      if (p.z() + max_hz < wide_z_min) continue;
      if (p.z() >= local_above_thresh) {
        raw_above.push_back(p);
      } else {
        raw_below.push_back(p);
      }
    }
    const PointList ds_above = voxelDownsample(raw_above, cfg_.voxel_size_m);
    const PointList ds_below = voxelDownsample(raw_below, cfg_.voxel_size_m);
    if (ds_above.size() + ds_below.size() < 15) {
      MatchResult res;
      res.pose_map = hint_pose;
      res.filtered_source_points = static_cast<int>(ds_above.size() + ds_below.size());
      res.summary = "too few low-band source points";
      return res;
    }
    coarse_src.reserve(260);
    if (!ds_above.empty()) {
      const size_t step_a = std::max<size_t>(1, ds_above.size() / 180);
      for (size_t i = 0; i < ds_above.size(); i += step_a) coarse_src.push_back(ds_above[i]);
    }
    if (!ds_below.empty()) {
      const size_t step_b = std::max<size_t>(1, ds_below.size() / 60);
      for (size_t i = 0; i < ds_below.size(); i += step_b) coarse_src.push_back(ds_below[i]);
    }
  }

  struct Hyp {
    double x, y, z, yaw;
    double score;
  };
  std::vector<Hyp> hyps;

  const float eff_radius =
      (std::isfinite(search_radius_override_m) && search_radius_override_m > 0.0f)
          ? search_radius_override_m
          : cfg_.search_radius_m;
  const double r = std::clamp(static_cast<double>(eff_radius), 0.1, 20.0);
  const double xy_step = std::clamp(r / 4.0, 0.35, 0.65);
  const double safe_yaw_deg =
      std::isfinite(cfg_.yaw_search_step_deg) ? std::clamp(static_cast<double>(cfg_.yaw_search_step_deg), 1.0, 90.0) : 10.0;
  const double yaw_step_rad = safe_yaw_deg * M_PI / 180.0;
  const int n_yaw = full_yaw_sweep ? std::max(1, static_cast<int>(std::round(2.0 * M_PI / yaw_step_rad))) : 9;
  const double yaw_start = full_yaw_sweep ? 0.0 : (hyaw - 4.0 * yaw_step_rad);

  for (double dx = -r; dx <= r + 1e-6; dx += xy_step) {
    for (double dy = -r; dy <= r + 1e-6; dy += xy_step) {
      if (dx * dx + dy * dy > (r + 0.1) * (r + 0.1)) continue;
      const double cx = hx + dx, cy = hy + dy;
      if (cx < impl_->roi_xmin || cx > impl_->roi_xmax || cy < impl_->roi_ymin || cy > impl_->roi_ymax) continue;
      const double cz =
          use_terrain ? (impl_->terrain.groundZAt(cx, cy, hint_gz) + est_body_h) : hz;
      for (int yi = 0; yi < n_yaw; ++yi) {
        const double yw = yaw_start + yi * yaw_step_rad;
        hyps.push_back({cx, cy, cz, yw, 0.0});
      }
    }
  }

  const float coarse_inl_sq = 0.30f * 0.30f;
  // Cap OpenMP to 2 threads so async global relocalization never starves 50Hz MPPI in pnav_container!
  #pragma omp parallel for schedule(dynamic, 32) num_threads(2)
  for (size_t i = 0; i < hyps.size(); ++i) {
    const auto& h = hyps[i];
    const double c = std::cos(h.yaw), s = std::sin(h.yaw);
    double score = 0.0;
    for (const auto& ps : coarse_src) {
      const double qx = c * ps.x() - s * ps.y() + h.x;
      const double qy = s * ps.x() + c * ps.y() + h.y;
      const float qz = static_cast<float>(ps.z() + h.z);
      if (use_terrain) {
        if (impl_->terrain.isConfirmedFloorPoint(qx, qy, qz, cfg_.match_z_min_m)) continue;
        float lz_min = 0.f, lz_max = 0.f;
        if (impl_->terrain.localBandAt(qx, qy, cfg_.match_z_min_m, cfg_.match_z_max_m, lz_min, lz_max)) {
          lz_min = std::max(lz_min, impl_->prior_zmin - 0.05f);
          lz_max = std::min(lz_max, impl_->prior_zmax + 0.05f);
          if (lz_min > lz_max || qz < lz_min || qz > lz_max) continue;
        }
      }
      const float q[3] = {static_cast<float>(qx), static_cast<float>(qy), qz};
      uint32_t nn = 0;
      float d2 = 0.f;
      if (impl_->tree->knnSearch(q, 1, &nn, &d2) > 0 && d2 < coarse_inl_sq) {
        score += 1.0 - static_cast<double>(d2) / static_cast<double>(coarse_inl_sq);
      }
    }
    hyps[i].score = score;
  }

  std::sort(hyps.begin(), hyps.end(), [](const Hyp& a, const Hyp& b) { return a.score > b.score; });

  // Spatial + Yaw Non-Maximum Suppression (NMS) before fine ICP:
  // Select up to 10 distinct local peaks separated by >= 0.70m OR >= 25 deg so 12 copies of one
  // broad false wall peak can NEVER fill Top-K and mask the real peak or bypass ambiguity detection!
  constexpr size_t kMaxDistinctPeaks = 10;
  constexpr double kNmsDistM = 0.70;
  constexpr double kNmsYawRad = 25.0 * M_PI / 180.0;
  std::vector<Hyp> nms_hyps;
  nms_hyps.reserve(kMaxDistinctPeaks);
  for (const auto& h : hyps) {
    if (h.score <= 0.0 && !nms_hyps.empty()) break;
    bool suppressed = false;
    for (const auto& kept : nms_hyps) {
      const double dxy = std::hypot(h.x - kept.x, h.y - kept.y);
      const double dyaw = std::abs(std::atan2(std::sin(h.yaw - kept.yaw), std::cos(h.yaw - kept.yaw)));
      if (dxy < kNmsDistM && dyaw < kNmsYawRad) {
        suppressed = true;
        break;
      }
    }
    if (!suppressed) {
      nms_hyps.push_back(h);
      if (nms_hyps.size() >= kMaxDistinctPeaks) break;
    }
  }

  // Trust-region cap on ICP walk from each coarse seed (prevents multi-meter walks outside the search disk!).
  const double max_walk_xy = std::max(1.2 * xy_step, 0.90);
  constexpr double kMaxWalkYawRad = 25.0 * M_PI / 180.0;

  std::vector<MatchResult> refined;
  refined.reserve(nms_hyps.size());
  int max_eval_pts = 0;

  for (const auto& h : nms_hyps) {
    const Eigen::Isometry3d seed = makePose4D(h.x, h.y, h.z, h.yaw);
    MatchResult fine_ref;
    if (use_terrain) {
      const PointList coarse_seed_src =
          filterSourceForPose(source_leveled, seed, z_min_override_m, z_max_override_m);
      const MatchResult coarse_ref = refineLocalFiltered(
          coarse_seed_src, seed, 0.80, &seed, max_walk_xy, kMaxWalkYawRad);
      const PointList fine_seed_src =
          filterSourceForPose(source_leveled, coarse_ref.pose_map, z_min_override_m, z_max_override_m);
      fine_ref = refineLocalFiltered(
          fine_seed_src, coarse_ref.pose_map, cfg_.max_correspondence_m, &seed, max_walk_xy, kMaxWalkYawRad);
    } else {
      const MatchResult coarse_ref = refineLocalFiltered(
          src_flat, seed, 0.80, &seed, max_walk_xy, kMaxWalkYawRad);
      fine_ref = refineLocalFiltered(
          src_flat, coarse_ref.pose_map, cfg_.max_correspondence_m, &seed, max_walk_xy, kMaxWalkYawRad);
    }
    fine_ref.offset_from_hint_m = (fine_ref.pose_map.translation().head<2>() -
                                   hint_pose.translation().head<2>()).norm();
    max_eval_pts = std::max(max_eval_pts, fine_ref.filtered_source_points);
    refined.push_back(std::move(fine_ref));
  }

  if (refined.empty()) {
    MatchResult res;
    res.pose_map = hint_pose;
    res.summary = "RED no valid search hypotheses inside arena ROI";
    return res;
  }

  // Coverage-consistent combined scoring so a hypothesis that shrinks its filtered point denominator
  // (e.g. by mapping walls onto floor cells) cannot beat a full-coverage true pose, plus mild
  // hint-prior tie-breaking when symmetric aliases tie in geometric quality.
  const double coverage_ref = std::max(1.0, 0.65 * static_cast<double>(max_eval_pts));
  auto combinedScoreOf = [&](const MatchResult& m) -> double {
    const double coverage = std::min(1.0, static_cast<double>(m.filtered_source_points) / coverage_ref);
    const double eff_inlier = m.inlier_ratio * coverage;
    return eff_inlier - 2.0 * std::min(m.rmse_m, 0.5);
  };

  std::vector<double> combined_scores(refined.size(), -1e9);
  size_t best_idx = 0;
  double best_rank_metric = -1e9;
  for (size_t i = 0; i < refined.size(); ++i) {
    combined_scores[i] = combinedScoreOf(refined[i]);
    const double hint_tiebreak = -0.008 * std::min(refined[i].offset_from_hint_m, 5.0);
    const double out_of_disk_pen = (refined[i].offset_from_hint_m > r + 0.60) ? -0.35 : 0.0;
    const double rank_metric = combined_scores[i] + hint_tiebreak + out_of_disk_pen;
    if (rank_metric > best_rank_metric) {
      best_rank_metric = rank_metric;
      best_idx = i;
    }
  }

  MatchResult best = refined[best_idx];
  const double best_combined = combined_scores[best_idx];
  std::string extra_note;

  // Scale-aware ambiguity check: compare distinct runner-up peaks (>= 0.60m or >= 25 deg away)
  // using combined score (inlier_ratio - 2.0 * rmse) AND relative RMSE (<= max(best.rmse * 1.8, 0.055))
  // + hint-prior tie-breaking so a razor-sharp 97.9%/3cm true pose is NEVER downgraded by a blurry
  // 90%/10.5cm false alias, while genuine equal-sharpness symmetric aliases ARE flagged YELLOW!
  if (best.confidence == MatchConfidence::GREEN) {
    const Eigen::Vector2d best_xy = best.pose_map.translation().head<2>();
    const double best_yaw = extractYaw(best.pose_map.linear());
    const double rel_rmse_cap =
        std::min(static_cast<double>(cfg_.good_rmse_m) * 1.25, std::max(best.rmse_m * 1.8, 0.055));
    for (size_t i = 0; i < refined.size(); ++i) {
      if (i == best_idx) continue;
      const auto& cand = refined[i];
      if (cand.inlier_count < 25) continue;
      const double dxy = (cand.pose_map.translation().head<2>() - best_xy).norm();
      const double dyaw = std::abs(std::atan2(std::sin(extractYaw(cand.pose_map.linear()) - best_yaw),
                                              std::cos(extractYaw(cand.pose_map.linear()) - best_yaw)));
      if (dxy <= 0.60 && dyaw <= 25.0 * M_PI / 180.0) continue;

      const bool score_close = (combined_scores[i] >= best_combined - 0.07);
      const bool rmse_comparable = (cand.rmse_m <= rel_rmse_cap);
      if (score_close && rmse_comparable) {
        // Hint-prior tie-breaker: if best sits close to hint while runner-up is far away AND best
        // leads in combined score, trust the hint-supported sharp peak.
        const bool hint_prefers_best =
            (best.offset_from_hint_m <= 0.60) &&
            (cand.offset_from_hint_m >= best.offset_from_hint_m + 1.50) &&
            (best_combined > combined_scores[i] + 0.02);
        if (!hint_prefers_best) {
          best.confidence = MatchConfidence::YELLOW;
          extra_note = "(ambiguous-peak)";
          break;
        }
      }
    }
  }

  best.offset_from_hint_m = (best.pose_map.translation().head<2>() -
                             hint_pose.translation().head<2>()).norm();
  // ALWAYS construct final summary AFTER final confidence determination (never "GREEN ... (ambiguous-peak)"!).
  best.summary = formatSummary(best, extra_note);
  return best;
}

}  // namespace pnav_localization
