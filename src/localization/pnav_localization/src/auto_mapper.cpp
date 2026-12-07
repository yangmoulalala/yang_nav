#include "pnav_localization/auto_mapper.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace pnav_localization {

AutoMapper::AutoMapper() = default;

AutoMapper::~AutoMapper() { stop(); }

void AutoMapper::configure(const AutoMapperConfig& cfg) {
  std::lock_guard<std::mutex> lk(mtx_);
  cfg_ = cfg;
}

void AutoMapper::start() {
  if (running_.exchange(true)) return;
  writer_thread_ = std::thread([this] { writerLoop(); });
}

void AutoMapper::stop() {
  if (!running_.exchange(false)) return;
  if (writer_thread_.joinable()) writer_thread_.join();
  if (dirty_.load()) {
    flushNow(nullptr);
  }
}

void AutoMapper::integrate(const PointList& points_in_map, const Eigen::Vector3f& sensor_in_map) {
  if (points_in_map.empty() || !sensor_in_map.allFinite()) return;
  std::lock_guard<std::mutex> lk(mtx_);

  const float inv = 1.0f / std::max(0.02f, cfg_.voxel_size_m);
  const float max_r2 = cfg_.max_sensor_range_m * cfg_.max_sensor_range_m;
  const bool use_roi = cfg_.use_explicit_roi;
  const float xmin = cfg_.roi_xmin_m;
  const float xmax = cfg_.roi_xmax_m;
  const float ymin = cfg_.roi_ymin_m;
  const float ymax = cfg_.roi_ymax_m;

  auto toKey = [inv](const Eigen::Vector3f& p) -> VoxelKey {
    return {static_cast<int32_t>(std::floor(p.x() * inv)),
            static_cast<int32_t>(std::floor(p.y() * inv)),
            static_cast<int32_t>(std::floor(p.z() * inv))};
  };

  // Subsample rays for 3D ray-clearing (strictly 3D traversal so high rays never erase low objects!)
  const size_t ray_stride = std::max<size_t>(1, points_in_map.size() / 400);

  for (size_t idx = 0; idx < points_in_map.size(); ++idx) {
    const auto& p = points_in_map[idx];
    if (!p.allFinite()) continue;

    // 1. 3D ray-clearing along intermediate voxels strictly before the hit point
    if ((idx % ray_stride) == 0 && !cells_.empty()) {
      const Eigen::Vector3f dir = p - sensor_in_map;
      const float dist = dir.norm();
      if (dist > 0.45f && dist < 12.0f) {
        const Eigen::Vector3f unit = dir / dist;
        const float step = std::max(cfg_.voxel_size_m * 1.5f, 0.075f);
        const float end_d = dist - cfg_.voxel_size_m * 2.0f;
        for (float d = 0.35f; d < end_d; d += step) {
          const Eigen::Vector3f q = sensor_in_map + unit * d;
          if (q.z() < cfg_.z_min_m || q.z() > cfg_.z_max_m) continue;
          auto it = cells_.find(toKey(q));
          if (it != cells_.end()) {
            it->second.score -= 1;
            if (it->second.score <= -2) {
              cells_.erase(it);
            }
          }
        }
      }
    }

    // 2. Accumulate strictly field-internal low-band hits (supports all 4 quadrants & arbitrary origin)
    if (p.z() < cfg_.z_min_m || p.z() > cfg_.z_max_m) continue;
    const float dx_s = p.x() - sensor_in_map.x();
    const float dy_s = p.y() - sensor_in_map.y();
    if (dx_s * dx_s + dy_s * dy_s > max_r2) continue;
    if (use_roi && (p.x() < xmin || p.x() > xmax || p.y() < ymin || p.y() > ymax)) continue;
    if (cells_.size() >= cfg_.max_voxels) continue;

    auto& cell = cells_[toKey(p)];
    if (cell.hits < 50) {
      cell.sum += p;
      cell.hits += 1;
    }
    cell.score = std::min(12, cell.score + 2);
  }

  dirty_.store(true);
}

PointList AutoMapper::snapshot(int min_hits) const {
  std::lock_guard<std::mutex> lk(mtx_);
  PointList out;
  out.reserve(cells_.size());
  for (const auto& kv : cells_) {
    const auto& c = kv.second;
    if (c.hits >= min_hits && c.score > 0) {
      out.push_back(c.sum / static_cast<float>(c.hits));
    }
  }
  return out;
}

bool AutoMapper::flushNow(std::string* error) {
  std::string out_path;
  {
    std::lock_guard<std::mutex> lk(mtx_);
    out_path = cfg_.output_pcd_path;
  }
  if (out_path.empty()) return false;
  PointList pts = snapshot(2);
  if (pts.empty()) pts = snapshot(1);
  if (pts.empty()) return false;
  if (writePcdAtomic(out_path, pts, error)) {
    dirty_.store(false);
    flush_count_.fetch_add(1);
    return true;
  }
  return false;
}

size_t AutoMapper::voxelCount() const {
  std::lock_guard<std::mutex> lk(mtx_);
  return cells_.size();
}

void AutoMapper::clear() {
  std::lock_guard<std::mutex> lk(mtx_);
  cells_.clear();
  dirty_.store(false);
}

std::string AutoMapper::outputPath() const {
  std::lock_guard<std::mutex> lk(mtx_);
  return cfg_.output_pcd_path;
}

void AutoMapper::writerLoop() {
  using namespace std::chrono;
  auto last_save = steady_clock::now();
  while (running_.load()) {
    std::this_thread::sleep_for(milliseconds(250));
    double period = 10.0;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      period = std::max(1.0, cfg_.save_period_s);
    }
    const auto now = steady_clock::now();
    if (dirty_.load() && duration<double>(now - last_save).count() >= period) {
      flushNow(nullptr);
      last_save = now;
    }
  }
}

}  // namespace pnav_localization
