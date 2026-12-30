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
  const uint32_t cur_frame = ++frame_id_;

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

  // Pass 1: Accumulate strictly field-internal hits first (marks last_hit_frame = cur_frame so
  // grazing / behind-edge rays in the SAME frame can never self-erase a voxel hit in this frame!)
  constexpr float kMaxVoxelCoordM = 1.0e4f;
  for (const auto& p : points_in_map) {
    if (!p.allFinite()) continue;
    if (std::abs(p.x()) > kMaxVoxelCoordM || std::abs(p.y()) > kMaxVoxelCoordM ||
        std::abs(p.z()) > kMaxVoxelCoordM) continue;
    if (p.z() < cfg_.z_min_m || p.z() > cfg_.z_max_m) continue;
    const float dx_s = p.x() - sensor_in_map.x();
    const float dy_s = p.y() - sensor_in_map.y();
    if (dx_s * dx_s + dy_s * dy_s > max_r2) continue;
    if (use_roi && (p.x() < xmin || p.x() > xmax || p.y() < ymin || p.y() > ymax)) continue;

    // Look up existing voxels BEFORE enforcing max_voxels so already-mapped static walls
    // still refresh last_hit_frame = cur_frame and cannot be eroded by Pass 2 at capacity.
    const VoxelKey key = toKey(p);
    auto it = cells_.find(key);
    if (it == cells_.end() && cells_.size() >= cfg_.max_voxels) continue;
    auto& cell = (it != cells_.end()) ? it->second : cells_[key];
    if (cell.hits < 50) {
      cell.sum += p;
      cell.hits += 1;
    }
    if (cell.last_hit_frame != cur_frame) {
      cell.score = std::min(8, cell.score + 2);
      cell.last_hit_frame = cur_frame;
    }
  }

  // Pass 2: Dense 3D ray-clearing strictly before each hit surface (step <= voxel_size, at most
  // one -2 decrement per voxel per frame, skipping any voxel hit in cur_frame!).
  // Saturated dynamic obstacles (score=8) clear cleanly in 4 consecutive frames (~0.4s) once open.
  const size_t ray_stride = std::max<size_t>(1, points_in_map.size() / 1200);
  const float ray_step = std::max(cfg_.voxel_size_m * 0.90f, 0.045f);
  const float surface_guard = cfg_.voxel_size_m * 2.5f;

  if (!cells_.empty()) {
    for (size_t idx = 0; idx < points_in_map.size(); idx += ray_stride) {
      const auto& p = points_in_map[idx];
      if (!p.allFinite()) continue;
      const Eigen::Vector3f dir = p - sensor_in_map;
      const float dist = dir.norm();
      if (dist <= 0.45f || dist >= 12.0f) continue;
      const Eigen::Vector3f unit = dir / dist;
      const float end_d = dist - surface_guard;
      VoxelKey prev_key{INT32_MAX, INT32_MAX, INT32_MAX};
      for (float d = 0.35f; d < end_d; d += ray_step) {
        const Eigen::Vector3f q = sensor_in_map + unit * d;
        if (q.z() < cfg_.z_min_m || q.z() > cfg_.z_max_m) continue;
        const VoxelKey qk = toKey(q);
        if (qk == prev_key) continue;
        prev_key = qk;
        auto it = cells_.find(qk);
        if (it != cells_.end() && it->second.last_hit_frame != cur_frame &&
            it->second.last_clear_frame != cur_frame) {
          it->second.last_clear_frame = cur_frame;
          it->second.score -= 2;
          if (it->second.score <= 0) {
            cells_.erase(it);
          }
        }
      }
    }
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
  std::lock_guard<std::mutex> flk(flush_mtx_);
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
