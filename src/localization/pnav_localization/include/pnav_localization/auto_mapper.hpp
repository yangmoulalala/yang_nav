#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>

#include "pnav_localization/pcd_io.hpp"

namespace pnav_localization {

struct AutoMapperConfig {
  float voxel_size_m = 0.05f;
  float z_min_m = 0.08f;
  float z_max_m = 1.00f;
  float arena_length_m = 8.0f;
  float arena_width_m = 12.0f;
  float roi_margin_m = 0.40f;
  bool use_explicit_roi = false;
  float roi_xmin_m = -32.0f;
  float roi_xmax_m = 32.0f;
  float roi_ymin_m = -32.0f;
  float roi_ymax_m = 32.0f;
  float max_sensor_range_m = 18.0f;
  double save_period_s = 10.0;
  size_t max_voxels = 120000;
  std::string output_pcd_path;
};

/// Background low-band static map accumulator with 3D ray-clearing and 10s atomic power-safe flushing.
/// Never blocks the caller (bounded async persistence thread).
class AutoMapper {
public:
  AutoMapper();
  ~AutoMapper();

  void configure(const AutoMapperConfig& cfg);
  void start();
  void stop();

  /// Integrate a leveled frame into the unified self_field low-band map with 3D ray-clearing.
  void integrate(const PointList& points_in_map, const Eigen::Vector3f& sensor_in_map);

  /// Snapshot current clean static points (hits >= min_hits).
  PointList snapshot(int min_hits = 2) const;

  /// Trigger an immediate atomic flush (e.g. on shutdown or WebUI click).
  bool flushNow(std::string* error = nullptr);

  /// Clear all accumulated voxels to start a fresh mapping sweep.
  void clear();

  size_t voxelCount() const;
  uint64_t flushCount() const { return flush_count_.load(); }
  std::string outputPath() const;

private:
  struct VoxelKey {
    int32_t x, y, z;
    bool operator==(const VoxelKey& o) const noexcept { return x == o.x && y == o.y && z == o.z; }
  };
  struct VoxelKeyHash {
    size_t operator()(const VoxelKey& k) const noexcept {
      return static_cast<size_t>(
          (static_cast<uint64_t>(k.x) * 73856093ULL) ^
          (static_cast<uint64_t>(k.y) * 19349663ULL) ^
          (static_cast<uint64_t>(k.z) * 83492791ULL));
    }
  };
  struct Cell {
    Eigen::Vector3f sum{0.f, 0.f, 0.f};
    int hits = 0;
    int score = 0;  // incremented by hits, decremented at most once per frame by 3D penetrating rays
    uint32_t last_hit_frame = 0;
    uint32_t last_clear_frame = 0;
  };

  void writerLoop();

  AutoMapperConfig cfg_;
  mutable std::mutex mtx_;
  mutable std::mutex flush_mtx_;
  std::unordered_map<VoxelKey, Cell, VoxelKeyHash> cells_;
  uint32_t frame_id_{0};
  std::atomic<bool> running_{false};
  std::atomic<bool> dirty_{false};
  std::atomic<uint64_t> flush_count_{0};
  std::thread writer_thread_;
};

}  // namespace pnav_localization
