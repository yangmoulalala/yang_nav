#pragma once

#include <Eigen/Core>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace sentry_nav_core {

enum TerrainLabel : uint8_t {
  TERRAIN_FLAT = 0,
  TERRAIN_OBSTACLE = 1,
  TERRAIN_SLOPE = 2,
  TERRAIN_STEP_L1 = 3,
  TERRAIN_STEP_L2 = 4,
  TERRAIN_FLY_SLOPE = 5,
  TERRAIN_STEP_HIGH = 6,
  TERRAIN_TUNNEL = 7,
  TERRAIN_UNDULATION = 8,
  TERRAIN_UNKNOWN = 255
};

/// Offline 2.5D terrain map loaded from terrain.bin (PNAVTRN2) in self_field frame.
class TerrainGrid {
public:
  bool loadBin(const std::string& path, std::string* error = nullptr);
  void clear();
  bool empty() const { return width_ == 0 || height_ == 0; }

  /// Create a flat synthetic terrain grid (useful for unit tests and no-prior mode).
  void createSynthetic(int width, int height, float resolution, float origin_x, float origin_y);
  void setRect(float xmin, float ymin, float xmax, float ymax, TerrainLabel label,
               float z_ground = 0.0f, float clearance = 1e6f, float dir_rad = 0.0f);
  void rebuildTunnelTrigger(float margin_m);
  /// Rebuild the smaller crouch-detection mask around TERRAIN_TUNNEL cells.
  void rebuildTunnelDuck(float margin_m);

  int width() const { return width_; }
  int height() const { return height_; }
  float resolution() const { return resolution_; }
  float originX() const { return origin_x_; }
  float originY() const { return origin_y_; }
  float tunnelTriggerMargin() const { return tunnel_trigger_margin_m_; }
  float tunnelDuckMargin() const { return tunnel_duck_margin_m_; }

  bool worldToCell(float x, float y, int& col, int& row) const;
  TerrainLabel labelAt(float x, float y) const;
  float groundZAt(float x, float y, float fallback_z = 0.0f) const;
  /// Conservative ground elevation check: min of center cell and local measured floor (never swallows low obstacles!).
  float conservativeGroundZ(float x, float y, float local_floor_z) const;
  float clearanceAt(float x, float y) const;
  float axisAt(float x, float y) const;

  bool inTunnelTrigger(float x, float y) const;
  /// True when (x, y) is inside the crouch-detection zone (falls back to tunnel_trigger_ if not rebuilt).
  bool inTunnelDuck(float x, float y) const;
  /// True when the grid contains at least one TERRAIN_TUNNEL cell.
  bool hasTunnelCells() const { return has_tunnel_cells_; }
  /// Exact Euclidean distance (m) from (x, y) to the nearest TERRAIN_TUNNEL cell (0 inside, +inf if none).
  float distToTunnelLintel(float x, float y) const;
  /// Unit vector pointing directly away from the nearest TERRAIN_TUNNEL cell (zero if inside or none).
  Eigen::Vector2f tunnelOutwardDir(float x, float y) const;
  /// Check if full chassis footprint envelope (half_extent) is completely outside tunnel duck zone + extra hysteresis.
  bool bodyCompletelyOutsideTunnel(float x, float y, float extra_margin_m) const;
  /// Collect world-space cell centers of the single TERRAIN_TUNNEL connected component nearest to (seed_x, seed_y)
  /// within search_radius_m, dilated by dilate_margin_m (never touches other distinct tunnels).
  bool collectTunnelComponentPoints(float seed_x, float seed_y,
                                    float search_radius_m,
                                    float dilate_margin_m,
                                    std::vector<Eigen::Vector2f>& out_points) const;
  /// BFS over passable terrain cells from (from_x, from_y) to find the nearest connected world point
  /// satisfying bodyCompletelyOutsideTunnel(..., extra_margin_m) and optional extra_accept(wx, wy).
  /// Optionally avoids a blocked exit point.
  bool findNearestSafeOutsideTunnel(float from_x, float from_y,
                                    float extra_margin_m,
                                    float max_search_radius_m,
                                    Eigen::Vector2f& out_xy,
                                    const Eigen::Vector2f* avoid_xy = nullptr,
                                    float avoid_radius_m = 0.0f,
                                    const std::function<bool(float, float)>& extra_accept = {}) const;
  /// Strictly TERRAIN_SLOPE only (steps/fly_slope/undulation do not require chassis yaw alignment).
  bool inSlopeRegion(float x, float y, float margin_m = 0.0f) const;
  /// Fetch dir_rad of the nearest TERRAIN_SLOPE cell within margin_m (returns false if none found).
  bool nearestSlopeAxis(float x, float y, float margin_m, float& axis_out) const;

private:
  void buildDilatedTunnelMask(float margin_m, std::vector<uint8_t>& out_mask, bool propagate_dir);
  void rebuildTunnelDist();

  int width_ = 0;
  int height_ = 0;
  float resolution_ = 0.05f;
  float origin_x_ = 0.0f;
  float origin_y_ = 0.0f;
  float tunnel_trigger_margin_m_ = 1.0f;
  float tunnel_duck_margin_m_ = 0.45f;
  bool has_tunnel_cells_ = false;

  std::vector<uint8_t> label_;
  std::vector<uint8_t> tunnel_trigger_;
  std::vector<uint8_t> tunnel_duck_;
  std::vector<float> tunnel_dist_;
  std::vector<float> z_ground_;
  std::vector<float> clearance_;
  std::vector<float> dir_rad_;
};

}  // namespace sentry_nav_core
