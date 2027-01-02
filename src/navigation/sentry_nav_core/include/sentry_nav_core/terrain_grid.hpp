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
  TERRAIN_HARD_FORBIDDEN = 9,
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

  static bool isPassableLabel(TerrainLabel lab) {
    return lab == TERRAIN_FLAT || lab == TERRAIN_SLOPE || lab == TERRAIN_STEP_L1 ||
           lab == TERRAIN_STEP_L2 || lab == TERRAIN_FLY_SLOPE || lab == TERRAIN_TUNNEL ||
           lab == TERRAIN_UNDULATION;
  }

  bool worldToCell(float x, float y, int& col, int& row) const;
  TerrainLabel labelAt(float x, float y) const;
  float groundZAt(float x, float y, float fallback_z = 0.0f) const;
  /// Nearest passable ground Z within ~0.16m (useful for measuring wall height above its own floor).
  float localPassableGroundZ(float x, float y, float fallback_z = 0.0f) const;
  /// O(1) fast-rejected exact anisotropic ellipsoid test against the 3D traversable static surface
  /// (FLAT/SLOPE/TUNNEL/etc. ONLY — NEVER subtracts physical OBSTACLE walls or HARD_FORBIDDEN!).
  /// Immune to 10-14cm XY drift on 17-20 deg fortress ramps & arched floors while keeping enemy robots
  /// standing on top of the fortress or ramps cleanly detected.
  bool isOnTraversableSurface(float x, float y, float z, float r_xy = 0.14f, float r_z = 0.055f) const;
  /// True iff (x, y, z) lies at or above a nearby TERRAIN_TUNNEL overhead ceiling (z >= z_g + clearance - margin_m).
  bool isTunnelOverhead(float x, float y, float z, float margin_m = 0.04f) const;
  /// Conservative ground elevation check: min of center cell and local measured floor (never swallows low obstacles!).
  float conservativeGroundZ(float x, float y, float local_floor_z) const;
  float clearanceAt(float x, float y) const;
  float axisAt(float x, float y) const;

  /// True when (x, y) lies inside the wall-respecting geodesic tunnel trigger zone.
  bool inTunnelTrigger(float x, float y) const;
  /// True when (x, y) lies inside the wall-respecting geodesic tunnel duck zone.
  bool inTunnelDuck(float x, float y) const;
  /// True when the grid contains at least one TERRAIN_TUNNEL cell.
  bool hasTunnelCells() const;
  /// Geodesic passable-only distance (m) from (x, y) to the nearest reachable TERRAIN_TUNNEL cell
  /// (0 inside TERRAIN_TUNNEL, +inf across walls, beyond max radius, or if none).
  float tunnelGeoDistance(float x, float y) const;
  /// Geodesic distance (m) from (x, y) to the nearest reachable TERRAIN_TUNNEL lintel (0 inside, +inf if none).
  float distToTunnelLintel(float x, float y) const;
  /// Unit vector following the passable-only geodesic gradient away from the nearest TERRAIN_TUNNEL cell
  /// (zero if inside, unreachable, or none; never points sideways through a dividing wall).
  Eigen::Vector2f tunnelOutwardDir(float x, float y) const;
  /// Propagated geodesic tunnel axis (rad) at (x, y) without overwriting TERRAIN_SLOPE dir_rad_.
  float tunnelAxisAt(float x, float y) const;
  /// Connected component ID of the nearest geodesically reachable TERRAIN_TUNNEL (-1 if unreachable).
  int32_t tunnelComponentAt(float x, float y) const;
  /// Single-dilated wall-respecting check that robot center is at least extra_margin_m geodesically outside
  /// all TERRAIN_TUNNEL cells (never double-dilates tunnel_duck_margin_m_ and never crosses dividing walls).
  bool bodyCompletelyOutsideTunnel(float x, float y, float extra_margin_m) const;
  /// Collect world-space cell centers of the single TERRAIN_TUNNEL connected component nearest to (seed_x, seed_y)
  /// within search_radius_m, geodesically dilated through passable cells ONLY by dilate_margin_m
  /// (never bleeds across dividing walls or into adjacent parallel tunnels).
  bool collectTunnelComponentPoints(float seed_x, float seed_y,
                                    float search_radius_m,
                                    float dilate_margin_m,
                                    std::vector<Eigen::Vector2f>& out_points) const;
  /// Collect all TERRAIN_TUNNEL cells geodesically dilated through passable cells ONLY by dilate_margin_m
  /// (used for global fold-actuator failure degradation).
  bool collectAllTunnelPoints(float dilate_margin_m,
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
  /// Strictly TERRAIN_SLOPE only (O(1) passable-only geodesic query).
  bool inSlopeRegion(float x, float y, float margin_m = 0.0f) const;
  /// Fetch dir_rad of the nearest geodesically reachable TERRAIN_SLOPE cell within margin_m (O(1)).
  bool nearestSlopeAxis(float x, float y, float margin_m, float& axis_out) const;

private:
  struct GeoHeapNode {
    float d;
    int32_t idx;
  };

  void ensureGeodesicCaches(float req_tunnel_r = 0.0f, float req_slope_r = 0.0f) const;
  void ensureSurfaceCaches() const;
  uint32_t nextScratchStamp() const;

  int width_ = 0;
  int height_ = 0;
  float resolution_ = 0.05f;
  float origin_x_ = 0.0f;
  float origin_y_ = 0.0f;
  float tunnel_trigger_margin_m_ = 1.0f;
  float tunnel_duck_margin_m_ = 0.45f;

  std::vector<uint8_t> label_;
  std::vector<float> z_ground_;
  std::vector<float> clearance_;
  std::vector<float> dir_rad_;

  // Precomputed passable-only bounded geodesic Dijkstra fields (lazily rebuilt on synthetic edits,
  // built once on loadBin / rebuildTunnel*).
  mutable bool geodesic_cache_dirty_ = true;
  mutable bool has_tunnel_cells_ = false;
  mutable bool has_slope_cells_ = false;
  mutable float tunnel_geo_max_r_ = 0.0f;
  mutable float slope_geo_max_r_ = 0.0f;
  mutable std::vector<float> tunnel_geo_dist_;
  mutable std::vector<int32_t> tunnel_comp_id_;
  mutable std::vector<float> tunnel_axis_rad_;
  mutable std::vector<std::vector<int32_t>> tunnel_comp_cells_;
  mutable std::vector<float> slope_geo_dist_;
  mutable std::vector<float> slope_axis_rad_;

  // Reusable O(1)-reset scratch buffers for BFS/Dijkstra queries (zero per-call heap allocations).
  mutable std::vector<uint32_t> scratch_stamp_;
  mutable uint32_t scratch_stamp_val_ = 0;
  mutable std::vector<float> scratch_dist_;
  mutable std::vector<int32_t> scratch_queue_;
  mutable std::vector<GeoHeapNode> scratch_heap_;

  // Lazily rebuilt O(N) 3D traversable surface envelope & tunnel-ceiling caches
  mutable bool surface_cache_dirty_ = true;
  mutable float surf_cache_r_xy_ = 0.16f;
  mutable std::vector<float> surf_z_min_;
  mutable std::vector<float> surf_z_max_;
  mutable std::vector<float> tunnel_ceil_z_;
};

}  // namespace sentry_nav_core
