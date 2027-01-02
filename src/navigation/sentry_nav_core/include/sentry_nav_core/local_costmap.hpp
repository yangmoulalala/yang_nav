#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "sentry_nav_core/tactical_mask.hpp"
#include "sentry_nav_core/terrain_grid.hpp"

namespace sentry_nav_core {

struct CostmapConfig {
  float arena_length_m = 8.0f;
  float arena_width_m = 12.0f;
  float grid_resolution_m = 0.05f;
  float grid_padding_m = 0.50f;
  float chassis_width_m = 0.594f;
  float self_filter_margin_m = 0.04f;
  float obstacle_ttl_s = 0.8f;
  float no_prior_obstacle_ttl_s = 6.0f;    // Base wall memory in no-prior mode (still ray-cleared immediately!)
  float no_prior_sustained_ttl_s = 18.0f;  // Extended memory for sustained static walls (>=4 hits) in no-prior mode
  float near_override_radius_m = 3.0f;     // Prior static wall drift-override / ray-clearing radius
  float dynamic_ray_clear_radius_m = 6.0f; // Symmetric with 6.0m dynamic insert radius (eliminates ghost annulus!)
  // Tiered physical prior-obstacle ray-clearing (OFF by default for official CAD races; ON in custom_map_test):
  // Only raised physical prior obstacles (not outer perimeter, not bare cliffs, not flat virtual no-go zones)
  // may be temporarily cleared after sustained multi-frame height-verified 3D ray penetration without hits.
  bool allow_free_prior_ray_clear = false;
  float prior_clear_confirm_s = 0.40f;
  float prior_clear_hold_s = 4.0f;
  float obs_z_min_m = 0.06f;
  float normal_obs_z_max_m = 0.21f;
  float duck_obs_z_max_m = 0.21f;
  float gimbal_height_m = 0.20f;  // Overridden to 0.05m from navigation.yaml (URDF gimbal_nav height)
  float overhead_check_radius_m = 0.60f;
  float overhead_z_min_m = 0.22f;
  float overhead_z_max_m = 0.45f;
  int overhead_min_points = 6;
  float unknown_cell_cost = 2.0f;
  float no_go_soft_cost = 50.0f;
  float dynamic_block_cost = 80.0f;
  float inflation_radius_m = 0.65f;
  bool reuse_edt_buffers = true;
  bool cache_unchanged_esdf = true;
};

struct MovingObstacle {
  Eigen::Vector2f pos{0.f, 0.f};
  Eigen::Vector2f vel{0.f, 0.f};
  float radius_m = 0.25f;
};

/// Fused map-frame grid with:
/// - Immutable StaticLayerCache shared via std::shared_ptr for O(1) snapshots
/// - L3-resident 16x16m rolling ring-buffer odom grid with probabilistic Log-Odds + symmetric 6.0m 3D ray-clearing
/// - Fast Local-ROI cache-friendly transposed 2D Dual Signed EDT (<1.5ms on RMUC)
/// - Strictly monotonic CostView + centerline-aware tunnel dynamic blocking
/// - Odom-frame 2D Constant-Velocity Kalman Filter multi-target moving obstacle tracker
/// - Flush-edge 20-disk overlapping cover for square footprint
class LocalCostmap {
public:
  LocalCostmap();

  void configure(const CostmapConfig& cfg);
  void invalidateStaticCache() { static_cache_valid_ = false; esdf_cache_valid_ = false; }

  /// Live-update open-field obstacle height ceiling (never clobbers duck_obs_z_max_m; O(1) lazy purge).
  void setObsZMax(float z_max_m);
  float obsZMax() const { return cfg_.normal_obs_z_max_m; }

  /// Live-update tunnel-duck obstacle height ceiling (O(1) lazy purge).
  void setDuckObsZMax(float z_max_m);
  float duckObsZMax() const { return cfg_.duck_obs_z_max_m; }

  /// Live-toggle tiered physical prior-obstacle ray-clearing (clears temporary overrides immediately when disabled).
  void setAllowFreePriorRayClear(bool enabled);
  bool allowFreePriorRayClear() const { return cfg_.allow_free_prior_ray_clear; }

  /// Update live dynamic layer (in continuous odom frame, mapped cleanly via T_map_odom),
  /// fuse with cached prior TerrainGrid, track moving dynamic clusters in odom frame, and rebuild Signed ESDF.
  /// When ingest_new_cloud==false, skips cloud re-projection & redundant EDT when unchanged.
  /// Optional odom_epoch / map_epoch enable explicit odom-reset vs map-relocalization handling.
  void update(double now_s,
              const Eigen::Isometry3d& T_map_odom,
              const Eigen::Isometry3d& T_odom_gimbal,
              double yaw_base_map,
              const std::vector<Eigen::Vector3f>& cloud_in_gimbal,
              const TerrainGrid* prior_terrain,
              bool use_prior,
              bool ducked,
              bool ingest_new_cloud = true,
              const Eigen::Isometry3d* T_odom_gimbal_cloud = nullptr,
              const Eigen::Vector3f& sensor_origin_in_gimbal = Eigen::Vector3f::Zero(),
              bool allow_corridor_override = false,
              float spin_sweep_rad = 0.0f,
              uint64_t odom_epoch = 0,
              uint64_t map_epoch = 0);

  /// Fast read-only snapshot for decoupled 50Hz planning/control threads:
  /// shares immutable StaticLayerCache in O(1) and copies ONLY queryable map layers (skips odom ring & scratch).
  std::shared_ptr<const LocalCostmap> makeSnapshot() const;

  bool usesPrior() const { return last_use_prior_; }
  uint64_t mapVersion() const { return map_version_; }

  int width() const { return width_; }
  int height() const { return height_; }
  float resolution() const { return res_; }
  float originX() const { return origin_x_; }
  float originY() const { return origin_y_; }
  float chassisWidth() const { return cfg_.chassis_width_m; }
  float inflationRadius() const { return cfg_.inflation_radius_m; }

  bool worldToCell(float x, float y, int& col, int& row) const;
  void cellToWorld(int col, int row, float& x, float& y) const;

  /// True Signed ESDF query (bilinearly interpolated): >0 outside, <0 inside obstacles!
  float signedDistance(float x, float y) const;
  /// Immutable prior-static Signed ESDF (NEVER altered by near-field tunnel drift override).
  float staticSignedDistance(float x, float y) const;
  /// Independent hard safety ESDF (arena outer perimeter, exterior unknown, bare vertical cliffs).
  /// Never suppressed by goal-in-obstacle ramming or near-field ray-clearing.
  bool hasHardSafety() const { return has_hard_safety_; }
  float hardSafetySignedDistance(float x, float y) const;
  Eigen::Vector2f hardSafetyGradient(float x, float y) const;
  float hardSafetyClearance(float x, float y, float yaw_base, float spin_sweep_rad) const;
  /// Conservative Signed ESDF for global planning: fuses immutable static prior with live dynamic ESDF.
  float planningSignedDistance(float x, float y, bool ignore_dynamic = false) const;
  /// Smooth outward gradient of Signed ESDF (valid even deep inside obstacles!).
  Eigen::Vector2f signedGradient(float x, float y) const;

  /// Conservative swept-square ESDF clearance:
  /// - Free spinning (spin_sweep_rad >= 1.45 rad): single circumscribed circle d(x,y) - 0.420m
  /// - Aligned: 20 overlapping disks (16 perimeter r=0.060m + 4 interior r=0.145m) -> zero thin-pillar miss!
  float sweptSquareClearance(float x, float y, float yaw_base, float spin_sweep_rad) const;

  /// Lightweight read-only view for zero-overhead inline A* cost queries.
  /// Strictly monotonically non-increasing in d across all clearance bands.
  struct CostView {
    int width = 0;
    int height = 0;
    bool ignore_dynamic = false;
    bool uses_prior = true;
    bool has_confirmed_prior_clear = false;
    bool has_tactical = false;
    bool has_tunnel_dyn_pinch = false;
    float unknown_cell_cost = 2.0f;
    float no_go_soft_cost = 50.0f;
    float dyn_pen = 320.0f;
    float half_w_pinch = 0.332f;
    float inv_half_w = 1.0f / 0.297f;
    float r_circ_plus_006 = 0.480f;
    float inv_spin_span = 1.0f / 0.183f;
    float inflation_radius_m = 0.65f;
    float inv_infl_span = 1.0f / 0.353f;
    float base_spin_open = 1.3915f;
    float base_pinch_open = 4.3345f;
    float base_pinch_aligned = 1.2173f;
    const uint8_t* unknown_mask = nullptr;
    const uint8_t* soft_nogo = nullptr;
    const uint8_t* tunnel_mask = nullptr;
    const uint8_t* tunnel_body_mask = nullptr;
    const uint8_t* aligned_corridor_mask = nullptr;
    const uint8_t* static_base_occ = nullptr;
    const uint8_t* confirmed_prior_cleared = nullptr;
    const uint8_t* hard_safety_occ = nullptr;
    const uint8_t* dyn_occ = nullptr;
    const uint8_t* tunnel_dyn_pinch = nullptr;
    const uint8_t* fused_occ = nullptr;
    const float* eff_static_esdf = nullptr;
    const float* signed_esdf = nullptr;
    const float* planning_esdf = nullptr;
    const float* hard_safety_esdf = nullptr;
    const TacticalBitMask* tactical = nullptr;

    inline bool isStaticBaseOcc(size_t idx) const {
      return (static_base_occ[idx] != 0) &&
             (!has_confirmed_prior_clear || confirmed_prior_cleared[idx] == 0);
    }

    inline bool isHardSafetyOcc(size_t idx) const {
      return hard_safety_occ[idx] != 0;
    }

    inline bool isTunnelDynBlocked(size_t idx) const {
      if (dyn_occ[idx] != 0 && eff_static_esdf[idx] >= 0.18f) return true;
      return has_tunnel_dyn_pinch && (tunnel_dyn_pinch[idx] != 0);
    }

    inline bool isPlanningBlocked(size_t idx) const {
      if (isStaticBaseOcc(idx)) return true;
      if (ignore_dynamic) return false;
      if (tunnel_body_mask[idx] != 0) {
        return isTunnelDynBlocked(idx);
      }
      return dyn_occ[idx] != 0;
    }

    inline bool isFusedOcc(size_t idx) const {
      return fused_occ[idx] != 0;
    }

    inline float planningEsdf(size_t idx) const {
      const float esdf_s = eff_static_esdf[idx];
      if (ignore_dynamic) return esdf_s;
      if (tunnel_body_mask[idx] != 0) {
        return isTunnelDynBlocked(idx) ? std::min(esdf_s, planning_esdf[idx]) : esdf_s;
      }
      return std::min(esdf_s, planning_esdf[idx]);
    }

    inline float rescueCellCost(int col, int row, size_t idx, float full_cost) const {
      // Preserve full wall/obstacle/no-go/tactical/pinch penalties, while compressing only the
      // passable spin-inflation halo (d >= aligned chassis half-width) so weighted rescue walks
      // decisively down long narrow 0.80m corridors instead of flooding 100k open-arena cells.
      if (isPlanningBlocked(idx) || soft_nogo[idx]) return full_cost;
      if (has_tactical && tactical->isMasked(col, row)) return full_cost;
      const float half_w = half_w_pinch - 0.035f;
      if (planningEsdf(idx) < half_w) return full_cost;
      return 1.0f + std::min(full_cost - 1.0f, 1.5f);
    }

    /// Continuous (C^0), strictly monotonically non-increasing clearance traversal cost per meter:
    /// - aligned==true (tunnels, slopes, static 2-sided narrow corridors): mild wall-centering above
    ///   half_w + 0.035m, steepening smoothly only inside the sub-body pinch band (< half_w + 0.035m).
    /// - aligned==false (open space): physically balanced open-field spin penalty (4.5 * t^2) that
    ///   comfortably clears walls by >=0.50m without trading 1m of narrow lane for 15-25m detours.
    inline float cellCost(float d, bool aligned) const {
      float cost = 1.0f;
      if (d < half_w_pinch) {
        const float base = aligned ? base_pinch_aligned : base_pinch_open;
        cost += base + (aligned ? 35.0f : 120.0f) * (half_w_pinch - d) * inv_half_w;
      } else if (!aligned && d < r_circ_plus_006) {
        const float t = (r_circ_plus_006 - d) * inv_spin_span;
        cost += base_spin_open + 4.5f * t * t;
      } else if (d < inflation_radius_m) {
        const float t = (inflation_radius_m - d) * inv_infl_span;
        cost += (aligned ? 1.5f : 6.0f) * t * t;
      }
      return cost;
    }

    inline float cellCost(int col, int row, size_t idx) const {
      float cost = 1.0f;
      if (unknown_mask[idx]) cost += unknown_cell_cost;
      if (soft_nogo[idx]) cost += no_go_soft_cost;
      if (has_tactical) cost += tactical->cellSoftCost(col, row);

      const bool in_tunnel_body = (tunnel_body_mask[idx] != 0);
      const bool eff_static_occ = isStaticBaseOcc(idx);
      const float esdf_s = eff_static_esdf[idx];
      const bool tunnel_dyn_blk = !ignore_dynamic && in_tunnel_body && isTunnelDynBlocked(idx);
      const float d = (ignore_dynamic || (in_tunnel_body && !tunnel_dyn_blk))
                          ? esdf_s
                          : std::min(esdf_s, planning_esdf[idx]);
      if (!ignore_dynamic && ((!in_tunnel_body && dyn_occ[idx] != 0) || tunnel_dyn_blk)) {
        cost += dyn_pen + std::max(0.0f, -d) * 300.0f;
      }
      if (eff_static_occ) {
        cost += 5000.0f + std::max(0.0f, -esdf_s) * 4000.0f;
        if (hard_safety_occ[idx]) {
          cost += 2000.0f + std::max(0.0f, -hard_safety_esdf[idx]) * 4000.0f;
        }
      } else {
        const bool aligned = (aligned_corridor_mask[idx] != 0);
        cost += cellCost(d, aligned) - 1.0f;
      }
      return cost;
    }
  };

  CostView makeCostView(bool ignore_dynamic = false) const;

  /// Cell traversal cost for Always-Plan A* (immutable static prior + dynamic + soft NO_GO + optimistic unknown).
  float cellTraversalCost(int col, int row, bool ignore_dynamic = false) const;
  bool isCellOccupied(int col, int row, bool ignore_dynamic = false) const;
  /// Immutable prior static obstacle / forbidden-zone occupancy (NEVER erased by near-field tunnel drift override).
  bool isCellStaticBaseOccupied(int col, int row) const;
  bool isCellHardSafetyOccupied(int col, int row) const;
  bool isCellDynamicOccupied(int col, int row) const;
  bool isCellTunnel(int col, int row) const;
  /// True iff cell belongs to the actual TERRAIN_TUNNEL interior (not the 1.0m trigger ring).
  bool isCellTunnelBody(int col, int row) const;
  /// True iff cell is in an aligned narrow passage (tunnel trigger, slope + 0.35m, or static 2-sided narrow corridor).
  bool isCellAlignedCorridor(int col, int row) const;
  bool isCellSoftNoGo(int col, int row) const;
  bool lastEdtSkipped() const { return last_edt_skipped_; }

  /// Multi-layer 64-bit bitmask timed tactical soft zones (never makes cells impassable).
  bool setTacticalCircle(const std::string& name, const Eigen::Vector2f& center_world,
                         float radius_m, double now_s, double ttl_s = 3.0, float soft_cost = 40.0f);
  bool setTacticalPolygon(const std::string& name, const std::vector<Eigen::Vector2f>& poly_world,
                          double now_s, double ttl_s = 0.0, float soft_cost = 40.0f);
  bool setTacticalPoints(const std::string& name, const std::vector<Eigen::Vector2f>& points_world,
                         float point_radius_m, double now_s, double ttl_s = 30.0, float soft_cost = 60.0f);
  bool clearTacticalZone(const std::string& name);
  void clearAllTacticalZones();
  const TacticalBitMask& tacticalMask() const { return *tactical_mask_; }

  /// Gate B: overhead clearance metrics around robot.
  bool overheadClearNow() const { return overhead_clear_now_; }
  bool overheadSawOpenAbove() const { return overhead_saw_open_above_; }
  int overheadHitCount() const { return overhead_hit_count_; }

  /// Raw buffers for WebUI visualization / report generation.
  const std::vector<uint8_t>& fusedOccupied() const { return fused_occ_; }
  const std::vector<uint8_t>& dynamicOccupied() const { return dyn_occ_; }
  const std::vector<uint8_t>& hardSafetyOccupied() const { return static_cache_->hard_safety_occ; }
  const std::vector<float>& signedEsdf() const { return signed_esdf_; }
  const std::vector<MovingObstacle>& movingObstacles() const { return moving_obstacles_; }

private:
  /// Immutable static map layers shared across live LocalCostmap and O(1) snapshots.
  struct StaticLayerCache {
    int width = 0;
    int height = 0;
    float res = 0.05f;
    float origin_x = -0.5f;
    float origin_y = -0.5f;
    float arena_xmin = 0.0f;
    float arena_xmax = 12.0f;
    float arena_ymin = 0.0f;
    float arena_ymax = 8.0f;
    bool use_prior = false;
    bool has_hard_safety = false;

    std::vector<uint8_t> static_base_occ;
    std::vector<uint8_t> hard_safety_occ;
    // Physical tunnel mouth / narrow corridor walls eligible for multi-frame drift override in TUNNEL_DUCK/SLOPE_ALIGN
    std::vector<uint8_t> tunnel_override_allowed;
    // Raised physical prior obstacles (excluding hard_safety_occ, bare cliffs, and flat manual virtual no-go zones)
    // eligible for height-verified multi-frame 3D ray-clearing when cfg_.allow_free_prior_ray_clear == true.
    std::vector<uint8_t> physical_prior_erasable;
    std::vector<uint8_t> soft_nogo;
    std::vector<uint8_t> unknown_mask;
    std::vector<uint8_t> tunnel_mask;
    std::vector<uint8_t> tunnel_body_mask;
    std::vector<uint8_t> tunnel_duck_mask;
    // Static aligned narrow-passage mask (tunnel_mask || TERRAIN_SLOPE + 0.35m geodesic || 4-axis 2-sided narrow corridors)
    std::vector<uint8_t> aligned_corridor_mask;
    std::vector<uint8_t> terrain_passable;
    // Cached CAD passable ground elevation per map cell for O(1) ray height checks (zero TerrainGrid lookups in ray loop!)
    std::vector<float> passable_ground_z;
    // Cached CAD crest elevation of prior TERRAIN_OBSTACLE cells for height-verified prior clearing (NaN if none).
    std::vector<float> prior_obs_top_z;
    std::vector<float> static_signed_esdf;
    std::vector<float> hard_safety_esdf;
  };

  /// Compact 16-byte rolling odom cell (~1.6 MB total for 320x320 @ 0.05m -> L3-cache resident).
  struct OdomDynCell {
    float last_hit_rel_s = -1e6f;    // Last hit timestamp relative to odom_time_origin_s_
    float last_clear_rel_s = -1e6f;  // Last 3D obstacle-band ray-clear timestamp relative to odom_time_origin_s_
    int16_t log_odds_q = 0;          // Q8 log-odds in [-1024, +2048] (i.e. [-4.0, +8.0])
    int16_t z_top_mm = 0;            // Max z_rel in mm
    int16_t clear_z_cad_mm = 32000;  // Min CAD-calibrated ray Z in mm for height-verified prior clearing
    uint8_t sustain_hits = 0;        // Saturated multi-frame hit count (B15 long-lived no-prior static walls)
    uint8_t clear_streak = 0;        // Consecutive frames of obstacle-band ray penetration (B20 multi-frame verify)
  };
  static_assert(sizeof(OdomDynCell) == 16, "OdomDynCell must stay 16 bytes for L3 cache residency");

  struct PriorClearState {
    double streak_start_s = -1e9;
    double last_ray_s = -1e9;
    double confirmed_until_s = -1e9;
    int streak_frames = 0;
  };

  /// Persistent odom-frame 2D Constant-Velocity Kalman Filter track (immune to T_map_odom jumps).
  struct MovingTrack {
    Eigen::Vector4f x = Eigen::Vector4f::Zero();         // [px, py, vx, vy] in lio_odom
    Eigen::Matrix4f P = Eigen::Matrix4f::Identity();
    float radius_m = 0.25f;
    double last_seen_s = -1e9;
    int hits = 0;
  };

  void resizeMapGrid(float xmin, float xmax, float ymin, float ymax);
  TacticalBitMask& mutableTacticalMask();
  void initOdomRing();
  void clearOdomRing();
  void slideOdomRingTo(float robot_odom_x, float robot_odom_y);
  void rebaseOdomTimeIfNeeded(double now_s);
  bool odomWorldToSlot(float ox, float oy, int& gx, int& gy, size_t& slot) const;
  bool odomGlobalToSlot(int gx, int gy, size_t& slot) const;

  void computeDualSignedEdtFull(const std::vector<uint8_t>& occ, std::vector<float>& out_signed);
  void computeSingleEdtRoi(const uint8_t* occ,
                           int c0, int c1, int r0, int r1,
                           uint8_t target_val,
                           std::vector<float>& out_dist);
  void computeDualSignedEdtRoi(const uint8_t* occ,
                               int c0, int c1, int r0, int r1,
                               std::vector<float>& out_d_out,
                               std::vector<float>& out_d_in);
  bool rebuildStaticCacheIfNeeded(const TerrainGrid* prior_terrain, bool use_prior);
  void updateMovingObstacleTracks(double now_s,
                                  float now_rel,
                                  const Eigen::Isometry3d& T_map_odom,
                                  const Eigen::Vector2f& robot_odom_xy,
                                  const Eigen::Vector2f& robot_map_xy,
                                  bool ingest_new_cloud);
  void transformTracksToMap(const Eigen::Isometry3d& T_map_odom, const Eigen::Vector2f& robot_map_xy);
  float sampleEsdf(const std::vector<float>& esdf, float x, float y, bool apply_exterior_penalty) const;
  float evalSweptSquare(float x, float y, float yaw_base, float spin_sweep_rad, bool hard_safety_only) const;

  CostmapConfig cfg_;
  int width_ = 0;
  int height_ = 0;
  float res_ = 0.05f;
  float origin_x_ = -0.5f;
  float origin_y_ = -0.5f;
  float arena_xmin_ = 0.0f;
  float arena_xmax_ = 12.0f;
  float arena_ymin_ = 0.0f;
  float arena_ymax_ = 8.0f;

  // Rolling 16m x 16m toroidal odom-frame dynamic ring buffer (O(1) sliding, never overflows!)
  int odom_dim_ = 320;
  int odom_ix0_ = 0;
  int odom_iy0_ = 0;
  int odom_rx0_ = 0;
  int odom_ry0_ = 0;
  bool odom_ring_initialized_ = false;
  double odom_time_origin_s_ = 0.0;
  bool has_odom_time_origin_ = false;
  std::vector<OdomDynCell> odom_ring_;
  // Generation-stamped per-frame hit accumulators (O(1) spatial neighbor check, zero sort/binary-search; skipped in snapshots)
  std::vector<uint32_t> hit_stamp_;
  std::vector<uint16_t> hit_count_;
  std::vector<int16_t> hit_z_mm_;
  uint32_t cur_hit_stamp_ = 0;

  // Shared immutable static layer cache
  std::shared_ptr<const StaticLayerCache> static_cache_;
  const TerrainGrid* cached_terrain_ptr_ = nullptr;
  int cached_terrain_w_ = -1;
  int cached_terrain_h_ = -1;
  float cached_terrain_ox_ = 0.0f;
  float cached_terrain_oy_ = 0.0f;
  float cached_terrain_res_ = 0.0f;
  float cached_tunnel_trigger_margin_ = -1.0f;
  float cached_tunnel_duck_margin_ = -1.0f;
  bool cached_use_prior_ = false;
  bool static_cache_valid_ = false;
  bool has_hard_safety_ = false;

  // Tiered physical prior-obstacle ray-clearing state (only active when allow_free_prior_ray_clear == true)
  std::vector<PriorClearState> prior_clear_state_;
  std::vector<uint8_t> confirmed_prior_cleared_;
  std::vector<uint8_t> prev_confirmed_prior_cleared_;
  std::vector<size_t> active_prior_clear_cells_;
  std::vector<uint8_t> planning_static_occ_;
  std::vector<float> planning_static_esdf_;
  bool planning_static_esdf_initialized_ = false;
  bool has_confirmed_prior_clear_ = false;
  int prev_plan_clear_c0_ = 1, prev_plan_clear_c1_ = 0;
  int prev_plan_clear_r0_ = 1, prev_plan_clear_r1_ = 0;

  // Map-frame fused layers updated in active local ROI
  std::vector<uint8_t> static_occ_;
  std::vector<uint8_t> raw_dyn_occ_;
  std::vector<uint8_t> dyn_occ_;
  std::vector<uint8_t> tunnel_dyn_pinch_;
  std::vector<uint8_t> fused_occ_;
  std::vector<float> signed_esdf_;
  // Wall-masked planning ESDF used only during local prior-wall drift override when genuine mid-corridor dyn_occ_ exists
  std::vector<float> planning_esdf_;
  bool use_separate_planning_esdf_ = false;
  bool has_any_dyn_ = false;
  bool has_tunnel_dyn_pinch_ = false;
  int prev_occ_dirty_c0_ = 1, prev_occ_dirty_c1_ = 0;
  int prev_occ_dirty_r0_ = 1, prev_occ_dirty_r1_ = 0;
  int prev_esdf_dirty_c0_ = 1, prev_esdf_dirty_c1_ = 0;
  int prev_esdf_dirty_r0_ = 1, prev_esdf_dirty_r1_ = 0;
  int prev_plan_esdf_dirty_c0_ = 1, prev_plan_esdf_dirty_c1_ = 0;
  int prev_plan_esdf_dirty_r0_ = 1, prev_plan_esdf_dirty_r1_ = 0;
  bool any_local_static_erased_ = false;
  bool has_any_active_odom_cell_ = false;
  bool last_corridor_override_active_ = false;
  Eigen::Vector2f last_reproj_robot_xy_{0.f, 0.f};
  double next_expiry_s_ = 1e18;

  bool esdf_cache_valid_ = false;
  bool last_edt_skipped_ = false;
  bool last_use_prior_ = true;
  uint64_t map_version_ = 0;

  // Reusable EDT scratch buffers (eliminates per-tick heap allocs on RMUC 28x15m)
  std::vector<float> edt_tmp_;
  std::vector<float> edt_strip_;
  std::vector<float> edt_d_out_;
  std::vector<float> edt_d_in_;
  std::vector<float> edt_inv_2d_;
  std::vector<float> edt_z_;
  std::vector<int> edt_v_;
  std::vector<int> edt_line_d_;

  // 64-bit bitmask timed tactical soft-zone layers (copy-on-write shared with O(1) snapshots)
  std::shared_ptr<TacticalBitMask> tactical_mask_;

  // Odom-frame CV-KF multi-target dynamic obstacle tracker (for predictive MPPI!)
  std::vector<MovingTrack> moving_tracks_;
  std::vector<MovingObstacle> moving_obstacles_;
  double last_track_s_ = -1.0;
  double last_update_s_ = -1e9;
  bool has_last_T_map_odom_ = false;
  Eigen::Isometry3d last_T_map_odom_ = Eigen::Isometry3d::Identity();
  bool has_last_odom_epoch_ = false;
  uint64_t last_odom_epoch_ = 0;
  bool has_last_map_epoch_ = false;
  uint64_t last_map_epoch_ = 0;

  // Frame-level curved-surface Z residual calibration (absorbs ZLIO vertical drift & ramp chassis pitch/roll)
  bool has_dz_frame_ = false;
  float dz_frame_ = 0.0f;

  bool overhead_clear_now_ = true;
  bool overhead_saw_open_above_ = true;
  int overhead_hit_count_ = 0;
};

}  // namespace sentry_nav_core
