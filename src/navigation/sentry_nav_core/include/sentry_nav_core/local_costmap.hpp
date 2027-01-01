#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cstdint>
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
  float no_prior_obstacle_ttl_s = 6.0f;  // Longer wall memory in no-prior mode (still ray-cleared immediately!)
  float near_override_radius_m = 3.0f;
  // Tiered physical prior-obstacle ray-clearing (OFF by default for official CAD races; ON in custom_map_test):
  // Only raised physical prior obstacles (not outer perimeter, not bare cliffs, not flat virtual no-go zones)
  // may be temporarily cleared after sustained multi-frame 3D obstacle-band ray penetration without hits.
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
/// - odom-consistent dynamic obstacle aging + 3D height-checked ray clearing (fix #17 & #19)
/// - static layer caching + spurious flying-point noise filter + moving cluster velocity tracking
/// - true Signed ESDF via dual O(N) Felzenszwalb EDT (fix #20)
/// - flush-edge overlapping disk cover for square footprint (fix #06)
class LocalCostmap {
public:
  void configure(const CostmapConfig& cfg);
  void invalidateStaticCache() { static_cache_valid_ = false; esdf_cache_valid_ = false; }
  /// Live-update unified obstacle height ceiling (applies regardless of ducked state) and purge stale higher cells.
  void setObsZMax(float z_max_m);
  float obsZMax() const { return cfg_.normal_obs_z_max_m; }
  /// Live-toggle tiered physical prior-obstacle ray-clearing (clears temporary overrides immediately when disabled).
  void setAllowFreePriorRayClear(bool enabled);
  bool allowFreePriorRayClear() const { return cfg_.allow_free_prior_ray_clear; }

  /// Update live dynamic layer (in continuous odom frame, mapped cleanly via T_map_odom),
  /// fuse with cached prior TerrainGrid, track moving dynamic clusters, and rebuild true Signed ESDF.
  /// When ingest_new_cloud==false, skips cloud re-projection (prevents turret-sweep ghosting & saves CPU!).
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
              float spin_sweep_rad = 0.0f);

  bool usesPrior() const { return last_use_prior_; }

  int width() const { return width_; }
  int height() const { return height_; }
  float resolution() const { return res_; }
  float originX() const { return origin_x_; }
  float originY() const { return origin_y_; }
  float chassisWidth() const { return cfg_.chassis_width_m; }

  bool worldToCell(float x, float y, int& col, int& row) const;
  void cellToWorld(int col, int row, float& x, float& y) const;

  /// True Signed ESDF query (bilinearly interpolated): >0 outside, <0 inside obstacles!
  float signedDistance(float x, float y) const;
  /// Immutable prior-static Signed ESDF (NEVER altered by near-field LiDAR ray-clearing).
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
  struct CostView {
    int width = 0;
    int height = 0;
    bool ignore_dynamic = false;
    bool uses_prior = true;
    bool has_confirmed_prior_clear = false;
    bool has_tactical = false;
    float unknown_cell_cost = 2.0f;
    float no_go_soft_cost = 50.0f;
    float dyn_pen = 320.0f;
    float half_w_plus_004 = 0.337f;
    float inv_half_w = 1.0f / 0.297f;
    float r_circ_plus_006 = 0.480f;
    float inv_spin_span = 1.0f / 0.183f;
    float inflation_radius_m = 0.65f;
    float inv_infl_span = 1.0f / 0.353f;
    const uint8_t* unknown_mask = nullptr;
    const uint8_t* soft_nogo = nullptr;
    const uint8_t* tunnel_mask = nullptr;
    const uint8_t* tunnel_body_mask = nullptr;
    const uint8_t* static_base_occ = nullptr;
    const uint8_t* confirmed_prior_cleared = nullptr;
    const uint8_t* hard_safety_occ = nullptr;
    const uint8_t* dyn_occ = nullptr;
    const uint8_t* fused_occ = nullptr;
    const float* eff_static_esdf = nullptr;
    const float* signed_esdf = nullptr;
    const float* hard_safety_esdf = nullptr;
    const TacticalBitMask* tactical = nullptr;

    inline bool isStaticBaseOcc(size_t idx) const {
      return (static_base_occ[idx] != 0) &&
             (!has_confirmed_prior_clear || confirmed_prior_cleared[idx] == 0);
    }

    inline bool isPlanningBlocked(size_t idx) const {
      if (isStaticBaseOcc(idx)) return true;
      return !ignore_dynamic && (tunnel_body_mask[idx] == 0) && (dyn_occ[idx] != 0);
    }

    inline bool isFusedOcc(size_t idx) const {
      return fused_occ[idx] != 0;
    }

    inline float planningEsdf(size_t idx) const {
      const bool in_tunnel_body = (tunnel_body_mask[idx] != 0);
      const float esdf_s = eff_static_esdf[idx];
      return (ignore_dynamic || in_tunnel_body) ? esdf_s : std::min(esdf_s, signed_esdf[idx]);
    }

    inline float rescueCellCost(int col, int row, size_t idx, float full_cost) const {
      // Preserve full wall/obstacle/no-go/tactical/pinch penalties, while compressing only the
      // passable spin-inflation halo (d >= aligned chassis half-width) so weighted rescue walks
      // decisively down long narrow 0.80m corridors instead of flooding 100k open-arena cells.
      if (isPlanningBlocked(idx) || soft_nogo[idx]) return full_cost;
      if (has_tactical && tactical->isMasked(col, row)) return full_cost;
      const float half_w = half_w_plus_004 - 0.04f;
      if (planningEsdf(idx) < half_w) return full_cost;
      return 1.0f + std::min(full_cost - 1.0f, 1.5f);
    }

    inline float cellCost(int col, int row, size_t idx) const {
      float cost = 1.0f;
      if (unknown_mask[idx]) cost += unknown_cell_cost;
      if (soft_nogo[idx]) cost += no_go_soft_cost;
      if (has_tactical) cost += tactical->cellSoftCost(col, row);

      const bool in_tunnel_body = (tunnel_body_mask[idx] != 0);
      const bool eff_static_occ = isStaticBaseOcc(idx);
      const float esdf_s = eff_static_esdf[idx];
      const float d = (ignore_dynamic || in_tunnel_body) ? esdf_s : std::min(esdf_s, signed_esdf[idx]);
      if (!ignore_dynamic && !in_tunnel_body && dyn_occ[idx]) {
        cost += dyn_pen + std::max(0.0f, -d) * 300.0f;
      }
      if (eff_static_occ) {
        cost += 5000.0f + std::max(0.0f, -esdf_s) * 4000.0f;
        if (hard_safety_occ[idx]) {
          cost += 2000.0f + std::max(0.0f, -hard_safety_esdf[idx]) * 4000.0f;
        }
      } else if (d < half_w_plus_004) {
        cost += (tunnel_mask[idx] ? 35.0f : 120.0f) * (half_w_plus_004 - d) * inv_half_w;
      } else if (!tunnel_mask[idx] && d < r_circ_plus_006) {
        const float t = (r_circ_plus_006 - d) * inv_spin_span;
        cost += 45.0f * t * t;
      } else if (d < inflation_radius_m) {
        const float t = (inflation_radius_m - d) * inv_infl_span;
        cost += (tunnel_mask[idx] ? 1.5f : 6.0f) * t * t;
      }
      return cost;
    }
  };

  CostView makeCostView(bool ignore_dynamic = false) const;

  /// Cell traversal cost for Always-Plan A* (immutable static prior + dynamic + soft NO_GO + optimistic unknown).
  float cellTraversalCost(int col, int row, bool ignore_dynamic = false) const;
  bool isCellOccupied(int col, int row, bool ignore_dynamic = false) const;
  /// Immutable prior static obstacle / forbidden-zone occupancy (NEVER erased by near-field rays).
  bool isCellStaticBaseOccupied(int col, int row) const;
  bool isCellHardSafetyOccupied(int col, int row) const;
  bool isCellDynamicOccupied(int col, int row) const;
  bool isCellTunnel(int col, int row) const;
  /// True iff cell belongs to the actual TERRAIN_TUNNEL interior (not the 1.0m trigger ring).
  bool isCellTunnelBody(int col, int row) const;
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
  const TacticalBitMask& tacticalMask() const { return tactical_mask_; }

  /// Gate B: overhead clearance metrics around robot.
  bool overheadClearNow() const { return overhead_clear_now_; }
  bool overheadSawOpenAbove() const { return overhead_saw_open_above_; }
  int overheadHitCount() const { return overhead_hit_count_; }

  /// Raw buffers for WebUI visualization / report generation.
  const std::vector<uint8_t>& fusedOccupied() const { return fused_occ_; }
  const std::vector<uint8_t>& dynamicOccupied() const { return dyn_occ_; }
  const std::vector<float>& signedEsdf() const { return signed_esdf_; }
  const std::vector<MovingObstacle>& movingObstacles() const { return moving_obstacles_; }

private:
  void resizeMapGrid(float xmin, float xmax, float ymin, float ymax);
  void computeDualSignedEdt(const std::vector<uint8_t>& occ, std::vector<float>& out_signed);
  void rebuildStaticCacheIfNeeded(const TerrainGrid* prior_terrain, bool use_prior);
  void updateMovingObstacleTracks(double now_s, const Eigen::Vector2f& robot_xy);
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

  // Odom-consistent storage: ring of live obstacle points in odom frame with TTL + 3D ray clearing
  struct OdomDynCell {
    double last_hit_s = -1e9;
    double last_raw_s = -1e9;  // timestamp of last single hit for 2-frame temporal noise confirmation
    float z_top = 0.f;
  };
  // Odom-frame grid anchored at initial odom pose (covers 64x64m around arena cleanly)
  float odom_origin_x_ = -32.0f;
  float odom_origin_y_ = -32.0f;
  int odom_w_ = 0;
  int odom_h_ = 0;
  std::vector<OdomDynCell> odom_dyn_;
  std::vector<double> odom_cleared_s_;

  // Static cache (rebuilt ONLY when prior_terrain geometry/origin or use_prior changes -> 3-5x faster on RMUC!)
  const TerrainGrid* cached_terrain_ptr_ = nullptr;
  int cached_terrain_w_ = -1;
  int cached_terrain_h_ = -1;
  float cached_terrain_ox_ = 0.0f;
  float cached_terrain_oy_ = 0.0f;
  float cached_terrain_res_ = 0.0f;
  bool cached_use_prior_ = false;
  bool static_cache_valid_ = false;
  bool has_hard_safety_ = false;
  std::vector<uint8_t> static_base_occ_;
  std::vector<uint8_t> hard_safety_occ_;
  // Only flat tunnel-jamb OBS cells within ~0.55m of TERRAIN_TUNNEL (never vertical cliffs or general forbidden zones)
  // are eligible for near-field ray-clearing drift override when ducked.
  std::vector<uint8_t> tunnel_override_allowed_;
  // Raised physical prior obstacles (excluding hard_safety_occ_, bare cliffs, and flat manual virtual no-go zones)
  // eligible for multi-frame 3D ray-clearing when cfg_.allow_free_prior_ray_clear == true.
  std::vector<uint8_t> physical_prior_erasable_;
  struct PriorClearState {
    double streak_start_s = -1e9;
    double last_ray_s = -1e9;
    double confirmed_until_s = -1e9;
    int streak_frames = 0;
  };
  std::vector<PriorClearState> prior_clear_state_;
  std::vector<uint8_t> confirmed_prior_cleared_;
  std::vector<uint8_t> prev_confirmed_prior_cleared_;
  std::vector<uint8_t> planning_static_occ_;
  std::vector<float> planning_static_esdf_;
  bool has_confirmed_prior_clear_ = false;

  // Map-frame fused layers rebuilt each tick
  std::vector<uint8_t> static_occ_;
  std::vector<uint8_t> dyn_occ_;
  std::vector<uint8_t> fused_occ_;
  std::vector<uint8_t> soft_nogo_;
  std::vector<uint8_t> unknown_mask_;
  std::vector<uint8_t> tunnel_mask_;
  std::vector<uint8_t> tunnel_body_mask_;
  std::vector<float> signed_esdf_;
  std::vector<float> static_signed_esdf_;
  std::vector<float> hard_safety_esdf_;
  std::vector<uint8_t> prev_fused_occ_;
  bool esdf_cache_valid_ = false;
  bool last_edt_skipped_ = false;
  bool last_use_prior_ = true;

  // Reusable EDT scratch buffers (eliminates per-tick heap allocs on RMUC 28x15m)
  std::vector<float> edt_tmp_;
  std::vector<float> edt_d_out_;
  std::vector<float> edt_d_in_;
  std::vector<float> edt_f_;
  std::vector<float> edt_d_;
  std::vector<float> edt_z_;
  std::vector<int> edt_v_;

  // 64-bit bitmask timed tactical soft-zone layers
  TacticalBitMask tactical_mask_;

  // Lightweight dynamic obstacle cluster velocity tracker (for oncoming-robot predictive MPPI!)
  std::vector<MovingObstacle> moving_obstacles_;
  double last_track_s_ = -1.0;
  double last_update_s_ = -1e9;
  bool has_last_T_map_odom_ = false;
  Eigen::Isometry3d last_T_map_odom_ = Eigen::Isometry3d::Identity();

  bool overhead_clear_now_ = true;
  bool overhead_saw_open_above_ = true;
  int overhead_hit_count_ = 0;
};

}  // namespace sentry_nav_core
