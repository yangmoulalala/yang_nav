#include "sentry_nav_core/local_costmap.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace sentry_nav_core {

namespace {

// Exact 1D Felzenszwalb & Huttenlocher O(n) squared Euclidean distance transform.
void edt1d(const float* f, float* d, int n, std::vector<int>& v, std::vector<float>& z) {
  int k = 0;
  v[0] = 0;
  z[0] = -1e20f;
  z[1] = 1e20f;
  for (int q = 1; q < n; ++q) {
    float s = ((f[q] + static_cast<float>(q * q)) - (f[v[k]] + static_cast<float>(v[k] * v[k]))) /
              (2.0f * static_cast<float>(q - v[k]));
    while (s <= z[k]) {
      --k;
      s = ((f[q] + static_cast<float>(q * q)) - (f[v[k]] + static_cast<float>(v[k] * v[k]))) /
          (2.0f * static_cast<float>(q - v[k]));
    }
    ++k;
    v[k] = q;
    z[k] = s;
    z[k + 1] = 1e20f;
  }
  k = 0;
  for (int q = 0; q < n; ++q) {
    while (z[k + 1] < static_cast<float>(q)) ++k;
    const float dx = static_cast<float>(q - v[k]);
    d[q] = dx * dx + f[v[k]];
  }
}

void edt2dWithScratch(const std::vector<uint8_t>& mask, uint8_t target_val, int w, int h, float res,
                      std::vector<float>& out_dist,
                      std::vector<float>& tmp,
                      std::vector<float>& f,
                      std::vector<float>& d,
                      std::vector<float>& z,
                      std::vector<int>& v) {
  constexpr float INF = 1e12f;
  const size_t n = static_cast<size_t>(w) * static_cast<size_t>(h);
  tmp.resize(n);
  out_dist.resize(n);

  const int max_dim = std::max(w, h);
  f.resize(max_dim);
  d.resize(max_dim);
  z.resize(max_dim + 1);
  v.resize(max_dim);

  // Pass 1: columns
  for (int x = 0; x < w; ++x) {
    for (int y = 0; y < h; ++y) {
      f[y] = (mask[static_cast<size_t>(y) * w + x] == target_val) ? 0.0f : INF;
    }
    edt1d(f.data(), d.data(), h, v, z);
    for (int y = 0; y < h; ++y) tmp[static_cast<size_t>(y) * w + x] = d[y];
  }
  // Pass 2: rows
  for (int y = 0; y < h; ++y) {
    const size_t row_off = static_cast<size_t>(y) * w;
    for (int x = 0; x < w; ++x) f[x] = tmp[row_off + x];
    edt1d(f.data(), d.data(), w, v, z);
    for (int x = 0; x < w; ++x) {
      out_dist[row_off + x] = std::sqrt(std::max(0.0f, d[x])) * res;
    }
  }
}

void edt2d(const std::vector<uint8_t>& mask, uint8_t target_val, int w, int h, float res,
           std::vector<float>& out_dist) {
  std::vector<float> tmp, f, d, z;
  std::vector<int> v;
  edt2dWithScratch(mask, target_val, w, h, res, out_dist, tmp, f, d, z, v);
}

}  // namespace

void LocalCostmap::resizeMapGrid(float xmin, float xmax, float ymin, float ymax) {
  arena_xmin_ = xmin;
  arena_xmax_ = std::max(xmin + 1.0f, xmax);
  arena_ymin_ = ymin;
  arena_ymax_ = std::max(ymin + 1.0f, ymax);
  origin_x_ = arena_xmin_ - cfg_.grid_padding_m;
  origin_y_ = arena_ymin_ - cfg_.grid_padding_m;
  width_ = static_cast<int>(std::ceil((arena_xmax_ - arena_xmin_ + 2.0f * cfg_.grid_padding_m) / res_));
  height_ = static_cast<int>(std::ceil((arena_ymax_ - arena_ymin_ + 2.0f * cfg_.grid_padding_m) / res_));
  const size_t n = static_cast<size_t>(width_) * static_cast<size_t>(height_);

  static_base_occ_.assign(n, 0);
  tunnel_override_allowed_.assign(n, 0);
  static_occ_.assign(n, 0);
  dyn_occ_.assign(n, 0);
  fused_occ_.assign(n, 0);
  soft_nogo_.assign(n, 0);
  unknown_mask_.assign(n, 0);
  tunnel_mask_.assign(n, 0);
  signed_esdf_.assign(n, 10.0f);
  static_signed_esdf_.assign(n, 10.0f);
  prev_fused_occ_.clear();
  esdf_cache_valid_ = false;
  last_edt_skipped_ = false;

  const int max_dim = std::max(width_, height_);
  edt_tmp_.resize(n);
  edt_d_out_.resize(n);
  edt_d_in_.resize(n);
  edt_f_.resize(max_dim);
  edt_d_.resize(max_dim);
  edt_z_.resize(max_dim + 1);
  edt_v_.resize(max_dim);
  tactical_mask_.configure(width_, height_, res_, origin_x_, origin_y_);
}

void LocalCostmap::configure(const CostmapConfig& cfg) {
  cfg_ = cfg;
  res_ = std::max(0.02f, cfg_.grid_resolution_m);
  resizeMapGrid(0.0f, cfg_.arena_length_m, 0.0f, cfg_.arena_width_m);
  static_cache_valid_ = false;
  cached_terrain_ptr_ = nullptr;
  cached_terrain_w_ = -1;
  cached_terrain_h_ = -1;
  last_use_prior_ = true;
  moving_obstacles_.clear();
  last_track_s_ = -1.0;

  // Continuous odom-frame dynamic cache (64m x 64m @ 0.05m -> covers full 28m RMUC from any spawn!)
  odom_origin_x_ = -32.0f;
  odom_origin_y_ = -32.0f;
  odom_w_ = static_cast<int>(std::ceil(64.0f / res_));
  odom_h_ = static_cast<int>(std::ceil(64.0f / res_));
  odom_dyn_.assign(static_cast<size_t>(odom_w_) * odom_h_, OdomDynCell{});
  odom_cleared_s_.assign(static_cast<size_t>(odom_w_) * odom_h_, -1e9);
}

void LocalCostmap::setObsZMax(float z_max_m) {
  if (!std::isfinite(z_max_m)) return;
  const float clamped = std::clamp(z_max_m, cfg_.obs_z_min_m + 0.02f, 3.0f);
  cfg_.normal_obs_z_max_m = clamped;
  cfg_.duck_obs_z_max_m = clamped;
  for (auto& cell : odom_dyn_) {
    if (cell.z_top > clamped) {
      cell.last_hit_s = -1e9;
      cell.z_top = 0.0f;
    }
  }
  esdf_cache_valid_ = false;
}

void LocalCostmap::computeDualSignedEdt(const std::vector<uint8_t>& occ,
                                        std::vector<float>& out_signed) {
  const size_t n = occ.size();
  out_signed.resize(n);
  if (cfg_.reuse_edt_buffers) {
    edt2dWithScratch(occ, 1, width_, height_, res_, edt_d_out_, edt_tmp_, edt_f_, edt_d_, edt_z_, edt_v_);
    edt2dWithScratch(occ, 0, width_, height_, res_, edt_d_in_, edt_tmp_, edt_f_, edt_d_, edt_z_, edt_v_);
    for (size_t i = 0; i < n; ++i) {
      out_signed[i] = (occ[i] != 0) ? -(edt_d_in_[i] - 0.5f * res_) : (edt_d_out_[i] - 0.5f * res_);
    }
  } else {
    std::vector<float> d_out, d_in;
    edt2d(occ, 1, width_, height_, res_, d_out);
    edt2d(occ, 0, width_, height_, res_, d_in);
    for (size_t i = 0; i < n; ++i) {
      // Shift by 0.5*res so boundary sits at cell edges: outside > 0, inside < 0 with true outward gradient!
      out_signed[i] = (occ[i] != 0) ? -(d_in[i] - 0.5f * res_) : (d_out[i] - 0.5f * res_);
    }
  }
}

void LocalCostmap::rebuildStaticCacheIfNeeded(const TerrainGrid* prior_terrain, bool use_prior) {
  const bool active = (use_prior && prior_terrain && !prior_terrain->empty());
  const int tw = active ? prior_terrain->width() : 0;
  const int th = active ? prior_terrain->height() : 0;
  const float tox = active ? prior_terrain->originX() : 0.0f;
  const float toy = active ? prior_terrain->originY() : 0.0f;
  const float tres = active ? prior_terrain->resolution() : 0.0f;
  if (static_cache_valid_ && cached_use_prior_ == active &&
      cached_terrain_ptr_ == prior_terrain && cached_terrain_w_ == tw && cached_terrain_h_ == th &&
      std::abs(cached_terrain_ox_ - tox) < 1e-4f && std::abs(cached_terrain_oy_ - toy) < 1e-4f &&
      std::abs(cached_terrain_res_ - tres) < 1e-5f) {
    return;
  }
  cached_use_prior_ = active;
  cached_terrain_ptr_ = prior_terrain;
  cached_terrain_w_ = tw;
  cached_terrain_h_ = th;
  cached_terrain_ox_ = tox;
  cached_terrain_oy_ = toy;
  cached_terrain_res_ = tres;
  static_cache_valid_ = true;

  // Align costmap grid origin & span with prior_terrain so centered/offset-origin maps (e.g. RMUC [-14,14]x[-8,8])
  // cover 100% of the field instead of only the first quadrant!
  if (active) {
    const float tx0 = prior_terrain->originX();
    const float ty0 = prior_terrain->originY();
    const float tx1 = tx0 + static_cast<float>(prior_terrain->width()) * prior_terrain->resolution();
    const float ty1 = ty0 + static_cast<float>(prior_terrain->height()) * prior_terrain->resolution();
    if (std::abs(tx0 - arena_xmin_) > 1e-3f || std::abs(tx1 - arena_xmax_) > 1e-3f ||
        std::abs(ty0 - arena_ymin_) > 1e-3f || std::abs(ty1 - arena_ymax_) > 1e-3f) {
      resizeMapGrid(tx0, tx1, ty0, ty1);
    }
  }

  for (int r = 0; r < height_; ++r) {
    const float wy = origin_y_ + (r + 0.5f) * res_;
    for (int c = 0; c < width_; ++c) {
      const float wx = origin_x_ + (c + 0.5f) * res_;
      const size_t idx = static_cast<size_t>(r) * width_ + c;
      uint8_t s_occ = 0;
      uint8_t nogo = 0;
      uint8_t unk = 0;
      const bool outside_arena = (wx < arena_xmin_ || wx > arena_xmax_ ||
                                  wy < arena_ymin_ || wy > arena_ymax_);
      if (active) {
        TerrainLabel lab = prior_terrain->labelAt(wx, wy);
        if (lab != TERRAIN_OBSTACLE && prior_terrain->resolution() < res_ * 0.8f) {
          const float q = 0.25f * res_;
          if (prior_terrain->labelAt(wx - q, wy - q) == TERRAIN_OBSTACLE ||
              prior_terrain->labelAt(wx + q, wy - q) == TERRAIN_OBSTACLE ||
              prior_terrain->labelAt(wx - q, wy + q) == TERRAIN_OBSTACLE ||
              prior_terrain->labelAt(wx + q, wy + q) == TERRAIN_OBSTACLE) {
            lab = TERRAIN_OBSTACLE;
          }
        }
        if (lab == TERRAIN_OBSTACLE) s_occ = 1;
        else if (lab == TERRAIN_STEP_HIGH) nogo = 1;
        else if (lab == TERRAIN_UNKNOWN) unk = 1;
      } else if (outside_arena) {
        unk = 1;
      }
      static_base_occ_[idx] = s_occ;
      tunnel_override_allowed_[idx] = 0;
      soft_nogo_[idx] = nogo;
      unknown_mask_[idx] = unk;
      tunnel_mask_[idx] = (active && prior_terrain->inTunnelTrigger(wx, wy)) ? 1 : 0;
    }
  }
  if (active) {
    // Precompute which static OBS cells are flat tunnel-jamb walls eligible for near-field drift override.
    // General forbidden/no-go OBS regions and vertical elevation cliffs (>=0.14m step over +-0.15m) are NEVER erasable!
    constexpr float kJambOverrideRadius = 0.55f;
    const int jamb_rad = std::max(1, static_cast<int>(std::ceil(kJambOverrideRadius / res_)));
    const float jamb_r2 = kJambOverrideRadius * kJambOverrideRadius;
    for (int r = 0; r < height_; ++r) {
      const float wy = origin_y_ + (r + 0.5f) * res_;
      for (int c = 0; c < width_; ++c) {
        const size_t idx = static_cast<size_t>(r) * width_ + c;
        if (!static_base_occ_[idx] || !tunnel_mask_[idx]) continue;
        const float wx = origin_x_ + (c + 0.5f) * res_;

        // 1. Must sit within 0.55m of an actual TERRAIN_TUNNEL cell (not a distant wall in the 1.0m trigger ring)
        bool near_tunnel_body = false;
        for (int dr = -jamb_rad; dr <= jamb_rad && !near_tunnel_body; ++dr) {
          const float ty = wy + dr * res_;
          for (int dc = -jamb_rad; dc <= jamb_rad; ++dc) {
            if ((dr * dr + dc * dc) * res_ * res_ > jamb_r2) continue;
            if (prior_terrain->labelAt(wx + dc * res_, ty) == TERRAIN_TUNNEL) {
              near_tunnel_body = true;
              break;
            }
          }
        }
        if (!near_tunnel_body) continue;

        // 2. Reject vertical cliffs / step edges (e.g. RMUC 20cm/40cm platform drop-offs flanking tunnels)
        float z_min = 1e9f;
        float z_max = -1e9f;
        const float kCliffOffs[5] = {-0.15f, -0.075f, 0.0f, 0.075f, 0.15f};
        for (float oy_c : kCliffOffs) {
          for (float ox_c : kCliffOffs) {
            const float zc = prior_terrain->groundZAt(wx + ox_c, wy + oy_c, std::numeric_limits<float>::quiet_NaN());
            if (std::isfinite(zc)) {
              z_min = std::min(z_min, zc);
              z_max = std::max(z_max, zc);
            }
          }
        }
        if (z_max - z_min >= 0.14f) continue;

        tunnel_override_allowed_[idx] = 1;
      }
    }
    computeDualSignedEdt(static_base_occ_, static_signed_esdf_);
  } else {
    static_signed_esdf_.assign(static_base_occ_.size(), 10.0f);
  }
}

void LocalCostmap::updateMovingObstacleTracks(double now_s, const Eigen::Vector2f& robot_xy) {
  // Fast connected-component clustering on dyn_occ_ within +-5.5m of robot (< 0.08ms)
  const int r_cells = static_cast<int>(std::ceil(5.5f / res_));
  int rc = 0, rr = 0;
  worldToCell(robot_xy.x(), robot_xy.y(), rc, rr);
  const int c0 = std::max(0, rc - r_cells);
  const int c1 = std::min(width_ - 1, rc + r_cells);
  const int r0 = std::max(0, rr - r_cells);
  const int r1 = std::min(height_ - 1, rr + r_cells);
  if (c1 < c0 || r1 < r0) {
    moving_obstacles_.clear();
    last_track_s_ = now_s;
    return;
  }

  const int bw = c1 - c0 + 1;
  const int bh = r1 - r0 + 1;
  std::vector<uint8_t> vis(static_cast<size_t>(bw) * bh, 0);
  std::vector<std::pair<int, int>> stack;
  std::vector<MovingObstacle> cur_clusters;

  for (int r = r0; r <= r1; ++r) {
    for (int c = c0; c <= c1; ++c) {
      const size_t gidx = static_cast<size_t>(r) * width_ + c;
      if (!dyn_occ_[gidx]) continue;
      const size_t lidx = static_cast<size_t>(r - r0) * bw + (c - c0);
      if (vis[lidx]) continue;

      vis[lidx] = 1;
      stack.clear();
      stack.emplace_back(c, r);
      float sx = 0.f, sy = 0.f;
      int cnt = 0;
      float minx = 1e9f, maxx = -1e9f, miny = 1e9f, maxy = -1e9f;

      while (!stack.empty()) {
        auto [cc, cr] = stack.back();
        stack.pop_back();
        float wx = 0.f, wy = 0.f;
        cellToWorld(cc, cr, wx, wy);
        sx += wx; sy += wy; ++cnt;
        minx = std::min(minx, wx); maxx = std::max(maxx, wx);
        miny = std::min(miny, wy); maxy = std::max(maxy, wy);
        for (int dr = -2; dr <= 2; ++dr) {
          const int nr = cr + dr;
          if (nr < r0 || nr > r1) continue;
          for (int dc = -2; dc <= 2; ++dc) {
            const int nc = cc + dc;
            if (nc < c0 || nc > c1) continue;
            if (!dyn_occ_[static_cast<size_t>(nr) * width_ + nc]) continue;
            const size_t nli = static_cast<size_t>(nr - r0) * bw + (nc - c0);
            if (!vis[nli]) {
              vis[nli] = 1;
              stack.emplace_back(nc, nr);
            }
          }
        }
      }
      if (cnt >= 3 && cnt <= 200) {
        MovingObstacle ob;
        ob.pos = Eigen::Vector2f(sx / cnt, sy / cnt);
        ob.radius_m = std::clamp(0.5f * std::hypot(maxx - minx, maxy - miny) + 0.08f, 0.16f, 0.45f);
        cur_clusters.push_back(ob);
      }
    }
  }

  const double dt = (last_track_s_ > 0.0) ? (now_s - last_track_s_) : 0.0;
  if (dt >= 0.04 && dt <= 0.40) {
    for (auto& cur : cur_clusters) {
      float best_d = 0.55f;
      int best_j = -1;
      for (size_t j = 0; j < moving_obstacles_.size(); ++j) {
        const float d = (cur.pos - moving_obstacles_[j].pos).norm();
        if (d < best_d) {
          best_d = d;
          best_j = static_cast<int>(j);
        }
      }
      if (best_j >= 0) {
        Eigen::Vector2f raw_v = (cur.pos - moving_obstacles_[best_j].pos) / static_cast<float>(dt);
        if (raw_v.norm() > 2.5f) raw_v = raw_v.normalized() * 2.5f;
        // Exponential smoothing suppresses scan-jitter velocity spikes
        cur.vel = 0.55f * moving_obstacles_[best_j].vel + 0.45f * raw_v;
        if (cur.vel.norm() < 0.15f) cur.vel.setZero();
      }
    }
    if (cur_clusters.size() > 8) {
      std::sort(cur_clusters.begin(), cur_clusters.end(), [&](const MovingObstacle& a, const MovingObstacle& b) {
        return (a.pos - robot_xy).squaredNorm() < (b.pos - robot_xy).squaredNorm();
      });
      cur_clusters.resize(8);
    }
    moving_obstacles_ = std::move(cur_clusters);
    last_track_s_ = now_s;
  } else if (last_track_s_ < 0.0 || dt > 0.40) {
    if (cur_clusters.size() > 8) cur_clusters.resize(8);
    moving_obstacles_ = std::move(cur_clusters);
    last_track_s_ = now_s;
  }
}

void LocalCostmap::update(double now_s,
                          const Eigen::Isometry3d& T_map_odom,
                          const Eigen::Isometry3d& T_odom_gimbal,
                          double yaw_base_map,
                          const std::vector<Eigen::Vector3f>& cloud_in_gimbal,
                          const TerrainGrid* prior_terrain,
                          bool use_prior,
                          bool ducked,
                          bool ingest_new_cloud,
                          const Eigen::Isometry3d* T_odom_gimbal_cloud) {
  if (width_ <= 0 || height_ <= 0) return;

  last_use_prior_ = (use_prior && prior_terrain && !prior_terrain->empty());
  rebuildStaticCacheIfNeeded(prior_terrain, use_prior);

  const Eigen::Isometry3d& T_og_use = (T_odom_gimbal_cloud != nullptr) ? *T_odom_gimbal_cloud : T_odom_gimbal;
  const Eigen::Isometry3d T_map_gimbal = T_map_odom * T_og_use;
  const Eigen::Vector3f sensor_odom = T_og_use.translation().cast<float>();
  const Eigen::Vector3f sensor_map = T_map_gimbal.translation().cast<float>();
  const Eigen::Matrix3f R_odom_g = T_og_use.linear().cast<float>();
  const Eigen::Matrix3f R_map_g = T_map_gimbal.linear().cast<float>();

  const Eigen::Isometry3d T_map_robot = T_map_odom * T_odom_gimbal;
  const Eigen::Vector2f robot_map_xy = T_map_robot.translation().head<2>().cast<float>();

  // In no-prior / pure-mapping mode, slide the map grid across all 4 quadrants if robot nears/leaves current bounds!
  if (!last_use_prior_ && robot_map_xy.allFinite()) {
    constexpr float kSlideMargin = 0.5f;
    if (robot_map_xy.x() < arena_xmin_ + kSlideMargin || robot_map_xy.x() > arena_xmax_ - kSlideMargin ||
        robot_map_xy.y() < arena_ymin_ + kSlideMargin || robot_map_xy.y() > arena_ymax_ - kSlideMargin) {
      const float half_x = std::max(6.0f, 0.5f * cfg_.arena_length_m);
      const float half_y = std::max(6.0f, 0.5f * cfg_.arena_width_m);
      const float cx = std::round(robot_map_xy.x() * 0.5f) * 2.0f;
      const float cy = std::round(robot_map_xy.y() * 0.5f) * 2.0f;
      resizeMapGrid(cx - half_x, cx + half_x, cy - half_y, cy + half_y);
      static_cache_valid_ = false;
      rebuildStaticCacheIfNeeded(prior_terrain, use_prior);
    }
  }

  const float z_obs_max = ducked ? cfg_.duck_obs_z_max_m : cfg_.normal_obs_z_max_m;
  const float half_self = 0.5f * cfg_.chassis_width_m + cfg_.self_filter_margin_m;
  const float cb = static_cast<float>(std::cos(-yaw_base_map));
  const float sb = static_cast<float>(std::sin(-yaw_base_map));

  // Drift-immune live floor baseline (no artificial -0.05m clamp so negative ZLIO Z drift cancels cleanly!)
  const float local_floor_z = sensor_map.z() - cfg_.gimbal_height_m;

  auto odomToCell = [this](float ox, float oy, int& c, int& r) -> bool {
    c = static_cast<int>(std::floor((ox - odom_origin_x_) / res_));
    r = static_cast<int>(std::floor((oy - odom_origin_y_) / res_));
    return c >= 0 && c < odom_w_ && r >= 0 && r < odom_h_;
  };

  // 1. Ingest live scan ONLY ONCE per new LiDAR frame using its exact capture-time pose (zero turret-sweep ghosting!)
  if (ingest_new_cloud) {
    int overhead_hits = 0;
    int high_open_hits = 0;
    const float oh_half = std::min(0.40f, std::max(0.5f * cfg_.chassis_width_m + 0.08f, 0.38f));
    const float z_cad_robot = last_use_prior_
                                  ? prior_terrain->groundZAt(sensor_map.x(), sensor_map.y(), 0.0f)
                                  : 0.0f;

    // Frame-local candidate hits for 2-hit / neighbor spurious flying-point noise filter (BB pellets / reflections)
    struct FrameHit {
      int oc;
      int orow;
      size_t oidx;
      float z_rel;
    };
    std::vector<FrameHit> frame_hits;
    frame_hits.reserve(512);

    for (const auto& pg : cloud_in_gimbal) {
      if (!pg.allFinite()) continue;
      const Eigen::Vector3f pm = R_map_g * pg + sensor_map;
      const Eigen::Vector3f po = R_odom_g * pg + sensor_odom;

      const float dxm = pm.x() - sensor_map.x();
      const float dym = pm.y() - sensor_map.y();
      const float bx = cb * dxm - sb * dym;
      const float by = sb * dxm + cb * dym;
      const float r2_xy = dxm * dxm + dym * dym;

      // Rectangular body self-filter FIRST so self-chassis occlusions never create ghost obstacles or false overhead hits
      if (std::abs(bx) <= half_self && std::abs(by) <= half_self) continue;

      float zg = local_floor_z;
      TerrainLabel pt_lab = TERRAIN_UNKNOWN;
      if (last_use_prior_) {
        pt_lab = prior_terrain->labelAt(pm.x(), pm.y());
        if (pt_lab == TERRAIN_FLAT || pt_lab == TERRAIN_SLOPE || pt_lab == TERRAIN_TUNNEL ||
            pt_lab == TERRAIN_STEP_L1 || pt_lab == TERRAIN_STEP_L2 ||
            pt_lab == TERRAIN_UNDULATION || pt_lab == TERRAIN_FLY_SLOPE) {
          const float z_cad_pt = prior_terrain->groundZAt(pm.x(), pm.y(), z_cad_robot);
          zg = local_floor_z + (z_cad_pt - z_cad_robot);
        }
      }
      const float z_rel = pm.z() - zg;

      // Diagnostic overhead telemetry (optimistic tunnel exit no longer locks on self-occlusion)
      if (std::abs(bx) <= oh_half && std::abs(by) <= oh_half &&
          z_rel >= cfg_.overhead_z_min_m && z_rel <= cfg_.overhead_z_max_m) {
        ++overhead_hits;
      } else if (r2_xy <= 4.5f * 4.5f && z_rel > cfg_.overhead_z_max_m + 0.30f) {
        ++high_open_hits;
      }

      // 1c. 3D ray height-checked clearing (Fix #19: only clears cells if ray 3D height passes through obstacle band!)
      const float dist_xy = std::sqrt(r2_xy);
      if (dist_xy > 0.40f && dist_xy < cfg_.near_override_radius_m + 1.5f) {
        const float step = res_ * 1.2f;
        const float max_d = std::min(dist_xy - res_ * 1.5f, cfg_.near_override_radius_m);
        const float inv_d = 1.0f / dist_xy;
        const float ux = (po.x() - sensor_odom.x()) * inv_d;
        const float uy = (po.y() - sensor_odom.y()) * inv_d;
        const float uz = (po.z() - sensor_odom.z()) * inv_d;
        for (float d = half_self + 0.05f; d < max_d; d += step) {
          const float qx = sensor_odom.x() + ux * d;
          const float qy = sensor_odom.y() + uy * d;
          const float qz = sensor_odom.z() + uz * d;
          const float qz_rel = qz - (sensor_odom.z() - cfg_.gimbal_height_m);
          if (qz_rel < cfg_.obs_z_min_m || qz_rel > z_obs_max) continue;
          int oc = 0, orow = 0;
          if (odomToCell(qx, qy, oc, orow)) {
            const size_t oidx = static_cast<size_t>(orow) * odom_w_ + oc;
            if (odom_dyn_[oidx].last_hit_s > now_s - cfg_.obstacle_ttl_s &&
                qz_rel <= odom_dyn_[oidx].z_top + 0.03f) {
              odom_dyn_[oidx].last_hit_s = -1e9;
              odom_dyn_[oidx].z_top = 0.0f;
            }
            odom_cleared_s_[oidx] = now_s;
          }
        }
      }

      // 1d. Collect candidate dynamic obstacle hit (filtered for isolated 1-point flying noise below!)
      const bool in_known_tunnel = (pt_lab == TERRAIN_TUNNEL);
      const float pt_z_obs_max = in_known_tunnel ? cfg_.duck_obs_z_max_m : z_obs_max;
      const float pt_z_obs_min = cfg_.obs_z_min_m + 0.020f * dist_xy;
      if (dist_xy <= 6.0f && z_rel >= pt_z_obs_min && z_rel <= pt_z_obs_max) {
        int oc = 0, orow = 0;
        if (odomToCell(po.x(), po.y(), oc, orow)) {
          frame_hits.push_back({oc, orow, static_cast<size_t>(orow) * odom_w_ + oc, z_rel});
        }
      }
    }

    // Spurious flying-point noise filter: accept a dynamic cell iff
    // (a) >=2 hits in same cell this frame, OR (b) an 8-neighbor was also hit this frame,
    // OR (c) confirmed by a raw hit in the same cell within the last 0.35s!
    if (!frame_hits.empty()) {
      std::sort(frame_hits.begin(), frame_hits.end(), [](const FrameHit& a, const FrameHit& b) {
        return a.oidx < b.oidx;
      });
      // Build deduplicated cell list with hit counts & max z_rel
      struct CellHit {
        int oc, orow;
        size_t oidx;
        int count;
        float z_max;
      };
      std::vector<CellHit> uniq;
      uniq.reserve(frame_hits.size());
      for (const auto& fh : frame_hits) {
        if (!uniq.empty() && uniq.back().oidx == fh.oidx) {
          uniq.back().count += 1;
          uniq.back().z_max = std::max(uniq.back().z_max, fh.z_rel);
        } else {
          uniq.push_back({fh.oc, fh.orow, fh.oidx, 1, fh.z_rel});
        }
      }
      auto hasCell = [&uniq](size_t target) -> bool {
        auto it = std::lower_bound(uniq.begin(), uniq.end(), target,
                                   [](const CellHit& ch, size_t v) { return ch.oidx < v; });
        return it != uniq.end() && it->oidx == target;
      };
      for (const auto& ch : uniq) {
        auto& cell = odom_dyn_[ch.oidx];
        const bool temporal_confirm = (now_s - cell.last_raw_s <= 0.35 && now_s > cell.last_raw_s + 1e-4);
        bool spatial_confirm = (ch.count >= 2);
        if (!spatial_confirm && !temporal_confirm) {
          for (int dr = -1; dr <= 1 && !spatial_confirm; ++dr) {
            const int nr = ch.orow + dr;
            if (nr < 0 || nr >= odom_h_) continue;
            for (int dc = -1; dc <= 1; ++dc) {
              if (dr == 0 && dc == 0) continue;
              const int nc = ch.oc + dc;
              if (nc < 0 || nc >= odom_w_) continue;
              if (hasCell(static_cast<size_t>(nr) * odom_w_ + nc)) {
                spatial_confirm = true;
                break;
              }
            }
          }
        }
        cell.last_raw_s = now_s;
        if (spatial_confirm || temporal_confirm) {
          const bool expired = (now_s - cell.last_hit_s > cfg_.obstacle_ttl_s);
          cell.last_hit_s = now_s;
          cell.z_top = expired ? ch.z_max : std::max(cell.z_top, ch.z_max);
        }
      }
    }

    overhead_hit_count_ = overhead_hits;
    overhead_clear_now_ = (overhead_hits < cfg_.overhead_min_points);
    overhead_saw_open_above_ = (high_open_hits >= 3) ||
                               (cloud_in_gimbal.size() >= 30 && overhead_hits == 0);
  }

  // 2. Fuse cached static prior + near-field live override + dynamic obstacles in map frame
  static_occ_ = static_base_occ_;
  const Eigen::Isometry3d T_odom_map = T_map_odom.inverse();
  const Eigen::Matrix2f R_om = T_odom_map.linear().topLeftCorner<2, 2>().cast<float>();
  const Eigen::Vector2f t_om = T_odom_map.translation().head<2>().cast<float>();
  const float near_r2 = cfg_.near_override_radius_m * cfg_.near_override_radius_m;

  for (int r = 0; r < height_; ++r) {
    const float wy = origin_y_ + (r + 0.5f) * res_;
    const bool y_out = (wy < arena_ymin_ || wy > arena_ymax_);
    const size_t row_off = static_cast<size_t>(r) * width_;
    for (int c = 0; c < width_; ++c) {
      const float wx = origin_x_ + (c + 0.5f) * res_;
      const size_t idx = row_off + c;

      uint8_t s_occ = static_occ_[idx];
      const Eigen::Vector2f p_odom = R_om * Eigen::Vector2f(wx, wy) + t_om;
      uint8_t d_occ = 0;
      bool ray_cleared = false;
      int oc = 0, orow = 0;
      if (odomToCell(p_odom.x(), p_odom.y(), oc, orow)) {
        const size_t oidx = static_cast<size_t>(orow) * odom_w_ + oc;
        if (now_s - odom_dyn_[oidx].last_hit_s <= cfg_.obstacle_ttl_s) {
          d_occ = 1;
        }
        if (s_occ && now_s - odom_cleared_s_[oidx] <= cfg_.obstacle_ttl_s) {
          ray_cleared = true;
        }
      }

      // Near-field 3.0m live override: ONLY erase shifted prior tunnel jamb walls when ducked & rays cleanly pass through!
      // NEVER erase general annotated static OBS / forbidden zones / vertical elevation cliffs!
      if (s_occ && ducked && tunnel_override_allowed_[idx] &&
          !y_out && wx >= arena_xmin_ && wx <= arena_xmax_ && ray_cleared && !d_occ) {
        const float dx = wx - robot_map_xy.x();
        const float dy = wy - robot_map_xy.y();
        if (dx * dx + dy * dy <= near_r2) {
          s_occ = 0;
          static_occ_[idx] = 0;
        }
      }

      dyn_occ_[idx] = d_occ;
      fused_occ_[idx] = (s_occ || d_occ) ? 1 : 0;
    }
  }

  // Mask out known static walls (+-2 cells = 10cm tolerance) and out-of-arena hits from dyn_occ_,
  // while keeping fused_occ_ intact so MPPI/A* still respect exact physical wall edges.
  if (last_use_prior_) {
    constexpr int kWallDilate = 2;
    for (int r = 0; r < height_; ++r) {
      const float wy = origin_y_ + (r + 0.5f) * res_;
      for (int c = 0; c < width_; ++c) {
        const size_t idx = static_cast<size_t>(r) * width_ + c;
        if (!dyn_occ_[idx]) continue;
        const float wx = origin_x_ + (c + 0.5f) * res_;
        if (wx < arena_xmin_ || wx > arena_xmax_ || wy < arena_ymin_ || wy > arena_ymax_) {
          dyn_occ_[idx] = 0;
          continue;
        }
        bool near_static = false;
        const int r0 = std::max(0, r - kWallDilate);
        const int r1 = std::min(height_ - 1, r + kWallDilate);
        const int c0 = std::max(0, c - kWallDilate);
        const int c1 = std::min(width_ - 1, c + kWallDilate);
        for (int rr = r0; rr <= r1 && !near_static; ++rr) {
          const size_t row_off = static_cast<size_t>(rr) * width_;
          for (int cc = c0; cc <= c1; ++cc) {
            if (static_occ_[row_off + cc]) {
              near_static = true;
              break;
            }
          }
        }
        if (near_static) dyn_occ_[idx] = 0;
      }
    }
  }

  // 3. Expire timed tactical masks + build Signed ESDF (skipping redundant dual EDT if fused_occ_ is unchanged!)
  tactical_mask_.expireLayers(now_s);
  if (cfg_.cache_unchanged_esdf && esdf_cache_valid_ && prev_fused_occ_ == fused_occ_) {
    last_edt_skipped_ = true;
  } else {
    last_edt_skipped_ = false;
    computeDualSignedEdt(fused_occ_, signed_esdf_);
    prev_fused_occ_ = fused_occ_;
    esdf_cache_valid_ = true;
  }
  updateMovingObstacleTracks(now_s, robot_map_xy);
}

bool LocalCostmap::worldToCell(float x, float y, int& col, int& row) const {
  col = static_cast<int>(std::floor((x - origin_x_) / res_));
  row = static_cast<int>(std::floor((y - origin_y_) / res_));
  return col >= 0 && col < width_ && row >= 0 && row < height_;
}

void LocalCostmap::cellToWorld(int col, int row, float& x, float& y) const {
  x = origin_x_ + (col + 0.5f) * res_;
  y = origin_y_ + (row + 0.5f) * res_;
}

float LocalCostmap::signedDistance(float x, float y) const {
  if (width_ <= 1 || height_ <= 1 || !std::isfinite(x) || !std::isfinite(y)) return 10.0f;
  const float fx = std::clamp((x - origin_x_) / res_ - 0.5f, 0.0f, static_cast<float>(width_ - 1) - 1e-4f);
  const float fy = std::clamp((y - origin_y_) / res_ - 0.5f, 0.0f, static_cast<float>(height_ - 1) - 1e-4f);
  const int x0 = static_cast<int>(fx);
  const int y0 = static_cast<int>(fy);
  const int x1 = std::min(x0 + 1, width_ - 1);
  const int y1 = std::min(y0 + 1, height_ - 1);
  const float tx = fx - x0;
  const float ty = fy - y0;

  const float d00 = signed_esdf_[static_cast<size_t>(y0) * width_ + x0];
  const float d10 = signed_esdf_[static_cast<size_t>(y0) * width_ + x1];
  const float d01 = signed_esdf_[static_cast<size_t>(y1) * width_ + x0];
  const float d11 = signed_esdf_[static_cast<size_t>(y1) * width_ + x1];
  return (1.f - ty) * ((1.f - tx) * d00 + tx * d10) + ty * ((1.f - tx) * d01 + tx * d11);
}

Eigen::Vector2f LocalCostmap::signedGradient(float x, float y) const {
  const float eps = res_;
  const float gx = (signedDistance(x + eps, y) - signedDistance(x - eps, y)) / (2.0f * eps);
  const float gy = (signedDistance(x, y + eps) - signedDistance(x, y - eps)) / (2.0f * eps);
  return Eigen::Vector2f(gx, gy);
}

float LocalCostmap::sweptSquareClearance(float x, float y, float yaw_base, float spin_sweep_rad) const {
  const float b = 0.5f * cfg_.chassis_width_m;       // 0.297 m
  const float R_circ = b * 1.41421356f;              // 0.420 m
  if (spin_sweep_rad >= 1.45f) {
    // Free spinning: exact circumscribed circle cover
    return signedDistance(x, y) - R_circ;
  }

  // Flush-edge overlapping disk cover (Fix #06 without artificial flat-face bulge!):
  // 16 perimeter disks of radius r_edge = 0.060m inset at +/- (b - r_edge) = +/- 0.237m
  // (center spacing 0.1185m < 2*r_edge = 0.120m -> ZERO gaps between disks, EXACT 0.594m flat width!)
  // plus 4 interior disks (r_in = 0.15m) so interior pillars are also caught.
  const float r_edge_base = 0.060f;
  const float inset = std::max(0.05f, b - r_edge_base);
  const float extra_spin = (R_circ - b) * std::clamp(spin_sweep_rad / 1.45f, 0.0f, 1.0f);
  const float r_edge = r_edge_base + extra_spin;

  const float c = std::cos(yaw_base);
  const float sn = std::sin(yaw_base);

  auto evalDisk = [&](float lx, float ly, float r) -> float {
    const float wx = x + c * lx - sn * ly;
    const float wy = y + sn * lx + c * ly;
    return signedDistance(wx, wy) - r;
  };

  float min_clear = 1e6f;
  // 4 edges, 5 overlapping disks per edge (16 unique perimeter disks)
  const float u[5] = {-inset, -0.5f * inset, 0.0f, 0.5f * inset, inset};
  for (int i = 0; i < 5; ++i) {
    min_clear = std::min(min_clear, evalDisk( inset, u[i], r_edge));
    min_clear = std::min(min_clear, evalDisk(-inset, u[i], r_edge));
  }
  for (int i = 1; i < 4; ++i) {
    min_clear = std::min(min_clear, evalDisk(u[i],  inset, r_edge));
    min_clear = std::min(min_clear, evalDisk(u[i], -inset, r_edge));
  }
  // 4 interior disks (covering core of chassis)
  const float hi = 0.5f * inset;
  const float r_in = std::min(b - hi, 0.145f) + extra_spin;
  min_clear = std::min(min_clear, evalDisk( hi,  hi, r_in));
  min_clear = std::min(min_clear, evalDisk( hi, -hi, r_in));
  min_clear = std::min(min_clear, evalDisk(-hi,  hi, r_in));
  min_clear = std::min(min_clear, evalDisk(-hi, -hi, r_in));
  return min_clear;
}

bool LocalCostmap::isCellOccupied(int col, int row, bool ignore_dynamic) const {
  if (col < 0 || col >= width_ || row < 0 || row >= height_) return false;
  const size_t idx = static_cast<size_t>(row) * width_ + col;
  return ignore_dynamic ? (static_occ_[idx] != 0) : (fused_occ_[idx] != 0);
}

bool LocalCostmap::isCellDynamicOccupied(int col, int row) const {
  if (col < 0 || col >= width_ || row < 0 || row >= height_) return false;
  return dyn_occ_[static_cast<size_t>(row) * width_ + col] != 0;
}

bool LocalCostmap::isCellTunnel(int col, int row) const {
  if (col < 0 || col >= width_ || row < 0 || row >= height_) return false;
  return tunnel_mask_[static_cast<size_t>(row) * width_ + col] != 0;
}

bool LocalCostmap::isCellSoftNoGo(int col, int row) const {
  if (col < 0 || col >= width_ || row < 0 || row >= height_) return false;
  return soft_nogo_[static_cast<size_t>(row) * width_ + col] != 0;
}

bool LocalCostmap::setTacticalCircle(const std::string& name, const Eigen::Vector2f& center_world,
                                     float radius_m, double now_s, double ttl_s, float soft_cost) {
  return tactical_mask_.setCircleLayer(name, center_world, radius_m, now_s, ttl_s, soft_cost);
}

bool LocalCostmap::setTacticalPolygon(const std::string& name, const std::vector<Eigen::Vector2f>& poly_world,
                                      double now_s, double ttl_s, float soft_cost) {
  return tactical_mask_.setPolygonLayer(name, poly_world, now_s, ttl_s, soft_cost);
}

bool LocalCostmap::clearTacticalZone(const std::string& name) {
  return tactical_mask_.clearLayer(name);
}

void LocalCostmap::clearAllTacticalZones() {
  tactical_mask_.clearAll();
}

float LocalCostmap::cellTraversalCost(int col, int row, bool ignore_dynamic) const {
  if (col < 0 || col >= width_ || row < 0 || row >= height_) return cfg_.unknown_cell_cost;
  const size_t idx = static_cast<size_t>(row) * width_ + col;
  float cost = 1.0f;
  if (unknown_mask_[idx]) cost += cfg_.unknown_cell_cost;
  if (soft_nogo_[idx]) cost += cfg_.no_go_soft_cost;
  cost += tactical_mask_.cellSoftCost(col, row);

  const float d = ignore_dynamic ? static_signed_esdf_[idx] : signed_esdf_[idx];
  const float half_w = 0.5f * cfg_.chassis_width_m;
  const float r_circ = 0.5f * std::sqrt(2.0f) * cfg_.chassis_width_m;  // 0.420m spinning circle in FREE_CRUISE
  if (!ignore_dynamic && dyn_occ_[idx]) {
    // In no-prior emergency mode, LiDAR front-surface cells ARE solid walls (1-2 cells thin):
    // give wall-grade soft penalty (>= 650) so A* always routes around long walls instead of punching through!
    const float dyn_pen = last_use_prior_
                              ? std::max(cfg_.dynamic_block_cost, 320.0f)
                              : std::max(cfg_.dynamic_block_cost, 650.0f);
    cost += dyn_pen + std::max(0.0f, -d) * 300.0f;
  }
  if (static_occ_[idx]) {
    // High soft cost (not infinity!) so A* never punches through thin walls/rims, yet NEVER aborts if start is inside!
    cost += 5000.0f + std::max(0.0f, -d) * 4000.0f;
  } else if (d < half_w + 0.04f) {
    // Tighter than aligned chassis half-width (e.g. near wall or narrow slot): heavy penalty unless needed
    cost += (tunnel_mask_[idx] ? 35.0f : 120.0f) * (half_w + 0.04f - d) / std::max(0.05f, half_w);
  } else if (!tunnel_mask_[idx] && d < r_circ + 0.06f) {
    // Non-tunnel FREE_CRUISE spin-envelope alignment: steer A* away from <0.96m gaps that spinning MPPI rejects!
    const float t = (r_circ + 0.06f - d) / std::max(0.05f, r_circ + 0.06f - half_w);
    cost += 45.0f * t * t;
  } else if (d < cfg_.inflation_radius_m) {
    const float t = (cfg_.inflation_radius_m - d) / std::max(0.05f, cfg_.inflation_radius_m - half_w);
    // Keep gentle centering inside narrow 0.80m tunnels without adding ~7m fake detour length!
    cost += (tunnel_mask_[idx] ? 1.5f : 6.0f) * t * t;
  }
  return cost;
}

}  // namespace sentry_nav_core
