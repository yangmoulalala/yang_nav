#include "sentry_nav_core/local_costmap.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <utility>

namespace sentry_nav_core {

namespace {

constexpr float kEdtInf = 1e9f;
constexpr float kOdomGridSpanM = 16.0f;
constexpr float kDynamicInsertRadiusM = 6.0f;
constexpr double kOdomTimeRebaseSpanS = 1800.0;

// Fixed-point Q8 Log-Odds parameters (1.0 == 256)
constexpr int16_t kLogOddsMinQ = -1024;             // -4.0
constexpr int16_t kLogOddsMaxQ = 2048;              // +8.0
constexpr int16_t kLogOddsOccThreshQ = 666;         // +2.60
constexpr int16_t kLogOddsSingleHitQ = 384;         // +1.50
constexpr int16_t kLogOddsExtraHitQ = 282;          // +1.10 (count>=2 -> >=2.60; count>=3 -> +3.70)
constexpr int16_t kLogOddsDensePatchBonusQ = 307;   // +1.20 (solid patch with >=3 8-neighbors hit)
constexpr int16_t kLogOddsRayClearQ = 640;          // -2.50 per 3D penetrating ray
constexpr int16_t kLogOddsFloorSingleQ = -102;      // -0.40 floor lift for 1-hit (2-frame confirm, 1-frame speck immune)

inline int wrapMod(int a, int n) {
  const int m = a % n;
  return (m < 0) ? (m + n) : m;
}

inline int fastFloor(float x) {
  const int i = static_cast<int>(x);
  return i - (x < static_cast<float>(i) ? 1 : 0);
}

// Fast 0.00015-rad accurate atan2 approximation for angular ray binning (zero libm call)
inline float fastAtan2(float y, float x) {
  const float ax = std::abs(x);
  const float ay = std::abs(y);
  const float mn = std::min(ax, ay);
  const float mx = std::max(ax, ay);
  if (mx < 1e-12f) return 0.0f;
  const float a = mn / mx;
  const float s = a * a;
  float r = ((-0.0464964749f * s + 0.15931422f) * s - 0.327622764f) * s * a + a;
  if (ay > ax) r = 1.57079637f - r;
  if (x < 0.0f) r = 3.14159274f - r;
  if (y < 0.0f) r = -r;
  return r;
}

inline int16_t clampMetersToMm(float m) {
  if (!std::isfinite(m)) return 32000;
  const float mm = std::round(m * 1000.0f);
  return static_cast<int16_t>(std::clamp(mm, -32000.0f, 32000.0f));
}

// Exact 1D Felzenszwalb & Huttenlocher O(n) squared EDT using precomputed inv_2d LUT (zero division!).
// Skips kEdtInf entries directly since infinite-height parabolas never enter the lower envelope.
void edt1dLut(const float* f, float* d, int n, const float* inv_2d, std::vector<int>& v, std::vector<float>& z) {
  int first = 0;
  while (first < n && f[first] >= kEdtInf) ++first;
  if (first >= n) {
    std::fill(d, d + n, kEdtInf);
    return;
  }
  int k = 0;
  v[0] = first;
  z[0] = -1e20f;
  z[1] = 1e20f;
  for (int q = first + 1; q < n; ++q) {
    if (f[q] >= kEdtInf) continue;
    const float fq = f[q] + static_cast<float>(q * q);
    int vk = v[k];
    float s = (fq - (f[vk] + static_cast<float>(vk * vk))) * inv_2d[q - vk];
    while (s <= z[k]) {
      --k;
      vk = v[k];
      s = (fq - (f[vk] + static_cast<float>(vk * vk))) * inv_2d[q - vk];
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

// Cache-friendly binary linear Pass 1 + 16-row tiled transpose + LUT Pass 2 2D EDT on ROI [c0..c1] x [r0..r1].
// Pass 1 uses exact O(n) forward/backward integer scan (zero float division!), Pass 2 skips all-zero columns!
void edt2dRoiTransposed(const uint8_t* mask,
                        int full_w,
                        int c0,
                        int c1,
                        int r0,
                        int r1,
                        uint8_t target_val,
                        float res,
                        std::vector<float>& out_dist,
                        std::vector<float>& tmp_t,
                        std::vector<float>& strip,
                        std::vector<float>& inv_2d,
                        std::vector<float>& z,
                        std::vector<int>& v,
                        std::vector<int>& line_d) {
  const int rw = c1 - c0 + 1;
  const int rh = r1 - r0 + 1;
  if (rw <= 0 || rh <= 0) {
    out_dist.clear();
    return;
  }
  const size_t rn = static_cast<size_t>(rw) * static_cast<size_t>(rh);
  out_dist.resize(rn);
  tmp_t.resize(rn);

  const int max_dim = std::max(rw, rh);
  z.resize(static_cast<size_t>(max_dim + 1));
  v.resize(static_cast<size_t>(max_dim));
  line_d.resize(static_cast<size_t>(rw));
  if (static_cast<int>(inv_2d.size()) <= max_dim) {
    const int old_sz = static_cast<int>(inv_2d.size());
    inv_2d.resize(static_cast<size_t>(max_dim + 1), 0.0f);
    for (int k = std::max(1, old_sz); k <= max_dim; ++k) {
      inv_2d[static_cast<size_t>(k)] = 0.5f / static_cast<float>(k);
    }
  }

  constexpr int kTile = 16;
  constexpr int kBigInt = 1000000;
  strip.resize(static_cast<size_t>(kTile) * static_cast<size_t>(max_dim));

  // Pass 1: Exact 1D binary linear forward/backward scan along X -> tiled transpose into tmp_t[x * rh + y]
  bool any_target_in_roi = false;
  bool all_target_in_roi = true;
  for (int y0 = 0; y0 < rh; y0 += kTile) {
    const int y_end = std::min(rh, y0 + kTile);
    const int y_cnt = y_end - y0;
    for (int dy = 0; dy < y_cnt; ++dy) {
      const int y = y0 + dy;
      const uint8_t* row_ptr = mask + static_cast<size_t>(r0 + y) * static_cast<size_t>(full_w) + c0;
      bool row_has_target = false;
      bool row_all_target = true;
      int d_cur = kBigInt;
      for (int x = 0; x < rw; ++x) {
        if (row_ptr[x] == target_val) {
          d_cur = 0;
          row_has_target = true;
        } else {
          ++d_cur;
          row_all_target = false;
        }
        line_d[static_cast<size_t>(x)] = d_cur;
      }
      float* strip_row = strip.data() + static_cast<size_t>(dy) * static_cast<size_t>(rw);
      if (!row_has_target) {
        all_target_in_roi = false;
        std::fill(strip_row, strip_row + rw, kEdtInf);
      } else if (row_all_target) {
        any_target_in_roi = true;
        std::fill(strip_row, strip_row + rw, 0.0f);
      } else {
        any_target_in_roi = true;
        all_target_in_roi = false;
        d_cur = kBigInt;
        for (int x = rw - 1; x >= 0; --x) {
          if (row_ptr[x] == target_val) {
            d_cur = 0;
          } else {
            ++d_cur;
          }
          const int best = std::min(line_d[static_cast<size_t>(x)], d_cur);
          strip_row[x] = static_cast<float>(best * best);
        }
      }
    }
    for (int x = 0; x < rw; ++x) {
      float* dst = tmp_t.data() + static_cast<size_t>(x) * static_cast<size_t>(rh) + y0;
      for (int dy = 0; dy < y_cnt; ++dy) {
        dst[dy] = strip[static_cast<size_t>(dy) * static_cast<size_t>(rw) + static_cast<size_t>(x)];
      }
    }
  }

  if (!any_target_in_roi) {
    const float fallback = std::max(10.0f, static_cast<float>(rw + rh) * res);
    std::fill(out_dist.begin(), out_dist.end(), fallback);
    return;
  }
  if (all_target_in_roi) {
    std::fill(out_dist.begin(), out_dist.end(), 0.0f);
    return;
  }

  // Pass 2: Contiguous 1D LUT-EDT along Y in tmp_t (skipping all-zero columns!) -> tiled transpose into out_dist
  for (int x0 = 0; x0 < rw; x0 += kTile) {
    const int x_end = std::min(rw, x0 + kTile);
    const int x_cnt = x_end - x0;
    for (int dx = 0; dx < x_cnt; ++dx) {
      const int x = x0 + dx;
      const float* col_ptr = tmp_t.data() + static_cast<size_t>(x) * static_cast<size_t>(rh);
      float* dst_col = strip.data() + static_cast<size_t>(dx) * static_cast<size_t>(rh);
      bool col_all_zero = true;
      for (int y = 0; y < rh; ++y) {
        if (col_ptr[y] > 0.0f) {
          col_all_zero = false;
          break;
        }
      }
      if (col_all_zero) {
        std::fill(dst_col, dst_col + rh, 0.0f);
      } else {
        edt1dLut(col_ptr, dst_col, rh, inv_2d.data(), v, z);
        for (int y = 0; y < rh; ++y) {
          dst_col[y] = (dst_col[y] > 0.0f) ? (std::sqrt(dst_col[y]) * res) : 0.0f;
        }
      }
    }
    for (int y = 0; y < rh; ++y) {
      float* out_row = out_dist.data() + static_cast<size_t>(y) * static_cast<size_t>(rw) + x0;
      for (int dx = 0; dx < x_cnt; ++dx) {
        out_row[dx] = strip[static_cast<size_t>(dx) * static_cast<size_t>(rh) + static_cast<size_t>(y)];
      }
    }
  }
}

}  // namespace

LocalCostmap::LocalCostmap()
    : static_cache_(std::make_shared<StaticLayerCache>()),
      tactical_mask_(std::make_shared<TacticalBitMask>()) {}

TacticalBitMask& LocalCostmap::mutableTacticalMask() {
  if (!tactical_mask_) {
    tactical_mask_ = std::make_shared<TacticalBitMask>();
  } else if (tactical_mask_.use_count() > 1) {
    tactical_mask_ = std::make_shared<TacticalBitMask>(*tactical_mask_);
  }
  return *tactical_mask_;
}

void LocalCostmap::initOdomRing() {
  odom_dim_ = std::max(64, static_cast<int>(std::ceil(kOdomGridSpanM / res_)));
  if ((odom_dim_ & 1) != 0) ++odom_dim_;
  const size_t rn = static_cast<size_t>(odom_dim_) * static_cast<size_t>(odom_dim_);
  odom_ring_.assign(rn, OdomDynCell{});
  hit_stamp_.assign(rn, 0);
  hit_count_.assign(rn, 0);
  hit_z_mm_.assign(rn, 0);
  cur_hit_stamp_ = 0;
  odom_ix0_ = 0;
  odom_iy0_ = 0;
  odom_rx0_ = 0;
  odom_ry0_ = 0;
  odom_ring_initialized_ = false;
  odom_time_origin_s_ = 0.0;
  has_odom_time_origin_ = false;
}

void LocalCostmap::clearOdomRing() {
  std::fill(odom_ring_.begin(), odom_ring_.end(), OdomDynCell{});
  odom_ring_initialized_ = false;
  has_any_active_odom_cell_ = false;
}

void LocalCostmap::slideOdomRingTo(float robot_odom_x, float robot_odom_y) {
  if (odom_dim_ <= 0 || odom_ring_.empty() || !std::isfinite(robot_odom_x) || !std::isfinite(robot_odom_y)) {
    return;
  }
  const float fx = std::floor(robot_odom_x / res_);
  const float fy = std::floor(robot_odom_y / res_);
  if (!std::isfinite(fx) || !std::isfinite(fy) || std::abs(fx) > 1e7f || std::abs(fy) > 1e7f) {
    return;
  }
  const int target_ix0 = static_cast<int>(fx) - odom_dim_ / 2;
  const int target_iy0 = static_cast<int>(fy) - odom_dim_ / 2;

  if (!odom_ring_initialized_) {
    std::fill(odom_ring_.begin(), odom_ring_.end(), OdomDynCell{});
    odom_ix0_ = target_ix0;
    odom_iy0_ = target_iy0;
    odom_rx0_ = wrapMod(odom_ix0_, odom_dim_);
    odom_ry0_ = wrapMod(odom_iy0_, odom_dim_);
    odom_ring_initialized_ = true;
    return;
  }

  const int dx = target_ix0 - odom_ix0_;
  const int dy = target_iy0 - odom_iy0_;
  if (dx == 0 && dy == 0) return;

  if (std::abs(dx) >= odom_dim_ || std::abs(dy) >= odom_dim_) {
    std::fill(odom_ring_.begin(), odom_ring_.end(), OdomDynCell{});
    odom_ix0_ = target_ix0;
    odom_iy0_ = target_iy0;
    odom_rx0_ = wrapMod(odom_ix0_, odom_dim_);
    odom_ry0_ = wrapMod(odom_iy0_, odom_dim_);
    return;
  }

  // Zero newly exposed columns
  if (dx > 0) {
    for (int gx = odom_ix0_ + odom_dim_; gx < target_ix0 + odom_dim_; ++gx) {
      const int rx = wrapMod(gx, odom_dim_);
      for (int ry = 0; ry < odom_dim_; ++ry) {
        odom_ring_[static_cast<size_t>(ry) * static_cast<size_t>(odom_dim_) + static_cast<size_t>(rx)] = OdomDynCell{};
      }
    }
  } else if (dx < 0) {
    for (int gx = target_ix0; gx < odom_ix0_; ++gx) {
      const int rx = wrapMod(gx, odom_dim_);
      for (int ry = 0; ry < odom_dim_; ++ry) {
        odom_ring_[static_cast<size_t>(ry) * static_cast<size_t>(odom_dim_) + static_cast<size_t>(rx)] = OdomDynCell{};
      }
    }
  }

  // Zero newly exposed rows (contiguous fill)
  if (dy > 0) {
    for (int gy = odom_iy0_ + odom_dim_; gy < target_iy0 + odom_dim_; ++gy) {
      const int ry = wrapMod(gy, odom_dim_);
      auto row_begin = odom_ring_.begin() + static_cast<std::ptrdiff_t>(ry) * odom_dim_;
      std::fill(row_begin, row_begin + odom_dim_, OdomDynCell{});
    }
  } else if (dy < 0) {
    for (int gy = target_iy0; gy < odom_iy0_; ++gy) {
      const int ry = wrapMod(gy, odom_dim_);
      auto row_begin = odom_ring_.begin() + static_cast<std::ptrdiff_t>(ry) * odom_dim_;
      std::fill(row_begin, row_begin + odom_dim_, OdomDynCell{});
    }
  }

  odom_ix0_ = target_ix0;
  odom_iy0_ = target_iy0;
  odom_rx0_ = wrapMod(odom_ix0_, odom_dim_);
  odom_ry0_ = wrapMod(odom_iy0_, odom_dim_);
}

void LocalCostmap::rebaseOdomTimeIfNeeded(double now_s) {
  if (!has_odom_time_origin_) {
    odom_time_origin_s_ = now_s;
    has_odom_time_origin_ = true;
    return;
  }
  const double elapsed = now_s - odom_time_origin_s_;
  if (elapsed > kOdomTimeRebaseSpanS) {
    const float shift = static_cast<float>(elapsed);
    for (auto& cell : odom_ring_) {
      if (cell.last_hit_rel_s > -5e5f) {
        cell.last_hit_rel_s = std::max(-1e6f, cell.last_hit_rel_s - shift);
      }
      if (cell.last_clear_rel_s > -5e5f) {
        cell.last_clear_rel_s = std::max(-1e6f, cell.last_clear_rel_s - shift);
      }
    }
    odom_time_origin_s_ = now_s;
  }
}

bool LocalCostmap::odomGlobalToSlot(int gx, int gy, size_t& slot) const {
  if (!odom_ring_initialized_ || odom_dim_ <= 0) return false;
  const int lx = gx - odom_ix0_;
  const int ly = gy - odom_iy0_;
  if (static_cast<unsigned>(lx) >= static_cast<unsigned>(odom_dim_) ||
      static_cast<unsigned>(ly) >= static_cast<unsigned>(odom_dim_)) {
    return false;
  }
  int rx = lx + odom_rx0_;
  if (rx >= odom_dim_) rx -= odom_dim_;
  int ry = ly + odom_ry0_;
  if (ry >= odom_dim_) ry -= odom_dim_;
  slot = static_cast<size_t>(ry) * static_cast<size_t>(odom_dim_) + static_cast<size_t>(rx);
  return true;
}

bool LocalCostmap::odomWorldToSlot(float ox, float oy, int& gx, int& gy, size_t& slot) const {
  if (!odom_ring_initialized_ || !std::isfinite(ox) || !std::isfinite(oy)) return false;
  const float inv_res = 1.0f / res_;
  const float fx = ox * inv_res;
  const float fy = oy * inv_res;
  if (std::abs(fx) > 1e7f || std::abs(fy) > 1e7f) return false;
  gx = fastFloor(fx);
  gy = fastFloor(fy);
  return odomGlobalToSlot(gx, gy, slot);
}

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

  auto empty_static = std::make_shared<StaticLayerCache>();
  empty_static->width = width_;
  empty_static->height = height_;
  empty_static->res = res_;
  empty_static->origin_x = origin_x_;
  empty_static->origin_y = origin_y_;
  empty_static->arena_xmin = arena_xmin_;
  empty_static->arena_xmax = arena_xmax_;
  empty_static->arena_ymin = arena_ymin_;
  empty_static->arena_ymax = arena_ymax_;
  empty_static->use_prior = false;
  empty_static->has_hard_safety = false;
  empty_static->static_base_occ.assign(n, 0);
  empty_static->hard_safety_occ.assign(n, 0);
  empty_static->tunnel_override_allowed.assign(n, 0);
  empty_static->physical_prior_erasable.assign(n, 0);
  empty_static->soft_nogo.assign(n, 0);
  empty_static->unknown_mask.assign(n, 0);
  empty_static->tunnel_mask.assign(n, 0);
  empty_static->tunnel_body_mask.assign(n, 0);
  empty_static->tunnel_duck_mask.assign(n, 0);
  empty_static->aligned_corridor_mask.assign(n, 0);
  empty_static->terrain_passable.assign(n, 1);
  empty_static->passable_ground_z.assign(n, 0.0f);
  empty_static->prior_obs_top_z.assign(n, std::numeric_limits<float>::quiet_NaN());
  empty_static->static_signed_esdf.assign(n, 10.0f);
  empty_static->hard_safety_esdf.assign(n, 10.0f);
  static_cache_ = std::move(empty_static);

  prior_clear_state_.assign(n, PriorClearState{});
  confirmed_prior_cleared_.assign(n, 0);
  prev_confirmed_prior_cleared_.assign(n, 0);
  active_prior_clear_cells_.clear();
  planning_static_occ_.clear();
  planning_static_esdf_.clear();
  planning_static_esdf_initialized_ = false;
  has_confirmed_prior_clear_ = false;
  prev_plan_clear_c0_ = 1;
  prev_plan_clear_c1_ = 0;
  prev_plan_clear_r0_ = 1;
  prev_plan_clear_r1_ = 0;

  static_occ_.assign(n, 0);
  raw_dyn_occ_.assign(n, 0);
  dyn_occ_.assign(n, 0);
  tunnel_dyn_pinch_.assign(n, 0);
  fused_occ_.assign(n, 0);
  signed_esdf_.assign(n, 10.0f);
  planning_esdf_.clear();
  use_separate_planning_esdf_ = false;
  has_any_dyn_ = false;
  has_tunnel_dyn_pinch_ = false;
  has_hard_safety_ = false;
  prev_occ_dirty_c0_ = 1;
  prev_occ_dirty_c1_ = 0;
  prev_occ_dirty_r0_ = 1;
  prev_occ_dirty_r1_ = 0;
  prev_esdf_dirty_c0_ = 1;
  prev_esdf_dirty_c1_ = 0;
  prev_esdf_dirty_r0_ = 1;
  prev_esdf_dirty_r1_ = 0;
  prev_plan_esdf_dirty_c0_ = 1;
  prev_plan_esdf_dirty_c1_ = 0;
  prev_plan_esdf_dirty_r0_ = 1;
  prev_plan_esdf_dirty_r1_ = 0;
  any_local_static_erased_ = false;
  last_corridor_override_active_ = false;
  next_expiry_s_ = 1e18;
  esdf_cache_valid_ = false;
  last_edt_skipped_ = false;

  const int max_dim = std::max(width_, height_);
  edt_inv_2d_.resize(static_cast<size_t>(max_dim + 1), 0.0f);
  for (int k = 1; k <= max_dim; ++k) {
    edt_inv_2d_[static_cast<size_t>(k)] = 0.5f / static_cast<float>(k);
  }
  edt_z_.resize(static_cast<size_t>(max_dim + 1));
  edt_v_.resize(static_cast<size_t>(max_dim));
  edt_line_d_.resize(static_cast<size_t>(max_dim));
  mutableTacticalMask().configure(width_, height_, res_, origin_x_, origin_y_);
  ++map_version_;
}

void LocalCostmap::configure(const CostmapConfig& cfg) {
  cfg_ = cfg;
  res_ = std::max(0.02f, cfg_.grid_resolution_m);
  resizeMapGrid(0.0f, cfg_.arena_length_m, 0.0f, cfg_.arena_width_m);
  static_cache_valid_ = false;
  cached_terrain_ptr_ = nullptr;
  cached_terrain_w_ = -1;
  cached_terrain_h_ = -1;
  cached_tunnel_trigger_margin_ = -1.0f;
  cached_tunnel_duck_margin_ = -1.0f;
  last_use_prior_ = true;
  moving_tracks_.clear();
  moving_obstacles_.clear();
  last_track_s_ = -1.0;
  last_update_s_ = -1e9;
  has_last_T_map_odom_ = false;
  last_T_map_odom_ = Eigen::Isometry3d::Identity();
  has_last_odom_epoch_ = false;
  last_odom_epoch_ = 0;
  has_last_map_epoch_ = false;
  last_map_epoch_ = 0;
  has_dz_frame_ = false;
  dz_frame_ = 0.0f;

  initOdomRing();
}

void LocalCostmap::setObsZMax(float z_max_m) {
  if (!std::isfinite(z_max_m)) return;
  const float clamped = std::clamp(z_max_m, cfg_.obs_z_min_m + 0.02f, 3.0f);
  cfg_.normal_obs_z_max_m = clamped;
  esdf_cache_valid_ = false;
}

void LocalCostmap::setDuckObsZMax(float z_max_m) {
  if (!std::isfinite(z_max_m)) return;
  const float clamped = std::clamp(z_max_m, cfg_.obs_z_min_m + 0.02f, 3.0f);
  cfg_.duck_obs_z_max_m = clamped;
  esdf_cache_valid_ = false;
}

void LocalCostmap::setAllowFreePriorRayClear(bool enabled) {
  if (cfg_.allow_free_prior_ray_clear == enabled) return;
  cfg_.allow_free_prior_ray_clear = enabled;
  if (!enabled) {
    std::fill(prior_clear_state_.begin(), prior_clear_state_.end(), PriorClearState{});
    std::fill(confirmed_prior_cleared_.begin(), confirmed_prior_cleared_.end(), 0);
    std::fill(prev_confirmed_prior_cleared_.begin(), prev_confirmed_prior_cleared_.end(), 0);
    active_prior_clear_cells_.clear();
    planning_static_esdf_initialized_ = false;
    has_confirmed_prior_clear_ = false;
    prev_plan_clear_c0_ = 1;
    prev_plan_clear_c1_ = 0;
    prev_plan_clear_r0_ = 1;
    prev_plan_clear_r1_ = 0;
    esdf_cache_valid_ = false;
  }
}

void LocalCostmap::computeSingleEdtRoi(const uint8_t* occ,
                                       int c0,
                                       int c1,
                                       int r0,
                                       int r1,
                                       uint8_t target_val,
                                       std::vector<float>& out_dist) {
  if (cfg_.reuse_edt_buffers) {
    edt2dRoiTransposed(occ, width_, c0, c1, r0, r1, target_val, res_,
                       out_dist, edt_tmp_, edt_strip_, edt_inv_2d_, edt_z_, edt_v_, edt_line_d_);
  } else {
    std::vector<float> tmp_t, strip, inv_2d, z;
    std::vector<int> v, line_d;
    edt2dRoiTransposed(occ, width_, c0, c1, r0, r1, target_val, res_,
                       out_dist, tmp_t, strip, inv_2d, z, v, line_d);
  }
}

void LocalCostmap::computeDualSignedEdtRoi(const uint8_t* occ,
                                           int c0,
                                           int c1,
                                           int r0,
                                           int r1,
                                           std::vector<float>& out_d_out,
                                           std::vector<float>& out_d_in) {
  computeSingleEdtRoi(occ, c0, c1, r0, r1, 1, out_d_out);
  computeSingleEdtRoi(occ, c0, c1, r0, r1, 0, out_d_in);
}

void LocalCostmap::computeDualSignedEdtFull(const std::vector<uint8_t>& occ,
                                            std::vector<float>& out_signed) {
  const size_t n = occ.size();
  out_signed.resize(n);
  if (width_ <= 0 || height_ <= 0 || n != static_cast<size_t>(width_) * static_cast<size_t>(height_)) return;
  if (cfg_.reuse_edt_buffers) {
    computeDualSignedEdtRoi(occ.data(), 0, width_ - 1, 0, height_ - 1, edt_d_out_, edt_d_in_);
    for (size_t i = 0; i < n; ++i) {
      out_signed[i] = (occ[i] != 0) ? -(edt_d_in_[i] - 0.5f * res_) : (edt_d_out_[i] - 0.5f * res_);
    }
  } else {
    std::vector<float> d_out, d_in;
    computeDualSignedEdtRoi(occ.data(), 0, width_ - 1, 0, height_ - 1, d_out, d_in);
    for (size_t i = 0; i < n; ++i) {
      out_signed[i] = (occ[i] != 0) ? -(d_in[i] - 0.5f * res_) : (d_out[i] - 0.5f * res_);
    }
  }
}

bool LocalCostmap::rebuildStaticCacheIfNeeded(const TerrainGrid* prior_terrain, bool use_prior) {
  const bool active = (use_prior && prior_terrain && !prior_terrain->empty());
  const int tw = active ? prior_terrain->width() : 0;
  const int th = active ? prior_terrain->height() : 0;
  const float tox = active ? prior_terrain->originX() : 0.0f;
  const float toy = active ? prior_terrain->originY() : 0.0f;
  const float tres = active ? prior_terrain->resolution() : 0.0f;
  const float ttrig_m = active ? prior_terrain->tunnelTriggerMargin() : -1.0f;
  const float tduck_m = active ? prior_terrain->tunnelDuckMargin() : -1.0f;
  if (static_cache_valid_ && cached_use_prior_ == active &&
      cached_terrain_ptr_ == prior_terrain && cached_terrain_w_ == tw && cached_terrain_h_ == th &&
      std::abs(cached_terrain_ox_ - tox) < 1e-4f && std::abs(cached_terrain_oy_ - toy) < 1e-4f &&
      std::abs(cached_terrain_res_ - tres) < 1e-5f &&
      std::abs(cached_tunnel_trigger_margin_ - ttrig_m) < 1e-4f &&
      std::abs(cached_tunnel_duck_margin_ - tduck_m) < 1e-4f) {
    return false;
  }
  cached_use_prior_ = active;
  cached_terrain_ptr_ = prior_terrain;
  cached_terrain_w_ = tw;
  cached_terrain_h_ = th;
  cached_terrain_ox_ = tox;
  cached_terrain_oy_ = toy;
  cached_terrain_res_ = tres;
  cached_tunnel_trigger_margin_ = ttrig_m;
  cached_tunnel_duck_margin_ = tduck_m;
  static_cache_valid_ = true;
  has_dz_frame_ = false;
  dz_frame_ = 0.0f;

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

  const size_t n = static_cast<size_t>(width_) * static_cast<size_t>(height_);
  auto cache = std::make_shared<StaticLayerCache>();
  cache->width = width_;
  cache->height = height_;
  cache->res = res_;
  cache->origin_x = origin_x_;
  cache->origin_y = origin_y_;
  cache->arena_xmin = arena_xmin_;
  cache->arena_xmax = arena_xmax_;
  cache->arena_ymin = arena_ymin_;
  cache->arena_ymax = arena_ymax_;
  cache->use_prior = active;
  cache->has_hard_safety = false;

  cache->static_base_occ.assign(n, 0);
  cache->hard_safety_occ.assign(n, 0);
  cache->tunnel_override_allowed.assign(n, 0);
  cache->physical_prior_erasable.assign(n, 0);
  cache->soft_nogo.assign(n, 0);
  cache->unknown_mask.assign(n, 0);
  cache->tunnel_mask.assign(n, 0);
  cache->tunnel_body_mask.assign(n, 0);
  cache->tunnel_duck_mask.assign(n, 0);
  cache->aligned_corridor_mask.assign(n, 0);
  cache->terrain_passable.assign(n, 0);
  cache->passable_ground_z.assign(n, std::numeric_limits<float>::quiet_NaN());
  cache->prior_obs_top_z.assign(n, std::numeric_limits<float>::quiet_NaN());

  const float r_circ_cfg = 0.5f * std::sqrt(2.0f) * cfg_.chassis_width_m;
  const float narrow_half_m = r_circ_cfg + 0.06f + 0.12f;
  const float narrow_max_w_m = 2.0f * narrow_half_m;
  static constexpr float kUnitAxis4[4][2] = {
      {1.0f, 0.0f}, {0.0f, 1.0f}, {0.70710678f, 0.70710678f}, {0.70710678f, -0.70710678f}};
  auto isPriorTwoSidedNarrow = [&](float wx, float wy) -> bool {
    const float step_m = res_;
    const int max_steps = std::max(1, static_cast<int>(std::floor(narrow_max_w_m / step_m)) + 1);
    for (const auto& ax : kUnitAxis4) {
      int pos_s = 0;
      bool hit_pos = false;
      for (int s = 1; s <= max_steps; ++s) {
        const TerrainLabel tl = prior_terrain->labelAt(wx + ax[0] * (s * step_m), wy + ax[1] * (s * step_m));
        if (tl == TERRAIN_OBSTACLE || tl == TERRAIN_HARD_FORBIDDEN) {
          pos_s = s;
          hit_pos = true;
          break;
        }
        if (tl == TERRAIN_UNKNOWN) break;
      }
      if (!hit_pos) continue;
      const int rem_s = max_steps - pos_s;
      if (rem_s < 1) continue;
      for (int s = 1; s <= rem_s; ++s) {
        const TerrainLabel tl = prior_terrain->labelAt(wx - ax[0] * (s * step_m), wy - ax[1] * (s * step_m));
        if (tl == TERRAIN_OBSTACLE || tl == TERRAIN_HARD_FORBIDDEN) {
          const float span = static_cast<float>(pos_s + s - 1) * step_m;
          if (span <= narrow_max_w_m + 1e-4f) return true;
          break;
        }
        if (tl == TERRAIN_UNKNOWN) break;
      }
    }
    return false;
  };

  for (int r = 0; r < height_; ++r) {
    const float wy = origin_y_ + (r + 0.5f) * res_;
    for (int c = 0; c < width_; ++c) {
      const float wx = origin_x_ + (c + 0.5f) * res_;
      const size_t idx = static_cast<size_t>(r) * static_cast<size_t>(width_) + static_cast<size_t>(c);
      uint8_t s_occ = 0;
      uint8_t h_occ = 0;
      uint8_t nogo = 0;
      uint8_t unk = 0;
      float obs_top_z = std::numeric_limits<float>::quiet_NaN();
      const bool outside_arena = (wx < arena_xmin_ || wx > arena_xmax_ ||
                                  wy < arena_ymin_ || wy > arena_ymax_);
      if (active) {
        if (outside_arena) {
          s_occ = 1;
          h_occ = 1;
        } else {
          TerrainLabel lab = prior_terrain->labelAt(wx, wy);
          if (lab == TERRAIN_OBSTACLE) {
            obs_top_z = prior_terrain->groundZAt(wx, wy, std::numeric_limits<float>::quiet_NaN());
          }
          if (lab != TERRAIN_HARD_FORBIDDEN && prior_terrain->resolution() < res_ * 0.8f) {
            const float q = 0.25f * res_;
            int obs_subs = 0;
            int hard_subs = 0;
            const float s_offs[4][2] = {{-q, -q}, {q, -q}, {-q, q}, {q, q}};
            float sub_obs_z = std::numeric_limits<float>::quiet_NaN();
            for (const auto& so : s_offs) {
              const TerrainLabel sl = prior_terrain->labelAt(wx + so[0], wy + so[1]);
              if (sl == TERRAIN_HARD_FORBIDDEN) {
                ++hard_subs;
              } else if (sl == TERRAIN_OBSTACLE) {
                ++obs_subs;
                const float sz = prior_terrain->groundZAt(wx + so[0], wy + so[1],
                                                          std::numeric_limits<float>::quiet_NaN());
                if (std::isfinite(sz)) {
                  sub_obs_z = std::isfinite(sub_obs_z) ? std::max(sub_obs_z, sz) : sz;
                }
              }
            }
            // Keep strict >=1 of 4 sub-cells for TERRAIN_HARD_FORBIDDEN (never weaken hard safety walls/drops!).
            // For ordinary TERRAIN_OBSTACLE on tunnel triggers, slope regions (+0.35m), or passable narrow-corridor
            // interiors, require >=2 of 4 sub-cells (a true wall face, not a 1-subpixel tilted-edge graze) so
            // 0.78-0.85m chutes aren't artificially eroded by 5-10cm!
            if (hard_subs >= 1) {
              lab = TERRAIN_HARD_FORBIDDEN;
            } else if (lab != TERRAIN_OBSTACLE && obs_subs >= 1) {
              bool promote_obs = (obs_subs >= 2);
              if (!promote_obs) {
                const bool in_aligned_zone =
                    prior_terrain->inTunnelTrigger(wx, wy) ||
                    prior_terrain->inSlopeRegion(wx, wy, 0.35f) ||
                    (TerrainGrid::isPassableLabel(lab) && isPriorTwoSidedNarrow(wx, wy));
                promote_obs = !in_aligned_zone;
              }
              if (promote_obs) {
                lab = TERRAIN_OBSTACLE;
                if (std::isfinite(sub_obs_z)) obs_top_z = sub_obs_z;
              }
            } else if (lab == TERRAIN_OBSTACLE && std::isfinite(sub_obs_z)) {
              obs_top_z = std::isfinite(obs_top_z) ? std::max(obs_top_z, sub_obs_z) : sub_obs_z;
            }
          }
          if (lab == TERRAIN_HARD_FORBIDDEN) {
            s_occ = 1;
            h_occ = 1;
          } else if (lab == TERRAIN_OBSTACLE) {
            s_occ = 1;
          } else if (lab == TERRAIN_STEP_HIGH) {
            nogo = 1;
          } else if (lab == TERRAIN_UNKNOWN) {
            unk = 1;
          }
        }
      } else if (outside_arena) {
        unk = 1;
      }
      cache->static_base_occ[idx] = s_occ;
      cache->hard_safety_occ[idx] = h_occ;
      cache->soft_nogo[idx] = nogo;
      cache->unknown_mask[idx] = unk;
      cache->prior_obs_top_z[idx] = obs_top_z;
      if (active) {
        const TerrainLabel raw_lab = prior_terrain->labelAt(wx, wy);
        cache->terrain_passable[idx] = TerrainGrid::isPassableLabel(raw_lab) ? 1 : 0;
        cache->passable_ground_z[idx] =
            prior_terrain->localPassableGroundZ(wx, wy, std::numeric_limits<float>::quiet_NaN());
        cache->tunnel_mask[idx] = prior_terrain->inTunnelTrigger(wx, wy) ? 1 : 0;
        cache->tunnel_body_mask[idx] = (raw_lab == TERRAIN_TUNNEL) ? 1 : 0;
        cache->tunnel_duck_mask[idx] = prior_terrain->inTunnelDuck(wx, wy) ? 1 : 0;
      } else {
        cache->terrain_passable[idx] = 1;
        cache->passable_ground_z[idx] = 0.0f;
      }
    }
  }

  std::fill(prior_clear_state_.begin(), prior_clear_state_.end(), PriorClearState{});
  std::fill(confirmed_prior_cleared_.begin(), confirmed_prior_cleared_.end(), 0);
  std::fill(prev_confirmed_prior_cleared_.begin(), prev_confirmed_prior_cleared_.end(), 0);
  active_prior_clear_cells_.clear();
  planning_static_esdf_initialized_ = false;
  has_confirmed_prior_clear_ = false;
  prev_plan_clear_c0_ = 1;
  prev_plan_clear_c1_ = 0;
  prev_plan_clear_r0_ = 1;
  prev_plan_clear_r1_ = 0;

  if (active) {
    // 1. Flood-fill exterior TERRAIN_UNKNOWN connected to outside_arena / grid border -> hard safety
    {
      std::vector<uint8_t> vis(n, 0);
      std::queue<std::pair<int, int>> q;
      auto seedExterior = [&](int c, int r) {
        const size_t idx = static_cast<size_t>(r) * static_cast<size_t>(width_) + static_cast<size_t>(c);
        if (vis[idx]) return;
        if (cache->hard_safety_occ[idx] || cache->unknown_mask[idx]) {
          vis[idx] = 1;
          q.emplace(c, r);
        }
      };
      for (int r = 0; r < height_; ++r) {
        for (int c = 0; c < width_; ++c) {
          const float wx = origin_x_ + (c + 0.5f) * res_;
          const float wy = origin_y_ + (r + 0.5f) * res_;
          if (wx < arena_xmin_ || wx > arena_xmax_ || wy < arena_ymin_ || wy > arena_ymax_ ||
              r == 0 || r == height_ - 1 || c == 0 || c == width_ - 1) {
            seedExterior(c, r);
          }
        }
      }
      static constexpr int kFillDirs[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
      while (!q.empty()) {
        auto [cc, cr] = q.front();
        q.pop();
        const size_t cidx = static_cast<size_t>(cr) * static_cast<size_t>(width_) + static_cast<size_t>(cc);
        if (cache->unknown_mask[cidx]) {
          cache->unknown_mask[cidx] = 0;
          cache->static_base_occ[cidx] = 1;
          cache->hard_safety_occ[cidx] = 1;
        }
        for (const auto& d : kFillDirs) {
          const int nc = cc + d[0];
          const int nr = cr + d[1];
          if (nc < 0 || nc >= width_ || nr < 0 || nr >= height_) continue;
          const size_t nidx = static_cast<size_t>(nr) * static_cast<size_t>(width_) + static_cast<size_t>(nc);
          if (!vis[nidx] && cache->unknown_mask[nidx]) {
            vis[nidx] = 1;
            q.emplace(nc, nr);
          }
        }
      }
    }

    // 2. Detect sustained unguarded vertical drops (>= 0.16m) strictly between TERRAIN_FLAT regions -> hard safety
    {
      auto isFlatCliffSurface = [&](int c, int r, float& z_out) -> bool {
        if (c < 0 || c >= width_ || r < 0 || r >= height_) return false;
        const size_t idx = static_cast<size_t>(r) * static_cast<size_t>(width_) + static_cast<size_t>(c);
        if (cache->static_base_occ[idx] || cache->unknown_mask[idx] || cache->soft_nogo[idx]) return false;
        const float wx = origin_x_ + (c + 0.5f) * res_;
        const float wy = origin_y_ + (r + 0.5f) * res_;
        if (prior_terrain->labelAt(wx, wy) != TERRAIN_FLAT) return false;
        const float z = prior_terrain->groundZAt(wx, wy, std::numeric_limits<float>::quiet_NaN());
        if (!std::isfinite(z)) return false;
        z_out = z;
        return true;
      };
      static constexpr int kCard[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
      std::vector<size_t> drop_cells;
      for (int r = 1; r + 1 < height_; ++r) {
        for (int c = 1; c + 1 < width_; ++c) {
          float z0 = 0.f;
          if (!isFlatCliffSurface(c, r, z0)) continue;
          for (const auto& d : kCard) {
            float z_back = 0.f, z_n1 = 0.f, z_n2 = 0.f;
            if (!isFlatCliffSurface(c - d[0], r - d[1], z_back)) continue;
            if (!isFlatCliffSurface(c + d[0], r + d[1], z_n1)) continue;
            if (!isFlatCliffSurface(c + 2 * d[0], r + 2 * d[1], z_n2)) continue;
            if (std::abs(z0 - z_back) <= 0.08f && std::abs(z_n1 - z_n2) <= 0.08f &&
                (z0 - z_n1) >= 0.16f) {
              drop_cells.push_back(static_cast<size_t>(r + d[1]) * static_cast<size_t>(width_) +
                                   static_cast<size_t>(c + d[0]));
            }
          }
        }
      }
      for (size_t idx : drop_cells) {
        cache->static_base_occ[idx] = 1;
        cache->hard_safety_occ[idx] = 1;
      }
    }

    // 3. Propagate hard safety from exterior unknown/out-of-arena into attached outer perimeter OBS rim (<=0.80m)
    {
      const int max_rim_steps = std::max(1, static_cast<int>(std::ceil(0.80f / res_)));
      std::vector<int> rim_dist(n, -1);
      std::queue<std::pair<int, int>> q;
      for (int r = 0; r < height_; ++r) {
        for (int c = 0; c < width_; ++c) {
          const size_t idx = static_cast<size_t>(r) * static_cast<size_t>(width_) + static_cast<size_t>(c);
          if (cache->hard_safety_occ[idx]) {
            rim_dist[idx] = 0;
            q.emplace(c, r);
          }
        }
      }
      static constexpr int kRimDirs[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
      while (!q.empty()) {
        auto [cc, cr] = q.front();
        q.pop();
        const int d = rim_dist[static_cast<size_t>(cr) * static_cast<size_t>(width_) + static_cast<size_t>(cc)];
        if (d >= max_rim_steps) continue;
        for (const auto& dir : kRimDirs) {
          const int nc = cc + dir[0];
          const int nr = cr + dir[1];
          if (nc < 0 || nc >= width_ || nr < 0 || nr >= height_) continue;
          const size_t nidx = static_cast<size_t>(nr) * static_cast<size_t>(width_) + static_cast<size_t>(nc);
          if (rim_dist[nidx] >= 0) continue;
          if (cache->static_base_occ[nidx]) {
            rim_dist[nidx] = d + 1;
            cache->hard_safety_occ[nidx] = 1;
            q.emplace(nc, nr);
          }
        }
      }
    }

    // 4. Precompute tunnel_override_allowed_ (B20: 15-25cm tunnel lateral drift tolerance!)
    //    and physical_prior_erasable_ (B14: height-verified moved-box clearing!)
    constexpr float kJambOverrideRadius = 0.60f;
    const int max_wall_depth_cells = std::max(1, static_cast<int>(std::round(0.30f / res_)));
    const int tight_wall_depth_cells = std::max(1, static_cast<int>(std::round(0.15f / res_)));
    const int min_corridor_cells = std::max(2, static_cast<int>(std::floor(0.50f / res_)));
    const int max_corridor_cells = std::max(min_corridor_cells + 1, static_cast<int>(std::ceil(1.25f / res_)));
    const int max_chute_cells = std::max(min_corridor_cells + 1, static_cast<int>(std::ceil(1.05f / res_)));
    const int max_tight_corridor_cells = std::max(min_corridor_cells + 1, static_cast<int>(std::ceil(0.95f / res_)));
    static constexpr int kDirs[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
    static constexpr float kCliffOffs[5] = {-0.20f, -0.10f, 0.0f, 0.10f, 0.20f};

    float modal_flat_z = 0.0f;
    {
      std::vector<float> flat_zs;
      flat_zs.reserve(n / 4);
      for (int r = 0; r < height_; r += 2) {
        const float wy = origin_y_ + (r + 0.5f) * res_;
        for (int c = 0; c < width_; c += 2) {
          const float wx = origin_x_ + (c + 0.5f) * res_;
          if (prior_terrain->labelAt(wx, wy) == TERRAIN_FLAT) {
            const float z = prior_terrain->groundZAt(wx, wy, std::numeric_limits<float>::quiet_NaN());
            if (std::isfinite(z)) flat_zs.push_back(z);
          }
        }
      }
      if (!flat_zs.empty()) {
        const size_t mid = flat_zs.size() / 2;
        std::nth_element(flat_zs.begin(), flat_zs.begin() + static_cast<std::ptrdiff_t>(mid), flat_zs.end());
        modal_flat_z = flat_zs[mid];
      }
    }

    for (int r = 0; r < height_; ++r) {
      const float wy = origin_y_ + (r + 0.5f) * res_;
      for (int c = 0; c < width_; ++c) {
        const size_t idx = static_cast<size_t>(r) * static_cast<size_t>(width_) + static_cast<size_t>(c);
        if (!cache->static_base_occ[idx]) continue;
        const bool in_tmask = (cache->tunnel_mask[idx] != 0);
        const int depth_lim = in_tmask ? max_wall_depth_cells : tight_wall_depth_cells;
        const float wx = origin_x_ + (c + 0.5f) * res_;

        float z_pass_min = 1e9f;
        float z_pass_max = -1e9f;
        float z_flat_min = 1e9f;
        float z_flat_max = -1e9f;
        float z_obs_min = 1e9f;
        float z_obs_max = -1e9f;
        for (float oy_c : kCliffOffs) {
          for (float ox_c : kCliffOffs) {
            const TerrainLabel clab = prior_terrain->labelAt(wx + ox_c, wy + oy_c);
            const float zc = prior_terrain->groundZAt(wx + ox_c, wy + oy_c,
                                                      std::numeric_limits<float>::quiet_NaN());
            if (!std::isfinite(zc)) continue;
            if (clab != TERRAIN_OBSTACLE && clab != TERRAIN_HARD_FORBIDDEN && clab != TERRAIN_UNKNOWN) {
              z_pass_min = std::min(z_pass_min, zc);
              z_pass_max = std::max(z_pass_max, zc);
              if (clab == TERRAIN_FLAT) {
                z_flat_min = std::min(z_flat_min, zc);
                z_flat_max = std::max(z_flat_max, zc);
              }
            } else if (clab == TERRAIN_OBSTACLE) {
              z_obs_min = std::min(z_obs_min, zc);
            }
          }
        }
        static constexpr float kWallCrestOffs[5] = {-0.10f, -0.05f, 0.0f, 0.05f, 0.10f};
        for (float oy_c : kWallCrestOffs) {
          for (float ox_c : kWallCrestOffs) {
            if (prior_terrain->labelAt(wx + ox_c, wy + oy_c) != TERRAIN_OBSTACLE) continue;
            const float zc = prior_terrain->groundZAt(wx + ox_c, wy + oy_c,
                                                      std::numeric_limits<float>::quiet_NaN());
            if (std::isfinite(zc)) z_obs_max = std::max(z_obs_max, zc);
          }
        }
        if (!std::isfinite(cache->prior_obs_top_z[idx]) && z_obs_max > -1e8f) {
          cache->prior_obs_top_z[idx] = z_obs_max;
        }
        const float z_low_ref = std::min(z_pass_min, z_obs_min);
        const bool has_elev_cliff = (z_pass_max >= z_low_ref) && ((z_pass_max - z_low_ref) >= 0.14f);
        const bool has_flat_cliff = (z_flat_max >= z_flat_min) &&
                                    ((z_flat_max - std::min(z_flat_min, z_obs_min)) >= 0.16f);
        const bool is_raised_physical_wall = (z_pass_max >= z_pass_min) && (z_obs_max >= z_pass_max + 0.08f);

        if (has_flat_cliff && !is_raised_physical_wall) {
          cache->hard_safety_occ[idx] = 1;
        }
        // Explicit HARD_FORBIDDEN or bare drop-off cliffs (no raised physical wall): NEVER erasable!
        if (prior_terrain->labelAt(wx, wy) == TERRAIN_HARD_FORBIDDEN) continue;
        if (has_elev_cliff && !is_raised_physical_wall) continue;

        // Tiered physical prior-obstacle ray-clearing eligibility (B14 height-verified)
        const float z_floor_ref = (z_pass_max >= z_pass_min) ? z_pass_max : modal_flat_z;
        if (!cache->hard_safety_occ[idx] && (z_obs_max > -1e8f) && (z_obs_max >= z_floor_ref + 0.08f)) {
          cache->physical_prior_erasable[idx] = 1;
        }

        // Fast reject deep interior cells not facing any free corridor within depth_lim
        bool near_free = false;
        if (in_tmask) {
          near_free = true;
        } else {
          for (const auto& dir : kDirs) {
            for (int s = 1; s <= depth_lim; ++s) {
              const int nc = c + dir[0] * s;
              const int nr = r + dir[1] * s;
              if (nc < 0 || nc >= width_ || nr < 0 || nr >= height_) break;
              if (!cache->static_base_occ[static_cast<size_t>(nr) * static_cast<size_t>(width_) +
                                          static_cast<size_t>(nc)]) {
                near_free = true;
                break;
              }
            }
            if (near_free) break;
          }
        }
        if (!near_free) continue;

        // Case (b): Side wall bounding a narrow corridor (includes parallel-tunnel dividing walls T1/T2, T5/T6
        // and tight tunnel entry chutes; wall depth up to 0.30m in tunnel_mask_ handles 20-25cm lateral drift!)
        bool bounds_narrow_corridor = false;
        const int span_cap = in_tmask ? max_corridor_cells : max_tight_corridor_cells;
        for (const auto& dir : kDirs) {
          int entry_step = -1;
          for (int s = 1; s <= depth_lim; ++s) {
            const int nc = c + dir[0] * s;
            const int nr = r + dir[1] * s;
            if (nc < 0 || nc >= width_ || nr < 0 || nr >= height_) break;
            if (!cache->static_base_occ[static_cast<size_t>(nr) * static_cast<size_t>(width_) +
                                        static_cast<size_t>(nc)]) {
              entry_step = s;
              break;
            }
          }
          if (entry_step < 0) continue;
          int span = 0;
          bool hit_opposite_wall = false;
          bool span_has_tunnel_or_slope = false;
          bool span_has_unknown = false;
          for (int s = entry_step; s <= entry_step + span_cap; ++s) {
            const int nc = c + dir[0] * s;
            const int nr = r + dir[1] * s;
            if (nc < 0 || nc >= width_ || nr < 0 || nr >= height_) break;
            if (cache->static_base_occ[static_cast<size_t>(nr) * static_cast<size_t>(width_) +
                                       static_cast<size_t>(nc)]) {
              hit_opposite_wall = (span >= min_corridor_cells && span <= span_cap);
              break;
            }
            const float sx = origin_x_ + (nc + 0.5f) * res_;
            const float sy = origin_y_ + (nr + 0.5f) * res_;
            const TerrainLabel slab = prior_terrain->labelAt(sx, sy);
            if (slab == TERRAIN_UNKNOWN) {
              span_has_unknown = true;
              break;
            }
            if (slab == TERRAIN_TUNNEL || slab == TERRAIN_SLOPE) {
              span_has_tunnel_or_slope = true;
            }
            ++span;
          }
          if (hit_opposite_wall && !span_has_unknown) {
            if (in_tmask) {
              if (span_has_tunnel_or_slope || span <= max_chute_cells) {
                bounds_narrow_corridor = true;
                break;
              }
            } else if (span <= max_tight_corridor_cells) {
              bounds_narrow_corridor = true;
              break;
            }
          }
        }
        if (bounds_narrow_corridor) {
          cache->tunnel_override_allowed[idx] = 1;
          continue;
        }
        if (!in_tmask || cache->hard_safety_occ[idx]) continue;

        // Case (a): Tunnel mouth jamb walls near actual TERRAIN_TUNNEL:
        // - Flat tunnel jambs (no elevation cliff): within 0.60m of TERRAIN_TUNNEL
        // - Raised physical jamb walls on an elevation transition: within 0.35m of TERRAIN_TUNNEL
        //   (handles 20-25cm drift on elevated tunnel mouths like T1/T6 while keeping distant >0.45m cliffs solid!)
        const float eff_jamb_r = has_elev_cliff ? 0.35f : kJambOverrideRadius;
        const float eff_jamb_r2 = eff_jamb_r * eff_jamb_r;
        const int eff_jamb_rad = std::max(1, static_cast<int>(std::ceil(eff_jamb_r / res_)));
        bool near_tunnel_body = false;
        for (int dr = -eff_jamb_rad; dr <= eff_jamb_rad && !near_tunnel_body; ++dr) {
          const float ty = wy + dr * res_;
          for (int dc = -eff_jamb_rad; dc <= eff_jamb_rad; ++dc) {
            if ((dr * dr + dc * dc) * res_ * res_ > eff_jamb_r2) continue;
            if (prior_terrain->labelAt(wx + dc * res_, ty) == TERRAIN_TUNNEL) {
              near_tunnel_body = true;
              break;
            }
          }
        }
        if (near_tunnel_body) {
          cache->tunnel_override_allowed[idx] = 1;
        }
      }
    }

    computeDualSignedEdtFull(cache->static_base_occ, cache->static_signed_esdf);
    computeDualSignedEdtFull(cache->hard_safety_occ, cache->hard_safety_esdf);
    cache->has_hard_safety = true;

    // 5. Precompute static aligned_corridor_mask (zero 50Hz runtime cost!) covering:
    //    (a) tunnel_mask (geodesic tunnel trigger),
    //    (b) TERRAIN_SLOPE + passable cells within 0.35m geodesic distance of TERRAIN_SLOPE,
    //    (c) static 4-axis (0/45/90/135 deg) two-sided narrow corridors (free width <= 2*(r_circ + 0.06 + 0.12)).
    {
      static constexpr int kAxis4[4][2] = {{1, 0}, {0, 1}, {1, 1}, {1, -1}};
      const float axis_step_m[4] = {res_, res_, res_ * 1.41421356f, res_ * 1.41421356f};
      const int axis_max_steps[4] = {
          std::max(1, static_cast<int>(std::floor(narrow_max_w_m / axis_step_m[0])) + 1),
          std::max(1, static_cast<int>(std::floor(narrow_max_w_m / axis_step_m[1])) + 1),
          std::max(1, static_cast<int>(std::floor(narrow_max_w_m / axis_step_m[2])) + 1),
          std::max(1, static_cast<int>(std::floor(narrow_max_w_m / axis_step_m[3])) + 1),
      };
      for (int r = 0; r < height_; ++r) {
        const float wy = origin_y_ + (static_cast<float>(r) + 0.5f) * res_;
        const size_t row_off = static_cast<size_t>(r) * static_cast<size_t>(width_);
        for (int c = 0; c < width_; ++c) {
          const size_t idx = row_off + static_cast<size_t>(c);
          if (cache->tunnel_mask[idx] != 0) {
            cache->aligned_corridor_mask[idx] = 1;
            continue;
          }
          if (cache->static_base_occ[idx] != 0) continue;
          const float wx = origin_x_ + (static_cast<float>(c) + 0.5f) * res_;
          if (prior_terrain->inSlopeRegion(wx, wy, 0.35f)) {
            cache->aligned_corridor_mask[idx] = 1;
            continue;
          }
          if (cache->static_signed_esdf[idx] > narrow_half_m + res_) continue;

          bool two_sided_narrow = false;
          for (int a = 0; a < 4 && !two_sided_narrow; ++a) {
            const int dx = kAxis4[a][0];
            const int dy = kAxis4[a][1];
            const float sm = axis_step_m[a];
            const int max_s = axis_max_steps[a];
            int pos_s = 0;
            bool hit_pos = false;
            for (int s = 1; s <= max_s; ++s) {
              const int nc = c + dx * s;
              const int nr = r + dy * s;
              if (nc < 0 || nc >= width_ || nr < 0 || nr >= height_) break;
              if (cache->static_base_occ[static_cast<size_t>(nr) * static_cast<size_t>(width_) +
                                         static_cast<size_t>(nc)] != 0) {
                pos_s = s;
                hit_pos = true;
                break;
              }
            }
            if (!hit_pos) continue;
            const int rem_s = max_s - pos_s;
            if (rem_s < 1) continue;
            for (int s = 1; s <= rem_s; ++s) {
              const int nc = c - dx * s;
              const int nr = r - dy * s;
              if (nc < 0 || nc >= width_ || nr < 0 || nr >= height_) break;
              if (cache->static_base_occ[static_cast<size_t>(nr) * static_cast<size_t>(width_) +
                                         static_cast<size_t>(nc)] != 0) {
                const float free_span = static_cast<float>(pos_s + s - 1) * sm;
                if (free_span <= narrow_max_w_m + 1e-4f) {
                  two_sided_narrow = true;
                }
                break;
              }
            }
          }
          if (two_sided_narrow) {
            cache->aligned_corridor_mask[idx] = 1;
          }
        }
      }
    }
  } else {
    cache->static_signed_esdf.assign(n, 10.0f);
    cache->hard_safety_occ.assign(n, 0);
    cache->hard_safety_esdf.assign(n, 10.0f);
    cache->has_hard_safety = false;
  }

  has_hard_safety_ = cache->has_hard_safety;
  static_occ_ = cache->static_base_occ;
  raw_dyn_occ_.assign(n, 0);
  dyn_occ_.assign(n, 0);
  tunnel_dyn_pinch_.assign(n, 0);
  has_tunnel_dyn_pinch_ = false;
  fused_occ_ = cache->static_base_occ;
  signed_esdf_ = cache->static_signed_esdf;
  planning_esdf_.clear();
  use_separate_planning_esdf_ = false;
  has_any_dyn_ = false;
  prev_occ_dirty_c0_ = 1;
  prev_occ_dirty_c1_ = 0;
  prev_occ_dirty_r0_ = 1;
  prev_occ_dirty_r1_ = 0;
  prev_esdf_dirty_c0_ = 1;
  prev_esdf_dirty_c1_ = 0;
  prev_esdf_dirty_r0_ = 1;
  prev_esdf_dirty_r1_ = 0;
  prev_plan_esdf_dirty_c0_ = 1;
  prev_plan_esdf_dirty_c1_ = 0;
  prev_plan_esdf_dirty_r0_ = 1;
  prev_plan_esdf_dirty_r1_ = 0;
  any_local_static_erased_ = false;
  esdf_cache_valid_ = false;
  static_cache_ = std::move(cache);
  ++map_version_;
  return true;
}

void LocalCostmap::transformTracksToMap(const Eigen::Isometry3d& T_map_odom,
                                        const Eigen::Vector2f& robot_map_xy) {
  moving_obstacles_.clear();
  if (moving_tracks_.empty()) return;

  const Eigen::Matrix2f R_mo = T_map_odom.linear().topLeftCorner<2, 2>().cast<float>();
  const Eigen::Vector2f t_mo = T_map_odom.translation().head<2>().cast<float>();
  moving_obstacles_.reserve(moving_tracks_.size());

  for (const auto& tr : moving_tracks_) {
    if (!tr.x.allFinite()) continue;
    MovingObstacle ob;
    ob.pos = R_mo * tr.x.head<2>() + t_mo;
    if (tr.hits >= 3) {
      Eigen::Vector2f v_odom = tr.x.tail<2>();
      if (v_odom.norm() < 0.15f) {
        v_odom.setZero();
      } else if (v_odom.norm() > 2.5f) {
        v_odom = v_odom.normalized() * 2.5f;
      }
      ob.vel = R_mo * v_odom;
    } else {
      ob.vel.setZero();
    }
    ob.radius_m = tr.radius_m;
    moving_obstacles_.push_back(ob);
  }

  if (moving_obstacles_.size() > 8) {
    std::sort(moving_obstacles_.begin(), moving_obstacles_.end(),
              [&](const MovingObstacle& a, const MovingObstacle& b) {
                return (a.pos - robot_map_xy).squaredNorm() < (b.pos - robot_map_xy).squaredNorm();
              });
    moving_obstacles_.resize(8);
  }
}

void LocalCostmap::updateMovingObstacleTracks(double now_s,
                                              float now_rel,
                                              const Eigen::Isometry3d& T_map_odom,
                                              const Eigen::Vector2f& robot_odom_xy,
                                              const Eigen::Vector2f& robot_map_xy,
                                              bool ingest_new_cloud) {
  if (!std::isfinite(now_s) || !robot_odom_xy.allFinite() || !robot_map_xy.allFinite() ||
      !odom_ring_initialized_ || odom_dim_ <= 0) {
    return;
  }

  // On non-cloud ticks, skip clustering: just coast/prune expired tracks & keep map transform fresh.
  if (!ingest_new_cloud) {
    if (moving_tracks_.empty()) return;
    if (last_track_s_ > 0.0 && (now_s - last_track_s_) < 0.04) {
      transformTracksToMap(T_map_odom, robot_map_xy);
      return;
    }
    moving_tracks_.erase(
        std::remove_if(moving_tracks_.begin(), moving_tracks_.end(),
                       [now_s](const MovingTrack& tr) { return (now_s - tr.last_seen_s) > 0.20; }),
        moving_tracks_.end());
    transformTracksToMap(T_map_odom, robot_map_xy);
    return;
  }

  const double dt = (last_track_s_ > 0.0) ? (now_s - last_track_s_) : 0.0;
  if (last_track_s_ > 0.0 && dt >= 0.0 && dt < 0.04) {
    transformTracksToMap(T_map_odom, robot_map_xy);
    return;
  }

  // 1. Extract fresh clusters (age <= 0.20s ONLY, not full 0.8s tail!) directly in continuous lio_odom frame
  const int r_cells = static_cast<int>(std::ceil(5.5f / res_));
  const int r_gx = static_cast<int>(std::floor(robot_odom_xy.x() / res_));
  const int r_gy = static_cast<int>(std::floor(robot_odom_xy.y() / res_));
  const int gx0 = std::max(odom_ix0_, r_gx - r_cells);
  const int gx1 = std::min(odom_ix0_ + odom_dim_ - 1, r_gx + r_cells);
  const int gy0 = std::max(odom_iy0_, r_gy - r_cells);
  const int gy1 = std::min(odom_iy0_ + odom_dim_ - 1, r_gy + r_cells);

  struct OdomCluster {
    Eigen::Vector2f pos_odom{0.f, 0.f};
    float radius_m = 0.25f;
  };
  std::vector<OdomCluster> meas_clusters;

  if (gx1 >= gx0 && gy1 >= gy0) {
    const int bw = gx1 - gx0 + 1;
    const int bh = gy1 - gy0 + 1;
    const size_t bn = static_cast<size_t>(bw) * static_cast<size_t>(bh);
    std::vector<uint8_t> fresh_mask(bn, 0);

    const Eigen::Matrix2f R_mo = T_map_odom.linear().topLeftCorner<2, 2>().cast<float>();
    const Eigen::Vector2f t_mo = T_map_odom.translation().head<2>().cast<float>();
    const float* eff_static = has_confirmed_prior_clear_
                                  ? planning_static_esdf_.data()
                                  : static_cache_->static_signed_esdf.data();
    const float inv_res = 1.0f / res_;
    const float ox0 = (static_cast<float>(gx0) + 0.5f) * res_;
    const float dpm_x = R_mo(0, 0) * res_;
    const float dpm_y = R_mo(1, 0) * res_;
    const int rx_start = wrapMod(gx0, odom_dim_);

    for (int gy = gy0; gy <= gy1; ++gy) {
      const float oy = (static_cast<float>(gy) + 0.5f) * res_;
      int ry = (gy - odom_iy0_) + odom_ry0_;
      if (ry >= odom_dim_) ry -= odom_dim_;
      const size_t odom_row_off = static_cast<size_t>(ry) * static_cast<size_t>(odom_dim_);
      const size_t loc_row_off = static_cast<size_t>(gy - gy0) * static_cast<size_t>(bw);
      float pm_x = R_mo(0, 0) * ox0 + R_mo(0, 1) * oy + t_mo.x();
      float pm_y = R_mo(1, 0) * ox0 + R_mo(1, 1) * oy + t_mo.y();
      int rx = rx_start;
      for (int gx = gx0; gx <= gx1; ++gx, pm_x += dpm_x, pm_y += dpm_y) {
        const auto& cell = odom_ring_[odom_row_off + static_cast<size_t>(rx)];
        if (++rx >= odom_dim_) rx = 0;
        if (cell.log_odds_q < kLogOddsOccThreshQ) continue;
        const float age = now_rel - cell.last_hit_rel_s;
        if (age < -1e-3f || age > 0.20f) continue;

        if (last_use_prior_) {
          if (pm_x < arena_xmin_ || pm_x > arena_xmax_ || pm_y < arena_ymin_ || pm_y > arena_ymax_) {
            continue;
          }
          const int mc = fastFloor((pm_x - origin_x_) * inv_res);
          const int mr = fastFloor((pm_y - origin_y_) * inv_res);
          if (static_cast<unsigned>(mc) < static_cast<unsigned>(width_) &&
              static_cast<unsigned>(mr) < static_cast<unsigned>(height_)) {
            const size_t midx = static_cast<size_t>(mr) * static_cast<size_t>(width_) + static_cast<size_t>(mc);
            if (eff_static[midx] < 0.14f) continue;
          }
        }
        fresh_mask[loc_row_off + static_cast<size_t>(gx - gx0)] = 1;
      }
    }

    std::vector<uint8_t> vis(bn, 0);
    std::vector<std::pair<int, int>> stack;
    for (int ly = 0; ly < bh; ++ly) {
      for (int lx = 0; lx < bw; ++lx) {
        const size_t lidx = static_cast<size_t>(ly) * static_cast<size_t>(bw) + static_cast<size_t>(lx);
        if (!fresh_mask[lidx] || vis[lidx]) continue;

        vis[lidx] = 1;
        stack.clear();
        stack.emplace_back(lx, ly);
        float sx = 0.f, sy = 0.f;
        int cnt = 0;
        float minx = 1e9f, maxx = -1e9f, miny = 1e9f, maxy = -1e9f;

        while (!stack.empty()) {
          auto [cx, cy] = stack.back();
          stack.pop_back();
          const float ox = (static_cast<float>(gx0 + cx) + 0.5f) * res_;
          const float oy = (static_cast<float>(gy0 + cy) + 0.5f) * res_;
          sx += ox;
          sy += oy;
          ++cnt;
          minx = std::min(minx, ox);
          maxx = std::max(maxx, ox);
          miny = std::min(miny, oy);
          maxy = std::max(maxy, oy);

          for (int dr = -2; dr <= 2; ++dr) {
            const int ny = cy + dr;
            if (ny < 0 || ny >= bh) continue;
            const size_t nrow_off = static_cast<size_t>(ny) * static_cast<size_t>(bw);
            for (int dc = -2; dc <= 2; ++dc) {
              const int nx = cx + dc;
              if (nx < 0 || nx >= bw) continue;
              const size_t nli = nrow_off + static_cast<size_t>(nx);
              if (fresh_mask[nli] && !vis[nli]) {
                vis[nli] = 1;
                stack.emplace_back(nx, ny);
              }
            }
          }
        }

        if (cnt >= 3 && cnt <= 200) {
          OdomCluster cl;
          cl.pos_odom = Eigen::Vector2f(sx / static_cast<float>(cnt), sy / static_cast<float>(cnt));
          if (last_use_prior_) {
            const Eigen::Vector2f pm = R_mo * cl.pos_odom + t_mo;
            // Reject drifted static-wall slivers hugging known prior walls (real robot radius >= 0.25m)
            if (staticSignedDistance(pm.x(), pm.y()) < 0.22f) continue;
          }
          cl.radius_m = std::clamp(0.5f * std::hypot(maxx - minx, maxy - miny) + 0.08f, 0.16f, 0.45f);
          meas_clusters.push_back(cl);
        }
      }
    }
  }

  // 2. 2D Constant-Velocity Kalman Filter Predict step (in continuous lio_odom frame!)
  if (last_track_s_ > 0.0 && dt > 0.0 && dt <= 0.50) {
    const float dtf = static_cast<float>(dt);
    Eigen::Matrix4f F = Eigen::Matrix4f::Identity();
    F(0, 2) = dtf;
    F(1, 3) = dtf;

    constexpr float kSigmaA = 2.5f;  // Process acceleration std (m/s^2)
    const float q = kSigmaA * kSigmaA;
    const float dt2 = dtf * dtf;
    const float dt3 = dt2 * dtf;
    const float dt4 = dt2 * dt2;
    Eigen::Matrix4f Q = Eigen::Matrix4f::Zero();
    Q(0, 0) = 0.25f * dt4 * q;
    Q(1, 1) = 0.25f * dt4 * q;
    Q(0, 2) = 0.50f * dt3 * q;
    Q(2, 0) = 0.50f * dt3 * q;
    Q(1, 3) = 0.50f * dt3 * q;
    Q(3, 1) = 0.50f * dt3 * q;
    Q(2, 2) = dt2 * q;
    Q(3, 3) = dt2 * q;

    for (auto& tr : moving_tracks_) {
      tr.x = F * tr.x;
      tr.P = F * tr.P * F.transpose() + Q;
    }
  } else if (dt > 0.50 || dt < -1e-4) {
    moving_tracks_.clear();
  }

  // 3. 1-to-1 Gated Nearest-Neighbor Assignment (sorted ascending distance, greedy bijection within 0.55m)
  constexpr float kGateM = 0.55f;
  struct PairCand {
    size_t ti;
    size_t mi;
    float dist;
  };
  std::vector<PairCand> pairs;
  pairs.reserve(moving_tracks_.size() * meas_clusters.size());
  for (size_t ti = 0; ti < moving_tracks_.size(); ++ti) {
    for (size_t mi = 0; mi < meas_clusters.size(); ++mi) {
      const float d = (meas_clusters[mi].pos_odom - moving_tracks_[ti].x.head<2>()).norm();
      if (d <= kGateM) {
        pairs.push_back({ti, mi, d});
      }
    }
  }
  std::sort(pairs.begin(), pairs.end(), [](const PairCand& a, const PairCand& b) {
    return a.dist < b.dist;
  });

  std::vector<uint8_t> track_matched(moving_tracks_.size(), 0);
  std::vector<uint8_t> meas_matched(meas_clusters.size(), 0);

  constexpr float kMeasVar = 0.06f * 0.06f;  // 6cm cluster centroid measurement noise
  Eigen::Matrix<float, 2, 4> H = Eigen::Matrix<float, 2, 4>::Zero();
  H(0, 0) = 1.0f;
  H(1, 1) = 1.0f;
  const Eigen::Matrix2f R = Eigen::Matrix2f::Identity() * kMeasVar;

  // 4. Joseph-form Kalman Update for matched pairs
  for (const auto& p : pairs) {
    if (track_matched[p.ti] || meas_matched[p.mi]) continue;
    track_matched[p.ti] = 1;
    meas_matched[p.mi] = 1;

    auto& tr = moving_tracks_[p.ti];
    const auto& mc = meas_clusters[p.mi];
    const Eigen::Vector2f innov = mc.pos_odom - tr.x.head<2>();
    const Eigen::Matrix2f S = tr.P.topLeftCorner<2, 2>() + R;
    const float det = S(0, 0) * S(1, 1) - S(0, 1) * S(1, 0);
    if (std::abs(det) > 1e-10f) {
      Eigen::Matrix2f S_inv;
      S_inv(0, 0) = S(1, 1) / det;
      S_inv(1, 1) = S(0, 0) / det;
      S_inv(0, 1) = -S(0, 1) / det;
      S_inv(1, 0) = -S(1, 0) / det;
      const Eigen::Matrix<float, 4, 2> K = tr.P.leftCols<2>() * S_inv;
      tr.x = tr.x + K * innov;
      const Eigen::Matrix4f I_KH = Eigen::Matrix4f::Identity() - K * H;
      tr.P = I_KH * tr.P * I_KH.transpose() + K * R * K.transpose();
    } else {
      tr.x.head<2>() = mc.pos_odom;
    }
    const float vnorm = tr.x.tail<2>().norm();
    if (vnorm > 2.5f) {
      tr.x.tail<2>() = tr.x.tail<2>() * (2.5f / vnorm);
    }
    tr.radius_m = 0.7f * tr.radius_m + 0.3f * mc.radius_m;
    tr.hits = std::min(tr.hits + 1, 1000);
    tr.last_seen_s = now_s;
  }

  // 5. Prune tracks whose coasting window (>0.20s) expired
  moving_tracks_.erase(
      std::remove_if(moving_tracks_.begin(), moving_tracks_.end(),
                     [now_s](const MovingTrack& tr) {
                       return !tr.x.allFinite() || (now_s - tr.last_seen_s) > 0.20;
                     }),
      moving_tracks_.end());

  // 6. Birth new tracks for unmatched measurements (hits = 1 -> emits vel=0 until hits >= 3!)
  for (size_t mi = 0; mi < meas_clusters.size(); ++mi) {
    if (meas_matched[mi]) continue;
    if (moving_tracks_.size() >= 16) break;
    MovingTrack tr;
    tr.x << meas_clusters[mi].pos_odom.x(), meas_clusters[mi].pos_odom.y(), 0.0f, 0.0f;
    tr.P = Eigen::Matrix4f::Zero();
    tr.P(0, 0) = 0.01f;
    tr.P(1, 1) = 0.01f;
    tr.P(2, 2) = 1.50f;
    tr.P(3, 3) = 1.50f;
    tr.radius_m = meas_clusters[mi].radius_m;
    tr.last_seen_s = now_s;
    tr.hits = 1;
    moving_tracks_.push_back(tr);
  }

  last_track_s_ = now_s;
  transformTracksToMap(T_map_odom, robot_map_xy);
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
                          const Eigen::Isometry3d* T_odom_gimbal_cloud,
                          const Eigen::Vector3f& sensor_origin_in_gimbal,
                          bool allow_corridor_override,
                          float spin_sweep_rad,
                          uint64_t odom_epoch,
                          uint64_t map_epoch) {
  if (width_ <= 0 || height_ <= 0 || !std::isfinite(now_s) || !std::isfinite(yaw_base_map) ||
      !T_map_odom.translation().allFinite() || !T_map_odom.linear().allFinite() ||
      !T_odom_gimbal.translation().allFinite() || !T_odom_gimbal.linear().allFinite()) {
    return;
  }
  if (T_odom_gimbal_cloud != nullptr &&
      (!T_odom_gimbal_cloud->translation().allFinite() || !T_odom_gimbal_cloud->linear().allFinite())) {
    T_odom_gimbal_cloud = nullptr;
  }

  // 0a. Handle genuine backward clock rewind (>0.5s, e.g. bag replay --loop or Gazebo reset) cleanly!
  //     Uses tactical_mask_.handleClockRewind(now_s) instead of clearAll() so persistent tactical zones survive.
  bool force_reproj = false;
  if (last_update_s_ > -1e8 && now_s + 0.5 < last_update_s_) {
    clearOdomRing();
    odom_time_origin_s_ = now_s;
    has_odom_time_origin_ = true;
    std::fill(prior_clear_state_.begin(), prior_clear_state_.end(), PriorClearState{});
    std::fill(confirmed_prior_cleared_.begin(), confirmed_prior_cleared_.end(), 0);
    std::fill(prev_confirmed_prior_cleared_.begin(), prev_confirmed_prior_cleared_.end(), 0);
    active_prior_clear_cells_.clear();
    planning_static_esdf_initialized_ = false;
    has_confirmed_prior_clear_ = false;
    moving_tracks_.clear();
    moving_obstacles_.clear();
    last_track_s_ = -1.0;
    has_dz_frame_ = false;
    dz_frame_ = 0.0f;
    if (tactical_mask_->activeLayerCount() > 0) {
      mutableTacticalMask().handleClockRewind(now_s);
    }
    esdf_cache_valid_ = false;
    force_reproj = true;
  }
  last_update_s_ = (last_update_s_ > -1e8 && !force_reproj) ? std::max(last_update_s_, now_s) : now_s;

  // 0b. Explicit odom_epoch & map_epoch + robot-position delta jump handling (B21 root-cause fix!)
  double d_robot_trans = 0.0;
  double d_rot = 0.0;
  const Eigen::Vector3d p_robot_odom = T_odom_gimbal.translation();
  if (has_last_T_map_odom_) {
    const Eigen::Vector3d p_map_old = last_T_map_odom_ * p_robot_odom;
    const Eigen::Vector3d p_map_new = T_map_odom * p_robot_odom;
    d_robot_trans = (p_map_new - p_map_old).norm();
    const Eigen::Isometry3d delta = last_T_map_odom_.inverse() * T_map_odom;
    const double trace_clamp = std::clamp(0.5 * (delta.linear().trace() - 1.0), -1.0, 1.0);
    d_rot = std::acos(trace_clamp);
  }

  constexpr double kOdomResetRotRad = 15.0 * M_PI / 180.0;
  constexpr double kMapJumpRotRad = 8.0 * M_PI / 180.0;
  const bool odom_epoch_changed =
      (odom_epoch != 0 && has_last_odom_epoch_ && odom_epoch != last_odom_epoch_);
  const bool legacy_odom_reset =
      (odom_epoch == 0 && has_last_T_map_odom_ && (d_robot_trans > 1.0 || d_rot > kOdomResetRotRad));
  const bool map_epoch_changed =
      (map_epoch != 0 && has_last_map_epoch_ && map_epoch != last_map_epoch_);
  const bool map_reloc_jump =
      (has_last_T_map_odom_ && (d_robot_trans > 0.25 || d_rot > kMapJumpRotRad));

  if (odom_epoch_changed || legacy_odom_reset) {
    // Tier 1: Odom frame reset -> flush rolling odom ring, prior clears, and CV-KF tracks
    clearOdomRing();
    std::fill(prior_clear_state_.begin(), prior_clear_state_.end(), PriorClearState{});
    std::fill(confirmed_prior_cleared_.begin(), confirmed_prior_cleared_.end(), 0);
    std::fill(prev_confirmed_prior_cleared_.begin(), prev_confirmed_prior_cleared_.end(), 0);
    active_prior_clear_cells_.clear();
    planning_static_esdf_initialized_ = false;
    has_confirmed_prior_clear_ = false;
    moving_tracks_.clear();
    moving_obstacles_.clear();
    last_track_s_ = -1.0;
    has_dz_frame_ = false;
    dz_frame_ = 0.0f;
    esdf_cache_valid_ = false;
    force_reproj = true;
  } else if (map_epoch_changed || map_reloc_jump) {
    // Tier 2 (B21): Moderate relocalization jump (>0.25m at robot or >8 deg) or map_epoch bump ->
    // clear prior_clear_state_ & purge stale odom cells previously masked behind static walls so
    // sub-threshold relocalization jumps NEVER teleport 15-75 ghost wall cells into open space!
    // Keep odom-frame moving_tracks_ intact because tracks live in continuous lio_odom!
    std::fill(prior_clear_state_.begin(), prior_clear_state_.end(), PriorClearState{});
    std::fill(confirmed_prior_cleared_.begin(), confirmed_prior_cleared_.end(), 0);
    std::fill(prev_confirmed_prior_cleared_.begin(), prev_confirmed_prior_cleared_.end(), 0);
    active_prior_clear_cells_.clear();
    planning_static_esdf_initialized_ = false;
    has_confirmed_prior_clear_ = false;
    has_dz_frame_ = false;
    dz_frame_ = 0.0f;
    esdf_cache_valid_ = false;
    force_reproj = true;

    if (odom_ring_initialized_ && last_use_prior_ && static_cache_) {
      const Eigen::Matrix2f R_old = last_T_map_odom_.linear().topLeftCorner<2, 2>().cast<float>();
      const Eigen::Vector2f t_old = last_T_map_odom_.translation().head<2>().cast<float>();
      const float now_rel_pre = has_odom_time_origin_ ? static_cast<float>(now_s - odom_time_origin_s_) : 0.0f;
      for (int ly = 0; ly < odom_dim_; ++ly) {
        const int gy = odom_iy0_ + ly;
        const int ry = wrapMod(gy, odom_dim_);
        const float oy = (static_cast<float>(gy) + 0.5f) * res_;
        const size_t row_off = static_cast<size_t>(ry) * static_cast<size_t>(odom_dim_);
        for (int lx = 0; lx < odom_dim_; ++lx) {
          const int gx = odom_ix0_ + lx;
          const int rx = wrapMod(gx, odom_dim_);
          auto& cell = odom_ring_[row_off + static_cast<size_t>(rx)];
          // Always clear old ray-clear history so pre-jump rays never erase walls at the new pose
          cell.last_clear_rel_s = -1e6f;
          cell.clear_streak = 0;
          cell.clear_z_cad_mm = 32000;
          if (cell.log_odds_q <= 0) continue;
          const float ox = (static_cast<float>(gx) + 0.5f) * res_;
          const Eigen::Vector2f p_old_map = R_old * Eigen::Vector2f(ox, oy) + t_old;
          const float age = now_rel_pre - cell.last_hit_rel_s;
          // Macroscopic reloc snap (>= 0.75m or >= 12 deg): purge all pre-jump dynamic hits (rescanned in 0.1s)
          // so stale pre-jump detections never teleport as ghost walls into open space!
          if (d_robot_trans >= 0.75 || d_rot >= (12.0 * M_PI / 180.0) ||
              age > 0.15f || staticSignedDistance(p_old_map.x(), p_old_map.y()) < 0.25f) {
            cell = OdomDynCell{};
          }
        }
      }
    }
  }

  last_T_map_odom_ = T_map_odom;
  has_last_T_map_odom_ = true;
  if (odom_epoch != 0) {
    last_odom_epoch_ = odom_epoch;
    has_last_odom_epoch_ = true;
  }
  if (map_epoch != 0) {
    last_map_epoch_ = map_epoch;
    has_last_map_epoch_ = true;
  }

  last_use_prior_ = (use_prior && prior_terrain && !prior_terrain->empty());
  bool static_rebuilt = rebuildStaticCacheIfNeeded(prior_terrain, use_prior);

  const Eigen::Isometry3d T_map_robot = T_map_odom * T_odom_gimbal;
  const Eigen::Vector2f robot_odom_xy = T_odom_gimbal.translation().head<2>().cast<float>();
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
      static_rebuilt = rebuildStaticCacheIfNeeded(prior_terrain, use_prior) || static_rebuilt;
    }
  }

  // Slide rolling 16x16m odom ring buffer O(1) with robot in lio_odom + rebase relative clock if needed
  rebaseOdomTimeIfNeeded(now_s);
  const float now_rel = static_cast<float>(now_s - odom_time_origin_s_);
  slideOdomRingTo(robot_odom_xy.x(), robot_odom_xy.y());

  const bool corridor_override_active = (ducked || allow_corridor_override);

  // Fast-path early exit on 40Hz non-cloud ticks when nothing changed or expired -> < 0.01ms!
  if (!ingest_new_cloud && !static_rebuilt && !force_reproj && cfg_.cache_unchanged_esdf && esdf_cache_valid_) {
    const bool transform_stable =
        (!has_any_active_odom_cell_ && !any_local_static_erased_ && !has_confirmed_prior_clear_) ||
        (d_robot_trans < 0.015 && d_rot < 0.005);
    const bool override_stable =
        (corridor_override_active == last_corridor_override_active_) &&
        (!corridor_override_active || (robot_map_xy - last_reproj_robot_xy_).norm() < 0.08f);
    if (transform_stable && override_stable && now_s < next_expiry_s_) {
      if (tactical_mask_->activeLayerCount() > 0) {
        mutableTacticalMask().expireLayers(now_s);
      }
      last_edt_skipped_ = true;
      updateMovingObstacleTracks(now_s, now_rel, T_map_odom, robot_odom_xy, robot_map_xy, false);
      return;
    }
  }

  const Eigen::Isometry3d& T_og_use = (T_odom_gimbal_cloud != nullptr) ? *T_odom_gimbal_cloud : T_odom_gimbal;
  const Eigen::Isometry3d T_map_gimbal = T_map_odom * T_og_use;
  const Eigen::Vector3f sensor_odom = T_og_use.translation().cast<float>();
  const Eigen::Vector3f sensor_map = T_map_gimbal.translation().cast<float>();
  const Eigen::Matrix3f R_odom_g = T_og_use.linear().cast<float>();
  const Eigen::Matrix3f R_map_g = T_map_gimbal.linear().cast<float>();
  const Eigen::Vector3f safe_origin_g = sensor_origin_in_gimbal.allFinite()
                                            ? sensor_origin_in_gimbal
                                            : Eigen::Vector3f::Zero();
  const Eigen::Vector3f ray_origin_odom = R_odom_g * safe_origin_g + sensor_odom;
  const Eigen::Vector3f ray_origin_map = R_map_g * safe_origin_g + sensor_map;

  const double base_ttl_s =
      last_use_prior_ ? static_cast<double>(cfg_.obstacle_ttl_s)
                      : static_cast<double>(std::max(cfg_.obstacle_ttl_s, cfg_.no_prior_obstacle_ttl_s));
  const double sustained_ttl_s =
      last_use_prior_ ? base_ttl_s
                      : std::max(base_ttl_s, static_cast<double>(cfg_.no_prior_sustained_ttl_s));

  const float half_self = 0.5f * cfg_.chassis_width_m + cfg_.self_filter_margin_m;
  const float r_self_circ = 0.5f * std::sqrt(2.0f) * cfg_.chassis_width_m + cfg_.self_filter_margin_m;
  const float r_self_circ2 = r_self_circ * r_self_circ;
  const bool use_circular_self_filter = (spin_sweep_rad >= 0.45f) && !ducked && !allow_corridor_override;
  const float cb = static_cast<float>(std::cos(-yaw_base_map));
  const float sb = static_cast<float>(std::sin(-yaw_base_map));
  const float local_floor_z = sensor_map.z() - cfg_.gimbal_height_m;

  const StaticLayerCache& sc = *static_cache_;

  // 1. Ingest live scan ONLY ONCE per new LiDAR frame using its exact capture-time pose
  if (ingest_new_cloud) {
    int overhead_hits = 0;
    int high_open_hits = 0;
    const float oh_half = std::min(0.40f, std::max(0.5f * cfg_.chassis_width_m + 0.08f, 0.38f));
    const float z_cad_robot = last_use_prior_
                                  ? prior_terrain->localPassableGroundZ(sensor_map.x(), sensor_map.y(), 0.0f)
                                  : 0.0f;

    // 1a. Frame-level curved-surface Z residual calibration (prior mode)
    const float dz_prior = local_floor_z - z_cad_robot;
    float dz_frame = dz_prior;
    if (last_use_prior_ && cloud_in_gimbal.size() >= 20) {
      std::vector<float> g_res;
      g_res.reserve(320);
      const size_t stride = std::max<size_t>(1, cloud_in_gimbal.size() / 600);
      for (size_t i = 0; i < cloud_in_gimbal.size(); i += stride) {
        const auto& pg = cloud_in_gimbal[i];
        if (!pg.allFinite()) continue;
        const Eigen::Vector3f pm = R_map_g * pg + sensor_map;
        const float dxm = pm.x() - sensor_map.x();
        const float dym = pm.y() - sensor_map.y();
        const float r2_xy = dxm * dxm + dym * dym;
        if (r2_xy < 0.60f * 0.60f || r2_xy > 5.5f * 5.5f) continue;
        const TerrainLabel pl = prior_terrain->labelAt(pm.x(), pm.y());
        if (pl != TERRAIN_FLAT && pl != TERRAIN_SLOPE) continue;
        const float z_cad_pt = prior_terrain->groundZAt(pm.x(), pm.y(), std::numeric_limits<float>::quiet_NaN());
        if (!std::isfinite(z_cad_pt)) continue;
        const float r_val = pm.z() - z_cad_pt;
        const float dr = r_val - dz_prior;
        const float max_pos_dr = std::max(0.045f, cfg_.obs_z_min_m - 0.005f);
        if (dr >= -0.08f && dr <= max_pos_dr) {
          g_res.push_back(r_val);
        }
      }
      if (g_res.size() >= 30) {
        const size_t k20 = static_cast<size_t>(0.20 * static_cast<double>(g_res.size()));
        std::nth_element(g_res.begin(), g_res.begin() + static_cast<std::ptrdiff_t>(k20), g_res.end());
        const float max_pos_dr = std::max(0.045f, cfg_.obs_z_min_m - 0.005f);
        const float dz_est = std::clamp(g_res[k20], dz_prior - 0.07f, dz_prior + max_pos_dr);
        dz_frame_ = has_dz_frame_ ? (0.65f * dz_frame_ + 0.35f * dz_est) : dz_est;
        has_dz_frame_ = true;
        dz_frame = dz_frame_;
      } else {
        has_dz_frame_ = false;
        dz_frame = dz_prior;
      }
    } else if (!last_use_prior_) {
      has_dz_frame_ = false;
    }

    // 1b. No-prior mode lightweight 2.5D slope-connected local ground grid (0.15m coarse cells)
    constexpr float kCoarseRes = 0.15f;
    constexpr int kCoarseHalf = 44;
    constexpr int kCoarseDim = 2 * kCoarseHalf + 1;
    const float coarse_ox = sensor_odom.x() - kCoarseHalf * kCoarseRes;
    const float coarse_oy = sensor_odom.y() - kCoarseHalf * kCoarseRes;
    std::vector<float> coarse_z_min;
    std::vector<float> coarse_z_max_low;
    std::vector<uint8_t> coarse_smooth_ground;
    if (!last_use_prior_ && cloud_in_gimbal.size() >= 30) {
      const size_t cn = static_cast<size_t>(kCoarseDim) * static_cast<size_t>(kCoarseDim);
      coarse_z_min.assign(cn, 1e9f);
      coarse_z_max_low.assign(cn, -1e9f);
      coarse_smooth_ground.assign(cn, 0);
      const float odom_floor_z = sensor_odom.z() - cfg_.gimbal_height_m;
      for (const auto& pg : cloud_in_gimbal) {
        if (!pg.allFinite()) continue;
        const Eigen::Vector3f po = R_odom_g * pg + sensor_odom;
        if (po.z() < odom_floor_z - 0.60f || po.z() > odom_floor_z + 1.20f) continue;
        const int gc = static_cast<int>(std::floor((po.x() - coarse_ox) / kCoarseRes));
        const int gr = static_cast<int>(std::floor((po.y() - coarse_oy) / kCoarseRes));
        if (gc < 0 || gc >= kCoarseDim || gr < 0 || gr >= kCoarseDim) continue;
        const size_t gidx = static_cast<size_t>(gr) * static_cast<size_t>(kCoarseDim) + static_cast<size_t>(gc);
        if (po.z() < coarse_z_min[gidx]) coarse_z_min[gidx] = po.z();
      }
      for (const auto& pg : cloud_in_gimbal) {
        if (!pg.allFinite()) continue;
        const Eigen::Vector3f po = R_odom_g * pg + sensor_odom;
        const int gc = static_cast<int>(std::floor((po.x() - coarse_ox) / kCoarseRes));
        const int gr = static_cast<int>(std::floor((po.y() - coarse_oy) / kCoarseRes));
        if (gc < 0 || gc >= kCoarseDim || gr < 0 || gr >= kCoarseDim) continue;
        const size_t gidx = static_cast<size_t>(gr) * static_cast<size_t>(kCoarseDim) + static_cast<size_t>(gc);
        const float zm = coarse_z_min[gidx];
        if (zm < 1e8f && po.z() <= zm + 0.45f && po.z() > coarse_z_max_low[gidx]) {
          coarse_z_max_low[gidx] = po.z();
        }
      }
      constexpr float kMaxStepCoarse = 0.073f;
      std::queue<std::pair<int, int>> gq;
      for (int gr = kCoarseHalf - 4; gr <= kCoarseHalf + 4; ++gr) {
        for (int gc = kCoarseHalf - 4; gc <= kCoarseHalf + 4; ++gc) {
          const size_t gidx = static_cast<size_t>(gr) * static_cast<size_t>(kCoarseDim) + static_cast<size_t>(gc);
          const float zm = coarse_z_min[gidx];
          if (zm < 1e8f && std::abs(zm - odom_floor_z) <= 0.10f &&
              (coarse_z_max_low[gidx] - zm) < 0.11f) {
            coarse_smooth_ground[gidx] = 1;
            gq.emplace(gc, gr);
          }
        }
      }
      static constexpr int kGDirs[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
      while (!gq.empty()) {
        auto [cc, cr] = gq.front();
        gq.pop();
        const float zc = coarse_z_min[static_cast<size_t>(cr) * static_cast<size_t>(kCoarseDim) +
                                      static_cast<size_t>(cc)];
        for (const auto& d : kGDirs) {
          const int nc = cc + d[0];
          const int nr = cr + d[1];
          if (nc < 0 || nc >= kCoarseDim || nr < 0 || nr >= kCoarseDim) continue;
          const size_t nidx = static_cast<size_t>(nr) * static_cast<size_t>(kCoarseDim) + static_cast<size_t>(nc);
          if (coarse_smooth_ground[nidx]) continue;
          const float zn = coarse_z_min[nidx];
          if (zn < 1e8f && std::abs(zn - zc) <= kMaxStepCoarse &&
              (coarse_z_max_low[nidx] - zn) < 0.11f) {
            coarse_smooth_ground[nidx] = 1;
            gq.emplace(nc, nr);
          }
        }
      }
    }

    // 1c/1d. Classify points, collect winning 2-pass deduplicated rays (symmetric 6.0m reach!), and O(1) stamped hits
    if (++cur_hit_stamp_ == 0) {
      std::fill(hit_stamp_.begin(), hit_stamp_.end(), 0);
      cur_hit_stamp_ = 1;
    }
    const uint32_t hstamp = cur_hit_stamp_;
    struct TouchedHit {
      int gx;
      int gy;
      size_t slot;
    };
    std::vector<TouchedHit> touched_hits;
    touched_hits.reserve(512);

    struct RayCandidate {
      Eigen::Vector3f pm{0.f, 0.f, 0.f};
      Eigen::Vector3f po{0.f, 0.f, 0.f};
      float ray_dist_xy = 0.0f;
      float eff_reach = 0.0f;
    };
    constexpr int kAzBins = 240;
    constexpr int kElBins = 6;
    const bool dedup_rays = (cloud_in_gimbal.size() > 1600);
    const float max_dyn_clear_r = std::max(0.5f, cfg_.dynamic_ray_clear_radius_m);
    const float max_ray_reach = std::max(max_dyn_clear_r, cfg_.near_override_radius_m);
    std::vector<RayCandidate> ray_bins;
    std::vector<int> active_ray_bins;
    std::vector<RayCandidate> direct_rays;
    if (dedup_rays) {
      ray_bins.resize(static_cast<size_t>(kAzBins * kElBins));
      active_ray_bins.reserve(768);
    } else {
      direct_rays.reserve(cloud_in_gimbal.size());
    }

    const float cos_tilt = std::clamp(R_map_g(2, 2), -1.0f, 1.0f);
    const float tilt_rad = std::acos(cos_tilt);
    const float inv_res = 1.0f / res_;
    constexpr float kInsertR2 = kDynamicInsertRadiusM * kDynamicInsertRadiusM;
    constexpr float kAzScale = static_cast<float>(kAzBins) / (2.0f * static_cast<float>(M_PI));
    constexpr float kElSlopeScale = static_cast<float>(kElBins) / 0.72f;

    for (const auto& pg : cloud_in_gimbal) {
      if (!pg.allFinite()) continue;
      const Eigen::Vector3f pm = R_map_g * pg + sensor_map;
      const Eigen::Vector3f po = R_odom_g * pg + sensor_odom;

      const float dxm = pm.x() - sensor_map.x();
      const float dym = pm.y() - sensor_map.y();
      const float r2_xy = dxm * dxm + dym * dym;

      // Body self-filter FIRST
      float bx = 0.0f, by = 0.0f;
      if (use_circular_self_filter) {
        if (r2_xy <= r_self_circ2) continue;
        if (r2_xy <= oh_half * oh_half * 2.1f) {
          bx = cb * dxm - sb * dym;
          by = sb * dxm + cb * dym;
        }
      } else {
        bx = cb * dxm - sb * dym;
        by = sb * dxm + cb * dym;
        if (std::abs(bx) <= half_self && std::abs(by) <= half_self) continue;
      }

      // Queue ray candidate for symmetric 6.0m 3D height-checked ray-clearing
      const float rdx_m = pm.x() - ray_origin_map.x();
      const float rdy_m = pm.y() - ray_origin_map.y();
      const float ray_r2 = rdx_m * rdx_m + rdy_m * rdy_m;
      if (ray_r2 > 0.09f && ray_r2 < 900.0f) {
        const float ray_dist_xy = std::sqrt(ray_r2);
        const float eff_reach = std::min(ray_dist_xy, max_ray_reach + res_);
        if (dedup_rays) {
          const float az = fastAtan2(rdy_m, rdx_m);
          const int az_i = std::clamp(fastFloor((az + static_cast<float>(M_PI)) * kAzScale), 0, kAzBins - 1);
          const float el_slope = (pm.z() - ray_origin_map.z()) / ray_dist_xy;
          const int el_i = std::clamp(fastFloor((el_slope + 0.36f) * kElSlopeScale), 0, kElBins - 1);
          const int bidx = el_i * kAzBins + az_i;
          auto& bin = ray_bins[static_cast<size_t>(bidx)];
          if (bin.eff_reach <= 0.0f) {
            active_ray_bins.push_back(bidx);
            bin = {pm, po, ray_dist_xy, eff_reach};
          } else if (eff_reach > bin.eff_reach + 0.02f) {
            bin = {pm, po, ray_dist_xy, eff_reach};
          }
        } else {
          direct_rays.push_back({pm, po, ray_dist_xy, eff_reach});
        }
      }

      // Points beyond 6.0m are only used for ray-clearing (never overhead or dynamic hits!)
      if (r2_xy > kInsertR2) continue;

      const bool in_oh_box = (r2_xy <= oh_half * oh_half * 2.1f &&
                              std::abs(bx) <= oh_half && std::abs(by) <= oh_half);
      const bool in_high_open_box = (r2_xy <= 4.5f * 4.5f);

      // Fast pre-rejection using cached 5cm StaticLayerCache::passable_ground_z before 2.5cm TerrainGrid lookup!
      // Keeps exact 2.5cm precision for every point within +-0.08m of the obstacle band or overhead check!
      float zg = local_floor_z;
      TerrainLabel pt_lab = TERRAIN_UNKNOWN;
      if (last_use_prior_) {
        const int mc = fastFloor((pm.x() - origin_x_) * inv_res);
        const int mr = fastFloor((pm.y() - origin_y_) * inv_res);
        if (static_cast<unsigned>(mc) < static_cast<unsigned>(width_) &&
            static_cast<unsigned>(mr) < static_cast<unsigned>(height_)) {
          const size_t midx = static_cast<size_t>(mr) * static_cast<size_t>(width_) + static_cast<size_t>(mc);
          const float cached_gz = sc.passable_ground_z[midx];
          const float approx_z_rel = pm.z() - (dz_frame + (std::isfinite(cached_gz) ? cached_gz : z_cad_robot));
          if (!in_oh_box && approx_z_rel < cfg_.obs_z_min_m - 0.08f) {
            continue;
          }
          if (!in_oh_box && !in_high_open_box && approx_z_rel > cfg_.normal_obs_z_max_m + 0.08f) {
            continue;
          }
        }
        pt_lab = prior_terrain->labelAt(pm.x(), pm.y());
        const float z_cad_pt = prior_terrain->localPassableGroundZ(pm.x(), pm.y(), z_cad_robot);
        zg = dz_frame + z_cad_pt;
      }
      const float z_rel = pm.z() - zg;

      // Diagnostic overhead telemetry
      if (in_oh_box && z_rel >= cfg_.overhead_z_min_m && z_rel <= cfg_.overhead_z_max_m) {
        ++overhead_hits;
      } else if (in_high_open_box && z_rel > cfg_.overhead_z_max_m + 0.30f) {
        ++high_open_hits;
      }

      // B22: When ducked, apply duck_obs_z_max_m ONLY inside inTunnelDuck / TERRAIN_TUNNEL,
      // keeping full normal_obs_z_max_m for open-field and sloped tunnel exits!
      float pt_z_obs_max = cfg_.normal_obs_z_max_m;
      if (last_use_prior_) {
        if (pt_lab == TERRAIN_TUNNEL) {
          const float cl_pt = prior_terrain->clearanceAt(pm.x(), pm.y());
          const float cl_cap = (std::isfinite(cl_pt) && cl_pt > 0.10f && cl_pt < 1.0f)
                                   ? std::max(0.14f, cl_pt - 0.04f)
                                   : cfg_.duck_obs_z_max_m;
          pt_z_obs_max = std::min(cfg_.duck_obs_z_max_m, cl_cap);
        } else if (ducked && prior_terrain->inTunnelDuck(pm.x(), pm.y())) {
          pt_z_obs_max = cfg_.duck_obs_z_max_m;
        }
      } else if (ducked) {
        pt_z_obs_max = cfg_.duck_obs_z_max_m;
      }

      // Fast O(1) height-band reject BEFORE expensive 3D ellipsoid isOnTraversableSurface() check!
      // Rejects ~85-90% of floor & ceiling points with zero behavioral change!
      const float dist_xy = std::sqrt(r2_xy);
      const float pt_z_obs_min =
          cfg_.obs_z_min_m + (last_use_prior_ ? 0.008f : 0.020f) * dist_xy;
      if (z_rel < pt_z_obs_min || z_rel > pt_z_obs_max) continue;

      if (last_use_prior_) {
        const float pz_cal = pm.z() - dz_frame;
        const float tilt_z_pad =
            std::min(0.105f, 0.28f * std::max(0.0f, tilt_rad - 0.08f) * dist_xy);
        const float surf_rz = 0.055f + tilt_z_pad;
        if (prior_terrain->isOnTraversableSurface(pm.x(), pm.y(), pz_cal, 0.14f, surf_rz)) {
          continue;
        }
        if (prior_terrain->isTunnelOverhead(pm.x(), pm.y(), pz_cal, 0.04f)) {
          continue;
        }
      } else if (!coarse_smooth_ground.empty()) {
        const int gc = fastFloor((po.x() - coarse_ox) / kCoarseRes);
        const int gr = fastFloor((po.y() - coarse_oy) / kCoarseRes);
        if (static_cast<unsigned>(gc) < static_cast<unsigned>(kCoarseDim) &&
            static_cast<unsigned>(gr) < static_cast<unsigned>(kCoarseDim)) {
          const size_t gidx = static_cast<size_t>(gr) * static_cast<size_t>(kCoarseDim) + static_cast<size_t>(gc);
          if (coarse_smooth_ground[gidx] && (po.z() - coarse_z_min[gidx]) < 0.08f) {
            continue;
          }
        }
      }

      const int gx = fastFloor(po.x() * inv_res);
      const int gy = fastFloor(po.y() * inv_res);
      size_t slot = 0;
      if (odomGlobalToSlot(gx, gy, slot)) {
        const int16_t z_mm = clampMetersToMm(z_rel);
        if (hit_stamp_[slot] != hstamp) {
          hit_stamp_[slot] = hstamp;
          hit_count_[slot] = 1;
          hit_z_mm_[slot] = z_mm;
          touched_hits.push_back({gx, gy, slot});
        } else {
          if (hit_count_[slot] < 65000) ++hit_count_[slot];
          if (z_mm > hit_z_mm_[slot]) hit_z_mm_[slot] = z_mm;
        }
      }
    }

    // Trace all winning 3D rays using cached StaticLayerCache::passable_ground_z & zero-division ring indexing!
    auto traceRay = [&](const RayCandidate& rc) {
      const float step = res_ * 0.85f;
      const float max_d_dyn = std::min(rc.ray_dist_xy - res_ * 1.5f, max_dyn_clear_r);
      const float max_d_prior = std::min(rc.ray_dist_xy - res_ * 0.75f, cfg_.near_override_radius_m);
      const float max_d = std::max(max_d_dyn, max_d_prior);
      if (max_d <= 0.10f) return;

      const float inv_d = 1.0f / rc.ray_dist_xy;
      const float d_step_ox = (rc.po.x() - ray_origin_odom.x()) * inv_d * step * inv_res;
      const float d_step_oy = (rc.po.y() - ray_origin_odom.y()) * inv_d * step * inv_res;
      const float d_step_oz = (rc.po.z() - ray_origin_odom.z()) * inv_d * step;
      const float d_step_mc = (rc.pm.x() - ray_origin_map.x()) * inv_d * step * inv_res;
      const float d_step_mr = (rc.pm.y() - ray_origin_map.y()) * inv_d * step * inv_res;
      const float d_step_mz = (rc.pm.z() - ray_origin_map.z()) * inv_d * step;

      float qox_c = (ray_origin_odom.x() + (rc.po.x() - ray_origin_odom.x()) * inv_d * 0.10f) * inv_res;
      float qoy_c = (ray_origin_odom.y() + (rc.po.y() - ray_origin_odom.y()) * inv_d * 0.10f) * inv_res;
      float qoz = ray_origin_odom.z() + (rc.po.z() - ray_origin_odom.z()) * inv_d * 0.10f;
      float qmc_f = (ray_origin_map.x() + (rc.pm.x() - ray_origin_map.x()) * inv_d * 0.10f - origin_x_) * inv_res;
      float qmr_f = (ray_origin_map.y() + (rc.pm.y() - ray_origin_map.y()) * inv_d * 0.10f - origin_y_) * inv_res;
      float qmz = ray_origin_map.z() + (rc.pm.z() - ray_origin_map.z()) * inv_d * 0.10f;

      const float odom_floor_z = sensor_odom.z() - cfg_.gimbal_height_m;
      float last_passable_z_cad = z_cad_robot;
      size_t prev_slot = std::numeric_limits<size_t>::max();
      const unsigned udim = static_cast<unsigned>(odom_dim_);
      const unsigned uw = static_cast<unsigned>(width_);
      const unsigned uh = static_cast<unsigned>(height_);

      for (float d = 0.10f; d < max_d;
           d += step, qox_c += d_step_ox, qoy_c += d_step_oy, qoz += d_step_oz,
           qmc_f += d_step_mc, qmr_f += d_step_mr, qmz += d_step_mz) {
        const int gx = fastFloor(qox_c);
        const int gy = fastFloor(qoy_c);
        const int lx = gx - odom_ix0_;
        const int ly = gy - odom_iy0_;
        if (static_cast<unsigned>(lx) >= udim || static_cast<unsigned>(ly) >= udim) continue;
        int rx = lx + odom_rx0_;
        if (rx >= odom_dim_) rx -= odom_dim_;
        int ry = ly + odom_ry0_;
        if (ry >= odom_dim_) ry -= odom_dim_;
        const size_t slot = static_cast<size_t>(ry) * static_cast<size_t>(odom_dim_) + static_cast<size_t>(rx);
        if (slot == prev_slot) continue;
        prev_slot = slot;

        float qz_rel = qoz - odom_floor_z;
        float qz_cad = qz_rel;
        bool in_prior_obs = false;
        bool is_phys_erasable = false;
        bool is_tun_override = false;
        float prior_top_z = std::numeric_limits<float>::quiet_NaN();
        float ray_z_max = ducked ? cfg_.duck_obs_z_max_m : cfg_.normal_obs_z_max_m;

        if (last_use_prior_) {
          const int mc = fastFloor(qmc_f);
          const int mr = fastFloor(qmr_f);
          if (static_cast<unsigned>(mc) < uw && static_cast<unsigned>(mr) < uh) {
            const size_t midx = static_cast<size_t>(mr) * static_cast<size_t>(width_) + static_cast<size_t>(mc);
            if (sc.terrain_passable[midx] != 0) {
              const float gz = sc.passable_ground_z[midx];
              if (std::isfinite(gz)) last_passable_z_cad = gz;
            }
            in_prior_obs = (sc.static_base_occ[midx] != 0);
            is_phys_erasable = (sc.physical_prior_erasable[midx] != 0);
            is_tun_override = (sc.tunnel_override_allowed[midx] != 0);
            prior_top_z = sc.prior_obs_top_z[midx];
            if (sc.tunnel_body_mask[midx] != 0 || (ducked && sc.tunnel_duck_mask[midx] != 0)) {
              ray_z_max = cfg_.duck_obs_z_max_m;
            } else {
              ray_z_max = cfg_.normal_obs_z_max_m;
            }
          } else {
            ray_z_max = cfg_.normal_obs_z_max_m;
          }
          const float q_zg = dz_frame + last_passable_z_cad;
          qz_rel = qmz - q_zg;
          qz_cad = qmz - dz_frame;
        }

        const float ray_z_min = (last_use_prior_ && in_prior_obs)
                                    ? std::max(0.02f, cfg_.obs_z_min_m - 0.04f)
                                    : cfg_.obs_z_min_m;
        if (qz_rel < ray_z_min || qz_rel > ray_z_max) continue;

        auto& cell = odom_ring_[slot];

        // 1. Dynamic Log-Odds ray-clearing (symmetric 6.0m reach + 3D height check!)
        if (d < max_d_dyn) {
          const float cell_z_top = static_cast<float>(cell.z_top_mm) * 0.001f;
          const bool dyn_height_ok =
              (cell.log_odds_q < kLogOddsOccThreshQ) || (qz_rel <= cell_z_top + 0.03f);
          if (dyn_height_ok && cell.log_odds_q > kLogOddsMinQ) {
            cell.log_odds_q = static_cast<int16_t>(
                std::max<int>(kLogOddsMinQ, static_cast<int>(cell.log_odds_q) - kLogOddsRayClearQ));
            if (cell.log_odds_q < 256) {
              cell.sustain_hits = 0;
            }
            if (cell.log_odds_q <= 0) {
              cell.z_top_mm = 0;
            }
          }
        }

        // 2. Prior-wall clearing evidence (B14 height-verified + B20 multi-frame streak!)
        if (d < max_d_prior) {
          bool prior_height_ok = true;
          if (last_use_prior_ && in_prior_obs) {
            if (is_phys_erasable) {
              prior_height_ok = std::isfinite(prior_top_z) && (qz_cad < prior_top_z - 0.05f);
            } else if (is_tun_override) {
              if (std::isfinite(prior_top_z) && (prior_top_z >= last_passable_z_cad + 0.22f)) {
                prior_height_ok = (qz_cad < prior_top_z - 0.05f);
              } else {
                prior_height_ok = (qz_rel <= std::min(ray_z_max, 0.21f));
              }
            }
          }
          if (prior_height_ok) {
            const int16_t qz_cad_mm = clampMetersToMm(qz_cad);
            const float dt_clr = now_rel - cell.last_clear_rel_s;
            if (std::abs(dt_clr) <= 1e-4f) {
              cell.clear_z_cad_mm = std::min(cell.clear_z_cad_mm, qz_cad_mm);
            } else {
              if (dt_clr > 1e-4f && dt_clr <= 0.45f) {
                cell.clear_streak = static_cast<uint8_t>(std::min<int>(255, static_cast<int>(cell.clear_streak) + 1));
              } else {
                cell.clear_streak = 1;
              }
              cell.last_clear_rel_s = now_rel;
              cell.clear_z_cad_mm = qz_cad_mm;
            }
          }
        }
      }
    };

    if (dedup_rays) {
      for (int bidx : active_ray_bins) {
        traceRay(ray_bins[static_cast<size_t>(bidx)]);
      }
    } else {
      for (const auto& rc : direct_rays) {
        traceRay(rc);
      }
    }

    // 1e. O(1) Log-Odds hit updates (zero sort, zero binary search!)
    for (const auto& th : touched_hits) {
      const int cnt = static_cast<int>(hit_count_[th.slot]);
      const int16_t z_mm = hit_z_mm_[th.slot];
      auto& cell = odom_ring_[th.slot];
      const float dt_hit = now_rel - cell.last_hit_rel_s;
      const double prev_ttl = (cell.sustain_hits >= 4) ? sustained_ttl_s : base_ttl_s;
      const bool was_expired = (dt_hit > static_cast<float>(prev_ttl));
      const bool unconfirmed_stale = (cell.log_odds_q < kLogOddsOccThreshQ && dt_hit > 0.35f);
      if (was_expired || unconfirmed_stale) {
        if (cell.log_odds_q > 0) cell.log_odds_q = 0;
        if (was_expired) {
          cell.sustain_hits = 0;
          cell.z_top_mm = 0;
        }
      }

      int delta_q = kLogOddsSingleHitQ;
      bool strong_hit = (cnt >= 2);
      if (cnt >= 2) {
        delta_q += std::min(cnt - 1, 2) * kLogOddsExtraHitQ;
      } else {
        int nbr_hits = 0;
        for (int dr = -1; dr <= 1; ++dr) {
          for (int dc = -1; dc <= 1; ++dc) {
            if (dr == 0 && dc == 0) continue;
            size_t nslot = 0;
            if (odomGlobalToSlot(th.gx + dc, th.gy + dr, nslot) && hit_stamp_[nslot] == hstamp) {
              ++nbr_hits;
            }
          }
        }
        if (nbr_hits >= 3) {
          delta_q += kLogOddsDensePatchBonusQ;
          strong_hit = true;
        }
      }

      int cur_q = static_cast<int>(cell.log_odds_q);
      if (strong_hit) {
        if (cur_q < 0) cur_q = 0;
      } else {
        if (cur_q < kLogOddsFloorSingleQ) cur_q = kLogOddsFloorSingleQ;
      }
      cell.log_odds_q = static_cast<int16_t>(std::clamp<int>(cur_q + delta_q, kLogOddsMinQ, kLogOddsMaxQ));

      if (was_expired || cell.z_top_mm <= 0) {
        cell.z_top_mm = z_mm;
      } else {
        cell.z_top_mm = std::max(cell.z_top_mm, z_mm);
      }
      if (dt_hit > 1e-4f || cell.sustain_hits == 0) {
        if (cell.log_odds_q >= kLogOddsOccThreshQ) {
          cell.sustain_hits = static_cast<uint8_t>(std::min<int>(255, static_cast<int>(cell.sustain_hits) + 1));
        }
      }
      cell.last_hit_rel_s = now_rel;
      if (cell.log_odds_q >= kLogOddsOccThreshQ) {
        cell.clear_streak = 0;
        cell.last_clear_rel_s = -1e6f;
      }
    }

    overhead_hit_count_ = overhead_hits;
    overhead_clear_now_ = (overhead_hits < cfg_.overhead_min_points);
    overhead_saw_open_above_ = (high_open_hits >= 3) ||
                               (cloud_in_gimbal.size() >= 30 && overhead_hits == 0);
  }

  // 2. Local-ROI fusion: project rolling odom ring buffer into map frame (only inside active ROI!)
  const float roi_rad_m = std::max(cfg_.dynamic_ray_clear_radius_m, cfg_.near_override_radius_m) + 1.5f;
  int roi_c0 = 0, roi_c1 = width_ - 1, roi_r0 = 0, roi_r1 = height_ - 1;
  if (last_use_prior_) {
    const int roi_cells = static_cast<int>(std::ceil(roi_rad_m / res_));
    int rc = 0, rr = 0;
    worldToCell(robot_map_xy.x(), robot_map_xy.y(), rc, rr);
    const int rc_clamped = std::clamp(rc, -roi_cells, width_ + roi_cells);
    const int rr_clamped = std::clamp(rr, -roi_cells, height_ + roi_cells);
    roi_c0 = std::max(0, rc_clamped - roi_cells);
    roi_c1 = std::min(width_ - 1, rc_clamped + roi_cells);
    roi_r0 = std::max(0, rr_clamped - roi_cells);
    roi_r1 = std::min(height_ - 1, rr_clamped + roi_cells);
  }

  bool any_occ_changed = static_rebuilt || force_reproj || !esdf_cache_valid_;

  // Restore any previously dirty occupancy cells outside the new ROI back to immutable static_cache_
  // (NOTE: never modify signed_esdf_ here; Step 3 manages signed_esdf_ independently via prev_esdf_dirty_!)
  if (prev_occ_dirty_c0_ <= prev_occ_dirty_c1_ && prev_occ_dirty_r0_ <= prev_occ_dirty_r1_) {
    for (int r = prev_occ_dirty_r0_; r <= prev_occ_dirty_r1_; ++r) {
      const size_t row_off = static_cast<size_t>(r) * static_cast<size_t>(width_);
      const bool row_in_new = (r >= roi_r0 && r <= roi_r1);
      for (int c = prev_occ_dirty_c0_; c <= prev_occ_dirty_c1_; ++c) {
        if (row_in_new && c >= roi_c0 && c <= roi_c1) continue;
        const size_t idx = row_off + static_cast<size_t>(c);
        const uint8_t base_s = sc.static_base_occ[idx];
        static_occ_[idx] = base_s;
        raw_dyn_occ_[idx] = 0;
        dyn_occ_[idx] = 0;
        if (has_tunnel_dyn_pinch_) tunnel_dyn_pinch_[idx] = 0;
        if (fused_occ_[idx] != base_s) {
          fused_occ_[idx] = base_s;
          any_occ_changed = true;
        }
      }
    }
  }

  const Eigen::Isometry3d T_odom_map = T_map_odom.inverse();
  const Eigen::Matrix2f R_om = T_odom_map.linear().topLeftCorner<2, 2>().cast<float>();
  const Eigen::Vector2f t_om = T_odom_map.translation().head<2>().cast<float>();
  const float near_r2 = cfg_.near_override_radius_m * cfg_.near_override_radius_m;
  const bool free_clear_en = last_use_prior_ && cfg_.allow_free_prior_ray_clear;
  const double confirm_s = std::max(0.0, static_cast<double>(cfg_.prior_clear_confirm_s));
  const double hold_s = std::max(0.5, static_cast<double>(cfg_.prior_clear_hold_s));
  const float max_global_z = std::max(cfg_.normal_obs_z_max_m, cfg_.duck_obs_z_max_m);

  bool any_confirmed_clear = false;
  bool any_local_erased = false;
  bool has_any_raw_dyn = false;
  bool has_any_odom_active = false;
  double next_expiry = 1e18;

  int dyn_c0 = width_, dyn_c1 = -1, dyn_r0 = height_, dyn_r1 = -1;
  int erase_c0 = width_, erase_c1 = -1, erase_r0 = height_, erase_r1 = -1;
  int conf_c0 = width_, conf_c1 = -1, conf_r0 = height_, conf_r1 = -1;

  // Preserve/expire any active confirmed_prior_cleared_ cells lying outside the current ROI
  std::vector<size_t> next_active_prior_clear;
  if (free_clear_en && !active_prior_clear_cells_.empty()) {
    next_active_prior_clear.reserve(active_prior_clear_cells_.size());
    for (size_t idx : active_prior_clear_cells_) {
      const int r = static_cast<int>(idx / static_cast<size_t>(width_));
      const int c = static_cast<int>(idx % static_cast<size_t>(width_));
      if (c >= roi_c0 && c <= roi_c1 && r >= roi_r0 && r <= roi_r1) continue;
      auto& st = prior_clear_state_[idx];
      if (now_s <= st.confirmed_until_s) {
        confirmed_prior_cleared_[idx] = 1;
        static_occ_[idx] = 0;
        if (fused_occ_[idx] != 0) {
          fused_occ_[idx] = 0;
          any_occ_changed = true;
        }
        any_confirmed_clear = true;
        any_local_erased = true;
        erase_c0 = std::min(erase_c0, c);
        erase_c1 = std::max(erase_c1, c);
        erase_r0 = std::min(erase_r0, r);
        erase_r1 = std::max(erase_r1, r);
        conf_c0 = std::min(conf_c0, c);
        conf_c1 = std::max(conf_c1, c);
        conf_r0 = std::min(conf_r0, r);
        conf_r1 = std::max(conf_r1, r);
        next_expiry = std::min(next_expiry, st.confirmed_until_s);
        next_active_prior_clear.push_back(idx);
      } else {
        confirmed_prior_cleared_[idx] = 0;
      }
    }
  } else if (!free_clear_en && !active_prior_clear_cells_.empty()) {
    for (size_t idx : active_prior_clear_cells_) {
      confirmed_prior_cleared_[idx] = 0;
    }
    active_prior_clear_cells_.clear();
  }

  const float inv_res_reproj = 1.0f / res_;
  const unsigned udim_reproj = static_cast<unsigned>(odom_dim_);
  for (int r = roi_r0; r <= roi_r1; ++r) {
    const float wy = origin_y_ + (static_cast<float>(r) + 0.5f) * res_;
    const bool y_out = (wy < arena_ymin_ || wy > arena_ymax_);
    const size_t row_off = static_cast<size_t>(r) * static_cast<size_t>(width_);
    // Incremental affine projection directly in odom cell units (zero divss, zero floorf, zero idiv!)
    const float wx0 = origin_x_ + (static_cast<float>(roi_c0) + 0.5f) * res_;
    float po_xc = (R_om(0, 0) * wx0 + R_om(0, 1) * wy + t_om.x()) * inv_res_reproj;
    float po_yc = (R_om(1, 0) * wx0 + R_om(1, 1) * wy + t_om.y()) * inv_res_reproj;
    const float dpo_xc = R_om(0, 0);
    const float dpo_yc = R_om(1, 0);

    for (int c = roi_c0; c <= roi_c1; ++c, po_xc += dpo_xc, po_yc += dpo_yc) {
      const float wx = origin_x_ + (static_cast<float>(c) + 0.5f) * res_;
      const size_t idx = row_off + static_cast<size_t>(c);

      uint8_t s_occ = sc.static_base_occ[idx];
      if (has_tunnel_dyn_pinch_) tunnel_dyn_pinch_[idx] = 0;

      uint8_t raw_d_occ = 0;
      bool ray_cleared = false;
      bool fresh_ray_clear = false;
      uint8_t clr_streak = 0;
      float clr_z_cad = 1e9f;
      double cell_hit_exp = 1e18;
      double cell_clr_exp = 1e18;

      const int ogx = fastFloor(po_xc);
      const int ogy = fastFloor(po_yc);
      const int lx = ogx - odom_ix0_;
      const int ly = ogy - odom_iy0_;
      if (static_cast<unsigned>(lx) < udim_reproj && static_cast<unsigned>(ly) < udim_reproj) {
        int rx = lx + odom_rx0_;
        if (rx >= odom_dim_) rx -= odom_dim_;
        int ry = ly + odom_ry0_;
        if (ry >= odom_dim_) ry -= odom_dim_;
        const size_t oslot = static_cast<size_t>(ry) * static_cast<size_t>(odom_dim_) + static_cast<size_t>(rx);
        auto& cell = odom_ring_[oslot];
        if (cell.log_odds_q >= kLogOddsOccThreshQ) {
          const double cell_ttl = (cell.sustain_hits >= 4) ? sustained_ttl_s : base_ttl_s;
          const float age = now_rel - cell.last_hit_rel_s;
          if (age >= -1e-3f && static_cast<double>(age) <= cell_ttl) {
            // Lazy B22 height-ceiling check (avoids O(1.64M) scan in setObsZMax / setDuckObsZMax!)
            const float z_top_m = static_cast<float>(cell.z_top_mm) * 0.001f;
            float cell_z_max = cfg_.normal_obs_z_max_m;
            if (last_use_prior_) {
              if (sc.tunnel_body_mask[idx] != 0 || (ducked && sc.tunnel_duck_mask[idx] != 0)) {
                cell_z_max = cfg_.duck_obs_z_max_m;
              }
            } else if (ducked) {
              cell_z_max = cfg_.duck_obs_z_max_m;
            }
            if (z_top_m <= cell_z_max + 1e-4f) {
              raw_d_occ = 1;
              has_any_odom_active = true;
              cell_hit_exp = odom_time_origin_s_ + static_cast<double>(cell.last_hit_rel_s) + cell_ttl;
              next_expiry = std::min(next_expiry, cell_hit_exp);
            } else if (z_top_m > max_global_z + 1e-4f) {
              // Permanently above both ceilings -> lazily purge cell in O(1)
              cell.log_odds_q = 0;
              cell.z_top_mm = 0;
              cell.sustain_hits = 0;
            }
          }
        }
        if (s_occ && cell.clear_streak > 0) {
          const float clr_age = now_rel - cell.last_clear_rel_s;
          if (clr_age >= -1e-3f && static_cast<double>(clr_age) <= static_cast<double>(cfg_.obstacle_ttl_s)) {
            ray_cleared = true;
            clr_streak = cell.clear_streak;
            clr_z_cad = static_cast<float>(cell.clear_z_cad_mm) * 0.001f;
            cell_clr_exp = odom_time_origin_s_ + static_cast<double>(cell.last_clear_rel_s) +
                           static_cast<double>(cfg_.obstacle_ttl_s);
            if (std::abs(clr_age) <= 1e-4f) {
              fresh_ray_clear = true;
            }
          }
        }
      }

      // Tiered physical prior-obstacle ray-clearing (B14 height-verified, when allow_free_prior_ray_clear == true)
      uint8_t conf_clear = 0;
      if (free_clear_en && s_occ && sc.physical_prior_erasable[idx] &&
          !y_out && wx >= arena_xmin_ && wx <= arena_xmax_) {
        auto& st = prior_clear_state_[idx];
        if (now_s < st.last_ray_s - 1e-4 || now_s < st.confirmed_until_s - hold_s - 0.5) {
          st = PriorClearState{};
        }
        if (raw_d_occ) {
          st = PriorClearState{};
        } else if (ingest_new_cloud && fresh_ray_clear) {
          const float top_z = sc.prior_obs_top_z[idx];
          const bool height_verified = std::isfinite(top_z) && (clr_z_cad < top_z - 0.05f);
          const float dx = wx - robot_map_xy.x();
          const float dy = wy - robot_map_xy.y();
          if (height_verified && (dx * dx + dy * dy <= near_r2)) {
            if (st.streak_frames == 0 || (now_s - st.last_ray_s) > 0.35) {
              st.streak_start_s = now_s;
              st.streak_frames = 1;
            } else {
              ++st.streak_frames;
            }
            st.last_ray_s = now_s;
            if (st.streak_frames >= 3 && (now_s - st.streak_start_s) + 1e-6 >= confirm_s) {
              st.confirmed_until_s = now_s + hold_s;
            }
          }
        }
        if (!raw_d_occ && now_s <= st.confirmed_until_s) {
          conf_clear = 1;
          any_confirmed_clear = true;
          s_occ = 0;
          conf_c0 = std::min(conf_c0, c);
          conf_c1 = std::max(conf_c1, c);
          conf_r0 = std::min(conf_r0, r);
          conf_r1 = std::max(conf_r1, r);
          next_expiry = std::min(next_expiry, st.confirmed_until_s);
          next_active_prior_clear.push_back(idx);
        }
      }
      confirmed_prior_cleared_[idx] = conf_clear;

      // Near-field 3.0m tunnel / narrow-corridor drift override (B20: multi-frame >=2 + height-verified!)
      if (s_occ && corridor_override_active && sc.tunnel_override_allowed[idx] &&
          !y_out && wx >= arena_xmin_ && wx <= arena_xmax_ &&
          ray_cleared && clr_streak >= 2 && !raw_d_occ) {
        const float dx = wx - robot_map_xy.x();
        const float dy = wy - robot_map_xy.y();
        if (dx * dx + dy * dy <= near_r2) {
          s_occ = 0;
          has_any_odom_active = true;
          next_expiry = std::min(next_expiry, cell_clr_exp);
        }
      }

      static_occ_[idx] = s_occ;
      if (sc.static_base_occ[idx] != 0 && s_occ == 0) {
        any_local_erased = true;
        erase_c0 = std::min(erase_c0, c);
        erase_c1 = std::max(erase_c1, c);
        erase_r0 = std::min(erase_r0, r);
        erase_r1 = std::max(erase_r1, r);
      }

      raw_dyn_occ_[idx] = raw_d_occ;
      dyn_occ_[idx] = raw_d_occ;
      if (raw_d_occ) {
        has_any_raw_dyn = true;
        dyn_c0 = std::min(dyn_c0, c);
        dyn_c1 = std::max(dyn_c1, c);
        dyn_r0 = std::min(dyn_r0, r);
        dyn_r1 = std::max(dyn_r1, r);
      }
    }
  }
  active_prior_clear_cells_.swap(next_active_prior_clear);

  // 2a. Update global-planning static ESDF ONLY inside local ROI when confirmed_prior_cleared_ changed!
  bool planning_static_changed = false;
  if (any_confirmed_clear != has_confirmed_prior_clear_ ||
      (any_confirmed_clear && confirmed_prior_cleared_ != prev_confirmed_prior_cleared_)) {
    planning_static_changed = true;
    has_confirmed_prior_clear_ = any_confirmed_clear;
    prev_confirmed_prior_cleared_ = confirmed_prior_cleared_;
    any_occ_changed = true;
    if (has_confirmed_prior_clear_) {
      if (!planning_static_esdf_initialized_ || planning_static_esdf_.size() != sc.static_signed_esdf.size()) {
        planning_static_occ_ = sc.static_base_occ;
        planning_static_esdf_ = sc.static_signed_esdf;
        planning_static_esdf_initialized_ = true;
        prev_plan_clear_c0_ = 1;
        prev_plan_clear_c1_ = 0;
        prev_plan_clear_r0_ = 1;
        prev_plan_clear_r1_ = 0;
      }
      // Compute union of previous and current confirmed-clear boxes so restored cells also update cleanly!
      int uc0 = conf_c0, uc1 = conf_c1, ur0 = conf_r0, ur1 = conf_r1;
      if (prev_plan_clear_c0_ <= prev_plan_clear_c1_) {
        uc0 = std::min(uc0, prev_plan_clear_c0_);
        uc1 = std::max(uc1, prev_plan_clear_c1_);
        ur0 = std::min(ur0, prev_plan_clear_r0_);
        ur1 = std::max(ur1, prev_plan_clear_r1_);
      }
      for (int r = ur0; r <= ur1; ++r) {
        const size_t row_off = static_cast<size_t>(r) * static_cast<size_t>(width_);
        for (int c = uc0; c <= uc1; ++c) {
          const size_t idx = row_off + static_cast<size_t>(c);
          planning_static_occ_[idx] = (sc.static_base_occ[idx] && !confirmed_prior_cleared_[idx]) ? 1 : 0;
        }
      }
      const int margin_cells = std::max(30, static_cast<int>(std::ceil(2.0f / res_)));
      const int pc0 = std::max(0, uc0 - margin_cells);
      const int pc1 = std::min(width_ - 1, uc1 + margin_cells);
      const int pr0 = std::max(0, ur0 - margin_cells);
      const int pr1 = std::min(height_ - 1, ur1 + margin_cells);
      std::vector<float> local_out, local_in;
      auto& d_out = cfg_.reuse_edt_buffers ? edt_d_out_ : local_out;
      auto& d_in = cfg_.reuse_edt_buffers ? edt_d_in_ : local_in;
      computeDualSignedEdtRoi(planning_static_occ_.data(), pc0, pc1, pr0, pr1, d_out, d_in);
      const int rw = pc1 - pc0 + 1;
      for (int r = pr0; r <= pr1; ++r) {
        const size_t row_off = static_cast<size_t>(r) * static_cast<size_t>(width_);
        const size_t rrow_off = static_cast<size_t>(r - pr0) * static_cast<size_t>(rw);
        for (int c = pc0; c <= pc1; ++c) {
          const size_t gidx = row_off + static_cast<size_t>(c);
          const size_t ridx = rrow_off + static_cast<size_t>(c - pc0);
          const int edx = std::max({0, conf_c0 - c, c - conf_c1});
          const int edy = std::max({0, conf_r0 - r, r - conf_r1});
          const float dist_to_erased = std::hypot(static_cast<float>(edx), static_cast<float>(edy)) * res_;
          int bd_cells = 1000000;
          if (pc0 > 0) bd_cells = std::min(bd_cells, c - pc0);
          if (pc1 < width_ - 1) bd_cells = std::min(bd_cells, pc1 - c);
          if (pr0 > 0) bd_cells = std::min(bd_cells, r - pr0);
          if (pr1 < height_ - 1) bd_cells = std::min(bd_cells, pr1 - r);
          const float dist_to_border = static_cast<float>(bd_cells) * res_;
          const float sd_s = sc.static_signed_esdf[gidx];
          if (planning_static_occ_[gidx] == 0) {
            float sd = d_out[ridx] - 0.5f * res_;
            if (sd_s > 0.0f && (sd_s + res_ < dist_to_erased || dist_to_border < 0.75f)) {
              sd = std::min(sd, sd_s);
            }
            planning_static_esdf_[gidx] = sd;
          } else {
            float sd = -(d_in[ridx] - 0.5f * res_);
            if (sc.static_base_occ[gidx] != 0 && dist_to_border < 0.75f && dist_to_border < dist_to_erased) {
              sd = std::max(sd, sd_s);
            }
            planning_static_esdf_[gidx] = sd;
          }
        }
      }
      prev_plan_clear_c0_ = conf_c0;
      prev_plan_clear_c1_ = conf_c1;
      prev_plan_clear_r0_ = conf_r0;
      prev_plan_clear_r1_ = conf_r1;
    } else {
      planning_static_esdf_initialized_ = false;
      prev_plan_clear_c0_ = 1;
      prev_plan_clear_c1_ = 0;
      prev_plan_clear_r0_ = 1;
      prev_plan_clear_r1_ = 0;
    }
  }

  // 2b. Mask out known static wall grazes from dyn_occ_ (inside tight dyn bbox ONLY!):
  //     - Inside aligned_corridor_mask (tunnels, slopes, static 2-sided narrow corridors): suppress static
  //       wall-grazing returns (eff_static < 0.18m) while keeping genuine mid-corridor obstacles (eff_static >= 0.18m)
  //       100% live (and triggering B10 Tunnel Centerline Dynamic Obstacle Pinch inside tunnel_body_mask).
  //     - Outside aligned corridors: mask out kWallDilate=2 (0.10m) grazing returns hugging static walls.
  std::vector<std::pair<int, int>> tunnel_center_dyn;
  bool has_any_dyn = false;
  int mdyn_c0 = width_, mdyn_c1 = -1, mdyn_r0 = height_, mdyn_r1 = -1;
  if (has_any_raw_dyn) {
    if (last_use_prior_) {
      constexpr int kWallDilate = 2;
      const float* eff_static = has_confirmed_prior_clear_
                                    ? planning_static_esdf_.data()
                                    : sc.static_signed_esdf.data();
      for (int r = dyn_r0; r <= dyn_r1; ++r) {
        const float wy = origin_y_ + (static_cast<float>(r) + 0.5f) * res_;
        const size_t row_off = static_cast<size_t>(r) * static_cast<size_t>(width_);
        for (int c = dyn_c0; c <= dyn_c1; ++c) {
          const size_t idx = row_off + static_cast<size_t>(c);
          if (!dyn_occ_[idx]) continue;
          const float wx = origin_x_ + (static_cast<float>(c) + 0.5f) * res_;
          if (wx < arena_xmin_ || wx > arena_xmax_ || wy < arena_ymin_ || wy > arena_ymax_) {
            dyn_occ_[idx] = 0;
            continue;
          }
          if (sc.aligned_corridor_mask[idx] != 0) {
            if (eff_static[idx] < 0.18f) {
              dyn_occ_[idx] = 0;
              continue;
            }
            if (sc.tunnel_body_mask[idx] != 0) {
              tunnel_center_dyn.emplace_back(c, r);
            }
          } else {
            bool near_static = false;
            const int r0 = std::max(0, r - kWallDilate);
            const int r1 = std::min(height_ - 1, r + kWallDilate);
            const int c0 = std::max(0, c - kWallDilate);
            const int c1 = std::min(width_ - 1, c + kWallDilate);
            for (int rr = r0; rr <= r1 && !near_static; ++rr) {
              const size_t srow = static_cast<size_t>(rr) * static_cast<size_t>(width_);
              for (int cc = c0; cc <= c1; ++cc) {
                if (static_occ_[srow + static_cast<size_t>(cc)]) {
                  near_static = true;
                  break;
                }
              }
            }
            if (near_static) {
              dyn_occ_[idx] = 0;
              continue;
            }
          }
          has_any_dyn = true;
          mdyn_c0 = std::min(mdyn_c0, c);
          mdyn_c1 = std::max(mdyn_c1, c);
          mdyn_r0 = std::min(mdyn_r0, r);
          mdyn_r1 = std::max(mdyn_r1, r);
        }
      }
    } else {
      has_any_dyn = true;
      mdyn_c0 = dyn_c0;
      mdyn_c1 = dyn_c1;
      mdyn_r0 = dyn_r0;
      mdyn_r1 = dyn_r1;
    }
  }

  const bool prev_tunnel_dyn_pinch = has_tunnel_dyn_pinch_;
  has_tunnel_dyn_pinch_ = false;
  if (!tunnel_center_dyn.empty()) {
    const int pinch_rad = std::max(2, static_cast<int>(std::ceil(0.30f / res_)));
    const int pinch_r2 = pinch_rad * pinch_rad;
    for (const auto& [tc, tr] : tunnel_center_dyn) {
      const int pr0 = std::max(0, tr - pinch_rad);
      const int pr1 = std::min(height_ - 1, tr + pinch_rad);
      const int pc0 = std::max(0, tc - pinch_rad);
      const int pc1 = std::min(width_ - 1, tc + pinch_rad);
      for (int rr = pr0; rr <= pr1; ++rr) {
        const int dy = rr - tr;
        const size_t row_off = static_cast<size_t>(rr) * static_cast<size_t>(width_);
        for (int cc = pc0; cc <= pc1; ++cc) {
          const int dx = cc - tc;
          if (dx * dx + dy * dy > pinch_r2) continue;
          const size_t nidx = row_off + static_cast<size_t>(cc);
          if (sc.tunnel_body_mask[nidx] != 0) {
            tunnel_dyn_pinch_[nidx] = 1;
            has_tunnel_dyn_pinch_ = true;
          }
        }
      }
    }
  }

  // 2c. Fuse active ROI occupancy:
  //     - Normal ticks (!any_local_erased): use wall-masked dyn_occ_ so localization wall-grazes never
  //       pinch narrow corridors or cause false GOAL_IN_OBSTACLE_RAM near static walls!
  //     - Active drift-override ticks (any_local_erased): retain raw_dyn_occ_ in fused_occ_ / signed_esdf_
  //       so MPPI centers cleanly against the real shifted physical walls while global planning keeps its
  //       wall-masked planning_esdf_!
  {
    const uint8_t* eff_dyn = any_local_erased ? raw_dyn_occ_.data() : dyn_occ_.data();
    for (int r = roi_r0; r <= roi_r1; ++r) {
      const size_t row_off = static_cast<size_t>(r) * static_cast<size_t>(width_);
      for (int c = roi_c0; c <= roi_c1; ++c) {
        const size_t idx = row_off + static_cast<size_t>(c);
        const uint8_t new_fused = (static_occ_[idx] || eff_dyn[idx]) ? 1 : 0;
        if (new_fused != fused_occ_[idx]) {
          fused_occ_[idx] = new_fused;
          any_occ_changed = true;
        }
      }
    }
  }
  if (any_local_erased != any_local_static_erased_ ||
      has_any_dyn != has_any_dyn_ ||
      has_tunnel_dyn_pinch_ != prev_tunnel_dyn_pinch ||
      (any_local_erased && (has_any_dyn || use_separate_planning_esdf_) && ingest_new_cloud)) {
    any_occ_changed = true;
  }

  // 3. Expire timed tactical masks + Fast Local-ROI Transposed Signed ESDF!
  if (tactical_mask_->activeLayerCount() > 0) {
    mutableTacticalMask().expireLayers(now_s);
  }

  if (cfg_.cache_unchanged_esdf && esdf_cache_valid_ && !any_occ_changed) {
    last_edt_skipped_ = true;
  } else {
    last_edt_skipped_ = false;
    ++map_version_;

    const bool prev_separate_plan = use_separate_planning_esdf_;
    if (!has_any_dyn && !any_local_erased) {
      // Zero wall-masked dynamic/erased changes -> restore prev_esdf_dirty_ back to immutable static_signed_esdf!
      if (prev_esdf_dirty_c0_ <= prev_esdf_dirty_c1_ && prev_esdf_dirty_r0_ <= prev_esdf_dirty_r1_) {
        for (int r = prev_esdf_dirty_r0_; r <= prev_esdf_dirty_r1_; ++r) {
          const size_t row_off = static_cast<size_t>(r) * static_cast<size_t>(width_);
          for (int c = prev_esdf_dirty_c0_; c <= prev_esdf_dirty_c1_; ++c) {
            const size_t idx = row_off + static_cast<size_t>(c);
            signed_esdf_[idx] = sc.static_signed_esdf[idx];
          }
        }
      }
      prev_esdf_dirty_c0_ = 1;
      prev_esdf_dirty_c1_ = 0;
      prev_esdf_dirty_r0_ = 1;
      prev_esdf_dirty_r1_ = 0;
      use_separate_planning_esdf_ = false;
    } else if (!last_use_prior_) {
      // No-prior compact local map: full-map transposed Dual Signed EDT (<0.3ms!)
      computeDualSignedEdtFull(fused_occ_, signed_esdf_);
      prev_esdf_dirty_c0_ = 0;
      prev_esdf_dirty_c1_ = width_ - 1;
      prev_esdf_dirty_r0_ = 0;
      prev_esdf_dirty_r1_ = height_ - 1;
      use_separate_planning_esdf_ = false;
    } else if (!any_local_erased) {
      // Fast Path Case 1 (95%+ of ticks): NO static walls erased locally ->
      // exact wall-masked fused ESDF is min(static_signed_esdf, local_dyn_esdf(dyn_occ_)) over tight bbox!
      const int dyn_margin = std::max(20, static_cast<int>(std::ceil(1.20f / res_)));
      const int ec0 = std::max(0, mdyn_c0 - dyn_margin);
      const int ec1 = std::min(width_ - 1, mdyn_c1 + dyn_margin);
      const int er0 = std::max(0, mdyn_r0 - dyn_margin);
      const int er1 = std::min(height_ - 1, mdyn_r1 + dyn_margin);

      // Restore any cells in prev_esdf_dirty_ outside [ec0..ec1] x [er0..er1] back to static_signed_esdf
      if (prev_esdf_dirty_c0_ <= prev_esdf_dirty_c1_ && prev_esdf_dirty_r0_ <= prev_esdf_dirty_r1_) {
        for (int r = prev_esdf_dirty_r0_; r <= prev_esdf_dirty_r1_; ++r) {
          const size_t row_off = static_cast<size_t>(r) * static_cast<size_t>(width_);
          const bool r_in = (r >= er0 && r <= er1);
          for (int c = prev_esdf_dirty_c0_; c <= prev_esdf_dirty_c1_; ++c) {
            if (r_in && c >= ec0 && c <= ec1) continue;
            const size_t idx = row_off + static_cast<size_t>(c);
            signed_esdf_[idx] = sc.static_signed_esdf[idx];
          }
        }
      }

      // Compute d_out on [ec0..ec1] x [er0..er1], and d_in ONLY on tight [mdyn_c0-1..mdyn_c1+1] x [mdyn_r0-1..mdyn_r1+1]!
      const int ic0 = std::max(0, mdyn_c0 - 1);
      const int ic1 = std::min(width_ - 1, mdyn_c1 + 1);
      const int ir0 = std::max(0, mdyn_r0 - 1);
      const int ir1 = std::min(height_ - 1, mdyn_r1 + 1);
      std::vector<float> local_out, local_in;
      auto& d_out = cfg_.reuse_edt_buffers ? edt_d_out_ : local_out;
      auto& d_in = cfg_.reuse_edt_buffers ? edt_d_in_ : local_in;
      computeSingleEdtRoi(dyn_occ_.data(), ec0, ec1, er0, er1, 1, d_out);
      computeSingleEdtRoi(dyn_occ_.data(), ic0, ic1, ir0, ir1, 0, d_in);
      const int rw = ec1 - ec0 + 1;
      const int irw = ic1 - ic0 + 1;
      for (int r = er0; r <= er1; ++r) {
        const size_t row_off = static_cast<size_t>(r) * static_cast<size_t>(width_);
        const size_t rrow_off = static_cast<size_t>(r - er0) * static_cast<size_t>(rw);
        for (int c = ec0; c <= ec1; ++c) {
          const size_t gidx = row_off + static_cast<size_t>(c);
          float dyn_sd = 0.0f;
          if (dyn_occ_[gidx] != 0) {
            const size_t iidx = static_cast<size_t>(r - ir0) * static_cast<size_t>(irw) + static_cast<size_t>(c - ic0);
            dyn_sd = -(d_in[iidx] - 0.5f * res_);
          } else {
            const size_t ridx = rrow_off + static_cast<size_t>(c - ec0);
            dyn_sd = d_out[ridx] - 0.5f * res_;
          }
          signed_esdf_[gidx] = std::min(sc.static_signed_esdf[gidx], dyn_sd);
        }
      }
      prev_esdf_dirty_c0_ = ec0;
      prev_esdf_dirty_c1_ = ec1;
      prev_esdf_dirty_r0_ = er0;
      prev_esdf_dirty_r1_ = er1;
      use_separate_planning_esdf_ = false;
    } else {
      // Fast Path Case 2: Local prior walls were erased -> transposed Dual EDT on fused_occ_
      // over expanded ROI around erased + dynamic boxes with exact ROI-border static fusion!
      const int erase_margin = std::max(30, static_cast<int>(std::ceil(2.0f / res_)));
      const int dyn_margin = std::max(20, static_cast<int>(std::ceil(1.20f / res_)));
      int ec0 = std::max(0, erase_c0 - erase_margin);
      int ec1 = std::min(width_ - 1, erase_c1 + erase_margin);
      int er0 = std::max(0, erase_r0 - erase_margin);
      int er1 = std::min(height_ - 1, erase_r1 + erase_margin);
      if (has_any_raw_dyn) {
        ec0 = std::min(ec0, std::max(0, dyn_c0 - dyn_margin));
        ec1 = std::max(ec1, std::min(width_ - 1, dyn_c1 + dyn_margin));
        er0 = std::min(er0, std::max(0, dyn_r0 - dyn_margin));
        er1 = std::max(er1, std::min(height_ - 1, dyn_r1 + dyn_margin));
      }

      if (prev_esdf_dirty_c0_ <= prev_esdf_dirty_c1_ && prev_esdf_dirty_r0_ <= prev_esdf_dirty_r1_) {
        for (int r = prev_esdf_dirty_r0_; r <= prev_esdf_dirty_r1_; ++r) {
          const size_t row_off = static_cast<size_t>(r) * static_cast<size_t>(width_);
          const bool r_in = (r >= er0 && r <= er1);
          for (int c = prev_esdf_dirty_c0_; c <= prev_esdf_dirty_c1_; ++c) {
            if (r_in && c >= ec0 && c <= ec1) continue;
            const size_t idx = row_off + static_cast<size_t>(c);
            signed_esdf_[idx] = sc.static_signed_esdf[idx];
          }
        }
      }

      std::vector<float> local_out, local_in;
      auto& d_out = cfg_.reuse_edt_buffers ? edt_d_out_ : local_out;
      auto& d_in = cfg_.reuse_edt_buffers ? edt_d_in_ : local_in;
      computeDualSignedEdtRoi(fused_occ_.data(), ec0, ec1, er0, er1, d_out, d_in);
      const int rw = ec1 - ec0 + 1;
      for (int r = er0; r <= er1; ++r) {
        const size_t row_off = static_cast<size_t>(r) * static_cast<size_t>(width_);
        const size_t rrow_off = static_cast<size_t>(r - er0) * static_cast<size_t>(rw);
        for (int c = ec0; c <= ec1; ++c) {
          const size_t gidx = row_off + static_cast<size_t>(c);
          const size_t ridx = rrow_off + static_cast<size_t>(c - ec0);
          const int edx = std::max({0, erase_c0 - c, c - erase_c1});
          const int edy = std::max({0, erase_r0 - r, r - erase_r1});
          const float dist_to_erased = std::hypot(static_cast<float>(edx), static_cast<float>(edy)) * res_;
          int bd_cells = 1000000;
          if (ec0 > 0) bd_cells = std::min(bd_cells, c - ec0);
          if (ec1 < width_ - 1) bd_cells = std::min(bd_cells, ec1 - c);
          if (er0 > 0) bd_cells = std::min(bd_cells, r - er0);
          if (er1 < height_ - 1) bd_cells = std::min(bd_cells, er1 - r);
          const float dist_to_border = static_cast<float>(bd_cells) * res_;
          const float sd_s = sc.static_signed_esdf[gidx];

          if (fused_occ_[gidx] == 0) {
            float sd = d_out[ridx] - 0.5f * res_;
            if (sd_s > 0.0f && (sd_s + res_ < dist_to_erased || dist_to_border < 0.75f)) {
              sd = std::min(sd, sd_s);
            }
            signed_esdf_[gidx] = sd;
          } else {
            float sd = -(d_in[ridx] - 0.5f * res_);
            if (sc.static_base_occ[gidx] != 0 && dist_to_border < 0.75f && dist_to_border < dist_to_erased) {
              sd = std::max(sd, sd_s);
            }
            signed_esdf_[gidx] = sd;
          }
        }
      }
      prev_esdf_dirty_c0_ = ec0;
      prev_esdf_dirty_c1_ = ec1;
      prev_esdf_dirty_r0_ = er0;
      prev_esdf_dirty_r1_ = er1;

      // Maintain wall-masked planning_esdf_ only if genuine mid-corridor/open dyn_occ_ exists during override
      if (has_any_dyn) {
        const auto& eff_static_vec = has_confirmed_prior_clear_ ? planning_static_esdf_ : sc.static_signed_esdf;
        if (!prev_separate_plan || planning_static_changed || planning_esdf_.size() != eff_static_vec.size()) {
          planning_esdf_ = eff_static_vec;
          prev_plan_esdf_dirty_c0_ = 1;
          prev_plan_esdf_dirty_c1_ = 0;
          prev_plan_esdf_dirty_r0_ = 1;
          prev_plan_esdf_dirty_r1_ = 0;
        }
        const int pec0 = std::max(0, mdyn_c0 - dyn_margin);
        const int pec1 = std::min(width_ - 1, mdyn_c1 + dyn_margin);
        const int per0 = std::max(0, mdyn_r0 - dyn_margin);
        const int per1 = std::min(height_ - 1, mdyn_r1 + dyn_margin);
        if (prev_plan_esdf_dirty_c0_ <= prev_plan_esdf_dirty_c1_ &&
            prev_plan_esdf_dirty_r0_ <= prev_plan_esdf_dirty_r1_) {
          for (int r = prev_plan_esdf_dirty_r0_; r <= prev_plan_esdf_dirty_r1_; ++r) {
            const size_t row_off = static_cast<size_t>(r) * static_cast<size_t>(width_);
            const bool r_in = (r >= per0 && r <= per1);
            for (int c = prev_plan_esdf_dirty_c0_; c <= prev_plan_esdf_dirty_c1_; ++c) {
              if (r_in && c >= pec0 && c <= pec1) continue;
              const size_t idx = row_off + static_cast<size_t>(c);
              planning_esdf_[idx] = eff_static_vec[idx];
            }
          }
        }
        const int pic0 = std::max(0, mdyn_c0 - 1);
        const int pic1 = std::min(width_ - 1, mdyn_c1 + 1);
        const int pir0 = std::max(0, mdyn_r0 - 1);
        const int pir1 = std::min(height_ - 1, mdyn_r1 + 1);
        computeSingleEdtRoi(dyn_occ_.data(), pec0, pec1, per0, per1, 1, d_out);
        computeSingleEdtRoi(dyn_occ_.data(), pic0, pic1, pir0, pir1, 0, d_in);
        const int prw = pec1 - pec0 + 1;
        const int pirw = pic1 - pic0 + 1;
        for (int r = per0; r <= per1; ++r) {
          const size_t row_off = static_cast<size_t>(r) * static_cast<size_t>(width_);
          const size_t rrow_off = static_cast<size_t>(r - per0) * static_cast<size_t>(prw);
          for (int c = pec0; c <= pec1; ++c) {
            const size_t gidx = row_off + static_cast<size_t>(c);
            float dyn_sd = 0.0f;
            if (dyn_occ_[gidx] != 0) {
              const size_t iidx =
                  static_cast<size_t>(r - pir0) * static_cast<size_t>(pirw) + static_cast<size_t>(c - pic0);
              dyn_sd = -(d_in[iidx] - 0.5f * res_);
            } else {
              const size_t ridx = rrow_off + static_cast<size_t>(c - pec0);
              dyn_sd = d_out[ridx] - 0.5f * res_;
            }
            planning_esdf_[gidx] = std::min(eff_static_vec[gidx], dyn_sd);
          }
        }
        prev_plan_esdf_dirty_c0_ = pec0;
        prev_plan_esdf_dirty_c1_ = pec1;
        prev_plan_esdf_dirty_r0_ = per0;
        prev_plan_esdf_dirty_r1_ = per1;
        use_separate_planning_esdf_ = true;
      } else {
        use_separate_planning_esdf_ = false;
      }
    }
    if (!use_separate_planning_esdf_) {
      prev_plan_esdf_dirty_c0_ = 1;
      prev_plan_esdf_dirty_c1_ = 0;
      prev_plan_esdf_dirty_r0_ = 1;
      prev_plan_esdf_dirty_r1_ = 0;
    }

    esdf_cache_valid_ = true;
  }

  prev_occ_dirty_c0_ = roi_c0;
  prev_occ_dirty_c1_ = roi_c1;
  prev_occ_dirty_r0_ = roi_r0;
  prev_occ_dirty_r1_ = roi_r1;
  any_local_static_erased_ = any_local_erased;
  has_any_dyn_ = has_any_dyn;
  has_any_active_odom_cell_ = has_any_odom_active;
  last_corridor_override_active_ = corridor_override_active;
  last_reproj_robot_xy_ = robot_map_xy;
  next_expiry_s_ = next_expiry;

  updateMovingObstacleTracks(now_s, now_rel, T_map_odom, robot_odom_xy, robot_map_xy, ingest_new_cloud);
}

std::shared_ptr<const LocalCostmap> LocalCostmap::makeSnapshot() const {
  auto snap = std::make_shared<LocalCostmap>();
  snap->cfg_ = cfg_;
  snap->width_ = width_;
  snap->height_ = height_;
  snap->res_ = res_;
  snap->origin_x_ = origin_x_;
  snap->origin_y_ = origin_y_;
  snap->arena_xmin_ = arena_xmin_;
  snap->arena_xmax_ = arena_xmax_;
  snap->arena_ymin_ = arena_ymin_;
  snap->arena_ymax_ = arena_ymax_;

  // O(1) shared immutable static layers (zero copy of ~3 MB static maps!)
  snap->static_cache_ = static_cache_;
  snap->has_hard_safety_ = has_hard_safety_;
  snap->last_use_prior_ = last_use_prior_;
  snap->has_confirmed_prior_clear_ = has_confirmed_prior_clear_;
  snap->has_tunnel_dyn_pinch_ = has_tunnel_dyn_pinch_;
  snap->any_local_static_erased_ = any_local_static_erased_;
  snap->has_any_dyn_ = has_any_dyn_;
  snap->use_separate_planning_esdf_ = use_separate_planning_esdf_;
  snap->last_edt_skipped_ = last_edt_skipped_;
  snap->map_version_ = map_version_;
  snap->overhead_clear_now_ = overhead_clear_now_;
  snap->overhead_saw_open_above_ = overhead_saw_open_above_;
  snap->overhead_hit_count_ = overhead_hit_count_;

  // Copy ONLY queryable dynamic/fused buffers (skipping odom ring, prior_clear_state, EDT scratch & KF tracks!)
  snap->static_occ_ = static_occ_;
  snap->dyn_occ_ = dyn_occ_;
  snap->fused_occ_ = fused_occ_;
  snap->signed_esdf_ = signed_esdf_;
  if (use_separate_planning_esdf_) {
    snap->planning_esdf_ = planning_esdf_;
  }
  if (has_tunnel_dyn_pinch_) {
    snap->tunnel_dyn_pinch_ = tunnel_dyn_pinch_;
  }
  if (has_confirmed_prior_clear_) {
    snap->confirmed_prior_cleared_ = confirmed_prior_cleared_;
    snap->planning_static_esdf_ = planning_static_esdf_;
  }
  // O(1) copy-on-write share of tactical_mask_ (preserves exact version() & active layers with zero copy!)
  snap->tactical_mask_ = tactical_mask_;
  snap->moving_obstacles_ = moving_obstacles_;
  return snap;
}

bool LocalCostmap::worldToCell(float x, float y, int& col, int& row) const {
  if (!std::isfinite(x) || !std::isfinite(y) || res_ <= 0.0f) {
    col = -1;
    row = -1;
    return false;
  }
  const float fx = std::floor((x - origin_x_) / res_);
  const float fy = std::floor((y - origin_y_) / res_);
  if (!std::isfinite(fx) || !std::isfinite(fy) || fx < -1e7f || fx > 1e7f || fy < -1e7f || fy > 1e7f) {
    col = -1;
    row = -1;
    return false;
  }
  col = static_cast<int>(fx);
  row = static_cast<int>(fy);
  return col >= 0 && col < width_ && row >= 0 && row < height_;
}

void LocalCostmap::cellToWorld(int col, int row, float& x, float& y) const {
  x = origin_x_ + (col + 0.5f) * res_;
  y = origin_y_ + (row + 0.5f) * res_;
}

float LocalCostmap::sampleEsdf(const std::vector<float>& esdf, float x, float y,
                               bool apply_exterior_penalty) const {
  if (width_ <= 1 || height_ <= 1 || !std::isfinite(x) || !std::isfinite(y) ||
      esdf.size() != static_cast<size_t>(width_) * static_cast<size_t>(height_)) {
    return 10.0f;
  }
  const float fx = std::clamp((x - origin_x_) / res_ - 0.5f, 0.0f, static_cast<float>(width_ - 1) - 1e-4f);
  const float fy = std::clamp((y - origin_y_) / res_ - 0.5f, 0.0f, static_cast<float>(height_ - 1) - 1e-4f);
  const int x0 = static_cast<int>(fx);
  const int y0 = static_cast<int>(fy);
  const int x1 = std::min(x0 + 1, width_ - 1);
  const int y1 = std::min(y0 + 1, height_ - 1);
  const float tx = fx - static_cast<float>(x0);
  const float ty = fy - static_cast<float>(y0);

  const size_t w = static_cast<size_t>(width_);
  const float d00 = esdf[static_cast<size_t>(y0) * w + static_cast<size_t>(x0)];
  const float d10 = esdf[static_cast<size_t>(y0) * w + static_cast<size_t>(x1)];
  const float d01 = esdf[static_cast<size_t>(y1) * w + static_cast<size_t>(x0)];
  const float d11 = esdf[static_cast<size_t>(y1) * w + static_cast<size_t>(x1)];
  const float sd = (1.f - ty) * ((1.f - tx) * d00 + tx * d10) + ty * ((1.f - tx) * d01 + tx * d11);
  if (apply_exterior_penalty) {
    const float dx_out = std::max({0.0f, arena_xmin_ - x, x - arena_xmax_});
    const float dy_out = std::max({0.0f, arena_ymin_ - y, y - arena_ymax_});
    const float sd_arena =
        (dx_out > 0.0f || dy_out > 0.0f)
            ? -std::hypot(dx_out, dy_out)
            : std::min({x - arena_xmin_, arena_xmax_ - x, y - arena_ymin_, arena_ymax_ - y});
    return std::min(sd, sd_arena);
  }
  return sd;
}

float LocalCostmap::signedDistance(float x, float y) const {
  return sampleEsdf(signed_esdf_, x, y, last_use_prior_);
}

float LocalCostmap::staticSignedDistance(float x, float y) const {
  return sampleEsdf(has_confirmed_prior_clear_ ? planning_static_esdf_ : static_cache_->static_signed_esdf,
                    x, y, last_use_prior_);
}

float LocalCostmap::hardSafetySignedDistance(float x, float y) const {
  if (!has_hard_safety_) return 10.0f;
  return sampleEsdf(static_cache_->hard_safety_esdf, x, y, true);
}

Eigen::Vector2f LocalCostmap::hardSafetyGradient(float x, float y) const {
  const float eps = res_;
  const float gx = (hardSafetySignedDistance(x + eps, y) - hardSafetySignedDistance(x - eps, y)) / (2.0f * eps);
  const float gy = (hardSafetySignedDistance(x, y + eps) - hardSafetySignedDistance(x, y - eps)) / (2.0f * eps);
  return Eigen::Vector2f(gx, gy);
}

float LocalCostmap::planningSignedDistance(float x, float y, bool ignore_dynamic) const {
  const float sd_static = staticSignedDistance(x, y);
  if (ignore_dynamic) return sd_static;
  if (!any_local_static_erased_) {
    return std::min(sd_static, signedDistance(x, y));
  }
  if (use_separate_planning_esdf_) {
    return std::min(sd_static, sampleEsdf(planning_esdf_, x, y, last_use_prior_));
  }
  return sd_static;
}

Eigen::Vector2f LocalCostmap::signedGradient(float x, float y) const {
  const float eps = res_;
  const float gx = (signedDistance(x + eps, y) - signedDistance(x - eps, y)) / (2.0f * eps);
  const float gy = (signedDistance(x, y + eps) - signedDistance(x, y - eps)) / (2.0f * eps);
  return Eigen::Vector2f(gx, gy);
}

float LocalCostmap::evalSweptSquare(float x, float y, float yaw_base, float spin_sweep_rad,
                                    bool hard_safety_only) const {
  if (hard_safety_only && !has_hard_safety_) return 10.0f;
  auto queryDist = [&](float qx, float qy) -> float {
    return hard_safety_only ? hardSafetySignedDistance(qx, qy) : signedDistance(qx, qy);
  };
  const float b = 0.5f * cfg_.chassis_width_m;
  const float R_circ = b * 1.41421356f;
  if (spin_sweep_rad >= 1.45f) {
    return queryDist(x, y) - R_circ;
  }

  const float r_edge_base = 0.060f;
  const float inset = std::max(0.05f, b - r_edge_base);
  const float extra_spin = (R_circ - b) * std::clamp(spin_sweep_rad / 1.45f, 0.0f, 1.0f);
  const float r_edge = r_edge_base + extra_spin;

  const float c = std::cos(yaw_base);
  const float sn = std::sin(yaw_base);

  auto evalDisk = [&](float lx, float ly, float r) -> float {
    const float wx = x + c * lx - sn * ly;
    const float wy = y + sn * lx + c * ly;
    return queryDist(wx, wy) - r;
  };

  float min_clear = 1e6f;
  const float u[5] = {-inset, -0.5f * inset, 0.0f, 0.5f * inset, inset};
  for (int i = 0; i < 5; ++i) {
    min_clear = std::min(min_clear, evalDisk(inset, u[i], r_edge));
    min_clear = std::min(min_clear, evalDisk(-inset, u[i], r_edge));
  }
  for (int i = 1; i < 4; ++i) {
    min_clear = std::min(min_clear, evalDisk(u[i], inset, r_edge));
    min_clear = std::min(min_clear, evalDisk(u[i], -inset, r_edge));
  }
  const float hi = 0.5f * inset;
  const float r_in = std::min(b - hi, 0.145f) + extra_spin;
  min_clear = std::min(min_clear, evalDisk(hi, hi, r_in));
  min_clear = std::min(min_clear, evalDisk(hi, -hi, r_in));
  min_clear = std::min(min_clear, evalDisk(-hi, hi, r_in));
  min_clear = std::min(min_clear, evalDisk(-hi, -hi, r_in));
  return min_clear;
}

float LocalCostmap::sweptSquareClearance(float x, float y, float yaw_base, float spin_sweep_rad) const {
  return evalSweptSquare(x, y, yaw_base, spin_sweep_rad, false);
}

float LocalCostmap::hardSafetyClearance(float x, float y, float yaw_base, float spin_sweep_rad) const {
  return evalSweptSquare(x, y, yaw_base, spin_sweep_rad, true);
}

bool LocalCostmap::isCellOccupied(int col, int row, bool ignore_dynamic) const {
  if (col < 0 || col >= width_ || row < 0 || row >= height_) return false;
  const size_t idx = static_cast<size_t>(row) * static_cast<size_t>(width_) + static_cast<size_t>(col);
  return ignore_dynamic ? (static_occ_[idx] != 0) : (fused_occ_[idx] != 0);
}

bool LocalCostmap::isCellStaticBaseOccupied(int col, int row) const {
  if (col < 0 || col >= width_ || row < 0 || row >= height_) return false;
  const size_t idx = static_cast<size_t>(row) * static_cast<size_t>(width_) + static_cast<size_t>(col);
  return static_cache_->static_base_occ[idx] != 0 &&
         (!has_confirmed_prior_clear_ || confirmed_prior_cleared_[idx] == 0);
}

bool LocalCostmap::isCellHardSafetyOccupied(int col, int row) const {
  if (col < 0 || col >= width_ || row < 0 || row >= height_) return last_use_prior_;
  return static_cache_->hard_safety_occ[static_cast<size_t>(row) * static_cast<size_t>(width_) +
                                        static_cast<size_t>(col)] != 0;
}

bool LocalCostmap::isCellDynamicOccupied(int col, int row) const {
  if (col < 0 || col >= width_ || row < 0 || row >= height_) return false;
  return dyn_occ_[static_cast<size_t>(row) * static_cast<size_t>(width_) + static_cast<size_t>(col)] != 0;
}

bool LocalCostmap::isCellTunnel(int col, int row) const {
  if (col < 0 || col >= width_ || row < 0 || row >= height_) return false;
  return static_cache_->tunnel_mask[static_cast<size_t>(row) * static_cast<size_t>(width_) +
                                    static_cast<size_t>(col)] != 0;
}

bool LocalCostmap::isCellTunnelBody(int col, int row) const {
  if (col < 0 || col >= width_ || row < 0 || row >= height_) return false;
  return static_cache_->tunnel_body_mask[static_cast<size_t>(row) * static_cast<size_t>(width_) +
                                         static_cast<size_t>(col)] != 0;
}

bool LocalCostmap::isCellAlignedCorridor(int col, int row) const {
  if (col < 0 || col >= width_ || row < 0 || row >= height_) return false;
  return static_cache_->aligned_corridor_mask[static_cast<size_t>(row) * static_cast<size_t>(width_) +
                                              static_cast<size_t>(col)] != 0;
}

bool LocalCostmap::isCellSoftNoGo(int col, int row) const {
  if (col < 0 || col >= width_ || row < 0 || row >= height_) return false;
  return static_cache_->soft_nogo[static_cast<size_t>(row) * static_cast<size_t>(width_) +
                                  static_cast<size_t>(col)] != 0;
}

bool LocalCostmap::setTacticalCircle(const std::string& name, const Eigen::Vector2f& center_world,
                                     float radius_m, double now_s, double ttl_s, float soft_cost) {
  return mutableTacticalMask().setCircleLayer(name, center_world, radius_m, now_s, ttl_s, soft_cost);
}

bool LocalCostmap::setTacticalPolygon(const std::string& name, const std::vector<Eigen::Vector2f>& poly_world,
                                      double now_s, double ttl_s, float soft_cost) {
  return mutableTacticalMask().setPolygonLayer(name, poly_world, now_s, ttl_s, soft_cost);
}

bool LocalCostmap::setTacticalPoints(const std::string& name, const std::vector<Eigen::Vector2f>& points_world,
                                     float point_radius_m, double now_s, double ttl_s, float soft_cost) {
  return mutableTacticalMask().setWorldPointsLayer(name, points_world, point_radius_m, now_s, ttl_s, soft_cost);
}

bool LocalCostmap::clearTacticalZone(const std::string& name) {
  return mutableTacticalMask().clearLayer(name);
}

void LocalCostmap::clearAllTacticalZones() {
  mutableTacticalMask().clearAll();
}

LocalCostmap::CostView LocalCostmap::makeCostView(bool ignore_dynamic) const {
  CostView cv;
  cv.width = width_;
  cv.height = height_;
  cv.ignore_dynamic = ignore_dynamic;
  cv.uses_prior = last_use_prior_;
  cv.has_confirmed_prior_clear = has_confirmed_prior_clear_;
  cv.has_tactical = (tactical_mask_->activeLayerCount() > 0);
  cv.has_tunnel_dyn_pinch = has_tunnel_dyn_pinch_;
  cv.unknown_cell_cost = cfg_.unknown_cell_cost;
  cv.no_go_soft_cost = cfg_.no_go_soft_cost;
  cv.dyn_pen = last_use_prior_
                   ? std::max(cfg_.dynamic_block_cost, 320.0f)
                   : std::max(cfg_.dynamic_block_cost, 650.0f);
  const float half_w = 0.5f * cfg_.chassis_width_m;
  const float r_circ = 0.5f * std::sqrt(2.0f) * cfg_.chassis_width_m;
  cv.half_w_pinch = half_w + 0.035f;
  cv.inv_half_w = 1.0f / std::max(0.05f, half_w);
  cv.r_circ_plus_006 = r_circ + 0.06f;
  cv.inv_spin_span = 1.0f / std::max(0.05f, cv.r_circ_plus_006 - half_w);
  cv.inflation_radius_m = cfg_.inflation_radius_m;
  cv.inv_infl_span = 1.0f / std::max(0.05f, cfg_.inflation_radius_m - half_w);

  // Exact continuous (C^0) base offsets guaranteeing strictly monotonic non-increasing cellCost(d, aligned)
  const float t_spin_edge = (cv.inflation_radius_m > cv.r_circ_plus_006)
                                ? (cv.inflation_radius_m - cv.r_circ_plus_006) * cv.inv_infl_span
                                : 0.0f;
  cv.base_spin_open = 6.0f * t_spin_edge * t_spin_edge;

  const float t_pinch_open = (cv.r_circ_plus_006 > cv.half_w_pinch)
                                 ? (cv.r_circ_plus_006 - cv.half_w_pinch) * cv.inv_spin_span
                                 : 0.0f;
  cv.base_pinch_open = cv.base_spin_open + 4.5f * t_pinch_open * t_pinch_open;

  const float t_pinch_aligned = (cv.inflation_radius_m > cv.half_w_pinch)
                                    ? (cv.inflation_radius_m - cv.half_w_pinch) * cv.inv_infl_span
                                    : 0.0f;
  cv.base_pinch_aligned = 1.5f * t_pinch_aligned * t_pinch_aligned;

  cv.unknown_mask = static_cache_->unknown_mask.data();
  cv.soft_nogo = static_cache_->soft_nogo.data();
  cv.tunnel_mask = static_cache_->tunnel_mask.data();
  cv.tunnel_body_mask = static_cache_->tunnel_body_mask.data();
  cv.aligned_corridor_mask = static_cache_->aligned_corridor_mask.data();
  cv.static_base_occ = static_cache_->static_base_occ.data();
  cv.confirmed_prior_cleared = has_confirmed_prior_clear_ ? confirmed_prior_cleared_.data() : nullptr;
  cv.hard_safety_occ = static_cache_->hard_safety_occ.data();
  cv.dyn_occ = dyn_occ_.data();
  cv.tunnel_dyn_pinch = has_tunnel_dyn_pinch_ ? tunnel_dyn_pinch_.data() : nullptr;
  cv.fused_occ = fused_occ_.data();
  cv.eff_static_esdf =
      has_confirmed_prior_clear_ ? planning_static_esdf_.data() : static_cache_->static_signed_esdf.data();
  cv.signed_esdf = signed_esdf_.data();
  if (!any_local_static_erased_) {
    cv.planning_esdf = signed_esdf_.data();
  } else if (use_separate_planning_esdf_) {
    cv.planning_esdf = planning_esdf_.data();
  } else {
    cv.planning_esdf = cv.eff_static_esdf;
  }
  cv.hard_safety_esdf = static_cache_->hard_safety_esdf.data();
  cv.tactical = tactical_mask_.get();
  return cv;
}

float LocalCostmap::cellTraversalCost(int col, int row, bool ignore_dynamic) const {
  if (col < 0 || col >= width_ || row < 0 || row >= height_) return cfg_.unknown_cell_cost;
  const size_t idx = static_cast<size_t>(row) * static_cast<size_t>(width_) + static_cast<size_t>(col);
  return makeCostView(ignore_dynamic).cellCost(col, row, idx);
}

}  // namespace sentry_nav_core
