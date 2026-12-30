#include "sentry_nav_core/terrain_grid.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <limits>
#include <queue>

namespace sentry_nav_core {

namespace {
#pragma pack(push, 1)
struct TerrainBinHeader {
  char magic[8];
  uint32_t version;
  uint32_t width;
  uint32_t height;
  float resolution;
  float origin_x;
  float origin_y;
  float tunnel_trigger_margin_m;
};
#pragma pack(pop)
static_assert(sizeof(TerrainBinHeader) == 36, "TerrainBinHeader must be 36 bytes");
}  // namespace

bool TerrainGrid::loadBin(const std::string& path, std::string* error) {
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    if (error) *error = "cannot open terrain.bin: " + path;
    return false;
  }
  TerrainBinHeader hdr{};
  in.read(reinterpret_cast<char*>(&hdr), sizeof(hdr));
  if (!in || std::memcmp(hdr.magic, "PNAVTRN2", 8) != 0 || hdr.version != 2) {
    if (error) *error = "invalid PNAVTRN2 header in " + path;
    return false;
  }
  const size_t n = static_cast<size_t>(hdr.width) * static_cast<size_t>(hdr.height);
  if (n == 0 || n > 40000000ULL || !std::isfinite(hdr.resolution) || hdr.resolution <= 1e-4f ||
      !std::isfinite(hdr.origin_x) || !std::isfinite(hdr.origin_y) ||
      !std::isfinite(hdr.tunnel_trigger_margin_m) || hdr.tunnel_trigger_margin_m < 0.0f ||
      hdr.tunnel_trigger_margin_m > 10.0f) {
    if (error) *error = "invalid grid dimensions or header floats in " + path;
    return false;
  }
  std::vector<uint8_t> new_label(n);
  std::vector<uint8_t> new_tunnel_trigger(n);
  std::vector<float> new_z_ground(n);
  std::vector<float> new_clearance(n);
  std::vector<float> new_dir_rad(n);

  in.read(reinterpret_cast<char*>(new_label.data()), static_cast<std::streamsize>(n));
  in.read(reinterpret_cast<char*>(new_tunnel_trigger.data()), static_cast<std::streamsize>(n));
  in.read(reinterpret_cast<char*>(new_z_ground.data()), static_cast<std::streamsize>(n * sizeof(float)));
  in.read(reinterpret_cast<char*>(new_clearance.data()), static_cast<std::streamsize>(n * sizeof(float)));
  in.read(reinterpret_cast<char*>(new_dir_rad.data()), static_cast<std::streamsize>(n * sizeof(float)));
  if (!in) {
    if (error) *error = "truncated terrain.bin payload in " + path;
    return false;
  }
  // Sanitize any NaN/Inf dir_rad entries so corrupted maps never inject NaN into MPPI yaw cost
  for (float& a : new_dir_rad) {
    if (!std::isfinite(a)) a = 0.0f;
  }
  width_ = static_cast<int>(hdr.width);
  height_ = static_cast<int>(hdr.height);
  resolution_ = hdr.resolution;
  origin_x_ = hdr.origin_x;
  origin_y_ = hdr.origin_y;
  tunnel_trigger_margin_m_ = hdr.tunnel_trigger_margin_m;
  label_ = std::move(new_label);
  tunnel_trigger_ = std::move(new_tunnel_trigger);
  z_ground_ = std::move(new_z_ground);
  clearance_ = std::move(new_clearance);
  dir_rad_ = std::move(new_dir_rad);
  rebuildTunnelDuck(tunnel_duck_margin_m_);
  rebuildTunnelDist();
  return true;
}

void TerrainGrid::clear() {
  width_ = 0;
  height_ = 0;
  has_tunnel_cells_ = false;
  label_.clear();
  tunnel_trigger_.clear();
  tunnel_duck_.clear();
  tunnel_dist_.clear();
  z_ground_.clear();
  clearance_.clear();
  dir_rad_.clear();
}

void TerrainGrid::createSynthetic(int width, int height, float resolution, float origin_x, float origin_y) {
  width_ = width;
  height_ = height;
  resolution_ = resolution;
  origin_x_ = origin_x;
  origin_y_ = origin_y;
  const size_t n = static_cast<size_t>(width) * static_cast<size_t>(height);
  label_.assign(n, TERRAIN_FLAT);
  tunnel_trigger_.assign(n, 0);
  tunnel_duck_.clear();
  tunnel_dist_.clear();
  has_tunnel_cells_ = false;
  z_ground_.assign(n, 0.0f);
  clearance_.assign(n, std::numeric_limits<float>::infinity());
  dir_rad_.assign(n, 0.0f);
}

void TerrainGrid::setRect(float xmin, float ymin, float xmax, float ymax, TerrainLabel label,
                          float z_ground, float clearance, float dir_rad) {
  for (int r = 0; r < height_; ++r) {
    const float y = origin_y_ + (r + 0.5f) * resolution_;
    if (y < ymin || y > ymax) continue;
    for (int c = 0; c < width_; ++c) {
      const float x = origin_x_ + (c + 0.5f) * resolution_;
      if (x < xmin || x > xmax) continue;
      const size_t idx = static_cast<size_t>(r) * width_ + c;
      label_[idx] = static_cast<uint8_t>(label);
      z_ground_[idx] = z_ground;
      clearance_[idx] = clearance;
      dir_rad_[idx] = dir_rad;
    }
  }
  if (label == TERRAIN_TUNNEL || has_tunnel_cells_) {
    rebuildTunnelDist();
  }
}

void TerrainGrid::buildDilatedTunnelMask(float margin_m, std::vector<uint8_t>& out_mask, bool propagate_dir) {
  const int rad = std::max(0, static_cast<int>(std::ceil(margin_m / resolution_)));
  const float r2_max = margin_m * margin_m;
  out_mask.assign(label_.size(), 0);
  std::vector<float> best_d2;
  if (propagate_dir) {
    best_d2.assign(label_.size(), std::numeric_limits<float>::infinity());
  }
  for (int r = 0; r < height_; ++r) {
    for (int c = 0; c < width_; ++c) {
      const size_t src_idx = static_cast<size_t>(r) * width_ + c;
      if (label_[src_idx] != TERRAIN_TUNNEL) continue;
      const float src_dir = dir_rad_[src_idx];
      for (int dr = -rad; dr <= rad; ++dr) {
        const int nr = r + dr;
        if (nr < 0 || nr >= height_) continue;
        for (int dc = -rad; dc <= rad; ++dc) {
          const int nc = c + dc;
          if (nc < 0 || nc >= width_) continue;
          const float d2 = (dr * dr + dc * dc) * resolution_ * resolution_;
          if (d2 <= r2_max) {
            const size_t dst_idx = static_cast<size_t>(nr) * width_ + nc;
            out_mask[dst_idx] = 1;
            if (propagate_dir && label_[dst_idx] != TERRAIN_TUNNEL && d2 < best_d2[dst_idx]) {
              best_d2[dst_idx] = d2;
              dir_rad_[dst_idx] = src_dir;
            }
          }
        }
      }
    }
  }
}

void TerrainGrid::rebuildTunnelTrigger(float margin_m) {
  tunnel_trigger_margin_m_ = margin_m;
  buildDilatedTunnelMask(margin_m, tunnel_trigger_, true);
  rebuildTunnelDist();
}

void TerrainGrid::rebuildTunnelDuck(float margin_m) {
  tunnel_duck_margin_m_ = margin_m;
  buildDilatedTunnelMask(margin_m, tunnel_duck_, false);
  rebuildTunnelDist();
}

void TerrainGrid::rebuildTunnelDist() {
  const size_t n = label_.size();
  has_tunnel_cells_ = false;
  if (empty() || n == 0) {
    tunnel_dist_.clear();
    return;
  }
  constexpr float kInf = 1e20f;
  std::vector<float> tmp(n, kInf);
  for (size_t i = 0; i < n; ++i) {
    if (label_[i] == TERRAIN_TUNNEL) {
      tmp[i] = 0.0f;
      has_tunnel_cells_ = true;
    }
  }
  if (!has_tunnel_cells_) {
    tunnel_dist_.clear();
    return;
  }

  const int max_dim = std::max(width_, height_);
  std::vector<float> f(static_cast<size_t>(max_dim), kInf);
  std::vector<float> d(static_cast<size_t>(max_dim), kInf);
  std::vector<int> v(static_cast<size_t>(max_dim), 0);
  std::vector<float> z(static_cast<size_t>(max_dim) + 1, 0.0f);

  auto edt1d = [&](int len) {
    int k = 0;
    v[0] = 0;
    z[0] = -kInf;
    z[1] = kInf;
    for (int q = 1; q < len; ++q) {
      if (f[static_cast<size_t>(q)] >= kInf * 0.5f) continue;
      if (f[static_cast<size_t>(v[k])] >= kInf * 0.5f) {
        v[0] = q;
        z[0] = -kInf;
        z[1] = kInf;
        k = 0;
        continue;
      }
      float s = ((f[static_cast<size_t>(q)] + static_cast<float>(q * q)) -
                 (f[static_cast<size_t>(v[k])] + static_cast<float>(v[k] * v[k]))) /
                (2.0f * static_cast<float>(q - v[k]));
      while (s <= z[k]) {
        --k;
        s = ((f[static_cast<size_t>(q)] + static_cast<float>(q * q)) -
             (f[static_cast<size_t>(v[k])] + static_cast<float>(v[k] * v[k]))) /
            (2.0f * static_cast<float>(q - v[k]));
      }
      ++k;
      v[k] = q;
      z[k] = s;
      z[k + 1] = kInf;
    }
    if (f[static_cast<size_t>(v[0])] >= kInf * 0.5f) {
      std::fill(d.begin(), d.begin() + len, kInf);
      return;
    }
    k = 0;
    for (int q = 0; q < len; ++q) {
      while (z[k + 1] < static_cast<float>(q)) ++k;
      const float dx = static_cast<float>(q - v[k]);
      d[static_cast<size_t>(q)] = dx * dx + f[static_cast<size_t>(v[k])];
    }
  };

  // Pass 1: along columns (Y)
  for (int c = 0; c < width_; ++c) {
    for (int r = 0; r < height_; ++r) {
      f[static_cast<size_t>(r)] = tmp[static_cast<size_t>(r) * width_ + c];
    }
    edt1d(height_);
    for (int r = 0; r < height_; ++r) {
      tmp[static_cast<size_t>(r) * width_ + c] = d[static_cast<size_t>(r)];
    }
  }

  // Pass 2: along rows (X)
  tunnel_dist_.resize(n);
  for (int r = 0; r < height_; ++r) {
    const size_t row_off = static_cast<size_t>(r) * width_;
    for (int c = 0; c < width_; ++c) {
      f[static_cast<size_t>(c)] = tmp[row_off + c];
    }
    edt1d(width_);
    for (int c = 0; c < width_; ++c) {
      const float d2 = d[static_cast<size_t>(c)];
      tunnel_dist_[row_off + c] =
          (d2 >= kInf * 0.5f) ? std::numeric_limits<float>::infinity() : (std::sqrt(d2) * resolution_);
    }
  }
}

bool TerrainGrid::worldToCell(float x, float y, int& col, int& row) const {
  if (empty() || !std::isfinite(x) || !std::isfinite(y) || resolution_ <= 0.0f) {
    col = -1;
    row = -1;
    return false;
  }
  const float fx = std::floor((x - origin_x_) / resolution_);
  const float fy = std::floor((y - origin_y_) / resolution_);
  if (!std::isfinite(fx) || !std::isfinite(fy) || fx < -1e7f || fx > 1e7f || fy < -1e7f || fy > 1e7f) {
    col = -1;
    row = -1;
    return false;
  }
  col = static_cast<int>(fx);
  row = static_cast<int>(fy);
  return col >= 0 && col < width_ && row >= 0 && row < height_;
}

TerrainLabel TerrainGrid::labelAt(float x, float y) const {
  int c = 0, r = 0;
  if (!worldToCell(x, y, c, r)) return TERRAIN_UNKNOWN;
  return static_cast<TerrainLabel>(label_[static_cast<size_t>(r) * width_ + c]);
}

float TerrainGrid::groundZAt(float x, float y, float fallback_z) const {
  int c = 0, r = 0;
  if (!worldToCell(x, y, c, r)) return fallback_z;
  const float z = z_ground_[static_cast<size_t>(r) * width_ + c];
  return std::isfinite(z) ? z : fallback_z;
}

float TerrainGrid::conservativeGroundZ(float x, float y, float local_floor_z) const {
  // Never take 3x3 max (which elevates baseline next to steps and swallows low obstacles!).
  // Use center cell cross-checked conservatively against local floor.
  int c = 0, r = 0;
  if (!worldToCell(x, y, c, r)) return local_floor_z;
  const size_t idx = static_cast<size_t>(r) * width_ + c;
  const float z = z_ground_[idx];
  if (!std::isfinite(z)) return local_floor_z;
  // On known passable surfaces (lower floor, elevated highland plateau, slopes, tunnels, undulations),
  // trust CAD-calibrated z_ground directly so elevated highlands are never misclassified as dynamic obstacles!
  const uint8_t lab = label_[idx];
  if (lab == TERRAIN_FLAT || lab == TERRAIN_SLOPE || lab == TERRAIN_TUNNEL ||
      lab == TERRAIN_STEP_L1 || lab == TERRAIN_STEP_L2 ||
      lab == TERRAIN_UNDULATION || lab == TERRAIN_FLY_SLOPE) {
    return z;
  }
  return std::min(z, local_floor_z + 0.08f);
}

float TerrainGrid::clearanceAt(float x, float y) const {
  int c = 0, r = 0;
  if (!worldToCell(x, y, c, r)) return std::numeric_limits<float>::infinity();
  return clearance_[static_cast<size_t>(r) * width_ + c];
}

float TerrainGrid::axisAt(float x, float y) const {
  int c = 0, r = 0;
  if (!worldToCell(x, y, c, r)) return 0.0f;
  const float a = dir_rad_[static_cast<size_t>(r) * width_ + c];
  return std::isfinite(a) ? a : 0.0f;
}

bool TerrainGrid::inTunnelTrigger(float x, float y) const {
  int c = 0, r = 0;
  if (!worldToCell(x, y, c, r)) return false;
  return tunnel_trigger_[static_cast<size_t>(r) * width_ + c] != 0;
}

bool TerrainGrid::inTunnelDuck(float x, float y) const {
  int c = 0, r = 0;
  if (!worldToCell(x, y, c, r)) return false;
  const size_t idx = static_cast<size_t>(r) * width_ + c;
  if (!tunnel_duck_.empty()) return tunnel_duck_[idx] != 0;
  return tunnel_trigger_[idx] != 0;
}

float TerrainGrid::distToTunnelLintel(float x, float y) const {
  if (!has_tunnel_cells_ || tunnel_dist_.empty() || empty()) {
    return std::numeric_limits<float>::infinity();
  }
  const float fx = (x - origin_x_) / resolution_ - 0.5f;
  const float fy = (y - origin_y_) / resolution_ - 0.5f;
  const float cx = std::clamp(fx, 0.0f, static_cast<float>(width_ - 1));
  const float cy = std::clamp(fy, 0.0f, static_cast<float>(height_ - 1));
  const int c0 = static_cast<int>(std::floor(cx));
  const int r0 = static_cast<int>(std::floor(cy));
  const int c1 = std::min(width_ - 1, c0 + 1);
  const int r1 = std::min(height_ - 1, r0 + 1);
  const float tx = cx - static_cast<float>(c0);
  const float ty = cy - static_cast<float>(r0);

  const float d00 = tunnel_dist_[static_cast<size_t>(r0) * width_ + c0];
  const float d10 = tunnel_dist_[static_cast<size_t>(r0) * width_ + c1];
  const float d01 = tunnel_dist_[static_cast<size_t>(r1) * width_ + c0];
  const float d11 = tunnel_dist_[static_cast<size_t>(r1) * width_ + c1];
  const float d0 = d00 * (1.0f - tx) + d10 * tx;
  const float d1 = d01 * (1.0f - tx) + d11 * tx;
  const float base_d = d0 * (1.0f - ty) + d1 * ty;

  const float dx_out = (fx - cx) * resolution_;
  const float dy_out = (fy - cy) * resolution_;
  return base_d + std::hypot(dx_out, dy_out);
}

Eigen::Vector2f TerrainGrid::tunnelOutwardDir(float x, float y) const {
  if (!has_tunnel_cells_ || tunnel_dist_.empty() || empty()) {
    return Eigen::Vector2f::Zero();
  }
  const float eps = std::max(0.05f, resolution_);
  const float gx = distToTunnelLintel(x + eps, y) - distToTunnelLintel(x - eps, y);
  const float gy = distToTunnelLintel(x, y + eps) - distToTunnelLintel(x, y - eps);
  const Eigen::Vector2f g(gx, gy);
  const float n = g.norm();
  if (!std::isfinite(n) || n < 1e-4f) return Eigen::Vector2f::Zero();
  return g / n;
}

bool TerrainGrid::bodyCompletelyOutsideTunnel(float x, float y, float extra_margin_m) const {
  // Check 9 points across robot footprint + hysteresis margin; all must be outside tunnel duck zone.
  const float offsets[3] = {-extra_margin_m, 0.0f, extra_margin_m};
  for (float dx : offsets) {
    for (float dy : offsets) {
      if (inTunnelDuck(x + dx, y + dy)) return false;
    }
  }
  return true;
}

bool TerrainGrid::collectTunnelComponentPoints(float seed_x, float seed_y,
                                               float search_radius_m,
                                               float dilate_margin_m,
                                               std::vector<Eigen::Vector2f>& out_points) const {
  out_points.clear();
  if (empty() || !std::isfinite(seed_x) || !std::isfinite(seed_y)) return false;

  int c0 = 0, r0 = 0;
  worldToCell(seed_x, seed_y, c0, r0);
  c0 = std::clamp(c0, 0, width_ - 1);
  r0 = std::clamp(r0, 0, height_ - 1);

  // 1. Find nearest TERRAIN_TUNNEL cell within search_radius_m
  const float r_search = std::max(0.0f, search_radius_m);
  const int rad = std::max(0, static_cast<int>(std::ceil(r_search / resolution_)));
  const float r2_max = r_search * r_search;
  int seed_c = -1, seed_r = -1;
  float best_d2 = std::numeric_limits<float>::infinity();
  for (int dr = -rad; dr <= rad; ++dr) {
    const int nr = r0 + dr;
    if (nr < 0 || nr >= height_) continue;
    const float wy = origin_y_ + (static_cast<float>(nr) + 0.5f) * resolution_;
    const float dy = wy - seed_y;
    for (int dc = -rad; dc <= rad; ++dc) {
      const int nc = c0 + dc;
      if (nc < 0 || nc >= width_) continue;
      if (label_[static_cast<size_t>(nr) * width_ + nc] != TERRAIN_TUNNEL) continue;
      const float wx = origin_x_ + (static_cast<float>(nc) + 0.5f) * resolution_;
      const float dx = wx - seed_x;
      const float d2 = dx * dx + dy * dy;
      if (d2 <= r2_max + 1e-6f && d2 < best_d2) {
        best_d2 = d2;
        seed_c = nc;
        seed_r = nr;
      }
    }
  }
  if (seed_c < 0) return false;

  // 2. 8-connected BFS to extract ONLY this single tunnel's TERRAIN_TUNNEL connected component
  const size_t n = static_cast<size_t>(width_) * height_;
  std::vector<uint8_t> comp_vis(n, 0);
  std::vector<std::pair<int, int>> comp_cells;
  std::queue<std::pair<int, int>> q;
  q.emplace(seed_c, seed_r);
  comp_vis[static_cast<size_t>(seed_r) * width_ + seed_c] = 1;

  while (!q.empty()) {
    const auto [cc, cr] = q.front();
    q.pop();
    comp_cells.emplace_back(cc, cr);
    for (int dr = -1; dr <= 1; ++dr) {
      const int nr = cr + dr;
      if (nr < 0 || nr >= height_) continue;
      for (int dc = -1; dc <= 1; ++dc) {
        if (dr == 0 && dc == 0) continue;
        const int nc = cc + dc;
        if (nc < 0 || nc >= width_) continue;
        const size_t nidx = static_cast<size_t>(nr) * width_ + nc;
        if (comp_vis[nidx] || label_[nidx] != TERRAIN_TUNNEL) continue;
        comp_vis[nidx] = 1;
        q.emplace(nc, nr);
      }
    }
  }

  // 3. Dilate this single component by dilate_margin_m and deduplicate world cell centers
  const float eff_dilate = std::max(0.0f, dilate_margin_m);
  const int d_rad = std::max(0, static_cast<int>(std::ceil(eff_dilate / resolution_)));
  const float d_r2_max = eff_dilate * eff_dilate;
  std::vector<uint8_t> dilated(n, 0);
  out_points.reserve(comp_cells.size() * 4);
  for (const auto& [cc, cr] : comp_cells) {
    for (int dr = -d_rad; dr <= d_rad; ++dr) {
      const int nr = cr + dr;
      if (nr < 0 || nr >= height_) continue;
      for (int dc = -d_rad; dc <= d_rad; ++dc) {
        const int nc = cc + dc;
        if (nc < 0 || nc >= width_) continue;
        const float d2 = static_cast<float>(dr * dr + dc * dc) * resolution_ * resolution_;
        if (d2 > d_r2_max + 1e-6f) continue;
        const size_t idx = static_cast<size_t>(nr) * width_ + nc;
        if (!dilated[idx]) {
          dilated[idx] = 1;
          out_points.emplace_back(origin_x_ + (static_cast<float>(nc) + 0.5f) * resolution_,
                                  origin_y_ + (static_cast<float>(nr) + 0.5f) * resolution_);
        }
      }
    }
  }
  return !out_points.empty();
}

bool TerrainGrid::findNearestSafeOutsideTunnel(float from_x, float from_y,
                                               float extra_margin_m,
                                               float max_search_radius_m,
                                               Eigen::Vector2f& out_xy,
                                               const Eigen::Vector2f* avoid_xy,
                                               float avoid_radius_m,
                                               const std::function<bool(float, float)>& extra_accept) const {
  if (empty() || !std::isfinite(from_x) || !std::isfinite(from_y)) return false;

  int sc = 0, sr = 0;
  worldToCell(from_x, from_y, sc, sr);
  sc = std::clamp(sc, 0, width_ - 1);
  sr = std::clamp(sr, 0, height_ - 1);

  const float max_r = std::max(0.5f, max_search_radius_m);
  const float max_r2 = max_r * max_r;
  const float avoid_r2 = (avoid_xy && avoid_radius_m > 0.0f) ? (avoid_radius_m * avoid_radius_m) : 0.0f;

  auto isTraversable = [this](int c, int r) -> bool {
    const uint8_t lab = label_[static_cast<size_t>(r) * width_ + c];
    return lab != TERRAIN_OBSTACLE && lab != TERRAIN_UNKNOWN && lab != TERRAIN_STEP_HIGH;
  };
  auto isSafeOutside = [&](int c, int r, float wx, float wy) -> bool {
    if (!isTraversable(c, r)) return false;
    if (!bodyCompletelyOutsideTunnel(wx, wy, extra_margin_m)) return false;
    if (avoid_xy && avoid_r2 > 0.0f) {
      const float adx = wx - avoid_xy->x();
      const float ady = wy - avoid_xy->y();
      if (adx * adx + ady * ady < avoid_r2) return false;
    }
    if (extra_accept && !extra_accept(wx, wy)) return false;
    return true;
  };

  const size_t n = static_cast<size_t>(width_) * height_;
  std::vector<uint8_t> vis(n, 0);
  std::queue<std::pair<int, int>> q;
  q.emplace(sc, sr);
  vis[static_cast<size_t>(sr) * width_ + sc] = 1;

  static constexpr int kDc[4] = {1, -1, 0, 0};
  static constexpr int kDr[4] = {0, 0, 1, -1};

  while (!q.empty()) {
    const auto [cc, cr] = q.front();
    q.pop();
    const float wx = origin_x_ + (static_cast<float>(cc) + 0.5f) * resolution_;
    const float wy = origin_y_ + (static_cast<float>(cr) + 0.5f) * resolution_;
    if (isSafeOutside(cc, cr, wx, wy)) {
      out_xy = Eigen::Vector2f(wx, wy);
      return true;
    }
    const bool cur_traversable = isTraversable(cc, cr);
    for (int k = 0; k < 4; ++k) {
      const int nc = cc + kDc[k];
      const int nr = cr + kDr[k];
      if (nc < 0 || nc >= width_ || nr < 0 || nr >= height_) continue;
      const size_t nidx = static_cast<size_t>(nr) * width_ + nc;
      if (vis[nidx]) continue;
      const float nwx = origin_x_ + (static_cast<float>(nc) + 0.5f) * resolution_;
      const float nwy = origin_y_ + (static_cast<float>(nr) + 0.5f) * resolution_;
      const float dx = nwx - from_x;
      const float dy = nwy - from_y;
      if (dx * dx + dy * dy > max_r2) continue;
      // Allow escaping up to 0.25m out of a wall edge when start pose drifted onto an obstacle cell,
      // otherwise strictly follow passable terrain so we never pick a point behind a wall!
      if (!isTraversable(nc, nr) && (cur_traversable || (dx * dx + dy * dy) > 0.25f * 0.25f)) continue;
      vis[nidx] = 1;
      q.emplace(nc, nr);
    }
  }
  return false;
}

bool TerrainGrid::inSlopeRegion(float x, float y, float margin_m) const {
  if (labelAt(x, y) == TERRAIN_SLOPE) return true;
  if (margin_m <= 0.0f) return false;
  const float d = margin_m * 0.70710678f;
  const float offs[8][2] = {{margin_m, 0}, {-margin_m, 0}, {0, margin_m}, {0, -margin_m},
                            {d, d}, {d, -d}, {-d, d}, {-d, -d}};
  for (const auto& o : offs) {
    if (labelAt(x + o[0], y + o[1]) == TERRAIN_SLOPE) return true;
  }
  return false;
}

bool TerrainGrid::nearestSlopeAxis(float x, float y, float margin_m, float& axis_out) const {
  int c0 = 0, r0 = 0;
  if (!worldToCell(x, y, c0, r0)) return false;
  const size_t idx0 = static_cast<size_t>(r0) * width_ + c0;
  if (label_[idx0] == TERRAIN_SLOPE) {
    axis_out = dir_rad_[idx0];
    return true;
  }
  if (margin_m <= 0.0f) return false;
  const int rad = std::max(1, static_cast<int>(std::ceil(margin_m / resolution_)));
  const float r2_max = margin_m * margin_m;
  float best_d2 = std::numeric_limits<float>::infinity();
  bool found = false;
  for (int dr = -rad; dr <= rad; ++dr) {
    const int nr = r0 + dr;
    if (nr < 0 || nr >= height_) continue;
    for (int dc = -rad; dc <= rad; ++dc) {
      const int nc = c0 + dc;
      if (nc < 0 || nc >= width_) continue;
      const size_t idx = static_cast<size_t>(nr) * width_ + nc;
      if (label_[idx] != TERRAIN_SLOPE) continue;
      const float d2 = (dr * dr + dc * dc) * resolution_ * resolution_;
      if (d2 <= r2_max && d2 < best_d2) {
        best_d2 = d2;
        axis_out = dir_rad_[idx];
        found = true;
      }
    }
  }
  return found;
}

}  // namespace sentry_nav_core
