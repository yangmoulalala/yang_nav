#include "sentry_nav_core/terrain_grid.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <limits>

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
  width_ = static_cast<int>(hdr.width);
  height_ = static_cast<int>(hdr.height);
  resolution_ = hdr.resolution;
  origin_x_ = hdr.origin_x;
  origin_y_ = hdr.origin_y;
  tunnel_trigger_margin_m_ = hdr.tunnel_trigger_margin_m;

  label_.resize(n);
  tunnel_trigger_.resize(n);
  z_ground_.resize(n);
  clearance_.resize(n);
  dir_rad_.resize(n);

  in.read(reinterpret_cast<char*>(label_.data()), n);
  in.read(reinterpret_cast<char*>(tunnel_trigger_.data()), n);
  in.read(reinterpret_cast<char*>(z_ground_.data()), n * sizeof(float));
  in.read(reinterpret_cast<char*>(clearance_.data()), n * sizeof(float));
  in.read(reinterpret_cast<char*>(dir_rad_.data()), n * sizeof(float));
  if (!in) {
    if (error) *error = "truncated terrain.bin payload in " + path;
    width_ = height_ = 0;
    return false;
  }
  // Sanitize any NaN/Inf dir_rad entries so corrupted maps never inject NaN into MPPI yaw cost
  for (float& a : dir_rad_) {
    if (!std::isfinite(a)) a = 0.0f;
  }
  rebuildTunnelDuck(tunnel_duck_margin_m_);
  return true;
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
}

void TerrainGrid::rebuildTunnelDuck(float margin_m) {
  tunnel_duck_margin_m_ = margin_m;
  buildDilatedTunnelMask(margin_m, tunnel_duck_, false);
}

bool TerrainGrid::worldToCell(float x, float y, int& col, int& row) const {
  if (empty()) return false;
  col = static_cast<int>(std::floor((x - origin_x_) / resolution_));
  row = static_cast<int>(std::floor((y - origin_y_) / resolution_));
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
