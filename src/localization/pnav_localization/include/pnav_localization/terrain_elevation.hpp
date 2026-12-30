#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

namespace pnav_localization {

/// Lightweight read-only PNAVTRN2 elevation reader (zero dependency on sentry_nav_core).
/// Used by pnav_localization to initialize map Z on multi-elevation arenas (e.g. RMUC)
/// and adapt low-band matching height bounds above local ground.
class TerrainElevation {
 public:
  void clear() {
    width_ = 0;
    height_ = 0;
    resolution_ = 0.05f;
    origin_x_ = 0.0f;
    origin_y_ = 0.0f;
    min_passable_z_ = 0.0;
    max_passable_z_ = 0.0;
    label_.clear();
    z_ground_.clear();
  }

  bool loadBin(const std::string& path, std::string* error = nullptr) {
    std::ifstream in(path, std::ios::binary);
    if (!in) {
      if (error) *error = "cannot open terrain.bin: " + path;
      return false;
    }
#pragma pack(push, 1)
    struct Header {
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
    static_assert(sizeof(Header) == 36, "PNAVTRN2 header must be 36 bytes");

    Header hdr{};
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
      if (error) *error = "invalid grid dimensions or header fields in " + path;
      return false;
    }

    // Atomic load into temporary buffers so a truncated file never corrupts existing map state.
    std::vector<uint8_t> tmp_label(n);
    in.read(reinterpret_cast<char*>(tmp_label.data()), static_cast<std::streamsize>(n));
    // Skip tunnel_trigger (n bytes)
    in.seekg(static_cast<std::streamoff>(n), std::ios::cur);
    std::vector<float> tmp_z_ground(n);
    in.read(reinterpret_cast<char*>(tmp_z_ground.data()),
            static_cast<std::streamsize>(n * sizeof(float)));
    if (!in) {
      if (error) *error = "truncated terrain.bin payload in " + path;
      return false;
    }

    double max_z = -1e18;
    double min_z = 1e18;
    bool any_passable = false;
    for (size_t i = 0; i < n; ++i) {
      if (isPassable(tmp_label[i]) && std::isfinite(tmp_z_ground[i])) {
        const double z = static_cast<double>(tmp_z_ground[i]);
        max_z = std::max(max_z, z);
        min_z = std::min(min_z, z);
        any_passable = true;
      }
    }

    width_ = static_cast<int>(hdr.width);
    height_ = static_cast<int>(hdr.height);
    resolution_ = hdr.resolution;
    origin_x_ = hdr.origin_x;
    origin_y_ = hdr.origin_y;
    label_ = std::move(tmp_label);
    z_ground_ = std::move(tmp_z_ground);
    max_passable_z_ = any_passable ? max_z : 0.0;
    min_passable_z_ = any_passable ? min_z : 0.0;
    return true;
  }

  bool valid() const { return width_ > 0 && height_ > 0 && !z_ground_.empty(); }
  double minPassableZ() const { return min_passable_z_; }
  double maxPassableZ() const { return max_passable_z_; }

  /// Query local height band [z_ground + rel_min_m, z_ground + rel_max_m] at (x, y).
  /// For passable cells uses the exact cell floor; for obstacle/boundary cells spans neighboring passable ground.
  bool localBandAt(double x, double y, float rel_min_m, float rel_max_m,
                   float& z_min_out, float& z_max_out) const {
    if (!valid() || !std::isfinite(x) || !std::isfinite(y)) return false;
    const int c0 = static_cast<int>(std::floor((x - origin_x_) / resolution_));
    const int r0 = static_cast<int>(std::floor((y - origin_y_) / resolution_));
    if (c0 < 0 || c0 >= width_ || r0 < 0 || r0 >= height_) return false;

    const size_t idx0 = static_cast<size_t>(r0) * width_ + c0;
    if (isPassable(label_[idx0]) && std::isfinite(z_ground_[idx0])) {
      const float gz = z_ground_[idx0];
      z_min_out = gz + rel_min_m;
      z_max_out = gz + rel_max_m;
      return true;
    }

    const int search_rad = std::max(4, static_cast<int>(std::ceil(0.35f / resolution_)));
    double z_adj_min = 1e18;
    double z_adj_max = -1e18;
    bool found = false;
    for (int dr = -search_rad; dr <= search_rad; ++dr) {
      const int nr = r0 + dr;
      if (nr < 0 || nr >= height_) continue;
      for (int dc = -search_rad; dc <= search_rad; ++dc) {
        if (dr * dr + dc * dc > search_rad * search_rad) continue;
        const int nc = c0 + dc;
        if (nc < 0 || nc >= width_) continue;
        const size_t nidx = static_cast<size_t>(nr) * width_ + nc;
        if (!isPassable(label_[nidx]) || !std::isfinite(z_ground_[nidx])) continue;
        const double z = static_cast<double>(z_ground_[nidx]);
        z_adj_min = std::min(z_adj_min, z);
        z_adj_max = std::max(z_adj_max, z);
        found = true;
      }
    }
    if (!found) return false;
    z_min_out = static_cast<float>(z_adj_min) + rel_min_m;
    z_max_out = static_cast<float>(z_adj_max) + rel_max_m;
    return true;
  }

  /// Conservative floor rejection: returns true iff (x, y) and its ~0.12m surround are all passable
  /// terrain (not obstacle walls) and z_field lies below local ground + rel_min_m.
  bool isConfirmedFloorPoint(double x, double y, float z_field_m, float rel_min_m) const {
    if (!valid() || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z_field_m)) return false;
    const int c0 = static_cast<int>(std::floor((x - origin_x_) / resolution_));
    const int r0 = static_cast<int>(std::floor((y - origin_y_) / resolution_));
    if (c0 < 0 || c0 >= width_ || r0 < 0 || r0 >= height_) return false;
    const int rad = std::max(1, static_cast<int>(std::ceil(0.12f / resolution_)));
    float min_floor_z = 1e9f;
    for (int dr = -rad; dr <= rad; ++dr) {
      const int nr = r0 + dr;
      if (nr < 0 || nr >= height_) return false;
      for (int dc = -rad; dc <= rad; ++dc) {
        const int nc = c0 + dc;
        if (nc < 0 || nc >= width_) return false;
        const size_t nidx = static_cast<size_t>(nr) * width_ + nc;
        if (!isPassable(label_[nidx]) || !std::isfinite(z_ground_[nidx])) return false;
        min_floor_z = std::min(min_floor_z, z_ground_[nidx]);
      }
    }
    return z_field_m < (min_floor_z + rel_min_m);
  }

  double groundZAt(double x, double y, double fallback_z = 0.0) const {
    if (!valid() || !std::isfinite(x) || !std::isfinite(y)) return fallback_z;
    const int c0 = static_cast<int>(std::floor((x - origin_x_) / resolution_));
    const int r0 = static_cast<int>(std::floor((y - origin_y_) / resolution_));
    if (c0 < 0 || c0 >= width_ || r0 < 0 || r0 >= height_) return fallback_z;

    const size_t idx0 = static_cast<size_t>(r0) * width_ + c0;
    if (isPassable(label_[idx0]) && std::isfinite(z_ground_[idx0])) {
      return static_cast<double>(z_ground_[idx0]);
    }
    // If query lies on an obstacle/wall edge cell, fall back to nearest passable ground cell nearby.
    double best_d2 = 1e18;
    double best_z = fallback_z;
    bool found = false;
    constexpr int kSearchRad = 6;
    for (int dr = -kSearchRad; dr <= kSearchRad; ++dr) {
      const int nr = r0 + dr;
      if (nr < 0 || nr >= height_) continue;
      for (int dc = -kSearchRad; dc <= kSearchRad; ++dc) {
        const int nc = c0 + dc;
        if (nc < 0 || nc >= width_) continue;
        const size_t nidx = static_cast<size_t>(nr) * width_ + nc;
        if (!isPassable(label_[nidx]) || !std::isfinite(z_ground_[nidx])) continue;
        const double d2 = static_cast<double>(dr * dr + dc * dc);
        if (d2 < best_d2) {
          best_d2 = d2;
          best_z = static_cast<double>(z_ground_[nidx]);
          found = true;
        }
      }
    }
    if (found) return best_z;
    if (label_[idx0] != 255 && std::isfinite(z_ground_[idx0])) {
      return static_cast<double>(z_ground_[idx0]);
    }
    return fallback_z;
  }

 private:
  static bool isPassable(uint8_t lab) {
    // flat(0), slope(2), step_l1(3), step_l2(4), fly_slope(5), tunnel(7), undulation(8)
    return lab == 0 || lab == 2 || lab == 3 || lab == 4 || lab == 5 || lab == 7 || lab == 8;
  }

  int width_ = 0;
  int height_ = 0;
  float resolution_ = 0.05f;
  float origin_x_ = 0.0f;
  float origin_y_ = 0.0f;
  double min_passable_z_ = 0.0;
  double max_passable_z_ = 0.0;
  std::vector<uint8_t> label_;
  std::vector<float> z_ground_;
};

}  // namespace pnav_localization
