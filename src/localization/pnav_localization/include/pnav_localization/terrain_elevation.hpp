#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <limits>
#include <queue>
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
    band_z_min_.clear();
    band_z_max_.clear();
    confirmed_floor_min_z_.clear();
    confirmed_floor_max_z_.clear();
    passable_floor_min_z_.clear();
    passable_floor_max_z_.clear();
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
    rebuildLookupCaches();
    return true;
  }

  bool valid() const { return width_ > 0 && height_ > 0 && !z_ground_.empty(); }
  double minPassableZ() const { return min_passable_z_; }
  double maxPassableZ() const { return max_passable_z_; }

  /// Query local height band [z_ground + rel_min_m, z_ground + rel_max_m] at (x, y) in O(1).
  /// For passable cells uses the exact cell floor; for obstacle/boundary cells spans neighboring
  /// passable ground within ~0.35m (or nearest passable ground via BFS for thick/outer walls).
  bool localBandAt(double x, double y, float rel_min_m, float rel_max_m,
                   float& z_min_out, float& z_max_out) const {
    if (!valid() || !std::isfinite(x) || !std::isfinite(y)) return false;
    const double max_x = origin_x_ + static_cast<double>(width_) * resolution_;
    const double max_y = origin_y_ + static_cast<double>(height_) * resolution_;
    // Allow outer perimeter walls sitting up to 0.40 m outside the grid border to inherit edge ground Z.
    constexpr double kBorderPadM = 0.40;
    if (x < origin_x_ - kBorderPadM || x > max_x + kBorderPadM ||
        y < origin_y_ - kBorderPadM || y > max_y + kBorderPadM) {
      return false;
    }
    const int c0 = std::clamp(
        static_cast<int>(std::floor((x - origin_x_) / resolution_)), 0, width_ - 1);
    const int r0 = std::clamp(
        static_cast<int>(std::floor((y - origin_y_) / resolution_)), 0, height_ - 1);

    const size_t idx0 = static_cast<size_t>(r0) * width_ + c0;
    const float bmin = band_z_min_[idx0];
    const float bmax = band_z_max_[idx0];
    if (!std::isfinite(bmin) || !std::isfinite(bmax)) return false;
    z_min_out = bmin + rel_min_m;
    z_max_out = bmax + rel_max_m;
    return true;
  }

  /// Floor/slope rejection in O(1): rejects points lying on passable ground or smooth ramp surfaces
  /// (including passable wall-foot cells adjacent to walls/obstacles without ever rejecting non-passable
  /// OBSTACLE / HARD_FORBIDDEN cells or swallowing abrupt vertical step risers).
  bool isConfirmedFloorPoint(double x, double y, float z_field_m, float rel_min_m) const {
    if (!valid() || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z_field_m)) return false;
    const int c0 = static_cast<int>(std::floor((x - origin_x_) / resolution_));
    const int r0 = static_cast<int>(std::floor((y - origin_y_) / resolution_));
    if (c0 < 0 || c0 >= width_ || r0 < 0 || r0 >= height_) return false;
    const size_t idx = static_cast<size_t>(r0) * width_ + c0;
    if (!isPassable(label_[idx]) || !std::isfinite(z_ground_[idx])) return false;

    const float min_floor_z = confirmed_floor_min_z_[idx];
    if (std::isfinite(min_floor_z)) {
      const float max_floor_z = confirmed_floor_max_z_[idx];
      float cut_z = min_floor_z + rel_min_m;
      // On smooth slopes / fortress ramps (local +-0.12m passable height span <= 0.14m, i.e. <= ~30 deg),
      // reject points within the smooth passable surface envelope + 4.5cm vertical tolerance.
      // On abrupt step boundaries (span > 0.14m), fall back strictly to min_floor_z + rel_min_m.
      if (std::isfinite(max_floor_z) && (max_floor_z - min_floor_z) <= 0.14f) {
        cut_z = std::max(cut_z, max_floor_z + 0.045f);
      }
      return z_field_m < cut_z;
    }

    // Wall-foot / obstacle-adjacent passable cell: use passable-only neighbor envelope (never contaminated
    // by adjacent obstacle roof heights) so wall-foot ground points don't leak into low-band ICP while
    // vertical walls (>= z_ground + rel_min_m) and abrupt step risers remain intact.
    const float pmin = passable_floor_min_z_[idx];
    const float pmax = passable_floor_max_z_[idx];
    const float zg = z_ground_[idx];
    if (std::isfinite(pmin) && std::isfinite(pmax) && (pmax - pmin) <= 0.14f) {
      const float wall_foot_cut =
          std::max(zg + std::min(rel_min_m, 0.075f), pmax + 0.040f);
      return z_field_m < wall_foot_cut;
    }
    const float base_min = std::isfinite(pmin) ? pmin : zg;
    return z_field_m < (base_min + std::min(rel_min_m, 0.060f));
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
    // If query lies on an obstacle/wall/unknown cell, fall back to nearest passable ground cell
    // within 1.0 m (resolution-scaled). NEVER return z_ground_[idx0] on an OBSTACLE cell, because
    // OBSTACLE cells store obstacle roof height (up to ~2.70 m on RMUC), not ground elevation!
    double best_d2 = 1e18;
    double best_z = fallback_z;
    bool found = false;
    const int search_rad = std::max(6, static_cast<int>(std::ceil(1.0f / resolution_)));
    const int max_d2 = search_rad * search_rad;
    for (int dr = -search_rad; dr <= search_rad; ++dr) {
      const int nr = r0 + dr;
      if (nr < 0 || nr >= height_) continue;
      const int dr2 = dr * dr;
      if (dr2 > max_d2 || static_cast<double>(dr2) >= best_d2) continue;
      for (int dc = -search_rad; dc <= search_rad; ++dc) {
        const int d2_int = dr2 + dc * dc;
        if (d2_int > max_d2 || static_cast<double>(d2_int) >= best_d2) continue;
        const int nc = c0 + dc;
        if (nc < 0 || nc >= width_) continue;
        const size_t nidx = static_cast<size_t>(nr) * width_ + nc;
        if (!isPassable(label_[nidx]) || !std::isfinite(z_ground_[nidx])) continue;
        best_d2 = static_cast<double>(d2_int);
        best_z = static_cast<double>(z_ground_[nidx]);
        found = true;
      }
    }
    if (found) return best_z;
    return fallback_z;
  }

 private:
  static bool isPassable(uint8_t lab) {
    // flat(0), slope(2), step_l1(3), step_l2(4), fly_slope(5), tunnel(7), undulation(8).
    // Excludes obstacle(1), step_high(6), hard_forbidden(9), unknown(255).
    return lab == 0 || lab == 2 || lab == 3 || lab == 4 || lab == 5 || lab == 7 || lab == 8;
  }

  static void slidingMin1D(const float* src, float* dst, int n, int rad, std::vector<int>& dq) {
    int head = 0, tail = 0;
    int r_added = -1;
    for (int i = 0; i < n; ++i) {
      const int hi = std::min(n - 1, i + rad);
      while (r_added < hi) {
        ++r_added;
        const float v = src[r_added];
        while (tail > head && src[dq[tail - 1]] >= v) --tail;
        dq[tail++] = r_added;
      }
      const int lo = std::max(0, i - rad);
      while (head < tail && dq[head] < lo) ++head;
      dst[i] = src[dq[head]];
    }
  }

  static void slidingMax1D(const float* src, float* dst, int n, int rad, std::vector<int>& dq) {
    int head = 0, tail = 0;
    int r_added = -1;
    for (int i = 0; i < n; ++i) {
      const int hi = std::min(n - 1, i + rad);
      while (r_added < hi) {
        ++r_added;
        const float v = src[r_added];
        while (tail > head && src[dq[tail - 1]] <= v) --tail;
        dq[tail++] = r_added;
      }
      const int lo = std::max(0, i - rad);
      while (head < tail && dq[head] < lo) ++head;
      dst[i] = src[dq[head]];
    }
  }

  void sliding2D(const std::vector<float>& src, std::vector<float>& dst, int rad, bool is_min) const {
    const int h = height_;
    const int w = width_;
    const size_t n = static_cast<size_t>(h) * static_cast<size_t>(w);
    std::vector<float> tmp(n);
    dst.resize(n);
    std::vector<int> dq(static_cast<size_t>(std::max(h, w)));

    for (int r = 0; r < h; ++r) {
      const float* row_in = src.data() + static_cast<size_t>(r) * w;
      float* row_out = tmp.data() + static_cast<size_t>(r) * w;
      if (is_min) slidingMin1D(row_in, row_out, w, rad, dq);
      else slidingMax1D(row_in, row_out, w, rad, dq);
    }

    std::vector<float> col_in(static_cast<size_t>(h));
    std::vector<float> col_out(static_cast<size_t>(h));
    for (int c = 0; c < w; ++c) {
      for (int r = 0; r < h; ++r) col_in[r] = tmp[static_cast<size_t>(r) * w + c];
      if (is_min) slidingMin1D(col_in.data(), col_out.data(), h, rad, dq);
      else slidingMax1D(col_in.data(), col_out.data(), h, rad, dq);
      for (int r = 0; r < h; ++r) dst[static_cast<size_t>(r) * w + c] = col_out[r];
    }
  }

  void rebuildLookupCaches() {
    const size_t n = static_cast<size_t>(width_) * static_cast<size_t>(height_);
    const float pos_inf = std::numeric_limits<float>::infinity();
    const float neg_inf = -std::numeric_limits<float>::infinity();

    // 1. Precompute localBandAt passable ground envelope within 0.35m for non-passable cells,
    //    then propagate nearest-passable ground Z via multi-source BFS for thick/outer walls (>0.35m).
    std::vector<float> pass_min_in(n, pos_inf);
    std::vector<float> pass_max_in(n, neg_inf);
    std::vector<float> floor_min_in(n, neg_inf);
    std::vector<float> floor_max_in(n, neg_inf);
    std::vector<float> nearest_pass_z(n, std::numeric_limits<float>::quiet_NaN());
    std::queue<size_t> bfs_q;
    for (size_t i = 0; i < n; ++i) {
      if (isPassable(label_[i]) && std::isfinite(z_ground_[i])) {
        pass_min_in[i] = z_ground_[i];
        pass_max_in[i] = z_ground_[i];
        floor_min_in[i] = z_ground_[i];
        floor_max_in[i] = z_ground_[i];
        nearest_pass_z[i] = z_ground_[i];
        bfs_q.push(i);
      }
    }

    const int band_rad = std::max(4, static_cast<int>(std::ceil(0.35f / resolution_)));
    sliding2D(pass_min_in, band_z_min_, band_rad, /*is_min=*/true);
    sliding2D(pass_max_in, band_z_max_, band_rad, /*is_min=*/false);
    for (size_t i = 0; i < n; ++i) {
      if (isPassable(label_[i]) && std::isfinite(z_ground_[i])) {
        band_z_min_[i] = z_ground_[i];
        band_z_max_[i] = z_ground_[i];
      }
    }

    bool any_missing_band = false;
    for (size_t i = 0; i < n; ++i) {
      if (!std::isfinite(band_z_min_[i]) || !std::isfinite(band_z_max_[i])) {
        any_missing_band = true;
        break;
      }
    }
    if (any_missing_band && !bfs_q.empty()) {
      constexpr int kDr[4] = {-1, 1, 0, 0};
      constexpr int kDc[4] = {0, 0, -1, 1};
      while (!bfs_q.empty()) {
        const size_t cur = bfs_q.front();
        bfs_q.pop();
        const int r = static_cast<int>(cur / static_cast<size_t>(width_));
        const int c = static_cast<int>(cur % static_cast<size_t>(width_));
        const float zc = nearest_pass_z[cur];
        for (int k = 0; k < 4; ++k) {
          const int nr = r + kDr[k];
          const int nc = c + kDc[k];
          if (nr < 0 || nr >= height_ || nc < 0 || nc >= width_) continue;
          const size_t nidx = static_cast<size_t>(nr) * static_cast<size_t>(width_) + static_cast<size_t>(nc);
          if (!std::isfinite(nearest_pass_z[nidx])) {
            nearest_pass_z[nidx] = zc;
            bfs_q.push(nidx);
          }
        }
      }
      for (size_t i = 0; i < n; ++i) {
        if ((!std::isfinite(band_z_min_[i]) || !std::isfinite(band_z_max_[i])) &&
            std::isfinite(nearest_pass_z[i])) {
          band_z_min_[i] = nearest_pass_z[i];
          band_z_max_[i] = nearest_pass_z[i];
        }
      }
    }

    // 2. Precompute isConfirmedFloorPoint caches:
    //    - confirmed_floor_{min,max}_z_: finite iff entire [-rad, +rad]^2 is in-bounds and passable.
    //    - passable_floor_{min,max}_z_: min/max over passable cells only within [-rad, +rad]^2
    //      for wall-foot passable cells (ignoring non-passable obstacle roofs).
    const int floor_rad = std::max(1, static_cast<int>(std::ceil(0.12f / resolution_)));
    sliding2D(floor_min_in, confirmed_floor_min_z_, floor_rad, /*is_min=*/true);
    sliding2D(floor_max_in, confirmed_floor_max_z_, floor_rad, /*is_min=*/false);
    sliding2D(pass_min_in, passable_floor_min_z_, floor_rad, /*is_min=*/true);
    sliding2D(pass_max_in, passable_floor_max_z_, floor_rad, /*is_min=*/false);
    for (int r = 0; r < height_; ++r) {
      const bool row_edge = (r < floor_rad || r + floor_rad >= height_);
      for (int c = 0; c < width_; ++c) {
        if (row_edge || c < floor_rad || c + floor_rad >= width_) {
          const size_t idx = static_cast<size_t>(r) * width_ + c;
          confirmed_floor_min_z_[idx] = neg_inf;
          confirmed_floor_max_z_[idx] = neg_inf;
        }
      }
    }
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
  std::vector<float> band_z_min_;
  std::vector<float> band_z_max_;
  std::vector<float> confirmed_floor_min_z_;
  std::vector<float> confirmed_floor_max_z_;
  std::vector<float> passable_floor_min_z_;
  std::vector<float> passable_floor_max_z_;
};

}  // namespace pnav_localization
