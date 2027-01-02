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

template <typename Node>
inline void minHeapPush(std::vector<Node>& heap, float d, int32_t idx) {
  size_t i = heap.size();
  heap.push_back({d, idx});
  while (i > 0) {
    const size_t p = (i - 1) >> 2;
    if (heap[p].d <= d) break;
    heap[i] = heap[p];
    i = p;
  }
  heap[i] = {d, idx};
}

template <typename Node>
inline Node minHeapPop(std::vector<Node>& heap) {
  const Node top = heap[0];
  const Node last = heap.back();
  heap.pop_back();
  const size_t sz = heap.size();
  if (sz > 0) {
    size_t i = 0;
    while (true) {
      const size_t c0 = (i << 2) + 1;
      if (c0 >= sz) break;
      size_t best = c0;
      float best_d = heap[c0].d;
      const size_t c_end = std::min(sz, c0 + 4);
      for (size_t c = c0 + 1; c < c_end; ++c) {
        if (heap[c].d < best_d) {
          best_d = heap[c].d;
          best = c;
        }
      }
      if (last.d <= best_d) break;
      heap[i] = heap[best];
      i = best;
    }
    heap[i] = last;
  }
  return top;
}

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
  std::vector<float> new_z_ground(n);
  std::vector<float> new_clearance(n);
  std::vector<float> new_dir_rad(n);

  in.read(reinterpret_cast<char*>(new_label.data()), static_cast<std::streamsize>(n));
  // Skip legacy baked Euclidean tunnel_trigger payload (recomputed geodesically below so walls never bleed)
  in.seekg(static_cast<std::streamoff>(n), std::ios::cur);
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
  z_ground_ = std::move(new_z_ground);
  clearance_ = std::move(new_clearance);
  dir_rad_ = std::move(new_dir_rad);

  // Heal isolated single-pixel (<= 0.04m) CAD triangle-seam elevation potholes on TERRAIN_FLAT decks
  // so 2.5cm raycast cracks never fabricate phantom hard-safety cliff pillars in passable areas (B14).
  if (resolution_ <= 0.04f && width_ >= 3 && height_ >= 3) {
    std::vector<float> healed_z = z_ground_;
    float nbr[8];
    for (int r = 1; r + 1 < height_; ++r) {
      const size_t row_off = static_cast<size_t>(r) * static_cast<size_t>(width_);
      for (int c = 1; c + 1 < width_; ++c) {
        const size_t idx = row_off + static_cast<size_t>(c);
        if (label_[idx] != TERRAIN_FLAT || !std::isfinite(z_ground_[idx])) continue;
        int cnt = 0;
        float zmin = 1e9f, zmax = -1e9f;
        for (int dr = -1; dr <= 1; ++dr) {
          for (int dc = -1; dc <= 1; ++dc) {
            if (dr == 0 && dc == 0) continue;
            const size_t nidx = static_cast<size_t>(r + dr) * static_cast<size_t>(width_) + static_cast<size_t>(c + dc);
            if (!isPassableLabel(static_cast<TerrainLabel>(label_[nidx]))) continue;
            const float nz = z_ground_[nidx];
            if (!std::isfinite(nz)) continue;
            nbr[cnt++] = nz;
            if (nz < zmin) zmin = nz;
            if (nz > zmax) zmax = nz;
          }
        }
        if (cnt >= 6 && (zmax - zmin) <= 0.12f) {
          std::sort(nbr, nbr + cnt);
          const float med = nbr[cnt / 2];
          if (med - z_ground_[idx] >= 0.16f) {
            healed_z[idx] = med;
          }
        }
      }
    }
    z_ground_.swap(healed_z);
  }

  geodesic_cache_dirty_ = true;
  surface_cache_dirty_ = true;
  // Build geodesic fields and surface envelope ONCE on loadBin (zero redundant EDT rebuilds)
  ensureGeodesicCaches();
  ensureSurfaceCaches();
  return true;
}

void TerrainGrid::clear() {
  width_ = 0;
  height_ = 0;
  has_tunnel_cells_ = false;
  has_slope_cells_ = false;
  geodesic_cache_dirty_ = true;
  tunnel_geo_max_r_ = 0.0f;
  slope_geo_max_r_ = 0.0f;
  label_.clear();
  z_ground_.clear();
  clearance_.clear();
  dir_rad_.clear();
  tunnel_geo_dist_.clear();
  tunnel_comp_id_.clear();
  tunnel_axis_rad_.clear();
  tunnel_comp_cells_.clear();
  slope_geo_dist_.clear();
  slope_axis_rad_.clear();
  scratch_stamp_.clear();
  scratch_stamp_val_ = 0;
  scratch_dist_.clear();
  scratch_queue_.clear();
  scratch_heap_.clear();
  surface_cache_dirty_ = true;
  surf_z_min_.clear();
  surf_z_max_.clear();
  tunnel_ceil_z_.clear();
}

void TerrainGrid::createSynthetic(int width, int height, float resolution, float origin_x, float origin_y) {
  width_ = std::max(0, width);
  height_ = std::max(0, height);
  resolution_ = (std::isfinite(resolution) && resolution > 1e-4f) ? resolution : 0.05f;
  origin_x_ = std::isfinite(origin_x) ? origin_x : 0.0f;
  origin_y_ = std::isfinite(origin_y) ? origin_y : 0.0f;
  const size_t n = static_cast<size_t>(width_) * static_cast<size_t>(height_);
  label_.assign(n, TERRAIN_FLAT);
  z_ground_.assign(n, 0.0f);
  clearance_.assign(n, std::numeric_limits<float>::infinity());
  dir_rad_.assign(n, 0.0f);
  has_tunnel_cells_ = false;
  has_slope_cells_ = false;
  tunnel_geo_max_r_ = 0.0f;
  slope_geo_max_r_ = 0.0f;
  tunnel_comp_cells_.clear();
  geodesic_cache_dirty_ = true;
  surface_cache_dirty_ = true;
}

void TerrainGrid::setRect(float xmin, float ymin, float xmax, float ymax, TerrainLabel label,
                          float z_ground, float clearance, float dir_rad) {
  const float safe_dir = std::isfinite(dir_rad) ? dir_rad : 0.0f;
  for (int r = 0; r < height_; ++r) {
    const float y = origin_y_ + (static_cast<float>(r) + 0.5f) * resolution_;
    if (y < ymin || y > ymax) continue;
    for (int c = 0; c < width_; ++c) {
      const float x = origin_x_ + (static_cast<float>(c) + 0.5f) * resolution_;
      if (x < xmin || x > xmax) continue;
      const size_t idx = static_cast<size_t>(r) * width_ + static_cast<size_t>(c);
      label_[idx] = static_cast<uint8_t>(label);
      z_ground_[idx] = z_ground;
      clearance_[idx] = clearance;
      dir_rad_[idx] = safe_dir;
    }
  }
  geodesic_cache_dirty_ = true;
  surface_cache_dirty_ = true;
}

void TerrainGrid::rebuildTunnelTrigger(float margin_m) {
  tunnel_trigger_margin_m_ = (std::isfinite(margin_m) && margin_m >= 0.0f) ? margin_m : 0.0f;
  ensureGeodesicCaches(tunnel_trigger_margin_m_, 0.0f);
}

void TerrainGrid::rebuildTunnelDuck(float margin_m) {
  tunnel_duck_margin_m_ = (std::isfinite(margin_m) && margin_m >= 0.0f) ? margin_m : 0.0f;
  ensureGeodesicCaches(tunnel_duck_margin_m_, 0.0f);
}

uint32_t TerrainGrid::nextScratchStamp() const {
  const size_t n = static_cast<size_t>(width_) * static_cast<size_t>(height_);
  if (scratch_stamp_.size() != n) {
    scratch_stamp_.assign(n, 0);
    scratch_stamp_val_ = 0;
  }
  if (++scratch_stamp_val_ == 0) {
    std::fill(scratch_stamp_.begin(), scratch_stamp_.end(), 0);
    scratch_stamp_val_ = 1;
  }
  return scratch_stamp_val_;
}

void TerrainGrid::ensureGeodesicCaches(float req_tunnel_r, float req_slope_r) const {
  const float safe_req_t = (std::isfinite(req_tunnel_r) && req_tunnel_r > 0.0f) ? req_tunnel_r : 0.0f;
  const float safe_req_s = (std::isfinite(req_slope_r) && req_slope_r > 0.0f) ? req_slope_r : 0.0f;
  if (!geodesic_cache_dirty_ &&
      (!has_tunnel_cells_ || safe_req_t <= tunnel_geo_max_r_) &&
      (!has_slope_cells_ || safe_req_s <= slope_geo_max_r_)) {
    return;
  }

  const size_t n = static_cast<size_t>(width_) * static_cast<size_t>(height_);
  if (empty() || n == 0) {
    geodesic_cache_dirty_ = false;
    has_tunnel_cells_ = false;
    has_slope_cells_ = false;
    tunnel_geo_max_r_ = 0.0f;
    slope_geo_max_r_ = 0.0f;
    tunnel_geo_dist_.clear();
    tunnel_comp_id_.clear();
    tunnel_axis_rad_.clear();
    tunnel_comp_cells_.clear();
    slope_geo_dist_.clear();
    slope_axis_rad_.clear();
    return;
  }

  const bool need_tunnel = geodesic_cache_dirty_ || (has_tunnel_cells_ && safe_req_t > tunnel_geo_max_r_);
  const bool need_slope = geodesic_cache_dirty_ || (has_slope_cells_ && safe_req_s > slope_geo_max_r_);

  if (geodesic_cache_dirty_) {
    has_tunnel_cells_ = false;
    has_slope_cells_ = false;
    for (size_t i = 0; i < n; ++i) {
      if (label_[i] == TERRAIN_TUNNEL) has_tunnel_cells_ = true;
      else if (label_[i] == TERRAIN_SLOPE) has_slope_cells_ = true;
    }
  }

  static constexpr int kDc[8] = {1, -1, 0, 0, 1, 1, -1, -1};
  static constexpr int kDr[8] = {0, 0, 1, -1, 1, -1, 1, -1};
  const float step_m[8] = {resolution_, resolution_, resolution_, resolution_,
                           resolution_ * 1.41421356f, resolution_ * 1.41421356f,
                           resolution_ * 1.41421356f, resolution_ * 1.41421356f};
  const float pos_inf = std::numeric_limits<float>::infinity();

  // Keep local heap/queue here so ensureGeodesicCaches never clobbers scratch_stamp_ of callers.
  std::vector<GeoHeapNode> heap;
  std::vector<int32_t> bfs_q;

  if (need_tunnel) {
    tunnel_geo_max_r_ = std::max({tunnel_trigger_margin_m_, tunnel_duck_margin_m_, 2.0f, safe_req_t}) + 0.5f;
    tunnel_comp_cells_.clear();
    if (!has_tunnel_cells_) {
      tunnel_geo_dist_.clear();
      tunnel_comp_id_.clear();
      tunnel_axis_rad_.clear();
    } else {
      tunnel_geo_dist_.assign(n, pos_inf);
      tunnel_comp_id_.assign(n, -1);
      tunnel_axis_rad_.assign(n, 0.0f);
      heap.clear();
      bfs_q.clear();

      // 1. Partition TERRAIN_TUNNEL cells into 8-connected components and seed multi-source Dijkstra
      for (int r = 0; r < height_; ++r) {
        const size_t row_off = static_cast<size_t>(r) * width_;
        for (int c = 0; c < width_; ++c) {
          const int32_t idx = static_cast<int32_t>(row_off + static_cast<size_t>(c));
          if (label_[idx] != TERRAIN_TUNNEL || tunnel_comp_id_[idx] >= 0) continue;

          const int32_t comp_id = static_cast<int32_t>(tunnel_comp_cells_.size());
          tunnel_comp_cells_.emplace_back();
          auto& cells = tunnel_comp_cells_.back();

          bfs_q.clear();
          bfs_q.push_back(idx);
          tunnel_comp_id_[idx] = comp_id;
          tunnel_geo_dist_[idx] = 0.0f;
          tunnel_axis_rad_[idx] = std::isfinite(dir_rad_[idx]) ? dir_rad_[idx] : 0.0f;
          size_t head = 0;
          while (head < bfs_q.size()) {
            const int32_t cur = bfs_q[head++];
            cells.push_back(cur);
            minHeapPush(heap, 0.0f, cur);
            const int cc = cur % width_;
            const int cr = cur / width_;
            for (int k = 0; k < 8; ++k) {
              const int nc = cc + kDc[k];
              const int nr = cr + kDr[k];
              if (nc < 0 || nc >= width_ || nr < 0 || nr >= height_) continue;
              const int32_t nidx = nr * width_ + nc;
              if (label_[nidx] != TERRAIN_TUNNEL || tunnel_comp_id_[nidx] >= 0) continue;
              tunnel_comp_id_[nidx] = comp_id;
              tunnel_geo_dist_[nidx] = 0.0f;
              tunnel_axis_rad_[nidx] = std::isfinite(dir_rad_[nidx]) ? dir_rad_[nidx] : 0.0f;
              bfs_q.push_back(nidx);
            }
          }
        }
      }

      // 2. Bounded passable-only geodesic Dijkstra outward from all TERRAIN_TUNNEL cells
      //    (strictly blocked by TERRAIN_OBSTACLE / TERRAIN_HARD_FORBIDDEN / STEP_HIGH / UNKNOWN walls)
      while (!heap.empty()) {
        const GeoHeapNode cur = minHeapPop(heap);
        if (cur.d > tunnel_geo_dist_[cur.idx] + 1e-6f) continue;
        if (cur.d >= tunnel_geo_max_r_) break;

        const int cc = cur.idx % width_;
        const int cr = cur.idx / width_;
        const int32_t cur_comp = tunnel_comp_id_[cur.idx];
        const float cur_axis = tunnel_axis_rad_[cur.idx];

        for (int k = 0; k < 8; ++k) {
          const int nc = cc + kDc[k];
          const int nr = cr + kDr[k];
          if (nc < 0 || nc >= width_ || nr < 0 || nr >= height_) continue;
          const int32_t nidx = nr * width_ + nc;
          if (!isPassableLabel(static_cast<TerrainLabel>(label_[nidx]))) continue;
          // Strict diagonal corner check: never leap diagonally across a wall corner or seam
          if (k >= 4) {
            const size_t s1 = static_cast<size_t>(cr) * width_ + static_cast<size_t>(nc);
            const size_t s2 = static_cast<size_t>(nr) * width_ + static_cast<size_t>(cc);
            if (!isPassableLabel(static_cast<TerrainLabel>(label_[s1])) ||
                !isPassableLabel(static_cast<TerrainLabel>(label_[s2]))) {
              continue;
            }
          }
          const float nd = cur.d + step_m[k];
          if (nd > tunnel_geo_max_r_ + 1e-6f) continue;
          if (nd + 1e-6f < tunnel_geo_dist_[nidx]) {
            tunnel_geo_dist_[nidx] = nd;
            tunnel_comp_id_[nidx] = cur_comp;
            tunnel_axis_rad_[nidx] = cur_axis;
            minHeapPush(heap, nd, nidx);
          }
        }
      }
    }
  }

  if (need_slope) {
    slope_geo_max_r_ = std::max(1.2f, safe_req_s) + 0.1f;
    if (!has_slope_cells_) {
      slope_geo_dist_.clear();
      slope_axis_rad_.clear();
    } else {
      slope_geo_dist_.assign(n, pos_inf);
      slope_axis_rad_.assign(n, 0.0f);
      heap.clear();
      for (size_t i = 0; i < n; ++i) {
        if (label_[i] == TERRAIN_SLOPE) {
          slope_geo_dist_[i] = 0.0f;
          slope_axis_rad_[i] = std::isfinite(dir_rad_[i]) ? dir_rad_[i] : 0.0f;
          minHeapPush(heap, 0.0f, static_cast<int32_t>(i));
        }
      }
      while (!heap.empty()) {
        const GeoHeapNode cur = minHeapPop(heap);
        if (cur.d > slope_geo_dist_[cur.idx] + 1e-6f) continue;
        if (cur.d >= slope_geo_max_r_) break;

        const int cc = cur.idx % width_;
        const int cr = cur.idx / width_;
        const float cur_axis = slope_axis_rad_[cur.idx];

        for (int k = 0; k < 8; ++k) {
          const int nc = cc + kDc[k];
          const int nr = cr + kDr[k];
          if (nc < 0 || nc >= width_ || nr < 0 || nr >= height_) continue;
          const int32_t nidx = nr * width_ + nc;
          if (!isPassableLabel(static_cast<TerrainLabel>(label_[nidx]))) continue;
          if (k >= 4) {
            const size_t s1 = static_cast<size_t>(cr) * width_ + static_cast<size_t>(nc);
            const size_t s2 = static_cast<size_t>(nr) * width_ + static_cast<size_t>(cc);
            if (!isPassableLabel(static_cast<TerrainLabel>(label_[s1])) ||
                !isPassableLabel(static_cast<TerrainLabel>(label_[s2]))) {
              continue;
            }
          }
          const float nd = cur.d + step_m[k];
          if (nd > slope_geo_max_r_ + 1e-6f) continue;
          if (nd + 1e-6f < slope_geo_dist_[nidx]) {
            slope_geo_dist_[nidx] = nd;
            slope_axis_rad_[nidx] = cur_axis;
            minHeapPush(heap, nd, nidx);
          }
        }
      }
    }
  }

  geodesic_cache_dirty_ = false;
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
  return static_cast<TerrainLabel>(label_[static_cast<size_t>(r) * width_ + static_cast<size_t>(c)]);
}

float TerrainGrid::groundZAt(float x, float y, float fallback_z) const {
  int c = 0, r = 0;
  if (!worldToCell(x, y, c, r)) return fallback_z;
  const float z = z_ground_[static_cast<size_t>(r) * width_ + static_cast<size_t>(c)];
  return std::isfinite(z) ? z : fallback_z;
}

void TerrainGrid::ensureSurfaceCaches() const {
  if (!surface_cache_dirty_) return;
  surface_cache_dirty_ = false;
  const size_t n = static_cast<size_t>(width_) * static_cast<size_t>(height_);
  if (empty() || n == 0) {
    surf_z_min_.clear();
    surf_z_max_.clear();
    tunnel_ceil_z_.clear();
    return;
  }

  const float pos_inf = std::numeric_limits<float>::infinity();
  const float neg_inf = -std::numeric_limits<float>::infinity();
  std::vector<float> pass_min_in(n, pos_inf);
  std::vector<float> pass_max_in(n, neg_inf);
  std::vector<float> ceil_in(n, pos_inf);
  bool any_tunnel_ceil = false;
  for (size_t i = 0; i < n; ++i) {
    const auto lab = static_cast<TerrainLabel>(label_[i]);
    if (isPassableLabel(lab) && std::isfinite(z_ground_[i])) {
      pass_min_in[i] = z_ground_[i];
      pass_max_in[i] = z_ground_[i];
      if (lab == TERRAIN_TUNNEL && std::isfinite(clearance_[i]) &&
          clearance_[i] > 0.05f && clearance_[i] < 1.0f) {
        ceil_in[i] = z_ground_[i] + clearance_[i];
        any_tunnel_ceil = true;
      }
    }
  }

  auto sliding1D = [](const float* src, float* dst, int len, int rad, bool is_min, std::vector<int>& dq) {
    int head = 0, tail = 0, r_added = -1;
    for (int i = 0; i < len; ++i) {
      const int hi = std::min(len - 1, i + rad);
      while (r_added < hi) {
        ++r_added;
        const float v = src[r_added];
        if (is_min) {
          while (tail > head && src[dq[tail - 1]] >= v) --tail;
        } else {
          while (tail > head && src[dq[tail - 1]] <= v) --tail;
        }
        dq[tail++] = r_added;
      }
      const int lo = std::max(0, i - rad);
      while (head < tail && dq[head] < lo) ++head;
      dst[i] = src[dq[head]];
    }
  };

  auto sliding2D = [&](const std::vector<float>& src, std::vector<float>& dst, int rad, bool is_min) {
    std::vector<float> tmp(n);
    dst.resize(n);
    std::vector<int> dq(static_cast<size_t>(std::max(width_, height_)));
    for (int r = 0; r < height_; ++r) {
      const float* row_in = src.data() + static_cast<size_t>(r) * width_;
      float* row_out = tmp.data() + static_cast<size_t>(r) * width_;
      sliding1D(row_in, row_out, width_, rad, is_min, dq);
    }
    std::vector<float> col_in(static_cast<size_t>(height_));
    std::vector<float> col_out(static_cast<size_t>(height_));
    for (int c = 0; c < width_; ++c) {
      for (int r = 0; r < height_; ++r) col_in[r] = tmp[static_cast<size_t>(r) * width_ + static_cast<size_t>(c)];
      sliding1D(col_in.data(), col_out.data(), height_, rad, is_min, dq);
      for (int r = 0; r < height_; ++r) dst[static_cast<size_t>(r) * width_ + static_cast<size_t>(c)] = col_out[r];
    }
  };

  surf_cache_r_xy_ = 0.16f;
  const int surf_rad = std::max(1, static_cast<int>(std::ceil((surf_cache_r_xy_ + 0.5f * resolution_) / resolution_)));
  sliding2D(pass_min_in, surf_z_min_, surf_rad, /*is_min=*/true);
  sliding2D(pass_max_in, surf_z_max_, surf_rad, /*is_min=*/false);

  if (any_tunnel_ceil) {
    const int ceil_rad = std::max(1, static_cast<int>(std::ceil(0.15f / resolution_)));
    sliding2D(ceil_in, tunnel_ceil_z_, ceil_rad, /*is_min=*/true);
  } else {
    tunnel_ceil_z_.assign(n, pos_inf);
  }
}

float TerrainGrid::localPassableGroundZ(float x, float y, float fallback_z) const {
  if (empty() || !std::isfinite(x) || !std::isfinite(y)) return fallback_z;
  int c = 0, r = 0;
  if (!worldToCell(x, y, c, r)) return fallback_z;
  const size_t idx = static_cast<size_t>(r) * width_ + static_cast<size_t>(c);
  if (isPassableLabel(static_cast<TerrainLabel>(label_[idx])) && std::isfinite(z_ground_[idx])) {
    return z_ground_[idx];
  }
  ensureSurfaceCaches();
  const float zmin = surf_z_min_[idx];
  return std::isfinite(zmin) ? zmin : fallback_z;
}

bool TerrainGrid::isOnTraversableSurface(float x, float y, float z, float r_xy, float r_z) const {
  if (empty() || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) ||
      r_xy <= 1e-4f || r_z <= 1e-4f) {
    return false;
  }
  int c0 = 0, r0 = 0;
  if (!worldToCell(x, y, c0, r0)) return false;
  ensureSurfaceCaches();
  const size_t idx0 = static_cast<size_t>(r0) * width_ + static_cast<size_t>(c0);

  // O(1) fast-path reject using precomputed +-0.16m passable surface Z envelope
  if (r_xy <= surf_cache_r_xy_ + 1e-4f) {
    const float smin = surf_z_min_[idx0];
    const float smax = surf_z_max_[idx0];
    if (!std::isfinite(smin) || !std::isfinite(smax)) return false;
    if (z < smin - r_z || z > smax + r_z) return false;
  }

  // Exact anisotropic ellipsoid check against local passable cells only (NEVER swallows walls or enemies!)
  const float half_res = 0.5f * resolution_;
  const int rad = std::max(1, static_cast<int>(std::ceil((r_xy + half_res) / resolution_)));
  const float inv_rxy2 = 1.0f / (r_xy * r_xy);
  const float inv_rz2 = 1.0f / (r_z * r_z);
  const int r_lo = std::max(0, r0 - rad);
  const int r_hi = std::min(height_ - 1, r0 + rad);
  const int c_lo = std::max(0, c0 - rad);
  const int c_hi = std::min(width_ - 1, c0 + rad);
  for (int nr = r_lo; nr <= r_hi; ++nr) {
    const float cy = origin_y_ + (static_cast<float>(nr) + 0.5f) * resolution_;
    const float dy = std::max(0.0f, std::abs(cy - y) - half_res);
    const float dy_term = (dy * dy) * inv_rxy2;
    if (dy_term > 1.0f) continue;
    const size_t row_off = static_cast<size_t>(nr) * width_;
    for (int nc = c_lo; nc <= c_hi; ++nc) {
      const size_t nidx = row_off + static_cast<size_t>(nc);
      if (!isPassableLabel(static_cast<TerrainLabel>(label_[nidx]))) continue;
      const float zg = z_ground_[nidx];
      if (!std::isfinite(zg)) continue;
      const float dz = zg - z;
      const float dz_term = (dz * dz) * inv_rz2;
      if (dy_term + dz_term > 1.0f) continue;
      const float cx = origin_x_ + (static_cast<float>(nc) + 0.5f) * resolution_;
      const float dx = std::max(0.0f, std::abs(cx - x) - half_res);
      if (dy_term + (dx * dx) * inv_rxy2 + dz_term <= 1.0f) {
        return true;
      }
    }
  }
  return false;
}

bool TerrainGrid::isTunnelOverhead(float x, float y, float z, float margin_m) const {
  if (empty() || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) return false;
  int c0 = 0, r0 = 0;
  if (!worldToCell(x, y, c0, r0)) return false;
  ensureSurfaceCaches();
  const float ceil_z = tunnel_ceil_z_[static_cast<size_t>(r0) * width_ + static_cast<size_t>(c0)];
  return std::isfinite(ceil_z) && (z >= ceil_z - margin_m);
}

float TerrainGrid::conservativeGroundZ(float x, float y, float local_floor_z) const {
  // Never take 3x3 max (which elevates baseline next to steps and swallows low obstacles!).
  // Use center cell cross-checked conservatively against local floor.
  int c = 0, r = 0;
  if (!worldToCell(x, y, c, r)) return local_floor_z;
  const size_t idx = static_cast<size_t>(r) * width_ + static_cast<size_t>(c);
  const float z = z_ground_[idx];
  if (!std::isfinite(z)) return local_floor_z;
  // On known passable surfaces (lower floor, elevated highland plateau, slopes, tunnels, undulations),
  // trust CAD-calibrated z_ground directly so elevated highlands are never misclassified as dynamic obstacles!
  const uint8_t lab = label_[idx];
  if (isPassableLabel(static_cast<TerrainLabel>(lab))) {
    return z;
  }
  return std::min(z, local_floor_z + 0.08f);
}

float TerrainGrid::clearanceAt(float x, float y) const {
  int c = 0, r = 0;
  if (!worldToCell(x, y, c, r)) return std::numeric_limits<float>::infinity();
  return clearance_[static_cast<size_t>(r) * width_ + static_cast<size_t>(c)];
}

float TerrainGrid::axisAt(float x, float y) const {
  int c = 0, r = 0;
  if (!worldToCell(x, y, c, r)) return 0.0f;
  const size_t idx = static_cast<size_t>(r) * width_ + static_cast<size_t>(c);
  const TerrainLabel lab = static_cast<TerrainLabel>(label_[idx]);
  // Never overwrite TERRAIN_SLOPE or TERRAIN_TUNNEL CAD axis with neighbor propagation.
  if (lab == TERRAIN_SLOPE || lab == TERRAIN_TUNNEL) {
    const float a = dir_rad_[idx];
    return std::isfinite(a) ? a : 0.0f;
  }
  ensureGeodesicCaches();
  if (has_tunnel_cells_ && !tunnel_geo_dist_.empty() &&
      tunnel_geo_dist_[idx] <= tunnel_trigger_margin_m_ + 1e-5f &&
      std::isfinite(tunnel_axis_rad_[idx])) {
    return tunnel_axis_rad_[idx];
  }
  const float a = dir_rad_[idx];
  return std::isfinite(a) ? a : 0.0f;
}

float TerrainGrid::tunnelAxisAt(float x, float y) const {
  int c = 0, r = 0;
  if (!worldToCell(x, y, c, r)) return 0.0f;
  ensureGeodesicCaches();
  const size_t idx = static_cast<size_t>(r) * width_ + static_cast<size_t>(c);
  if (has_tunnel_cells_ && !tunnel_geo_dist_.empty() &&
      std::isfinite(tunnel_geo_dist_[idx]) && std::isfinite(tunnel_axis_rad_[idx])) {
    return tunnel_axis_rad_[idx];
  }
  return axisAt(x, y);
}

int32_t TerrainGrid::tunnelComponentAt(float x, float y) const {
  int c = 0, r = 0;
  if (!worldToCell(x, y, c, r)) return -1;
  ensureGeodesicCaches();
  if (!has_tunnel_cells_ || tunnel_comp_id_.empty()) return -1;
  return tunnel_comp_id_[static_cast<size_t>(r) * width_ + static_cast<size_t>(c)];
}

bool TerrainGrid::hasTunnelCells() const {
  ensureGeodesicCaches();
  return has_tunnel_cells_;
}

float TerrainGrid::tunnelGeoDistance(float x, float y) const {
  const float pos_inf = std::numeric_limits<float>::infinity();
  if (empty() || !std::isfinite(x) || !std::isfinite(y)) return pos_inf;
  ensureGeodesicCaches();
  if (!has_tunnel_cells_ || tunnel_geo_dist_.empty()) return pos_inf;

  int c = 0, r = 0;
  if (!worldToCell(x, y, c, r)) return pos_inf;
  const size_t idx = static_cast<size_t>(r) * width_ + static_cast<size_t>(c);
  const TerrainLabel lab = static_cast<TerrainLabel>(label_[idx]);
  if (lab == TERRAIN_TUNNEL) return 0.0f;
  if (!isPassableLabel(lab)) return pos_inf;

  const float d_center = tunnel_geo_dist_[idx];
  if (!std::isfinite(d_center)) return pos_inf;

  // Wall-safe valid-weight-normalized bilinear interpolation:
  // only blends passable corners belonging to the same geodesic sheet/component (never across walls).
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

  const int32_t comp_center = tunnel_comp_id_[idx];
  const float max_sheet_jump = 2.5f * resolution_;
  float w_sum = 0.0f;
  float v_sum = 0.0f;

  auto accum = [&](int qc, int qr, float w) {
    if (w <= 0.0f) return;
    const size_t qidx = static_cast<size_t>(qr) * width_ + static_cast<size_t>(qc);
    if (!isPassableLabel(static_cast<TerrainLabel>(label_[qidx]))) return;
    const float qd = tunnel_geo_dist_[qidx];
    if (!std::isfinite(qd)) return;
    if (tunnel_comp_id_[qidx] != comp_center) return;
    if (std::abs(qd - d_center) > max_sheet_jump) return;
    w_sum += w;
    v_sum += w * qd;
  };

  accum(c0, r0, (1.0f - tx) * (1.0f - ty));
  accum(c1, r0, tx * (1.0f - ty));
  accum(c0, r1, (1.0f - tx) * ty);
  accum(c1, r1, tx * ty);

  return (w_sum > 1e-6f) ? (v_sum / w_sum) : d_center;
}

bool TerrainGrid::inTunnelTrigger(float x, float y) const {
  return tunnelGeoDistance(x, y) <= tunnel_trigger_margin_m_ + 1e-5f;
}

bool TerrainGrid::inTunnelDuck(float x, float y) const {
  return tunnelGeoDistance(x, y) <= tunnel_duck_margin_m_ + 1e-5f;
}

float TerrainGrid::distToTunnelLintel(float x, float y) const {
  const float pos_inf = std::numeric_limits<float>::infinity();
  if (empty() || !std::isfinite(x) || !std::isfinite(y)) return pos_inf;
  ensureGeodesicCaches();
  if (!has_tunnel_cells_ || tunnel_geo_dist_.empty()) return pos_inf;

  int c = 0, r = 0;
  if (!worldToCell(x, y, c, r)) return pos_inf;
  const size_t idx = static_cast<size_t>(r) * width_ + static_cast<size_t>(c);
  if (isPassableLabel(static_cast<TerrainLabel>(label_[idx]))) {
    return tunnelGeoDistance(x, y);
  }

  // If localization drifted 1 cell onto a jamb wall right beside a tunnel mouth, inspect only 1-cell
  // adjacent passable neighbors (5cm radius: never crosses a 0.175m = 3-4 cell dividing wall).
  float best = pos_inf;
  for (int dr = -1; dr <= 1; ++dr) {
    const int nr = r + dr;
    if (nr < 0 || nr >= height_) continue;
    for (int dc = -1; dc <= 1; ++dc) {
      if (dr == 0 && dc == 0) continue;
      const int nc = c + dc;
      if (nc < 0 || nc >= width_) continue;
      const size_t nidx = static_cast<size_t>(nr) * width_ + static_cast<size_t>(nc);
      if (!isPassableLabel(static_cast<TerrainLabel>(label_[nidx]))) continue;
      const float nd = tunnel_geo_dist_[nidx];
      if (!std::isfinite(nd)) continue;
      const float step = (dr != 0 && dc != 0) ? (resolution_ * 1.41421356f) : resolution_;
      best = std::min(best, nd + step);
    }
  }
  return best;
}

Eigen::Vector2f TerrainGrid::tunnelOutwardDir(float x, float y) const {
  if (empty() || !std::isfinite(x) || !std::isfinite(y)) return Eigen::Vector2f::Zero();
  ensureGeodesicCaches();
  if (!has_tunnel_cells_ || tunnel_geo_dist_.empty()) return Eigen::Vector2f::Zero();

  int c = 0, r = 0;
  if (!worldToCell(x, y, c, r)) return Eigen::Vector2f::Zero();
  const size_t idx = static_cast<size_t>(r) * width_ + static_cast<size_t>(c);
  const TerrainLabel lab = static_cast<TerrainLabel>(label_[idx]);
  if (lab == TERRAIN_TUNNEL || !isPassableLabel(lab)) return Eigen::Vector2f::Zero();

  const float d_c = tunnel_geo_dist_[idx];
  if (!std::isfinite(d_c)) return Eigen::Vector2f::Zero();
  const int32_t comp_c = tunnel_comp_id_[idx];
  const float max_jump = 2.0f * resolution_;

  auto validNeighborDist = [&](int nc, int nr, float& out_d) -> bool {
    if (nc < 0 || nc >= width_ || nr < 0 || nr >= height_) return false;
    const size_t nidx = static_cast<size_t>(nr) * width_ + static_cast<size_t>(nc);
    if (!isPassableLabel(static_cast<TerrainLabel>(label_[nidx]))) return false;
    const float nd = tunnel_geo_dist_[nidx];
    if (!std::isfinite(nd)) return false;
    if (tunnel_comp_id_[nidx] != comp_c) return false;
    if (std::abs(nd - d_c) > max_jump) return false;
    out_d = nd;
    return true;
  };

  // Finite difference over passable neighbors ONLY (gradient of increasing geodesic distance -> outward corridor dir)
  float d_xp = 0.0f, d_xm = 0.0f, d_yp = 0.0f, d_ym = 0.0f;
  const bool has_xp = validNeighborDist(c + 1, r, d_xp);
  const bool has_xm = validNeighborDist(c - 1, r, d_xm);
  const bool has_yp = validNeighborDist(c, r + 1, d_yp);
  const bool has_ym = validNeighborDist(c, r - 1, d_ym);

  float gx = 0.0f;
  if (has_xp && has_xm) gx = (d_xp - d_xm) / (2.0f * resolution_);
  else if (has_xp) gx = (d_xp - d_c) / resolution_;
  else if (has_xm) gx = (d_c - d_xm) / resolution_;

  float gy = 0.0f;
  if (has_yp && has_ym) gy = (d_yp - d_ym) / (2.0f * resolution_);
  else if (has_yp) gy = (d_yp - d_c) / resolution_;
  else if (has_ym) gy = (d_c - d_ym) / resolution_;

  Eigen::Vector2f g(gx, gy);
  float n = g.norm();
  if (!std::isfinite(n) || n < 1e-4f) {
    // Corner fallback: sum steepest-ascent passable 8-neighbors
    g.setZero();
    static constexpr int kDc[8] = {1, -1, 0, 0, 1, 1, -1, -1};
    static constexpr int kDr[8] = {0, 0, 1, -1, 1, -1, 1, -1};
    for (int k = 0; k < 8; ++k) {
      float nd = 0.0f;
      if (!validNeighborDist(c + kDc[k], r + kDr[k], nd)) continue;
      if (k >= 4) {
        const size_t s1 = static_cast<size_t>(r) * width_ + static_cast<size_t>(c + kDc[k]);
        const size_t s2 = static_cast<size_t>(r + kDr[k]) * width_ + static_cast<size_t>(c);
        if (!isPassableLabel(static_cast<TerrainLabel>(label_[s1])) ||
            !isPassableLabel(static_cast<TerrainLabel>(label_[s2]))) {
          continue;
        }
      }
      const float step = (k >= 4) ? (resolution_ * 1.41421356f) : resolution_;
      const float slope = (nd - d_c) / step;
      const float inv_len = (k >= 4) ? 0.70710678f : 1.0f;
      g += Eigen::Vector2f(static_cast<float>(kDc[k]) * inv_len, static_cast<float>(kDr[k]) * inv_len) * slope;
    }
    n = g.norm();
    if (!std::isfinite(n) || n < 1e-4f) return Eigen::Vector2f::Zero();
  }
  return g / n;
}

bool TerrainGrid::bodyCompletelyOutsideTunnel(float x, float y, float extra_margin_m) const {
  if (empty() || !std::isfinite(x) || !std::isfinite(y)) return true;
  const float eff_margin = (std::isfinite(extra_margin_m) && extra_margin_m > 0.0f) ? extra_margin_m : 0.0f;
  ensureGeodesicCaches(eff_margin + 0.05f, 0.0f);
  if (!has_tunnel_cells_ || tunnel_geo_dist_.empty()) return true;

  int c = 0, r = 0;
  if (!worldToCell(x, y, c, r)) return true;
  const size_t idx = static_cast<size_t>(r) * width_ + static_cast<size_t>(c);
  const TerrainLabel lab = static_cast<TerrainLabel>(label_[idx]);
  if (lab == TERRAIN_TUNNEL) return false;
  if (isPassableLabel(lab)) {
    return tunnelGeoDistance(x, y) > eff_margin;
  }

  // Non-passable wall cell: check 1-cell passable neighbors only (protects against 5cm jamb drift without crossing walls)
  for (int dr = -1; dr <= 1; ++dr) {
    const int nr = r + dr;
    if (nr < 0 || nr >= height_) continue;
    for (int dc = -1; dc <= 1; ++dc) {
      if (dr == 0 && dc == 0) continue;
      const int nc = c + dc;
      if (nc < 0 || nc >= width_) continue;
      const size_t nidx = static_cast<size_t>(nr) * width_ + static_cast<size_t>(nc);
      const TerrainLabel nlab = static_cast<TerrainLabel>(label_[nidx]);
      if (nlab == TERRAIN_TUNNEL) return false;
      if (!isPassableLabel(nlab)) continue;
      const float step = (dr != 0 && dc != 0) ? (resolution_ * 1.41421356f) : resolution_;
      if (tunnel_geo_dist_[nidx] + step <= eff_margin) return false;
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

  const float r_search = (std::isfinite(search_radius_m) && search_radius_m > 0.0f) ? search_radius_m : 0.0f;
  const float eff_dilate = (std::isfinite(dilate_margin_m) && dilate_margin_m > 0.0f) ? dilate_margin_m : 0.0f;
  ensureGeodesicCaches();
  if (!has_tunnel_cells_ || tunnel_comp_cells_.empty()) return false;

  int c0 = 0, r0 = 0;
  const bool in_grid = worldToCell(seed_x, seed_y, c0, r0);
  c0 = std::clamp(c0, 0, width_ - 1);
  r0 = std::clamp(r0, 0, height_ - 1);

  // 1. Identify target TERRAIN_TUNNEL component geodesically (never jumps across a dividing wall!)
  int32_t target_comp = -1;
  const size_t idx0 = static_cast<size_t>(r0) * width_ + static_cast<size_t>(c0);
  if (in_grid && isPassableLabel(static_cast<TerrainLabel>(label_[idx0])) &&
      tunnel_comp_id_[idx0] >= 0 && tunnel_geo_dist_[idx0] <= r_search + 1e-5f) {
    target_comp = tunnel_comp_id_[idx0];
  } else if (in_grid && isPassableLabel(static_cast<TerrainLabel>(label_[idx0])) && r_search > 0.0f) {
    // Passable-only bounded Dijkstra from seed up to r_search when outside cached tunnel_geo_max_r_
    const size_t n = static_cast<size_t>(width_) * static_cast<size_t>(height_);
    const uint32_t stamp = nextScratchStamp();
    if (scratch_dist_.size() != n) scratch_dist_.resize(n);
    scratch_heap_.clear();
    scratch_stamp_[idx0] = stamp;
    scratch_dist_[idx0] = 0.0f;
    minHeapPush(scratch_heap_, 0.0f, static_cast<int32_t>(idx0));

    static constexpr int kDc[8] = {1, -1, 0, 0, 1, 1, -1, -1};
    static constexpr int kDr[8] = {0, 0, 1, -1, 1, -1, 1, -1};
    const float step_m[8] = {resolution_, resolution_, resolution_, resolution_,
                             resolution_ * 1.41421356f, resolution_ * 1.41421356f,
                             resolution_ * 1.41421356f, resolution_ * 1.41421356f};
    while (!scratch_heap_.empty()) {
      const GeoHeapNode cur = minHeapPop(scratch_heap_);
      if (cur.d > scratch_dist_[cur.idx] + 1e-6f) continue;
      if (cur.d > r_search + 1e-5f) break;
      if (label_[cur.idx] == TERRAIN_TUNNEL && tunnel_comp_id_[cur.idx] >= 0) {
        target_comp = tunnel_comp_id_[cur.idx];
        break;
      }
      const int cc = cur.idx % width_;
      const int cr = cur.idx / width_;
      for (int k = 0; k < 8; ++k) {
        const int nc = cc + kDc[k];
        const int nr = cr + kDr[k];
        if (nc < 0 || nc >= width_ || nr < 0 || nr >= height_) continue;
        const int32_t nidx = nr * width_ + nc;
        if (!isPassableLabel(static_cast<TerrainLabel>(label_[nidx]))) continue;
        if (k >= 4) {
          const size_t s1 = static_cast<size_t>(cr) * width_ + static_cast<size_t>(nc);
          const size_t s2 = static_cast<size_t>(nr) * width_ + static_cast<size_t>(cc);
          if (!isPassableLabel(static_cast<TerrainLabel>(label_[s1])) ||
              !isPassableLabel(static_cast<TerrainLabel>(label_[s2]))) {
            continue;
          }
        }
        const float nd = cur.d + step_m[k];
        if (nd > r_search + 1e-5f) continue;
        if (scratch_stamp_[nidx] != stamp || nd + 1e-6f < scratch_dist_[nidx]) {
          scratch_stamp_[nidx] = stamp;
          scratch_dist_[nidx] = nd;
          minHeapPush(scratch_heap_, nd, nidx);
        }
      }
    }
  }

  // Fallback only if seed itself was on a non-passable wall cell or out-of-grid
  if (target_comp < 0) {
    const int rad = std::max(0, static_cast<int>(std::ceil(r_search / resolution_)));
    const float r2_max = r_search * r_search;
    float best_d2 = std::numeric_limits<float>::infinity();
    for (int dr = -rad; dr <= rad; ++dr) {
      const int nr = r0 + dr;
      if (nr < 0 || nr >= height_) continue;
      const float wy = origin_y_ + (static_cast<float>(nr) + 0.5f) * resolution_;
      const float dy = wy - seed_y;
      for (int dc = -rad; dc <= rad; ++dc) {
        const int nc = c0 + dc;
        if (nc < 0 || nc >= width_) continue;
        const size_t idx = static_cast<size_t>(nr) * width_ + static_cast<size_t>(nc);
        if (label_[idx] != TERRAIN_TUNNEL || tunnel_comp_id_[idx] < 0) continue;
        const float wx = origin_x_ + (static_cast<float>(nc) + 0.5f) * resolution_;
        const float dx = wx - seed_x;
        const float d2 = dx * dx + dy * dy;
        if (d2 <= r2_max + 1e-6f && d2 < best_d2) {
          best_d2 = d2;
          target_comp = tunnel_comp_id_[idx];
        }
      }
    }
  }
  if (target_comp < 0 || static_cast<size_t>(target_comp) >= tunnel_comp_cells_.size()) {
    return false;
  }

  // 2. Geodesically dilate ONLY this component through passable cells belonging to this component's
  //    geodesic Voronoi cell (never bleeds across dividing walls or into adjacent parallel tunnel mouths!).
  const auto& comp_cells = tunnel_comp_cells_[static_cast<size_t>(target_comp)];
  const size_t n = static_cast<size_t>(width_) * static_cast<size_t>(height_);
  const uint32_t stamp = nextScratchStamp();
  if (scratch_dist_.size() != n) scratch_dist_.resize(n);
  scratch_heap_.clear();

  for (int32_t idx : comp_cells) {
    scratch_stamp_[idx] = stamp;
    scratch_dist_[idx] = 0.0f;
    minHeapPush(scratch_heap_, 0.0f, idx);
  }

  static constexpr int kDc[8] = {1, -1, 0, 0, 1, 1, -1, -1};
  static constexpr int kDr[8] = {0, 0, 1, -1, 1, -1, 1, -1};
  const float step_m[8] = {resolution_, resolution_, resolution_, resolution_,
                           resolution_ * 1.41421356f, resolution_ * 1.41421356f,
                           resolution_ * 1.41421356f, resolution_ * 1.41421356f};

  out_points.reserve(comp_cells.size() * 4);
  while (!scratch_heap_.empty()) {
    const GeoHeapNode cur = minHeapPop(scratch_heap_);
    if (cur.d > scratch_dist_[cur.idx] + 1e-6f) continue;

    const int cc = cur.idx % width_;
    const int cr = cur.idx / width_;
    out_points.emplace_back(origin_x_ + (static_cast<float>(cc) + 0.5f) * resolution_,
                            origin_y_ + (static_cast<float>(cr) + 0.5f) * resolution_);

    if (cur.d >= eff_dilate) continue;
    for (int k = 0; k < 8; ++k) {
      const int nc = cc + kDc[k];
      const int nr = cr + kDr[k];
      if (nc < 0 || nc >= width_ || nr < 0 || nr >= height_) continue;
      const int32_t nidx = nr * width_ + nc;
      if (!isPassableLabel(static_cast<TerrainLabel>(label_[nidx]))) continue;
      // Never enter another tunnel component or cells geodesically closer to another parallel tunnel!
      const int32_t ncomp = tunnel_comp_id_[nidx];
      if (ncomp >= 0 && ncomp != target_comp) continue;
      if (k >= 4) {
        const size_t s1 = static_cast<size_t>(cr) * width_ + static_cast<size_t>(nc);
        const size_t s2 = static_cast<size_t>(nr) * width_ + static_cast<size_t>(cc);
        if (!isPassableLabel(static_cast<TerrainLabel>(label_[s1])) ||
            !isPassableLabel(static_cast<TerrainLabel>(label_[s2]))) {
          continue;
        }
      }
      const float nd = cur.d + step_m[k];
      if (nd > eff_dilate + 1e-5f) continue;
      if (scratch_stamp_[nidx] != stamp || nd + 1e-6f < scratch_dist_[nidx]) {
        scratch_stamp_[nidx] = stamp;
        scratch_dist_[nidx] = nd;
        minHeapPush(scratch_heap_, nd, nidx);
      }
    }
  }
  return !out_points.empty();
}

bool TerrainGrid::collectAllTunnelPoints(float dilate_margin_m,
                                         std::vector<Eigen::Vector2f>& out_points) const {
  out_points.clear();
  if (empty()) return false;
  const float eff_dilate = (std::isfinite(dilate_margin_m) && dilate_margin_m > 0.0f) ? dilate_margin_m : 0.0f;
  ensureGeodesicCaches(eff_dilate, 0.0f);
  if (!has_tunnel_cells_ || tunnel_geo_dist_.empty()) return false;

  for (int r = 0; r < height_; ++r) {
    const float wy = origin_y_ + (static_cast<float>(r) + 0.5f) * resolution_;
    const size_t row_off = static_cast<size_t>(r) * width_;
    for (int c = 0; c < width_; ++c) {
      const size_t idx = row_off + static_cast<size_t>(c);
      if (tunnel_geo_dist_[idx] <= eff_dilate + 1e-5f) {
        out_points.emplace_back(origin_x_ + (static_cast<float>(c) + 0.5f) * resolution_, wy);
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

  const float eff_margin = (std::isfinite(extra_margin_m) && extra_margin_m > 0.0f) ? extra_margin_m : 0.0f;
  ensureGeodesicCaches(eff_margin + 0.05f, 0.0f);

  int sc = 0, sr = 0;
  worldToCell(from_x, from_y, sc, sr);
  sc = std::clamp(sc, 0, width_ - 1);
  sr = std::clamp(sr, 0, height_ - 1);

  const float max_r = std::max(0.5f, std::isfinite(max_search_radius_m) ? max_search_radius_m : 0.5f);
  const float max_r2 = max_r * max_r;
  const float avoid_r2 =
      (avoid_xy && avoid_xy->allFinite() && std::isfinite(avoid_radius_m) && avoid_radius_m > 0.0f)
          ? (avoid_radius_m * avoid_radius_m)
          : 0.0f;

  auto isTraversable = [this](int c, int r) -> bool {
    return isPassableLabel(static_cast<TerrainLabel>(label_[static_cast<size_t>(r) * width_ + static_cast<size_t>(c)]));
  };
  auto isSafeOutside = [&](int c, int r, float wx, float wy) -> bool {
    if (!isTraversable(c, r)) return false;
    if (!bodyCompletelyOutsideTunnel(wx, wy, eff_margin)) return false;
    if (avoid_xy && avoid_r2 > 0.0f) {
      const float adx = wx - avoid_xy->x();
      const float ady = wy - avoid_xy->y();
      if (adx * adx + ady * ady < avoid_r2) return false;
    }
    if (extra_accept && !extra_accept(wx, wy)) return false;
    return true;
  };

  // Reuse generation-stamped scratch buffers & flat BFS queue (zero per-call heap allocations).
  const uint32_t stamp = nextScratchStamp();
  scratch_queue_.clear();
  const int32_t start_idx = sr * width_ + sc;
  scratch_stamp_[start_idx] = stamp;
  scratch_queue_.push_back(start_idx);

  static constexpr int kDc[4] = {1, -1, 0, 0};
  static constexpr int kDr[4] = {0, 0, 1, -1};

  size_t head = 0;
  while (head < scratch_queue_.size()) {
    const int32_t cur = scratch_queue_[head++];
    const int cc = cur % width_;
    const int cr = cur / width_;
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
      const int32_t nidx = nr * width_ + nc;
      if (scratch_stamp_[nidx] == stamp) continue;
      const float nwx = origin_x_ + (static_cast<float>(nc) + 0.5f) * resolution_;
      const float nwy = origin_y_ + (static_cast<float>(nr) + 0.5f) * resolution_;
      const float dx = nwx - from_x;
      const float dy = nwy - from_y;
      if (dx * dx + dy * dy > max_r2) continue;
      // Allow escaping up to 0.25m out of a wall edge when start pose drifted onto an obstacle cell,
      // otherwise strictly follow passable terrain so we never pick a point behind a wall!
      if (!isTraversable(nc, nr) && (cur_traversable || (dx * dx + dy * dy) > 0.25f * 0.25f)) continue;
      scratch_stamp_[nidx] = stamp;
      scratch_queue_.push_back(nidx);
    }
  }
  return false;
}

bool TerrainGrid::inSlopeRegion(float x, float y, float margin_m) const {
  if (empty() || !std::isfinite(x) || !std::isfinite(y)) return false;
  const float eff_margin = (std::isfinite(margin_m) && margin_m > 0.0f) ? margin_m : 0.0f;
  ensureGeodesicCaches(0.0f, eff_margin);
  if (!has_slope_cells_) return false;

  int c = 0, r = 0;
  if (!worldToCell(x, y, c, r)) return false;
  const size_t idx = static_cast<size_t>(r) * width_ + static_cast<size_t>(c);
  if (label_[idx] == TERRAIN_SLOPE) return true;
  if (eff_margin <= 0.0f || slope_geo_dist_.empty()) return false;
  return slope_geo_dist_[idx] <= eff_margin + 1e-5f;
}

bool TerrainGrid::nearestSlopeAxis(float x, float y, float margin_m, float& axis_out) const {
  if (empty() || !std::isfinite(x) || !std::isfinite(y)) return false;
  const float eff_margin = (std::isfinite(margin_m) && margin_m > 0.0f) ? margin_m : 0.0f;
  ensureGeodesicCaches(0.0f, eff_margin);
  if (!has_slope_cells_) return false;

  int c = 0, r = 0;
  if (!worldToCell(x, y, c, r)) return false;
  const size_t idx = static_cast<size_t>(r) * width_ + static_cast<size_t>(c);
  if (label_[idx] == TERRAIN_SLOPE) {
    axis_out = std::isfinite(dir_rad_[idx]) ? dir_rad_[idx] : 0.0f;
    return true;
  }
  if (eff_margin <= 0.0f || slope_geo_dist_.empty()) return false;
  if (slope_geo_dist_[idx] <= eff_margin + 1e-5f) {
    axis_out = std::isfinite(slope_axis_rad_[idx]) ? slope_axis_rad_[idx] : 0.0f;
    return true;
  }
  return false;
}

}  // namespace sentry_nav_core
