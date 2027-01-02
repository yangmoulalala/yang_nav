#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace sentry_nav_core {

/// 64-bit bitmask multi-layer timed soft-zone manager (adapted from tdt-nav-kit Mask + setMaskMapTimed,
/// generalized to auto-extend beyond 64 layers, accelerated with per-layer dirty bboxes + union bbox +
/// contiguous cached_cost_ for O(1) A* queries, and protected against clock rewinds).
class TacticalBitMask {
 public:
  void configure(int width, int height, float resolution, float origin_x, float origin_y) {
    width_ = std::max(0, width);
    height_ = std::max(0, height);
    res_ = (std::isfinite(resolution) && resolution >= 0.02f) ? resolution : 0.05f;
    origin_x_ = std::isfinite(origin_x) ? origin_x : 0.0f;
    origin_y_ = std::isfinite(origin_y) ? origin_y : 0.0f;
    num_words_ = 1;
    const size_t cells = static_cast<size_t>(width_) * static_cast<size_t>(height_);
    data_.assign(cells * num_words_, 0ULL);
    cached_cost_.assign(cells, 0.0f);
    layers_.clear();
    active_count_ = 0;
    union_bbox_.reset();
    ++version_;
  }

  void clearAll() {
    if (active_count_ == 0 && union_bbox_.empty()) return;
    if (!union_bbox_.empty() && width_ > 0 && height_ > 0) {
      const int r0 = std::clamp(union_bbox_.r0, 0, height_ - 1);
      const int r1 = std::clamp(union_bbox_.r1, 0, height_ - 1);
      const int c0 = std::clamp(union_bbox_.c0, 0, width_ - 1);
      const int c1 = std::clamp(union_bbox_.c1, 0, width_ - 1);
      for (int r = r0; r <= r1; ++r) {
        const size_t row_off = static_cast<size_t>(r) * static_cast<size_t>(width_);
        for (int c = c0; c <= c1; ++c) {
          const size_t idx = row_off + static_cast<size_t>(c);
          cached_cost_[idx] = 0.0f;
          const size_t base = idx * num_words_;
          for (size_t w = 0; w < num_words_; ++w) {
            data_[base + w] = 0ULL;
          }
        }
      }
    } else {
      std::fill(data_.begin(), data_.end(), 0ULL);
      std::fill(cached_cost_.begin(), cached_cost_.end(), 0.0f);
    }
    for (auto& l : layers_) {
      l.active = false;
      l.soft_cost = 0.0f;
      l.expires_s = -1.0;
      l.bbox.reset();
    }
    active_count_ = 0;
    union_bbox_.reset();
    ++version_;
  }

  bool clearLayer(const std::string& name) {
    const int idx = findLayer(name);
    if (idx < 0) return false;
    if (!layers_[idx].active && layers_[idx].bbox.empty()) return true;
    const GridBBox dirty = clearLayerBits(idx);
    if (layers_[idx].active) {
      layers_[idx].active = false;
      layers_[idx].soft_cost = 0.0f;
      layers_[idx].expires_s = -1.0;
      if (active_count_ > 0) --active_count_;
    }
    recomputeCachedCostBox(dirty);
    rebuildUnionBBox();
    ++version_;
    return true;
  }

  /// Re-base timed layers when simulation/bag clock rewinds so bans never stretch by rewind delta
  /// while preserving persistent (expires_s < 0) layers untouched.
  void handleClockRewind(double now_s) {
    if (!std::isfinite(now_s) || active_count_ == 0) return;
    for (auto& l : layers_) {
      if (!l.active || l.expires_s < 0.0) continue;
      if (l.updated_s > now_s) {
        const double remaining_ttl = std::clamp(l.expires_s - l.updated_s, 0.0, 60.0);
        l.updated_s = now_s;
        l.expires_s = now_s + remaining_ttl;
      }
    }
  }

  /// Expire all timed layers whose expires_s <= now_s (batched single-pass bbox recomputation).
  int expireLayers(double now_s) {
    if (active_count_ == 0 || !std::isfinite(now_s)) return 0;
    int expired = 0;
    GridBBox dirty;
    for (int i = 0; i < static_cast<int>(layers_.size()); ++i) {
      if (layers_[i].active && layers_[i].expires_s >= 0.0 && now_s >= layers_[i].expires_s) {
        dirty.merge(clearLayerBits(i));
        layers_[i].active = false;
        layers_[i].soft_cost = 0.0f;
        layers_[i].expires_s = -1.0;
        if (active_count_ > 0) --active_count_;
        ++expired;
      }
    }
    if (expired > 0) {
      recomputeCachedCostBox(dirty);
      rebuildUnionBBox();
      ++version_;
    }
    return expired;
  }

  /// Add or update a circular soft tactical zone (e.g. enemy fire zone / hit avoidance / ally reservation).
  /// ttl_s <= 0 means persistent until explicitly cleared.
  bool setCircleLayer(const std::string& name,
                      const Eigen::Vector2f& center_world,
                      float radius_m,
                      double now_s,
                      double ttl_s = 3.0,
                      float soft_cost = 40.0f) {
    if (width_ <= 0 || height_ <= 0 || !center_world.allFinite() ||
        !std::isfinite(radius_m) || radius_m <= 0.0f) {
      return false;
    }
    bool was_active = false;
    const int layer_idx = acquireLayer(name, now_s, ttl_s, soft_cost, was_active);
    const size_t word_idx = static_cast<size_t>(layer_idx / 64);
    const uint64_t bit = 1ULL << (layer_idx % 64);

    // Clear previous bits ONLY if this layer had an active bbox
    const GridBBox old_bbox = clearLayerBits(layer_idx);
    GridBBox new_bbox;
    bool stamped_any = false;

    const float raw_c0_f = std::floor((center_world.x() - radius_m - origin_x_) / res_);
    const float raw_c1_f = std::ceil((center_world.x() + radius_m - origin_x_) / res_);
    const float raw_r0_f = std::floor((center_world.y() - radius_m - origin_y_) / res_);
    const float raw_r1_f = std::ceil((center_world.y() + radius_m - origin_y_) / res_);
    if (std::isfinite(raw_c0_f) && std::isfinite(raw_c1_f) &&
        std::isfinite(raw_r0_f) && std::isfinite(raw_r1_f) &&
        raw_c1_f >= 0.0f && raw_c0_f <= static_cast<float>(width_ - 1) &&
        raw_r1_f >= 0.0f && raw_r0_f <= static_cast<float>(height_ - 1)) {
      const float r2 = radius_m * radius_m;
      const int c0 = static_cast<int>(std::clamp(raw_c0_f, 0.0f, static_cast<float>(width_ - 1)));
      const int c1 = static_cast<int>(std::clamp(raw_c1_f, 0.0f, static_cast<float>(width_ - 1)));
      const int r0 = static_cast<int>(std::clamp(raw_r0_f, 0.0f, static_cast<float>(height_ - 1)));
      const int r1 = static_cast<int>(std::clamp(raw_r1_f, 0.0f, static_cast<float>(height_ - 1)));

      for (int r = r0; r <= r1; ++r) {
        const float wy = origin_y_ + (static_cast<float>(r) + 0.5f) * res_;
        const float dy = wy - center_world.y();
        const size_t row_off = static_cast<size_t>(r) * static_cast<size_t>(width_);
        for (int c = c0; c <= c1; ++c) {
          const float wx = origin_x_ + (static_cast<float>(c) + 0.5f) * res_;
          const float dx = wx - center_world.x();
          if (dx * dx + dy * dy <= r2) {
            data_[(row_off + static_cast<size_t>(c)) * num_words_ + word_idx] |= bit;
            new_bbox.includeCell(c, r);
            stamped_any = true;
          }
        }
      }
    }

    return finalizeLayerStamp(layer_idx, was_active, old_bbox, new_bbox, stamped_any);
  }

  /// Add or update a polygon soft tactical zone (pure C++ scanline rasterization, zero OpenCV dependency).
  bool setPolygonLayer(const std::string& name,
                       const std::vector<Eigen::Vector2f>& poly_world,
                       double now_s,
                       double ttl_s = 0.0,
                       float soft_cost = 40.0f) {
    if (width_ <= 0 || height_ <= 0 || poly_world.size() < 3) return false;
    float minx = 1e9f, maxx = -1e9f, miny = 1e9f, maxy = -1e9f;
    for (const auto& p : poly_world) {
      if (!p.allFinite()) return false;
      minx = std::min(minx, p.x());
      maxx = std::max(maxx, p.x());
      miny = std::min(miny, p.y());
      maxy = std::max(maxy, p.y());
    }
    bool was_active = false;
    const int layer_idx = acquireLayer(name, now_s, ttl_s, soft_cost, was_active);
    const size_t word_idx = static_cast<size_t>(layer_idx / 64);
    const uint64_t bit = 1ULL << (layer_idx % 64);
    const GridBBox old_bbox = clearLayerBits(layer_idx);
    GridBBox new_bbox;
    bool stamped_any = false;

    const float raw_r0_f = std::floor((miny - origin_y_) / res_);
    const float raw_r1_f = std::ceil((maxy - origin_y_) / res_);
    const float raw_c0_f = std::floor((minx - origin_x_) / res_);
    const float raw_c1_f = std::ceil((maxx - origin_x_) / res_);
    if (std::isfinite(raw_r0_f) && std::isfinite(raw_r1_f) &&
        std::isfinite(raw_c0_f) && std::isfinite(raw_c1_f) &&
        raw_r1_f >= 0.0f && raw_r0_f <= static_cast<float>(height_ - 1) &&
        raw_c1_f >= 0.0f && raw_c0_f <= static_cast<float>(width_ - 1)) {
      const int r0 = static_cast<int>(std::clamp(raw_r0_f, 0.0f, static_cast<float>(height_ - 1)));
      const int r1 = static_cast<int>(std::clamp(raw_r1_f, 0.0f, static_cast<float>(height_ - 1)));
      const int c0 = static_cast<int>(std::clamp(raw_c0_f, 0.0f, static_cast<float>(width_ - 1)));
      const int c1 = static_cast<int>(std::clamp(raw_c1_f, 0.0f, static_cast<float>(width_ - 1)));

      std::vector<float> nodes;
      nodes.reserve(poly_world.size());
      const size_t n = poly_world.size();

      for (int r = r0; r <= r1; ++r) {
        const float wy = origin_y_ + (static_cast<float>(r) + 0.5f) * res_;
        nodes.clear();
        for (size_t i = 0, j = n - 1; i < n; j = i++) {
          const float yi = poly_world[i].y();
          const float yj = poly_world[j].y();
          if ((yi < wy && yj >= wy) || (yj < wy && yi >= wy)) {
            const float xi = poly_world[i].x();
            const float xj = poly_world[j].x();
            nodes.push_back(xi + (wy - yi) / (yj - yi) * (xj - xi));
          }
        }
        if (nodes.size() < 2) continue;
        std::sort(nodes.begin(), nodes.end());
        const size_t row_off = static_cast<size_t>(r) * static_cast<size_t>(width_);
        for (size_t k = 0; k + 1 < nodes.size(); k += 2) {
          const float raw_lc = std::floor((nodes[k] - origin_x_) / res_);
          const float raw_rc = std::ceil((nodes[k + 1] - origin_x_) / res_);
          if (!std::isfinite(raw_lc) || !std::isfinite(raw_rc) ||
              raw_rc < static_cast<float>(c0) || raw_lc > static_cast<float>(c1)) {
            continue;
          }
          const int lc = static_cast<int>(std::clamp(raw_lc, static_cast<float>(c0), static_cast<float>(c1)));
          const int rc = static_cast<int>(std::clamp(raw_rc, static_cast<float>(c0), static_cast<float>(c1)));
          for (int c = lc; c <= rc; ++c) {
            const float wx = origin_x_ + (static_cast<float>(c) + 0.5f) * res_;
            if (wx >= nodes[k] && wx <= nodes[k + 1]) {
              data_[(row_off + static_cast<size_t>(c)) * num_words_ + word_idx] |= bit;
              new_bbox.includeCell(c, r);
              stamped_any = true;
            }
          }
        }
      }
    }

    return finalizeLayerStamp(layer_idx, was_active, old_bbox, new_bbox, stamped_any);
  }

  /// Add or update a soft tactical zone from an arbitrary set of world-space points (e.g. a single failed tunnel
  /// connected component). Each point stamps cells within point_radius_m (or its single cell when radius <= 0).
  bool setWorldPointsLayer(const std::string& name,
                           const std::vector<Eigen::Vector2f>& points_world,
                           float point_radius_m,
                           double now_s,
                           double ttl_s = 30.0,
                           float soft_cost = 60.0f) {
    if (width_ <= 0 || height_ <= 0 || points_world.empty()) return false;
    bool was_active = false;
    const int layer_idx = acquireLayer(name, now_s, ttl_s, soft_cost, was_active);
    const size_t word_idx = static_cast<size_t>(layer_idx / 64);
    const uint64_t bit = 1ULL << (layer_idx % 64);
    const GridBBox old_bbox = clearLayerBits(layer_idx);
    GridBBox new_bbox;

    const float r_eff = (std::isfinite(point_radius_m) && point_radius_m > 0.0f) ? point_radius_m : 0.0f;
    const float r2 = r_eff * r_eff;
    bool stamped_any = false;
    for (const auto& p : points_world) {
      if (!p.allFinite()) continue;
      if (r_eff <= 1e-4f) {
        const float cf = std::floor((p.x() - origin_x_) / res_);
        const float rf = std::floor((p.y() - origin_y_) / res_);
        if (std::isfinite(cf) && std::isfinite(rf) &&
            cf >= 0.0f && cf < static_cast<float>(width_) &&
            rf >= 0.0f && rf < static_cast<float>(height_)) {
          const int c = static_cast<int>(cf);
          const int r = static_cast<int>(rf);
          data_[(static_cast<size_t>(r) * static_cast<size_t>(width_) + static_cast<size_t>(c)) * num_words_ +
                word_idx] |= bit;
          new_bbox.includeCell(c, r);
          stamped_any = true;
        }
        continue;
      }
      const float raw_c0_f = std::floor((p.x() - r_eff - origin_x_) / res_);
      const float raw_c1_f = std::ceil((p.x() + r_eff - origin_x_) / res_);
      const float raw_r0_f = std::floor((p.y() - r_eff - origin_y_) / res_);
      const float raw_r1_f = std::ceil((p.y() + r_eff - origin_y_) / res_);
      if (!std::isfinite(raw_c0_f) || !std::isfinite(raw_c1_f) ||
          !std::isfinite(raw_r0_f) || !std::isfinite(raw_r1_f) ||
          raw_c1_f < 0.0f || raw_c0_f > static_cast<float>(width_ - 1) ||
          raw_r1_f < 0.0f || raw_r0_f > static_cast<float>(height_ - 1)) {
        continue;
      }
      const int c0 = static_cast<int>(std::clamp(raw_c0_f, 0.0f, static_cast<float>(width_ - 1)));
      const int c1 = static_cast<int>(std::clamp(raw_c1_f, 0.0f, static_cast<float>(width_ - 1)));
      const int r0 = static_cast<int>(std::clamp(raw_r0_f, 0.0f, static_cast<float>(height_ - 1)));
      const int r1 = static_cast<int>(std::clamp(raw_r1_f, 0.0f, static_cast<float>(height_ - 1)));
      for (int r = r0; r <= r1; ++r) {
        const float wy = origin_y_ + (static_cast<float>(r) + 0.5f) * res_;
        const float dy = wy - p.y();
        const size_t row_off = static_cast<size_t>(r) * static_cast<size_t>(width_);
        for (int c = c0; c <= c1; ++c) {
          const float wx = origin_x_ + (static_cast<float>(c) + 0.5f) * res_;
          const float dx = wx - p.x();
          if (dx * dx + dy * dy <= r2 + 1e-6f) {
            data_[(row_off + static_cast<size_t>(c)) * num_words_ + word_idx] |= bit;
            new_bbox.includeCell(c, r);
            stamped_any = true;
          }
        }
      }
    }

    return finalizeLayerStamp(layer_idx, was_active, old_bbox, new_bbox, stamped_any);
  }

  /// Fast-path O(1) query: union-bbox reject + single contiguous cached_cost_ float load.
  inline float cellSoftCost(int col, int row) const {
    if (active_count_ == 0 || col < union_bbox_.c0 || col > union_bbox_.c1 ||
        row < union_bbox_.r0 || row > union_bbox_.r1) {
      return 0.0f;
    }
    return cached_cost_[static_cast<size_t>(row) * static_cast<size_t>(width_) + static_cast<size_t>(col)];
  }

  /// Fast-path O(1) query: union-bbox reject + cached_cost_ fast check (bitmask fallback for zero-cost layers).
  inline bool isMasked(int col, int row) const {
    if (active_count_ == 0 || col < union_bbox_.c0 || col > union_bbox_.c1 ||
        row < union_bbox_.r0 || row > union_bbox_.r1) {
      return false;
    }
    const size_t idx = static_cast<size_t>(row) * static_cast<size_t>(width_) + static_cast<size_t>(col);
    if (cached_cost_[idx] > 0.0f) return true;
    const size_t base = idx * num_words_;
    for (size_t w = 0; w < num_words_; ++w) {
      if (data_[base + w] != 0ULL) return true;
    }
    return false;
  }

  uint64_t version() const { return version_; }
  size_t activeLayerCount() const { return active_count_; }
  size_t capacity() const { return num_words_ * 64; }

 private:
  struct GridBBox {
    int c0 = 0;
    int c1 = -1;
    int r0 = 0;
    int r1 = -1;

    bool empty() const { return c0 > c1 || r0 > r1; }
    void reset() {
      c0 = 0;
      c1 = -1;
      r0 = 0;
      r1 = -1;
    }
    inline void includeCell(int c, int r) {
      if (empty()) {
        c0 = c1 = c;
        r0 = r1 = r;
      } else {
        if (c < c0) c0 = c;
        if (c > c1) c1 = c;
        if (r < r0) r0 = r;
        if (r > r1) r1 = r;
      }
    }
    void merge(const GridBBox& o) {
      if (o.empty()) return;
      if (empty()) {
        *this = o;
      } else {
        c0 = std::min(c0, o.c0);
        c1 = std::max(c1, o.c1);
        r0 = std::min(r0, o.r0);
        r1 = std::max(r1, o.r1);
      }
    }
  };

  struct LayerMeta {
    std::string name;
    double updated_s = 0.0;
    double expires_s = -1.0;  // < 0 means persistent
    float soft_cost = 0.0f;
    bool active = false;
    GridBBox bbox;
  };

  int findLayer(const std::string& name) const {
    for (int i = 0; i < static_cast<int>(layers_.size()); ++i) {
      if (layers_[i].name == name) return i;
    }
    return -1;
  }

  int acquireLayer(const std::string& name, double now_s, double ttl_s, float soft_cost, bool& was_active) {
    const double safe_now = std::isfinite(now_s) ? now_s : 0.0;
    const double safe_ttl = (std::isfinite(ttl_s) && ttl_s > 0.0) ? ttl_s : 0.0;
    const float safe_cost = (std::isfinite(soft_cost) && soft_cost > 0.0f) ? soft_cost : 0.0f;

    int idx = findLayer(name);
    if (idx < 0) {
      // Reuse any inactive slot first
      for (int i = 0; i < static_cast<int>(layers_.size()); ++i) {
        if (!layers_[i].active) {
          idx = i;
          layers_[i].name = name;
          break;
        }
      }
    }
    if (idx < 0) {
      if (layers_.size() >= num_words_ * 64) {
        extendWords();
      }
      idx = static_cast<int>(layers_.size());
      layers_.push_back(LayerMeta{name, safe_now, -1.0, 0.0f, false, GridBBox{}});
    }
    was_active = layers_[idx].active;
    if (!was_active) {
      ++active_count_;
    }
    layers_[idx].active = true;
    layers_[idx].updated_s = safe_now;
    layers_[idx].expires_s = (safe_ttl > 0.0) ? (safe_now + safe_ttl) : -1.0;
    layers_[idx].soft_cost = safe_cost;
    return idx;
  }

  GridBBox clearLayerBits(int layer_idx) {
    const GridBBox old_bbox = layers_[layer_idx].bbox;
    layers_[layer_idx].bbox.reset();
    if (old_bbox.empty() || width_ <= 0 || height_ <= 0) {
      return old_bbox;
    }
    const size_t word_idx = static_cast<size_t>(layer_idx / 64);
    const uint64_t clear_mask = ~(1ULL << (layer_idx % 64));
    const int r0 = std::clamp(old_bbox.r0, 0, height_ - 1);
    const int r1 = std::clamp(old_bbox.r1, 0, height_ - 1);
    const int c0 = std::clamp(old_bbox.c0, 0, width_ - 1);
    const int c1 = std::clamp(old_bbox.c1, 0, width_ - 1);
    for (int r = r0; r <= r1; ++r) {
      const size_t row_off = static_cast<size_t>(r) * static_cast<size_t>(width_);
      for (int c = c0; c <= c1; ++c) {
        data_[(row_off + static_cast<size_t>(c)) * num_words_ + word_idx] &= clear_mask;
      }
    }
    return old_bbox;
  }

  bool finalizeLayerStamp(int layer_idx,
                          bool was_active,
                          const GridBBox& old_bbox,
                          const GridBBox& new_bbox,
                          bool stamped_any) {
    if (!stamped_any) {
      if (layers_[layer_idx].active) {
        layers_[layer_idx].active = false;
        layers_[layer_idx].soft_cost = 0.0f;
        layers_[layer_idx].expires_s = -1.0;
        layers_[layer_idx].bbox.reset();
        if (active_count_ > 0) --active_count_;
      }
      if (!old_bbox.empty()) {
        recomputeCachedCostBox(old_bbox);
        rebuildUnionBBox();
        ++version_;
      } else if (was_active) {
        rebuildUnionBBox();
        ++version_;
      }
      return false;
    }

    layers_[layer_idx].bbox = new_bbox;
    GridBBox dirty = old_bbox;
    dirty.merge(new_bbox);
    recomputeCachedCostBox(dirty);
    rebuildUnionBBox();
    ++version_;
    return true;
  }

  void recomputeCachedCostBox(const GridBBox& box) {
    if (box.empty() || width_ <= 0 || height_ <= 0) return;
    const int r0 = std::clamp(box.r0, 0, height_ - 1);
    const int r1 = std::clamp(box.r1, 0, height_ - 1);
    const int c0 = std::clamp(box.c0, 0, width_ - 1);
    const int c1 = std::clamp(box.c1, 0, width_ - 1);

    if (active_count_ == 0) {
      for (int r = r0; r <= r1; ++r) {
        const size_t row_off = static_cast<size_t>(r) * static_cast<size_t>(width_);
        for (int c = c0; c <= c1; ++c) {
          cached_cost_[row_off + static_cast<size_t>(c)] = 0.0f;
        }
      }
      return;
    }

    const size_t n_layers = layers_.size();
    for (int r = r0; r <= r1; ++r) {
      const size_t row_off = static_cast<size_t>(r) * static_cast<size_t>(width_);
      for (int c = c0; c <= c1; ++c) {
        const size_t idx = row_off + static_cast<size_t>(c);
        const size_t base = idx * num_words_;
        float total = 0.0f;
        for (size_t w = 0; w < num_words_; ++w) {
          uint64_t bits = data_[base + w];
          while (bits != 0ULL) {
            const unsigned b = static_cast<unsigned>(std::countr_zero(bits));
            const size_t lidx = w * 64 + static_cast<size_t>(b);
            if (lidx < n_layers && layers_[lidx].active) {
              total += layers_[lidx].soft_cost;
            }
            bits &= (bits - 1ULL);
          }
        }
        cached_cost_[idx] = total;
      }
    }
  }

  void rebuildUnionBBox() {
    union_bbox_.reset();
    if (active_count_ == 0) return;
    for (const auto& l : layers_) {
      if (l.active) {
        union_bbox_.merge(l.bbox);
      }
    }
  }

  void extendWords() {
    const size_t cells = static_cast<size_t>(width_) * static_cast<size_t>(height_);
    const size_t next_words = num_words_ + 1;
    std::vector<uint64_t> extended(cells * next_words, 0ULL);
    for (size_t i = 0; i < cells; ++i) {
      for (size_t w = 0; w < num_words_; ++w) {
        extended[i * next_words + w] = data_[i * num_words_ + w];
      }
    }
    data_.swap(extended);
    num_words_ = next_words;
  }

  int width_ = 0;
  int height_ = 0;
  float res_ = 0.05f;
  float origin_x_ = 0.0f;
  float origin_y_ = 0.0f;
  size_t num_words_ = 1;
  std::vector<uint64_t> data_;
  std::vector<float> cached_cost_;
  std::vector<LayerMeta> layers_;
  size_t active_count_ = 0;
  GridBBox union_bbox_;
  uint64_t version_ = 0;
};

}  // namespace sentry_nav_core
