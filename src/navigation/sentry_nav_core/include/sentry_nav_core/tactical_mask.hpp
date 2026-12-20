#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace sentry_nav_core {

/// 64-bit bitmask multi-layer timed soft-zone manager (adapted from tdt-nav-kit Mask + setMaskMapTimed,
/// generalized to auto-extend beyond 64 layers and mapped to soft traversal costs for never-abort planning).
class TacticalBitMask {
 public:
  void configure(int width, int height, float resolution, float origin_x, float origin_y) {
    width_ = std::max(0, width);
    height_ = std::max(0, height);
    res_ = std::max(0.02f, resolution);
    origin_x_ = origin_x;
    origin_y_ = origin_y;
    num_words_ = 1;
    data_.assign(static_cast<size_t>(width_) * height_ * num_words_, 0ULL);
    layers_.clear();
    active_count_ = 0;
  }

  void clearAll() {
    std::fill(data_.begin(), data_.end(), 0ULL);
    for (auto& l : layers_) {
      l.active = false;
      l.soft_cost = 0.0f;
      l.expires_s = -1.0;
    }
    active_count_ = 0;
  }

  bool clearLayer(const std::string& name) {
    const int idx = findLayer(name);
    if (idx < 0) return false;
    clearLayerByIndex(idx);
    return true;
  }

  /// Expire all timed layers whose expires_s <= now_s (O(N) only when a layer actually expires).
  int expireLayers(double now_s) {
    if (active_count_ == 0) return 0;
    int expired = 0;
    for (int i = 0; i < static_cast<int>(layers_.size()); ++i) {
      if (layers_[i].active && layers_[i].expires_s >= 0.0 && now_s >= layers_[i].expires_s) {
        clearLayerByIndex(i);
        ++expired;
      }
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
    if (width_ <= 0 || height_ <= 0 || !center_world.allFinite() || radius_m <= 0.0f) return false;
    const int layer_idx = acquireLayer(name, now_s, ttl_s, soft_cost);
    const size_t word_idx = static_cast<size_t>(layer_idx / 64);
    const uint64_t bit = 1ULL << (layer_idx % 64);

    // Clear previous bits of this layer first
    clearLayerBits(layer_idx);

    const float r2 = radius_m * radius_m;
    const int c0 = std::clamp(static_cast<int>(std::floor((center_world.x() - radius_m - origin_x_) / res_)), 0, width_ - 1);
    const int c1 = std::clamp(static_cast<int>(std::ceil((center_world.x() + radius_m - origin_x_) / res_)), 0, width_ - 1);
    const int r0 = std::clamp(static_cast<int>(std::floor((center_world.y() - radius_m - origin_y_) / res_)), 0, height_ - 1);
    const int r1 = std::clamp(static_cast<int>(std::ceil((center_world.y() + radius_m - origin_y_) / res_)), 0, height_ - 1);

    for (int r = r0; r <= r1; ++r) {
      const float wy = origin_y_ + (static_cast<float>(r) + 0.5f) * res_;
      const float dy = wy - center_world.y();
      const size_t row_off = static_cast<size_t>(r) * width_;
      for (int c = c0; c <= c1; ++c) {
        const float wx = origin_x_ + (static_cast<float>(c) + 0.5f) * res_;
        const float dx = wx - center_world.x();
        if (dx * dx + dy * dy <= r2) {
          data_[(row_off + static_cast<size_t>(c)) * num_words_ + word_idx] |= bit;
        }
      }
    }
    return true;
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
    const int layer_idx = acquireLayer(name, now_s, ttl_s, soft_cost);
    const size_t word_idx = static_cast<size_t>(layer_idx / 64);
    const uint64_t bit = 1ULL << (layer_idx % 64);
    clearLayerBits(layer_idx);

    const int r0 = std::clamp(static_cast<int>(std::floor((miny - origin_y_) / res_)), 0, height_ - 1);
    const int r1 = std::clamp(static_cast<int>(std::ceil((maxy - origin_y_) / res_)), 0, height_ - 1);
    const int c0 = std::clamp(static_cast<int>(std::floor((minx - origin_x_) / res_)), 0, width_ - 1);
    const int c1 = std::clamp(static_cast<int>(std::ceil((maxx - origin_x_) / res_)), 0, width_ - 1);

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
      const size_t row_off = static_cast<size_t>(r) * width_;
      for (size_t k = 0; k + 1 < nodes.size(); k += 2) {
        const int lc = std::max(c0, static_cast<int>(std::floor((nodes[k] - origin_x_) / res_)));
        const int rc = std::min(c1, static_cast<int>(std::ceil((nodes[k + 1] - origin_x_) / res_)));
        for (int c = lc; c <= rc; ++c) {
          const float wx = origin_x_ + (static_cast<float>(c) + 0.5f) * res_;
          if (wx >= nodes[k] && wx <= nodes[k + 1]) {
            data_[(row_off + static_cast<size_t>(c)) * num_words_ + word_idx] |= bit;
          }
        }
      }
    }
    return true;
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
    const int layer_idx = acquireLayer(name, now_s, ttl_s, soft_cost);
    const size_t word_idx = static_cast<size_t>(layer_idx / 64);
    const uint64_t bit = 1ULL << (layer_idx % 64);
    clearLayerBits(layer_idx);

    const float r_eff = std::max(0.0f, point_radius_m);
    const float r2 = r_eff * r_eff;
    bool stamped_any = false;
    for (const auto& p : points_world) {
      if (!p.allFinite()) continue;
      if (r_eff <= 1e-4f) {
        const int c = static_cast<int>(std::floor((p.x() - origin_x_) / res_));
        const int r = static_cast<int>(std::floor((p.y() - origin_y_) / res_));
        if (c >= 0 && c < width_ && r >= 0 && r < height_) {
          data_[(static_cast<size_t>(r) * width_ + static_cast<size_t>(c)) * num_words_ + word_idx] |= bit;
          stamped_any = true;
        }
        continue;
      }
      const int c0 = std::clamp(static_cast<int>(std::floor((p.x() - r_eff - origin_x_) / res_)), 0, width_ - 1);
      const int c1 = std::clamp(static_cast<int>(std::ceil((p.x() + r_eff - origin_x_) / res_)), 0, width_ - 1);
      const int r0 = std::clamp(static_cast<int>(std::floor((p.y() - r_eff - origin_y_) / res_)), 0, height_ - 1);
      const int r1 = std::clamp(static_cast<int>(std::ceil((p.y() + r_eff - origin_y_) / res_)), 0, height_ - 1);
      for (int r = r0; r <= r1; ++r) {
        const float wy = origin_y_ + (static_cast<float>(r) + 0.5f) * res_;
        const float dy = wy - p.y();
        const size_t row_off = static_cast<size_t>(r) * width_;
        for (int c = c0; c <= c1; ++c) {
          const float wx = origin_x_ + (static_cast<float>(c) + 0.5f) * res_;
          const float dx = wx - p.x();
          if (dx * dx + dy * dy <= r2 + 1e-6f) {
            data_[(row_off + static_cast<size_t>(c)) * num_words_ + word_idx] |= bit;
            stamped_any = true;
          }
        }
      }
    }
    if (!stamped_any) {
      clearLayerByIndex(layer_idx);
      return false;
    }
    return true;
  }

  /// Fast-path O(1) query: returns 0.0 immediately when no tactical layers are active or no bit is set.
  inline float cellSoftCost(int col, int row) const {
    if (active_count_ == 0 || col < 0 || col >= width_ || row < 0 || row >= height_) return 0.0f;
    const size_t base = (static_cast<size_t>(row) * width_ + static_cast<size_t>(col)) * num_words_;
    float total = 0.0f;
    for (size_t w = 0; w < num_words_; ++w) {
      uint64_t bits = data_[base + w];
      while (bits != 0ULL) {
        const int b = __builtin_ctzll(bits);
        const size_t idx = w * 64 + static_cast<size_t>(b);
        if (idx < layers_.size() && layers_[idx].active) {
          total += layers_[idx].soft_cost;
        }
        bits &= (bits - 1ULL);
      }
    }
    return total;
  }

  inline bool isMasked(int col, int row) const {
    if (active_count_ == 0 || col < 0 || col >= width_ || row < 0 || row >= height_) return false;
    const size_t base = (static_cast<size_t>(row) * width_ + static_cast<size_t>(col)) * num_words_;
    for (size_t w = 0; w < num_words_; ++w) {
      if (data_[base + w] != 0ULL) return true;
    }
    return false;
  }

  size_t activeLayerCount() const { return active_count_; }
  size_t capacity() const { return num_words_ * 64; }

 private:
  struct LayerMeta {
    std::string name;
    double updated_s = 0.0;
    double expires_s = -1.0;  // < 0 means persistent
    float soft_cost = 0.0f;
    bool active = false;
  };

  int findLayer(const std::string& name) const {
    for (int i = 0; i < static_cast<int>(layers_.size()); ++i) {
      if (layers_[i].name == name) return i;
    }
    return -1;
  }

  int acquireLayer(const std::string& name, double now_s, double ttl_s, float soft_cost) {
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
      layers_.push_back(LayerMeta{name, now_s, -1.0, 0.0f, false});
    }
    if (!layers_[idx].active) {
      ++active_count_;
    }
    layers_[idx].active = true;
    layers_[idx].updated_s = now_s;
    layers_[idx].expires_s = (ttl_s > 0.0) ? (now_s + ttl_s) : -1.0;
    layers_[idx].soft_cost = std::max(0.0f, soft_cost);
    return idx;
  }

  void clearLayerBits(int layer_idx) {
    const size_t word_idx = static_cast<size_t>(layer_idx / 64);
    const uint64_t clear_mask = ~(1ULL << (layer_idx % 64));
    for (size_t offset = word_idx; offset < data_.size(); offset += num_words_) {
      data_[offset] &= clear_mask;
    }
  }

  void clearLayerByIndex(int layer_idx) {
    clearLayerBits(layer_idx);
    if (layers_[layer_idx].active) {
      layers_[layer_idx].active = false;
      layers_[layer_idx].soft_cost = 0.0f;
      layers_[layer_idx].expires_s = -1.0;
      if (active_count_ > 0) --active_count_;
    }
  }

  void extendWords() {
    const size_t cells = static_cast<size_t>(width_) * height_;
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
  std::vector<LayerMeta> layers_;
  size_t active_count_ = 0;
};

}  // namespace sentry_nav_core
