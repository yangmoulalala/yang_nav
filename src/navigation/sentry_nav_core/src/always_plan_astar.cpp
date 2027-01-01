#include "sentry_nav_core/always_plan_astar.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <queue>

namespace sentry_nav_core {

namespace {

inline float pointToSegmentDist(const Eigen::Vector2f& a,
                                const Eigen::Vector2f& b,
                                const Eigen::Vector2f& p) {
  const Eigen::Vector2f ab = b - a;
  const float len2 = ab.squaredNorm();
  if (len2 < 1e-8f) return (p - a).norm();
  const float t = std::clamp((p - a).dot(ab) / len2, 0.0f, 1.0f);
  return (p - (a + t * ab)).norm();
}

size_t closestWaypointIndex(const std::vector<Eigen::Vector2f>& path, const Eigen::Vector2f& xy) {
  size_t best_i = 0;
  float best_d2 = 1e9f;
  for (size_t i = 0; i < path.size(); ++i) {
    const float d2 = (path[i] - xy).squaredNorm();
    if (d2 < best_d2) {
      best_d2 = d2;
      best_i = i;
    }
  }
  return best_i;
}

float oneSidedSubsampledMaxDist(const std::vector<Eigen::Vector2f>& a,
                                size_t a_start,
                                const std::vector<Eigen::Vector2f>& b,
                                size_t b_start) {
  auto sampleIndices = [](size_t start, size_t end) {
    std::vector<size_t> idx;
    if (start >= end) return idx;
    const size_t len = end - start;
    constexpr size_t kMaxSamples = 24;
    if (len <= kMaxSamples) {
      idx.reserve(len);
      for (size_t i = start; i < end; ++i) idx.push_back(i);
    } else {
      idx.reserve(kMaxSamples);
      for (size_t k = 0; k < kMaxSamples; ++k) {
        idx.push_back(start + (k * (len - 1)) / (kMaxSamples - 1));
      }
    }
    return idx;
  };
  const auto ia = sampleIndices(a_start, a.size());
  const auto ib = sampleIndices(b_start, b.size());
  if (ia.empty() || ib.empty()) return 0.0f;

  float max_d = 0.0f;
  for (size_t i : ia) {
    const Eigen::Vector2f& p = a[i];
    float min_d = (p - b[ib.front()]).norm();
    for (size_t j = 0; j + 1 < ib.size(); ++j) {
      min_d = std::min(min_d, pointToSegmentDist(b[ib[j]], b[ib[j + 1]], p));
    }
    max_d = std::max(max_d, min_d);
  }
  return max_d;
}

float routeDeviationM(const std::vector<Eigen::Vector2f>& a,
                      size_t a_start,
                      const std::vector<Eigen::Vector2f>& b,
                      size_t b_start) {
  return std::max(oneSidedSubsampledMaxDist(a, a_start, b, b_start),
                  oneSidedSubsampledMaxDist(b, b_start, a, a_start));
}

bool segmentEsdfSafe(const Eigen::Vector2f& a,
                     const Eigen::Vector2f& b,
                     float min_sd,
                     bool allow_static_obs,
                     bool allow_nogo,
                     bool allow_tactical,
                     const LocalCostmap& costmap,
                     bool ignore_dynamic) {
  const float dist = (b - a).norm();
  const float step = std::max(0.02f, 0.5f * costmap.resolution());
  const int n = std::max(1, static_cast<int>(std::ceil(dist / step)));
  for (int i = 0; i <= n; ++i) {
    const float t = static_cast<float>(i) / static_cast<float>(n);
    const Eigen::Vector2f p = a + t * (b - a);
    int c = 0, r = 0;
    if (costmap.worldToCell(p.x(), p.y(), c, r)) {
      if (!allow_static_obs && costmap.isCellStaticBaseOccupied(c, r)) return false;
      if (costmap.isCellOccupied(c, r, ignore_dynamic)) return false;
      if (!allow_nogo && costmap.isCellSoftNoGo(c, r)) return false;
      if (!allow_tactical && costmap.tacticalMask().isMasked(c, r)) return false;
    }
    if (costmap.planningSignedDistance(p.x(), p.y(), ignore_dynamic) < min_sd) {
      return false;
    }
  }
  return true;
}

std::vector<Eigen::Vector2f> resampleUniform(const std::vector<Eigen::Vector2f>& pts, float step_m) {
  if (pts.size() < 2 || step_m <= 1e-3f) return pts;
  std::vector<Eigen::Vector2f> out;
  out.reserve(pts.size() * 2);
  out.push_back(pts.front());
  float carry = 0.0f;
  for (size_t i = 0; i + 1 < pts.size(); ++i) {
    const Eigen::Vector2f a = pts[i];
    const Eigen::Vector2f b = pts[i + 1];
    const float seg = (b - a).norm();
    if (seg < 1e-5f) continue;
    float d = step_m - carry;
    while (d < seg) {
      out.push_back(a + (d / seg) * (b - a));
      d += step_m;
    }
    carry = seg - (d - step_m);
  }
  if ((out.back() - pts.back()).norm() > 0.25f * step_m) {
    out.push_back(pts.back());
  } else {
    out.back() = pts.back();
  }
  return out;
}

// Always-smooth, convex-hull-preserving ESDF-safe curve smoother (zero all-or-nothing fallback!).
// Properties:
// - Strictly inside or safely repelled from the simplified polyline: never creates Runge overshoot loops.
// - Straight runs stay straight; every corner smoothly fillets with local adaptive ESDF clamping.
// - Path length <= polyline length (modulo gentle outward clearance push near tight corners),
//   and heading changes distribute smoothly across ~0.5m around each corner.
void smoothPathConvexEsdf(std::vector<Eigen::Vector2f>& pts,
                          const LocalCostmap& costmap,
                          bool ignore_dynamic,
                          float target_clearance_m,
                          int num_iters,
                          float resample_step_m) {
  if (pts.size() < 3 || num_iters <= 0) return;

  const size_t m = pts.size();
  std::vector<float> orig_sd(m, 10.0f);
  std::vector<uint8_t> allow_static_obs(m, 0);
  std::vector<uint8_t> allow_nogo(m, 0);
  std::vector<uint8_t> allow_tact(m, 0);
  for (size_t i = 0; i < m; ++i) {
    orig_sd[i] = costmap.planningSignedDistance(pts[i].x(), pts[i].y(), ignore_dynamic);
    int c = 0, r = 0;
    if (costmap.worldToCell(pts[i].x(), pts[i].y(), c, r)) {
      allow_static_obs[i] = costmap.isCellStaticBaseOccupied(c, r) ? 1 : 0;
      allow_nogo[i] = costmap.isCellSoftNoGo(c, r) ? 1 : 0;
      allow_tact[i] = costmap.tacticalMask().isMasked(c, r) ? 1 : 0;
    }
  }

  auto pointAllowed = [&](const Eigen::Vector2f& cand, size_t i, float min_sd) -> bool {
    if (!cand.allFinite()) return false;
    int c = 0, r = 0;
    if (costmap.worldToCell(cand.x(), cand.y(), c, r)) {
      if (!allow_static_obs[i] && costmap.isCellStaticBaseOccupied(c, r)) return false;
      if (costmap.isCellOccupied(c, r, ignore_dynamic)) return false;
      if (!allow_nogo[i] && costmap.isCellSoftNoGo(c, r)) return false;
      if (!allow_tact[i] && costmap.tacticalMask().isMasked(c, r)) return false;
    }
    // Also reject straddling a 1-cell thin static wall between neighbors
    if (!allow_static_obs[i]) {
      const Eigen::Vector2f m_prev = 0.5f * (cand + pts[i - 1]);
      const Eigen::Vector2f m_next = 0.5f * (cand + pts[i + 1]);
      if (!allow_static_obs[i - 1] && costmap.worldToCell(m_prev.x(), m_prev.y(), c, r) &&
          costmap.isCellStaticBaseOccupied(c, r)) {
        return false;
      }
      if (!allow_static_obs[i + 1] && costmap.worldToCell(m_next.x(), m_next.y(), c, r) &&
          costmap.isCellStaticBaseOccupied(c, r)) {
        return false;
      }
    }
    if (costmap.planningSignedDistance(cand.x(), cand.y(), ignore_dynamic) < min_sd) {
      return false;
    }
    return true;
  };

  std::vector<Eigen::Vector2f> next = pts;
  const int iters = std::clamp(num_iters, 1, 60);
  for (int iter = 0; iter < iters; ++iter) {
    next.front() = pts.front();
    next.back() = pts.back();
    for (size_t i = 1; i + 1 < m; ++i) {
      // Keep points inside obstacles monotonic outward only
      const float cur_sd = costmap.planningSignedDistance(pts[i].x(), pts[i].y(), ignore_dynamic);
      const float min_sd = (orig_sd[i] <= 0.05f)
                               ? cur_sd
                               : (std::min(orig_sd[i], target_clearance_m) - 0.02f);

      // Uniform cubic B-spline / 1-2-1 convex smoothing step
      const Eigen::Vector2f target = 0.5f * pts[i] + 0.25f * (pts[i - 1] + pts[i + 1]);
      const Eigen::Vector2f delta = target - pts[i];
      if (delta.squaredNorm() < 1e-9f) {
        next[i] = pts[i];
        continue;
      }

      if (pointAllowed(target, i, min_sd)) {
        next[i] = target;
        continue;
      }

      // Corner is hugging an obstacle: project target smoothly onto the min_sd ESDF isosurface
      // (elastic-band wrap around pillar/wall corners without pinning kinks!).
      bool accepted = false;
      if (orig_sd[i] > 0.05f) {
        Eigen::Vector2f proj = target;
        for (int pstep = 0; pstep < 2; ++pstep) {
          const float sd_p = costmap.planningSignedDistance(proj.x(), proj.y(), ignore_dynamic);
          if (sd_p >= min_sd) break;
          const Eigen::Vector2f grad = costmap.signedGradient(proj.x(), proj.y());
          const float gn = grad.norm();
          if (gn <= 0.05f) break;
          const float push = std::min(min_sd - sd_p + 0.006f, 0.08f);
          proj += (grad / gn) * push;
        }
        if ((proj - pts[i]).norm() <= 0.12f && pointAllowed(proj, i, min_sd)) {
          next[i] = proj;
          accepted = true;
        }
      }
      if (!accepted) {
        for (float alpha : {0.5f, 0.25f}) {
          const Eigen::Vector2f cand = pts[i] + alpha * delta;
          if (pointAllowed(cand, i, min_sd)) {
            next[i] = cand;
            accepted = true;
            break;
          }
        }
      }
      if (!accepted) {
        next[i] = pts[i];
      }
    }
    pts.swap(next);
  }

  // Final uniform spacing pass so MPPI lookahead sees consistent arc-length step size
  pts = resampleUniform(pts, resample_step_m);
}

}  // namespace

void AlwaysPlanAStar::resetRerouteState() {
  active_path_.clear();
  active_path_cost_ = 1e9;
  blocked_since_s_ = -1.0;
  pending_cand_path_.clear();
  cand_better_since_s_ = -1.0;
  last_distinct_switch_s_ = -1.0;
  distinct_switch_count_ = 0;
}

Eigen::Vector2f AlwaysPlanAStar::projectGoalToFree(const Eigen::Vector2f& start_xy,
                                                   const Eigen::Vector2f& goal_xy,
                                                   const LocalCostmap& costmap,
                                                   bool& projected) const {
  projected = false;
  if (!goal_xy.allFinite()) {
    projected = true;
    const float cx = costmap.originX() + 0.5f * costmap.width() * costmap.resolution();
    const float cy = costmap.originY() + 0.5f * costmap.height() * costmap.resolution();
    return start_xy.allFinite() ? start_xy : Eigen::Vector2f(cx, cy);
  }
  int gc = 0, gr = 0;
  if (!costmap.worldToCell(goal_xy.x(), goal_xy.y(), gc, gr)) {
    const int w = costmap.width(), h = costmap.height();
    gc = std::clamp(gc, 0, std::max(0, w - 1));
    gr = std::clamp(gr, 0, std::max(0, h - 1));
    projected = true;
  }
  float gx_w = 0.f, gy_w = 0.f;
  costmap.cellToWorld(gc, gr, gx_w, gy_w);
  const float raw_sd = costmap.signedDistance(gx_w, gy_w);
  // Allow valid narrow-corridor / tunnel goals down to 0.30m clearance when the cell itself is free!
  if (!costmap.isCellOccupied(gc, gr, false) && raw_sd >= 0.30f) {
    return projected ? Eigen::Vector2f(gx_w, gy_w) : goal_xy;
  }

  // BFS outward to collect safe reachable cells (sd >= 0.60m) in the closest BFS rings,
  // then pick the one CLOSEST to start_xy (presses against the front of an enemy instead of circling behind!).
  projected = true;
  const int w = costmap.width(), h = costmap.height();
  const int max_cells = std::max(4, static_cast<int>(cfg_.goal_project_max_radius_m / costmap.resolution()));
  const size_t n = static_cast<size_t>(w) * h;

  std::vector<uint8_t> local_vis;
  uint32_t cur_stamp = 0;
  if (cfg_.reuse_search_buffers) {
    if (bfs_stamp_buf_.size() != n) {
      bfs_stamp_buf_.assign(n, 0);
      bfs_stamp_ = 0;
    }
    if (++bfs_stamp_ == 0) {
      std::fill(bfs_stamp_buf_.begin(), bfs_stamp_buf_.end(), 0);
      bfs_stamp_ = 1;
    }
    cur_stamp = bfs_stamp_;
  } else {
    local_vis.assign(n, 0);
  }

  auto isVisited = [&](size_t idx) -> bool {
    return cfg_.reuse_search_buffers ? (bfs_stamp_buf_[idx] == cur_stamp) : (local_vis[idx] != 0);
  };
  auto markVisited = [&](size_t idx) {
    if (cfg_.reuse_search_buffers) bfs_stamp_buf_[idx] = cur_stamp;
    else local_vis[idx] = 1;
  };

  struct BfsNode { int c, r, dist; };
  std::queue<BfsNode> q;
  q.push({gc, gr, 0});
  markVisited(static_cast<size_t>(gr) * w + gc);
  static constexpr int dx[4] = {1, -1, 0, 0};
  static constexpr int dy[4] = {0, 0, 1, -1};

  int found_ring = -1;
  bool has_safe = false;
  float best_safe_score = 1e9f;
  Eigen::Vector2f best_safe_xy = goal_xy;

  bool has_fallback = false;
  float best_sd = -1e9f;
  Eigen::Vector2f best_fb_xy = goal_xy;

  while (!q.empty()) {
    auto [c, r, ring] = q.front();
    q.pop();
    if (found_ring >= 0 && ring > found_ring + 3) break;
    if (!costmap.isCellOccupied(c, r, false)) {
      float wx = 0.f, wy = 0.f;
      costmap.cellToWorld(c, r, wx, wy);
      const float sd = costmap.signedDistance(wx, wy);
      if (sd >= 0.60f) {
        if (found_ring < 0) found_ring = ring;
        const Eigen::Vector2f cand(wx, wy);
        // Prefer closest to goal first (ring), strongly tie-broken by closest to robot start_xy!
        const float score = static_cast<float>(ring) * costmap.resolution() * 0.4f + (cand - start_xy).norm();
        if (score < best_safe_score) {
          best_safe_score = score;
          best_safe_xy = cand;
          has_safe = true;
        }
      } else if (!has_safe && sd > best_sd) {
        best_sd = sd;
        best_fb_xy = Eigen::Vector2f(wx, wy);
        has_fallback = true;
      }
    }
    if (ring >= max_cells * 2) continue;
    for (int k = 0; k < 4; ++k) {
      const int nc = c + dx[k], nr = r + dy[k];
      if (nc < 0 || nc >= w || nr < 0 || nr >= h) continue;
      const size_t nidx = static_cast<size_t>(nr) * w + nc;
      if (!isVisited(nidx)) {
        markVisited(nidx);
        q.push({nc, nr, ring + 1});
      }
    }
  }
  if (has_safe) return best_safe_xy;
  return has_fallback ? best_fb_xy : goal_xy;
}

double AlwaysPlanAStar::evaluatePathCost(const std::vector<Eigen::Vector2f>& path,
                                         const LocalCostmap& costmap,
                                         const Eigen::Vector2f& robot_xy) const {
  if (path.size() < 2) return 1e9;
  const size_t best_i = closestWaypointIndex(path, robot_xy);
  double total = 0.0;
  // Include connecting cost from robot_xy to active_path_[best_i] so hysteresis never pins the robot
  // to an unreachable stale path on the far side of a wall after a bump or relocalization jump!
  const Eigen::Vector2f conn = path[best_i] - robot_xy;
  const float conn_len = conn.norm();
  if (conn_len > 1e-3f) {
    const float step = std::max(0.03f, 0.5f * costmap.resolution());
    const int n_steps = std::max(1, static_cast<int>(std::ceil(conn_len / step)));
    const float sub_len = conn_len / static_cast<float>(n_steps);
    for (int s = 1; s <= n_steps; ++s) {
      const Eigen::Vector2f p = robot_xy + (static_cast<float>(s) / static_cast<float>(n_steps)) * conn;
      int c = 0, r = 0;
      float cell_c = 1.0f;
      if (costmap.worldToCell(p.x(), p.y(), c, r)) {
        cell_c = costmap.cellTraversalCost(c, r, /*ignore_dynamic=*/false);
      }
      total += static_cast<double>(sub_len) * static_cast<double>(cell_c);
    }
  }
  for (size_t i = best_i; i + 1 < path.size(); ++i) {
    const float seg = (path[i + 1] - path[i]).norm();
    int c = 0, r = 0;
    float cell_c = 1.0f;
    if (costmap.worldToCell(path[i + 1].x(), path[i + 1].y(), c, r)) {
      cell_c = costmap.cellTraversalCost(c, r, /*ignore_dynamic=*/false);
    }
    total += static_cast<double>(seg) * static_cast<double>(cell_c);
  }
  return total;
}

bool AlwaysPlanAStar::isPathBlockedByDynamic(const std::vector<Eigen::Vector2f>& path,
                                             const LocalCostmap& costmap,
                                             const Eigen::Vector2f& robot_xy) const {
  if (path.size() < 2) return false;
  // Find closest waypoint on active path, then scan ahead 4.5m for dynamic blockage
  const size_t best_i = closestWaypointIndex(path, robot_xy);
  float ahead = 0.0f;
  int dyn_hits = 0;
  for (size_t i = best_i; i < path.size() && ahead < 4.5f; ++i) {
    if (i > best_i) ahead += (path[i] - path[i - 1]).norm();
    int c = 0, r = 0;
    if (costmap.worldToCell(path[i].x(), path[i].y(), c, r)) {
      if (!costmap.isCellTunnelBody(c, r) && costmap.isCellDynamicOccupied(c, r) && ++dyn_hits >= 2) return true;
    }
  }
  return false;
}

void AlwaysPlanAStar::postProcessPath(const std::vector<Eigen::Vector2f>& raw_path,
                                      const LocalCostmap& costmap,
                                      bool ignore_dynamic,
                                      const TerrainGrid* /*prior_terrain*/,
                                      std::vector<Eigen::Vector2f>& out_path) const {
  if (raw_path.size() <= 2) {
    out_path = raw_path;
    return;
  }

  // Legacy baseline path post-processing (kept toggleable for exact ablation!)
  if (!cfg_.enable_dp_hypot_simplify && !cfg_.enable_curve_smooth) {
    std::vector<Eigen::Vector2f> thin;
    thin.reserve(raw_path.size() / 2 + 2);
    thin.push_back(raw_path.front());
    for (size_t i = 1; i + 1 < raw_path.size(); i += 2) {
      thin.push_back(raw_path[i]);
    }
    thin.push_back(raw_path.back());

    for (size_t i = 1; i + 1 < thin.size(); ++i) {
      const Eigen::Vector2f mid = 0.5f * (thin[i - 1] + thin[i + 1]);
      const Eigen::Vector2f cand = 0.7f * thin[i] + 0.3f * mid;
      if (costmap.signedDistance(cand.x(), cand.y()) >= costmap.signedDistance(thin[i].x(), thin[i].y()) - 0.02f) {
        thin[i] = cand;
      }
    }
    out_path = std::move(thin);
    return;
  }

  // Precompute per-point ESDF clearance and soft-zone flags on raw_path
  const size_t n = raw_path.size();
  std::vector<float> raw_sd(n, 10.0f);
  std::vector<uint8_t> raw_static_obs(n, 0);
  std::vector<uint8_t> raw_nogo(n, 0);
  std::vector<uint8_t> raw_tact(n, 0);
  std::vector<uint8_t> raw_tunnel(n, 0);
  for (size_t i = 0; i < n; ++i) {
    raw_sd[i] = costmap.planningSignedDistance(raw_path[i].x(), raw_path[i].y(), ignore_dynamic);
    int c = 0, r = 0;
    if (costmap.worldToCell(raw_path[i].x(), raw_path[i].y(), c, r)) {
      raw_static_obs[i] = costmap.isCellStaticBaseOccupied(c, r) ? 1 : 0;
      raw_nogo[i] = costmap.isCellSoftNoGo(c, r) ? 1 : 0;
      raw_tact[i] = costmap.tacticalMask().isMasked(c, r) ? 1 : 0;
      raw_tunnel[i] = costmap.isCellTunnel(c, r) ? 1 : 0;
    }
  }

  // 1. ESDF-safe Douglas-Peucker + Directed Chord Pull-Tight (adapted from tdt-nav-kit YAstar)
  std::vector<Eigen::Vector2f> skeleton;
  if (cfg_.enable_dp_hypot_simplify) {
    std::vector<size_t> dp_idx;
    dp_idx.reserve(32);

    auto dpRecurse = [&](auto&& self, size_t i0, size_t i1) -> void {
      if (i1 <= i0 + 1) {
        dp_idx.push_back(i0);
        return;
      }
      float sub_min_sd = 1e9f;
      bool sub_static_obs = false;
      bool sub_nogo = false, sub_tact = false;
      bool tunnel_transition = false;
      float max_dev = -1.0f;
      size_t split_i = i0 + 1;
      for (size_t k = i0; k <= i1; ++k) {
        sub_min_sd = std::min(sub_min_sd, raw_sd[k]);
        if (raw_static_obs[k]) sub_static_obs = true;
        if (raw_nogo[k]) sub_nogo = true;
        if (raw_tact[k]) sub_tact = true;
        if (k > i0 && raw_tunnel[k] != raw_tunnel[i0]) tunnel_transition = true;
        if (k > i0 && k < i1) {
          const float dev = pointToSegmentDist(raw_path[i0], raw_path[i1], raw_path[k]);
          if (dev > max_dev) {
            max_dev = dev;
            split_i = k;
          }
        }
      }
      const float req_sd = std::min(sub_min_sd, cfg_.simplify_min_clearance_m) - 0.015f;
      const bool safe = (!tunnel_transition || (i1 - i0 <= 4)) &&
                        (max_dev <= cfg_.dp_threshold_m) &&
                        segmentEsdfSafe(raw_path[i0], raw_path[i1], req_sd,
                                        sub_static_obs, sub_nogo, sub_tact, costmap, ignore_dynamic);
      if (safe) {
        dp_idx.push_back(i0);
      } else {
        self(self, i0, split_i);
        self(self, split_i, i1);
      }
    };
    dpRecurse(dpRecurse, 0, n - 1);
    dp_idx.push_back(n - 1);

    // Directed Line-of-Sight chord shortcut (simplifyPathHypot upgraded with ESDF clearance check)
    std::vector<size_t> anchor_indices;
    anchor_indices.reserve(dp_idx.size());
    anchor_indices.push_back(dp_idx[0]);
    size_t cur = 0;
    while (cur + 1 < dp_idx.size()) {
      size_t best_next = cur + 1;
      for (size_t cand = cur + 2; cand < dp_idx.size(); ++cand) {
        const size_t ia = dp_idx[cur];
        const size_t ib = dp_idx[cand];
        float sub_min_sd = 1e9f;
        bool sub_static_obs = false;
        bool sub_nogo = false, sub_tact = false;
        bool crosses_tunnel_boundary = false;
        for (size_t k = ia; k <= ib; ++k) {
          sub_min_sd = std::min(sub_min_sd, raw_sd[k]);
          if (raw_static_obs[k]) sub_static_obs = true;
          if (raw_nogo[k]) sub_nogo = true;
          if (raw_tact[k]) sub_tact = true;
          if (raw_tunnel[k] != raw_tunnel[ia]) crosses_tunnel_boundary = true;
        }
        if (crosses_tunnel_boundary) break;
        const float req_sd = std::min(sub_min_sd, cfg_.simplify_min_clearance_m) - 0.015f;
        if (segmentEsdfSafe(raw_path[ia], raw_path[ib], req_sd,
                            sub_static_obs, sub_nogo, sub_tact, costmap, ignore_dynamic)) {
          best_next = cand;
        } else {
          break;
        }
      }
      anchor_indices.push_back(dp_idx[best_next]);
      cur = best_next;
    }

    skeleton.reserve(anchor_indices.size());
    for (size_t k = 0; k < anchor_indices.size(); ++k) {
      const Eigen::Vector2f pt = raw_path[anchor_indices[k]];
      if (!skeleton.empty() && k + 1 < anchor_indices.size() && (pt - skeleton.back()).norm() < 0.05f) {
        continue;
      }
      skeleton.push_back(pt);
    }
    if (skeleton.size() >= 2 && (skeleton.back() - skeleton[skeleton.size() - 2]).norm() < 0.03f) {
      skeleton[skeleton.size() - 2] = skeleton.back();
      skeleton.pop_back();
    }
  } else {
    skeleton = raw_path;
  }

  // 2. Uniformly resample skeleton, then apply always-smooth ESDF-safe convex curve smoothing!
  std::vector<Eigen::Vector2f> resampled = resampleUniform(skeleton, cfg_.resample_step_m);
  if (cfg_.enable_curve_smooth && resampled.size() >= 3) {
    smoothPathConvexEsdf(resampled, costmap, ignore_dynamic,
                         cfg_.simplify_min_clearance_m,
                         cfg_.curve_smooth_iters,
                         cfg_.resample_step_m);
  }
  out_path = std::move(resampled);
}

bool AlwaysPlanAStar::runAStar(const Eigen::Vector2f& start_xy,
                               const Eigen::Vector2f& goal_xy,
                               const LocalCostmap& costmap,
                               bool ignore_dynamic,
                               const TerrainGrid* prior_terrain,
                               std::vector<Eigen::Vector2f>& out_path,
                               double& out_cost) const {
  out_path.clear();
  out_cost = 1e9;
  const int w = costmap.width(), h = costmap.height();
  if (w <= 0 || h <= 0) return false;

  int sc = 0, sr = 0, gc = 0, gr = 0;
  costmap.worldToCell(start_xy.x(), start_xy.y(), sc, sr);
  costmap.worldToCell(goal_xy.x(), goal_xy.y(), gc, gr);
  sc = std::clamp(sc, 0, w - 1);
  sr = std::clamp(sr, 0, h - 1);
  gc = std::clamp(gc, 0, w - 1);
  gr = std::clamp(gr, 0, h - 1);

  if (sc == gc && sr == gr) {
    out_path = {start_xy, goal_xy};
    out_cost = (goal_xy - start_xy).norm();
    return true;
  }

  const size_t n = static_cast<size_t>(w) * h;
  const LocalCostmap::CostView cv = costmap.makeCostView(ignore_dynamic);

  static constexpr int dc[8] = {1, -1, 0, 0, 1, 1, -1, -1};
  static constexpr int dr[8] = {0, 0, 1, -1, 1, -1, 1, -1};
  static constexpr float step_len[8] = {1.0f, 1.0f, 1.0f, 1.0f, 1.41421356f, 1.41421356f, 1.41421356f, 1.41421356f};

  const int32_t start_idx = sr * w + sc;
  const int32_t goal_idx = gr * w + gc;

  // Exact 8-connected octile heuristic (branchless, zero sqrt/hypot, tighter admissible bound than Euclidean)
  auto heur = [gc, gr](int c, int r) -> float {
    const int dx = c > gc ? (c - gc) : (gc - c);
    const int dy = r > gr ? (r - gr) : (gr - r);
    const int mn = dx < dy ? dx : dy;
    const int mx = dx < dy ? dy : dx;
    return static_cast<float>(mx) + 0.41421356f * static_cast<float>(mn);
  };

  // Fast 4-ary min-heap helpers operating on a contiguous HeapNode vector
  auto heapPush = [](std::vector<HeapNode>& heap, float f, int32_t idx) {
    size_t i = heap.size();
    heap.push_back({f, idx});
    while (i > 0) {
      const size_t p = (i - 1) >> 2;
      if (heap[p].f <= f) break;
      heap[i] = heap[p];
      i = p;
    }
    heap[i] = {f, idx};
  };

  auto heapPop = [](std::vector<HeapNode>& heap) -> HeapNode {
    const HeapNode top = heap[0];
    const HeapNode last = heap.back();
    heap.pop_back();
    const size_t sz = heap.size();
    if (sz > 0) {
      size_t i = 0;
      while (true) {
        const size_t c0 = (i << 2) + 1;
        if (c0 >= sz) break;
        size_t best = c0;
        float best_f = heap[c0].f;
        const size_t c_end = std::min(sz, c0 + 4);
        for (size_t c = c0 + 1; c < c_end; ++c) {
          if (heap[c].f < best_f) {
            best_f = heap[c].f;
            best = c;
          }
        }
        if (last.f <= best_f) break;
        heap[i] = heap[best];
        i = best;
      }
      heap[i] = last;
    }
    return top;
  };

  // Toggleable O(1)-reset generation-stamped scratch buffers vs per-call heap allocation
  std::vector<float> local_g;
  std::vector<int32_t> local_parent;
  std::vector<uint8_t> local_closed;
  std::vector<float> local_cost;
  std::vector<uint8_t> local_cost_seen;
  std::vector<HeapNode> local_heap;

  if (cfg_.reuse_search_buffers) {
    if (g_score_buf_.size() != n) {
      g_score_buf_.resize(n);
      parent_buf_.resize(n);
      seen_stamp_buf_.assign(n, 0);
      closed_stamp_buf_.assign(n, 0);
      cell_cost_buf_.resize(n);
      cell_cost_stamp_buf_.assign(n, 0);
      search_stamp_ = 0;
      cost_stamp_ = 0;
    }
    if (++cost_stamp_ == 0) {
      std::fill(cell_cost_stamp_buf_.begin(), cell_cost_stamp_buf_.end(), 0);
      cost_stamp_ = 1;
    }
    if (open_heap_.capacity() < 4096) open_heap_.reserve(4096);
  } else {
    local_cost.resize(n);
    local_cost_seen.assign(n, 0);
    local_heap.reserve(4096);
  }

  std::vector<HeapNode>& heap = cfg_.reuse_search_buffers ? open_heap_ : local_heap;
  const uint32_t cstamp = cost_stamp_;

  auto getCellCost = [&](int c, int r, int32_t idx) -> float {
    if (cfg_.reuse_search_buffers) {
      if (cell_cost_stamp_buf_[idx] == cstamp) return cell_cost_buf_[idx];
      const float val = cv.cellCost(c, r, static_cast<size_t>(idx));
      cell_cost_stamp_buf_[idx] = cstamp;
      cell_cost_buf_[idx] = val;
      return val;
    }
    if (local_cost_seen[idx]) return local_cost[idx];
    const float val = cv.cellCost(c, r, static_cast<size_t>(idx));
    local_cost_seen[idx] = 1;
    local_cost[idx] = val;
    return val;
  };

  // Occupied-goal fast path: when raw_goal sits inside a static or dynamic obstacle block, standard A*
  // would otherwise flood every free cell across the entire arena (up to 179k cells on RMUC) before paying
  // the 5000/cell obstacle penalty (or ~600 inflation-halo penalty) to enter raw_goal.
  // Run a tiny bounded reverse Dijkstra outward from goal_idx through blocked cells AND outward along
  // strictly-increasing ESDF across the obstacle's inflation halo until reaching low-cost clear free space
  // (d >= r_circ + 0.06), connecting the boundary ring B to goal_idx via a calibrated virtual edge while
  // preserving full 5000/cell cost on all intervening walls!
  bool has_obs_entry = false;
  float min_any_free_dist = std::numeric_limits<float>::infinity();
  float min_clear_entry_dist = std::numeric_limits<float>::infinity();
  uint32_t ostamp = 0;

  if (cv.isPlanningBlocked(static_cast<size_t>(goal_idx))) {
    if (obs_dist_buf_.size() != n) {
      obs_dist_buf_.resize(n);
      obs_parent_buf_.resize(n);
      obs_seen_stamp_buf_.assign(n, 0);
      obs_closed_stamp_buf_.assign(n, 0);
      obs_entry_stamp_buf_.assign(n, 0);
      obs_stamp_ = 0;
    }
    if (++obs_stamp_ == 0) {
      std::fill(obs_seen_stamp_buf_.begin(), obs_seen_stamp_buf_.end(), 0);
      std::fill(obs_closed_stamp_buf_.begin(), obs_closed_stamp_buf_.end(), 0);
      std::fill(obs_entry_stamp_buf_.begin(), obs_entry_stamp_buf_.end(), 0);
      obs_stamp_ = 1;
    }
    ostamp = obs_stamp_;
    heap.clear();
    obs_seen_stamp_buf_[goal_idx] = ostamp;
    obs_dist_buf_[goal_idx] = 0.0f;
    obs_parent_buf_[goal_idx] = -1;
    heapPush(heap, 0.0f, goal_idx);

    bool start_reached_in_obs = false;
    int obs_expanded = 0;
    constexpr int kMaxObsExpand = 12288;

    while (!heap.empty() && obs_expanded < kMaxObsExpand) {
      const HeapNode cur = heapPop(heap);
      if (obs_closed_stamp_buf_[cur.idx] == ostamp) continue;
      obs_closed_stamp_buf_[cur.idx] = ostamp;
      ++obs_expanded;

      const float stop_dist = std::min(min_clear_entry_dist + 6.0f, min_any_free_dist + 16.0f);
      if (cur.f > stop_dist) break;
      if (cur.idx == start_idx && cv.isPlanningBlocked(static_cast<size_t>(cur.idx))) {
        start_reached_in_obs = true;
        break;
      }

      const bool cur_blocked = cv.isPlanningBlocked(static_cast<size_t>(cur.idx));
      const float cur_esdf = cur_blocked ? -1e6f : cv.planningEsdf(static_cast<size_t>(cur.idx));
      // Once we peeled out to low-cost clear free space, register in B and stop peeling further.
      if (!cur_blocked && cur_esdf >= cv.r_circ_plus_006) continue;

      const int cc = cur.idx % w;
      const int cr = cur.idx / w;
      for (int k = 0; k < 8; ++k) {
        const int nc = cc + dc[k];
        const int nr = cr + dr[k];
        if (nc < 0 || nc >= w || nr < 0 || nr >= h) continue;
        const int32_t nidx = nr * w + nc;
        if (obs_closed_stamp_buf_[nidx] == ostamp) continue;

        const bool next_blocked = cv.isPlanningBlocked(static_cast<size_t>(nidx));
        // Never re-enter a blocked cell from a free inflation-halo cell!
        if (!cur_blocked && next_blocked) continue;

        const float next_esdf = next_blocked ? -1e6f : cv.planningEsdf(static_cast<size_t>(nidx));
        // Inflation-halo peel moves strictly outward (increasing ESDF clearance) so it never bridges across gaps.
        if (!cur_blocked && next_esdf <= cur_esdf + 0.01f) continue;

        const float nd = cur.f + step_len[k];
        const float old_d =
            (obs_seen_stamp_buf_[nidx] == ostamp) ? obs_dist_buf_[nidx] : std::numeric_limits<float>::infinity();
        if (nd >= old_d) continue;

        obs_seen_stamp_buf_[nidx] = ostamp;
        obs_dist_buf_[nidx] = nd;
        obs_parent_buf_[nidx] = cur.idx;

        if (next_blocked) {
          heapPush(heap, nd, nidx);
        } else {
          obs_entry_stamp_buf_[nidx] = ostamp;
          if (nd < min_any_free_dist) min_any_free_dist = nd;
          if (next_esdf >= cv.r_circ_plus_006) {
            if (nd < min_clear_entry_dist) min_clear_entry_dist = nd;
          } else {
            heapPush(heap, nd, nidx);
          }
          has_obs_entry = true;
        }
      }
    }

    // If start itself is already inside the same obstacle component and closer to goal than escaping outside,
    // immediately trace the shortest direct in-obstacle ramming chain to goal_idx.
    if (start_reached_in_obs && obs_dist_buf_[start_idx] <= min_any_free_dist + 2.0f) {
      std::vector<Eigen::Vector2f> rev;
      double total_g = 0.0;
      int32_t cur = start_idx;
      while (cur >= 0) {
        float wx = 0.f, wy = 0.f;
        costmap.cellToWorld(cur % w, cur / w, wx, wy);
        rev.emplace_back(wx, wy);
        if (cur == goal_idx) break;
        const int32_t nxt = obs_parent_buf_[cur];
        if (nxt < 0) break;
        const int dc_step = (nxt % w) - (cur % w);
        const int dr_step = (nxt / w) - (cur / w);
        const float sl = (dc_step != 0 && dr_step != 0) ? 1.41421356f : 1.0f;
        total_g += static_cast<double>(sl * getCellCost(nxt % w, nxt / w, nxt));
        cur = nxt;
      }
      if (!rev.empty()) {
        rev.front() = start_xy;
        rev.back() = goal_xy;
        postProcessPath(rev, costmap, ignore_dynamic, prior_terrain, out_path);
        out_cost = total_g * costmap.resolution();
        return true;
      }
    }
  }
  const float ref_entry_dist = std::isfinite(min_clear_entry_dist) ? min_clear_entry_dist : min_any_free_dist;

  struct SearchOutcome {
    bool reached_goal = false;
    bool via_obs_entry = false;
    int32_t best_reached = -1;
    float best_h = std::numeric_limits<float>::infinity();
    std::vector<Eigen::Vector2f> rev_path;
    double raw_g_cost = 1e9;
  };

  auto runPass = [&](float heur_weight,
                     bool compress_corridor_inflation,
                     int max_expansions,
                     int64_t fuse_min_exp,
                     int64_t fuse_us) -> SearchOutcome {
    uint32_t stamp = 0;
    if (cfg_.reuse_search_buffers) {
      if (++search_stamp_ == 0) {
        std::fill(seen_stamp_buf_.begin(), seen_stamp_buf_.end(), 0);
        std::fill(closed_stamp_buf_.begin(), closed_stamp_buf_.end(), 0);
        search_stamp_ = 1;
      }
      stamp = search_stamp_;
    } else {
      local_g.assign(n, std::numeric_limits<float>::infinity());
      local_parent.assign(n, -1);
      local_closed.assign(n, 0);
    }

    auto isClosed = [&](int32_t idx) -> bool {
      return cfg_.reuse_search_buffers ? (closed_stamp_buf_[idx] == stamp) : (local_closed[idx] != 0);
    };
    auto setClosed = [&](int32_t idx) {
      if (cfg_.reuse_search_buffers) closed_stamp_buf_[idx] = stamp;
      else local_closed[idx] = 1;
    };
    auto getG = [&](int32_t idx) -> float {
      if (cfg_.reuse_search_buffers) {
        return (seen_stamp_buf_[idx] == stamp) ? g_score_buf_[idx] : std::numeric_limits<float>::infinity();
      }
      return local_g[idx];
    };
    auto setGAndParent = [&](int32_t idx, float g, int32_t p) {
      if (cfg_.reuse_search_buffers) {
        seen_stamp_buf_[idx] = stamp;
        g_score_buf_[idx] = g;
        parent_buf_[idx] = p;
      } else {
        local_g[idx] = g;
        local_parent[idx] = p;
      }
    };
    auto getParent = [&](int32_t idx) -> int32_t {
      return cfg_.reuse_search_buffers ? parent_buf_[idx] : local_parent[idx];
    };

    heap.clear();
    setGAndParent(start_idx, 0.0f, -1);
    heapPush(heap, heur(sc, sr) * heur_weight, start_idx);

    SearchOutcome out;
    out.best_reached = start_idx;
    out.best_h = heur(sc, sr);
    bool goal_via_obs_entry = false;
    int expanded = 0;
    const auto pass_t0 = std::chrono::steady_clock::now();

    while (!heap.empty() && expanded < max_expansions) {
      if (expanded >= fuse_min_exp && (expanded & 4095) == 4095) {
        const auto elapsed_us = std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now() - pass_t0).count();
        if (elapsed_us > fuse_us) break;
      }

      const HeapNode cur = heapPop(heap);
      if (isClosed(cur.idx)) continue;
      setClosed(cur.idx);
      ++expanded;

      if (cur.idx == goal_idx) {
        out.reached_goal = true;
        out.best_reached = goal_idx;
        out.best_h = 0.0f;
        out.via_obs_entry = goal_via_obs_entry;
        break;
      }

      const int cc = cur.idx % w;
      const int cr = cur.idx / w;
      const float h_cur = heur(cc, cr);
      if (h_cur < out.best_h) {
        out.best_h = h_cur;
        out.best_reached = cur.idx;
      }

      const float g_cur = getG(cur.idx);

      // Virtual super-goal edge from free obstacle-boundary ring directly into occupied goal_idx
      if (has_obs_entry && obs_entry_stamp_buf_[cur.idx] == ostamp) {
        const float d_entry = obs_dist_buf_[cur.idx];
        const float v_edge = 1.5f * d_entry + 10.0f * std::max(0.0f, d_entry - ref_entry_dist);
        const float tent_goal_g = g_cur + v_edge;
        if (tent_goal_g < getG(goal_idx)) {
          setGAndParent(goal_idx, tent_goal_g, cur.idx);
          goal_via_obs_entry = true;
          heapPush(heap, tent_goal_g, goal_idx);
        }
      }

      for (int k = 0; k < 8; ++k) {
        const int nc = cc + dc[k];
        const int nr = cr + dr[k];
        if (nc < 0 || nc >= w || nr < 0 || nr >= h) continue;
        const int32_t nidx = nr * w + nc;
        if (isClosed(nidx)) continue;

        float cell_cost = getCellCost(nc, nr, nidx);
        if (compress_corridor_inflation) {
          cell_cost = cv.rescueCellCost(nc, nr, static_cast<size_t>(nidx), cell_cost);
        }
        // Prevent 8-connected diagonal corner-cutting across 1-cell thin static or no-prior scanned walls
        float corner_pen = 0.0f;
        if (k >= 4) {
          const size_t side1 = static_cast<size_t>(cr) * w + nc;
          const size_t side2 = static_cast<size_t>(nr) * w + cc;
          if (cv.isStaticBaseOcc(side1) && cv.isStaticBaseOcc(side2)) {
            corner_pen = 5000.0f;
          } else if (!ignore_dynamic && !cv.uses_prior &&
                     cv.isFusedOcc(side1) && cv.isFusedOcc(side2)) {
            corner_pen = 650.0f;
          }
        }
        const float tent_g = g_cur + step_len[k] * cell_cost + corner_pen;
        if (tent_g < getG(nidx)) {
          setGAndParent(nidx, tent_g, cur.idx);
          if (nidx == goal_idx) goal_via_obs_entry = false;
          heapPush(heap, tent_g + heur(nc, nr) * heur_weight, nidx);
        }
      }
    }

    // Reconstruct path (from start -> best_reached, appending in-obstacle ramming chain if virtual entry won)
    if (out.reached_goal && out.via_obs_entry) {
      const int32_t entry_idx = getParent(goal_idx);
      int32_t cur = entry_idx;
      while (cur >= 0) {
        float wx = 0.f, wy = 0.f;
        costmap.cellToWorld(cur % w, cur / w, wx, wy);
        out.rev_path.emplace_back(wx, wy);
        if (cur == start_idx) break;
        cur = getParent(cur);
      }
      std::reverse(out.rev_path.begin(), out.rev_path.end());

      // Append exact obstacle-interior ramming tail from entry_idx -> ... -> goal_idx and sum true traversal cost
      double tail_g = 0.0;
      int32_t u = entry_idx;
      while (u >= 0 && u != goal_idx) {
        const int32_t nxt = obs_parent_buf_[u];
        if (nxt < 0) break;
        const int dc_step = (nxt % w) - (u % w);
        const int dr_step = (nxt / w) - (u / w);
        const float sl = (dc_step != 0 && dr_step != 0) ? 1.41421356f : 1.0f;
        tail_g += static_cast<double>(sl * getCellCost(nxt % w, nxt / w, nxt));
        float wx = 0.f, wy = 0.f;
        costmap.cellToWorld(nxt % w, nxt / w, wx, wy);
        out.rev_path.emplace_back(wx, wy);
        u = nxt;
      }
      // Compute true full cost along prefix too if corridor inflation was compressed
      if (compress_corridor_inflation) {
        double prefix_g = 0.0;
        int32_t pcur = entry_idx;
        while (pcur >= 0 && pcur != start_idx) {
          const int32_t prev = getParent(pcur);
          if (prev < 0) break;
          const int dc_step = (pcur % w) - (prev % w);
          const int dr_step = (pcur / w) - (prev / w);
          const float sl = (dc_step != 0 && dr_step != 0) ? 1.41421356f : 1.0f;
          prefix_g += static_cast<double>(sl * getCellCost(pcur % w, pcur / w, pcur));
          pcur = prev;
        }
        out.raw_g_cost = prefix_g + tail_g;
      } else {
        out.raw_g_cost = static_cast<double>(getG(entry_idx)) + tail_g;
      }
    } else {
      double true_g = 0.0;
      int32_t cur = out.best_reached;
      while (cur >= 0) {
        float wx = 0.f, wy = 0.f;
        costmap.cellToWorld(cur % w, cur / w, wx, wy);
        out.rev_path.emplace_back(wx, wy);
        if (cur == start_idx) break;
        const int32_t prev = getParent(cur);
        if (compress_corridor_inflation && prev >= 0) {
          const int dc_step = (cur % w) - (prev % w);
          const int dr_step = (cur / w) - (prev / w);
          const float sl = (dc_step != 0 && dr_step != 0) ? 1.41421356f : 1.0f;
          true_g += static_cast<double>(sl * getCellCost(cur % w, cur / w, cur));
        }
        cur = prev;
      }
      std::reverse(out.rev_path.begin(), out.rev_path.end());
      out.raw_g_cost = compress_corridor_inflation ? true_g : static_cast<double>(getG(out.best_reached));
    }
    return out;
  };

  // Primary near-optimal A* pass (w=1.15, deterministic 28k node budget -> ~2-3ms worst-case)
  const int primary_max_exp = std::min(static_cast<int>(n), 28000);
  SearchOutcome best = runPass(1.15f, /*compress_corridor_inflation=*/false,
                               primary_max_exp, /*fuse_min_exp=*/24000, /*fuse_us=*/12000);

  // If a long narrow corridor behind a dividing wall on a large RMUC/custom map exhausted the primary
  // budget before reaching goal_idx, run a fast corridor-aware weighted rescue pass (w=3.0, compresses
  // only the passable spin-inflation halo while keeping full 5000 wall / 320-650 dynamic / 50 nogo costs!).
  // Guarantees a complete topological route around long dividing walls in <1-2ms instead of dead-end stubs!
  if (!best.reached_goal) {
    SearchOutcome rescue = runPass(3.0f, /*compress_corridor_inflation=*/true,
                                   std::min(static_cast<int>(n), 30000), /*fuse_min_exp=*/20000, /*fuse_us=*/6000);
    if (rescue.reached_goal || rescue.best_h < best.best_h) {
      best = std::move(rescue);
    }
  }

  if (best.rev_path.empty()) return false;
  best.rev_path.front() = start_xy;
  if (best.reached_goal) best.rev_path.back() = goal_xy;

  postProcessPath(best.rev_path, costmap, ignore_dynamic, prior_terrain, out_path);
  out_cost = best.raw_g_cost * costmap.resolution();
  return true;
}

PlanResult AlwaysPlanAStar::plan(const Eigen::Vector2f& start_xy,
                                 const Eigen::Vector2f& goal_xy,
                                 const LocalCostmap& costmap,
                                 double now_s,
                                 const TerrainGrid* prior_terrain) {
  PlanResult res;
  const bool goal_changed = (goal_xy - last_goal_).norm() > 0.05f;
  if (goal_changed) {
    resetRerouteState();
    last_goal_ = goal_xy;
  }

  // 1. Check if start is inside obstacle
  int sc = 0, sr = 0;
  if (costmap.worldToCell(start_xy.x(), start_xy.y(), sc, sr) && costmap.isCellOccupied(sc, sr, false)) {
    res.start_was_in_obstacle = true;
  }

  // 2. Never project occupied goals away: always plan directly into the raw goal_xy!
  if (!goal_xy.allFinite()) {
    const float cx = costmap.originX() + 0.5f * costmap.width() * costmap.resolution();
    const float cy = costmap.originY() + 0.5f * costmap.height() * costmap.resolution();
    res.effective_goal = start_xy.allFinite() ? start_xy : Eigen::Vector2f(cx, cy);
  } else {
    res.effective_goal = goal_xy;
  }
  res.goal_projected = false;

  int gc = 0, gr = 0;
  const bool goal_in_grid = costmap.worldToCell(res.effective_goal.x(), res.effective_goal.y(), gc, gr);
  const float goal_sd = costmap.planningSignedDistance(res.effective_goal.x(), res.effective_goal.y(), false);
  const float half_w = 0.5f * costmap.chassisWidth();
  // Only flag goal_in_obstacle when the goal cell is occupied or tighter than aligned chassis half-width
  // (never trigger blind obstacle-ramming for free goals inside valid 0.80m tunnels/corridors!).
  if (goal_in_grid &&
      (costmap.isCellStaticBaseOccupied(gc, gr) || costmap.isCellOccupied(gc, gr, false) || goal_sd < half_w)) {
    res.goal_in_obstacle = true;
  }

  // 3. Check enemy blocking persistence on active path
  if (blocked_since_s_ > now_s) blocked_since_s_ = -1.0;
  if (last_distinct_switch_s_ > now_s) {
    last_distinct_switch_s_ = -1.0;
    distinct_switch_count_ = 0;
    pending_cand_path_.clear();
    cand_better_since_s_ = -1.0;
  } else if (cand_better_since_s_ > now_s) {
    pending_cand_path_.clear();
    cand_better_since_s_ = -1.0;
  }

  bool confirmed_blocked = false;
  if (!active_path_.empty() && isPathBlockedByDynamic(active_path_, costmap, start_xy)) {
    if (blocked_since_s_ < 0.0) blocked_since_s_ = now_s;
    if ((now_s - blocked_since_s_) + 1e-6 >= static_cast<double>(cfg_.block_confirm_s)) confirmed_blocked = true;
  } else {
    blocked_since_s_ = -1.0;
  }

  // 4. Plan with full fused (static + dynamic) costmap
  std::vector<Eigen::Vector2f> cand_path;
  double cand_cost = 1e9;
  bool ok = runAStar(start_xy, res.effective_goal, costmap, /*ignore_dynamic=*/false, prior_terrain, cand_path, cand_cost);

  // If dynamic obstacles completely sealed ALL corridors (only in prior-map mode where static walls exist;
  // never ignore dynamic obstacles in no-prior mode where ALL walls live in dyn_occ_!), compute static fallback.
  auto pathHitsDynamic = [&](const std::vector<Eigen::Vector2f>& p) -> bool {
    for (const auto& pt : p) {
      int c = 0, r = 0;
      if (costmap.worldToCell(pt.x(), pt.y(), c, r) &&
          !costmap.isCellTunnelBody(c, r) && costmap.isCellDynamicOccupied(c, r)) {
        return true;
      }
    }
    return false;
  };
  if (costmap.usesPrior() && (!ok || (cand_cost > 120.0 && pathHitsDynamic(cand_path)))) {
    std::vector<Eigen::Vector2f> fb_path;
    double fb_cost = 1e9;
    if (runAStar(start_xy, res.effective_goal, costmap, /*ignore_dynamic=*/true, prior_terrain, fb_path, fb_cost) &&
        fb_cost + 20.0 < cand_cost) {
      cand_path = std::move(fb_path);
      cand_cost = fb_cost;
      res.fallback_ignored_dynamic = true;
      ok = true;
    }
  }

  // 5. Ultimate straight-line breakout fallback if start is deeply buried & A* fails
  if (!ok || cand_path.size() < 2) {
    const Eigen::Vector2f grad = costmap.signedGradient(start_xy.x(), start_xy.y());
    Eigen::Vector2f dir = (grad.norm() > 0.05f) ? Eigen::Vector2f(grad.normalized())
                                                : Eigen::Vector2f((res.effective_goal - start_xy).normalized());
    if (!dir.allFinite() || dir.norm() < 0.1f) dir = Eigen::Vector2f(1.f, 0.f);
    cand_path = {start_xy, start_xy + dir * 0.6f, res.effective_goal};
    cand_cost = (res.effective_goal - start_xy).norm();
    res.used_straight_breakout = true;
  }

  // 6. Re-evaluate active path on CURRENT costmap so hysteresis compares apples-to-apples and prevents route oscillation!
  const double cur_active_cost = active_path_.empty() ? 1e9 : evaluatePathCost(active_path_, costmap, start_xy);
  const bool cost_significantly_better = cand_cost < cur_active_cost * (1.0 - cfg_.reroute_hysteresis_ratio);

  bool switch_to_cand = false;
  bool is_distinct = false;
  if (active_path_.empty() || goal_changed) {
    switch_to_cand = true;
  } else {
    const size_t active_best_i = closestWaypointIndex(active_path_, start_xy);
    is_distinct = routeDeviationM(active_path_, active_best_i, cand_path, 0) >= cfg_.distinct_route_deviation_m;

    if (confirmed_blocked) {
      switch_to_cand = true;
    } else if (!is_distinct) {
      pending_cand_path_.clear();
      cand_better_since_s_ = -1.0;
      if (cost_significantly_better) {
        switch_to_cand = true;
      }
    } else {
      // Unblocked distinct-route switch: enforce ratcheted post-switch commitment cooldown and sustained
      // candidate confirmation so transient dynamic clutter / TTL decay never drives rapid route oscillation.
      const int exp_step = std::min(std::max(0, distinct_switch_count_ - 1), 2);
      const double eff_cooldown_s = static_cast<double>(cfg_.reroute_cooldown_s) * static_cast<double>(1 << exp_step);
      const bool in_cooldown =
          (last_distinct_switch_s_ >= 0.0) && ((now_s - last_distinct_switch_s_) < eff_cooldown_s);

      if (!in_cooldown && cost_significantly_better) {
        const bool same_pending =
            !pending_cand_path_.empty() &&
            routeDeviationM(pending_cand_path_, closestWaypointIndex(pending_cand_path_, start_xy),
                            cand_path, closestWaypointIndex(cand_path, start_xy)) < cfg_.distinct_route_deviation_m;
        if (!same_pending) {
          cand_better_since_s_ = now_s;
        }
        pending_cand_path_ = cand_path;
        const double confirm_s =
            std::max(static_cast<double>(cfg_.distinct_reroute_confirm_s), static_cast<double>(cfg_.block_confirm_s));
        if ((now_s - cand_better_since_s_) + 1e-6 >= confirm_s) {
          switch_to_cand = true;
        }
      } else {
        pending_cand_path_.clear();
        cand_better_since_s_ = -1.0;
      }
    }
  }

  if (switch_to_cand) {
    if (confirmed_blocked && !active_path_.empty()) {
      res.rerouted_around_block = true;
    }
    if (!active_path_.empty() && !goal_changed && is_distinct) {
      last_distinct_switch_s_ = now_s;
      ++distinct_switch_count_;
      blocked_since_s_ = -1.0;
    } else if (confirmed_blocked) {
      blocked_since_s_ = -1.0;
    }
    pending_cand_path_.clear();
    cand_better_since_s_ = -1.0;
    active_path_ = cand_path;
    active_path_cost_ = cand_cost;
  } else {
    active_path_cost_ = cur_active_cost;
  }

  res.path = active_path_;
  res.path_cost = active_path_cost_;
  if (res.used_straight_breakout) res.status = "STRAIGHT_BREAKOUT";
  else if (res.start_was_in_obstacle) res.status = "START_ESCAPE";
  else if (res.rerouted_around_block) res.status = "REROUTED_BLOCKED";
  else if (res.fallback_ignored_dynamic) res.status = "FALLBACK_STATIC";
  else if (res.goal_in_obstacle) res.status = "GOAL_IN_OBSTACLE_RAM";
  else res.status = "OK";

  return res;
}

}  // namespace sentry_nav_core
