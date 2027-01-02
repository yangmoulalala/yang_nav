#include "sentry_nav_core/always_plan_astar.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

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
  float best_d2 = std::numeric_limits<float>::infinity();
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
      // Strictly forbid shortcutting across hard-safety obstacles (TERRAIN_HARD_FORBIDDEN / cliffs / outer border)
      if (costmap.isCellHardSafetyOccupied(c, r)) return false;
      if (!allow_static_obs && costmap.isCellStaticBaseOccupied(c, r)) return false;
      if (!ignore_dynamic && costmap.isCellDynamicOccupied(c, r)) return false;
      if (!allow_nogo && costmap.isCellSoftNoGo(c, r)) return false;
      if (!allow_tactical && costmap.tacticalMask().isMasked(c, r)) return false;
    } else if (costmap.usesPrior()) {
      return false;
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
// Strictly forbids smoothing any point or midpoint into hard_safety_occ.
void smoothPathConvexEsdf(std::vector<Eigen::Vector2f>& pts,
                          const LocalCostmap& costmap,
                          bool ignore_dynamic,
                          float target_clearance_m,
                          int num_iters,
                          float resample_step_m,
                          bool strict_inward_slack = false) {
  if (pts.size() < 3 || num_iters <= 0) return;

  const float r_circ_plus_006 = 0.5f * std::sqrt(2.0f) * costmap.chassisWidth() + 0.06f;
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
      if (costmap.isCellHardSafetyOccupied(c, r)) return false;
      if (!allow_static_obs[i] && costmap.isCellStaticBaseOccupied(c, r)) return false;
      if (!ignore_dynamic && costmap.isCellDynamicOccupied(c, r)) return false;
      if (!allow_nogo[i] && costmap.isCellSoftNoGo(c, r)) return false;
      if (!allow_tact[i] && costmap.tacticalMask().isMasked(c, r)) return false;
    } else if (costmap.usesPrior()) {
      return false;
    }
    const Eigen::Vector2f m_prev = 0.5f * (cand + pts[i - 1]);
    const Eigen::Vector2f m_next = 0.5f * (cand + pts[i + 1]);
    if (costmap.worldToCell(m_prev.x(), m_prev.y(), c, r)) {
      if (costmap.isCellHardSafetyOccupied(c, r)) return false;
      if (!allow_static_obs[i] && !allow_static_obs[i - 1] && costmap.isCellStaticBaseOccupied(c, r)) {
        return false;
      }
    } else if (costmap.usesPrior()) {
      return false;
    }
    if (costmap.worldToCell(m_next.x(), m_next.y(), c, r)) {
      if (costmap.isCellHardSafetyOccupied(c, r)) return false;
      if (!allow_static_obs[i] && !allow_static_obs[i + 1] && costmap.isCellStaticBaseOccupied(c, r)) {
        return false;
      }
    } else if (costmap.usesPrior()) {
      return false;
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
      // Keep points inside obstacles monotonic outward only; tighten inward slack on narrow cells
      // (d < r_circ + 0.06m) so smoothing never pulls waypoints into higher-cost wall bands.
      const float cur_sd = costmap.planningSignedDistance(pts[i].x(), pts[i].y(), ignore_dynamic);
      const float inward_slack = (strict_inward_slack || orig_sd[i] < r_circ_plus_006) ? 0.002f : 0.02f;
      const float min_sd = (orig_sd[i] <= 0.05f)
                               ? cur_sd
                               : (std::min(orig_sd[i], target_clearance_m) - inward_slack);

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

enum CoarseFlags : uint8_t {
  kCoarseHard = 1u << 0,
  kCoarseStatic = 1u << 1,
  kCoarseFused = 1u << 2,
  kCoarseDynOrTact = 1u << 3,
  kCoarseNarrowWall = 1u << 4,
};

}  // namespace

void AlwaysPlanAStar::resetRerouteState() {
  active_path_.clear();
  active_path_cost_ = 1e9;
  active_path_reached_goal_ = false;
  blocked_since_s_ = -1.0;
  pending_cand_path_.clear();
  cand_better_since_s_ = -1.0;
  last_distinct_switch_s_ = -1.0;
  distinct_switch_count_ = 0;
  has_last_blocked_xy_ = false;
  last_blocked_xy_.setZero();
}

Eigen::Vector2f AlwaysPlanAStar::projectGoalFromHardSafety(const Eigen::Vector2f& start_xy,
                                                           const Eigen::Vector2f& goal_xy,
                                                           const LocalCostmap& costmap,
                                                           bool& projected) const {
  projected = false;
  const int w = costmap.width();
  const int h = costmap.height();
  if (w <= 0 || h <= 0) return goal_xy;

  if (!goal_xy.allFinite()) {
    projected = true;
    const float cx = costmap.originX() + 0.5f * w * costmap.resolution();
    const float cy = costmap.originY() + 0.5f * h * costmap.resolution();
    return start_xy.allFinite() ? start_xy : Eigen::Vector2f(cx, cy);
  }

  int gc = 0, gr = 0;
  const bool in_grid = costmap.worldToCell(goal_xy.x(), goal_xy.y(), gc, gr);
  if (!in_grid) {
    const float fx = std::floor((goal_xy.x() - costmap.originX()) / costmap.resolution());
    const float fy = std::floor((goal_xy.y() - costmap.originY()) / costmap.resolution());
    gc = static_cast<int>(std::clamp(std::isfinite(fx) ? fx : 0.0f, 0.0f, static_cast<float>(w - 1)));
    gr = static_cast<int>(std::clamp(std::isfinite(fy) ? fy : 0.0f, 0.0f, static_cast<float>(h - 1)));
  }

  if (in_grid && !costmap.isCellHardSafetyOccupied(gc, gr)) {
    return goal_xy;
  }

  // BFS outward from clamped (gc, gr) to nearest valid arena cell (!hard_safety_occ),
  // preferring free (!static_base_occ && !occupied) cells with safe hard-safety margin.
  projected = true;
  const size_t n = static_cast<size_t>(w) * static_cast<size_t>(h);
  const float half_w = 0.5f * costmap.chassisWidth();
  const int max_cells = std::max(8, static_cast<int>(std::ceil(cfg_.goal_project_max_radius_m / costmap.resolution())));
  const int hard_cap_rings = std::max(max_cells * 2, std::min(w, h));

  std::vector<uint8_t> local_vis;
  uint32_t cur_stamp = 0;
  if (cfg_.reuse_search_buffers) {
    if (seen_stamp_buf_.size() != n) {
      g_score_buf_.resize(n);
      parent_buf_.resize(n);
      seen_stamp_buf_.assign(n, 0);
      closed_stamp_buf_.assign(n, 0);
      cell_cost_buf_.resize(n);
      cell_cost_stamp_buf_.assign(n, 0);
      search_stamp_ = 0;
      cost_stamp_ = 0;
    }
    if (++search_stamp_ == 0) {
      std::fill(seen_stamp_buf_.begin(), seen_stamp_buf_.end(), 0);
      std::fill(closed_stamp_buf_.begin(), closed_stamp_buf_.end(), 0);
      search_stamp_ = 1;
    }
    cur_stamp = search_stamp_;
  } else {
    local_vis.assign(n, 0);
  }

  auto isVisited = [&](size_t idx) -> bool {
    return cfg_.reuse_search_buffers ? (seen_stamp_buf_[idx] == cur_stamp) : (local_vis[idx] != 0);
  };
  auto markVisited = [&](size_t idx) {
    if (cfg_.reuse_search_buffers) seen_stamp_buf_[idx] = cur_stamp;
    else local_vis[idx] = 1;
  };

  struct BfsNode {
    int c;
    int r;
    int ring;
  };
  std::vector<BfsNode> q;
  q.reserve(4096);
  q.push_back({gc, gr, 0});
  markVisited(static_cast<size_t>(gr) * static_cast<size_t>(w) + static_cast<size_t>(gc));

  static constexpr int kDx[4] = {1, -1, 0, 0};
  static constexpr int kDy[4] = {0, 0, 1, -1};

  int found_tier1_ring = -1;
  bool has_tier1 = false;
  float best_t1_score = std::numeric_limits<float>::infinity();
  Eigen::Vector2f best_t1_xy = goal_xy;

  int found_tier2_ring = -1;
  bool has_tier2 = false;
  float best_t2_score = std::numeric_limits<float>::infinity();
  Eigen::Vector2f best_t2_xy = goal_xy;

  bool has_tier3 = false;
  float best_t3_sd = -std::numeric_limits<float>::infinity();
  Eigen::Vector2f best_t3_xy = goal_xy;

  const Eigen::Vector2f ref_start = start_xy.allFinite() ? start_xy : goal_xy;
  size_t head = 0;
  while (head < q.size()) {
    const BfsNode cur = q[head++];
    if (found_tier1_ring >= 0 && cur.ring > found_tier1_ring + 3) break;
    if (!has_tier1 && cur.ring > max_cells && (has_tier2 || has_tier3)) break;
    if (found_tier2_ring >= 0 && !has_tier1 && cur.ring > std::max(max_cells, found_tier2_ring + 4)) break;

    if (!costmap.isCellHardSafetyOccupied(cur.c, cur.r)) {
      float wx = 0.f, wy = 0.f;
      costmap.cellToWorld(cur.c, cur.r, wx, wy);
      const Eigen::Vector2f cand(wx, wy);
      const float hsd = costmap.hardSafetySignedDistance(wx, wy);
      const bool static_free = !costmap.isCellStaticBaseOccupied(cur.c, cur.r);
      const bool full_free = static_free && !costmap.isCellOccupied(cur.c, cur.r, false);
      const float psd = full_free ? costmap.planningSignedDistance(wx, wy, false) : -1.0f;

      if (full_free && hsd >= half_w + 0.04f && psd >= half_w) {
        if (found_tier1_ring < 0) found_tier1_ring = cur.ring;
        const float score = static_cast<float>(cur.ring) * costmap.resolution() * 0.4f + (cand - ref_start).norm();
        if (score < best_t1_score) {
          best_t1_score = score;
          best_t1_xy = cand;
          has_tier1 = true;
        }
      } else if (!has_tier1 && static_free) {
        if (found_tier2_ring < 0) found_tier2_ring = cur.ring;
        const float score = static_cast<float>(cur.ring) * costmap.resolution() * 0.5f +
                            0.5f * (cand - ref_start).norm() - std::min(hsd, 0.5f);
        if (score < best_t2_score) {
          best_t2_score = score;
          best_t2_xy = cand;
          has_tier2 = true;
        }
      } else if (!has_tier1 && !has_tier2 && hsd > best_t3_sd) {
        best_t3_sd = hsd;
        best_t3_xy = cand;
        has_tier3 = true;
      }
    }

    if (cur.ring >= hard_cap_rings) continue;
    for (int k = 0; k < 4; ++k) {
      const int nc = cur.c + kDx[k];
      const int nr = cur.r + kDy[k];
      if (nc < 0 || nc >= w || nr < 0 || nr >= h) continue;
      const size_t nidx = static_cast<size_t>(nr) * static_cast<size_t>(w) + static_cast<size_t>(nc);
      if (!isVisited(nidx)) {
        markVisited(nidx);
        q.push_back({nc, nr, cur.ring + 1});
      }
    }
  }

  if (has_tier1) return best_t1_xy;
  if (has_tier2) return best_t2_xy;
  if (has_tier3) return best_t3_xy;
  float fx = 0.f, fy = 0.f;
  costmap.cellToWorld(gc, gr, fx, fy);
  return Eigen::Vector2f(fx, fy);
}

double AlwaysPlanAStar::evaluatePathCost(const std::vector<Eigen::Vector2f>& path,
                                         const LocalCostmap& costmap,
                                         const Eigen::Vector2f& robot_xy,
                                         bool ignore_dynamic) const {
  if (path.size() < 2) return 1e9;
  const size_t best_i = closestWaypointIndex(path, robot_xy);
  const LocalCostmap::CostView cv = costmap.makeCostView(ignore_dynamic);
  const int w = costmap.width();
  const float res = std::max(0.02f, costmap.resolution());
  const float step = std::max(0.03f, 0.5f * res);

  auto evalPointCost = [&](const Eigen::Vector2f& p) -> float {
    int c = 0, r = 0;
    if (costmap.worldToCell(p.x(), p.y(), c, r)) {
      return cv.cellCost(c, r, static_cast<size_t>(r) * static_cast<size_t>(w) + static_cast<size_t>(c));
    }
    return costmap.usesPrior() ? 7000.0f : cv.unknown_cell_cost;
  };

  auto integrateSegment = [&](const Eigen::Vector2f& a, const Eigen::Vector2f& b) -> double {
    const Eigen::Vector2f d = b - a;
    const float len = d.norm();
    if (len < 1e-5f) return 0.0;
    if (len <= 1.25f * res) {
      return static_cast<double>(len) * static_cast<double>(evalPointCost(b));
    }
    const int n_steps = std::max(1, static_cast<int>(std::ceil(len / step)));
    const float sub_len = len / static_cast<float>(n_steps);
    double acc = 0.0;
    for (int s = 1; s <= n_steps; ++s) {
      const Eigen::Vector2f p = a + (static_cast<float>(s) / static_cast<float>(n_steps)) * d;
      acc += static_cast<double>(sub_len) * static_cast<double>(evalPointCost(p));
    }
    return acc;
  };

  double total = integrateSegment(robot_xy, path[best_i]);
  for (size_t i = best_i; i + 1 < path.size(); ++i) {
    total += integrateSegment(path[i], path[i + 1]);
  }
  return total;
}

bool AlwaysPlanAStar::isPathBlockedByDynamic(const std::vector<Eigen::Vector2f>& path,
                                             const LocalCostmap& costmap,
                                             const Eigen::Vector2f& robot_xy,
                                             Eigen::Vector2f* first_blocked_xy) const {
  if (path.size() < 2) return false;
  // Find closest waypoint on active path, then scan ahead 4.5m for dynamic blockage
  // (using CostView::isPlanningBlocked so tunnel-center enemy blocks trigger while drifted wall grazes do not).
  const LocalCostmap::CostView cv = costmap.makeCostView(/*ignore_dynamic=*/false);
  const int w = costmap.width();
  const size_t best_i = closestWaypointIndex(path, robot_xy);
  float ahead = 0.0f;
  int dyn_hits = 0;
  Eigen::Vector2f first_hit = Eigen::Vector2f::Zero();
  for (size_t i = best_i; i < path.size() && ahead < 4.5f; ++i) {
    if (i > best_i) ahead += (path[i] - path[i - 1]).norm();
    int c = 0, r = 0;
    if (costmap.worldToCell(path[i].x(), path[i].y(), c, r)) {
      const size_t idx = static_cast<size_t>(r) * static_cast<size_t>(w) + static_cast<size_t>(c);
      if (!cv.isStaticBaseOcc(idx) && cv.isPlanningBlocked(idx)) {
        if (dyn_hits == 0) first_hit = path[i];
        if (++dyn_hits >= 2) {
          if (first_blocked_xy) *first_blocked_xy = first_hit;
          return true;
        }
      }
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
      int cc = 0, cr = 0;
      const bool cand_hard = costmap.worldToCell(cand.x(), cand.y(), cc, cr)
                                 ? costmap.isCellHardSafetyOccupied(cc, cr)
                                 : costmap.usesPrior();
      if (!cand_hard &&
          costmap.signedDistance(cand.x(), cand.y()) >= costmap.signedDistance(thin[i].x(), thin[i].y()) - 0.02f) {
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

  const float r_circ_plus_006 = 0.5f * std::sqrt(2.0f) * costmap.chassisWidth() + 0.06f;
  // Keep open-space DP/smoothing near the outer inflation edge (inflation_radius - 0.08m ≈ 0.57m, where
  // cellCost <= 1.31/m) so corners get ~10cm of smooth Bezier fillet freedom without dragging d>=0.65m paths
  // into the steeper inner band and inflating evaluatePathCost!
  const float eff_target_clearance =
      std::max(cfg_.simplify_min_clearance_m, costmap.inflationRadius() - 0.08f);

  // 1. ESDF-safe Douglas-Peucker + Directed Chord Pull-Tight (strictly hard-safety-preserving)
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
      const float slack = (sub_min_sd < r_circ_plus_006) ? 0.002f : 0.015f;
      const float req_sd = std::min(sub_min_sd, eff_target_clearance) - slack;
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

    // Directed Line-of-Sight chord shortcut with ESDF & hard-safety check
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
        const float slack = (sub_min_sd < r_circ_plus_006) ? 0.002f : 0.015f;
        const float req_sd = std::min(sub_min_sd, eff_target_clearance) - slack;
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
                         eff_target_clearance,
                         cfg_.curve_smooth_iters,
                         cfg_.resample_step_m);
  }

  // 3. Explicit monotonic cost & safety-band guard (RC3):
  //    Never allow post-processing to inflate path cost by >2% or push interior clearance into a worse safety band.
  const float half_w = 0.5f * costmap.chassisWidth();
  const float half_w_pinch = half_w + 0.035f;
  auto safetyBand = [&](float d) -> int {
    if (d < 0.0f) return 0;
    if (d < half_w) return 1;
    if (d < half_w_pinch) return 2;
    if (d < r_circ_plus_006) return 3;
    return 4;
  };
  auto evalMinInteriorEsdf = [&](const std::vector<Eigen::Vector2f>& p) -> float {
    float min_d = 1e9f;
    bool any_int = false;
    for (const auto& pt : p) {
      if ((pt - raw_path.front()).norm() <= 0.15f || (pt - raw_path.back()).norm() <= 0.15f) continue;
      min_d = std::min(min_d, costmap.planningSignedDistance(pt.x(), pt.y(), ignore_dynamic));
      any_int = true;
    }
    if (!any_int) {
      for (const auto& pt : p) {
        min_d = std::min(min_d, costmap.planningSignedDistance(pt.x(), pt.y(), ignore_dynamic));
      }
    }
    return min_d;
  };

  const double raw_eval_cost = evaluatePathCost(raw_path, costmap, raw_path.front(), ignore_dynamic);
  const float raw_min_esdf = evalMinInteriorEsdf(raw_path);
  const int raw_band = safetyBand(raw_min_esdf);
  const double max_allowed_cost = raw_eval_cost * 1.02 + 1e-3;

  auto isAcceptable = [&](const std::vector<Eigen::Vector2f>& cand, double& cand_cost_out) -> bool {
    cand_cost_out = evaluatePathCost(cand, costmap, raw_path.front(), ignore_dynamic);
    if (cand_cost_out > max_allowed_cost) return false;
    const float cand_min_esdf = evalMinInteriorEsdf(cand);
    const int cand_band = safetyBand(cand_min_esdf);
    if (cand_band < std::min(raw_band, 3)) return false;
    if (raw_min_esdf < r_circ_plus_006 && cand_min_esdf < raw_min_esdf - 0.015f) return false;
    return true;
  };

  double resampled_cost = 1e9;
  if (isAcceptable(resampled, resampled_cost)) {
    out_path = std::move(resampled);
    return;
  }

  // Fallback 1: Smooth the resampled raw A* polyline directly while preserving full inflation clearance
  // (keeps open-space corners smoothly rounded while strictly preventing >2% cost inflation).
  if (cfg_.enable_curve_smooth) {
    std::vector<Eigen::Vector2f> smoothed_raw = resampleUniform(raw_path, cfg_.resample_step_m);
    if (smoothed_raw.size() >= 3) {
      smoothPathConvexEsdf(smoothed_raw, costmap, ignore_dynamic,
                           eff_target_clearance,
                           cfg_.curve_smooth_iters,
                           cfg_.resample_step_m,
                           /*strict_inward_slack=*/false);
      double sm_raw_cost = 1e9;
      if (isAcceptable(smoothed_raw, sm_raw_cost)) {
        out_path = std::move(smoothed_raw);
        return;
      }
    }
  }

  // Fallback 2: Lightly simplified skeleton (before curve smoothing) if within guard.
  if (cfg_.enable_dp_hypot_simplify) {
    std::vector<Eigen::Vector2f> skel_res = resampleUniform(skeleton, cfg_.resample_step_m);
    double skel_cost = 1e9;
    if (isAcceptable(skel_res, skel_cost)) {
      out_path = std::move(skel_res);
      return;
    }
  }

  // Fallback 3: Pre-smoothed resampled raw A* polyline (or raw_path directly if lower cost).
  std::vector<Eigen::Vector2f> raw_res = resampleUniform(raw_path, cfg_.resample_step_m);
  const double raw_res_cost = evaluatePathCost(raw_res, costmap, raw_path.front(), ignore_dynamic);
  out_path = (raw_res_cost <= max_allowed_cost) ? std::move(raw_res) : raw_path;
}

bool AlwaysPlanAStar::runAStar(const Eigen::Vector2f& start_xy,
                               const Eigen::Vector2f& goal_xy,
                               const LocalCostmap& costmap,
                               bool ignore_dynamic,
                               const TerrainGrid* prior_terrain,
                               std::vector<Eigen::Vector2f>& out_path,
                               double& out_cost,
                               bool& out_reached_goal) const {
  out_path.clear();
  out_cost = 1e9;
  out_reached_goal = false;
  const int w = costmap.width();
  const int h = costmap.height();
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
    out_reached_goal = true;
    return true;
  }

  const size_t n = static_cast<size_t>(w) * static_cast<size_t>(h);
  const LocalCostmap::CostView cv = costmap.makeCostView(ignore_dynamic);
  const bool has_hard_safety = (cv.hard_safety_occ != nullptr && cv.hard_safety_esdf != nullptr);

  auto isHardSafety = [&](size_t idx) -> bool {
    return has_hard_safety && (cv.hard_safety_occ[idx] != 0);
  };

  static constexpr int dc[8] = {1, -1, 0, 0, 1, 1, -1, -1};
  static constexpr int dr[8] = {0, 0, 1, -1, 1, -1, 1, -1};
  static constexpr float step_len[8] = {1.0f, 1.0f, 1.0f, 1.0f, 1.41421356f, 1.41421356f, 1.41421356f, 1.41421356f};

  const int32_t start_idx = sr * w + sc;
  const int32_t goal_idx = gr * w + gc;

  // Exact 8-connected octile heuristic (branchless, zero sqrt/hypot)
  auto octileHeur = [](int c, int r, int tc, int tr) -> float {
    const int dx = c > tc ? (c - tc) : (tc - c);
    const int dy = r > tr ? (r - tr) : (tr - r);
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

  // 1. Occupied-goal fast path (ONLY for soft obstacles/enemies inside valid arena floor, NEVER across hard_safety_occ!):
  //    Bounded reverse Dijkstra outward from goal_idx through blocked cells and increasing-ESDF halo to low-cost free ring B.
  bool has_obs_entry = false;
  float min_any_free_dist = std::numeric_limits<float>::infinity();
  float min_clear_entry_dist = std::numeric_limits<float>::infinity();
  uint32_t ostamp = 0;
  std::vector<int32_t> obs_entry_cells;

  if (!isHardSafety(static_cast<size_t>(goal_idx)) && cv.isPlanningBlocked(static_cast<size_t>(goal_idx))) {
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
      if (!cur_blocked && cur_esdf >= cv.r_circ_plus_006) continue;

      const int cc = cur.idx % w;
      const int cr = cur.idx / w;
      for (int k = 0; k < 8; ++k) {
        const int nc = cc + dc[k];
        const int nr = cr + dr[k];
        if (nc < 0 || nc >= w || nr < 0 || nr >= h) continue;
        const int32_t nidx = nr * w + nc;
        if (obs_closed_stamp_buf_[nidx] == ostamp) continue;
        // Strictly forbid reverse Dijkstra from peeling across hard_safety_occ (cliffs / forbidden / outer wall)!
        if (isHardSafety(static_cast<size_t>(nidx))) continue;
        if (k >= 4) {
          const size_t side1 = static_cast<size_t>(cr) * static_cast<size_t>(w) + static_cast<size_t>(nc);
          const size_t side2 = static_cast<size_t>(nr) * static_cast<size_t>(w) + static_cast<size_t>(cc);
          if (isHardSafety(side1) && isHardSafety(side2)) continue;
        }

        const bool next_blocked = cv.isPlanningBlocked(static_cast<size_t>(nidx));
        if (!cur_blocked && next_blocked) continue;

        const float next_esdf = next_blocked ? -1e6f : cv.planningEsdf(static_cast<size_t>(nidx));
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
          if (obs_entry_stamp_buf_[nidx] != ostamp) {
            obs_entry_stamp_buf_[nidx] = ostamp;
            obs_entry_cells.push_back(nidx);
          }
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

    // If start itself is already inside the same soft obstacle component and closer to goal than escaping outside,
    // trace the shortest direct in-obstacle ramming chain to goal_idx immediately.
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
        out_reached_goal = true;
        return true;
      }
    }
  }
  const float ref_entry_dist = std::isfinite(min_clear_entry_dist) ? min_clear_entry_dist : min_any_free_dist;

  // 2. Level 0 — Exact Complete Coarse Topological Search (2x2 downsampled 0.10m grid, ZERO wall-clock fuse)
  const bool use_coarse_hierarchy = (w >= 16 && h >= 16);
  const int cw = (w + 1) >> 1;
  const int ch = (h + 1) >> 1;
  const size_t cn = static_cast<size_t>(cw) * static_cast<size_t>(ch);

  bool coarse_reached_goal = false;
  bool coarse_saw_dyn_or_tact = false;
  bool coarse_saw_narrow_wall = false;
  std::vector<int32_t> coarse_path_cidx;
  uint32_t active_corridor_stamp = 0;

  // Local coarse corridor mask fallback when reuse_search_buffers == false
  std::vector<uint32_t> local_corridor_stamp_buf;

  if (use_coarse_hierarchy) {
    const int csc = sc >> 1;
    const int csr = sr >> 1;
    const int cgc = gc >> 1;
    const int cgr = gr >> 1;
    const int32_t start_cidx = csr * cw + csc;
    const int32_t goal_cidx = cgr * cw + cgc;

    if (start_cidx == goal_cidx) {
      coarse_reached_goal = true;
      coarse_path_cidx.push_back(start_cidx);
    } else {
      std::vector<float> lc_g;
      std::vector<int32_t> lc_parent;
      std::vector<uint32_t> lc_seen;
      std::vector<uint32_t> lc_closed;
      std::vector<float> lc_cost;
      std::vector<uint8_t> lc_flags;
      std::vector<float> lc_hard_esdf;
      std::vector<uint32_t> lc_eval;
      std::vector<float> lc_obs_dist;
      std::vector<uint32_t> lc_obs_stamp;

      uint32_t cs_stamp = 1;
      uint32_t ce_stamp = 1;
      uint32_t co_stamp = 1;

      if (cfg_.reuse_search_buffers) {
        if (coarse_g_buf_.size() != cn) {
          coarse_g_buf_.resize(cn);
          coarse_parent_buf_.resize(cn);
          coarse_seen_stamp_buf_.assign(cn, 0);
          coarse_closed_stamp_buf_.assign(cn, 0);
          coarse_cost_buf_.resize(cn);
          coarse_flags_buf_.resize(cn);
          coarse_hard_esdf_buf_.resize(cn);
          coarse_eval_stamp_buf_.assign(cn, 0);
          coarse_obs_entry_dist_buf_.resize(cn);
          coarse_obs_entry_stamp_buf_.assign(cn, 0);
          coarse_corridor_stamp_buf_.assign(cn, 0);
          coarse_search_stamp_ = 0;
          coarse_eval_stamp_ = 0;
          coarse_obs_stamp_ = 0;
          corridor_stamp_ = 0;
        }
        if (++coarse_search_stamp_ == 0) {
          std::fill(coarse_seen_stamp_buf_.begin(), coarse_seen_stamp_buf_.end(), 0);
          std::fill(coarse_closed_stamp_buf_.begin(), coarse_closed_stamp_buf_.end(), 0);
          coarse_search_stamp_ = 1;
        }
        if (++coarse_eval_stamp_ == 0) {
          std::fill(coarse_eval_stamp_buf_.begin(), coarse_eval_stamp_buf_.end(), 0);
          coarse_eval_stamp_ = 1;
        }
        if (++coarse_obs_stamp_ == 0) {
          std::fill(coarse_obs_entry_stamp_buf_.begin(), coarse_obs_entry_stamp_buf_.end(), 0);
          coarse_obs_stamp_ = 1;
        }
        cs_stamp = coarse_search_stamp_;
        ce_stamp = coarse_eval_stamp_;
        co_stamp = coarse_obs_stamp_;
      } else {
        lc_g.resize(cn);
        lc_parent.resize(cn);
        lc_seen.assign(cn, 0);
        lc_closed.assign(cn, 0);
        lc_cost.resize(cn);
        lc_flags.resize(cn);
        lc_hard_esdf.resize(cn);
        lc_eval.assign(cn, 0);
        lc_obs_dist.resize(cn);
        lc_obs_stamp.assign(cn, 0);
      }

      std::vector<float>& cg = cfg_.reuse_search_buffers ? coarse_g_buf_ : lc_g;
      std::vector<int32_t>& cparent = cfg_.reuse_search_buffers ? coarse_parent_buf_ : lc_parent;
      std::vector<uint32_t>& cseen = cfg_.reuse_search_buffers ? coarse_seen_stamp_buf_ : lc_seen;
      std::vector<uint32_t>& cclosed = cfg_.reuse_search_buffers ? coarse_closed_stamp_buf_ : lc_closed;
      std::vector<float>& ccost = cfg_.reuse_search_buffers ? coarse_cost_buf_ : lc_cost;
      std::vector<uint8_t>& cflags = cfg_.reuse_search_buffers ? coarse_flags_buf_ : lc_flags;
      std::vector<float>& chard_esdf = cfg_.reuse_search_buffers ? coarse_hard_esdf_buf_ : lc_hard_esdf;
      std::vector<uint32_t>& ceval = cfg_.reuse_search_buffers ? coarse_eval_stamp_buf_ : lc_eval;
      std::vector<float>& cobs_dist = cfg_.reuse_search_buffers ? coarse_obs_entry_dist_buf_ : lc_obs_dist;
      std::vector<uint32_t>& cobs_stamp = cfg_.reuse_search_buffers ? coarse_obs_entry_stamp_buf_ : lc_obs_stamp;

      if (has_obs_entry) {
        for (int32_t fidx : obs_entry_cells) {
          const int fc = fidx % w;
          const int fr = fidx / w;
          const int32_t cidx = (fr >> 1) * cw + (fc >> 1);
          const float fd = obs_dist_buf_[fidx];
          if (cobs_stamp[cidx] != co_stamp || fd < cobs_dist[cidx]) {
            cobs_stamp[cidx] = co_stamp;
            cobs_dist[cidx] = fd;
          }
        }
      }

      const bool start_fine_hard = isHardSafety(static_cast<size_t>(start_idx));
      const bool goal_fine_hard = isHardSafety(static_cast<size_t>(goal_idx));
      const bool start_fine_blocked = cv.isPlanningBlocked(static_cast<size_t>(start_idx));
      const bool goal_fine_blocked = cv.isPlanningBlocked(static_cast<size_t>(goal_idx));
      const bool goal_fine_static = cv.isStaticBaseOcc(static_cast<size_t>(goal_idx));

      // Wall-tight 2x2 supercell evaluation:
      // - ANY hard_safety subcell marks kCoarseHard (except start/goal when the exact fine cell is safe).
      // - ANY static/dynamic/nogo/tactical subcell takes MAX subcell cost -> zero tunneling across even 1-cell walls!
      // - When ALL 4 subcells are completely hazard-free, takes MIN subcell cost -> preserves 0.80m corridor centerlines!
      auto evalCoarse = [&](int cx, int cy, int32_t cidx) {
        if (ceval[cidx] == ce_stamp) return;
        ceval[cidx] = ce_stamp;

        const int fx0 = cx << 1;
        const int fy0 = cy << 1;
        const int fx1 = std::min(fx0 + 1, w - 1);
        const int fy1 = std::min(fy0 + 1, h - 1);

        int hard_cnt = 0;
        int static_cnt = 0;
        int blocked_cnt = 0;
        int nogo_cnt = 0;
        int tact_cnt = 0;
        int fused_cnt = 0;
        int dyn_cnt = 0;
        int aligned_cnt = 0;
        float max_hard_esdf = -1e6f;
        float min_cost = std::numeric_limits<float>::infinity();
        float max_cost = 0.0f;

        for (int fy = fy0; fy <= fy1; ++fy) {
          const size_t row_off = static_cast<size_t>(fy) * static_cast<size_t>(w);
          for (int fx = fx0; fx <= fx1; ++fx) {
            const size_t fidx = row_off + static_cast<size_t>(fx);
            if (isHardSafety(fidx)) {
              ++hard_cnt;
              max_hard_esdf = std::max(max_hard_esdf, cv.hard_safety_esdf[fidx]);
            }
            if (cv.isStaticBaseOcc(fidx)) ++static_cnt;
            if (cv.isPlanningBlocked(fidx)) ++blocked_cnt;
            if (cv.soft_nogo[fidx] != 0) ++nogo_cnt;
            if (cv.has_tactical && cv.tactical->isMasked(fx, fy)) ++tact_cnt;
            if (cv.isFusedOcc(fidx)) ++fused_cnt;
            if (!ignore_dynamic && cv.dyn_occ[fidx] != 0) ++dyn_cnt;
            if (cv.aligned_corridor_mask[fidx] != 0) ++aligned_cnt;

            const float fc = getCellCost(fx, fy, static_cast<int32_t>(fidx));
            if (fc < min_cost) min_cost = fc;
            if (fc > max_cost) max_cost = fc;
          }
        }

        uint8_t fl = 0;
        if (hard_cnt > 0 && !(cidx == start_cidx && !start_fine_hard) && !(cidx == goal_cidx && !goal_fine_hard)) {
          fl |= kCoarseHard;
        }
        if (static_cnt > 0 && !(cidx == goal_cidx && !goal_fine_static)) {
          fl |= kCoarseStatic;
        }
        if (fused_cnt > 0) {
          fl |= kCoarseFused;
        }
        const bool is_endpoint = (cidx == start_cidx || cidx == goal_cidx);
        if (!is_endpoint && min_cost < 50.0f &&
            ((dyn_cnt > 0 && blocked_cnt < 4) || (tact_cnt > 0 && tact_cnt < 4))) {
          fl |= kCoarseDynOrTact;
        }
        if (!is_endpoint && min_cost < 50.0f &&
            aligned_cnt > 0 && static_cnt > 0 && static_cnt < 4) {
          fl |= kCoarseNarrowWall;
        }
        cflags[cidx] = fl;
        chard_esdf[cidx] = max_hard_esdf;

        if (cidx == goal_cidx && !goal_fine_blocked) {
          ccost[cidx] = getCellCost(gc, gr, goal_idx);
        } else if (cidx == start_cidx && !start_fine_blocked) {
          ccost[cidx] = getCellCost(sc, sr, start_idx);
        } else if (hard_cnt > 0 || static_cnt > 0 || blocked_cnt > 0 || nogo_cnt > 0 || tact_cnt > 0) {
          ccost[cidx] = max_cost;
        } else {
          ccost[cidx] = min_cost;
        }
      };

      constexpr float kCoarseHeurWeight = 1.25f;
      heap.clear();
      cseen[start_cidx] = cs_stamp;
      cg[start_cidx] = 0.0f;
      cparent[start_cidx] = -1;
      heapPush(heap, octileHeur(csc, csr, cgc, cgr) * kCoarseHeurWeight, start_cidx);

      int coarse_expanded = 0;
      const int max_coarse_exp = static_cast<int>(cn);
      while (!heap.empty() && coarse_expanded < max_coarse_exp) {
        const HeapNode cur = heapPop(heap);
        if (cclosed[cur.idx] == cs_stamp) continue;
        cclosed[cur.idx] = cs_stamp;
        ++coarse_expanded;

        if (cur.idx == goal_cidx) {
          coarse_reached_goal = true;
          break;
        }

        const int cc = cur.idx % cw;
        const int cr = cur.idx / cw;
        evalCoarse(cc, cr, cur.idx);
        if ((cflags[cur.idx] & kCoarseDynOrTact) != 0) {
          coarse_saw_dyn_or_tact = true;
        }
        if ((cflags[cur.idx] & kCoarseNarrowWall) != 0) {
          coarse_saw_narrow_wall = true;
        }
        const bool cur_hard = (cflags[cur.idx] & kCoarseHard) != 0;
        const float cur_hard_esdf = chard_esdf[cur.idx];
        const float g_cur = cg[cur.idx];

        if (has_obs_entry && cobs_stamp[cur.idx] == co_stamp) {
          const float d_entry_c = cobs_dist[cur.idx] * 0.5f;
          const float ref_entry_c = ref_entry_dist * 0.5f;
          const float v_edge = 1.5f * d_entry_c + 10.0f * std::max(0.0f, d_entry_c - ref_entry_c);
          const float tent_goal_g = g_cur + v_edge;
          if (cseen[goal_cidx] != cs_stamp || tent_goal_g < cg[goal_cidx]) {
            cseen[goal_cidx] = cs_stamp;
            cg[goal_cidx] = tent_goal_g;
            cparent[goal_cidx] = cur.idx;
            heapPush(heap, tent_goal_g, goal_cidx);
          }
        }

        for (int k = 0; k < 8; ++k) {
          const int nc = cc + dc[k];
          const int nr = cr + dr[k];
          if (nc < 0 || nc >= cw || nr < 0 || nr >= ch) continue;
          const int32_t nidx = nr * cw + nc;
          if (cclosed[nidx] == cs_stamp) continue;

          evalCoarse(nc, nr, nidx);
          const bool next_hard = (cflags[nidx] & kCoarseHard) != 0;
          // Strictly forbid entering hard_safety_occ from safe space; allow monotonic outward escape if start is inside!
          if (next_hard) {
            if (!cur_hard) continue;
            if (chard_esdf[nidx] < cur_hard_esdf - 0.01f) continue;
          }

          float corner_pen = 0.0f;
          if (k >= 4) {
            const int32_t s1 = cr * cw + nc;
            const int32_t s2 = nr * cw + cc;
            evalCoarse(nc, cr, s1);
            evalCoarse(cc, nr, s2);
            if ((cflags[s1] & kCoarseHard) && (cflags[s2] & kCoarseHard)) continue;
            if ((cflags[s1] & kCoarseStatic) && (cflags[s2] & kCoarseStatic)) {
              corner_pen = 5000.0f;
            } else if (!ignore_dynamic && !cv.uses_prior &&
                       (cflags[s1] & kCoarseFused) && (cflags[s2] & kCoarseFused)) {
              corner_pen = 650.0f;
            }
          }

          const float tent_g = g_cur + step_len[k] * ccost[nidx] + corner_pen;
          if (cseen[nidx] != cs_stamp || tent_g < cg[nidx]) {
            cseen[nidx] = cs_stamp;
            cg[nidx] = tent_g;
            cparent[nidx] = cur.idx;
            heapPush(heap, tent_g + octileHeur(nc, nr, cgc, cgr) * kCoarseHeurWeight, nidx);
          }
        }
      }

      if (coarse_reached_goal) {
        int32_t cur = goal_cidx;
        while (cur >= 0) {
          coarse_path_cidx.push_back(cur);
          if (cur == start_cidx) break;
          cur = cparent[cur];
        }
        std::reverse(coarse_path_cidx.begin(), coarse_path_cidx.end());
      }
    }

    // Stamp O(corridor_area) +-1.3m corridor around the coarse path onto coarse_corridor_stamp_buf_
    if (coarse_reached_goal) {
      std::vector<uint32_t>& corr_buf = cfg_.reuse_search_buffers ? coarse_corridor_stamp_buf_ : local_corridor_stamp_buf;
      if (cfg_.reuse_search_buffers) {
        if (corr_buf.size() != cn) {
          corr_buf.assign(cn, 0);
          corridor_stamp_ = 0;
        }
        if (++corridor_stamp_ == 0) {
          std::fill(corr_buf.begin(), corr_buf.end(), 0);
          corridor_stamp_ = 1;
        }
        active_corridor_stamp = corridor_stamp_;
      } else {
        corr_buf.assign(cn, 0);
        active_corridor_stamp = 1;
      }

      corridor_bfs_q_.clear();
      auto seedCorridor = [&](int32_t cidx) {
        if (cidx >= 0 && static_cast<size_t>(cidx) < cn && corr_buf[cidx] != active_corridor_stamp) {
          corr_buf[cidx] = active_corridor_stamp;
          corridor_bfs_q_.push_back(cidx);
        }
      };
      for (int32_t cidx : coarse_path_cidx) seedCorridor(cidx);
      seedCorridor(start_cidx);
      seedCorridor(goal_cidx);
      for (int32_t fidx : obs_entry_cells) {
        seedCorridor(((fidx / w) >> 1) * cw + ((fidx % w) >> 1));
      }

      // 13 coarse cells at 0.10m = +-1.30m half-width (~2.6m total corridor width)
      const int corr_rings = std::max(6, static_cast<int>(std::ceil(1.30f / (2.0f * std::max(0.02f, costmap.resolution())))));
      size_t head = 0;
      for (int ring = 0; ring < corr_rings && head < corridor_bfs_q_.size(); ++ring) {
        const size_t ring_end = corridor_bfs_q_.size();
        while (head < ring_end) {
          const int32_t cur = corridor_bfs_q_[head++];
          const int cc = cur % cw;
          const int cr = cur / cw;
          for (int k = 0; k < 4; ++k) {
            const int nc = cc + dc[k];
            const int nr = cr + dr[k];
            if (nc < 0 || nc >= cw || nr < 0 || nr >= ch) continue;
            const int32_t nidx = nr * cw + nc;
            if (corr_buf[nidx] != active_corridor_stamp) {
              corr_buf[nidx] = active_corridor_stamp;
              corridor_bfs_q_.push_back(nidx);
            }
          }
        }
      }
    }
  }

  // 3. Level 1 (Fine 0.05m Corridor A*) and Level 2 (Full-Grid Fine 0.05m Rescue Pass)
  //    NO wall-clock fuse! Strictly non-traversable hard_safety_occ (except outward escape when start is inside).
  struct SearchOutcome {
    bool reached_goal = false;
    bool via_obs_entry = false;
    bool hit_interior_static_wall = false;
    int32_t best_reached = -1;
    float best_h = std::numeric_limits<float>::infinity();
    std::vector<Eigen::Vector2f> rev_path;
    double raw_g_cost = 1e9;
  };

  const std::vector<uint32_t>& corr_mask_ref =
      cfg_.reuse_search_buffers ? coarse_corridor_stamp_buf_ : local_corridor_stamp_buf;

  auto runFinePass = [&](float heur_weight,
                         bool compress_corridor_inflation,
                         bool use_corridor_mask,
                         int max_expansions,
                         double max_time_ms = 0.0) -> SearchOutcome {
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
    heapPush(heap, octileHeur(sc, sr, gc, gr) * heur_weight, start_idx);

    SearchOutcome out;
    out.best_reached = start_idx;
    out.best_h = octileHeur(sc, sr, gc, gr);
    bool goal_via_obs_entry = false;
    int expanded = 0;
    const auto t_pass_start = (max_time_ms > 0.0) ? std::chrono::steady_clock::now()
                                                  : std::chrono::steady_clock::time_point{};

    while (!heap.empty() && expanded < max_expansions) {
      if (max_time_ms > 0.0 && (expanded & 511) == 511) {
        const double elapsed_ms =
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_pass_start).count();
        if (elapsed_ms >= max_time_ms) break;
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
      const float h_cur = octileHeur(cc, cr, gc, gr);
      if (h_cur < out.best_h) {
        out.best_h = h_cur;
        out.best_reached = cur.idx;
      }

      const float g_cur = getG(cur.idx);
      const bool cur_hard = isHardSafety(static_cast<size_t>(cur.idx));
      const float cur_hard_esdf = has_hard_safety ? cv.hard_safety_esdf[cur.idx] : 10.0f;

      // Virtual super-goal edge from free obstacle-boundary ring directly into soft-occupied goal_idx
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
        if (use_corridor_mask && corr_mask_ref[(nr >> 1) * cw + (nc >> 1)] != active_corridor_stamp) {
          continue;
        }
        const int32_t nidx = nr * w + nc;
        if (isClosed(nidx)) continue;

        // Strictly non-traversable hard_safety_occ (except monotonic outward escape when start itself is inside!)
        const bool next_hard = isHardSafety(static_cast<size_t>(nidx));
        if (next_hard) {
          if (!cur_hard) continue;
          if (cv.hard_safety_esdf[nidx] < cur_hard_esdf - 0.01f) continue;
        }

        // Prevent 8-connected diagonal corner-cutting across hard-safety / static / no-prior scanned walls
        float corner_pen = 0.0f;
        if (k >= 4) {
          const size_t side1 = static_cast<size_t>(cr) * static_cast<size_t>(w) + static_cast<size_t>(nc);
          const size_t side2 = static_cast<size_t>(nr) * static_cast<size_t>(w) + static_cast<size_t>(cc);
          if (isHardSafety(side1) && isHardSafety(side2)) {
            continue;
          }
          if (cv.isStaticBaseOcc(side1) && cv.isStaticBaseOcc(side2)) {
            corner_pen = 5000.0f;
          } else if (!ignore_dynamic && !cv.uses_prior &&
                     cv.isFusedOcc(side1) && cv.isFusedOcc(side2)) {
            corner_pen = 650.0f;
          }
        }

        float cell_cost = getCellCost(nc, nr, nidx);
        if (compress_corridor_inflation) {
          cell_cost = cv.rescueCellCost(nc, nr, static_cast<size_t>(nidx), cell_cost);
        }
        const float tent_g = g_cur + step_len[k] * cell_cost + corner_pen;
        if (tent_g < getG(nidx)) {
          setGAndParent(nidx, tent_g, cur.idx);
          if (nidx == goal_idx) goal_via_obs_entry = false;
          heapPush(heap, tent_g + octileHeur(nc, nr, gc, gr) * heur_weight, nidx);
        }
      }
    }

    // Reconstruct path and check whether any interior non-start/non-goal static wall was crossed
    const bool start_in_static = cv.isStaticBaseOcc(static_cast<size_t>(start_idx));
    const bool goal_in_static = cv.isStaticBaseOcc(static_cast<size_t>(goal_idx));

    if (out.reached_goal && out.via_obs_entry) {
      const int32_t entry_idx = getParent(goal_idx);
      int32_t cur = entry_idx;
      bool left_start_static = !start_in_static;
      std::vector<int32_t> prefix_cells;
      while (cur >= 0) {
        prefix_cells.push_back(cur);
        if (cur == start_idx) break;
        cur = getParent(cur);
      }
      std::reverse(prefix_cells.begin(), prefix_cells.end());

      out.rev_path.reserve(prefix_cells.size() + 32);
      for (int32_t pidx : prefix_cells) {
        const bool is_st = cv.isStaticBaseOcc(static_cast<size_t>(pidx));
        if (!is_st) left_start_static = true;
        else if (left_start_static) out.hit_interior_static_wall = true;
        float wx = 0.f, wy = 0.f;
        costmap.cellToWorld(pidx % w, pidx / w, wx, wy);
        out.rev_path.emplace_back(wx, wy);
      }

      // Append exact obstacle-interior ramming tail from entry_idx -> ... -> goal_idx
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

      if (compress_corridor_inflation) {
        double prefix_g = 0.0;
        for (size_t i = 1; i < prefix_cells.size(); ++i) {
          const int32_t prev = prefix_cells[i - 1];
          const int32_t pcur = prefix_cells[i];
          const int dc_step = (pcur % w) - (prev % w);
          const int dr_step = (pcur / w) - (prev / w);
          const float sl = (dc_step != 0 && dr_step != 0) ? 1.41421356f : 1.0f;
          prefix_g += static_cast<double>(sl * getCellCost(pcur % w, pcur / w, pcur));
        }
        out.raw_g_cost = prefix_g + tail_g;
      } else {
        out.raw_g_cost = static_cast<double>(getG(entry_idx)) + tail_g;
      }
    } else {
      std::vector<int32_t> cells;
      int32_t cur = out.best_reached;
      while (cur >= 0) {
        cells.push_back(cur);
        if (cur == start_idx) break;
        cur = getParent(cur);
      }
      std::reverse(cells.begin(), cells.end());

      out.rev_path.reserve(cells.size());
      size_t goal_static_start = cells.size();
      if (goal_in_static && out.reached_goal) {
        while (goal_static_start > 0 &&
               cv.isStaticBaseOcc(static_cast<size_t>(cells[goal_static_start - 1]))) {
          --goal_static_start;
        }
      }
      bool left_start_static = !start_in_static;
      double true_g = 0.0;
      for (size_t i = 0; i < cells.size(); ++i) {
        const int32_t idx_i = cells[i];
        const bool is_st = cv.isStaticBaseOcc(static_cast<size_t>(idx_i));
        if (!is_st) left_start_static = true;
        else if (left_start_static && i < goal_static_start) {
          out.hit_interior_static_wall = true;
        }
        float wx = 0.f, wy = 0.f;
        costmap.cellToWorld(idx_i % w, idx_i / w, wx, wy);
        out.rev_path.emplace_back(wx, wy);
        if (compress_corridor_inflation && i > 0) {
          const int32_t prev = cells[i - 1];
          const int dc_step = (idx_i % w) - (prev % w);
          const int dr_step = (idx_i / w) - (prev / w);
          const float sl = (dc_step != 0 && dr_step != 0) ? 1.41421356f : 1.0f;
          true_g += static_cast<double>(sl * getCellCost(idx_i % w, idx_i / w, idx_i));
        }
      }
      out.raw_g_cost = compress_corridor_inflation ? true_g : static_cast<double>(getG(out.best_reached));
    }
    return out;
  };

  SearchOutcome best;
  if (use_coarse_hierarchy && coarse_reached_goal) {
    // Level 1: Exact 0.05m fine A* inside +-1.3m corridor around the complete coarse route (<1.5ms!)
    best = runFinePass(/*heur_weight=*/1.12f,
                       /*compress_corridor_inflation=*/false,
                       /*use_corridor_mask=*/true,
                       /*max_expansions=*/static_cast<int>(n));
  }

  // Level 2: Full-grid fine 0.05m rescue:
  // - Always unbounded (ZERO wall-clock fuse, TRUNC==0!) when tiny grid, coarse/corridor failed to reach goal,
  //   or corridor path crossed an interior static wall.
  // - Also triggered (RC4, expansion-bounded) when Level 0/1 produced a suspicious long detour
  //   (path_len > max(2.0*straight_dist + 8.0, 18.0)) after coarse expanded near dynamic/tactical/narrow cells,
  //   so coarse 2x2 subcell artifacts can never lock fine A* into an inferior homotopy!
  bool suspicious_coarse_detour = false;
  if (use_coarse_hierarchy && best.reached_goal && !best.hit_interior_static_wall &&
      (coarse_saw_dyn_or_tact || coarse_saw_narrow_wall) && best.rev_path.size() >= 2) {
    float best_path_len = 0.0f;
    for (size_t i = 0; i + 1 < best.rev_path.size(); ++i) {
      best_path_len += (best.rev_path[i + 1] - best.rev_path[i]).norm();
    }
    const float straight_dist = (goal_xy - start_xy).norm();
    if (coarse_saw_dyn_or_tact && best_path_len > std::max(2.0f * straight_dist + 8.0f, 18.0f)) {
      suspicious_coarse_detour = true;
    } else if (coarse_saw_narrow_wall && best_path_len > std::max(2.5f * straight_dist + 12.0f, 24.0f)) {
      suspicious_coarse_detour = true;
    }
  }

  if (!best.reached_goal || best.hit_interior_static_wall || suspicious_coarse_detour) {
    const bool tiny_grid = !use_coarse_hierarchy;
    const bool mandatory_rescue = !best.reached_goal || best.hit_interior_static_wall;
    const float rescue_heur = tiny_grid ? 1.15f : (mandatory_rescue ? 1.50f : 1.45f);
    const int rescue_max_exp = mandatory_rescue ? static_cast<int>(n) : std::min(static_cast<int>(n), 8000);
    const double rescue_max_ms = mandatory_rescue ? 0.0 : 3.5;
    SearchOutcome rescue = runFinePass(/*heur_weight=*/rescue_heur,
                                       /*compress_corridor_inflation=*/!tiny_grid,
                                       /*use_corridor_mask=*/false,
                                       /*max_expansions=*/rescue_max_exp,
                                       /*max_time_ms=*/rescue_max_ms);
    const bool rescue_better =
        (rescue.reached_goal && !best.reached_goal) ||
        (rescue.reached_goal && best.reached_goal &&
         ((!rescue.hit_interior_static_wall && best.hit_interior_static_wall) ||
          (rescue.hit_interior_static_wall == best.hit_interior_static_wall &&
           (mandatory_rescue ? (rescue.raw_g_cost < best.raw_g_cost)
                             : (rescue.raw_g_cost < best.raw_g_cost * 0.98))))) ||
        (!best.reached_goal && !rescue.reached_goal && rescue.best_h < best.best_h);
    if (rescue_better) {
      best = std::move(rescue);
    }
  }

  // Defensive coarse-upsampling safeguard (mathematically redundant when Level 1/2 cover coarse cells,
  // kept to guarantee zero regression if coarse found a complete route)
  if (!best.reached_goal && coarse_reached_goal && !coarse_path_cidx.empty()) {
    best.rev_path.clear();
    best.rev_path.reserve(coarse_path_cidx.size() + 2);
    best.rev_path.push_back(start_xy);
    for (int32_t cidx : coarse_path_cidx) {
      const int cx = cidx % cw;
      const int cy = cidx / cw;
      const int fx = std::min((cx << 1), w - 1);
      const int fy = std::min((cy << 1), h - 1);
      float wx = 0.f, wy = 0.f;
      costmap.cellToWorld(fx, fy, wx, wy);
      best.rev_path.emplace_back(wx, wy);
    }
    best.rev_path.push_back(goal_xy);
    best.reached_goal = true;
    best.raw_g_cost = evaluatePathCost(best.rev_path, costmap, start_xy, ignore_dynamic) / std::max(0.02f, costmap.resolution());
  }

  out_reached_goal = best.reached_goal;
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
  const double safe_now_s = std::isfinite(now_s) ? now_s : 0.0;
  const float map_cx = costmap.originX() + 0.5f * costmap.width() * costmap.resolution();
  const float map_cy = costmap.originY() + 0.5f * costmap.height() * costmap.resolution();
  const Eigen::Vector2f safe_start = start_xy.allFinite() ? start_xy : Eigen::Vector2f(map_cx, map_cy);

  // Guard NaN/Inf goals in goal_changed
  const bool raw_goal_finite = goal_xy.allFinite();
  const bool goal_changed = !has_last_goal_ || !raw_goal_finite || (goal_xy - last_goal_).norm() > 0.05f;
  if (goal_changed) {
    resetRerouteState();
    if (raw_goal_finite) {
      has_last_goal_ = true;
      last_goal_ = goal_xy;
    } else {
      has_last_goal_ = false;
    }
  }

  // 1. Check if start is inside obstacle or hard-safety zone
  int sc = 0, sr = 0;
  if (costmap.worldToCell(safe_start.x(), safe_start.y(), sc, sr) &&
      (costmap.isCellOccupied(sc, sr, false) || costmap.isCellHardSafetyOccupied(sc, sr))) {
    res.start_was_in_obstacle = true;
  }

  // 2. Hard-safety vs soft-obstacle goal handling:
  //    - Non-finite / outside arena bounds / inside hard_safety_occ (TERRAIN_HARD_FORBIDDEN / bare cliffs / outer border)
  //      -> project cleanly via BFS to nearest valid arena cell (hard_safety_projected = true, goal_in_obstacle = false).
  //    - Inside valid arena floor & occupied by dynamic enemy or interior physical obstacle (!hard_safety_occ)
  //      -> KEEP direct planning to raw goal_xy with goal_in_obstacle = true (GOAL_IN_OBSTACLE_RAM).
  if (!raw_goal_finite) {
    res.effective_goal = safe_start;
    res.goal_projected = true;
    res.hard_safety_projected = false;
    res.goal_in_obstacle = false;
  } else {
    int gc = 0, gr = 0;
    const bool goal_in_grid = costmap.worldToCell(goal_xy.x(), goal_xy.y(), gc, gr);
    const bool goal_in_hard_safety = !goal_in_grid ? costmap.usesPrior() : costmap.isCellHardSafetyOccupied(gc, gr);
    if (goal_in_hard_safety) {
      bool proj = false;
      res.effective_goal = projectGoalFromHardSafety(safe_start, goal_xy, costmap, proj);
      res.goal_projected = proj;
      res.hard_safety_projected = proj;
      res.goal_in_obstacle = false;
    } else {
      res.effective_goal = goal_xy;
      res.goal_projected = false;
      res.hard_safety_projected = false;
      const float goal_sd = costmap.planningSignedDistance(res.effective_goal.x(), res.effective_goal.y(), false);
      const float half_w = 0.5f * costmap.chassisWidth();
      // Only flag goal_in_obstacle when goal cell is occupied or tighter than aligned chassis half-width
      // (never trigger blind obstacle-ramming for free goals inside valid 0.80m tunnels/corridors or near-wall grazes!).
      if (goal_in_grid &&
          (costmap.isCellStaticBaseOccupied(gc, gr) || costmap.isCellDynamicOccupied(gc, gr) || goal_sd < half_w)) {
        res.goal_in_obstacle = true;
      }
    }
  }

  // 3. Auto-invalidate cooldown & pending reroute timer whenever TacticalBitMask mutates/expires
  //    (ignore no-op empty configure() bumps when activeLayerCount was 0 before and is 0 now).
  const uint64_t cur_tact_ver = costmap.tacticalMask().version();
  const size_t cur_tact_active = costmap.tacticalMask().activeLayerCount();
  const bool tactical_changed =
      has_tactical_version_ && (cur_tact_ver != last_tactical_version_) &&
      (cur_tact_active > 0 || last_tactical_active_count_ > 0);
  has_tactical_version_ = true;
  last_tactical_version_ = cur_tact_ver;
  last_tactical_active_count_ = cur_tact_active;
  if (tactical_changed) {
    pending_cand_path_.clear();
    cand_better_since_s_ = -1.0;
    last_distinct_switch_s_ = -1.0;
    distinct_switch_count_ = 0;
  }

  // 4. Check enemy blocking persistence on active path + handle backward clock rewind
  if (blocked_since_s_ > safe_now_s) blocked_since_s_ = -1.0;
  if (last_distinct_switch_s_ > safe_now_s) {
    last_distinct_switch_s_ = -1.0;
    distinct_switch_count_ = 0;
    pending_cand_path_.clear();
    cand_better_since_s_ = -1.0;
  } else if (cand_better_since_s_ > safe_now_s) {
    pending_cand_path_.clear();
    cand_better_since_s_ = -1.0;
  }

  bool confirmed_blocked = false;
  bool has_blocked_xy = false;
  Eigen::Vector2f blocked_xy = Eigen::Vector2f::Zero();
  if (!active_path_.empty() && isPathBlockedByDynamic(active_path_, costmap, safe_start, &blocked_xy)) {
    has_blocked_xy = true;
    if (blocked_since_s_ < 0.0) blocked_since_s_ = safe_now_s;
    if ((safe_now_s - blocked_since_s_) + 1e-6 >= static_cast<double>(cfg_.block_confirm_s)) {
      confirmed_blocked = true;
    }
  } else {
    blocked_since_s_ = -1.0;
  }

  // 5. Plan with full fused (static + dynamic) costmap
  std::vector<Eigen::Vector2f> cand_path;
  double cand_raw_cost = 1e9;
  bool cand_reached_goal = false;
  bool ok = runAStar(safe_start, res.effective_goal, costmap, /*ignore_dynamic=*/false,
                     prior_terrain, cand_path, cand_raw_cost, cand_reached_goal);

  // Avoid redundant synchronous double-A*: ONLY run ignore_dynamic=true fallback in prior-map mode when
  // primary failed to reach goal OR actually collided with non-goal dynamic obstacles with heavy detour/blockage.
  auto countNonGoalDynamicHits = [&](const std::vector<Eigen::Vector2f>& p) -> int {
    const LocalCostmap::CostView cv_dyn = costmap.makeCostView(/*ignore_dynamic=*/false);
    const int w = costmap.width();
    int hits = 0;
    for (const auto& pt : p) {
      if (res.goal_in_obstacle && (pt - res.effective_goal).norm() <= 0.85f) continue;
      int c = 0, r = 0;
      if (costmap.worldToCell(pt.x(), pt.y(), c, r)) {
        const size_t idx = static_cast<size_t>(r) * static_cast<size_t>(w) + static_cast<size_t>(c);
        if (!cv_dyn.isStaticBaseOcc(idx) && cv_dyn.isPlanningBlocked(idx)) {
          ++hits;
        }
      }
    }
    return hits;
  };

  const int non_goal_dyn_hits = ok ? countNonGoalDynamicHits(cand_path) : 0;
  const bool need_static_fallback =
      costmap.usesPrior() &&
      (!ok || !cand_reached_goal || (non_goal_dyn_hits >= 2 && cand_raw_cost > 120.0));

  if (need_static_fallback) {
    std::vector<Eigen::Vector2f> fb_path;
    double fb_raw_cost = 1e9;
    bool fb_reached_goal = false;
    if (runAStar(safe_start, res.effective_goal, costmap, /*ignore_dynamic=*/true,
                 prior_terrain, fb_path, fb_raw_cost, fb_reached_goal) &&
        fb_reached_goal &&
        (!ok || !cand_reached_goal || fb_raw_cost + 20.0 < cand_raw_cost)) {
      cand_path = std::move(fb_path);
      cand_raw_cost = fb_raw_cost;
      cand_reached_goal = fb_reached_goal;
      res.fallback_ignored_dynamic = true;
      ok = true;
    }
  }

  // 6. Ultimate straight-line breakout fallback if start is deeply buried & A* produced no path
  if (!ok || cand_path.size() < 2) {
    Eigen::Vector2f grad = Eigen::Vector2f::Zero();
    if (costmap.hasHardSafety() && costmap.hardSafetySignedDistance(safe_start.x(), safe_start.y()) < 0.0f) {
      grad = costmap.hardSafetyGradient(safe_start.x(), safe_start.y());
    }
    if (grad.norm() <= 0.05f) {
      grad = costmap.signedGradient(safe_start.x(), safe_start.y());
    }
    Eigen::Vector2f dir = (grad.norm() > 0.05f)
                              ? Eigen::Vector2f(grad.normalized())
                              : Eigen::Vector2f((res.effective_goal - safe_start).normalized());
    if (!dir.allFinite() || dir.norm() < 0.1f) dir = Eigen::Vector2f(1.f, 0.f);
    cand_path = {safe_start, safe_start + dir * 0.6f, res.effective_goal};
    res.used_straight_breakout = true;
    cand_reached_goal = false;
  }

  // 7. Unified apples-to-apples cost evaluation: score BOTH post-processed cand_path and active_path_
  //    through the exact same evaluatePathCost(..., eval_ignore_dyn) function!
  const bool eval_ignore_dyn = res.fallback_ignored_dynamic;
  double cand_cost = evaluatePathCost(cand_path, costmap, safe_start, eval_ignore_dyn);
  if (!cand_reached_goal) {
    const float rem_dist = cand_path.empty() ? (res.effective_goal - safe_start).norm()
                                             : (res.effective_goal - cand_path.back()).norm();
    cand_cost += 10000.0 + 100.0 * static_cast<double>(rem_dist);
  }

  double cur_active_cost = active_path_.empty()
                               ? 1e9
                               : evaluatePathCost(active_path_, costmap, safe_start, eval_ignore_dyn);
  if (!active_path_.empty() && !active_path_reached_goal_) {
    cur_active_cost += 10000.0 + 100.0 * static_cast<double>((res.effective_goal - active_path_.back()).norm());
  }

  const bool cost_significantly_better = cand_cost < cur_active_cost * (1.0 - cfg_.reroute_hysteresis_ratio);

  bool switch_to_cand = false;
  bool is_distinct = false;
  bool massive_detour_recovery = false;
  const bool protect_complete_active =
      (!cand_reached_goal && !active_path_.empty() && active_path_reached_goal_ && !goal_changed);

  auto remainingPathLength = [](const std::vector<Eigen::Vector2f>& p, size_t start_i,
                                const Eigen::Vector2f& robot_xy) -> float {
    if (p.empty()) return 0.0f;
    float len = (p[start_i] - robot_xy).norm();
    for (size_t i = start_i; i + 1 < p.size(); ++i) {
      len += (p[i + 1] - p[i]).norm();
    }
    return len;
  };

  const bool eff_goal_shifted =
      !active_path_.empty() && ((active_path_.back() - res.effective_goal).norm() > 0.10f);
  if (protect_complete_active) {
    // NEVER allow a truncated/unreached stub to overwrite an existing complete active_path_!
    switch_to_cand = false;
  } else if (active_path_.empty() || goal_changed ||
             (!active_path_reached_goal_ && cand_reached_goal) ||
             (eff_goal_shifted && cand_reached_goal)) {
    switch_to_cand = true;
  } else {
    const size_t active_best_i = closestWaypointIndex(active_path_, safe_start);
    is_distinct = routeDeviationM(active_path_, active_best_i, cand_path, 0) >= cfg_.distinct_route_deviation_m;

    if (confirmed_blocked) {
      switch_to_cand = true;
    } else if (tactical_changed && cost_significantly_better) {
      // Tactical mask changed (e.g. newly banned tunnel/bottleneck): reroute immediately!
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
      // 1st switch -> 1x (4s); 2nd+ switch (confirmed reversal/oscillation!) -> 4x (16s), while genuine
      // confirmed_blocked still bypasses cooldown immediately in 0.30s.
      // Exception (RC3): when recovering from a massive full-arena detour (>=10m saved, <70% length, <75% cost,
      // candidate completely unblocked), bypass the 4s/16s cooldown (while keeping distinct_reroute_confirm_s)
      // so a brief transient blockage never locks the robot onto a 30m loop!
      const float len_active = remainingPathLength(active_path_, active_best_i, safe_start);
      const float len_cand = remainingPathLength(cand_path, 0, safe_start);
      const bool cand_blocked =
          res.fallback_ignored_dynamic || isPathBlockedByDynamic(cand_path, costmap, safe_start);
      massive_detour_recovery =
          (len_active > 1.0f) && (len_cand < 0.70f * len_active) &&
          ((len_active - len_cand) >= 10.0f) &&
          (cand_cost < 0.75 * cur_active_cost) && !cand_blocked;

      const int exp_step = (distinct_switch_count_ <= 1) ? 0 : 2;
      const double eff_cooldown_s = static_cast<double>(cfg_.reroute_cooldown_s) * static_cast<double>(1 << exp_step);
      const bool in_cooldown =
          !massive_detour_recovery &&
          (last_distinct_switch_s_ >= 0.0) && ((safe_now_s - last_distinct_switch_s_) < eff_cooldown_s);

      if (!in_cooldown && cost_significantly_better) {
        const bool same_pending =
            !pending_cand_path_.empty() &&
            routeDeviationM(pending_cand_path_, closestWaypointIndex(pending_cand_path_, safe_start),
                            cand_path, closestWaypointIndex(cand_path, safe_start)) < cfg_.distinct_route_deviation_m;
        if (!same_pending) {
          cand_better_since_s_ = safe_now_s;
        }
        pending_cand_path_ = cand_path;
        const double confirm_s =
            std::max(static_cast<double>(cfg_.distinct_reroute_confirm_s), static_cast<double>(cfg_.block_confirm_s));
        if ((safe_now_s - cand_better_since_s_) + 1e-6 >= confirm_s) {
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
      if (has_blocked_xy) {
        has_last_blocked_xy_ = true;
        last_blocked_xy_ = blocked_xy;
      }
    }
    if (!active_path_.empty() && !goal_changed && is_distinct && !tactical_changed) {
      last_distinct_switch_s_ = safe_now_s;
      // Do not let emergency REROUTED_BLOCKED or massive-detour recovery ratchet the unblocked oscillation backoff!
      if (!confirmed_blocked && !massive_detour_recovery) {
        ++distinct_switch_count_;
      }
      blocked_since_s_ = -1.0;
    } else if (confirmed_blocked || tactical_changed) {
      blocked_since_s_ = -1.0;
    }
    pending_cand_path_.clear();
    cand_better_since_s_ = -1.0;
    active_path_ = cand_path;
    active_path_cost_ = cand_cost;
    active_path_reached_goal_ = cand_reached_goal;
  } else {
    active_path_cost_ = cur_active_cost;
    res.used_straight_breakout = false;
    res.fallback_ignored_dynamic = false;
  }

  res.path = active_path_;
  res.path_cost = active_path_cost_;
  res.reached_goal = active_path_reached_goal_;
  if (res.used_straight_breakout) res.status = "STRAIGHT_BREAKOUT";
  else if (!res.reached_goal) res.status = "PARTIAL_TRUNCATED";
  else if (res.start_was_in_obstacle) res.status = "START_ESCAPE";
  else if (res.rerouted_around_block) res.status = "REROUTED_BLOCKED";
  else if (res.fallback_ignored_dynamic) res.status = "FALLBACK_STATIC";
  else if (res.goal_in_obstacle) res.status = "GOAL_IN_OBSTACLE_RAM";
  else res.status = "OK";

  return res;
}

}  // namespace sentry_nav_core
