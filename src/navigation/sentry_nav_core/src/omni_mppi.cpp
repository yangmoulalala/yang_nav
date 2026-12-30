#include "sentry_nav_core/omni_mppi.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

namespace sentry_nav_core {

namespace {

// Closed-form cubic & quartic real-root solvers adapted from tdt-nav-kit KinodynamicAstar
// for Pontryagin minimum-(accel^2 + time) BVP optimal duration T*.
std::vector<double> solveCubicReal(double a, double b, double c, double d) {
  std::vector<double> roots;
  if (std::abs(a) < 1e-12) return roots;
  const double a2 = b / a, a1 = c / a, a0 = d / a;
  const double Q = (3.0 * a1 - a2 * a2) / 9.0;
  const double R = (9.0 * a1 * a2 - 27.0 * a0 - 2.0 * a2 * a2 * a2) / 54.0;
  const double D = Q * Q * Q + R * R;
  if (D > 0.0) {
    const double sq = std::sqrt(D);
    roots.push_back(-a2 / 3.0 + std::cbrt(R + sq) + std::cbrt(R - sq));
  } else if (D == 0.0) {
    const double S = std::cbrt(R);
    roots.push_back(-a2 / 3.0 + 2.0 * S);
    roots.push_back(-a2 / 3.0 - S);
  } else {
    const double mq = std::max(1e-15, -Q);
    const double arg = std::clamp(R / std::sqrt(mq * mq * mq), -1.0, 1.0);
    const double th = std::acos(arg);
    const double k = 2.0 * std::sqrt(mq);
    roots.push_back(k * std::cos(th / 3.0) - a2 / 3.0);
    roots.push_back(k * std::cos((th + 2.0 * M_PI) / 3.0) - a2 / 3.0);
    roots.push_back(k * std::cos((th + 4.0 * M_PI) / 3.0) - a2 / 3.0);
  }
  return roots;
}

std::vector<double> solveQuarticReal(double a, double b, double c, double d, double e) {
  std::vector<double> roots;
  if (std::abs(a) < 1e-12) return roots;
  const double a3 = b / a, a2 = c / a, a1 = d / a, a0 = e / a;
  const auto ys = solveCubicReal(1.0, -a2, a1 * a3 - 4.0 * a0,
                                 4.0 * a2 * a0 - a1 * a1 - a3 * a3 * a0);
  if (ys.empty()) return roots;
  const double y1 = ys.front();
  const double r = 0.25 * a3 * a3 - a2 + y1;
  if (r < 0.0) return roots;
  const double R = std::sqrt(r);
  double D2 = 0.0, E2 = 0.0;
  if (R > 1e-12) {
    const double term = 0.25 * (4.0 * a3 * a2 - 8.0 * a1 - a3 * a3 * a3) / R;
    D2 = 0.75 * a3 * a3 - R * R - 2.0 * a2 + term;
    E2 = 0.75 * a3 * a3 - R * R - 2.0 * a2 - term;
  } else {
    const double disc = y1 * y1 - 4.0 * a0;
    if (disc < 0.0) return roots;
    const double sdisc = 2.0 * std::sqrt(disc);
    D2 = 0.75 * a3 * a3 - 2.0 * a2 + sdisc;
    E2 = 0.75 * a3 * a3 - 2.0 * a2 - sdisc;
  }
  if (D2 >= 0.0) {
    const double D = std::sqrt(D2);
    roots.push_back(-0.25 * a3 + 0.5 * R + 0.5 * D);
    roots.push_back(-0.25 * a3 + 0.5 * R - 0.5 * D);
  }
  if (E2 >= 0.0) {
    const double E = std::sqrt(E2);
    roots.push_back(-0.25 * a3 - 0.5 * R + 0.5 * E);
    roots.push_back(-0.25 * a3 - 0.5 * R - 0.5 * E);
  }
  return roots;
}

double optimalCubicShotTime(const Eigen::Vector2d& p0, const Eigen::Vector2d& v0,
                            const Eigen::Vector2d& p1, const Eigen::Vector2d& v1,
                            double vmax, double time_weight = 2.0) {
  const Eigen::Vector2d dp = p1 - p0;
  const double c1 = -36.0 * dp.dot(dp);
  const double c2 = 24.0 * (v0 + v1).dot(dp);
  const double c3 = -4.0 * (v0.dot(v0) + v0.dot(v1) + v1.dot(v1));
  auto candidates = solveQuarticReal(time_weight, 0.0, c3, c2, c1);
  const double lower = std::max(0.15, dp.norm() / std::max(0.25, vmax * 0.9));
  candidates.push_back(lower);
  double best_t = lower;
  double best_cost = std::numeric_limits<double>::infinity();
  for (double t : candidates) {
    if (!std::isfinite(t) || t < lower || t > 6.0) continue;
    const double cost = -c1 / (3.0 * t * t * t) - c2 / (2.0 * t * t) - c3 / t + time_weight * t;
    if (cost < best_cost) {
      best_cost = cost;
      best_t = t;
    }
  }
  return best_t;
}

}  // namespace

OmniMppiController::OmniMppiController() : rng_(20270303u) {
  warm_u_.assign(cfg_.horizon_steps, Eigen::Vector3f::Zero());
}

void OmniMppiController::configure(const MppiConfig& cfg) {
  cfg_ = cfg;
  base_tunnel_max_vel_mps_ = cfg_.tunnel_max_vel_mps;
  base_slope_max_vel_mps_ = cfg_.slope_max_vel_mps;
  warm_u_.assign(std::max(1, cfg_.horizon_steps), Eigen::Vector3f::Zero());
  vel_est_.setZero();
  has_vel_est_ = false;
  last_vel_cmd_.setZero();
  has_last_vel_cmd_ = false;
  last_wr_cmd_ = 0.0f;
}

void OmniMppiController::setMaxVelXy(float max_vel_mps) {
  if (!std::isfinite(max_vel_mps)) return;
  const float clamped = std::clamp(max_vel_mps, 0.25f, 4.0f);
  cfg_.max_vel_xy_mps = clamped;
  cfg_.tunnel_max_vel_mps = std::min(base_tunnel_max_vel_mps_, clamped);
  cfg_.slope_max_vel_mps = std::min(base_slope_max_vel_mps_, clamped);
}

void OmniMppiController::resetWarmStart() {
  std::fill(warm_u_.begin(), warm_u_.end(), Eigen::Vector3f::Zero());
  vel_est_.setZero();
  has_vel_est_ = false;
  last_vel_cmd_.setZero();
  has_last_vel_cmd_ = false;
  last_wr_cmd_ = 0.0f;
}

MppiOutput OmniMppiController::solve(const MppiInput& in_raw,
                                     const std::vector<Eigen::Vector2f>& path,
                                     const LocalCostmap& costmap) {
  using clock = std::chrono::steady_clock;
  const auto t0 = clock::now();

  MppiOutput out;
  if (path.empty() || !in_raw.pos_map.allFinite() || !std::isfinite(in_raw.yaw_base_map) ||
      !std::isfinite(cfg_.dt_s) || cfg_.dt_s <= 1e-4f) {
    return out;
  }
  MppiInput in = in_raw;
  if (!std::isfinite(in.spin_rate_radps)) in.spin_rate_radps = 0.0f;
  if (!std::isfinite(in.target_axis_rad)) {
    in.use_axis_prior = false;
    in.target_axis_rad = 0.0f;
  }
  if (!std::isfinite(in.goal_ram_radius_m) || in.goal_ram_radius_m < 0.0f) {
    in.goal_ram_radius_m = 0.0f;
  }

  const int H = std::max(1, cfg_.horizon_steps);
  const float dt = cfg_.dt_s;
  const bool opt_yaw = (in.mode != PassageMode::FREE_CRUISE);

  float vmax = cfg_.max_vel_xy_mps;
  if (in.mode == PassageMode::TUNNEL_DUCK) {
    vmax = in.on_slope ? std::max(cfg_.tunnel_max_vel_mps, cfg_.slope_max_vel_mps)
                       : cfg_.tunnel_max_vel_mps;
  } else if (in.mode == PassageMode::SLOPE_ALIGN) {
    vmax = cfg_.slope_max_vel_mps;
  }

  // Compute spin sweep angle for swept-square ESDF envelope (shared with NavEngine active escape)
  const float spin_sweep = effectiveSpinSweepRad(in.mode, in.spin_rate_radps, cfg_);

  // Find closest path index & build lookahead goal for deterministic Pure-Pursuit seed
  size_t closest_i = 0;
  float best_d2 = 1e9f;
  for (size_t i = 0; i < path.size(); ++i) {
    const float d2 = (path[i] - in.pos_map).squaredNorm();
    if (d2 < best_d2) { best_d2 = d2; closest_i = i; }
  }

  auto findLookahead = [&](const Eigen::Vector2f& p, size_t start_idx, float dist_m) -> Eigen::Vector2f {
    float acc = 0.0f;
    for (size_t i = start_idx; i + 1 < path.size(); ++i) {
      acc += (path[i + 1] - path[i]).norm();
      if (acc >= dist_m) return path[i + 1];
    }
    return path.back();
  };

  const Eigen::Vector2f goal_xy = path.back();
  const float dist_to_goal = (goal_xy - in.pos_map).norm();
  const bool ram_active = in.allow_goal_ram && (in.goal_ram_radius_m > 0.0f);
  const float ram_radius = ram_active ? in.goal_ram_radius_m : 0.0f;
  const bool robot_in_ram_zone = ram_active && (dist_to_goal <= ram_radius);
  const float base_max_dv = cfg_.max_acc_xy_mps2 * dt;

  // Guard step-0 rollout initialization against corrupted estimates and physical wall-block / rebound states:
  // - Track a slew-bounded physical velocity anchor vel_est_ toward plausible measurements (<= 1.10 * phys_cap)
  //   so blocked-at-wall (v_meas=0) or real rebounds converge within a few ticks without ever latching last_vel_cmd_.
  // - Reject non-finite or >phys_cap post-impact spikes by decaying vel_est_ instead of trusting bogus speeds.
  // - At step 0, allow braking any opposing velocity smoothly back toward 0 (+base_max_dv) while keeping
  //   orthogonal/lateral acceleration bounded to base_max_dv (no vmax jump and no sustained reverse command).
  const Eigen::Vector2f path_look = findLookahead(in.pos_map, closest_i, std::min(dist_to_goal, 0.65f));
  const Eigen::Vector2f desired_dir_raw = path_look - in.pos_map;
  const Eigen::Vector2f desired_dir =
      (desired_dir_raw.norm() > 1e-3f) ? Eigen::Vector2f(desired_dir_raw.normalized()) : Eigen::Vector2f::Zero();

  auto clampSpeed = [](Eigen::Vector2f v, float lim) -> Eigen::Vector2f {
    if (!v.allFinite()) return Eigen::Vector2f::Zero();
    const float n = v.norm();
    return (n > lim && n > 1e-6f) ? Eigen::Vector2f(v * (lim / n)) : v;
  };

  const float phys_cap = std::max(vmax, cfg_.max_vel_xy_mps);
  const bool vel_finite = in.vel_map.allFinite();
  const bool vel_corrupted = !vel_finite || (in.vel_map.norm() > 1.10f * phys_cap);
  if (vel_corrupted) {
    const Eigen::Vector2f fallback =
        has_vel_est_ ? (0.85f * vel_est_)
                     : (has_last_vel_cmd_ ? clampSpeed(last_vel_cmd_, vmax) : Eigen::Vector2f::Zero());
    vel_est_ = clampSpeed(fallback, vmax);
    has_vel_est_ = true;
  } else {
    const Eigen::Vector2f v_meas = clampSpeed(in.vel_map, vmax);
    if (!has_vel_est_) {
      vel_est_ = v_meas;
      has_vel_est_ = true;
    } else {
      const Eigen::Vector2f dv_meas = v_meas - vel_est_;
      const float dn = dv_meas.norm();
      const float max_obs_step = std::max(0.45f, 2.5f * base_max_dv);
      vel_est_ = (dn > max_obs_step) ? Eigen::Vector2f(vel_est_ + dv_meas * (max_obs_step / dn)) : v_meas;
    }
  }
  const Eigen::Vector2f v_anchor = vel_est_;

  auto clampStep0Velocity = [&](Eigen::Vector2f v_cand, const Eigen::Vector2f& anchor) -> Eigen::Vector2f {
    if (!v_cand.allFinite()) v_cand = anchor;
    if (robot_in_ram_zone || desired_dir.squaredNorm() < 0.5f) {
      const float lim = robot_in_ram_zone ? std::max(base_max_dv, 0.85f) : base_max_dv;
      Eigen::Vector2f dv = v_cand - anchor;
      if (dv.norm() > lim) dv = dv.normalized() * lim;
      return clampSpeed(anchor + dv, vmax);
    }
    const float v0_par = anchor.dot(desired_dir);
    const Eigen::Vector2f v0_perp = anchor - v0_par * desired_dir;
    const float vc_par = v_cand.dot(desired_dir);
    const Eigen::Vector2f vc_perp = v_cand - vc_par * desired_dir;

    Eigen::Vector2f dv_perp = vc_perp - v0_perp;
    if (dv_perp.norm() > base_max_dv) dv_perp = dv_perp.normalized() * base_max_dv;

    const float par_hi = std::max(0.0f, v0_par) + base_max_dv;
    const float par_lo = v0_par - base_max_dv;
    const float res_par = std::clamp(vc_par, par_lo, par_hi);

    return clampSpeed(res_par * desired_dir + (v0_perp + dv_perp), vmax);
  };

  // Shift previous warm-start by 1 step (reset if corrupted measurements or warm-start pulled opposite to path)
  if (static_cast<int>(warm_u_.size()) != H) warm_u_.assign(H, Eigen::Vector3f::Zero());
  if (desired_dir.squaredNorm() > 0.5f && warm_u_[0].head<2>().dot(desired_dir) < -0.25f &&
      (vel_corrupted || v_anchor.dot(desired_dir) >= -0.05f || in.vel_map.dot(desired_dir) < -0.35f)) {
    std::fill(warm_u_.begin(), warm_u_.end(), Eigen::Vector3f::Zero());
  } else {
    for (int t = 0; t + 1 < H; ++t) warm_u_[t] = warm_u_[t + 1];
    warm_u_[H - 1] = warm_u_[std::max(0, H - 2)];
  }

  // Build 1 deterministic Pure-Pursuit (+ symmetric yaw P-control) seed sequence
  std::vector<Eigen::Vector3f> seed_u(H, Eigen::Vector3f::Zero());
  {
    Eigen::Vector2f sp = in.pos_map;
    Eigen::Vector2f sv = v_anchor;
    float syaw = in.yaw_base_map;
    size_t seed_idx = closest_i;
    const size_t path_last = path.size() - 1;
    const float seed_la_dist = std::max(0.55f, vmax * 0.45f);
    for (int t = 0; t < H; ++t) {
      float best_sd2 = (path[seed_idx] - sp).squaredNorm();
      while (seed_idx < path_last) {
        const float nd2 = (path[seed_idx + 1] - sp).squaredNorm();
        if (nd2 <= best_sd2) {
          best_sd2 = nd2;
          ++seed_idx;
        } else {
          break;
        }
      }
      const Eigen::Vector2f la = findLookahead(sp, seed_idx, seed_la_dist);
      Eigen::Vector2f to_la = la - sp;
      const float d_la = to_la.norm();
      const float d_goal = (goal_xy - sp).norm();
      const float speed_cap = std::min(vmax, std::sqrt(2.0f * cfg_.max_acc_xy_mps2 * std::max(0.05f, d_goal)));
      Eigen::Vector2f v_des = (d_la > 1e-3f) ? Eigen::Vector2f(to_la * (speed_cap / d_la))
                                             : Eigen::Vector2f(0.f, 0.f);

      // If currently inside obstacle (and not intentionally ramming into an occupied goal),
      // blend outward Signed ESDF escape gradient into seed!
      const bool sp_in_ram_zone = ram_active && (d_goal <= ram_radius);
      if (!sp_in_ram_zone) {
        const float cur_cl = costmap.sweptSquareClearance(sp.x(), sp.y(), syaw, spin_sweep);
        const float seed_thresh = (in.mode == PassageMode::TUNNEL_DUCK) ? -0.025f : 0.0f;
        if (cur_cl < seed_thresh) {
          const Eigen::Vector2f grad = costmap.signedGradient(sp.x(), sp.y());
          if (grad.norm() > 0.05f) {
            const Eigen::Vector2f gdir = grad.normalized();
            if (in.mode == PassageMode::TUNNEL_DUCK && cur_cl > -0.06f) {
              // Grazing a tunnel side wall: strip any velocity component into the wall and add lateral centering
              // push WITHOUT slashing axial tunnel exit speed!
              const float vn = v_des.dot(gdir);
              if (vn < 0.0f) v_des -= vn * gdir;
              v_des += gdir * std::min(0.45f, 0.15f + 6.0f * (seed_thresh - cur_cl));
              if (v_des.norm() > vmax) v_des = v_des.normalized() * vmax;
            } else {
              v_des = 0.4f * v_des + 0.6f * gdir * std::min(vmax, 0.55f);
            }
          }
        }
      }
      // Independent hard safety protection (arena outer perimeter / exterior unknown / vertical cliffs):
      // NEVER suppressed even when ramming into an occupied goal!
      if (costmap.hasHardSafety()) {
        const float hard_cl = costmap.hardSafetyClearance(sp.x(), sp.y(), syaw, spin_sweep);
        if (hard_cl < 0.04f) {
          const Eigen::Vector2f hgrad = costmap.hardSafetyGradient(sp.x(), sp.y());
          if (hgrad.norm() > 0.05f) {
            const Eigen::Vector2f gdir = hgrad.normalized();
            const float vn = v_des.dot(gdir);
            if (vn < 0.0f) v_des -= vn * gdir;
            if (hard_cl < 0.0f) {
              v_des += gdir * std::min(vmax, 0.35f + 4.0f * (-hard_cl));
            }
            if (v_des.norm() > vmax) v_des = v_des.normalized() * vmax;
          }
        }
      }

      // Apply world-frame acceleration limit
      if (t == 0) {
        sv = clampStep0Velocity(v_des, sv);
      } else {
        Eigen::Vector2f dv = v_des - sv;
        if (dv.norm() > base_max_dv) dv = dv.normalized() * base_max_dv;
        sv = clampSpeed(sv + dv, vmax);
      }

      float wr = 0.0f;
      if (opt_yaw && in.use_axis_prior) {
        const float err = symmetricYawError90(in.target_axis_rad, syaw);
        wr = std::clamp(4.0f * err, -cfg_.max_wr_radps, cfg_.max_wr_radps);
      }
      seed_u[t] = Eigen::Vector3f(sv.x(), sv.y(), wr);
      sp += sv * dt;
      syaw += wr * dt;
    }
  }

  // Optional 2nd deterministic seed: Analytical Cubic-Polynomial Optimal-Time Shot
  // (adapted from tdt-nav-kit KinodynamicAstar::computeShotTraj for smooth cornering & terminal braking;
  // skipped in TUNNEL_DUCK so narrow-chute ESDF self-centering under SLAM drift stays unconstrained!)
  std::vector<Eigen::Vector3f> shot_seed_u;
  const bool use_shot_seed =
      cfg_.enable_cubic_shot_seed && (in.mode != PassageMode::TUNNEL_DUCK) && dist_to_goal > 0.05f;
  if (use_shot_seed) {
    shot_seed_u.assign(H, Eigen::Vector3f::Zero());
    const float horizon_s = static_cast<float>(H) * dt;
    const float look_dist = std::min(dist_to_goal, vmax * horizon_s * 0.85f);
    const Eigen::Vector2f p1 = findLookahead(in.pos_map, closest_i, std::max(0.35f, look_dist));
    Eigen::Vector2f v1 = Eigen::Vector2f::Zero();
    const bool terminal_brake = (dist_to_goal <= vmax * horizon_s * 0.95f);
    if (!terminal_brake) {
      const Eigen::Vector2f p1_next = findLookahead(in.pos_map, closest_i, std::min(dist_to_goal, look_dist + 0.35f));
      Eigen::Vector2f tang = p1_next - p1;
      if (tang.norm() < 1e-3f) tang = p1 - in.pos_map;
      if (tang.norm() > 1e-3f) v1 = tang.normalized() * (0.75f * vmax);
    }

    const double T = std::clamp(
        optimalCubicShotTime(in.pos_map.cast<double>(), v_anchor.cast<double>(),
                             p1.cast<double>(), v1.cast<double>(), static_cast<double>(vmax)),
        static_cast<double>(dt * 3.0f), static_cast<double>(horizon_s * 1.5f));
    const Eigen::Vector2d dp = (p1 - in.pos_map).cast<double>();
    const Eigen::Vector2d v0d = v_anchor.cast<double>();
    const Eigen::Vector2d dv = v1.cast<double>() - v0d;
    const Eigen::Vector2d c1 = v0d;
    const Eigen::Vector2d c2 = 3.0 * (dp - v0d * T) / (T * T) - dv / T;
    const Eigen::Vector2d c3 = -2.0 * (dp - v0d * T) / (T * T * T) + dv / (T * T);

    Eigen::Vector2f prev_v = v_anchor;
    float syaw = in.yaw_base_map;
    for (int t = 0; t < H; ++t) {
      const double tau = std::min(T, static_cast<double>(t + 1) * static_cast<double>(dt));
      Eigen::Vector2f v_des = (tau >= T && terminal_brake)
                                  ? Eigen::Vector2f(0.f, 0.f)
                                  : Eigen::Vector2f(((3.0 * c3 * tau + 2.0 * c2) * tau + c1).cast<float>());
      if (!v_des.allFinite()) v_des = seed_u[t].head<2>();
      Eigen::Vector2f v;
      if (t == 0) {
        v = clampStep0Velocity(v_des, prev_v);
      } else {
        Eigen::Vector2f dvv = v_des - prev_v;
        if (dvv.norm() > base_max_dv) dvv = dvv.normalized() * base_max_dv;
        v = clampSpeed(prev_v + dvv, vmax);
      }

      float wr = 0.0f;
      if (opt_yaw && in.use_axis_prior) {
        const float err = symmetricYawError90(in.target_axis_rad, syaw);
        wr = std::clamp(4.0f * err, -cfg_.max_wr_radps, cfg_.max_wr_radps);
      }
      shot_seed_u[t] = Eigen::Vector3f(v.x(), v.y(), wr);
      prev_v = v;
      syaw += wr * dt;
    }
  }

  // Pre-generate Gaussian noise deterministically on main thread, then score all rollouts in parallel!
  const int K = std::max(16, cfg_.num_samples);
  const int num_seeds = use_shot_seed ? 2 : 1;
  const int total_rollouts = K + num_seeds;  // rollout 0 = Pure-Pursuit seed, rollout 1 = Cubic Shot seed!
  std::normal_distribution<float> norm(0.0f, 1.0f);

  std::vector<Eigen::Vector3f> all_u(static_cast<size_t>(total_rollouts) * H);
  for (int t = 0; t < H; ++t) all_u[t] = seed_u[t];
  if (use_shot_seed) {
    for (int t = 0; t < H; ++t) all_u[static_cast<size_t>(H) + t] = shot_seed_u[t];
  }

  const float cur_yerr =
      (opt_yaw && in.use_axis_prior) ? std::abs(symmetricYawError90(in.target_axis_rad, in.yaw_base_map)) : 0.785f;
  // Full max_wr when misaligned (>20 deg), smoothly bounded to prevent violent corner-whipping in 0.80m tunnels
  // once already near-aligned (still leaves >=0.55 rad/s authority for ESDF micro-alignment under 8 deg SLAM drift).
  const float eff_max_wr = (in.mode == PassageMode::TUNNEL_DUCK)
                               ? std::clamp(0.55f + 3.0f * cur_yerr, 0.55f, cfg_.max_wr_radps)
                               : cfg_.max_wr_radps;
  const float init_w = opt_yaw ? std::clamp(last_wr_cmd_, -eff_max_wr, eff_max_wr) : 0.0f;
  const float eff_noise_wr = (in.mode == PassageMode::TUNNEL_DUCK)
                                 ? std::min(cfg_.noise_std_wr, std::max(0.25f, 0.45f * eff_max_wr))
                                 : cfg_.noise_std_wr;

  // Reference path cumulative arc-length & local travel-aligned passage axis
  // (use short 0.8m local lookahead for travel_dir so U-turn hairpins never flip longitudinal/lateral axis!)
  const size_t path_end = path.size() - 1;
  std::vector<float> path_s(path.size(), 0.0f);
  for (size_t i = 1; i < path.size(); ++i) {
    path_s[i] = path_s[i - 1] + (path[i] - path[i - 1]).norm();
  }
  const float total_path_s = path_s.back();
  const Eigen::Vector2f axis_look = findLookahead(in.pos_map, closest_i, std::min(dist_to_goal, 0.80f));
  Eigen::Vector2f travel_dir = axis_look - in.pos_map;
  float travel_axis_rad = in.target_axis_rad;
  if (travel_dir.norm() > 1e-3f) {
    const float path_ang = std::atan2(travel_dir.y(), travel_dir.x());
    travel_axis_rad = in.use_axis_prior
                          ? (path_ang + symmetricYawError90(in.target_axis_rad, path_ang))
                          : path_ang;
  }
  const float cos_axis = std::cos(travel_axis_rad);
  const float sin_axis = std::sin(travel_axis_rad);
  const bool aniso_tunnel_noise = (in.mode == PassageMode::TUNNEL_DUCK);
  const float lat_noise_scale = aniso_tunnel_noise ? 0.55f : 1.0f;

  // Blend warm_u with deterministic seeds so replans & sharp corners respond immediately without lag
  for (int k = num_seeds; k < total_rollouts; ++k) {
    const int sample_i = k - num_seeds;
    const bool around_seed = (sample_i < K / 4);
    const bool around_shot = use_shot_seed && !around_seed && (sample_i < (3 * K) / 8);
    Eigen::Vector2f prev_v = v_anchor;
    float prev_w = init_w;
    for (int t = 0; t < H; ++t) {
      const Eigen::Vector3f base = around_seed ? seed_u[t] : (around_shot ? shot_seed_u[t] : warm_u_[t]);
      Eigen::Vector2f v;
      if (aniso_tunnel_noise) {
        const float n_long = cfg_.noise_std_vx * norm(rng_);
        const float n_lat = (cfg_.noise_std_vy * lat_noise_scale) * norm(rng_);
        v.x() = base.x() + cos_axis * n_long - sin_axis * n_lat;
        v.y() = base.y() + sin_axis * n_long + cos_axis * n_lat;
      } else {
        v.x() = base.x() + cfg_.noise_std_vx * norm(rng_);
        v.y() = base.y() + cfg_.noise_std_vy * norm(rng_);
      }
      // Fixed-world acceleration clamp
      if (t == 0) {
        v = clampStep0Velocity(v, prev_v);
      } else {
        Eigen::Vector2f dv = v - prev_v;
        if (dv.norm() > base_max_dv) dv = dv.normalized() * base_max_dv;
        v = clampSpeed(prev_v + dv, vmax);
      }

      float w = 0.0f;
      if (opt_yaw) {
        w = base.z() + eff_noise_wr * norm(rng_);
        const float max_dw = cfg_.max_acc_wr_radps2 * dt;
        w = std::clamp(w, prev_w - max_dw, prev_w + max_dw);
        w = std::clamp(w, -eff_max_wr, eff_max_wr);
      }
      all_u[static_cast<size_t>(k) * H + t] = Eigen::Vector3f(v.x(), v.y(), w);
      prev_v = v;
      prev_w = w;
    }
  }

  std::vector<float> costs(total_rollouts, 0.0f);

  const auto& moving_obs = costmap.movingObstacles();
  const float r_pred_robot = (in.mode == PassageMode::FREE_CRUISE) ? 0.42f : 0.31f;
  // In TUNNEL_DUCK:
  // - Relax prior path lateral pull so narrow-chute ESDF self-centers cleanly even under localization drift.
  // - Allow a 3cm soft terrain-graze tolerance (cl in [-0.030, +0.045]m) with gentle canyon-centering cost
  //   and boosted forward progress (1.5x) so minor wall contact/grid jitter NEVER causes hesitation or crawling!
  // - Disable moving dynamic obstacle avoidance inside tunnels (only the narrow terrain walls matter here).
  const float w_path_eff = (in.mode == PassageMode::TUNNEL_DUCK) ? (0.25f * cfg_.weight_path) : cfg_.weight_path;
  const float w_prog_eff = (in.mode == PassageMode::TUNNEL_DUCK) ? (1.5f * cfg_.weight_progress) : cfg_.weight_progress;
  // Keep positive-clearance soft repulsion strictly below progress gain so physically passable (cl > 0)
  // corridors never form an entry barrier, while hard collision (cl < 0) remains steeply penalized.
  // In SLOPE_ALIGN (3-DOF aligned square chassis), a 0.75-0.80m narrow corridor has ~0.073-0.078m centerline
  // clearance, so keep safe_margin = 0.055m so centered entry is penalty-free and anti-ramming never brakes at mouths.
  const float safe_margin = (in.mode == PassageMode::TUNNEL_DUCK)
                                ? 0.045f
                                : ((in.mode == PassageMode::SLOPE_ALIGN) ? 0.055f : 0.09f);
  const float graze_tol = (in.mode == PassageMode::TUNNEL_DUCK) ? 0.030f : 0.0f;

  #pragma omp parallel for schedule(static) num_threads(4)
  for (int k = 0; k < total_rollouts; ++k) {
    Eigen::Vector2f p = in.pos_map;
    float yaw = in.yaw_base_map;
    Eigen::Vector2f prev_v = v_anchor;
    float prev_w = init_w;
    float J = 0.0f;
    size_t local_idx = closest_i;

    float best_pd2 = (path[local_idx] - p).squaredNorm();
    for (int t = 0; t < H; ++t) {
      const Eigen::Vector3f u = all_u[static_cast<size_t>(k) * H + t];
      p += u.head<2>() * dt;
      yaw += u.z() * dt;

      // Advance local path index smoothly within a small local window (prevents teleporting across U-turn walls!)
      best_pd2 = (path[local_idx] - p).squaredNorm();
      const size_t search_lim = std::min(path_end, local_idx + 4);
      for (size_t cand_i = local_idx + 1; cand_i <= search_lim; ++cand_i) {
        const float nd2 = (path[cand_i] - p).squaredNorm();
        if (nd2 <= best_pd2) {
          best_pd2 = nd2;
          local_idx = cand_i;
        }
      }

      // 1. Path tracking cost
      J += w_path_eff * best_pd2 * dt;

      // 2. Flush-edge overlapping disk Signed ESDF clearance (zero thin-pillar miss + canyon self-centering!)
      // When goal itself is inside an obstacle and rollout is within ram_radius, suppress obstacle repulsion
      // so the robot rams directly into the goal until reached!
      const bool in_ram_zone = ram_active && ((p - goal_xy).norm() <= ram_radius);
      const float cl = costmap.sweptSquareClearance(p.x(), p.y(), yaw, spin_sweep);
      if (in_ram_zone && costmap.hasHardSafety()) {
        // Hard arena border / exterior unknown / vertical cliff protection ALWAYS applies even inside goal ramming zone!
        const float hard_cl = costmap.hardSafetyClearance(p.x(), p.y(), yaw, spin_sweep);
        const float hard_margin = 0.05f;
        if (hard_cl < 0.0f) {
          const float deep = -hard_cl;
          J += cfg_.weight_obstacle * (0.25f + 220.0f * deep + 2400.0f * deep * deep) * dt;
        } else if (hard_cl < hard_margin) {
          const float pen = (hard_margin - hard_cl) / hard_margin;
          J += cfg_.weight_obstacle * 0.25f * (pen * pen) * dt;
          const Eigen::Vector2f hgrad = costmap.hardSafetyGradient(p.x(), p.y());
          const float gn = hgrad.norm();
          if (gn > 0.05f) {
            const float v_into = std::max(0.0f, -u.head<2>().dot(hgrad / gn));
            const float allowed_v_into = vmax * std::clamp(hard_cl / hard_margin, 0.10f, 1.0f);
            if (v_into > allowed_v_into) {
              J += 16.0f * (v_into - allowed_v_into) * (v_into - allowed_v_into) * dt;
            }
          }
        }
      }
      if (!in_ram_zone) {
        const float margin_scale = (in.mode == PassageMode::TUNNEL_DUCK) ? 0.16f : 0.25f;
        const float hard_thresh = -graze_tol;
        if (cl < hard_thresh) {
          // Genuine wall collision beyond allowable light graze: continuous at cl = hard_thresh, steep ramp!
          const float deep = hard_thresh - cl;
          const float lin_k = (in.mode == PassageMode::TUNNEL_DUCK) ? 130.0f : 220.0f;
          const float quad_k = (in.mode == PassageMode::TUNNEL_DUCK) ? 1800.0f : 2400.0f;
          J += cfg_.weight_obstacle * (margin_scale + lin_k * deep + quad_k * deep * deep) * dt;
        } else if (cl < safe_margin) {
          const float span = std::max(0.01f, safe_margin - hard_thresh);
          const float pen = (safe_margin - cl) / span;
          J += cfg_.weight_obstacle * margin_scale * (pen * pen) * dt;
          // Directional anti-ramming only outside TUNNEL_DUCK (inside tunnels, the soft canyon gradient
          // centers laterally cleanly without injecting axial/braking hesitation!)
          if (in.mode != PassageMode::TUNNEL_DUCK) {
            const Eigen::Vector2f grad = costmap.signedGradient(p.x(), p.y());
            const float gn = grad.norm();
            if (gn > 0.05f) {
              const float v_into = std::max(0.0f, -u.head<2>().dot(grad / gn));
              const float allowed_v_into = vmax * std::clamp(cl / safe_margin, 0.15f, 1.0f);
              if (v_into > allowed_v_into) {
                J += 12.0f * (v_into - allowed_v_into) * (v_into - allowed_v_into) * dt;
              }
            }
          }
        }

        // 2b. Time-indexed predictive avoidance of moving dynamic obstacles (disabled inside TUNNEL_DUCK!)
        if (!moving_obs.empty() && in.mode != PassageMode::TUNNEL_DUCK) {
          const float pred_t = static_cast<float>(t + 1) * dt;
          for (const auto& mo : moving_obs) {
            if (mo.vel.squaredNorm() < 0.04f) continue;
            const Eigen::Vector2f pred_p = mo.pos + mo.vel * pred_t;
            const float d_mo = (p - pred_p).norm() - (r_pred_robot + mo.radius_m);
            if (d_mo < 0.0f) {
              J += cfg_.weight_obstacle * (18.0f + 140.0f * (-d_mo)) * dt;
            } else if (d_mo < 0.25f) {
              const float pen = (0.25f - d_mo) / 0.25f;
              J += cfg_.weight_obstacle * 0.9f * (pen * pen) * dt;
            }
          }
        }
      }

      // 3. Smoothness cost
      J += cfg_.weight_smooth * ((u.head<2>() - prev_v).squaredNorm() +
                                 0.2f * (u.z() - prev_w) * (u.z() - prev_w)) * dt;

      // 4. 3-DOF mode: 90-degree symmetric yaw alignment + gentle slope-axis lateral velocity alignment
      // (never damp lateral velocity in TUNNEL_DUCK so ESDF canyon self-centering works under 40cm SLAM drift!)
      if (opt_yaw && in.use_axis_prior) {
        const float yerr = symmetricYawError90(in.target_axis_rad, yaw);
        J += cfg_.weight_yaw_align * (yerr * yerr) * dt;
        if (in.mode == PassageMode::SLOPE_ALIGN && cfg_.weight_passage_axis_vel > 0.0f && cl >= 0.03f) {
          const float v_perp = -u.x() * sin_axis + u.y() * cos_axis;
          J += cfg_.weight_passage_axis_vel * (v_perp * v_perp) * dt;
        }
      }

      prev_v = u.head<2>();
      prev_w = u.z();
    }

    // 5. Path-geodesic terminal progress: remaining arc-length along A* path + distance to local path segment.
    // Preserves exact 1.5x progress gradient on straight runs while eliminating Euclidean cross-wall pull on U-turns!
    float s_final = path_s[local_idx];
    float dist_to_seg = std::sqrt(best_pd2);
    auto projectOnSeg = [&](size_t a_idx, size_t b_idx) {
      const Eigen::Vector2f ab = path[b_idx] - path[a_idx];
      const float len2 = ab.squaredNorm();
      if (len2 < 1e-8f) return;
      const float frac = std::clamp((p - path[a_idx]).dot(ab) / len2, 0.0f, 1.0f);
      const Eigen::Vector2f proj = path[a_idx] + frac * ab;
      const float d = (p - proj).norm();
      if (d <= dist_to_seg + 1e-4f) {
        dist_to_seg = d;
        s_final = path_s[a_idx] + frac * std::sqrt(len2);
      }
    };
    if (local_idx > 0) projectOnSeg(local_idx - 1, local_idx);
    if (local_idx < path_end) projectOnSeg(local_idx, local_idx + 1);
    const float rem_along_path = std::max(0.0f, total_path_s - s_final) + dist_to_seg;
    J += 1.5f * w_prog_eff * rem_along_path;
    costs[k] = J;
  }

  // Softmax weighted blend (MPPI update; NaN-safe fallback to deterministic seed_u)
  float min_J = std::numeric_limits<float>::infinity();
  for (int k = 0; k < total_rollouts; ++k) {
    if (std::isfinite(costs[k]) && costs[k] < min_J) min_J = costs[k];
  }
  const float inv_lam = 1.0f / std::max(0.05f, cfg_.temperature);
  double w_sum = 0.0;
  std::vector<double> weights(total_rollouts, 0.0);
  if (std::isfinite(min_J)) {
    for (int k = 0; k < total_rollouts; ++k) {
      if (!std::isfinite(costs[k])) continue;
      const double w = std::exp(-static_cast<double>(costs[k] - min_J) * inv_lam);
      if (std::isfinite(w)) {
        weights[k] = w;
        w_sum += w;
      }
    }
  }

  if (!std::isfinite(w_sum) || w_sum <= 1e-12) {
    // Ultra-safe deterministic fallback to seed_u
    warm_u_ = seed_u;
  } else {
    for (int t = 0; t < H; ++t) {
      Eigen::Vector3d acc = Eigen::Vector3d::Zero();
      for (int k = 0; k < total_rollouts; ++k) {
        acc += weights[k] * all_u[static_cast<size_t>(k) * H + t].cast<double>();
      }
      Eigen::Vector3f u = (acc / w_sum).cast<float>();
      if (u.head<2>().norm() > vmax) u.head<2>() = u.head<2>().normalized() * vmax;
      u.z() = opt_yaw ? std::clamp(u.z(), -cfg_.max_wr_radps, cfg_.max_wr_radps) : 0.0f;
      warm_u_[t] = u;
    }
  }
  for (int t = 0; t < H; ++t) {
    if (!warm_u_[t].allFinite()) warm_u_[t].setZero();
  }

  // Extract output command & rollout preview trajectory
  out.vel_world = warm_u_[0].head<2>();
  out.wr_radps = opt_yaw ? warm_u_[0].z() : 0.0f;
  last_vel_cmd_ = out.vel_world;
  has_last_vel_cmd_ = true;
  last_wr_cmd_ = out.wr_radps;

  out.best_trajectory.clear();
  out.best_trajectory.reserve(H + 1);
  Eigen::Vector2f p = in.pos_map;
  float yaw = in.yaw_base_map;
  out.best_trajectory.push_back(p);
  float min_cl = 10.0f;
  for (int t = 0; t < H; ++t) {
    p += warm_u_[t].head<2>() * dt;
    yaw += warm_u_[t].z() * dt;
    out.best_trajectory.push_back(p);
    min_cl = std::min(min_cl, costmap.sweptSquareClearance(p.x(), p.y(), yaw, spin_sweep));
  }
  out.min_predicted_clearance_m = min_cl;
  out.solve_time_ms = std::chrono::duration<double, std::milli>(clock::now() - t0).count();
  return out;
}

}  // namespace sentry_nav_core
