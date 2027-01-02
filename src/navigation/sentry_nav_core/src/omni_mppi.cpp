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
  warm_u_valid_ = false;
}

void OmniMppiController::configure(const MppiConfig& cfg) {
  cfg_ = cfg;
  base_tunnel_max_vel_mps_ = cfg_.tunnel_max_vel_mps;
  base_slope_max_vel_mps_ = cfg_.slope_max_vel_mps;
  warm_u_.assign(std::max(1, cfg_.horizon_steps), Eigen::Vector3f::Zero());
  warm_u_valid_ = false;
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

void OmniMppiController::resetTrajectoryWarmStart() {
  std::fill(warm_u_.begin(), warm_u_.end(), Eigen::Vector3f::Zero());
  warm_u_valid_ = false;
}

void OmniMppiController::resetWarmStart() {
  resetTrajectoryWarmStart();
  vel_est_.setZero();
  has_vel_est_ = false;
  last_vel_cmd_.setZero();
  has_last_vel_cmd_ = false;
  vel_drag_est_.setZero();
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
  const float control_dt =
      (std::isfinite(in.control_dt_s) && in.control_dt_s > 1e-4f)
          ? std::clamp(in.control_dt_s, 0.005f, 0.20f)
          : 0.02f;
  const bool opt_yaw = (in.mode != PassageMode::FREE_CRUISE);

  // Clean mode & terrain speed cap + optional degraded-mode override
  float vmax = cfg_.max_vel_xy_mps;
  if (in.mode == PassageMode::TUNNEL_DUCK) {
    vmax = in.on_slope ? std::max(cfg_.tunnel_max_vel_mps, cfg_.slope_max_vel_mps)
                       : cfg_.tunnel_max_vel_mps;
  } else if (in.mode == PassageMode::SLOPE_ALIGN) {
    vmax = cfg_.slope_max_vel_mps;
  }
  if (std::isfinite(in.max_vel_override_mps) && in.max_vel_override_mps > 0.05f) {
    vmax = std::min(vmax, in.max_vel_override_mps);
  }
  vmax = std::max(0.10f, vmax);

  // Horizon spin-sweep schedule: decay residual chassis spin along the rollout horizon in 3-DOF mode
  // instead of holding the t=0 circumscribed circle frozen for the entire 1.0s rollout!
  const float spin_sweep = effectiveSpinSweepRad(in.mode, in.spin_rate_radps, cfg_);
  std::vector<float> spin_sweep_h(H, spin_sweep);
  if (opt_yaw) {
    const float abs_spin0 = std::abs(in.spin_rate_radps);
    for (int t = 0; t < H; ++t) {
      const float w_spin_t =
          std::max(0.0f, abs_spin0 - cfg_.max_acc_wr_radps2 * (static_cast<float>(t) * dt));
      spin_sweep_h[t] = effectiveSpinSweepRad(in.mode, w_spin_t, cfg_);
    }
  }

  // Find closest path index & build lookahead helper
  size_t closest_i = 0;
  float best_d2 = 1e9f;
  for (size_t i = 0; i < path.size(); ++i) {
    const float d2 = (path[i] - in.pos_map).squaredNorm();
    if (d2 < best_d2) { best_d2 = d2; closest_i = i; }
  }

  auto findLookahead = [&](size_t start_idx, float dist_m) -> Eigen::Vector2f {
    float acc = 0.0f;
    for (size_t i = start_idx; i + 1 < path.size(); ++i) {
      acc += (path[i + 1] - path[i]).norm();
      if (acc >= dist_m) return path[i + 1];
    }
    return path.back();
  };

  const Eigen::Vector2f goal_xy = path.back();
  const Eigen::Vector2f goal_pt =
      (in.raw_goal_map.allFinite() && in.raw_goal_map.squaredNorm() > 1e-8f) ? in.raw_goal_map : goal_xy;
  const float dist_to_goal = (goal_xy - in.pos_map).norm();
  const bool ram_active = in.allow_goal_ram && (in.goal_ram_radius_m > 0.0f);
  const float ram_radius_core = ram_active ? std::min(in.goal_ram_radius_m, 0.55f) : 0.0f;
  const float r_body_eff = (in.mode == PassageMode::FREE_CRUISE)
                               ? (0.5f * std::sqrt(2.0f) * costmap.chassisWidth())
                               : (0.5f * costmap.chassisWidth());
  float ram_front_contact_r = ram_radius_core;
  if (ram_active) {
    if (in.goal_is_dynamic_occ) {
      // Dynamic enemy squatting on goal_pt: allow direct bumper contact bridging into the 0.55m core
      // without ever disabling unrelated surrounding walls.
      ram_front_contact_r = std::min(in.goal_ram_radius_m, 0.55f + 0.65f * r_body_eff);
    } else {
      // Static obstacle containing goal_pt: allow head-on penetration through only the target block face
      // facing goal_pt (depth bounded <= 0.65m), never disabling side walls or hard_safety.
      const float occ_depth = std::clamp(-costmap.signedDistance(goal_pt.x(), goal_pt.y()), 0.0f, 0.65f);
      ram_front_contact_r = std::min(in.goal_ram_radius_m, std::max(0.55f, occ_depth) + r_body_eff);
    }
  }

  // Targeted goal-footprint RAM masking:
  // - Full ESDF suppression ONLY inside the tight target-occupant core (dist <= min(ram_radius, 0.55m))
  // - Direct head-on contact shell (dist <= ram_front_contact_r AND outward ESDF gradient points strictly
  //   away from goal_pt) so our chassis bumper bridges cleanly onto the target occupant without disabling side walls.
  // - Hard safety (arena border / exterior unknown / cliffs) is NEVER suppressed anywhere!
  auto shouldSuppressEsdfForRam = [&](const Eigen::Vector2f& q) -> bool {
    if (!ram_active) return false;
    const Eigen::Vector2f to_g = goal_pt - q;
    const float d_g = to_g.norm();
    if (d_g <= ram_radius_core) return true;
    if (d_g <= ram_front_contact_r && d_g > 1e-4f) {
      const Eigen::Vector2f grad = costmap.signedGradient(q.x(), q.y());
      const float gn = grad.norm();
      if (gn > 0.05f && (grad.dot(to_g) / (gn * d_g)) < -0.55f) {
        return true;
      }
    }
    return false;
  };
  const bool robot_in_ram_contact = shouldSuppressEsdfForRam(in.pos_map);

  const float base_max_dv = cfg_.max_acc_xy_mps2 * dt;
  const float max_dv_tick = cfg_.max_acc_xy_mps2 * control_dt;
  const float step0_slew_dv = has_last_vel_cmd_ ? max_dv_tick : std::max(max_dv_tick, base_max_dv);

  const Eigen::Vector2f path_look = findLookahead(closest_i, std::min(dist_to_goal, 0.65f));
  const Eigen::Vector2f desired_dir_raw = path_look - in.pos_map;
  const Eigen::Vector2f desired_dir =
      (desired_dir_raw.norm() > 1e-3f) ? Eigen::Vector2f(desired_dir_raw.normalized()) : Eigen::Vector2f::Zero();

  auto clampSpeed = [](Eigen::Vector2f v, float lim) -> Eigen::Vector2f {
    if (!v.allFinite()) return Eigen::Vector2f::Zero();
    const float n = v.norm();
    return (n > lim && n > 1e-6f) ? Eigen::Vector2f(v * (lim / n)) : v;
  };

  auto closestOnSeg = [](const Eigen::Vector2f& q, const Eigen::Vector2f& a,
                         const Eigen::Vector2f& b) -> Eigen::Vector2f {
    const Eigen::Vector2f ab = b - a;
    const float len2 = ab.squaredNorm();
    if (len2 < 1e-8f) return a;
    const float s = std::clamp((q - a).dot(ab) / len2, 0.0f, 1.0f);
    return a + s * ab;
  };

  // Update slew-bounded physical plant velocity estimate vel_est_, rejecting non-finite or >1.10*phys_cap spikes.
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
      // Track immediately when a valid measurement converges back toward our commanded velocity
      // (clean post-impact recovery); slew-limit sudden jumps away from command.
      const bool recovering_toward_cmd =
          has_last_vel_cmd_ &&
          ((v_meas - last_vel_cmd_).squaredNorm() < (vel_est_ - last_vel_cmd_).squaredNorm());
      vel_est_ = (!recovering_toward_cmd && dn > max_obs_step)
                     ? Eigen::Vector2f(vel_est_ + dv_meas * (max_obs_step / dn))
                     : v_meas;
    }
  }

  // Decoupled step-0 control-slew anchor (u_prev_cmd) vs plant velocity (vel_est_):
  // - Control slew is anchored to last_vel_cmd_ (initialized from vel_est_ only on first tick after full stop),
  //   with per-tick increment max_dv_tick = max_acc_xy_mps2 * control_dt_s.
  // - Generous closed-loop tracking-lag budget v_lag_max (0.90 m/s flat open ground; 1.50 m/s on slopes,
  //   SLOPE_ALIGN, and TUNNEL_DUCK) breaks static friction, 20-deg ramp gravity rollback, and 0.80m chute
  //   restarts cleanly without windup.
  // - Forward thrust is ONLY capped along the inward normal into an impenetrable hard-safety or deep static
  //   wall (start_cl < -0.025m & v_cand . (-grad) > 0, bypassed inside active goal-ram contact).
  const Eigen::Vector2f u_prev_cmd = has_last_vel_cmd_ ? clampSpeed(last_vel_cmd_, vmax) : vel_est_;
  const bool high_torque_terrain =
      in.on_slope || (in.mode == PassageMode::SLOPE_ALIGN) || (in.mode == PassageMode::TUNNEL_DUCK);
  const float v_lag_max = high_torque_terrain ? 1.50f : 0.90f;

  const float start_cl = costmap.sweptSquareClearance(in.pos_map.x(), in.pos_map.y(), in.yaw_base_map, spin_sweep);
  const float start_hard_cl =
      costmap.hasHardSafety()
          ? costmap.hardSafetyClearance(in.pos_map.x(), in.pos_map.y(), in.yaw_base_map, spin_sweep)
          : 10.0f;
  // First-principles Disturbance Observer (DOB) for slope gravity / surface drag:
  // When in clear space on a slope (NEVER jammed against a wall!), track persistent velocity tracking deficit
  // (u_prev_cmd - vel_est_) so the rollout model accounts for real gravity rollback instead of procrastinating!
  const bool dob_clear_space = (start_cl > 0.06f) && (!costmap.hasHardSafety() || start_hard_cl > 0.06f);
  if (in.on_slope && has_last_vel_cmd_ && !vel_corrupted && dob_clear_space) {
    const Eigen::Vector2f deficit = u_prev_cmd - vel_est_;
    const float alpha_dob = std::clamp(control_dt / 0.18f, 0.05f, 0.35f);
    vel_drag_est_ = (1.0f - alpha_dob) * vel_drag_est_ + alpha_dob * deficit;
    const float dn = vel_drag_est_.norm();
    constexpr float kMaxSlopeDragMps = 0.90f;
    if (dn > kMaxSlopeDragMps && dn > 1e-6f) {
      vel_drag_est_ *= (kMaxSlopeDragMps / dn);
    }
  } else {
    vel_drag_est_ *= 0.80f;
    if (vel_drag_est_.squaredNorm() < 1e-4f) vel_drag_est_.setZero();
  }
  const Eigen::Vector2f start_hard_grad =
      (costmap.hasHardSafety() && start_hard_cl < -0.015f)
          ? costmap.hardSafetyGradient(in.pos_map.x(), in.pos_map.y())
          : Eigen::Vector2f::Zero();
  const Eigen::Vector2f start_wall_grad =
      (!robot_in_ram_contact && start_cl < -0.025f)
          ? costmap.signedGradient(in.pos_map.x(), in.pos_map.y())
          : Eigen::Vector2f::Zero();

  const float v_est_par_all = (desired_dir.squaredNorm() > 0.5f) ? vel_est_.dot(desired_dir) : 0.0f;
  const Eigen::Vector2f v_est_perp_all =
      (desired_dir.squaredNorm() > 0.5f) ? Eigen::Vector2f(vel_est_ - v_est_par_all * desired_dir) : Eigen::Vector2f::Zero();
  // When moving opposite to desired path, braking toward 0 along desired_dir is always allowed without reverse lock.
  const Eigen::Vector2f v_plant_anchor =
      (desired_dir.squaredNorm() > 0.5f && v_est_par_all < 0.0f) ? v_est_perp_all : vel_est_;

  auto clampStep0Velocity = [&](Eigen::Vector2f v_cand) -> Eigen::Vector2f {
    if (!v_cand.allFinite()) v_cand = u_prev_cmd;

    Eigen::Vector2f v_res = v_cand;
    if (robot_in_ram_contact && (!costmap.hasHardSafety() || start_hard_cl >= 0.02f)) {
      const float ram_step = std::max(base_max_dv, 0.85f);
      const Eigen::Vector2f seg_pt = closestOnSeg(v_cand, v_plant_anchor, u_prev_cmd);
      Eigen::Vector2f dv = v_cand - seg_pt;
      const float dn = dv.norm();
      if (dn > ram_step && dn > 1e-6f) dv *= (ram_step / dn);
      v_res = seg_pt + dv;
    } else {
      // 1) Control slew relative to bumpless anti-windup segment [v_plant_anchor, u_prev_cmd]:
      //    advancing ahead of u_prev_cmd strictly obeys step0_slew_dv (max_dv_tick = max_acc * control_dt on
      //    continuous ticks = exact max_acc_xy_mps2 slew), while releasing unfulfilled tracking lag back
      //    toward v_plant_anchor incurs zero phantom braking lag!
      const Eigen::Vector2f seg_pt = closestOnSeg(v_cand, v_plant_anchor, u_prev_cmd);
      Eigen::Vector2f dv = v_cand - seg_pt;
      const float dn = dv.norm();
      if (dn > step0_slew_dv && dn > 1e-6f) dv *= (step0_slew_dv / dn);
      v_res = seg_pt + dv;
    }

    // 3) Closed-loop tracking-lag budget around vel_est_ (never forces reverse when braking opposing velocity).
    if (desired_dir.squaredNorm() > 0.5f) {
      const float vc_par = v_res.dot(desired_dir);
      const Eigen::Vector2f vc_perp = v_res - vc_par * desired_dir;
      const float par_lag_hi = std::max(base_max_dv, v_est_par_all + v_lag_max);
      const float par_lag_lo = std::min(0.0f, v_est_par_all) - v_lag_max;
      const float res_par = std::clamp(vc_par, par_lag_lo, par_lag_hi);
      const float perp_lag_lim =
          (!high_torque_terrain && v_est_par_all < -0.35f) ? base_max_dv : v_lag_max;
      Eigen::Vector2f d_perp = vc_perp - v_est_perp_all;
      const float dpn = d_perp.norm();
      if (dpn > perp_lag_lim && dpn > 1e-6f) d_perp *= (perp_lag_lim / dpn);
      v_res = res_par * desired_dir + (v_est_perp_all + d_perp);
    } else {
      Eigen::Vector2f lag = v_res - vel_est_;
      const float ln = lag.norm();
      if (ln > v_lag_max && ln > 1e-6f) v_res = vel_est_ + lag * (v_lag_max / ln);
    }

    // 4) Normal-only cap when actively jammed into an impenetrable hard-safety border or deep static wall.
    //    Tangential motion (e.g. axial thrust along a 0.80m chute) has v_cand . (-grad) ≈ 0 and is NEVER throttled!
    if (start_hard_grad.squaredNorm() > 0.0025f) {
      const Eigen::Vector2f n_into = -start_hard_grad.normalized();
      const float v_into = v_res.dot(n_into);
      if (v_into > 0.0f) {
        const float v_into_cap = std::max(0.0f, vel_est_.dot(n_into));
        if (v_into > v_into_cap) v_res -= (v_into - v_into_cap) * n_into;
      }
    }
    if (start_wall_grad.squaredNorm() > 0.0025f) {
      const Eigen::Vector2f n_into = -start_wall_grad.normalized();
      const float v_into = v_res.dot(n_into);
      if (v_into > 0.0f) {
        const float v_into_cap = std::max(0.0f, vel_est_.dot(n_into) + 0.25f);
        if (v_into > v_into_cap) v_res -= (v_into - v_into_cap) * n_into;
      }
    }

    return clampSpeed(v_res, vmax);
  };

  // Exact time-interpolated fractional warm-start shift (alpha = clamp(control_dt / dt, 0, 1); 0.4 for 20ms/50ms)
  if (static_cast<int>(warm_u_.size()) != H) {
    warm_u_.assign(H, Eigen::Vector3f::Zero());
    warm_u_valid_ = false;
  }
  if (warm_u_valid_) {
    if (desired_dir.squaredNorm() > 0.5f && warm_u_[0].head<2>().dot(desired_dir) < -0.25f &&
        (vel_corrupted || v_est_par_all >= -0.05f || in.vel_map.dot(desired_dir) < -0.35f)) {
      std::fill(warm_u_.begin(), warm_u_.end(), Eigen::Vector3f::Zero());
      warm_u_valid_ = false;
    } else {
      const float shift_alpha = std::clamp(control_dt / dt, 0.0f, 1.0f);
      for (int t = 0; t < H; ++t) {
        const int t_next = std::min(t + 1, H - 1);
        warm_u_[t] = (1.0f - shift_alpha) * warm_u_[t] + shift_alpha * warm_u_[t_next];
      }
    }
  }

  // Unified 3-DOF angular-rate limits shared across seeds, sampled rollouts, and blended output
  const float cur_yerr =
      (opt_yaw && in.use_axis_prior) ? std::abs(symmetricYawError90(in.target_axis_rad, in.yaw_base_map)) : 0.785f;
  // Full max_wr when misaligned (>20 deg), smoothly bounded to prevent violent corner-whipping in 0.80m tunnels
  // once already near-aligned (still leaves >=0.55 rad/s authority for ESDF micro-alignment under 8 deg SLAM drift).
  const float eff_max_wr = (in.mode == PassageMode::TUNNEL_DUCK)
                               ? std::clamp(0.55f + 3.0f * cur_yerr, 0.55f, cfg_.max_wr_radps)
                               : cfg_.max_wr_radps;
  const float init_w = opt_yaw ? std::clamp(last_wr_cmd_, -eff_max_wr, eff_max_wr) : 0.0f;
  const float max_dw_step = cfg_.max_acc_wr_radps2 * dt;
  const float eff_noise_wr = (in.mode == PassageMode::TUNNEL_DUCK)
                                 ? std::min(cfg_.noise_std_wr, std::max(0.25f, 0.45f * eff_max_wr))
                                 : cfg_.noise_std_wr;

  auto clampYawRate = [&](float w_cand, float prev_w) -> float {
    if (!opt_yaw) return 0.0f;
    if (!std::isfinite(w_cand)) w_cand = prev_w;
    const float w = std::clamp(w_cand, prev_w - max_dw_step, prev_w + max_dw_step);
    return std::clamp(w, -eff_max_wr, eff_max_wr);
  };

  // Gentle soft-wall grazing tolerance in 3-DOF corridors so minor drift / corner rub never deadlocks
  const float graze_tol =
      (in.mode == PassageMode::TUNNEL_DUCK)
          ? 0.035f
          : ((in.mode == PassageMode::SLOPE_ALIGN) ? 0.020f : 0.0f);

  // Build 1 deterministic Pure-Pursuit (+ symmetric yaw P-control) seed sequence
  std::vector<Eigen::Vector3f> seed_u(H, Eigen::Vector3f::Zero());
  {
    Eigen::Vector2f sp = in.pos_map;
    Eigen::Vector2f sv = u_prev_cmd;
    float syaw = in.yaw_base_map;
    float sw = init_w;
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
      const Eigen::Vector2f la = findLookahead(seed_idx, seed_la_dist);
      Eigen::Vector2f to_la = la - sp;
      const float d_la = to_la.norm();
      const float d_goal = (goal_xy - sp).norm();
      const float speed_cap = std::min(vmax, std::sqrt(2.0f * cfg_.max_acc_xy_mps2 * std::max(0.05f, d_goal)));
      Eigen::Vector2f v_des = (d_goal > 0.04f && d_la > 1e-3f) ? Eigen::Vector2f(to_la * (speed_cap / d_la))
                                                               : Eigen::Vector2f(0.f, 0.f);
      if (in.on_slope && vel_drag_est_.squaredNorm() > 1e-4f) {
        v_des = clampSpeed(v_des + vel_drag_est_, vmax);
      }

      const float sweep_t = spin_sweep_h[t];
      // If currently inside obstacle (and not inside tight target-occupant RAM mask), blend outward ESDF gradient!
      if (!shouldSuppressEsdfForRam(sp)) {
        const float cur_cl = costmap.sweptSquareClearance(sp.x(), sp.y(), syaw, sweep_t);
        const float seed_thresh = -graze_tol;
        if (cur_cl < seed_thresh) {
          const Eigen::Vector2f grad = costmap.signedGradient(sp.x(), sp.y());
          if (grad.norm() > 0.05f) {
            const Eigen::Vector2f gdir = grad.normalized();
            if (in.mode != PassageMode::FREE_CRUISE && cur_cl > seed_thresh - 0.045f) {
              // Grazing a narrow corridor side wall: strip inward wall velocity and add lateral centering
              // push WITHOUT slashing axial exit speed!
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
        const float hard_cl = costmap.hardSafetyClearance(sp.x(), sp.y(), syaw, sweep_t);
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
        sv = clampStep0Velocity(v_des);
      } else {
        Eigen::Vector2f dv = v_des - sv;
        if (dv.norm() > base_max_dv) dv = dv.normalized() * base_max_dv;
        sv = clampSpeed(sv + dv, vmax);
      }

      float wr_des = 0.0f;
      if (opt_yaw && in.use_axis_prior) {
        const float err = symmetricYawError90(in.target_axis_rad, syaw);
        wr_des = 4.0f * err;
      }
      const float wr = clampYawRate(wr_des, sw);
      seed_u[t] = Eigen::Vector3f(sv.x(), sv.y(), wr);
      sp += (sv - vel_drag_est_) * dt;
      syaw += wr * dt;
      sw = wr;
    }
  }

  // Optional 2nd deterministic seed: Analytical Cubic-Polynomial Optimal-Time Shot
  // (skipped in TUNNEL_DUCK and on slopes where zero-gravity terminal S-curves cause receding-horizon rollback!)
  std::vector<Eigen::Vector3f> shot_seed_u;
  const bool use_shot_seed =
      cfg_.enable_cubic_shot_seed && (in.mode != PassageMode::TUNNEL_DUCK) && !in.on_slope && dist_to_goal > 0.05f;
  if (use_shot_seed) {
    shot_seed_u.assign(H, Eigen::Vector3f::Zero());
    const float horizon_s = static_cast<float>(H) * dt;
    const float look_dist = std::min(dist_to_goal, vmax * horizon_s * 0.85f);
    const Eigen::Vector2f p1 = findLookahead(closest_i, std::max(0.35f, look_dist));
    Eigen::Vector2f v1 = Eigen::Vector2f::Zero();
    const bool terminal_brake = (dist_to_goal <= vmax * horizon_s * 0.95f);
    if (!terminal_brake) {
      const Eigen::Vector2f p1_next = findLookahead(closest_i, std::min(dist_to_goal, look_dist + 0.35f));
      Eigen::Vector2f tang = p1_next - p1;
      if (tang.norm() < 1e-3f) tang = p1 - in.pos_map;
      if (tang.norm() > 1e-3f) v1 = tang.normalized() * (0.75f * vmax);
    }

    const double T = std::clamp(
        optimalCubicShotTime(in.pos_map.cast<double>(), u_prev_cmd.cast<double>(),
                             p1.cast<double>(), v1.cast<double>(), static_cast<double>(vmax)),
        static_cast<double>(dt * 3.0f), static_cast<double>(horizon_s * 1.5f));
    const Eigen::Vector2d dp = (p1 - in.pos_map).cast<double>();
    const Eigen::Vector2d v0d = u_prev_cmd.cast<double>();
    const Eigen::Vector2d dv = v1.cast<double>() - v0d;
    const Eigen::Vector2d c1 = v0d;
    const Eigen::Vector2d c2 = 3.0 * (dp - v0d * T) / (T * T) - dv / T;
    const Eigen::Vector2d c3 = -2.0 * (dp - v0d * T) / (T * T * T) + dv / (T * T);

    Eigen::Vector2f prev_v = u_prev_cmd;
    float syaw = in.yaw_base_map;
    float sw = init_w;
    for (int t = 0; t < H; ++t) {
      const double tau = std::min(T, static_cast<double>(t + 1) * static_cast<double>(dt));
      Eigen::Vector2f v_des = (tau >= T && terminal_brake)
                                  ? Eigen::Vector2f(0.f, 0.f)
                                  : Eigen::Vector2f(((3.0 * c3 * tau + 2.0 * c2) * tau + c1).cast<float>());
      if (!v_des.allFinite()) v_des = seed_u[t].head<2>();
      Eigen::Vector2f v;
      if (t == 0) {
        v = clampStep0Velocity(v_des);
      } else {
        Eigen::Vector2f dvv = v_des - prev_v;
        if (dvv.norm() > base_max_dv) dvv = dvv.normalized() * base_max_dv;
        v = clampSpeed(prev_v + dvv, vmax);
      }

      float wr_des = 0.0f;
      if (opt_yaw && in.use_axis_prior) {
        const float err = symmetricYawError90(in.target_axis_rad, syaw);
        wr_des = 4.0f * err;
      }
      const float wr = clampYawRate(wr_des, sw);
      shot_seed_u[t] = Eigen::Vector3f(v.x(), v.y(), wr);
      prev_v = v;
      syaw += wr * dt;
      sw = wr;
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

  // Reference path cumulative arc-length & local travel-aligned passage axis
  // (use short 0.8m local lookahead for travel_dir so U-turn hairpins never flip longitudinal/lateral axis!)
  const size_t path_end = path.size() - 1;
  std::vector<float> path_s(path.size(), 0.0f);
  for (size_t i = 1; i < path.size(); ++i) {
    path_s[i] = path_s[i - 1] + (path[i] - path[i - 1]).norm();
  }
  const float total_path_s = path_s.back();
  const Eigen::Vector2f axis_look = findLookahead(closest_i, std::min(dist_to_goal, 0.80f));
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
  // Scale step-0 sampling noise proportionally to sqrt(control_dt / dt) so continuous 20ms step-0 exploration
  // stays well-proportioned to the 20ms slew ball rather than saturating uniformly onto its boundary.
  const float step0_noise_scale =
      has_last_vel_cmd_ ? std::sqrt(std::clamp(control_dt / dt, 0.25f, 1.0f)) : 1.0f;

  // Blend warm_u with deterministic seeds so replans & sharp corners respond immediately without lag;
  // when warm_u_ was just cleared (e.g. resetTrajectoryWarmStart), sample cleanly around seeds instead of zero!
  for (int k = num_seeds; k < total_rollouts; ++k) {
    const int sample_i = k - num_seeds;
    bool around_seed = false;
    bool around_shot = false;
    if (!warm_u_valid_) {
      around_shot = use_shot_seed && (sample_i >= K / 2);
      around_seed = !around_shot;
    } else {
      around_seed = (sample_i < K / 4);
      around_shot = use_shot_seed && !around_seed && (sample_i < (3 * K) / 8);
    }
    Eigen::Vector2f prev_v = u_prev_cmd;
    float prev_w = init_w;
    for (int t = 0; t < H; ++t) {
      const Eigen::Vector3f base = around_seed ? seed_u[t] : (around_shot ? shot_seed_u[t] : warm_u_[t]);
      const float ns = (t == 0) ? step0_noise_scale : 1.0f;
      Eigen::Vector2f v;
      if (aniso_tunnel_noise) {
        const float n_long = (cfg_.noise_std_vx * ns) * norm(rng_);
        const float n_lat = (cfg_.noise_std_vy * lat_noise_scale * ns) * norm(rng_);
        v.x() = base.x() + cos_axis * n_long - sin_axis * n_lat;
        v.y() = base.y() + sin_axis * n_long + cos_axis * n_lat;
      } else {
        v.x() = base.x() + (cfg_.noise_std_vx * ns) * norm(rng_);
        v.y() = base.y() + (cfg_.noise_std_vy * ns) * norm(rng_);
      }
      // Fixed-world acceleration clamp
      if (t == 0) {
        v = clampStep0Velocity(v);
      } else {
        Eigen::Vector2f dv = v - prev_v;
        if (dv.norm() > base_max_dv) dv = dv.normalized() * base_max_dv;
        v = clampSpeed(prev_v + dv, vmax);
      }

      float w = 0.0f;
      if (opt_yaw) {
        w = clampYawRate(base.z() + (eff_noise_wr * ns) * norm(rng_), prev_w);
      }
      all_u[static_cast<size_t>(k) * H + t] = Eigen::Vector3f(v.x(), v.y(), w);
      prev_v = v;
      prev_w = w;
    }
  }

  // Precompute active moving obstacles once before parallel rollout scoring:
  // ALWAYS keep moving obstacles ACTIVE when their current position is > 0.55m from goal_pt
  // (still dodge crossing enemies on the way to an occupied goal, while pushing an enemy squatting ON goal_pt!).
  struct PrecompMovingObs {
    Eigen::Vector2f pos{0.f, 0.f};
    Eigen::Vector2f vel{0.f, 0.f};
    Eigen::Vector2f dir{1.f, 0.f};
    float speed = 0.0f;
    float radius_m = 0.25f;
    bool fast_mover = false;
  };
  std::vector<PrecompMovingObs> active_moving_obs;
  if (in.mode != PassageMode::TUNNEL_DUCK) {
    const auto& moving_obs = costmap.movingObstacles();
    active_moving_obs.reserve(moving_obs.size());
    for (const auto& mo : moving_obs) {
      const float spd2 = mo.vel.squaredNorm();
      if (!std::isfinite(spd2) || spd2 < 0.04f || !mo.pos.allFinite()) continue;
      if (ram_active && (mo.pos - goal_pt).squaredNorm() <= 0.55f * 0.55f) continue;
      PrecompMovingObs pm;
      pm.pos = mo.pos;
      pm.vel = mo.vel;
      pm.speed = std::sqrt(spd2);
      pm.dir = mo.vel / pm.speed;
      pm.radius_m = std::isfinite(mo.radius_m) ? std::max(0.10f, mo.radius_m) : 0.25f;
      pm.fast_mover = (pm.speed >= 0.25f);
      active_moving_obs.push_back(pm);
    }
  }

  const float r_pred_robot = (in.mode == PassageMode::FREE_CRUISE) ? 0.42f : 0.31f;
  // In TUNNEL_DUCK:
  // - Relax prior path lateral pull so narrow-chute ESDF self-centers cleanly even under localization drift.
  // - Allow 3.5cm soft terrain-graze tolerance (2.0cm in SLOPE_ALIGN) with gentle canyon-centering cost
  //   and boosted forward progress (1.5x in TUNNEL_DUCK) so minor wall rub/drift NEVER deadlocks!
  const float w_path_eff = (in.mode == PassageMode::TUNNEL_DUCK) ? (0.25f * cfg_.weight_path) : cfg_.weight_path;
  const float w_prog_eff = (in.mode == PassageMode::TUNNEL_DUCK) ? (1.5f * cfg_.weight_progress) : cfg_.weight_progress;
  const float safe_margin = (in.mode == PassageMode::TUNNEL_DUCK)
                                ? 0.045f
                                : ((in.mode == PassageMode::SLOPE_ALIGN) ? 0.055f : 0.09f);

  auto evaluateTrajectory = [&](const Eigen::Vector3f* seq, float& hard_cost_out,
                                float& deep_obs_cost_out) -> float {
    Eigen::Vector2f p = in.pos_map;
    float yaw = in.yaw_base_map;
    Eigen::Vector2f prev_v = u_prev_cmd;
    float prev_w = init_w;
    float J = 0.0f;
    float hard_J = 0.0f;
    float deep_J = 0.0f;
    size_t local_idx = closest_i;

    float best_pd2 = (path[local_idx] - p).squaredNorm();
    for (int t = 0; t < H; ++t) {
      const Eigen::Vector3f u = seq[t];
      // Propagate rollout with disturbance-observer drag compensation on slopes so MPPI naturally generates
      // full uphill breakaway thrust instead of procrastinating at a gravity equilibrium!
      const Eigen::Vector2f u_eff = u.head<2>() - vel_drag_est_;
      const Eigen::Vector2f v_step =
          (t == 0 && !vel_corrupted) ? Eigen::Vector2f(0.5f * (vel_est_ + u_eff)) : u_eff;
      p += v_step * dt;
      yaw += u.z() * dt;
      const float sweep_t = spin_sweep_h[t];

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

      // 1. Path tracking + stage-wise progress cost (breaks receding-horizon procrastination on slopes & moving targets!)
      J += w_path_eff * best_pd2 * dt;
      const float stage_rem = std::max(0.0f, total_path_s - path_s[local_idx]);
      J += 0.65f * w_prog_eff * stage_rem * dt;

      // 2. Flush-edge overlapping disk Signed ESDF clearance (zero thin-pillar miss + canyon self-centering!)
      // Targeted RAM suppression applies ONLY inside the tight target-occupant footprint (<= 0.55m core or
      // head-on target contact); hard_safety_esdf_ is ALWAYS enforced everywhere!
      const bool suppress_esdf = shouldSuppressEsdfForRam(p);
      const float cl = costmap.sweptSquareClearance(p.x(), p.y(), yaw, sweep_t);
      float hard_cl = 10.0f;
      if (costmap.hasHardSafety() && (suppress_esdf || cl < 0.05f)) {
        hard_cl = costmap.hardSafetyClearance(p.x(), p.y(), yaw, sweep_t);
        const float hard_margin = 0.05f;
        float step_hard_J = 0.0f;
        if (hard_cl < 0.0f) {
          const float deep = -hard_cl;
          step_hard_J = cfg_.weight_obstacle * (0.25f + 220.0f * deep + 2400.0f * deep * deep) * dt;
        } else if (suppress_esdf && hard_cl < hard_margin) {
          const float pen = (hard_margin - hard_cl) / hard_margin;
          step_hard_J = cfg_.weight_obstacle * 0.25f * (pen * pen) * dt;
          const Eigen::Vector2f hgrad = costmap.hardSafetyGradient(p.x(), p.y());
          const float gn = hgrad.norm();
          if (gn > 0.05f) {
            const float v_into = std::max(0.0f, -u.head<2>().dot(hgrad / gn));
            const float allowed_v_into = vmax * std::clamp(hard_cl / hard_margin, 0.10f, 1.0f);
            if (v_into > allowed_v_into) {
              step_hard_J += 16.0f * (v_into - allowed_v_into) * (v_into - allowed_v_into) * dt;
            }
          }
        }
        hard_J += step_hard_J;
        if (suppress_esdf) {
          J += step_hard_J;
        }
      }

      const float pred_t = static_cast<float>(t + 1) * dt;
      if (!suppress_esdf) {
        // Avoid ghost-blocking a pass-behind path through the vacated t=0 footprint of a fast moving obstacle
        // once it has already moved clear along its trajectory (only when clear of hard_safety!).
        float esdf_attenuation = 1.0f;
        if (!active_moving_obs.empty() && pred_t >= 0.25f && cl < safe_margin && hard_cl >= 0.05f) {
          for (const auto& mo : active_moving_obs) {
            if (mo.speed < 0.40f) continue;
            const Eigen::Vector2f pred_p = mo.pos + mo.vel * pred_t;
            const float d_from_start = (p - mo.pos).norm();
            const float d_from_pred = (p - pred_p).norm() - (r_pred_robot + mo.radius_m);
            if (d_from_start <= mo.radius_m + 0.25f && d_from_pred > 0.15f &&
                (pred_p - mo.pos).norm() > mo.radius_m + 0.20f) {
              esdf_attenuation = 0.25f;
              break;
            }
          }
        }

        const float margin_scale = (in.mode == PassageMode::TUNNEL_DUCK) ? 0.16f : 0.25f;
        const float hard_thresh = -graze_tol;
        if (cl < hard_thresh) {
          // Genuine wall collision beyond allowable light graze: continuous at cl = hard_thresh, steep ramp!
          const float deep = hard_thresh - cl;
          const float lin_k = (in.mode == PassageMode::TUNNEL_DUCK) ? 130.0f : 220.0f;
          const float quad_k = (in.mode == PassageMode::TUNNEL_DUCK) ? 1800.0f : 2400.0f;
          const float step_obs =
              esdf_attenuation * cfg_.weight_obstacle * (margin_scale + lin_k * deep + quad_k * deep * deep) * dt;
          J += step_obs;
          deep_J += step_obs;
        } else if (cl < safe_margin) {
          const float span = std::max(0.01f, safe_margin - hard_thresh);
          const float pen = (safe_margin - cl) / span;
          J += esdf_attenuation * cfg_.weight_obstacle * margin_scale * (pen * pen) * dt;
          // Directional anti-ramming only outside TUNNEL_DUCK (inside tunnels, the soft canyon gradient
          // centers laterally cleanly without injecting axial/braking hesitation!)
          if (in.mode != PassageMode::TUNNEL_DUCK && esdf_attenuation > 0.5f) {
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
      }

      // 2b. Time-indexed predictive avoidance of moving dynamic obstacles:
      //     ALWAYS active outside TUNNEL_DUCK (including during goal_ram for every mover > 0.55m from goal_pt!).
      //     Includes smooth near-t=0 anti-double-counting and fast-mover forward-cone pass-behind preference.
      if (!active_moving_obs.empty()) {
        const float mo_body_w = std::clamp(0.35f + 0.25f * static_cast<float>(t), 0.35f, 1.0f);
        for (const auto& mo : active_moving_obs) {
          const Eigen::Vector2f pred_p = mo.pos + mo.vel * pred_t;
          const Eigen::Vector2f rel = p - pred_p;
          const float r_comb = r_pred_robot + mo.radius_m;
          const float d_mo = rel.norm() - r_comb;
          const float s_ahead = rel.dot(mo.dir);

          if (d_mo < 0.0f) {
            const float step_mo = mo_body_w * cfg_.weight_obstacle * (18.0f + 140.0f * (-d_mo)) * dt;
            J += step_mo;
            deep_J += step_mo;
          } else {
            const float soft_buf = (mo.fast_mover && s_ahead < -0.10f) ? 0.15f : 0.25f;
            if (d_mo < soft_buf) {
              const float pen = (soft_buf - d_mo) / soft_buf;
              J += mo_body_w * cfg_.weight_obstacle * 0.9f * (pen * pen) * dt;
            }
          }

          // Pass-behind symmetry breaker for fast crossing robots (|v| >= 0.25 m/s):
          // smoothly penalize cutting across the forward cone [pred_p, pred_p + vel * 0.22s] directly in front of
          // an oncoming robot so MPPI naturally yields/curves behind its tail instead of racing its bumper!
          if (mo.fast_mover && s_ahead > 0.0f) {
            const float fwd_w = std::clamp(s_ahead / 0.12f, 0.0f, 1.0f);
            const float lead_len = mo.speed * 0.22f;
            const float s_clamped = std::clamp(s_ahead, 0.0f, lead_len);
            const Eigen::Vector2f cone_pt = pred_p + mo.dir * s_clamped;
            const float cone_margin = 0.22f;
            const float d_cone = (p - cone_pt).norm() - r_comb;
            if (d_cone < cone_margin) {
              const float speed_scale = std::clamp((mo.speed - 0.25f) / 1.0f, 0.25f, 1.25f);
              const float pen = (cone_margin - std::max(0.0f, d_cone)) / cone_margin;
              const float deep = std::max(0.0f, -d_cone);
              const float step_cone =
                  fwd_w * cfg_.weight_obstacle * speed_scale * (1.2f * pen * pen + 14.0f * deep) * dt;
              J += step_cone;
              if (deep > 0.0f) deep_J += step_cone;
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

    hard_cost_out = hard_J;
    deep_obs_cost_out = deep_J;
    return J;
  };

  std::vector<float> costs(total_rollouts, 0.0f);
  std::vector<float> hard_costs(total_rollouts, 0.0f);
  std::vector<float> deep_obs_costs(total_rollouts, 0.0f);

  #pragma omp parallel for schedule(static) num_threads(4)
  for (int k = 0; k < total_rollouts; ++k) {
    costs[k] = evaluateTrajectory(all_u.data() + static_cast<size_t>(k) * H, hard_costs[k], deep_obs_costs[k]);
  }

  // Softmax weighted blend (MPPI update; NaN-safe fallback to deterministic seed_u)
  float min_J = std::numeric_limits<float>::infinity();
  int best_k = -1;
  for (int k = 0; k < total_rollouts; ++k) {
    if (std::isfinite(costs[k]) && costs[k] < min_J) {
      min_J = costs[k];
      best_k = k;
    }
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
      u.z() = opt_yaw ? std::clamp(u.z(), -eff_max_wr, eff_max_wr) : 0.0f;
      warm_u_[t] = u;
    }
    // Enforce step-0 kinematics & safety bounds on blended output
    warm_u_[0].head<2>() = clampStep0Velocity(warm_u_[0].head<2>());
    warm_u_[0].z() = clampYawRate(warm_u_[0].z(), init_w);

    // Post-blend multimodal obstacle-valley & saddle-stall safety guard:
    // In unimodal regions, Jensen's inequality gives blend_J <= min_J + O(1); when softmax averaging
    // splits across left/right modes around an obstacle, the blend either hits the obstacle (blend_hard/deep)
    // or stalls in a high-cost saddle (blend_J >> min_J). Fall back smoothly toward best_k!
    if (best_k >= 0) {
      float blend_hard = 0.0f, blend_deep = 0.0f;
      const float blend_J = evaluateTrajectory(warm_u_.data(), blend_hard, blend_deep);
      const float best_hard = hard_costs[best_k];
      const float best_deep = deep_obs_costs[best_k];
      const bool blend_worse_collision =
          !std::isfinite(blend_J) || (blend_hard > best_hard + 2.0f) || (blend_deep > best_deep + 4.0f);
      const bool blend_multimodal_saddle =
          std::isfinite(blend_J) && (blend_J > min_J + 3.0f) &&
          (best_hard <= blend_hard + 0.5f) && (best_deep <= blend_deep + 1.0f);
      if (blend_worse_collision || blend_multimodal_saddle) {
        const Eigen::Vector3f* best_seq = all_u.data() + static_cast<size_t>(best_k) * H;
        std::vector<Eigen::Vector3f> mid_u(H);
        for (int t = 0; t < H; ++t) {
          mid_u[t] = 0.5f * (warm_u_[t] + best_seq[t]);
          if (mid_u[t].head<2>().norm() > vmax) mid_u[t].head<2>() = mid_u[t].head<2>().normalized() * vmax;
          mid_u[t].z() = opt_yaw ? std::clamp(mid_u[t].z(), -eff_max_wr, eff_max_wr) : 0.0f;
        }
        mid_u[0].head<2>() = clampStep0Velocity(mid_u[0].head<2>());
        mid_u[0].z() = clampYawRate(mid_u[0].z(), init_w);
        float mid_hard = 0.0f, mid_deep = 0.0f;
        const float mid_J = evaluateTrajectory(mid_u.data(), mid_hard, mid_deep);
        if (std::isfinite(mid_J) && mid_hard <= best_hard + 1.0f && mid_deep <= best_deep + 3.0f &&
            mid_J <= min_J + 2.0f && (!std::isfinite(blend_J) || mid_J < blend_J)) {
          warm_u_.swap(mid_u);
        } else {
          for (int t = 0; t < H; ++t) warm_u_[t] = best_seq[t];
        }
      }
    }
  }
  for (int t = 0; t < H; ++t) {
    if (!warm_u_[t].allFinite()) warm_u_[t].setZero();
  }
  warm_u_valid_ = true;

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
    min_cl = std::min(min_cl, costmap.sweptSquareClearance(p.x(), p.y(), yaw, spin_sweep_h[t]));
  }
  out.min_predicted_clearance_m = min_cl;
  out.solve_time_ms = std::chrono::duration<double, std::milli>(clock::now() - t0).count();
  return out;
}

}  // namespace sentry_nav_core
