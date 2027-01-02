/**
 * @file prediction.cpp
 * @brief 从激光后验重放惯性测量并生成高频预测；激光断流时自动切入有界运动学航位推算。
 */
#include "zlio/prediction.hpp"

#include <algorithm>
#include <cmath>

#include "zlio/state.hpp"

namespace zlio {

void OutputPredictor::propagateBoundedStep(ErrorStateFilter& filter, const Imu& left,
                                           const Imu& right, TrackingState mode,
                                           const KinematicPrior& prior) {
    const double dt = seconds(right.time - left.time);
    if (!(dt > 0.0) || !std::isfinite(dt))
        return;

    State s = filter.state();
    Mat15 P = filter.covariance();

    // 1. Keep gyro-integrated attitude accurate (using calibrated gyro_bias), NO accelerometer double-integration!
    const Vec3 omega = 0.5 * (left.angular_velocity + right.angular_velocity) - s.gyro_bias;
    const Eigen::Quaterniond dq(rotationIncrement(omega, dt));
    s.pose.rotation = (s.pose.rotation * dq).normalized();

    // 2. Exponentially damp linear velocity toward bounded kinematic prior (or smoothly to 0).
    const double base_cap =
        (mode == TrackingState::LidarBlackout) ? prior.blackout_max_speed_mps : prior.max_speed_mps;
    const double speed_cap = std::max(0.1, base_cap + std::max(0.0, prior.lever_arm_margin_mps));
    Vec3 v_target = (prior.valid && prior.velocity_world.allFinite()) ? prior.velocity_world
                                                                      : Vec3::Zero();
    const double target_xy_norm = v_target.head<2>().norm();
    if (target_xy_norm > speed_cap && target_xy_norm > 1e-6)
        v_target.head<2>() *= (speed_cap / target_xy_norm);
    // Never integrate unbounded vertical velocity during LiDAR outage.
    v_target.z() = std::clamp(v_target.z(), -0.35, 0.35);

    const double tau_xy = prior.valid ? 0.12 : 0.25;
    const double alpha_xy = 1.0 - std::exp(-dt / tau_xy);
    const double alpha_z = 1.0 - std::exp(-dt / 0.10);

    const Vec3 v_prev = s.velocity.allFinite() ? s.velocity : Vec3::Zero();
    Vec3 v_next;
    v_next.head<2>() = v_prev.head<2>() + alpha_xy * (v_target.head<2>() - v_prev.head<2>());
    v_next.z() = v_prev.z() + alpha_z * (v_target.z() - v_prev.z());
    const double next_xy_norm = v_next.head<2>().norm();
    if (next_xy_norm > speed_cap && next_xy_norm > 1e-6)
        v_next.head<2>() *= (speed_cap / next_xy_norm);
    v_next.z() = std::clamp(v_next.z(), -0.5, 0.5);

    // 3. Trapezoidal bounded position integration (zero quadratic accelerometer runaway).
    s.pose.position += 0.5 * (v_prev + v_next) * dt;
    s.velocity = v_next;
    s.time = right.time;

    // 4. Gently inflate position/velocity/rotation covariance while staying bounded & strictly SPD.
    const double pos_grow = (mode == TrackingState::LidarBlackout ? 0.40 : 0.15) * dt;
    const double rot_grow = 0.01 * dt;
    const double vel_grow = 0.25 * dt;
    for (int i = 0; i < 3; ++i) {
        P(i, i) = std::min(25.0, std::max(1e-6, P(i, i) + pos_grow));
        P(3 + i, 3 + i) = std::min(1.0, std::max(1e-6, P(3 + i, 3 + i) + rot_grow));
        P(6 + i, 6 + i) = std::min(4.0, std::max(1e-6, P(6 + i, 6 + i) + vel_grow));
    }
    P = 0.5 * (P + P.transpose()).eval();
    if (!numericallyPositiveCovariance(P)) {
        P = Mat15::Identity() * 0.25;
        P.topLeftCorner<3, 3>() = Mat3::Identity() * 1.0;
        P.bottomRightCorner<6, 6>() = Eigen::Matrix<double, 6, 6>::Identity() * 1e-4;
    }
    filter.reset(s, P);
}

/// 加入有序 IMU 样本，并在已接受后验后推进高频预测（向后兼容接口）。
std::optional<Estimate> OutputPredictor::addImu(const Imu& sample) {
    auto out = addImuWithPrior(sample, KinematicPrior{});
    if (!out)
        return std::nullopt;
    return out->estimate;
}

/// 加入有序 IMU 样本，按激光新鲜度在正常惯性积分与有界运动学航位推算间平滑切换。
std::optional<PredictionOutput> OutputPredictor::addImuWithPrior(const Imu& sample,
                                                                 const KinematicPrior& prior) {
    if (!imus_.push(sample) || !initialized_ || sample.time <= predictor_.state().time)
        return std::nullopt;
    if (!imus_.covers(predictor_.state().time))
        throw InputDiscontinuity("prediction state precedes the retained IMU history watermark");

    const double coast_s = std::clamp(prior.coast_start_s, 0.05, 1.0);
    const double blackout_s = std::max(coast_s + 0.1, prior.blackout_start_s);
    coast_start_s_ = coast_s;

    const double lidar_age_s = std::max(0.0, seconds(sample.time - last_lidar_time_));
    if (lidar_age_s <= coast_s) {
        tracking_state_ = TrackingState::Tracking;
        predictor_.predict(imus_.at(predictor_.state().time), sample, gravity_, noise_);
    } else if (lidar_age_s <= blackout_s) {
        tracking_state_ = TrackingState::CoastingDegraded;
        propagateBoundedStep(predictor_, imus_.at(predictor_.state().time), sample,
                             tracking_state_, prior);
    } else {
        tracking_state_ = TrackingState::LidarBlackout;
        propagateBoundedStep(predictor_, imus_.at(predictor_.state().time), sample,
                             tracking_state_, prior);
    }
    return PredictionOutput{predictor_.estimate(), lidar_age_s, tracking_state_};
}

/// 接受未被覆盖的后验，重放其后的 IMU 并清退不再需要的历史。
bool OutputPredictor::correct(const Estimate& posterior, std::optional<Vec3> gravity,
                              bool lidar_updated) {
    if (initialized_ && posterior.state.time <= posterior_time_)
        return false;
    // If already coasting/blackout and an unmatched (non-LiDAR-updated) frame arrives,
    // do NOT overwrite our bounded kinematic dead-reckoning state with raw IMU-only drift!
    if (initialized_ && !lidar_updated &&
        seconds(posterior.state.time - last_lidar_time_) > coast_start_s_) {
        posterior_time_ = posterior.state.time;
        if (gravity)
            gravity_ = *gravity;
        if (imus_.covers(posterior_time_))
            imus_.discardBefore(posterior_time_);
        return true;
    }
    reset(posterior, gravity, lidar_updated);
    return true;
}

/// 构造新的预测状态，重传播成功后一起替换后验水位、重力与预测结果。
void OutputPredictor::reset(const Estimate& posterior, std::optional<Vec3> gravity,
                            bool lidar_updated) {
    if (const auto minimum = imus_.minimumTime(); minimum && posterior.state.time < *minimum)
        throw InputDiscontinuity("posterior state precedes the retained IMU history watermark");
    Imu left = imus_.at(posterior.state.time);
    const Vec3 next_gravity = gravity.value_or(gravity_);
    const Time next_lidar_time =
        (lidar_updated || !initialized_) ? posterior.state.time : last_lidar_time_;
    ErrorStateFilter next;
    next.reset(posterior.state, posterior.covariance);
    KinematicPrior replay_prior;
    replay_prior.coast_start_s = coast_start_s_;
    TrackingState next_state = TrackingState::Tracking;
    for (const auto& sample : imus_.samples()) {
        if (sample.time <= left.time)
            continue;
        const Imu right = sample;
        const double age_s = std::max(0.0, seconds(right.time - next_lidar_time));
        if (age_s <= coast_start_s_) {
            next_state = TrackingState::Tracking;
            next.predict(left, right, next_gravity, noise_);
        } else if (age_s <= replay_prior.blackout_start_s) {
            next_state = TrackingState::CoastingDegraded;
            propagateBoundedStep(next, left, right, next_state, replay_prior);
        } else {
            next_state = TrackingState::LidarBlackout;
            propagateBoundedStep(next, left, right, next_state, replay_prior);
        }
        left = right;
    }
    predictor_ = std::move(next);
    gravity_ = next_gravity;
    posterior_time_ = posterior.state.time;
    last_lidar_time_ = next_lidar_time;
    tracking_state_ = next_state;
    initialized_ = true;
    imus_.discardBefore(posterior_time_);
}

}  // namespace zlio
