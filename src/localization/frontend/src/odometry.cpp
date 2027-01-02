/**
 * @file odometry.cpp
 * @brief 编排启动、惯性传播、激光校正和地图提交。
 */
#include "zlio/odometry.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "preparation.hpp"
#include "zlio/state.hpp"
namespace zlio {
namespace {
/// 将倾角、速度与零偏不确定度搬到新误差图表，为位置和航向建立新规范先验。
Mat15 warmCovariance(const Estimate& previous, const Mat3& rotation, const Vec3& yaw_gradient,
                     const Config& config) {
    Mat15 retained = Mat15::Zero();
    retained.block<3, 3>(3, 3) = rotation - Vec3::UnitZ() * yaw_gradient.transpose();
    retained.block<3, 3>(6, 6) = rotation;
    retained.block<3, 3>(9, 9) = rotation;
    retained.block<3, 3>(12, 12) = rotation;
    Mat15 covariance = retained * previous.covariance * retained.transpose();
    const double gauge_variance = config.initialization.registration.initial_state_variance;
    covariance.topLeftCorner<3, 3>().diagonal().setConstant(gauge_variance);
    covariance(5, 5) += gauge_variance;
    return .5 * (covariance + covariance.transpose()).eval();
}
}  // namespace

/// 构造拥有独立职责的估计组件。
Odometry::Odometry(Config config, InputBufferLimits limits)
    : config_(normalizeConfig(std::move(config))),
      input_(config_, limits),
      initializer_(config_),
      sampler_(config_.sampling),
      observations_(std::make_unique<Preparation>(config_)),
      map_(config_.map),
      linearizer_(config_.association_threads),
      gravity_(0, 0, -config_.gravity) {
}
/// 释放估计会话及其工作区。
Odometry::~Odometry() = default;
/// 校验独立输出采样分辨率。
void Odometry::setOutputResolution(double resolution) {
    if (!std::isfinite(resolution) || resolution < 0 || (resolution > 0 && resolution < 1e-4))
        throw std::invalid_argument("output cloud resolution must be zero or at least 0.1 mm");
    observations_->setOutputResolution(resolution);
    output_resolution_ = resolution;
}
/// 建立新的 odom 规范，保留运动状态并从连续惯性历史恢复处理。
bool Odometry::resetWarm() {
    if (!initialized_ || !input_.imus().covers(filter_.state().time))
        return false;
    const Estimate previous = filter_.estimate();
    State state = previous.state;
    const Mat3 rotation = state.pose.rotation.toRotationMatrix();
    // 绕世界重力轴去掉航向，不改变 IMU 系中的重力方向；X 轴近竖直时使用 Y 轴。
    const bool use_x = rotation.col(0).head<2>().squaredNorm() > 1e-12;
    const Vec3 heading = rotation.col(use_x ? 0 : 1);
    const double yaw =
        use_x ? std::atan2(heading.y(), heading.x()) : std::atan2(-heading.x(), heading.y());
    const Vec3 yaw_gradient(-heading.z() * heading.x() / heading.head<2>().squaredNorm(),
                            -heading.z() * heading.y() / heading.head<2>().squaredNorm(), 1.);
    const Mat3 world_rotation = Eigen::AngleAxisd(-yaw, Vec3::UnitZ()).toRotationMatrix();
    state.pose.rotation =
        (Eigen::Quaterniond(Eigen::AngleAxisd(-yaw, Vec3::UnitZ())) * state.pose.rotation)
            .normalized();
    state.pose.position.setZero();
    state.velocity = world_rotation * state.velocity;
    // Clamp/zero runaway velocity on warm reset so velocity-fuse recovery never copies >5m/s state back in!
    if (!state.velocity.allFinite() || state.velocity.norm() > 4.0) {
        state.velocity.setZero();
    }
    ErrorStateFilter next_filter;
    next_filter.reset(state, warmCovariance(previous, world_rotation, yaw_gradient, config_));
    auto next = std::make_unique<Preparation>(config_);
    next->setOutputResolution(output_resolution_);
    // 先准备和校验替代状态，再清理旧地图；重置时刻仍保留真实 IMU 插值支撑。
    input_.restartTracking(state.time);
    linearizer_.beginUpdate(0);
    map_.clear();
    observations_ = std::move(next);
    trajectory_ = Trajectory();
    sampler_ = AdaptiveSampler(config_.sampling);
    filter_ = std::move(next_filter);
    initialization_time_ = state.time;
    post_gap_check_frames_ = 0;
    post_gap_misses_ = 0;
    return true;
}
/// 接收惯性测量并尝试推进启动会话。
void Odometry::addImu(const Imu& sample) {
    if (!input_.addImu(sample))
        return;
    if (!initialized_)
        tryInitialize();
}
/// 接收雷达回波并尝试推进启动会话。
void Odometry::addScan(Scan scan) {
    input_.addScan(std::move(scan));
    if (!initialized_)
        tryInitialize();
}
/// 返回已提交后验或启动边界的时间。
std::optional<Time> Odometry::posteriorWatermark() const {
    return initialized_ ? std::optional<Time>(filter_.state().time) : input_.startupBoundary();
}
/// 安装启动会话生成的导航估计与种子地图。
void Odometry::acceptInitialization(const InitializationResult& result, Time end) {
    if (result.map.empty())
        throw std::logic_error("initialization handover requires an accepted seed map");
    filter_.reset(result.estimate.state, result.estimate.covariance);
    gravity_ = result.gravity;
    map_.insert(result.map);
    initialized_ = true;
    initialization_time_ = end;
    input_.start(end);
}
/// 依次处理具有完整惯性覆盖的启动扫描。
void Odometry::tryInitialize() {
    while (auto packet = input_.takeStartup()) {
        const auto boundary = input_.startupBoundary();
        if (!boundary) {
            if (packet->end < input_.imus().samples().front().time)
                continue;
            input_.advanceStartup(packet->end);
            continue;
        }
        if (packet->end > *boundary) {
            const auto bundle = input_.startupImus(packet->end);
            auto& points = packet->points;
            points.erase(
                std::remove_if(points.begin(), points.end(),
                               [&](const Point& point) { return point.time <= *boundary; }),
                points.end());
            if (points.empty())
                continue;
            if (auto result = initializer_.add(points, packet->end, bundle)) {
                acceptInitialization(*result, packet->end);
                return;
            }
            input_.advanceStartup(packet->end);
        } else {
            input_.advanceStartup(*boundary);
        }
    }
}
/// 顺序积分惯性区间并保存对应的名义轨迹。
void Odometry::predictTo(Time time) {
    const auto& history = input_.imus();
    const auto& samples = history.samples();
    Imu left = history.at(filter_.state().time);
    auto next = std::upper_bound(samples.begin(), samples.end(), left.time,
                                 [](Time stamp, const Imu& sample) { return stamp < sample.time; });
    while (left.time < time) {
        const Imu right = next != samples.end() && next->time <= time ? *next++ : history.at(time);
        trajectory_.append(filter_.predict(left, right, gravity_, config_.noise));
        left = right;
    }
}
/// 跨越激光空窗平滑前移滤波状态：仅用陀螺积分保持姿态精度，不进行无界加速度二次积分。
void Odometry::fastForwardAcrossGap(Time resume_begin, const std::optional<State>& kinematic_hint) {
    const State prev = filter_.state();
    if (resume_begin <= prev.time)
        return;
    const double gap_s = seconds(resume_begin - prev.time);
    State state = prev;

    // 1. Propagate orientation across [t_start, resume_begin] via gyro ONLY (keeps exact tilt & yaw).
    const auto& history = input_.imus();
    const auto& samples = history.samples();
    if (!samples.empty() && history.covers(resume_begin)) {
        const Time t_start = history.covers(prev.time)
                                 ? prev.time
                                 : std::min(resume_begin, history.minimumTime().value_or(resume_begin));
        if (t_start < resume_begin) {
            Imu left = history.at(t_start);
            auto next = std::upper_bound(
                samples.begin(), samples.end(), left.time,
                [](Time stamp, const Imu& sample) { return stamp < sample.time; });
            while (left.time < resume_begin) {
                const Imu right = (next != samples.end() && next->time <= resume_begin)
                                      ? *next++
                                      : history.at(resume_begin);
                const double dt = seconds(right.time - left.time);
                if (dt > 0.0 && std::isfinite(dt)) {
                    const Vec3 omega =
                        0.5 * (left.angular_velocity + right.angular_velocity) - state.gyro_bias;
                    state.pose.rotation =
                        (state.pose.rotation * Eigen::Quaterniond(rotationIncrement(omega, dt)))
                            .normalized();
                }
                left = right;
            }
        }
    }

    // 2. Adopt bounded kinematic dead-reckoned position/velocity if available, else damp smoothly.
    if (kinematic_hint && kinematic_hint->pose.position.allFinite() &&
        kinematic_hint->velocity.allFinite()) {
        const double dt_hint = std::clamp(seconds(resume_begin - kinematic_hint->time), -0.5, 0.5);
        Vec3 v_hint = kinematic_hint->velocity;
        if (v_hint.norm() > 4.0)
            v_hint = v_hint.normalized() * 4.0;
        state.pose.position = kinematic_hint->pose.position + v_hint * dt_hint;
        state.velocity = v_hint;
    } else {
        const double decay = std::exp(-gap_s / 0.25);
        state.velocity *= decay;
        if (!state.velocity.allFinite() || state.velocity.norm() > 4.0)
            state.velocity.setZero();
    }
    state.time = resume_begin;

    // 3. Preserve calibrated biases & tilt covariance while inflating pose/velocity uncertainty.
    Mat15 cov = filter_.covariance();
    const double pos_add = std::min(4.0, 0.25 * gap_s * gap_s + 0.10);
    const double vel_add = std::min(2.0, 0.25 * gap_s + 0.10);
    const double yaw_add = std::min(0.25, 0.02 * gap_s + 0.005);
    for (int i = 0; i < 3; ++i) {
        cov(i, i) += pos_add;
        cov(6 + i, 6 + i) += vel_add;
    }
    cov(5, 5) += yaw_add;
    cov = 0.5 * (cov + cov.transpose()).eval();
    if (!numericallyPositiveCovariance(cov))
        cov = initialCovariance(config_.initial_uncertainty);

    filter_.reset(state, cov);
    trajectory_ = Trajectory();
    auto next_obs = std::make_unique<Preparation>(config_);
    next_obs->setOutputResolution(output_resolution_);
    observations_ = std::move(next_obs);
    sampler_ = AdaptiveSampler(config_.sampling);
    initialization_time_ = resume_begin;

    // After a long blackout (>0.6s), robot may have displaced >0.5m from the pre-blackout local map;
    // clear VoxelMap while preserving gravity & biases so the first returning scan immediately seeds
    // a clean local map and LocalizerNode can relocalize globally without a 2s cold restart!
    if (gap_s > 0.60) {
        map_.clear();
        linearizer_.beginUpdate(0);
        post_gap_check_frames_ = 0;
        post_gap_misses_ = 0;
    } else {
        post_gap_check_frames_ = 3;
        post_gap_misses_ = 0;
    }
    input_.fastForwardTo(resume_begin);
}

/// 处理一个观测端点并按融合状态提交后验。
FrameResult Odometry::process(Time end) {
    const Time observation_begin = input_.consumed();
    predictTo(end);
    const Time begin =
        std::max({end - nanoseconds(config_.window.maximum_interval), initialization_time_,
                  input_.imus().minimumTime().value_or(initialization_time_)});
    const Vec6 curvature = trajectory_.curvature(input_.imus(), filter_.state(), begin);
    auto sampled = observations_->build(input_.points(end), filter_.state(), trajectory_,
                                        {initialization_time_, input_.consumed()}, sampler_);
    UpdateResult update;
    Linearization last_observation;
    State last_linearization;
    const Pose predicted_pose = filter_.state().pose;
    // 每个有界观测区间只融合一次，不用点数替代几何信息判断。
    {
        linearizer_.beginUpdate(sampled.update.size());
        update = filter_.update(
            [&](const State& state, const Mat15& covariance) {
                last_linearization = state;
                last_observation = linearizer_.linearize(sampled.update, map_, state, covariance);
                // 观测校正与时间采样使用同一份信息。
                return last_observation;
            },
            config_.maximum_iterations, config_.convergence_tolerance);
    }
    if (update.accepted) {
        Pose correction;
        correction.rotation = filter_.state().pose.rotation * predicted_pose.rotation.conjugate();
        correction.position =
            filter_.state().pose.position - correction.rotation * predicted_pose.position;

        trajectory_.correct(input_.consumed(), correction);
        observations_->commit(&correction);
    } else {
        observations_->commit(nullptr);
    }
    // NEVER poison VoxelMap with unmatched / heavily occluded frames (< 20 matches or !accepted);
    // only allow seeding when the map is empty (right after warm reset / post-blackout warm resume).
    constexpr std::size_t kMinValidMatches = 20;
    const bool valid_lidar_update = update.accepted && last_observation.count >= kMinValidMatches;
    const bool seed_empty_map = (map_.size() == 0) && !sampled.merge.empty();
    if (seed_empty_map || valid_lidar_update) {
        map_.insert(sampled.merge, filter_.estimate());
    }
    if (post_gap_check_frames_ > 0) {
        --post_gap_check_frames_;
        if (valid_lidar_update) {
            post_gap_check_frames_ = 0;
            post_gap_misses_ = 0;
        } else if (++post_gap_misses_ >= 2) {
            // Short gap drifted too far from old local map: clear & re-seed on next scan!
            map_.clear();
            linearizer_.beginUpdate(0);
            post_gap_check_frames_ = 0;
            post_gap_misses_ = 0;
        }
    }
    double next_interval = config_.window.maximum_interval;
    if (last_observation.count > 0 && update.accepted) {
        const Mat15 chart = priorErrorJacobian(filter_.state(), last_linearization);
        const Mat6 info =
            (chart.transpose() * last_observation.information * chart).topLeftCorner<6, 6>();
        next_interval = observationInterval(filter_.state(), info, last_observation.count,
                                            curvature, config_.window);
    }
    input_.advance(end, next_interval);
    const Time oldest = end - nanoseconds(config_.window.maximum_interval);
    trajectory_.discardBefore(oldest);
    FrameResult result;
    result.estimate = filter_.estimate();
    result.angular_velocity = input_.imus().at(end).angular_velocity;
    result.begin = observation_begin;
    result.cloud = std::move(sampled.output);
    result.matches = last_observation.count;
    result.lidar_updated = valid_lidar_update;
    return result;
}

/// 依次处理已到齐的观测时间片。
std::vector<FrameResult> Odometry::processAvailable(bool flush,
                                                    const std::optional<State>& kinematic_hint) {
    std::vector<FrameResult> results;
    if (!initialized_)
        return results;
    while (true) {
        if (const auto resume = input_.pendingGapResumeTime(0.25))
            fastForwardAcrossGap(*resume, kinematic_hint);
        const auto end = input_.nextEnd(flush);
        if (!end)
            break;
        results.push_back(process(*end));
    }
    return results;
}
}  // namespace zlio
