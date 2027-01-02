/**
 * @file prediction.hpp
 * @brief 接收已提交后验并维护独立的惯性预测状态。
 */
#pragma once
#include <cstdint>
#include <optional>
#include <utility>

#include "zlio/filter.hpp"
#include "zlio/input.hpp"
namespace zlio {

/// 与 localization_interfaces/msg/FrontendOdometry.tracking_state 对应的跟踪健康状态。
enum class TrackingState : std::uint8_t {
    Tracking = 0,          // 正常激光-惯性跟踪 (lidar_age_s <= coast_start_s)
    CoastingDegraded = 1,  // 激光短断流，陀螺姿态 + 有界运动学速度先验衰减
    LidarBlackout = 2,     // 激光长黑屏 (>1.5s)，限速有界航位推算（零加速度二次发散）
    DegradedInit = 3,      // 初始化退化态
};

/// 激光断流期间由外部控制命令提供的有界运动学速度先验（世界系）。
struct KinematicPrior {
    bool valid = false;
    Vec3 velocity_world = Vec3::Zero();
    double max_speed_mps = 5.0;
    double blackout_max_speed_mps = 0.85;
    double coast_start_s = 0.15;
    double blackout_start_s = 1.50;
    double lever_arm_margin_mps = 0.0;
};

/// 高频预测输出：包含状态估计、距上次有效激光后验的时长与当前跟踪模式。
struct PredictionOutput {
    Estimate estimate;
    double lidar_age_s = 0.0;
    TrackingState tracking_state = TrackingState::Tracking;
};

/// 根据已提交后验维护独立的惯性预测状态，并在激光断流时自动切入有界航位推算。
class OutputPredictor {
public:
    /// 配置固定世界重力、噪声及可接受的后验迟到范围。
    OutputPredictor(Vec3 gravity, ImuNoise noise, ImuHistoryLimits limits = {})
        : imus_(limits), gravity_(std::move(gravity)), noise_(noise) {}
    /// 保存真实 IMU 样本，初始化后返回同采样时刻的预测结果（向后兼容接口）。
    std::optional<Estimate> addImu(const Imu& sample);
    /// 保存真实 IMU 样本，按激光新鲜度在正常 IMU 积分与有界运动学航位推算间平滑切换。
    std::optional<PredictionOutput> addImuWithPrior(const Imu& sample,
                                                    const KinematicPrior& prior = {});
    /// 提交完整后验并重传播；已被覆盖的提交返回 false，历史缺失则抛出异常。
    bool correct(const Estimate& posterior, std::optional<Vec3> gravity = std::nullopt,
                 bool lidar_updated = true);
    /// 强制安装新规范的后验并重传播原始 IMU，允许在同一时刻重置；历史须覆盖该时刻。
    void reset(const Estimate& posterior, std::optional<Vec3> gravity = std::nullopt,
               bool lidar_updated = true);
    /// 判断预测器是否已经接受过一个完整后验。
    bool initialized() const { return initialized_; }
    /// 读取当前预测状态快照。
    const State& state() const { return predictor_.state(); }
    /// 返回最近一次有效激光后验时间戳。
    Time lastLidarTime() const { return last_lidar_time_; }
    /// 返回当前跟踪模式。
    TrackingState trackingState() const { return tracking_state_; }
    /// 清退历史；调用方保证不再提交更早后验，等于水位的提交仍可接受。
    void discardBefore(Time watermark) { imus_.discardBefore(watermark); }
    /// 判断历史能否支撑指定时刻的重置及后续重传播。
    bool canReset(Time time) const { return imus_.covers(time); }

private:
    static void propagateBoundedStep(ErrorStateFilter& filter, const Imu& left, const Imu& right,
                                     TrackingState mode, const KinematicPrior& prior);

    ErrorStateFilter predictor_;
    ImuHistory imus_;
    Vec3 gravity_;
    ImuNoise noise_;
    bool initialized_ = false;
    Time posterior_time_ = 0;
    Time last_lidar_time_ = 0;
    double coast_start_s_ = 0.15;
    TrackingState tracking_state_ = TrackingState::Tracking;
};

}  // namespace zlio
