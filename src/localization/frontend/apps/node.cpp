/**
 * @file node.cpp
 * @brief 协调传感器输入、估计处理、会话切换和 ROS 发布。
 */
#include "node.hpp"

#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <utility>

#include "parameter_reader.hpp"
#include "parameters.hpp"

namespace zlio::ros {
namespace {
/// 保存同一后验时刻的新旧里程计坐标系变换及其源代次。
void setResetBoundary(localization_interfaces::srv::ResetFrontend::Response& response,
                      std::uint64_t source_epoch, const State& previous, const State& current) {
    if (previous.time != current.time)
        throw std::logic_error("warm reset estimates must share the same timestamp");
    const auto stamp = makeTimeMessage(previous.time);
    const Eigen::Quaterniond rotation =
        (previous.pose.rotation * current.pose.rotation.conjugate()).normalized();
    const Vec3 translation = previous.pose.position - rotation * current.pose.position;
    response.has_boundary = true;
    response.source_epoch = source_epoch;
    response.boundary_stamp = stamp;
    response.old_from_new.translation.x = translation.x();
    response.old_from_new.translation.y = translation.y();
    response.old_from_new.translation.z = translation.z();
    response.old_from_new.rotation.x = rotation.x();
    response.old_from_new.rotation.y = rotation.y();
    response.old_from_new.rotation.z = rotation.z();
    response.old_from_new.rotation.w = rotation.w();
}
}  // namespace

namespace {
rclcpp::NodeOptions mergeNodeOptions(rclcpp::NodeOptions opts) {
    opts.automatically_declare_parameters_from_overrides(true);
    return opts;
}
}  // namespace

/// 创建里程计对象和 ROS 传输接口。
OdometryNode::OdometryNode(const rclcpp::NodeOptions& options)
    : Node("zlio", mergeNodeOptions(options)) {
    loadParameters();
    auto prepared = prepareInput();
    odometry_ = std::move(prepared.odometry);
    predictor_ = std::move(prepared.predictor);
    queue_ = std::move(prepared.queue);
    decoder_ = std::make_unique<PointCloudDecoder>(cloud_format_);
    setupPublishers();
    setupCommandSubscriptions();
    setupServices();
    recovery_timer_ = create_wall_timer(std::chrono::milliseconds(50), [this] { recoverInput(); });
    publishSession();
    if (!armed_)
        RCLCPP_INFO(get_logger(), "waiting for %s with data=true",
                    start_service_->get_service_name());
    startInput();
}

/// 停止输入并等待估计线程退出。
OdometryNode::~OdometryNode() {
    requestStop();
    if (worker_.joinable())
        worker_.join();
}

/// 构造使用相同算法配置、历史容量和输出分辨率的替代会话资源。
OdometryNode::PreparedInput OdometryNode::prepareInput() const {
    PreparedInput prepared;
    prepared.odometry = std::make_unique<Odometry>(config_, input_limits_);
    prepared.odometry->setOutputResolution(output_resolution_);
    prepared.predictor = std::make_unique<OutputPredictor>(
        Vec3(0, 0, -config_.gravity), config_.noise, input_limits_.imu_history);
    prepared.queue =
        std::make_unique<InputQueue>(maximum_queue_events_, input_limits_.maximum_lidar_points);
    return prepared;
}

/// 安装干净的冷启动会话资源，并重置代次内序号、后验标记、跳变基准与初始化诊断计数。
void OdometryNode::installColdInput(PreparedInput prepared) {
    odometry_ = std::move(prepared.odometry);
    predictor_ = std::move(prepared.predictor);
    queue_ = std::move(prepared.queue);
    has_posterior_ = false;
    has_last_valid_pos_ = false;
    last_valid_pos_.setZero();
    last_valid_time_ = 0;
    logged_attempts_ = 0;
    sequence_ = 0;
}

/// 从参数文件读取全部必填参数，再用 TF 外参完成算法配置的校验与规范化。
void OdometryNode::loadParameters() {
    auto parameters = loadNodeParameters(*this);
    frames_ = parameters.frames;
    lidar_frame_ = parameters.lidar_frame;
    input_type_ = parameters.input_type;
    cloud_format_ = parameters.cloud_format;
    livox_timebase_ = parameters.livox_timebase;
    imu_acceleration_scale_ = parameters.imu_acceleration_scale;
    input_limits_ = parameters.input_limits;
    maximum_queue_events_ = parameters.maximum_queue_events;
    output_resolution_ = parameters.output_resolution;
    publish_tf_ = parameters.publish_tf;
    base_frame_ = parameters.base_frame;
    base_extrinsic_tolerance_ = parameters.base_extrinsic_tolerance;
    armed_ = !parameters.wait_for_start;
    reset_mode_ = parameters.reset_mode;
    coordinated_reset_ = parameters.coordinated_reset;
    max_valid_speed_mps_ = parameters.guard_max_valid_speed_mps;
    max_single_step_jump_m_ = parameters.guard_max_single_step_jump_m;
    max_input_gap_s_ = parameters.guard_max_input_gap_s;
    // TF 监听器随节点存活：启动外参与运行中 imu ← base 查询共用。
    // 不要在函数内临时创建带 spin_thread 的监听器：其析构在后台线程尚未开始 spin 时
    // 会丢失 cancel 并永久阻塞 join（rclcpp executor 竞态），节点卡在启动阶段。
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, this, true);
    parameters.config.body_from_lidar = lookupBodyFromLidar();
    config_ = normalizeConfig(std::move(parameters.config));
    const auto& extrinsic = config_.body_from_lidar;
    RCLCPP_INFO(get_logger(),
                "extrinsic %s <- %s from TF: translation [%.6f, %.6f, %.6f] m, "
                "rotation xyzw [%.6f, %.6f, %.6f, %.6f]",
                frames_.body.c_str(), lidar_frame_.c_str(), extrinsic.position.x(),
                extrinsic.position.y(), extrinsic.position.z(), extrinsic.rotation.x(),
                extrinsic.rotation.y(), extrinsic.rotation.z(), extrinsic.rotation.w());
}

/// 用节点的 TF 缓存等待 imu ← lidar 变换；外参只在启动时读取一次。
Pose OdometryNode::lookupBodyFromLidar() {
    auto& buffer = *tf_buffer_;
    rclcpp::Clock steady(RCL_STEADY_TIME);
    std::string reason;
    while (rclcpp::ok()) {
        try {
            // target=IMU、source=LiDAR：结果即雷达坐标系在 IMU 系中的位姿。
            const auto stamped =
                buffer.lookupTransform(frames_.body, lidar_frame_, tf2::TimePointZero);
            const auto& t = stamped.transform;
            Pose pose;
            pose.position = Vec3(t.translation.x, t.translation.y, t.translation.z);
            pose.rotation =
                Eigen::Quaterniond(t.rotation.w, t.rotation.x, t.rotation.y, t.rotation.z);
            return pose;
        } catch (const tf2::TransformException& error) {
            reason = error.what();
        }
        RCLCPP_WARN_THROTTLE(get_logger(), steady, 5000,
                             "waiting for TF %s <- %s (LiDAR extrinsic): %s", frames_.body.c_str(),
                             lidar_frame_.c_str(), reason.c_str());
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    throw std::runtime_error("shutdown while waiting for TF " + frames_.body + " <- " +
                             lidar_frame_ + ": " + reason);
}

/// 输入 frame_id 与配置的雷达坐标系不一致时告警一次；点仍按 frames.lidar 解释。
void OdometryNode::checkLidarFrame(const std::string& frame_id) {
    if (lidar_frame_warned_ || frame_id == lidar_frame_)
        return;
    lidar_frame_warned_ = true;
    RCLCPP_WARN(get_logger(),
                "LiDAR message frame_id '%s' differs from frames.lidar '%s'; points are not "
                "transformed and are interpreted in frames.lidar",
                frame_id.c_str(), lidar_frame_.c_str());
}

/// 创建里程计和坐标变换发布器。
void OdometryNode::setupPublishers() {
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odometry", rclcpp::QoS(200));
    posterior_pub_ = create_publisher<nav_msgs::msg::Odometry>("lidar_odometry", rclcpp::QoS(100));
    frame_pub_ = create_publisher<localization_interfaces::msg::FrontendFrame>("frontend/frame",
                                                                               rclcpp::QoS(64));
    prediction_pub_ = create_publisher<localization_interfaces::msg::FrontendOdometry>(
        "frontend/odometry", rclcpp::QoS(200));
    session_pub_ = create_publisher<localization_interfaces::msg::FrontendSession>(
        "frontend/session", rclcpp::QoS(1).transient_local());
    if (publish_tf_)
        broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
}

/// 订阅云台系底盘指令（/chassis/command 主用，/cmd_vel 回退），用于激光黑屏有界航位推算。
void OdometryNode::setupCommandSubscriptions() {
    chassis_cmd_sub_ = create_subscription<localization_interfaces::msg::ChassisCommand>(
        "/chassis/command", rclcpp::QoS(20),
        [this](localization_interfaces::msg::ChassisCommand::ConstSharedPtr message) {
            if (!std::isfinite(message->vx_gimbal) || !std::isfinite(message->vy_gimbal))
                return;
            std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
            cmd_vx_gimbal_ = message->pause_tx ? 0.0 : static_cast<double>(message->vx_gimbal);
            cmd_vy_gimbal_ = message->pause_tx ? 0.0 : static_cast<double>(message->vy_gimbal);
            last_chassis_cmd_steady_ = std::chrono::steady_clock::now();
            has_chassis_cmd_ = true;
        });
    cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel", rclcpp::QoS(20),
        [this](geometry_msgs::msg::Twist::ConstSharedPtr message) {
            if (!std::isfinite(message->linear.x) || !std::isfinite(message->linear.y))
                return;
            std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
            fallback_vx_gimbal_ = message->linear.x;
            fallback_vy_gimbal_ = message->linear.y;
            last_cmd_vel_steady_ = std::chrono::steady_clock::now();
            has_cmd_vel_ = true;
        });
}

/// 返回新鲜（<=0.25s）的云台系控制速度；优先使用 /chassis/command，其次回退 /cmd_vel。
bool OdometryNode::latestCommandedGimbalVel(double& vx_gimbal, double& vy_gimbal) const {
    constexpr double kFreshTimeoutS = 0.25;
    const auto now = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
    if (has_chassis_cmd_ &&
        std::chrono::duration<double>(now - last_chassis_cmd_steady_).count() <= kFreshTimeoutS) {
        vx_gimbal = cmd_vx_gimbal_;
        vy_gimbal = cmd_vy_gimbal_;
        return true;
    }
    if (has_cmd_vel_ &&
        std::chrono::duration<double>(now - last_cmd_vel_steady_).count() <= kFreshTimeoutS) {
        vx_gimbal = fallback_vx_gimbal_;
        vy_gimbal = fallback_vy_gimbal_;
        return true;
    }
    return false;
}

/// 先按 stamp 查询（插值），失败时取最新变换；最新变换过旧则沿用上一次有效值。
bool OdometryNode::imuFromBase(const builtin_interfaces::msg::Time& stamp, Pose& pose) {
    const rclcpp::Time time(stamp, get_clock()->get_clock_type());
    const auto convert = [](const geometry_msgs::msg::TransformStamped& stamped) {
        const auto& t = stamped.transform;
        Pose result;
        result.position = Vec3(t.translation.x, t.translation.y, t.translation.z);
        result.rotation =
            Eigen::Quaterniond(t.rotation.w, t.rotation.x, t.rotation.y, t.rotation.z).normalized();
        return result;
    };
    rclcpp::Clock steady(RCL_STEADY_TIME);
    try {
        pose = convert(tf_buffer_->lookupTransform(frames_.body, base_frame_, time));
    } catch (const tf2::TransformException&) {
        try {
            const auto latest =
                tf_buffer_->lookupTransform(frames_.body, base_frame_, tf2::TimePointZero);
            const rclcpp::Time latest_time(latest.header.stamp, time.get_clock_type());
            const double age = std::abs((time - latest_time).seconds());
            if (latest_time.nanoseconds() != 0 && age > base_extrinsic_tolerance_) {
                RCLCPP_WARN_THROTTLE(get_logger(), steady, 5000,
                                     "TF %s <- %s is %.3f s from the odometry stamp (> "
                                     "output.base_extrinsic_tolerance=%.3f s); keeping the last "
                                     "good value",
                                     frames_.body.c_str(), base_frame_.c_str(), age,
                                     base_extrinsic_tolerance_);
                if (!has_imu_from_base_)
                    return false;
                pose = last_imu_from_base_;
                return true;
            }
            pose = convert(latest);
        } catch (const tf2::TransformException& error) {
            RCLCPP_WARN_THROTTLE(get_logger(), steady, 5000, "waiting for TF %s <- %s: %s",
                                 frames_.body.c_str(), base_frame_.c_str(), error.what());
            if (!has_imu_from_base_)
                return false;
            pose = last_imu_from_base_;
            return true;
        }
    }
    last_imu_from_base_ = pose;
    has_imu_from_base_ = true;
    return true;
}

/// 创建输入启用、停止和幂等重置服务。
void OdometryNode::setupServices() {
    start_service_ = create_service<std_srvs::srv::SetBool>(
        "/localization_start", [this](std_srvs::srv::SetBool::Request::ConstSharedPtr request,
                                      std_srvs::srv::SetBool::Response::SharedPtr response) {
            if (!request->data) {
                response->success = false;
                response->message = "start request requires data=true";
                return;
            }
            if (queue_->failed() ||
                finished_future_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
                response->success = false;
                response->message = "odometry is stopped; reset is required before starting";
                return;
            }
            response->success = true;
            response->message = armed_ ? "sensor input is already enabled" : "sensor input enabled";
            if (!armed_)
                RCLCPP_INFO(get_logger(), "%s", response->message.c_str());
            armed_ = true;
        });
    reset_service_ = create_service<localization_interfaces::srv::ResetFrontend>(
        "/zlio/reset_internal",
        [this](localization_interfaces::srv::ResetFrontend::Request::SharedPtr request,
               localization_interfaces::srv::ResetFrontend::Response::SharedPtr response) {
            reset(*request, *response);
        });
    stop_service_ = create_service<std_srvs::srv::Trigger>(
        "stop", [this](std_srvs::srv::Trigger::Request::ConstSharedPtr,
                       std_srvs::srv::Trigger::Response::SharedPtr response) {
            requestStop();
            finished_future_.wait();
            response->success = !queue_->failed();
            response->message =
                queue_->failed() ? "odometry stopped after an error" : "odometry stopped";
        });
}

/// 按配置建立传感器订阅。
void OdometryNode::setupSubscriptions() {
    // 传感器与 reset 共用默认互斥回调组；估计线程独立运行。
    const auto epoch = epoch_;
    rclcpp::SubscriptionOptions imu_options, cloud_options;
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        "imu", rclcpp::SensorDataQoS().keep_last(4000),
        [this, epoch](sensor_msgs::msg::Imu::ConstSharedPtr message) {
            if (armed_ && epoch == epoch_)
                onImu(message);
        },
        imu_options);
    if (input_type_ == "pointcloud2") {
        cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
            "lidar", rclcpp::SensorDataQoS().keep_last(200),
            [this, epoch](sensor_msgs::msg::PointCloud2::ConstSharedPtr message) {
                if (armed_ && epoch == epoch_)
                    onCloud(message);
            },
            cloud_options);
    } else if (input_type_ == "livox") {
#ifdef ZLIO_HAS_LIVOX_MSG
        livox_sub_ = create_subscription<livox_ros_driver2::msg::CustomMsg>(
            "lidar", rclcpp::SensorDataQoS().keep_last(200),
            [this, epoch](livox_ros_driver2::msg::CustomMsg::ConstSharedPtr message) {
                if (armed_ && epoch == epoch_)
                    onLivox(message);
            },
            cloud_options);
#else
        throw std::runtime_error(
            "input.type=livox requires livox_ros_driver2 at build time; use input.type=pointcloud2 or build livox_ros_driver2");
#endif
    } else
        throw std::invalid_argument("input.type must be pointcloud2 or livox");
}

/// 在新会话中建立输入准入与工作线程，并保证启动失败后仍可完成停止。
void OdometryNode::startInput() {
    finished_ = std::promise<void>();
    finished_future_ = finished_.get_future().share();
    pending_input_restart_ = false;
    allow_input_restart_ = true;
    reset_required_ = false;
    input_failed_ = false;
    failure_reported_ = false;
    has_last_valid_pos_ = false;
    last_valid_pos_.setZero();
    last_valid_time_ = 0;
    try {
        setupSubscriptions();
        worker_ = std::thread([this] { work(); });
    } catch (...) {
        finished_.set_value();
        throw;
    }
}

/// 串行关闭传感器订阅，按指定模式结束队列并汇合估计线程。
void OdometryNode::closeInput(InputQueue::CloseMode mode) {
    imu_sub_.reset();
    cloud_sub_.reset();
#ifdef ZLIO_HAS_LIVOX_MSG
    livox_sub_.reset();
#endif
    queue_->close(mode);
    if (worker_.joinable())
        worker_.join();
}

/// 接收 IMU 并发布当前预测状态。
void OdometryNode::onImu(sensor_msgs::msg::Imu::ConstSharedPtr message) {
    const InputQueue::Admission input(*queue_);
    if (!input)
        return;
    try {
        Imu sample{messageTime(message->header.stamp),
                   Vec3(message->angular_velocity.x, message->angular_velocity.y,
                        message->angular_velocity.z),
                   imu_acceleration_scale_ * Vec3(message->linear_acceleration.x,
                                                  message->linear_acceleration.y,
                                                  message->linear_acceleration.z)};
        Pose imu_base;
        bool have_imu_base = (base_frame_ == frames_.body);
        if (!have_imu_base)
            have_imu_base = imuFromBase(message->header.stamp, imu_base);
        double cmd_vx = 0.0, cmd_vy = 0.0;
        const bool has_cmd = latestCommandedGimbalVel(cmd_vx, cmd_vy);

        std::optional<PredictionOutput> output;
        {
            std::lock_guard<std::mutex> lock(prediction_mutex_);
            KinematicPrior prior;
            prior.max_speed_mps = max_valid_speed_mps_;
            prior.blackout_max_speed_mps = 0.85;
            prior.coast_start_s = max_input_gap_s_;
            prior.blackout_start_s = 1.50;
            if (predictor_->initialized() && has_cmd) {
                const State& cur = predictor_->state();
                const double age_est = std::max(0.0, seconds(sample.time - predictor_->lastLidarTime()));
                if (age_est > max_input_gap_s_) {
                    const Mat3 R_world_imu = cur.pose.rotation.toRotationMatrix();
                    const Mat3 R_world_gimbal =
                        have_imu_base ? (R_world_imu * imu_base.rotation.toRotationMatrix()) : R_world_imu;
                    const double gimbal_yaw = std::atan2(R_world_gimbal(1, 0), R_world_gimbal(0, 0));
                    const double cap = (age_est > prior.blackout_start_s)
                                           ? prior.blackout_max_speed_mps
                                           : prior.max_speed_mps;
                    const double cmd_speed = std::hypot(cmd_vx, cmd_vy);
                    if (cmd_speed > cap && cmd_speed > 1e-6) {
                        cmd_vx *= (cap / cmd_speed);
                        cmd_vy *= (cap / cmd_speed);
                    }
                    const Vec3 v_body_world(std::cos(gimbal_yaw) * cmd_vx - std::sin(gimbal_yaw) * cmd_vy,
                                            std::sin(gimbal_yaw) * cmd_vx + std::cos(gimbal_yaw) * cmd_vy,
                                            0.0);
                    Vec3 lever_vel_world = Vec3::Zero();
                    if (have_imu_base && imu_base.position.squaredNorm() > 1e-12) {
                        const Vec3 omega_imu = sample.angular_velocity - cur.gyro_bias;
                        lever_vel_world = R_world_imu * omega_imu.cross(imu_base.position);
                    }
                    prior.velocity_world = v_body_world - lever_vel_world;
                    prior.lever_arm_margin_mps = lever_vel_world.head<2>().norm();
                    prior.valid = true;
                }
            }
            output = predictor_->addImuWithPrior(sample, prior);
        }
        if (output)
            publish(output->estimate, sample.angular_velocity, output->lidar_age_s,
                    output->tracking_state);
        queue_->push(sample);
    } catch (const InputDiscontinuity& error) {
        interruptInput(std::string("IMU input interrupted: ") + error.what());
    } catch (const std::length_error& error) {
        interruptInput(std::string("IMU queue overflow (restarting cleanly): ") + error.what());
    } catch (const std::exception& error) {
        fail(std::string("IMU input failed: ") + error.what());
    }
}

/// 解码点云并加入输入通道。
void OdometryNode::onCloud(sensor_msgs::msg::PointCloud2::ConstSharedPtr message) {
    const InputQueue::Admission input(*queue_);
    if (!input)
        return;
    try {
        checkLidarFrame(message->header.frame_id);
        queue_->push(decoder_->decode(*message));
    } catch (const InputDiscontinuity& error) {
        interruptInput(std::string("PointCloud2 input interrupted: ") + error.what());
    } catch (const std::length_error& error) {
        rclcpp::Clock steady(RCL_STEADY_TIME);
        RCLCPP_WARN_THROTTLE(get_logger(), steady, 2000,
                             "Dropping PointCloud2 frame (%s)", error.what());
    } catch (const std::invalid_argument& error) {
        rclcpp::Clock steady(RCL_STEADY_TIME);
        RCLCPP_WARN_THROTTLE(get_logger(), steady, 2000,
                             "Dropping malformed PointCloud2 frame (%s)", error.what());
    } catch (const std::exception& error) {
        fail(std::string("PointCloud2 input failed: ") + error.what());
    }
}

#ifdef ZLIO_HAS_LIVOX_MSG
/// 解码有效 Livox 回波并加入输入通道。
void OdometryNode::onLivox(livox_ros_driver2::msg::CustomMsg::ConstSharedPtr message) {
    const InputQueue::Admission input(*queue_);
    if (!input)
        return;
    try {
        checkLidarFrame(message->header.frame_id);
        if (message->point_num != message->points.size())
            throw std::invalid_argument("Livox point_num does not match the points array size");
        if (message->points.size() > input_limits_.maximum_lidar_points)
            throw std::length_error("Livox packet point limit exceeded");
        const Time begin = livox_timebase_ ? static_cast<Time>(message->timebase)
                                           : messageTime(message->header.stamp);
        Scan scan;
        scan.reserve(message->points.size());
        for (const auto& point : message->points) {
            if ((point.tag & 0x30) != 0 && (point.tag & 0x30) != 0x10)
                continue;
            scan.push_back({Vec3(point.x, point.y, point.z), begin + point.offset_time, 0});
        }
        queue_->push(std::move(scan));
    } catch (const InputDiscontinuity& error) {
        interruptInput(std::string("Livox input interrupted: ") + error.what());
    } catch (const std::length_error& error) {
        rclcpp::Clock steady(RCL_STEADY_TIME);
        RCLCPP_WARN_THROTTLE(get_logger(), steady, 2000,
                             "Dropping Livox frame (%s)", error.what());
    } catch (const std::invalid_argument& error) {
        rclcpp::Clock steady(RCL_STEADY_TIME);
        RCLCPP_WARN_THROTTLE(get_logger(), steady, 2000,
                             "Dropping malformed Livox frame (%s)", error.what());
    } catch (const std::exception& error) {
        fail(std::string("Livox input failed: ") + error.what());
    }
}
#endif

/// 关闭新的输入准入并排空已接收事件。
void OdometryNode::requestStop() {
    allow_input_restart_ = false;
    pending_input_restart_ = false;
    queue_->close();
}

/// 锁存普通输入失败，取消待处理事件并禁止自动重试。
void OdometryNode::markInputFailed() {
    allow_input_restart_ = false;
    pending_input_restart_ = false;
    queue_->close(InputQueue::CloseMode::Cancel);
    input_failed_ = true;
}

/// 取消待处理输入并报告运行错误。
void OdometryNode::fail(const std::string& reason) {
    markInputFailed();
    RCLCPP_ERROR(get_logger(), "%s", reason.c_str());
}

/// 取消旧输入并合并重复中断，由串行恢复回调等待所有准入退出（与永久失败 State::Failed 解耦）。
void OdometryNode::interruptInput(const std::string& reason) {
    queue_->close(InputQueue::CloseMode::Interrupt);
    if (allow_input_restart_ && !pending_input_restart_.exchange(true))
        RCLCPP_WARN(get_logger(), "%s", reason.c_str());
}

/// 发布输入故障；可恢复中断在启动前重收数据，启动后切换或协调代次。
void OdometryNode::recoverInput() {
    if (input_failed_) {
        if (!failure_reported_) {
            reset_required_ = false;
            publishSession();
            failure_reported_ = true;
        }
        return;
    }
    if (!pending_input_restart_ || !allow_input_restart_)
        return;
    try {
        closeInput(InputQueue::CloseMode::Interrupt);
        pending_input_restart_ = false;
        const bool force_cold = pending_cold_restart_.exchange(false, std::memory_order_acq_rel);
        if (!allow_input_restart_)
            return;
        if (!has_posterior_) {
            installColdInput(prepareInput());
            startInput();
            publishSession();
        } else if (coordinated_reset_) {
            reset_required_ = true;
            publishSession();
        } else if (force_cold) {
            if (epoch_ == std::numeric_limits<std::uint64_t>::max())
                throw std::overflow_error("front-end epoch exhausted during physical-fuse cold restart");
            ++epoch_;
            consecutive_warm_recoveries_ = 0;
            RCLCPP_WARN(get_logger(),
                        "Physical fuse tripped; executing clean cold re-init (epoch %lu) to purge "
                        "diverged IMU biases/attitude/covariance",
                        static_cast<unsigned long>(epoch_));
            installColdInput(prepareInput());
            startInput();
            publishSession();
        } else {
            if (epoch_ == std::numeric_limits<std::uint64_t>::max())
                throw std::overflow_error("front-end epoch exhausted during input recovery");
            const auto now = std::chrono::steady_clock::now();
            if (consecutive_warm_recoveries_ > 0 &&
                std::chrono::duration<double>(now - last_warm_recovery_steady_).count() > 1.0) {
                consecutive_warm_recoveries_ = 0;
            }
            const bool allow_warm = (consecutive_warm_recoveries_ < 2);
            localization_interfaces::srv::ResetFrontend::Request request;
            request.requester_instance_id = reset_cache_.frontendInstanceId();
            request.target_epoch = epoch_ + 1;
            request.transaction_id = request.target_epoch;
            localization_interfaces::srv::ResetFrontend::Response response;
            reset(request, response, /*allow_interrupted_warm=*/allow_warm);
            if (response.outcome == response.COMPLETED && response.has_boundary) {
                ++consecutive_warm_recoveries_;
                last_warm_recovery_steady_ = now;
            } else if (response.outcome == response.COMPLETED) {
                consecutive_warm_recoveries_ = 0;
            } else {
                if (epoch_ == std::numeric_limits<std::uint64_t>::max())
                    throw std::overflow_error(
                        "front-end epoch exhausted during fallback cold re-init");
                const std::uint64_t next_epoch = epoch_ + 1;
                RCLCPP_WARN(get_logger(),
                            "Autonomous reset returned outcome %u (%s); activating clean cold "
                            "re-init (epoch %lu)",
                            static_cast<unsigned>(response.outcome), response.message.c_str(),
                            static_cast<unsigned long>(next_epoch));
                epoch_ = next_epoch;
                consecutive_warm_recoveries_ = 0;
                installColdInput(prepareInput());
                startInput();
                publishSession();
            }
        }
    } catch (const std::exception& error) {
        RCLCPP_WARN(get_logger(),
                    "Input recovery exception (%s); performing clean cold restart instead of halting",
                    error.what());
        try {
            if (epoch_ == std::numeric_limits<std::uint64_t>::max())
                throw std::overflow_error("front-end epoch exhausted during cold restart");
            ++epoch_;
            consecutive_warm_recoveries_ = 0;
            installColdInput(prepareInput());
            startInput();
            publishSession();
        } catch (const std::exception& fatal_err) {
            fail(std::string("cold restart also failed: ") + fatal_err.what());
        }
    }
}

/// 将最新后验提交给实时输出预测器。
void OdometryNode::commit(const Estimate& estimate, bool lidar_updated) {
    std::lock_guard<std::mutex> lock(prediction_mutex_);
    if (!predictor_->correct(estimate, odometry_->gravity(), lidar_updated))
        throw std::runtime_error("posterior commit time did not advance");
}

/// 处理可用观测并发布后验结果。
void OdometryNode::collect(bool flush) {
    if (const auto& init = odometry_->initializationStatus(); init.attempts != logged_attempts_) {
        logged_attempts_ = init.attempts;
        if (odometry_->initialized())
            RCLCPP_INFO(get_logger(), "initialization complete after %d attempt(s)", init.attempts);
        else
            RCLCPP_WARN(get_logger(), "initialization attempt %d rejected: %s", init.attempts,
                        init.reason.c_str());
    }
    if (!odometry_->initialized())
        return;

    const bool need_initial_commit = !has_posterior_;
    std::optional<Estimate> initial_estimate;
    if (need_initial_commit)
        initial_estimate = odometry_->estimate();
    std::optional<State> kinematic_hint;
    {
        std::lock_guard<std::mutex> lock(prediction_mutex_);
        if (predictor_->initialized() && predictor_->trackingState() != TrackingState::Tracking)
            kinematic_hint = predictor_->state();
    }
    const auto results = odometry_->processAvailable(flush, kinematic_hint);

    auto checkPhysicalFuse = [&](const Estimate& est, const Vec3& prev_pos, Time prev_time,
                                 bool has_prev) -> bool {
        const bool finite_ok = est.state.pose.position.allFinite() &&
                               est.state.pose.rotation.coeffs().allFinite() &&
                               est.state.velocity.allFinite();
        const double speed = finite_ok ? est.state.velocity.norm() : 1e9;
        const double jump =
            (finite_ok && has_prev) ? (est.state.pose.position - prev_pos).norm() : 0.0;
        const double dt_s = (has_prev && est.state.time > prev_time)
                                ? static_cast<double>(est.state.time - prev_time) * 1e-9
                                : 0.0;
        // Scale jump allowance linearly beyond a nominal 120ms scan gap so a single dropped 10Hz
        // scan at 2.5m/s never falsely trips the fuse while instant teleports still trip immediately.
        const double max_allowed_jump =
            max_single_step_jump_m_ + std::max(0.0, dt_s - 0.12) * max_valid_speed_mps_;
        if (!finite_ok || speed > max_valid_speed_mps_ || jump > max_allowed_jump) {
            std::ostringstream reason;
            reason << std::fixed << std::setprecision(2)
                   << "ZLIO physical fuse triggered (speed=" << speed << " m/s, jump=" << jump
                   << " m, max_jump=" << max_allowed_jump << " m, dt=" << dt_s
                   << " s); cancelling input queue for "
                   << (!has_posterior_
                           ? "local cold re-init"
                           : (coordinated_reset_ ? "coordinated cold reset" : "cold re-init"));
            has_last_valid_pos_ = false;
            last_valid_pos_.setZero();
            last_valid_time_ = 0;
            pending_cold_restart_.store(true, std::memory_order_release);
            interruptInput(reason.str());
            return false;
        }
        return true;
    };

    Vec3 prev_pos = last_valid_pos_;
    Time prev_time = last_valid_time_;
    bool has_prev = has_last_valid_pos_;
    if (initial_estimate) {
        if (!checkPhysicalFuse(*initial_estimate, prev_pos, prev_time, has_prev))
            return;
        prev_pos = initial_estimate->state.pose.position;
        prev_time = initial_estimate->state.time;
        has_prev = true;
    }
    for (const auto& result : results) {
        if (!checkPhysicalFuse(result.estimate, prev_pos, prev_time, has_prev))
            return;
        prev_pos = result.estimate.state.pose.position;
        prev_time = result.estimate.state.time;
        has_prev = true;
    }

    if (initial_estimate || !results.empty()) {
        const Estimate& commit_est =
            results.empty() ? *initial_estimate : results.back().estimate;
        const bool lidar_updated = results.empty() ? true : results.back().lidar_updated;
        commit(commit_est, lidar_updated);
        has_posterior_ = true;
        consecutive_work_faults_ = 0;
        last_valid_pos_ = prev_pos;
        last_valid_time_ = prev_time;
        has_last_valid_pos_ = true;
    }
    for (const auto& result : results) {
        auto frame_msg = std::make_unique<localization_interfaces::msg::FrontendFrame>();
        frame_msg->instance_id = reset_cache_.frontendInstanceId();
        frame_msg->epoch = epoch_;
        frame_msg->sequence = ++sequence_;
        frame_msg->begin = static_cast<builtin_interfaces::msg::Time>(rclcpp::Time(result.begin));
        frame_msg->odometry = makeOdometryMessage(result.estimate, result.angular_velocity, frames_,
                                                  config_.noise.gyro_sample_variance);
        frame_msg->matches = static_cast<std::uint32_t>(result.matches);
        frame_msg->lidar_updated = result.lidar_updated;
        frame_msg->cloud =
            makePointCloudMessage(result.cloud, frame_msg->odometry.header, frames_.body);
        auto post_msg = std::make_unique<nav_msgs::msg::Odometry>(frame_msg->odometry);
        posterior_pub_->publish(std::move(post_msg));
        frame_pub_->publish(std::move(frame_msg));
    }
    if (const auto watermark = odometry_->posteriorWatermark()) {
        std::lock_guard<std::mutex> lock(prediction_mutex_);
        predictor_->discardBefore(*watermark);
    }
}

/// 按输入顺序运行核心估计并完成停止排空。
void OdometryNode::work() {
    try {
        bool received_input = false;
        while (auto event = queue_->take()) {
            received_input = true;
            if (const auto* imu = std::get_if<Imu>(&*event))
                odometry_->addImu(*imu);
            else
                odometry_->addScan(std::move(std::get<Scan>(*event)));
            collect();
        }
        if (!queue_->failed() && !queue_->interrupted())
            collect(true);
        // 等待启动或尚无数据时，正常停止不属于初始化失败。
        if (!queue_->failed() && !queue_->interrupted() && received_input && !odometry_->initialized())
            fail("initialization incomplete: " + odometry_->initializationStatus().reason);
    } catch (const InputDiscontinuity& error) {
        interruptInput(std::string("odometry input interrupted: ") + error.what());
    } catch (const std::exception& error) {
        if (allow_input_restart_ && ++consecutive_work_faults_ <= 3) {
            interruptInput(std::string("odometry transient processing fault (auto-recovering): ") +
                           error.what());
        } else {
            fail(std::string("odometry processing failed: ") + error.what());
        }
    }
    queue_->finish();
    finished_.set_value();
}

/// 发布主里程计及对应坐标变换。
void OdometryNode::publish(const Estimate& estimate, const Vec3& angular_velocity,
                           double lidar_age_s, TrackingState tracking_state) {
    const auto odometry = makeOdometryMessage(estimate, angular_velocity, frames_,
                                              config_.noise.gyro_sample_variance);
    std::optional<geometry_msgs::msg::TransformStamped> transform;
    if (broadcaster_) {
        // world → base = (world → imu) · (imu ← base)；IMU 系在 URDF 树上已有父帧，
        // 故把里程计接到树根 base，而不是直接发 world → imu。
        const auto& p = odometry.pose.pose.position;
        const auto& q = odometry.pose.pose.orientation;
        const Eigen::Quaterniond world_imu_rotation(q.w, q.x, q.y, q.z);
        Vec3 position(p.x, p.y, p.z);
        Eigen::Quaterniond rotation = world_imu_rotation;
        bool have_base_transform = true;
        if (base_frame_ != frames_.body) {
            Pose imu_base;
            if (imuFromBase(odometry.header.stamp, imu_base)) {
                position += world_imu_rotation * imu_base.position;
                rotation = (world_imu_rotation * imu_base.rotation).normalized();
            } else {
                // Preserve the historical behavior of publishing odometry even when
                // the optional IMU→base lookup is temporarily unavailable.
                have_base_transform = false;
            }
        }
        if (have_base_transform) {
            transform.emplace();
            transform->header = odometry.header;
            transform->child_frame_id = base_frame_;
            transform->transform.translation.x = position.x();
            transform->transform.translation.y = position.y();
            transform->transform.translation.z = position.z();
            transform->transform.rotation.x = rotation.x();
            transform->transform.rotation.y = rotation.y();
            transform->transform.rotation.z = rotation.z();
            transform->transform.rotation.w = rotation.w();
            // Standalone frontend mode: make TF available before notifying consumers.
            // The combined bringup disables this publisher; its backend sends both
            // dynamic TF edges together to avoid mixed epochs at a reset boundary.
            broadcaster_->sendTransform(*transform);
        }
    }
    auto odom_msg = std::make_unique<nav_msgs::msg::Odometry>(odometry);
    odom_pub_->publish(std::move(odom_msg));
    auto pred_msg = std::make_unique<localization_interfaces::msg::FrontendOdometry>();
    pred_msg->instance_id = reset_cache_.frontendInstanceId();
    pred_msg->epoch = epoch_;
    pred_msg->odometry = odometry;
    pred_msg->lidar_age_s = static_cast<float>(std::max(0.0, lidar_age_s));
    pred_msg->tracking_state = static_cast<std::uint8_t>(tracking_state);
    prediction_pub_->publish(std::move(pred_msg));
}

/// 发布当前会话身份，通知失败不改变已经完成的重置终态。
void OdometryNode::publishSession() {
    localization_interfaces::msg::FrontendSession message;
    message.instance_id = reset_cache_.frontendInstanceId();
    message.epoch = epoch_;
    message.reset_required = reset_required_;
    message.failed = input_failed_;
    try {
        session_pub_->publish(message);
    } catch (const std::exception& error) {
        // 通知失败不能把已经完成的幂等 reset 改写为另一个终态。
        RCLCPP_ERROR(get_logger(), "session notification failed: %s", error.what());
    }
}

/// 执行幂等重置；先构造替代对象，再关闭旧准入、清空队列并切换代次。
void OdometryNode::reset(const localization_interfaces::srv::ResetFrontend::Request& request,
                         localization_interfaces::srv::ResetFrontend::Response& response,
                         bool allow_interrupted_warm) {
    using Cache = localization_interfaces::ResetTransactionCache;
    using Response = localization_interfaces::srv::ResetFrontend::Response;
    if (reset_cache_.begin(request, &response) != Cache::BeginResult::Execute)
        return;
    bool touched = false;
    try {
        if (request.target_epoch <= epoch_) {
            reset_cache_.finish(request, Response::REJECTED, "target_epoch must advance",
                                &response);
            return;
        }
        auto prepared = prepareInput();
        const bool stopped =
            finished_future_.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
        const bool recoverable_interrupt = allow_interrupted_warm && queue_->interrupted();
        touched = true;
        closeInput(InputQueue::CloseMode::Drain);
        const Estimate previous = odometry_->estimate();
        const std::uint64_t source_epoch = epoch_;
        Response result;
        result.outcome = Response::COMPLETED;
        // 永久失败或已外部停止的会话必须冷启动；持续运行或可恢复自主中断且双方历史完整时保留运动状态。
        const bool can_preserve_session =
            (!stopped && !queue_->failed() && !queue_->interrupted()) || recoverable_interrupt;
        const bool warm = reset_mode_ == "warm" && can_preserve_session && !queue_->failed() &&
                          predictor_->canReset(previous.state.time) && odometry_->resetWarm();
        if (warm) {
            predictor_->reset(odometry_->estimate(), odometry_->gravity());
            setResetBoundary(result, source_epoch, previous.state, odometry_->estimate().state);
            queue_ = std::move(prepared.queue);
            sequence_ = 0;
            has_posterior_ = true;
        } else {
            installColdInput(std::move(prepared));
        }
        epoch_ = request.target_epoch;
        startInput();
        result.message =
            warm ? "ZLIO warm reset; velocity, gravity and biases preserved in the new odom frame"
                 : "ZLIO cold-start session activated";
        RCLCPP_INFO(get_logger(), "Reset to epoch %lu: %s",
                    static_cast<unsigned long>(epoch_), result.message.c_str());
        reset_cache_.finish(request, std::move(result), &response);
        publishSession();
    } catch (const std::exception& e) {
        if (touched) {
            epoch_ = request.target_epoch;
            reset_required_ = false;
            markInputFailed();
        }
        reset_cache_.finish(request, touched ? Response::INDETERMINATE : Response::REJECTED,
                            e.what(), &response);
        if (touched)
            publishSession();
    }
}

}  // namespace zlio::ros
