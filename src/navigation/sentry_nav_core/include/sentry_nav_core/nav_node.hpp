#pragma once

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <localization_interfaces/msg/chassis_command.hpp>
#include <localization_interfaces/msg/localization_health.hpp>
#include <localization_interfaces/msg/mcu_uplink.hpp>
#include <memory>
#include <mutex>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <string>
#include <thread>
#include <vector>

#include "sentry_nav_core/nav_engine.hpp"

namespace sentry_nav_core {

/// Single continuous lio_odom -> gimbal_nav pose sample for per-point LiDAR motion deskewing.
struct OdomPoseSample {
  double stamp_s = 0.0;
  Eigen::Vector3d translation = Eigen::Vector3d::Zero();
  Eigen::Quaterniond rotation = Eigen::Quaterniond::Identity();
  uint64_t odom_epoch = 0;
  bool discontinuous_from_prev = false;

  Eigen::Isometry3d toIsometry() const {
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.translation() = translation;
    T.linear() = rotation.toRotationMatrix();
    return T;
  }
};

/// Lightweight thread-safe bounded ring buffer of 200Hz lio_odom -> gimbal_nav poses (~2.5s @ 200Hz).
/// Protected by its own tiny dedicated mutex (never nested with NavNode::mtx_ / engine_mtx_ / telemetry_mtx_).
class OdomPoseHistory {
public:
  static constexpr size_t kCapacity = 512;
  static constexpr double kMaxExtrapolateS = 0.030;
  static constexpr double kMaxContinuousGapS = 0.25;
  static constexpr double kClockRollbackResetS = 0.50;

  /// Immutable contiguous slice extracted under a single <1us lock for lock-free deskewing.
  struct WindowSnapshot {
    std::vector<OdomPoseSample> samples;
    double history_min_s = 0.0;
    double history_max_s = 0.0;
    bool has_mid_window_discontinuity = false;

    bool empty() const { return samples.empty(); }
    /// Sample pose at `t_s` via linear+SLERP interpolation inside the continuous segment,
    /// with bounded constant-velocity extrapolation up to `kMaxExtrapolateS` past the tail.
    bool samplePose(double t_s, Eigen::Isometry3d& T_out) const;
    /// Maximum reachable timestamp (tail + bounded extrapolation if a clean velocity baseline exists).
    double maxReachableTime() const;
  };

  void push(double stamp_s, const Eigen::Isometry3d& T_odom_gimbal, uint64_t odom_epoch = 0);
  void clear();
  size_t size() const;

  WindowSnapshot extractWindow(double t_start_s, double t_end_s) const;
  bool lookupPose(double t_s, Eigen::Isometry3d& T_out) const;

private:
  const OdomPoseSample& atLocked(size_t logical_idx) const {
    return ring_[(head_ + logical_idx) % kCapacity];
  }
  OdomPoseSample& atLocked(size_t logical_idx) {
    return ring_[(head_ + logical_idx) % kCapacity];
  }
  size_t lowerBoundLocked(double t_s) const;

  mutable std::mutex mtx_;
  std::array<OdomPoseSample, kCapacity> ring_{};
  size_t head_ = 0;
  size_t count_ = 0;
};

enum class DeskewStatus : uint8_t {
  DESKEWED = 0,               // Per-point 1ms-bucketed motion deskew applied into scan-end t_ref
  RIGID_NO_TIME_FIELD = 1,    // Cloud has no per-point time field -> zero-cost rigid pass-through
  RIGID_ZERO_SPAN = 2,        // All per-point offsets equal/zero (e.g. Gazebo GPU LiDAR) -> rigid pass-through
  RIGID_BAD_OFFSETS = 3,      // All offsets NaN or out-of-range -> safe rigid fallback
  RIGID_NO_ODOM_COVERAGE = 4, // Empty/stale odom history or >1.0s clock mismatch -> safe rigid fallback
  RIGID_EPOCH_JUMP = 5        // Mid-scan odom_epoch or kinematic jump -> safe rigid fallback (no cross-jump SLERP)
};

struct DeskewResult {
  std::shared_ptr<std::vector<Eigen::Vector3f>> points_in_gimbal;
  Eigen::Isometry3d T_odom_gimbal_ref = Eigen::Isometry3d::Identity();
  double t_ref_s = 0.0;
  bool has_ref_pose = false;
  DeskewStatus status = DeskewStatus::RIGID_NO_TIME_FIELD;
  size_t occupied_bins = 0;
  size_t clamped_offset_count = 0;
};

/// Transform PointCloud2 from `msg.header.frame_id` into `gimbal_nav` coordinates at scan reference time `t_ref`,
/// applying exact SE(3) 1ms-bucketed per-point motion deskew:
///   p_g(t_ref) = T_odom_gimbal(t_ref)^{-1} * T_odom_gimbal(t_i) * T_gimbal_cloud * p_cloud
/// Safely falls back to rigid transformation with zero NaNs when time fields are absent/zero/corrupted,
/// odom coverage/clock domain mismatches, or a mid-scan odom_epoch/kinematic discontinuity occurs.
DeskewResult deskewPointCloud2ToGimbal(const sensor_msgs::msg::PointCloud2& msg,
                                       const Eigen::Isometry3d& T_gimbal_cloud,
                                       const OdomPoseHistory& odom_history,
                                       const Eigen::Isometry3d& T_odom_gimbal_fallback,
                                       bool has_fallback_pose);

/// Non-blocking bounded-queue JSONL flight blackbox writer with 1s fdatasync.
/// Never blocks the 50Hz control loop even under ENOSPC / slow storage!
class AsyncBlackboxWriter {
public:
  AsyncBlackboxWriter() = default;
  ~AsyncBlackboxWriter() { stop(); }

  void start(const std::string& jsonl_path, double fsync_period_s = 1.0);
  void stop();
  void enqueue(std::string line);

private:
  void loop();

  std::string path_;
  double fsync_period_s_ = 1.0;
  std::mutex mtx_;
  std::condition_variable cv_;
  std::deque<std::string> queue_;
  static constexpr size_t kMaxQueue = 512;
  std::atomic<bool> running_{false};
  std::thread thread_;
};

class NavNode : public rclcpp::Node {
public:
  explicit NavNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
  ~NavNode() override;

private:
  struct CloudFrame {
    std::shared_ptr<const std::vector<Eigen::Vector3f>> points_in_gimbal;
    Eigen::Vector3f sensor_origin_gimbal{0.f, 0.f, 0.f};
    Eigen::Isometry3d T_odom_gimbal_cloud = Eigen::Isometry3d::Identity();
    bool has_pose = false;
  };

  struct TelemetrySnapshot {
    NavStepOutput out;
    Eigen::Vector2f pos_xy{0.f, 0.f};
    float yaw_gimbal = 0.f;
    float yaw_base = 0.f;
    bool has_goal = false;
    Eigen::Vector2f goal_xy{0.f, 0.f};
    float obs_z_max_m = 0.21f;
    float duck_obs_z_max_m = 0.21f;
    float max_vel_xy_mps = 2.2f;
    bool use_prior_terrain_map = true;
    bool allow_free_prior_ray_clear = false;
    std::string loaded_terrain_path;
    uint8_t loc_health_mode = 0;
    bool loc_locked = true;
    float lidar_age_s = 0.f;
    float recommended_max_vel_mps = 0.f;
    std::shared_ptr<const LocalCostmap> costmap_snap;
  };

  void onTimer50Hz();
  void onTelemetry10Hz();
  void onOdom(const nav_msgs::msg::Odometry::ConstSharedPtr msg);
  void onLocHealth(const localization_interfaces::msg::LocalizationHealth::ConstSharedPtr msg);
  void onCloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);
  void onUplink(const localization_interfaces::msg::McuUplink::ConstSharedPtr msg);
  void onYawEnc(const std_msgs::msg::Float32::ConstSharedPtr msg);
  void onFoldState(const std_msgs::msg::UInt8::ConstSharedPtr msg);
  void onGoalValid(const std_msgs::msg::Bool::ConstSharedPtr msg);
  void onGoalPoint(const geometry_msgs::msg::PointStamped::ConstSharedPtr msg);
  void onCommandJson(const std_msgs::msg::String::ConstSharedPtr msg);
  void reloadMapFromConfig();
  bool isAtomicUplinkActiveLocked(std::chrono::steady_clock::time_point now_steady) const;
  void commitGoalValidFalseLocked();
  void applyGoalValidLocked(bool valid, std::chrono::steady_clock::time_point rx_steady);
  void applyMcuGoalPointLocked(const Eigen::Vector2f& incoming);

  // Lock discipline: mtx_, engine_mtx_, telemetry_mtx_, and odom_history_'s internal mutex
  // are NEVER nested (zero lock-order inversion, control_cb_group_ never touches odom_history_!).
  mutable std::mutex engine_mtx_;
  NavEngine engine_;
  std::shared_ptr<const LocalCostmap> cached_costmap_snap_;
  uint64_t last_snap_map_version_ = 0;
  bool force_costmap_snap_ = true;
  AsyncBlackboxWriter blackbox_;
  OdomPoseHistory odom_history_;

  mutable std::mutex telemetry_mtx_;
  std::shared_ptr<const TelemetrySnapshot> latest_telem_;

  std::string map_frame_ = "map";
  std::string odom_frame_ = "lio_odom";
  std::string gimbal_frame_ = "gimbal_nav";
  std::string config_path_;
  std::string loaded_terrain_path_;
  double odom_timeout_s_ = 0.50;
  double fold_state_timeout_s_ = 0.50;
  bool odom_timeout_overridden_ = false;
  bool fold_timeout_overridden_ = false;

  enum class GoalSource : uint8_t { NONE = 0, MCU = 1, WEBUI = 2 };
  static constexpr double kAtomicUplinkActiveWindowS = 0.25;
  static constexpr double kGoalValidFalseDebounceS = 0.04;

  mutable std::mutex mtx_;
  Eigen::Isometry3d T_map_odom_ = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d T_odom_gimbal_ = Eigen::Isometry3d::Identity();
  Eigen::Vector2f vel_map_{0.f, 0.f};
  bool has_odom_ = false;
  std::chrono::steady_clock::time_point last_odom_rx_{};
  bool has_loc_health_ = false;
  std::chrono::steady_clock::time_point last_loc_health_rx_{};
  uint64_t odom_epoch_ = 0;
  uint64_t map_epoch_ = 0;
  uint8_t loc_health_mode_ = 0;
  bool loc_locked_ = true;
  float lidar_age_s_ = 0.f;
  float recommended_max_vel_mps_ = 0.f;
  bool has_atomic_uplink_ = false;
  std::chrono::steady_clock::time_point last_atomic_uplink_rx_{};
  bool has_fold_state_ = false;
  uint8_t fold_state_ = FOLD_UNFOLDED;
  std::chrono::steady_clock::time_point last_fold_state_rx_{};
  float yaw_enc_rad_ = 0.f;
  bool has_last_yaw_base_ = false;
  float last_yaw_base_rad_ = 0.f;
  double last_yaw_base_s_ = -1.0;
  float spin_rate_radps_ = 0.f;
  bool has_goal_ = false;
  GoalSource goal_source_ = GoalSource::NONE;
  Eigen::Vector2f goal_xy_{0.f, 0.f};
  bool has_last_mcu_goal_ = false;
  bool mcu_goal_suppressed_ = false;
  Eigen::Vector2f last_mcu_goal_xy_{0.f, 0.f};
  bool goal_valid_false_pending_ = false;
  std::chrono::steady_clock::time_point goal_valid_false_since_{};
  bool emergency_locked_ = false;
  std::shared_ptr<const CloudFrame> latest_cloud_frame_;
  uint64_t cloud_seq_ = 0;
  uint64_t last_ingested_cloud_seq_ = 0;

  uint64_t tick_count_ = 0;
  uint64_t chassis_cmd_seq_ = 0;
  bool last_odom_fresh_ = false;
  bool logged_waiting_odom_ = false;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::CallbackGroup::SharedPtr control_cb_group_;
  rclcpp::CallbackGroup::SharedPtr cloud_cb_group_;
  rclcpp::CallbackGroup::SharedPtr admin_cb_group_;
  rclcpp::CallbackGroup::SharedPtr telemetry_cb_group_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<localization_interfaces::msg::LocalizationHealth>::SharedPtr loc_health_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<localization_interfaces::msg::McuUplink>::SharedPtr uplink_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr yaw_enc_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr fold_state_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr goal_valid_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr goal_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr cmd_json_sub_;

  rclcpp::Publisher<localization_interfaces::msg::ChassisCommand>::SharedPtr chassis_cmd_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr yaw_mode_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr hole_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr lock_tx_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pause_match_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;

  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp::TimerBase::SharedPtr telemetry_timer_;
};

}  // namespace sentry_nav_core
