#pragma once

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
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

#include "sentry_nav_core/nav_engine.hpp"

namespace sentry_nav_core {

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
  void onTimer50Hz();
  void onOdom(const nav_msgs::msg::Odometry::ConstSharedPtr msg);
  void onCloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);
  void onYawEnc(const std_msgs::msg::Float32::ConstSharedPtr msg);
  void onFoldState(const std_msgs::msg::UInt8::ConstSharedPtr msg);
  void onGoalValid(const std_msgs::msg::Bool::ConstSharedPtr msg);
  void onGoalPoint(const geometry_msgs::msg::PointStamped::ConstSharedPtr msg);
  void onCommandJson(const std_msgs::msg::String::ConstSharedPtr msg);
  void reloadMapFromConfig();
  void publishTelemetryLocked(const NavStepOutput& out, const Eigen::Vector2f& pos_xy,
                              float yaw_gimbal, float yaw_base,
                              bool has_goal_snap, const Eigen::Vector2f& goal_snap);

  // Lock ordering: NEVER lock mtx_ while holding engine_mtx_ (always snapshot under mtx_ first, then lock engine_mtx_).
  mutable std::mutex engine_mtx_;
  NavEngine engine_;
  AsyncBlackboxWriter blackbox_;

  std::string map_frame_ = "map";
  std::string odom_frame_ = "lio_odom";
  std::string gimbal_frame_ = "gimbal_nav";
  std::string config_path_;
  std::string loaded_terrain_path_;
  double odom_timeout_s_ = 0.50;
  double fold_state_timeout_s_ = 0.50;

  enum class GoalSource : uint8_t { NONE = 0, MCU = 1, WEBUI = 2 };

  mutable std::mutex mtx_;
  Eigen::Isometry3d T_map_odom_ = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d T_odom_gimbal_ = Eigen::Isometry3d::Identity();
  Eigen::Vector2f vel_map_{0.f, 0.f};
  bool has_odom_ = false;
  std::chrono::steady_clock::time_point last_odom_rx_{};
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
  bool emergency_locked_ = false;
  std::vector<Eigen::Vector3f> latest_cloud_;
  Eigen::Vector3f latest_cloud_sensor_origin_gimbal_{0.f, 0.f, 0.f};
  Eigen::Isometry3d latest_cloud_T_odom_gimbal_ = Eigen::Isometry3d::Identity();
  bool latest_cloud_has_pose_ = false;
  uint64_t cloud_seq_ = 0;
  uint64_t last_ingested_cloud_seq_ = 0;

  uint64_t tick_count_ = 0;
  bool last_odom_fresh_ = false;
  bool logged_waiting_odom_ = false;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::CallbackGroup::SharedPtr control_cb_group_;
  rclcpp::CallbackGroup::SharedPtr cloud_cb_group_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr yaw_enc_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr fold_state_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr goal_valid_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr goal_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr cmd_json_sub_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr yaw_mode_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr hole_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr lock_tx_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pause_match_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;

  rclcpp::TimerBase::SharedPtr control_timer_;
};

}  // namespace sentry_nav_core
