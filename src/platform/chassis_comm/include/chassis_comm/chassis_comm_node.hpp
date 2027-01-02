#pragma once

#include <atomic>
#include <chrono>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <localization_interfaces/msg/chassis_command.hpp>
#include <localization_interfaces/msg/mcu_uplink.hpp>
#include <mutex>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <string>

#include "chassis_comm/protocol_v2.hpp"

namespace chassis_comm {

class ChassisCommNode : public rclcpp::Node {
public:
  explicit ChassisCommNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
  ~ChassisCommNode() override;

private:
  static constexpr double kAtomicCmdActiveWindowS = 0.25;
  static constexpr int kMaxRxReadsPerTick = 32;
  static constexpr int kMaxTxWriteRetries = 3;
  static constexpr int kTxPollOutTimeoutMs = 2;
  static constexpr int kMaxConsecutiveTxStalls = 10;

  void openSerialIfNeeded();
  void closeSerial();
  void transmitDownlink(const DownlinkCmd& cmd);
  void onRxTimer();
  void publishUplink(const UplinkFeedback& fb, uint64_t seq, const rclcpp::Time& stamp);
  void publishStatusJson();
  bool isAtomicCmdActiveLocked(const std::chrono::steady_clock::time_point& now_tp) const;
  uint8_t stepSyntheticFoldLocked(double dt);

  std::string transport_ = "sim";  // sim | pty | serial_cdc
  std::string serial_port_ = "/dev/pnav_mcu";
  WireProtocol protocol_ = WireProtocol::V2;
  int serial_baud_ = 921600;
  double rx_timeout_s_ = 0.2;
  double reconnect_interval_s_ = 1.0;
  double encoder_sign_ = 1.0;  // MCU feeds back zero-calibrated gimbal yaw encoder; only sign convention is configurable

  std::mutex serial_mtx_;
  int serial_fd_ = -1;
  int consecutive_tx_stalls_ = 0;
  bool has_reconnect_attempt_ = false;
  std::chrono::steady_clock::time_point last_reconnect_tp_{};
  UplinkParser parser_;

  // Simulation / RmppV1 synthetic encoder & fold state (monotonic steady_clock)
  float sim_yaw_enc_ = 0.0f;
  float sim_fold_progress_ = 0.0f;
  uint8_t sim_fold_state_ = WIRE_FOLD_UNFOLDED;
  bool has_last_sim_tp_ = false;
  std::chrono::steady_clock::time_point last_sim_tp_{};

  std::mutex mtx_;
  DownlinkCmd latest_cmd_;
  UplinkFeedback latest_fb_;
  bool pause_tx_for_lock_ = false;
  bool has_atomic_cmd_ = false;
  std::chrono::steady_clock::time_point last_atomic_cmd_tp_{};
  uint64_t last_atomic_cmd_seq_ = 0;
  uint64_t tx_frames_ = 0;
  uint64_t tx_suppressed_ = 0;
  uint64_t tx_partial_retries_ = 0;
  uint64_t tx_errors_ = 0;
  uint64_t rx_frames_ = 0;
  uint64_t uplink_seq_ = 0;
  bool has_rx_ = false;
  std::chrono::steady_clock::time_point last_rx_tp_{};

  // Primary atomic downlink subscription (/chassis/command)
  rclcpp::Subscription<localization_interfaces::msg::ChassisCommand>::SharedPtr chassis_cmd_sub_;
  // Legacy fallback subscriptions (active only when no recent /chassis/command)
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr pause_tx_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr yaw_mode_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr sim_goal_sub_;

  // Primary atomic uplink publisher (/chassis/uplink)
  rclcpp::Publisher<localization_interfaces::msg::McuUplink>::SharedPtr uplink_pub_;
  // Legacy read-only mirrors for WebUI / tools / bags
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr yaw_enc_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr fold_state_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr goal_valid_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr goal_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;

  rclcpp::TimerBase::SharedPtr rx_timer_;
  rclcpp::TimerBase::SharedPtr status_timer_;
};

}  // namespace chassis_comm
