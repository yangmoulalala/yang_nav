#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <atomic>
#include <chrono>
#include <deque>
#include <localization_interfaces/msg/frontend_frame.hpp>
#include <localization_interfaces/msg/frontend_odometry.hpp>
#include <localization_interfaces/msg/frontend_session.hpp>
#include <localization_interfaces/msg/localization_health.hpp>
#include <memory>
#include <mutex>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <string>
#include <thread>

#include "pnav_localization/auto_mapper.hpp"
#include "pnav_localization/lowband_matcher.hpp"
#include "pnav_localization/mid_match_relocalizer.hpp"
#include "pnav_localization/terrain_elevation.hpp"

namespace pnav_localization {

class LocalizerNode : public rclcpp::Node {
public:
  explicit LocalizerNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
  ~LocalizerNode() override;

private:
  struct AccumFrame {
    double stamp_s = 0.0;
    Eigen::Isometry3d T_odom_sensor = Eigen::Isometry3d::Identity();
    PointList points_sensor;
  };

  struct PendingCandidate {
    bool valid = false;
    MatchResult result;
    Eigen::Isometry3d T_odom_body_ref = Eigen::Isometry3d::Identity();
    uint64_t epoch = 0;
    uint64_t instance_id = 0;
    double stamp_s = 0.0;
  };

  struct PendingRelocConfirm {
    bool valid = false;
    double stamp_s = 0.0;
    uint64_t instance_id = 0;
    uint64_t epoch = 0;
    Eigen::Isometry3d T_map_body = Eigen::Isometry3d::Identity();
    Eigen::Isometry3d T_odom_body_ref = Eigen::Isometry3d::Identity();
  };

  enum class MatchRequestKind {
    STARTUP_AUTO,
    MANUAL_CANDIDATE,
    MANUAL_AUTO,
    MID_MATCH_RELOC,
  };

  void loadNavigationConfig(const std::string& config_path);
  bool lookupImuFromBody();
  void onFrontendOdometry(localization_interfaces::msg::FrontendOdometry::ConstSharedPtr msg);
  void onFrontendFrame(localization_interfaces::msg::FrontendFrame::ConstSharedPtr msg);
  void onFrontendSession(localization_interfaces::msg::FrontendSession::ConstSharedPtr msg);
  void onCommandJson(std_msgs::msg::String::ConstSharedPtr msg);
  void onTriggerMatch(const std_srvs::srv::Trigger::Request::SharedPtr req,
                      std_srvs::srv::Trigger::Response::SharedPtr res);

  bool publishPoseAndTf(uint64_t instance_id,
                        uint64_t epoch,
                        const nav_msgs::msg::Odometry& odom_msg,
                        const Eigen::Isometry3d& T_odom_sensor,
                        bool& allow_frame_processing,
                        const double* frontend_lidar_age_s = nullptr,
                        const uint8_t* frontend_tracking_state = nullptr);
  double computeLidarAgeLocked(const std::chrono::steady_clock::time_point& now_steady,
                               double* imu_age_out = nullptr) const;
  localization_interfaces::msg::LocalizationHealth buildHealthMsgLocked(
      const std::chrono::steady_clock::time_point& now_steady);
  void publishHealth();
  void publishStatusJson();
  PointList buildAccumulatedLeveledCloud(const Eigen::Isometry3d& T_odom_body_latest,
                                         double latest_stamp_s) const;
  void launchAsyncMatch(double hint_x, double hint_y, double hint_yaw,
                        MatchRequestKind kind, bool full_yaw_sweep = true,
                        float search_radius_override_m = -1.0f);
  void runStartupOrManualMatch(double hint_x, double hint_y, double hint_yaw,
                               MatchRequestKind kind, bool full_yaw_sweep = true,
                               float search_radius_override_m = -1.0f);
  void applyMapBodyPose(double x, double y, double yaw, bool anchor_z = true,
                        const Eigen::Isometry3d* ref_T_odom_body = nullptr,
                        const double* explicit_z = nullptr,
                        bool is_discrete_snap = true);
  double targetAnchorZ(double x, double y, bool use_prior) const;
  void computeLocalMatchBand(double x, double y, bool use_prior,
                             float& z_min_out, float& z_max_out) const;
  void refreshMatcherCacheLocked();
  void reloadPriorLocked();
  void syncAutoMapperConfig();
  void reloadMapFromConfig();

  // Configuration
  std::string config_path_;
  std::string session_dir_;
  std::string map_frame_ = "map";
  std::string odom_frame_ = "lio_odom";
  std::string sensor_frame_ = "mid360_imu_link";
  std::string body_frame_ = "gimbal_nav";
  std::string prior_pcd_path_;
  std::string terrain_file_path_;

  bool use_prior_terrain_map_ = true;
  bool match_on_startup_ = true;
  bool continuous_match_correction_ = true;
  double spawn_x_ = 1.25, spawn_y_ = 1.25, spawn_yaw_ = 1.5708;
  double body_height_m_ = 0.05;  // True URDF gimbal_nav height above floor (m)
  std::shared_ptr<const TerrainElevation> terrain_elev_ = std::make_shared<TerrainElevation>();
  double min_terrain_z_ = 0.0;
  double max_terrain_z_ = 0.0;
  double accum_window_s_ = 0.35;
  int max_accum_frames_ = 4;
  double continuous_period_s_ = 0.5;
  double soft_max_trans_step_m_ = 0.03;
  double soft_max_rot_step_rad_ = 1.5 * M_PI / 180.0;
  double soft_max_z_step_m_ = 0.02;
  double auto_map_save_period_s_ = 10.0;

  // Decoupled mid-match divergence relocalization policy (guarded by state_mtx_)
  MidMatchRelocalizer mid_match_reloc_;

  // Extrinsic sensor <- body (guarded by state_mtx_)
  Eigen::Isometry3d T_sensor_body_ = Eigen::Isometry3d::Identity();
  bool has_body_extrinsic_ = false;

  // Core components (matcher_ guarded by matcher_mtx_)
  mutable std::mutex matcher_mtx_;
  LowBandMatcher matcher_;
  std::atomic<float> cached_match_z_min_{0.08f};
  std::atomic<float> cached_match_z_max_{1.00f};
  std::atomic<float> cached_search_radius_m_{2.5f};
  std::atomic<size_t> cached_prior_pts_{0};
  std::atomic<bool> cached_has_prior_{false};
  AutoMapper auto_mapper_;
  AutoMapper full_mapper_;  // Full-height + floor 3D map (z in [-0.30, 1.80]m) for custom-room terrain annotation

  // Live state (guarded by state_mtx_)
  mutable std::mutex state_mtx_;
  Eigen::Isometry3d T_map_odom_ = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d last_T_odom_sensor_ = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d last_T_odom_body_ = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d last_T_map_body_ = Eigen::Isometry3d::Identity();
  bool has_odom_ = false;
  bool has_published_stamp_ = false;
  int64_t last_published_stamp_ns_ = 0;
  double last_valid_stamp_s_ = 0.0;
  double last_accum_stamp_s_ = -1e9;
  uint64_t current_instance_id_ = 0;
  bool has_instance_ = false;
  uint64_t current_epoch_ = 0;
  bool has_epoch_ = false;
  uint64_t map_epoch_ = 0;
  bool frontend_failed_ = false;
  bool pending_epoch_reanchor_ = false;
  uint64_t match_gen_ = 0;
  bool startup_match_done_ = false;
  double last_startup_attempt_s_ = -1e9;
  bool pause_match_update_ = false;  // Gate A during TUNNEL_DUCK
  double last_continuous_match_s_ = -1e9;
  bool has_sensor_steady_ = false;
  std::chrono::steady_clock::time_point last_sensor_steady_{};
  bool has_first_sensor_steady_ = false;
  std::chrono::steady_clock::time_point first_sensor_steady_{};
  bool has_lidar_frame_steady_ = false;
  std::chrono::steady_clock::time_point last_lidar_frame_steady_{};
  double zlio_lidar_age_s_ = 0.0;
  uint8_t zlio_tracking_state_ = 0;
  bool in_lidar_blackout_ = false;
  std::chrono::steady_clock::time_point blackout_start_steady_{};
  double blackout_max_lidar_age_s_ = 0.0;
  Eigen::Isometry3d pre_blackout_pose_map_ = Eigen::Isometry3d::Identity();
  uint8_t last_published_health_mode_ = 255;
  uint64_t last_published_map_epoch_ = 0;
  std::string loc_mode_str_ = "WAIT_SENSORS";
  std::string loc_detail_str_ = "waiting for ZLIO frames";

  std::deque<AccumFrame> accum_frames_;
  // Strictly isolated: continuous 2Hz soft pull-back updates last_soft_match_ ONLY,
  // while manual/startup candidate snapshots live in pending_candidate_ with their own T_odom_body_ref!
  MatchResult last_soft_match_;
  PendingCandidate pending_candidate_;
  PendingRelocConfirm reloc_confirm_;

  struct QueuedMatchRequest {
    bool valid = false;
    double hint_x = 0.0;
    double hint_y = 0.0;
    double hint_yaw = 0.0;
    MatchRequestKind kind = MatchRequestKind::MANUAL_CANDIDATE;
    bool full_yaw_sweep = true;
    float search_radius_override_m = -1.0f;
  };

  // Async background matcher worker (keeps 200Hz TF publishing completely non-blocking!)
  std::atomic<bool> match_busy_{false};
  QueuedMatchRequest queued_manual_match_;
  std::mutex match_thread_mtx_;
  std::thread match_thread_;

  // ROS interfaces
  rclcpp::CallbackGroup::SharedPtr pred_cb_group_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  rclcpp::Subscription<localization_interfaces::msg::FrontendOdometry>::SharedPtr pred_sub_;
  rclcpp::Subscription<localization_interfaces::msg::FrontendFrame>::SharedPtr frame_sub_;
  rclcpp::Subscription<localization_interfaces::msg::FrontendSession>::SharedPtr session_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr pause_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr cmd_sub_;

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<localization_interfaces::msg::LocalizationHealth>::SharedPtr health_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr trigger_match_srv_;
  rclcpp::TimerBase::SharedPtr health_timer_;
  rclcpp::TimerBase::SharedPtr status_timer_;
};

}  // namespace pnav_localization
